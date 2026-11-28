#pragma once

#include "security/PeerPacketAuth.hpp"

#include <array>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>
#include <unordered_map>
#include <utility>

#ifdef _WIN32
#include <io.h>
#else
#include <unistd.h>
#endif

namespace drone::swarm {

struct ReplayLedgerRecord {
    uint32_t peer_id{0};
    uint64_t epoch{0};
    uint32_t highest_sequence{0};
    uint64_t bitmap{1u};
};

enum class ReplaySequenceDecision : uint8_t {
    advance,
    reorder,
    duplicate,
    outside_window,
};

struct ReplayWindowUpdate {
    ReplaySequenceDecision decision;
    uint64_t bitmap;
};

// Pure production bitmap decision; callers commit the result under the cache mutex.
using ReplayRecord = ReplayLedgerRecord;

[[nodiscard]] inline ReplayWindowUpdate classify_replay_sequence(const ReplayRecord& old,
                                                                uint32_t sequence) {
    constexpr uint32_t window_size = 64u;
    if (sequence > old.highest_sequence) {
        const auto advance = sequence - old.highest_sequence;
        const auto bitmap =
            advance >= window_size ? uint64_t{1} : (old.bitmap << advance) | uint64_t{1};
        return {ReplaySequenceDecision::advance, bitmap};
    }
    const auto distance = old.highest_sequence - sequence;
    if (distance >= window_size) {
        return {ReplaySequenceDecision::outside_window, old.bitmap};
    }
    const auto mask = uint64_t{1} << distance;
    if ((old.bitmap & mask) != 0u) {
        return {ReplaySequenceDecision::duplicate, old.bitmap};
    }
    return {ReplaySequenceDecision::reorder, old.bitmap | mask};
}

// Replay ledger: volatile by default, with an optional durable journal on trusted storage.
// All callers synchronize access externally. Malformed/torn writes fail closed.
class ReplayJournal {
public:
    [[nodiscard]] bool configure(const std::string& path, bool initialize_new,
                                 std::string_view integrity_key = {}) {
        enabled_ = true;
        healthy_ = false;
        if (path.empty() || !path_.empty() ||
            (!integrity_key.empty() && integrity_key.size() < 32u)) {
            return false;
        }
        integrity_key_ = integrity_key;
        path_ = path;
        std::error_code ec;
        const bool exists = std::filesystem::exists(path, ec);
        if (ec || (!exists && !initialize_new)) {
            return false;
        }
        if (!exists && !create_empty(path, integrity_key_)) {
            return false;
        }
        std::unordered_map<uint32_t, ReplayLedgerRecord> restored;
        if (!load(path, restored, integrity_key_, previous_tag_)) {
            return false;
        }
        records_ = std::move(restored);
        healthy_ = true;
        return true;
    }

    [[nodiscard]] bool enabled() const {
        return enabled_;
    }
    [[nodiscard]] bool healthy() const {
        return healthy_;
    }
    [[nodiscard]] size_t peer_count() const {
        return records_.size();
    }

    [[nodiscard]] const ReplayLedgerRecord* find(uint32_t peer_id) const {
        const auto it = records_.find(peer_id);
        return it == records_.end() ? nullptr : &it->second;
    }

    [[nodiscard]] bool persist(const ReplayLedgerRecord& record) {
        if (!enabled_) {
            // Volatile mode retains replay history independently of presentation state.
            records_[record.peer_id] = record;
            return true;
        }
        if (!healthy_) {
            return false;
        }
        std::FILE* file = open_file(path_, "rb+");
        if (file == nullptr) {
            healthy_ = false;
            return false;
        }
        std::string row = "R ";
        row += std::to_string(record.peer_id);
        row += " ";
        row += std::to_string(record.epoch);
        row += " ";
        row += std::to_string(record.highest_sequence);
        row += " ";
        row += std::to_string(record.bitmap);
        Tag next_tag{};
        if (!integrity_key_.empty()) {
            next_tag = record_tag(integrity_key_, previous_tag_, row);
            row += " " + hex_tag(next_tag);
        }
        row += "\n";
        const bool positioned = std::fseek(file, 0, SEEK_END) == 0;
        const bool written =
            positioned && std::fwrite(row.data(), 1, row.size(), file) == row.size();
        const bool synced = written && flush_durable(file);
        const bool closed = std::fclose(file) == 0;
        if (!synced || !closed) {
            healthy_ = false;
            return false;
        }
        records_[record.peer_id] = record;
        if (!integrity_key_.empty()) {
            previous_tag_ = next_tag;
        }
        return true;
    }

private:
    using Tag = std::array<uint8_t, 32>;
    static constexpr const char* kVersion = "UAV_REPLAY_LEDGER_V1";
    static constexpr const char* kAuthenticatedVersion = "UAV_REPLAY_LEDGER_V2";

    static std::string hex_tag(const Tag& tag) {
        constexpr char hex[] = "0123456789abcdef";
        std::string out;
        out.reserve(64u);
        for (const auto byte : tag) {
            out.push_back(hex[byte >> 4u]);
            out.push_back(hex[byte & 0x0fu]);
        }
        return out;
    }

    static bool equal_tag(std::string_view text, const Tag& expected) {
        const auto encoded = hex_tag(expected);
        if (text.size() != encoded.size()) {
            return false;
        }
        unsigned char diff = 0u;
        for (size_t i = 0; i < encoded.size(); ++i) {
            diff |= static_cast<unsigned char>(text[i] ^ encoded[i]);
        }
        return diff == 0u;
    }

    static Tag genesis_tag(std::string_view key) {
        constexpr std::string_view domain = "UAV_REPLAY_LEDGER_V2|genesis";
        const std::vector<uint8_t> bytes(domain.begin(), domain.end());
        return drone::security::hmacSha256Digest(key, bytes);
    }

    static Tag record_tag(std::string_view key, const Tag& previous, std::string_view row) {
        constexpr std::string_view domain = "UAV_REPLAY_LEDGER_V2|record|";
        std::vector<uint8_t> bytes(domain.begin(), domain.end());
        bytes.insert(bytes.end(), previous.begin(), previous.end());
        bytes.insert(bytes.end(), row.begin(), row.end());
        return drone::security::hmacSha256Digest(key, bytes);
    }

    static std::FILE* open_file(const std::string& path, const char* mode) {
#ifdef _WIN32
        std::FILE* file = nullptr;
        if (fopen_s(&file, path.c_str(), mode) != 0) {
            return nullptr;
        }
        return file;
#else
        return std::fopen(path.c_str(), mode);
#endif
    }

    static bool flush_durable(std::FILE* file) {
        if (std::fflush(file) != 0) {
            return false;
        }
#ifdef _WIN32
        return _commit(_fileno(file)) == 0;
#else
        return fsync(fileno(file)) == 0;
#endif
    }

    static bool create_empty(const std::string& path, std::string_view key) {
        // Only use a private directory owned by this UAV's service account.
        std::FILE* file = open_file(path, "wb");
        if (file == nullptr) {
            return false;
        }
        std::string header = std::string(kVersion) + "\n";
        if (!key.empty()) {
            header = std::string(kAuthenticatedVersion) + " " + hex_tag(genesis_tag(key)) + "\n";
        }
        const bool written = std::fwrite(header.data(), 1, header.size(), file) == header.size();
        const bool synced = written && flush_durable(file);
        const bool closed = std::fclose(file) == 0;
        return synced && closed;
    }

    static bool parse_record(const std::string& row, ReplayLedgerRecord& record) {
        std::istringstream stream(row);
        std::string marker;
        if (!(stream >> marker >> record.peer_id)) {
            return false;
        }
        if (!(stream >> record.epoch >> record.highest_sequence >> record.bitmap)) {
            return false;
        }
        std::string trailing;
        return marker == "R" && record.peer_id != 0 && (record.bitmap & 1u) != 0u &&
               !(stream >> trailing);
    }

    static bool load(const std::string& path,
                     std::unordered_map<uint32_t, ReplayLedgerRecord>& records,
                     std::string_view key, Tag& previous_tag) {
        std::ifstream file(path, std::ios::binary);
        std::string row;
        if (!std::getline(file, row) || file.eof()) {
            return false;
        }
        if (key.empty()) {
            if (row != kVersion) {
                return false;
            }
        } else {
            const std::string prefix = std::string(kAuthenticatedVersion) + " ";
            previous_tag = genesis_tag(key);
            if (!row.starts_with(prefix) ||
                !equal_tag(std::string_view(row).substr(prefix.size()), previous_tag)) {
                return false;
            }
        }
        while (std::getline(file, row)) {
            if (file.eof()) {
                return false; // Missing final newline means a possibly torn write.
            }
            if (!key.empty()) {
                const auto separator = row.rfind(' ');
                if (separator == std::string::npos) {
                    return false;
                }
                const auto body = std::string_view(row).substr(0, separator);
                const auto next = record_tag(key, previous_tag, body);
                if (!equal_tag(std::string_view(row).substr(separator + 1u), next)) {
                    return false;
                }
                previous_tag = next;
                row.resize(separator);
            }
            ReplayLedgerRecord record;
            if (!parse_record(row, record)) {
                return false;
            }
            const auto previous = records.find(record.peer_id);
            if (previous != records.end()) {
                const auto& old = previous->second;
                if (record.epoch < old.epoch) {
                    return false;
                }
                if (record.epoch == old.epoch) {
                    if (record.highest_sequence < old.highest_sequence) {
                        return false;
                    }
                    if (record.highest_sequence == old.highest_sequence) {
                        if ((record.bitmap & old.bitmap) != old.bitmap) {
                            return false;
                        }
                    } else {
                        const uint32_t delta = record.highest_sequence - old.highest_sequence;
                        const uint64_t expected =
                            delta >= 64u ? uint64_t{1} : (old.bitmap << delta) | uint64_t{1};
                        if (record.bitmap != expected) {
                            return false;
                        }
                    }
                } else if (record.bitmap != 1u) {
                    return false;
                }
            }
            records[record.peer_id] = record;
        }
        return !file.bad();
    }

    std::string path_{};
    // A distinct per-receiver integrity key; valid-prefix rollback still requires
    // external trusted anchoring and is not prevented by this chain.
    std::string integrity_key_{};
    Tag previous_tag_{};
    bool enabled_{false};
    bool healthy_{true};
    std::unordered_map<uint32_t, ReplayLedgerRecord> records_{};
};

} // namespace drone::swarm
