#include "security/PeerPacketAuth.hpp"
#include "monocypher.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <istream>
#include <limits>
#include <cstdlib>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <bcrypt.h>
#pragma comment(lib, "bcrypt.lib")
#endif

namespace drone::security {

namespace {

std::string lowercase(std::string_view value) {
    std::string out(value.begin(), value.end());
    std::transform(out.begin(), out.end(), out.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return out;
}

std::string hex_encode(const uint8_t* data, size_t len) {
    std::ostringstream oss;
    oss << std::hex << std::setfill('0');
    for (size_t i = 0; i < len; ++i) {
        oss << std::setw(2) << static_cast<int>(data[i]);
    }
    return oss.str();
}

std::optional<std::vector<uint8_t>> hex_decode(std::string_view value) {
    if ((value.size() % 2u) != 0u) {
        return std::nullopt;
    }
    std::vector<uint8_t> out;
    out.reserve(value.size() / 2u);
    auto hex_value = [](char c) -> int {
        if (c >= '0' && c <= '9')
            return c - '0';
        if (c >= 'a' && c <= 'f')
            return c - 'a' + 10;
        if (c >= 'A' && c <= 'F')
            return c - 'A' + 10;
        return -1;
    };
    for (size_t i = 0; i < value.size(); i += 2) {
        const int hi = hex_value(value[i]);
        const int lo = hex_value(value[i + 1]);
        if (hi < 0 || lo < 0) {
            return std::nullopt;
        }
        out.push_back(static_cast<uint8_t>((hi << 4) | lo));
    }
    return out;
}

bool constant_time_equal(const std::vector<uint8_t>& lhs, const std::array<uint8_t, 32>& rhs) {
    if (lhs.size() != rhs.size()) {
        return false;
    }
    uint8_t diff = 0;
    for (size_t i = 0; i < rhs.size(); ++i) {
        diff |= static_cast<uint8_t>(lhs[i] ^ rhs[i]);
    }
    return diff == 0;
}

std::string effective_secret(const PacketAuthConfig& config) {
    if (!config.shared_secret.empty()) {
        return config.shared_secret;
    }
    if (!config.shared_secret_env.empty()) {
#ifdef _WIN32
        char* env = nullptr;
        size_t len = 0;
        if (_dupenv_s(&env, &len, config.shared_secret_env.c_str()) == 0 && env != nullptr) {
            std::string out(env);
            std::free(env);
            return out;
        }
#else
        if (const char* env = std::getenv(config.shared_secret_env.c_str())) {
            return std::string(env);
        }
#endif
    }
    return {};
}

#ifdef _WIN32
std::array<uint8_t, 32> bcrypt_sha256(const uint8_t* data, size_t len) {
    BCRYPT_ALG_HANDLE alg = nullptr;
    BCRYPT_HASH_HANDLE hash = nullptr;
    DWORD obj_len = 0;
    DWORD result = 0;
    std::array<uint8_t, 32> out{};
    if (BCryptOpenAlgorithmProvider(&alg, BCRYPT_SHA256_ALGORITHM, nullptr, 0) < 0) {
        throw std::runtime_error("BCryptOpenAlgorithmProvider SHA256 failed");
    }
    if (BCryptGetProperty(alg, BCRYPT_OBJECT_LENGTH, reinterpret_cast<PUCHAR>(&obj_len),
                          sizeof(obj_len), &result, 0) < 0) {
        BCryptCloseAlgorithmProvider(alg, 0);
        throw std::runtime_error("BCryptGetProperty SHA256 failed");
    }
    std::vector<uint8_t> hash_object(obj_len);
    if (BCryptCreateHash(alg, &hash, hash_object.data(), obj_len, nullptr, 0, 0) < 0 ||
        BCryptHashData(hash, const_cast<PUCHAR>(data), static_cast<ULONG>(len), 0) < 0 ||
        BCryptFinishHash(hash, out.data(), static_cast<ULONG>(out.size()), 0) < 0) {
        if (hash)
            BCryptDestroyHash(hash);
        BCryptCloseAlgorithmProvider(alg, 0);
        throw std::runtime_error("BCrypt SHA256 failed");
    }
    BCryptDestroyHash(hash);
    BCryptCloseAlgorithmProvider(alg, 0);
    return out;
}

std::array<uint8_t, 32> bcrypt_hmac_sha256(std::string_view key, const uint8_t* data, size_t len) {
    BCRYPT_ALG_HANDLE alg = nullptr;
    BCRYPT_HASH_HANDLE hash = nullptr;
    DWORD obj_len = 0;
    DWORD result = 0;
    std::array<uint8_t, 32> out{};
    if (BCryptOpenAlgorithmProvider(&alg, BCRYPT_SHA256_ALGORITHM, nullptr,
                                    BCRYPT_ALG_HANDLE_HMAC_FLAG) < 0) {
        throw std::runtime_error("BCryptOpenAlgorithmProvider HMAC failed");
    }
    if (BCryptGetProperty(alg, BCRYPT_OBJECT_LENGTH, reinterpret_cast<PUCHAR>(&obj_len),
                          sizeof(obj_len), &result, 0) < 0) {
        BCryptCloseAlgorithmProvider(alg, 0);
        throw std::runtime_error("BCryptGetProperty HMAC failed");
    }
    std::vector<uint8_t> hash_object(obj_len);
    if (BCryptCreateHash(alg, &hash, hash_object.data(), obj_len,
                         reinterpret_cast<PUCHAR>(const_cast<char*>(key.data())),
                         static_cast<ULONG>(key.size()), 0) < 0 ||
        BCryptHashData(hash, const_cast<PUCHAR>(data), static_cast<ULONG>(len), 0) < 0 ||
        BCryptFinishHash(hash, out.data(), static_cast<ULONG>(out.size()), 0) < 0) {
        if (hash)
            BCryptDestroyHash(hash);
        BCryptCloseAlgorithmProvider(alg, 0);
        throw std::runtime_error("BCrypt HMAC failed");
    }
    BCryptDestroyHash(hash);
    BCryptCloseAlgorithmProvider(alg, 0);
    return out;
}
#else
uint32_t rotr(uint32_t value, uint32_t bits) {
    return (value >> bits) | (value << (32u - bits));
}

std::array<uint8_t, 32> portable_sha256(const uint8_t* data, size_t len) {
    static constexpr std::array<uint32_t, 64> k{
        0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u,
        0xab1c5ed5u, 0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu,
        0x9bdc06a7u, 0xc19bf174u, 0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu,
        0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau, 0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u,
        0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u, 0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu,
        0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u, 0xa2bfe8a1u, 0xa81a664bu,
        0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u, 0x19a4c116u,
        0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
        0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u,
        0xc67178f2u};
    std::array<uint32_t, 8> h{0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
                              0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u};
    std::vector<uint8_t> msg(data, data + len);
    const uint64_t bit_len = static_cast<uint64_t>(len) * 8u;
    msg.push_back(0x80u);
    while ((msg.size() % 64u) != 56u) {
        msg.push_back(0u);
    }
    for (int shift = 56; shift >= 0; shift -= 8) {
        msg.push_back(static_cast<uint8_t>((bit_len >> shift) & 0xFFu));
    }
    for (size_t offset = 0; offset < msg.size(); offset += 64u) {
        std::array<uint32_t, 64> w{};
        for (size_t i = 0; i < 16; ++i) {
            const size_t j = offset + (i * 4u);
            w[i] = (static_cast<uint32_t>(msg[j]) << 24u) |
                   (static_cast<uint32_t>(msg[j + 1]) << 16u) |
                   (static_cast<uint32_t>(msg[j + 2]) << 8u) | static_cast<uint32_t>(msg[j + 3]);
        }
        for (size_t i = 16; i < 64; ++i) {
            const uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3u);
            const uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10u);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
        for (size_t i = 0; i < 64; ++i) {
            const uint32_t s1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
            const uint32_t ch = (e & f) ^ ((~e) & g);
            const uint32_t temp1 = hh + s1 + ch + k[i] + w[i];
            const uint32_t s0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
            const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const uint32_t temp2 = s0 + maj;
            hh = g;
            g = f;
            f = e;
            e = d + temp1;
            d = c;
            c = b;
            b = a;
            a = temp1 + temp2;
        }
        h[0] += a;
        h[1] += b;
        h[2] += c;
        h[3] += d;
        h[4] += e;
        h[5] += f;
        h[6] += g;
        h[7] += hh;
    }
    std::array<uint8_t, 32> out{};
    for (size_t i = 0; i < h.size(); ++i) {
        out[i * 4u] = static_cast<uint8_t>((h[i] >> 24u) & 0xFFu);
        out[i * 4u + 1u] = static_cast<uint8_t>((h[i] >> 16u) & 0xFFu);
        out[i * 4u + 2u] = static_cast<uint8_t>((h[i] >> 8u) & 0xFFu);
        out[i * 4u + 3u] = static_cast<uint8_t>(h[i] & 0xFFu);
    }
    return out;
}
#endif

std::array<uint8_t, 32> sha256_bytes(const std::vector<uint8_t>& data) {
#ifdef _WIN32
    return bcrypt_sha256(data.data(), data.size());
#else
    return portable_sha256(data.data(), data.size());
#endif
}

std::array<uint8_t, 32> hmac_sha256_bytes(std::string_view secret,
                                          const std::vector<uint8_t>& data) {
#ifdef _WIN32
    return bcrypt_hmac_sha256(secret, data.data(), data.size());
#else
    std::vector<uint8_t> key(secret.begin(), secret.end());
    if (key.size() > 64u) {
        const auto digest = portable_sha256(key.data(), key.size());
        key.assign(digest.begin(), digest.end());
    }
    key.resize(64u, 0u);
    std::vector<uint8_t> inner(64u + data.size());
    std::vector<uint8_t> outer(64u + 32u);
    for (size_t i = 0; i < 64u; ++i) {
        inner[i] = static_cast<uint8_t>(key[i] ^ 0x36u);
        outer[i] = static_cast<uint8_t>(key[i] ^ 0x5cu);
    }
    std::copy(data.begin(), data.end(), inner.begin() + 64);
    const auto inner_digest = portable_sha256(inner.data(), inner.size());
    std::copy(inner_digest.begin(), inner_digest.end(), outer.begin() + 64);
    return portable_sha256(outer.data(), outer.size());
#endif
}

std::vector<uint8_t> canonical_bytes(const drone::swarm::EdgePeerPacket& packet) {
    auto canonical = packet;
    canonical.auth_hook.clear();
    return drone::swarm::serialize_edge_packet_cbor(canonical);
}

// RFC 5869 HKDF-SHA256, 32-byte output (one expansion block).
// Domain-separated info binds the sender and epoch with fixed-width big-endian fields.
using drone::swarm::EdgePeerPacket;

HmacDigest per_node_mac(std::string_view root, const EdgePeerPacket& packet,
                        bool derive_epoch_key) {
    const auto bytes = canonical_bytes(packet);
    if (!derive_epoch_key) {
        return hmac_sha256_bytes(root, bytes);
    }
    const std::vector<uint8_t> ikm(root.begin(), root.end());
    auto prk = hmac_sha256_bytes("uav-peer-auth/hkdf-sha256/v1", ikm);
    constexpr std::string_view label = "uav-peer-auth/epoch/v1";
    std::vector<uint8_t> info(label.begin(), label.end());
    for (int shift = 24; shift >= 0; shift -= 8) {
        info.push_back(static_cast<uint8_t>(packet.sender_id >> shift));
    }
    for (int shift = 56; shift >= 0; shift -= 8) {
        info.push_back(static_cast<uint8_t>(packet.trust_epoch >> shift));
    }
    info.push_back(1u);
    auto derived = hmac_sha256_bytes(
        std::string_view(reinterpret_cast<const char*>(prk.data()), prk.size()), info);
    const auto mac = hmac_sha256_bytes(
        std::string_view(reinterpret_cast<const char*>(derived.data()), derived.size()), bytes);
    crypto_wipe(prk.data(), prk.size());
    crypto_wipe(derived.data(), derived.size());
    return mac;
}

bool unsigned_allowed_for_profile(const drone::swarm::EdgePeerPacket& packet,
                                  const PacketAuthConfig& config) {
    const std::string profile = lowercase(config.runtime_profile);
    if (profile == "simulation" && config.allow_unsigned_in_simulation &&
        drone::swarm::normalize_edge_source_tag(packet.source) == "simulation") {
        return true;
    }
    if ((profile == "bench" || profile == "hil") && config.allow_unsigned_in_bench) {
        return true;
    }
    return false;
}

PacketAuthOutcome outcome(PacketAuthResult result, std::string reason) {
    return {result, std::move(reason)};
}

} // namespace

std::string_view to_string(AuthMode mode) {
    switch (mode) {
    case AuthMode::NONE:
        return "none";
    case AuthMode::HMAC_SHA256:
        return "hmac_sha256";
    case AuthMode::ED25519_PLACEHOLDER:
        return "ed25519_placeholder";
    case AuthMode::PQC_HYBRID_PLACEHOLDER:
        return "pqc_hybrid_placeholder";
    case AuthMode::PER_NODE_HMAC_SHA256:
        return "hmac_sha256_per_node";
    case AuthMode::MONOCYPHER_EDDSA_BLAKE2B:
        return "monocypher_eddsa_blake2b";
    }
    return "unknown";
}

std::optional<AuthMode> parse_auth_mode(std::string_view value) {
    const auto lower = lowercase(value);
    if (lower == "none")
        return AuthMode::NONE;
    if (lower == "hmac_sha256")
        return AuthMode::HMAC_SHA256;
    if (lower == "ed25519_placeholder")
        return AuthMode::ED25519_PLACEHOLDER;
    if (lower == "pqc_hybrid_placeholder")
        return AuthMode::PQC_HYBRID_PLACEHOLDER;
    if (lower == "hmac_sha256_per_node")
        return AuthMode::PER_NODE_HMAC_SHA256;
    if (lower == "monocypher_eddsa_blake2b")
        return AuthMode::MONOCYPHER_EDDSA_BLAKE2B;
    return std::nullopt;
}

std::string_view to_string(PacketAuthResult result) {
    switch (result) {
    case PacketAuthResult::ACCEPTED:
        return "accepted";
    case PacketAuthResult::REJECTED:
        return "rejected";
    case PacketAuthResult::UNSUPPORTED:
        return "unsupported";
    case PacketAuthResult::MISSING_SIGNATURE:
        return "missing_signature";
    case PacketAuthResult::INVALID_SIGNATURE:
        return "invalid_signature";
    case PacketAuthResult::STALE_EPOCH:
        return "stale_epoch";
    case PacketAuthResult::REPLAY_DETECTED:
        return "replay_detected";
    case PacketAuthResult::INVALID_TTL:
        return "invalid_ttl";
    case PacketAuthResult::FUTURE_TIMESTAMP:
        return "future_timestamp";
    case PacketAuthResult::STALE_TIMESTAMP:
        return "stale_timestamp";
    case PacketAuthResult::UNTRUSTED_SENDER:
        return "untrusted_sender";
    }
    return "unknown";
}

std::array<uint8_t, 32> monocypherPublicKeyFromSeed(std::array<uint8_t, 32> secret_seed) {
    std::array<uint8_t, 64> signing_key{};
    std::array<uint8_t, 32> public_key{};
    crypto_eddsa_key_pair(signing_key.data(), public_key.data(), secret_seed.data());
    crypto_wipe(signing_key.data(), signing_key.size());
    crypto_wipe(secret_seed.data(), secret_seed.size());
    return public_key;
}

std::array<uint8_t, 32> hmacSha256Digest(std::string_view secret,
                                         const std::vector<uint8_t>& data) {
    return hmac_sha256_bytes(secret, data);
}

std::array<uint8_t, 32> canonicalPayloadHash(const drone::swarm::EdgePeerPacket& packet) {
    return sha256_bytes(canonical_bytes(packet));
}

PacketAuthOutcome validatePacketAuthConfig(const PacketAuthConfig& config) {
    if (config.clock_holdover.max_elapsed_ms != 0u &&
        (!valid_holdover_policy(config.clock_holdover) ||
         config.clock_holdover.max_uncertainty_ms > config.max_clock_skew_ms)) {
        return outcome(PacketAuthResult::REJECTED, "invalid clock holdover policy");
    }
    if ((!config.replay_ledger_integrity_key.empty() &&
         (config.replay_ledger_path.empty() || config.replay_ledger_integrity_key.size() < 32u)) ||
        (config.initialize_new_replay_ledger && config.replay_ledger_path.empty())) {
        return outcome(PacketAuthResult::REJECTED, "invalid replay journal policy");
    }
    const bool per_node = config.mode == AuthMode::PER_NODE_HMAC_SHA256;
    if ((config.derive_per_node_epoch_keys && !per_node) ||
        (config.previous_epoch_accept_until_ms.has_value() &&
         (!per_node || !config.derive_per_node_epoch_keys || config.trust_epoch <= 1u ||
          *config.previous_epoch_accept_until_ms == 0u)) ||
        (config.derive_per_node_epoch_keys && config.trust_epoch == 0u)) {
        return outcome(PacketAuthResult::REJECTED, "invalid epoch key policy");
    }
    if (per_node) {
        if (config.local_node_id == 0u || config.local_signing_secret.size() < 32u ||
            config.revoked_sender_ids.contains(config.local_node_id)) {
            return outcome(PacketAuthResult::REJECTED, "invalid local key provisioning");
        }
        // Reject accidental root-key reuse across identities at configuration time.
        for (const auto& [id, key] : config.trusted_node_secrets) {
            if (id == 0u || key.size() < 32u ||
                ((id == config.local_node_id) != (key == config.local_signing_secret))) {
                return outcome(PacketAuthResult::REJECTED, "invalid sender key provisioning");
            }
            for (const auto& [other_id, other_key] : config.trusted_node_secrets) {
                if (id != other_id && key == other_key) {
                    return outcome(PacketAuthResult::REJECTED, "sender root keys must be distinct");
                }
            }
        }
    }
    return outcome(PacketAuthResult::ACCEPTED, "authentication configuration accepted");
}

PacketAuthOutcome loadPerNodeHmacProvisioning(std::istream& input, PacketAuthConfig& config,
                                              uint32_t expected_local_id) {
    auto reject = [] {
        return outcome(PacketAuthResult::REJECTED, "invalid per-node provisioning file");
    };
    if (config.mode != AuthMode::PER_NODE_HMAC_SHA256 || expected_local_id == 0u) {
        return reject();
    }
    auto candidate = config;
    candidate.local_node_id = expected_local_id;
    candidate.local_signing_secret.clear();
    candidate.trusted_node_secrets.clear();
    candidate.revoked_sender_ids.clear();
    std::string line;
    size_t rows = 0;
    bool local_present = false;
    while (std::getline(input, line)) {
        if (++rows > 1024u || line.size() > 256u) {
            return reject();
        }
        std::istringstream row(line);
        std::string kind, id_token, key_token, extra;
        if (!(row >> kind) || kind.front() == '#') {
            continue;
        }
        if (!(row >> id_token)) {
            return reject();
        }
        uint32_t id = 0;
        const auto parsed = std::from_chars(id_token.data(), id_token.data() + id_token.size(), id);
        if (parsed.ec != std::errc{} || parsed.ptr != id_token.data() + id_token.size() ||
            id == 0u) {
            return reject();
        }
        if (kind == "revoke") {
            if ((row >> extra) || !candidate.revoked_sender_ids.insert(id).second) {
                return reject();
            }
            continue;
        }
        if ((kind != "local" && kind != "peer") || !(row >> key_token) || (row >> extra) ||
            key_token.size() != 64u) {
            return reject();
        }
        const auto decoded = hex_decode(key_token);
        if (!decoded.has_value() || decoded->size() != 32u ||
            std::all_of(decoded->begin(), decoded->end(), [](uint8_t b) { return b == 0u; })) {
            return reject();
        }
        const std::string root(decoded->begin(), decoded->end());
        if (kind == "local") {
            if (local_present || id != expected_local_id) {
                return reject();
            }
            candidate.local_signing_secret = root;
            local_present = true;
        } else if (id == expected_local_id ||
                   !candidate.trusted_node_secrets.emplace(id, root).second) {
            return reject();
        }
    }
    if (input.bad() || !input.eof() || !local_present) {
        return reject();
    }
    auto validated = validatePacketAuthConfig(candidate);
    if (!validated.accepted()) {
        return validated;
    }
    config = std::move(candidate);
    return outcome(PacketAuthResult::ACCEPTED, "per-node provisioning accepted");
}

PacketAuthOutcome validateTrustEpoch(const drone::swarm::EdgePeerPacket& packet,
                                     const PacketAuthConfig& config,
                                     std::optional<uint64_t> now_ms) {
    if (packet.trust_epoch == config.trust_epoch) {
        return outcome(PacketAuthResult::ACCEPTED, "trust epoch accepted");
    }
    const bool transition_enabled = config.mode == AuthMode::PER_NODE_HMAC_SHA256 &&
                                    config.derive_per_node_epoch_keys && config.trust_epoch > 1u;
    if (transition_enabled && config.previous_epoch_accept_until_ms.has_value() &&
        now_ms.has_value() && *now_ms <= *config.previous_epoch_accept_until_ms &&
        packet.trust_epoch == config.trust_epoch - 1u) {
        return outcome(PacketAuthResult::ACCEPTED, "previous epoch accepted during transition");
    }
    return outcome(PacketAuthResult::STALE_EPOCH, "trust epoch mismatch");
}

PacketAuthOutcome validateNonceOrSequence(const drone::swarm::EdgePeerPacket& packet,
                                          std::optional<uint32_t> last_sequence_number) {
    if (last_sequence_number.has_value() && packet.sequence_number <= *last_sequence_number) {
        return outcome(PacketAuthResult::REPLAY_DETECTED, "stale sequence number");
    }
    return outcome(PacketAuthResult::ACCEPTED, "sequence accepted");
}

PacketAuthOutcome signPacket(drone::swarm::EdgePeerPacket& packet, const PacketAuthConfig& config) {
    if (config.mode == AuthMode::NONE) {
        packet.auth_hook = "unsigned";
        return outcome(PacketAuthResult::ACCEPTED, "unsigned packet emitted");
    }
    if (config.mode == AuthMode::PQC_HYBRID_PLACEHOLDER) {
        return outcome(PacketAuthResult::UNSUPPORTED,
                       "PQC hybrid auth is roadmap-only in this build.");
    }
    if (config.mode == AuthMode::ED25519_PLACEHOLDER) {
        return outcome(PacketAuthResult::UNSUPPORTED,
                       "Ed25519 auth is placeholder-only in this build.");
    }
    if (config.mode == AuthMode::MONOCYPHER_EDDSA_BLAKE2B ||
        config.mode == AuthMode::PER_NODE_HMAC_SHA256) {
        if (config.revoked_sender_ids.contains(packet.sender_id)) {
            return outcome(PacketAuthResult::UNTRUSTED_SENDER, "local sender has been revoked");
        }
    }
    if (config.mode == AuthMode::MONOCYPHER_EDDSA_BLAKE2B) {
        if (config.local_node_id == 0 || packet.sender_id != config.local_node_id) {
            return outcome(PacketAuthResult::UNTRUSTED_SENDER,
                           "asymmetric signing identity does not match sender");
        }
        if (!config.local_eddsa_seed.has_value()) {
            return outcome(PacketAuthResult::MISSING_SIGNATURE,
                           "no local EdDSA signing seed is provisioned");
        }
        auto seed = config.local_eddsa_seed.value_or(std::array<uint8_t, 32>{});
        std::array<uint8_t, 64> signing_key{};
        std::array<uint8_t, 32> public_key{};
        crypto_eddsa_key_pair(signing_key.data(), public_key.data(), seed.data());
        const auto bytes = canonical_bytes(packet);
        std::array<uint8_t, 64> signature{};
        crypto_eddsa_sign(signature.data(), signing_key.data(), bytes.data(), bytes.size());
        crypto_wipe(seed.data(), seed.size());
        crypto_wipe(signing_key.data(), signing_key.size());
        packet.auth_hook = "monocypher_eddsa_blake2b:";
        packet.auth_hook += hex_encode(signature.data(), signature.size());
        return outcome(PacketAuthResult::ACCEPTED, "packet signed with Monocypher EdDSA");
    }
    if (config.mode == AuthMode::PER_NODE_HMAC_SHA256) {
        if (config.local_node_id == 0 || packet.sender_id != config.local_node_id) {
            return outcome(PacketAuthResult::UNTRUSTED_SENDER,
                           "packet sender does not match local signing identity");
        }
        if (config.local_signing_secret.size() < 32u) {
            return outcome(PacketAuthResult::MISSING_SIGNATURE,
                           "per-node signing key must contain at least 32 bytes");
        }
        if (config.derive_per_node_epoch_keys &&
            (config.trust_epoch == 0u || packet.trust_epoch != config.trust_epoch)) {
            return outcome(PacketAuthResult::STALE_EPOCH, "signing requires current epoch");
        }
        const auto mac =
            per_node_mac(config.local_signing_secret, packet, config.derive_per_node_epoch_keys);
        const char* prefix = "hmac_sha256_node:";
        if (config.derive_per_node_epoch_keys) {
            prefix = "hmac_sha256_node_epoch:";
        }
        packet.auth_hook = std::string(prefix) + hex_encode(mac.data(), mac.size());
        return outcome(PacketAuthResult::ACCEPTED, "packet signed with local node key");
    }
    const auto secret = effective_secret(config);
    if (secret.empty()) {
        return outcome(PacketAuthResult::MISSING_SIGNATURE, "HMAC shared secret missing");
    }
    const auto mac = hmac_sha256_bytes(secret, canonical_bytes(packet));
    packet.auth_hook = std::string("hmac_sha256:") + hex_encode(mac.data(), mac.size());
    return outcome(PacketAuthResult::ACCEPTED, "packet signed with hmac_sha256");
}

PacketAuthOutcome verifyPacket(const drone::swarm::EdgePeerPacket& packet,
                               const PacketAuthConfig& config, uint64_t now_ms,
                               std::optional<uint32_t> last_sequence_number,
                               uint64_t receiver_uncertainty_ms) {
    if (config.mode == AuthMode::PQC_HYBRID_PLACEHOLDER) {
        return outcome(PacketAuthResult::UNSUPPORTED,
                       "PQC hybrid auth is roadmap-only in this build.");
    }
    if (config.mode == AuthMode::ED25519_PLACEHOLDER) {
        return outcome(PacketAuthResult::UNSUPPORTED,
                       "Ed25519 auth is placeholder-only in this build.");
    }
    // Defer receiver-state-dependent policy until a signature has verified.
    const auto policy = [&]() -> PacketAuthOutcome {
        // Require freshness throughout the receiver time uncertainty interval.
        if (receiver_uncertainty_ms > config.max_clock_skew_ms ||
            receiver_uncertainty_ms > std::numeric_limits<uint64_t>::max() - now_ms) {
            return outcome(PacketAuthResult::REJECTED, "receiver clock uncertainty outside budget");
        }
        const auto skew = config.max_clock_skew_ms - receiver_uncertainty_ms;
        // Time and TTL have different roles: TTL never expands the permitted future clock skew.
        // Subtractions avoid unsigned overflow near the end of the timestamp space.
        if (packet.ttl_ms == 0 || config.max_packet_ttl_ms == 0 ||
            packet.ttl_ms > config.max_packet_ttl_ms) {
            return outcome(PacketAuthResult::INVALID_TTL, "packet TTL outside configured bounds");
        }
        if (packet.timestamp_ms > now_ms) {
            if (packet.timestamp_ms - now_ms > skew) {
                return outcome(PacketAuthResult::FUTURE_TIMESTAMP,
                               "packet timestamp exceeds future clock skew");
            }
        } else {
            const auto elapsed = now_ms - packet.timestamp_ms;
            if (elapsed > skew && elapsed - skew > packet.ttl_ms) {
                return outcome(PacketAuthResult::STALE_TIMESTAMP,
                               "packet timestamp exceeds TTL and clock skew");
            }
        }
        const auto deadline_time = now_ms + receiver_uncertainty_ms;
        if (auto epoch = validateTrustEpoch(packet, config, deadline_time); !epoch.accepted()) {
            return epoch;
        }
        // Revocation is meaningful only when different senders have separate
        // secrets or public keys. Group HMAC cannot guarantee sender isolation.
        if (config.mode == AuthMode::MONOCYPHER_EDDSA_BLAKE2B ||
            config.mode == AuthMode::PER_NODE_HMAC_SHA256) {
            if (config.revoked_sender_ids.contains(packet.sender_id)) {
                return outcome(PacketAuthResult::UNTRUSTED_SENDER,
                               "claimed sender has been revoked");
            }
        }
        return outcome(PacketAuthResult::ACCEPTED, "receiver policy accepted");
    };
    if (config.mode == AuthMode::NONE) {
        if (auto checked = policy(); !checked.accepted()) {
            return checked;
        }
        if (auto replay = validateNonceOrSequence(packet, last_sequence_number);
            !replay.accepted()) {
            return replay;
        }
        if (unsigned_allowed_for_profile(packet, config)) {
            return outcome(PacketAuthResult::ACCEPTED,
                           "unsigned packet accepted for simulation/debug");
        }
        return outcome(PacketAuthResult::MISSING_SIGNATURE,
                       "unsigned peer packets are not allowed in this runtime profile");
    }
    if (packet.auth_hook.empty() || packet.auth_hook == "unsigned") {
        return outcome(PacketAuthResult::MISSING_SIGNATURE, "missing packet signature");
    }
    if (config.mode == AuthMode::MONOCYPHER_EDDSA_BLAKE2B) {
        constexpr std::string_view tag = "monocypher_eddsa_blake2b:";
        if (packet.auth_hook.rfind(tag, 0) != 0) {
            return outcome(PacketAuthResult::INVALID_SIGNATURE,
                           "packet signature algorithm mismatch");
        }
        const auto peer = config.trusted_node_public_keys.find(packet.sender_id);
        if (packet.sender_id == 0 || peer == config.trusted_node_public_keys.end()) {
            return outcome(PacketAuthResult::UNTRUSTED_SENDER,
                           "no public verification key for claimed sender");
        }
        const auto provided = hex_decode(std::string_view(packet.auth_hook).substr(tag.size()));
        if (!provided.has_value()) {
            return outcome(PacketAuthResult::INVALID_SIGNATURE,
                           "invalid Monocypher signature encoding");
        }
        if (provided->size() != 64u) {
            return outcome(PacketAuthResult::INVALID_SIGNATURE,
                           "invalid Monocypher signature length");
        }
        const auto bytes = canonical_bytes(packet);
        const auto* signature = provided->data();
        const auto* public_key = peer->second.data();
        const int verified = crypto_eddsa_check(signature, public_key, bytes.data(), bytes.size());
        if (verified != 0) {
            return outcome(PacketAuthResult::INVALID_SIGNATURE,
                           "Monocypher signature verification failed");
        }
        if (auto checked = policy(); !checked.accepted()) {
            return checked;
        }
        if (auto replay = validateNonceOrSequence(packet, last_sequence_number);
            !replay.accepted()) {
            return replay;
        }
        return outcome(PacketAuthResult::ACCEPTED, "EdDSA public-key verification accepted");
    }
    const bool per_node_mode = config.mode == AuthMode::PER_NODE_HMAC_SHA256;
    std::string_view prefix = "hmac_sha256:";
    if (per_node_mode) {
        prefix = "hmac_sha256_node:";
        if (config.derive_per_node_epoch_keys) {
            prefix = "hmac_sha256_node_epoch:";
        }
    }
    if (packet.auth_hook.rfind(prefix, 0) != 0) {
        return outcome(PacketAuthResult::INVALID_SIGNATURE, "packet signature algorithm mismatch");
    }
    const auto provided = hex_decode(std::string_view(packet.auth_hook).substr(prefix.size()));
    if (!provided.has_value()) {
        return outcome(PacketAuthResult::INVALID_SIGNATURE, "packet signature encoding invalid");
    }
    std::string group_secret;
    std::string_view verification_key;
    if (per_node_mode) {
        const auto peer = config.trusted_node_secrets.find(packet.sender_id);
        if (packet.sender_id == 0 || peer == config.trusted_node_secrets.end() ||
            peer->second.size() < 32u) {
            return outcome(PacketAuthResult::UNTRUSTED_SENDER,
                           "no valid verification key for claimed sender");
        }
        verification_key = peer->second;
    } else {
        group_secret = effective_secret(config);
        if (group_secret.empty()) {
            return outcome(PacketAuthResult::MISSING_SIGNATURE, "HMAC shared secret missing");
        }
        verification_key = group_secret;
    }
    const bool derive = config.derive_per_node_epoch_keys;
    const auto expected = per_node_mode
                              ? per_node_mac(verification_key, packet, derive)
                              : hmac_sha256_bytes(verification_key, canonical_bytes(packet));
    if (!constant_time_equal(*provided, expected)) {
        return outcome(PacketAuthResult::INVALID_SIGNATURE, "packet signature verification failed");
    }
    if (auto checked = policy(); !checked.accepted()) {
        return checked;
    }
    // Only authenticated packets receive authoritative replay classification in HMAC mode.
    if (auto replay = validateNonceOrSequence(packet, last_sequence_number); !replay.accepted()) {
        return replay;
    }
    return outcome(PacketAuthResult::ACCEPTED, "packet authentication accepted");
}

} // namespace drone::security
