#pragma once

#include "swarm/EdgePeerProtocol.hpp"
#include "security/PeerClockHoldover.hpp"

#include <array>
#include <cstdint>
#include <iosfwd>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace drone::security {

enum class AuthMode : uint8_t {
    NONE = 0,
    HMAC_SHA256,
    ED25519_PLACEHOLDER,
    PQC_HYBRID_PLACEHOLDER,
    PER_NODE_HMAC_SHA256,
    MONOCYPHER_EDDSA_BLAKE2B,
};

enum class PacketAuthResult : uint8_t {
    ACCEPTED = 0,
    REJECTED,
    UNSUPPORTED,
    MISSING_SIGNATURE,
    INVALID_SIGNATURE,
    STALE_EPOCH,
    REPLAY_DETECTED,
    INVALID_TTL,
    FUTURE_TIMESTAMP,
    STALE_TIMESTAMP,
    UNTRUSTED_SENDER,
};

struct PacketAuthConfig {
    AuthMode mode{AuthMode::HMAC_SHA256};
    bool allow_unsigned_in_simulation{true};
    bool allow_unsigned_in_bench{false};
    uint64_t trust_epoch{1};
    uint64_t max_clock_skew_ms{2000};
    uint32_t max_packet_ttl_ms{5000};
    PeerClockHoldoverPolicy clock_holdover{};
    std::string shared_secret{};
    std::string shared_secret_env{"DRONE_SWARM_SECRET"};
    // Strict per-node HMAC mode requires a local signing identity and a distinct
    // verification secret for each accepted sender. Never falls back to group HMAC.
    uint32_t local_node_id{0};
    std::string local_signing_secret{};
    std::unordered_map<uint32_t, std::string> trusted_node_secrets{};
    // Opt-in wire-incompatible epoch-derived per-node HMAC. Roots must be independent.
    bool derive_per_node_epoch_keys{false};
    // Receiver may accept the immediate previous epoch until this trusted wall-clock deadline.
    // The replay ledger still rejects epoch rollback after a sender advances.
    std::optional<uint64_t> previous_epoch_accept_until_ms{};
    // Monocypher curve25519 EdDSA+BLAKE2b, NOT standard Ed25519.
    std::optional<std::array<uint8_t, 32>> local_eddsa_seed{};
    std::unordered_map<uint32_t, std::array<uint8_t, 32>> trusted_node_public_keys{};
    // Receiver-side revocation for sender-specific MAC/signature modes only.
    // Each receiver must receive fresh out-of-band revocation policy.
    std::unordered_set<uint32_t> revoked_sender_ids{};
    std::string runtime_profile{"edge_swarm"};
    // Optional durable replay state on trusted, single-writer local storage.
    std::string replay_ledger_path{};
    bool initialize_new_replay_ledger{false};
    // Optional distinct key for V2 journal integrity; not a rollback anchor.
    std::string replay_ledger_integrity_key{};
};

struct PacketAuthOutcome {
    PacketAuthResult result{PacketAuthResult::REJECTED};
    std::string reason{};

    [[nodiscard]] bool accepted() const {
        return result == PacketAuthResult::ACCEPTED;
    }
};

[[nodiscard]] std::string_view to_string(AuthMode mode);
[[nodiscard]] std::optional<AuthMode> parse_auth_mode(std::string_view value);
[[nodiscard]] std::string_view to_string(PacketAuthResult result);

// Exposed for reproducible, in-process measurements of the HMAC primitive.
using HmacDigest = std::array<uint8_t, 32>;
// For out-of-band key provisioning; do not derive production seeds from IDs.
[[nodiscard]] std::array<uint8_t, 32>
monocypherPublicKeyFromSeed(std::array<uint8_t, 32> secret_seed);
[[nodiscard]] HmacDigest hmacSha256Digest(std::string_view secret,
                                          const std::vector<uint8_t>& data);
[[nodiscard]] std::array<uint8_t, 32>
canonicalPayloadHash(const drone::swarm::EdgePeerPacket& packet);
[[nodiscard]] PacketAuthOutcome validatePacketAuthConfig(const PacketAuthConfig& config);
// Strict, transactional loading of independently provisioned 32-byte roots.
[[nodiscard]] PacketAuthOutcome loadPerNodeHmacProvisioning(std::istream& input,
                                                            PacketAuthConfig& config,
                                                            uint32_t expected_local_id);
[[nodiscard]] PacketAuthOutcome validateTrustEpoch(const drone::swarm::EdgePeerPacket& packet,
                                                   const PacketAuthConfig& config,
                                                   std::optional<uint64_t> now_ms = std::nullopt);
[[nodiscard]] PacketAuthOutcome
validateNonceOrSequence(const drone::swarm::EdgePeerPacket& packet,
                        std::optional<uint32_t> last_sequence_number);
[[nodiscard]] PacketAuthOutcome signPacket(drone::swarm::EdgePeerPacket& packet,
                                           const PacketAuthConfig& config);
[[nodiscard]] PacketAuthOutcome
verifyPacket(const drone::swarm::EdgePeerPacket& packet, const PacketAuthConfig& config,
             uint64_t now_ms, std::optional<uint32_t> last_sequence_number = std::nullopt,
             uint64_t receiver_uncertainty_ms = 0u);

} // namespace drone::security
