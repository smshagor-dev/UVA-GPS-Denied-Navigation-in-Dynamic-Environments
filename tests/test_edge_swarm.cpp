#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <numeric>
#include <sstream>
#include <vector>
#include <utility>

#include "swarm/EdgeConsensusManager.hpp"
#include "swarm/EdgePeerProtocol.hpp"
#include "swarm/SwarmStateCache.hpp"
#include "security/PeerPacketAuth.hpp"

using namespace drone::swarm;
using namespace drone::security;

namespace {

// Test fixtures use fixed positional packet fields for readability.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
EdgePeerPacket heartbeat(uint32_t sender_id, uint64_t timestamp_ms, uint32_t sequence_number) {
    EdgePeerPacket packet;
    packet.packet_type = EdgePacketType::HEARTBEAT;
    packet.sender_id = sender_id;
    packet.timestamp_ms = timestamp_ms;
    packet.sequence_number = sequence_number;
    packet.trust_epoch = 1;
    packet.source = "real";
    packet.ttl_ms = 1000;
    packet.auth_hook = "unit-test-auth-hook";
    packet.heartbeat = HeartbeatPayload{
        2, 0, 88.0, 0.96, 0.84, false, "nominal", "distributed_autonomy",
    };
    return packet;
}

// Test fixtures use fixed positional packet fields for readability.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
EdgePeerPacket consensus(uint32_t sender_id, uint64_t timestamp_ms, uint32_t sequence_number,
                         uint64_t epoch, ConsensusProposalType proposal) {
    EdgePeerPacket packet;
    packet.packet_type = EdgePacketType::CONSENSUS_STATE;
    packet.sender_id = sender_id;
    packet.timestamp_ms = timestamp_ms;
    packet.sequence_number = sequence_number;
    packet.trust_epoch = 1;
    packet.source = "real";
    packet.ttl_ms = 1000;
    packet.auth_hook = "unit-test-auth-hook";
    packet.consensus_state = ConsensusStatePayload{
        proposal, "quorum_pending", epoch, 2, false,
    };
    return packet;
}

// Test fixtures use fixed positional packet fields for readability.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
EdgePeerPacket emergency_corridor(uint32_t sender_id, uint64_t timestamp_ms,
                                  uint32_t sequence_number) {
    EdgePeerPacket packet;
    packet.packet_type = EdgePacketType::EMERGENCY_CORRIDOR;
    packet.sender_id = sender_id;
    packet.timestamp_ms = timestamp_ms;
    packet.sequence_number = sequence_number;
    packet.trust_epoch = 1;
    packet.source = "real";
    packet.ttl_ms = 1000;
    packet.auth_hook = "unit-test-auth-hook";
    packet.emergency_corridor = EmergencyCorridorPayload{
        Eigen::Vector3d{1.0, 2.0, 3.0},
        2.5,
        1000,
        "unit test emergency corridor",
    };
    return packet;
}

// Test fixtures use fixed positional packet fields for readability.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
EdgePeerPacket obstacle_digest(uint32_t sender_id, uint64_t timestamp_ms,
                               uint32_t sequence_number) {
    EdgePeerPacket packet;
    packet.packet_type = EdgePacketType::OBSTACLE_DIGEST;
    packet.sender_id = sender_id;
    packet.timestamp_ms = timestamp_ms;
    packet.sequence_number = sequence_number;
    packet.trust_epoch = 1;
    packet.source = "simulation";
    packet.ttl_ms = 1000;
    packet.auth_hook = "unit-test-auth-hook";
    packet.obstacle_digest = ObstacleDigestPayload{4, 7, 75, "digest-a1"};
    return packet;
}

bool equivalent_header(const EdgePeerPacket& lhs, const EdgePeerPacket& rhs) {
    return lhs.packet_type == rhs.packet_type && lhs.sender_id == rhs.sender_id &&
           lhs.timestamp_ms == rhs.timestamp_ms && lhs.sequence_number == rhs.sequence_number &&
           lhs.trust_epoch == rhs.trust_epoch && lhs.source == rhs.source &&
           lhs.ttl_ms == rhs.ttl_ms && lhs.auth_hook == rhs.auth_hook;
}

} // namespace

PacketAuthConfig auth_config(std::string profile = "edge_swarm") {
    PacketAuthConfig cfg;
    cfg.mode = AuthMode::HMAC_SHA256;
    cfg.shared_secret = "unit-test-shared-secret";
    cfg.trust_epoch = 1;
    cfg.max_clock_skew_ms = 2000;
    cfg.runtime_profile = std::move(profile);
    return cfg;
}

TEST(EdgePeerProtocol, ValidHeartbeatParse) {
    const auto wire = serialize_edge_packet_json(heartbeat(7, 1000, 1));
    const auto parsed = parse_edge_packet_json(wire);

    ASSERT_TRUE(parsed.ok) << parsed.error;
    EXPECT_EQ(parsed.packet.packet_type, EdgePacketType::HEARTBEAT);
    EXPECT_EQ(parsed.packet.sender_id, 7u);
    ASSERT_TRUE(parsed.packet.heartbeat.has_value());
    EXPECT_EQ(parsed.packet.source, "real");
}

TEST(EdgePeerProtocol, JsonEncodeDecodeGenericMode) {
    EdgeSerializationMetrics encode_metrics;
    const auto wire =
        serialize_edge_packet(heartbeat(7, 1000, 1), EdgeSerializationMode::JSON, &encode_metrics);
    EdgeSerializationMetrics decode_metrics;
    const auto parsed = parse_edge_packet(wire, EdgeSerializationMode::JSON, &decode_metrics);

    ASSERT_TRUE(parsed.ok) << parsed.error;
    EXPECT_EQ(parsed.packet.sender_id, 7u);
    EXPECT_EQ(encode_metrics.mode, EdgeSerializationMode::JSON);
    EXPECT_GT(encode_metrics.encoded_packet_size_bytes, 0u);
    EXPECT_GT(decode_metrics.deserialization_time_us, 0.0);
}

TEST(EdgePeerProtocol, CborEncodeDecodeHeartbeat) {
    EdgeSerializationMetrics metrics;
    const auto input = heartbeat(7, 1000, 1);
    const auto wire = serialize_edge_packet(input, EdgeSerializationMode::CBOR, &metrics);
    const auto parsed = parse_edge_packet_cbor(wire);

    ASSERT_TRUE(parsed.ok) << parsed.error;
    EXPECT_TRUE(equivalent_header(input, parsed.packet));
    if (!parsed.packet.heartbeat.has_value()) {
        ADD_FAILURE() << "Missing parsed heartbeat payload";
        return;
    }
    EXPECT_EQ(parsed.packet.heartbeat->peer_count, 2);
    EXPECT_LT(wire.size(), serialize_edge_packet_json(input).size());
    EXPECT_EQ(metrics.mode, EdgeSerializationMode::CBOR);
    EXPECT_LT(metrics.compression_ratio_vs_json, 1.0);
}

TEST(EdgePeerProtocol, MalformedCborRejected) {
    const std::vector<uint8_t> malformed{0x8A, 0x01, 0x00, 0x07};
    const auto parsed = parse_edge_packet_cbor(malformed);
    EXPECT_FALSE(parsed.ok);
}

TEST(EdgePeerProtocol, CborPacketEquivalenceObstacleDigest) {
    const auto input = obstacle_digest(8, 2000, 3);
    const auto wire = serialize_edge_packet_cbor(input);
    const auto parsed = parse_edge_packet_cbor(wire);

    ASSERT_TRUE(parsed.ok) << parsed.error;
    EXPECT_TRUE(equivalent_header(input, parsed.packet));
    if (!parsed.packet.obstacle_digest.has_value()) {
        ADD_FAILURE() << "Missing parsed obstacle digest";
        return;
    }
    EXPECT_EQ(parsed.packet.obstacle_digest->local_obstacle_count, 4);
    EXPECT_EQ(parsed.packet.obstacle_digest->digest_id, "digest-a1");
}

TEST(EdgePeerProtocol, SerializationModeSwitching) {
    const auto packet = consensus(9, 3000, 4, 12, ConsensusProposalType::EMERGENCY_REROUTE);
    const auto json_wire = serialize_edge_packet(packet, EdgeSerializationMode::JSON);
    const auto cbor_wire = serialize_edge_packet(packet, EdgeSerializationMode::CBOR);

    ASSERT_TRUE(parse_edge_packet(json_wire, EdgeSerializationMode::JSON).ok);
    ASSERT_TRUE(parse_edge_packet(cbor_wire, EdgeSerializationMode::CBOR).ok);
    EXPECT_NE(json_wire.size(), cbor_wire.size());
    EXPECT_EQ(parse_edge_serialization_mode("protobuf_placeholder"),
              EdgeSerializationMode::PROTOBUF_PLACEHOLDER);
}

TEST(EdgePeerProtocol, CborBoundedPacketEnforcement) {
    const auto packet = obstacle_digest(8, 2000, 3);
    const auto wire = serialize_edge_packet_cbor(packet);
    const auto validation = validate_edge_packet(
        packet, EdgePacketValidationOptions{2000, 0, false, wire.size() - 1, wire.size()});
    EXPECT_FALSE(validation.ok);
    EXPECT_EQ(validation.error, "packet exceeds max size");
}

TEST(EdgePeerProtocol, CborStalePacketRejectedByCache) {
    SwarmStateCache cache;
    const auto first = parse_edge_packet_cbor(serialize_edge_packet_cbor(heartbeat(7, 1000, 10)));
    ASSERT_TRUE(first.ok);
    ASSERT_TRUE(cache.observe_packet(first.packet, 1000).accepted);

    const auto stale = parse_edge_packet_cbor(serialize_edge_packet_cbor(heartbeat(7, 1100, 10)));
    ASSERT_TRUE(stale.ok);
    const auto observed = cache.observe_packet(stale.packet, 1100);
    EXPECT_FALSE(observed.accepted);
    EXPECT_EQ(observed.reason, "stale sequence number");
}

TEST(EdgePeerProtocol, MalformedPacketRejected) {
    const auto parsed = parse_edge_packet_json("\"packet_type\":\"heartbeat\"");
    EXPECT_FALSE(parsed.ok);
    EXPECT_EQ(parsed.error, "malformed packet");
}

TEST(EdgePeerProtocol, JsonVsCborBenchmarkSamples) {
    const std::array<EdgePeerPacket, 3> packets{
        heartbeat(7, 1000, 1),
        obstacle_digest(8, 1000, 1),
        consensus(9, 1000, 1, 3, ConsensusProposalType::COLLECTIVE_HALT),
    };

    for (const auto& packet : packets) {
        EdgeSerializationMetrics json_metrics;
        EdgeSerializationMetrics cbor_metrics;
        const auto json_wire =
            serialize_edge_packet(packet, EdgeSerializationMode::JSON, &json_metrics);
        const auto cbor_wire =
            serialize_edge_packet(packet, EdgeSerializationMode::CBOR, &cbor_metrics);

        ASSERT_TRUE(parse_edge_packet(json_wire, EdgeSerializationMode::JSON).ok);
        ASSERT_TRUE(parse_edge_packet(cbor_wire, EdgeSerializationMode::CBOR).ok);
        EXPECT_LT(cbor_wire.size(), json_wire.size());
        std::cout << "[edge_swarm serialization benchmark] type=" << to_string(packet.packet_type)
                  << " json_bytes=" << json_wire.size() << " cbor_bytes=" << cbor_wire.size()
                  << " cbor_vs_json=" << cbor_metrics.compression_ratio_vs_json
                  << " encode_us=" << cbor_metrics.serialization_time_us << "\n";
    }
}

TEST(EdgePeerProtocol, UnknownPacketTypeRejected) {
    const auto parsed =
        parse_edge_packet_json("{\"packet_type\":\"mystery\",\"sender_id\":7,\"timestamp_ms\":1000,"
                               "\"sequence_number\":1,\"trust_epoch\":1,\"source\":\"real\","
                               "\"ttl_ms\":1000,\"payload\":{}}");
    EXPECT_FALSE(parsed.ok);
    EXPECT_EQ(parsed.error, "unknown packet_type");
}

TEST(EdgePeerProtocol, ExpiredPacketRejected) {
    const auto result = validate_edge_packet(heartbeat(7, 1000, 1),
                                             EdgePacketValidationOptions{2501, 0, false, 1400});
    EXPECT_FALSE(result.ok);
    EXPECT_EQ(result.error, "packet expired");
}

TEST(EdgePeerProtocol, OversizedPacketRejected) {
    auto packet = heartbeat(7, 1000, 1);
    packet.auth_hook = std::string(2048, 'x');
    const auto result =
        validate_edge_packet(packet, EdgePacketValidationOptions{1000, 0, false, 256});
    EXPECT_FALSE(result.ok);
    EXPECT_EQ(result.error, "packet exceeds max size");
}

TEST(EdgePeerProtocol, StaleSequenceRejected) {
    SwarmStateCache cache;
    ASSERT_TRUE(cache.observe_packet(heartbeat(7, 1000, 10), 1000).accepted);

    const auto observed = cache.observe_packet(heartbeat(7, 1100, 10), 1100);
    EXPECT_FALSE(observed.accepted);
    EXPECT_EQ(observed.reason, "stale sequence number");
}

TEST(PeerPacketAuth, RevokedSenderRejectedDespiteValidPerNodeHmac) {
    auto alice = auth_config();
    alice.mode = AuthMode::PER_NODE_HMAC_SHA256;
    alice.local_node_id = 7u;
    alice.local_signing_secret = std::string(32, 'A');
    auto bob = alice;
    bob.local_node_id = 8u;
    bob.local_signing_secret = std::string(32, 'B');

    auto receiver = auth_config();
    receiver.mode = AuthMode::PER_NODE_HMAC_SHA256;
    receiver.trusted_node_secrets.emplace(7u, std::string(32, 'A'));
    receiver.trusted_node_secrets.emplace(8u, std::string(32, 'B'));

    auto alice_packet = heartbeat(7, 1000, 1);
    auto bob_packet = heartbeat(8, 1000, 1);
    ASSERT_TRUE(signPacket(alice_packet, alice).accepted());
    ASSERT_TRUE(signPacket(bob_packet, bob).accepted());
    const auto initially_trusted = verifyPacket(alice_packet, receiver, 1000);
    EXPECT_EQ(initially_trusted.result, PacketAuthResult::ACCEPTED);
    receiver.revoked_sender_ids.insert(7u);
    const auto revoked = verifyPacket(alice_packet, receiver, 1000);
    EXPECT_EQ(revoked.result, PacketAuthResult::UNTRUSTED_SENDER);
    EXPECT_EQ(verifyPacket(bob_packet, receiver, 1000).result, PacketAuthResult::ACCEPTED);

    alice.revoked_sender_ids.insert(7u);
    auto future = heartbeat(7, 1000, 2);
    const auto signing = signPacket(future, alice);
    EXPECT_EQ(signing.result, PacketAuthResult::UNTRUSTED_SENDER);
}

TEST(PeerPacketAuth, RevokedSenderRejectedDespiteValidPublicSignature) {
    std::array<uint8_t, 32> seed_a{};
    std::array<uint8_t, 32> seed_b{};
    seed_a.fill(11u);
    seed_b.fill(19u);

    auto sender = auth_config();
    sender.mode = AuthMode::MONOCYPHER_EDDSA_BLAKE2B;
    sender.local_node_id = 7u;
    sender.local_eddsa_seed = seed_a;
    auto peer = sender;
    peer.local_node_id = 8u;
    peer.local_eddsa_seed = seed_b;

    auto receiver = auth_config();
    receiver.mode = AuthMode::MONOCYPHER_EDDSA_BLAKE2B;
    receiver.trusted_node_public_keys.emplace(7u, monocypherPublicKeyFromSeed(seed_a));
    receiver.trusted_node_public_keys.emplace(8u, monocypherPublicKeyFromSeed(seed_b));
    auto first = heartbeat(7, 1000, 1);
    auto second = heartbeat(8, 1000, 1);
    ASSERT_TRUE(signPacket(first, sender).accepted());
    ASSERT_TRUE(signPacket(second, peer).accepted());
    receiver.revoked_sender_ids.insert(7u);
    const auto blocked = verifyPacket(first, receiver, 1000);
    EXPECT_EQ(blocked.result, PacketAuthResult::UNTRUSTED_SENDER);
    EXPECT_EQ(verifyPacket(second, receiver, 1000).result, PacketAuthResult::ACCEPTED);
}

TEST(PeerPacketAuth, PublicKeyReplacementRejectsOldKeyAndOldEpoch) {
    std::array<uint8_t, 32> old_seed{};
    std::array<uint8_t, 32> new_seed{};
    old_seed.fill(11u);
    new_seed.fill(47u);
    auto sender = auth_config();
    sender.mode = AuthMode::MONOCYPHER_EDDSA_BLAKE2B;
    sender.local_node_id = 7u;
    sender.local_eddsa_seed = old_seed;
    auto receiver = auth_config();
    receiver.mode = AuthMode::MONOCYPHER_EDDSA_BLAKE2B;
    receiver.trusted_node_public_keys.emplace(7u, monocypherPublicKeyFromSeed(old_seed));

    auto previous = heartbeat(7, 1000, 1);
    ASSERT_TRUE(signPacket(previous, sender).accepted());
    EXPECT_EQ(verifyPacket(previous, receiver, 1000).result, PacketAuthResult::ACCEPTED);

    receiver.trust_epoch = 2;
    receiver.trusted_node_public_keys.at(7u) = monocypherPublicKeyFromSeed(new_seed);
    const auto stale = verifyPacket(previous, receiver, 1000);
    EXPECT_EQ(stale.result, PacketAuthResult::INVALID_SIGNATURE);

    auto rotated = heartbeat(7, 1000, 2);
    rotated.trust_epoch = 2;
    ASSERT_TRUE(signPacket(rotated, sender).accepted());
    const auto wrong_key = verifyPacket(rotated, receiver, 1000);
    EXPECT_EQ(wrong_key.result, PacketAuthResult::INVALID_SIGNATURE);

    sender.trust_epoch = 2;
    sender.local_eddsa_seed = new_seed;
    ASSERT_TRUE(signPacket(rotated, sender).accepted());
    EXPECT_EQ(verifyPacket(rotated, receiver, 1000).result, PacketAuthResult::ACCEPTED);
}

TEST(PeerPacketAuth, PublicKeyModeParsesAndDisplaysCorrectly) {
    EXPECT_EQ(to_string(AuthMode::MONOCYPHER_EDDSA_BLAKE2B), "monocypher_eddsa_blake2b");
    const auto parsed = parse_auth_mode("monocypher_eddsa_blake2b");
    ASSERT_TRUE(parsed.has_value());
    EXPECT_EQ(parsed.value_or(AuthMode::NONE), AuthMode::MONOCYPHER_EDDSA_BLAKE2B);
}

TEST(PeerPacketAuth, MonocypherPublicKeyVerifiesTwoIndependentSenders) {
    std::array<uint8_t, 32> seed_a{};
    std::array<uint8_t, 32> seed_b{};
    seed_a.fill(11u);
    seed_b.fill(19u);
    auto sender_a = auth_config();
    sender_a.mode = AuthMode::MONOCYPHER_EDDSA_BLAKE2B;
    sender_a.local_node_id = 7;
    sender_a.local_eddsa_seed = seed_a;
    auto sender_b = sender_a;
    sender_b.local_node_id = 8;
    sender_b.local_eddsa_seed = seed_b;

    auto receiver = auth_config();
    receiver.mode = AuthMode::MONOCYPHER_EDDSA_BLAKE2B;
    receiver.trusted_node_public_keys.emplace(7u, monocypherPublicKeyFromSeed(seed_a));
    receiver.trusted_node_public_keys.emplace(8u, monocypherPublicKeyFromSeed(seed_b));

    auto first = heartbeat(7, 1000, 1);
    auto second = heartbeat(8, 1000, 1);
    ASSERT_TRUE(signPacket(first, sender_a).accepted());
    ASSERT_TRUE(signPacket(second, sender_b).accepted());
    EXPECT_EQ(verifyPacket(first, receiver, 1000).result, PacketAuthResult::ACCEPTED);
    EXPECT_EQ(verifyPacket(second, receiver, 1000).result, PacketAuthResult::ACCEPTED);
    const auto replay = verifyPacket(first, receiver, 1000, 1);
    EXPECT_EQ(replay.result, PacketAuthResult::REPLAY_DETECTED);
}

TEST(PeerPacketAuth, MonocypherPublicKeyRejectsImpersonationAndTampering) {
    std::array<uint8_t, 32> seed_a{};
    std::array<uint8_t, 32> seed_b{};
    seed_a.fill(11u);
    seed_b.fill(19u);
    auto attacker = auth_config();
    attacker.mode = AuthMode::MONOCYPHER_EDDSA_BLAKE2B;
    attacker.local_node_id = 7;
    attacker.local_eddsa_seed = seed_a;
    auto verifier = auth_config();
    verifier.mode = AuthMode::MONOCYPHER_EDDSA_BLAKE2B;
    verifier.trusted_node_public_keys.emplace(7u, monocypherPublicKeyFromSeed(seed_a));
    verifier.trusted_node_public_keys.emplace(8u, monocypherPublicKeyFromSeed(seed_b));

    auto impersonation = heartbeat(8, 1000, 1);
    const auto rejected = signPacket(impersonation, attacker);
    EXPECT_EQ(rejected.result, PacketAuthResult::UNTRUSTED_SENDER);

    auto signed_packet = heartbeat(7, 1000, 2);
    ASSERT_TRUE(signPacket(signed_packet, attacker).accepted());
    signed_packet.sender_id = 8;
    const auto identity_change = verifyPacket(signed_packet, verifier, 1000);
    EXPECT_EQ(identity_change.result, PacketAuthResult::INVALID_SIGNATURE);
    signed_packet.sender_id = 7;
    signed_packet.sequence_number = 3;
    const auto payload_change = verifyPacket(signed_packet, verifier, 1000);
    EXPECT_EQ(payload_change.result, PacketAuthResult::INVALID_SIGNATURE);
}

TEST(PeerPacketAuth, MonocypherPublicKeyRejectsMalformedSignatureBytes) {
    std::array<uint8_t, 32> seed{};
    seed.fill(37u);
    auto sender = auth_config();
    sender.mode = AuthMode::MONOCYPHER_EDDSA_BLAKE2B;
    sender.local_node_id = 7u;
    sender.local_eddsa_seed = seed;

    auto receiver = auth_config();
    receiver.mode = AuthMode::MONOCYPHER_EDDSA_BLAKE2B;
    receiver.trusted_node_public_keys.emplace(7u, monocypherPublicKeyFromSeed(seed));

    auto packet = heartbeat(7, 1000, 1);
    ASSERT_TRUE(signPacket(packet, sender).accepted());
    EXPECT_EQ(verifyPacket(packet, receiver, 1000).result, PacketAuthResult::ACCEPTED);

    packet.auth_hook = "monocypher_eddsa_blake2b:gg";
    const auto malformed = verifyPacket(packet, receiver, 1000);
    EXPECT_EQ(malformed.result, PacketAuthResult::INVALID_SIGNATURE);

    packet.auth_hook = "monocypher_eddsa_blake2b:01";
    const auto truncated = verifyPacket(packet, receiver, 1000);
    EXPECT_EQ(truncated.result, PacketAuthResult::INVALID_SIGNATURE);
}

TEST(PeerPacketAuth, MonocypherPublicKeyRejectsDowngradeAndUnknownPeers) {
    std::array<uint8_t, 32> seed{};
    seed.fill(11u);
    auto signing = auth_config();
    signing.mode = AuthMode::MONOCYPHER_EDDSA_BLAKE2B;
    signing.local_node_id = 7;
    signing.local_eddsa_seed = seed;
    auto receiver = auth_config();
    receiver.mode = AuthMode::MONOCYPHER_EDDSA_BLAKE2B;

    auto packet = heartbeat(7, 1000, 1);
    const auto missing = signPacket(packet, receiver);
    EXPECT_EQ(missing.result, PacketAuthResult::UNTRUSTED_SENDER);
    ASSERT_TRUE(signPacket(packet, signing).accepted());
    const auto unknown = verifyPacket(packet, receiver, 1000);
    EXPECT_EQ(unknown.result, PacketAuthResult::UNTRUSTED_SENDER);

    receiver.trusted_node_public_keys.emplace(7u, monocypherPublicKeyFromSeed(seed));
    EXPECT_EQ(verifyPacket(packet, receiver, 1000).result, PacketAuthResult::ACCEPTED);
    auto legacy = auth_config();
    auto old_packet = heartbeat(7, 1000, 2);
    ASSERT_TRUE(signPacket(old_packet, legacy).accepted());
    const auto downgrade = verifyPacket(old_packet, receiver, 1000);
    EXPECT_EQ(downgrade.result, PacketAuthResult::INVALID_SIGNATURE);
    const auto reverse = verifyPacket(packet, legacy, 1000);
    EXPECT_EQ(reverse.result, PacketAuthResult::INVALID_SIGNATURE);
}

TEST(PeerPacketAuth, PerNodeModeParsesAndDisplaysCorrectly) {
    EXPECT_EQ(to_string(AuthMode::PER_NODE_HMAC_SHA256), "hmac_sha256_per_node");
    const auto mode = parse_auth_mode("hmac_sha256_per_node");
    ASSERT_TRUE(mode.has_value());
    EXPECT_EQ(mode.value_or(AuthMode::NONE), AuthMode::PER_NODE_HMAC_SHA256);
    EXPECT_EQ(to_string(PacketAuthResult::UNTRUSTED_SENDER), "untrusted_sender");
}

TEST(PeerPacketAuth, PerNodeHmacAcceptsProvisionedIndependentSenders) {
    auto first_sender = auth_config();
    first_sender.mode = AuthMode::PER_NODE_HMAC_SHA256;
    first_sender.local_node_id = 7;
    first_sender.local_signing_secret = std::string(32, 'A');

    auto second_sender = first_sender;
    second_sender.local_node_id = 8;
    second_sender.local_signing_secret = std::string(32, 'B');

    auto receiver = auth_config();
    receiver.mode = AuthMode::PER_NODE_HMAC_SHA256;
    receiver.trusted_node_secrets.emplace(7u, std::string(32, 'A'));
    receiver.trusted_node_secrets.emplace(8u, std::string(32, 'B'));

    auto first = heartbeat(7, 1000, 1);
    auto second = heartbeat(8, 1000, 1);
    ASSERT_TRUE(signPacket(first, first_sender).accepted());
    ASSERT_TRUE(signPacket(second, second_sender).accepted());
    EXPECT_EQ(verifyPacket(first, receiver, 1000).result, PacketAuthResult::ACCEPTED);
    EXPECT_EQ(verifyPacket(second, receiver, 1000).result, PacketAuthResult::ACCEPTED);
    const auto replay = verifyPacket(first, receiver, 1000, 1);
    EXPECT_EQ(replay.result, PacketAuthResult::REPLAY_DETECTED);
}

TEST(PeerPacketAuth, PerNodeHmacRejectsInsiderSenderSubstitution) {
    auto attacker = auth_config();
    attacker.mode = AuthMode::PER_NODE_HMAC_SHA256;
    attacker.local_node_id = 7;
    attacker.local_signing_secret = std::string(32, 'A');

    auto receiver = auth_config();
    receiver.mode = AuthMode::PER_NODE_HMAC_SHA256;
    receiver.trusted_node_secrets.emplace(7u, std::string(32, 'A'));
    receiver.trusted_node_secrets.emplace(8u, std::string(32, 'B'));

    auto claimed_peer = heartbeat(8, 1000, 1);
    EXPECT_EQ(signPacket(claimed_peer, attacker).result, PacketAuthResult::UNTRUSTED_SENDER);

    auto signed_as_attacker = heartbeat(7, 1000, 2);
    ASSERT_TRUE(signPacket(signed_as_attacker, attacker).accepted());
    signed_as_attacker.sender_id = 8;
    EXPECT_EQ(verifyPacket(signed_as_attacker, receiver, 1000).result,
              PacketAuthResult::INVALID_SIGNATURE);
}

TEST(PeerPacketAuth, PerNodeHmacHasNoSharedKeyOrUnsignedFallback) {
    auto sender = auth_config();
    sender.mode = AuthMode::PER_NODE_HMAC_SHA256;
    sender.local_node_id = 7;
    sender.local_signing_secret = std::string(32, 'A');

    auto receiver = auth_config("simulation");
    receiver.mode = AuthMode::PER_NODE_HMAC_SHA256;
    receiver.trusted_node_secrets.emplace(7u, std::string(32, 'A'));
    receiver.allow_unsigned_in_simulation = true;
    auto packet = heartbeat(7, 1000, 1);
    packet.source = "simulation";
    const auto unsigned_result = verifyPacket(packet, receiver, 1000);
    EXPECT_EQ(unsigned_result.result, PacketAuthResult::INVALID_SIGNATURE);
    ASSERT_TRUE(signPacket(packet, sender).accepted());
    EXPECT_EQ(verifyPacket(packet, receiver, 1000).result, PacketAuthResult::ACCEPTED);

    auto legacy = auth_config();
    auto legacy_packet = heartbeat(7, 1000, 2);
    ASSERT_TRUE(signPacket(legacy_packet, legacy).accepted());
    const auto downgrade = verifyPacket(legacy_packet, receiver, 1000);
    EXPECT_EQ(downgrade.result, PacketAuthResult::INVALID_SIGNATURE);
    const auto legacy_verification = verifyPacket(packet, legacy, 1000);
    EXPECT_EQ(legacy_verification.result, PacketAuthResult::INVALID_SIGNATURE);
}

TEST(PeerPacketAuth, PerNodeHmacRejectsUnknownAndWrongKeys) {
    auto sender = auth_config();
    sender.mode = AuthMode::PER_NODE_HMAC_SHA256;
    sender.local_node_id = 7;
    sender.local_signing_secret = std::string(32, 'A');

    auto receiver = auth_config();
    receiver.mode = AuthMode::PER_NODE_HMAC_SHA256;
    auto packet = heartbeat(7, 1000, 1);
    ASSERT_TRUE(signPacket(packet, sender).accepted());
    const auto unknown_sender = verifyPacket(packet, receiver, 1000);
    EXPECT_EQ(unknown_sender.result, PacketAuthResult::UNTRUSTED_SENDER);
    receiver.trusted_node_secrets.emplace(7u, std::string(32, 'B'));
    const auto wrong_key = verifyPacket(packet, receiver, 1000);
    EXPECT_EQ(wrong_key.result, PacketAuthResult::INVALID_SIGNATURE);
    receiver.trusted_node_secrets.at(7u) = std::string(32, 'A');
    EXPECT_EQ(verifyPacket(packet, receiver, 1000).result, PacketAuthResult::ACCEPTED);
}

TEST(PeerPacketAuth, PerNodeHmacRejectsMissingOrWeakSigningKey) {
    auto sender = auth_config();
    sender.mode = AuthMode::PER_NODE_HMAC_SHA256;
    sender.local_node_id = 7;
    auto packet = heartbeat(7, 1000, 1);
    EXPECT_EQ(signPacket(packet, sender).result, PacketAuthResult::MISSING_SIGNATURE);
    sender.local_signing_secret = "short";
    EXPECT_EQ(signPacket(packet, sender).result, PacketAuthResult::MISSING_SIGNATURE);
    sender.local_signing_secret = std::string(32, 'A');
    EXPECT_EQ(signPacket(packet, sender).result, PacketAuthResult::ACCEPTED);
}

TEST(PeerPacketAuth, EpochDerivedKeyMatchesIndependentKnownAnswer) {
    auto cfg = auth_config();
    cfg.mode = AuthMode::PER_NODE_HMAC_SHA256;
    cfg.local_node_id = 7;
    cfg.local_signing_secret = std::string(32, 'A');
    cfg.trust_epoch = 2;
    cfg.derive_per_node_epoch_keys = true;
    auto packet = heartbeat(7, 10000, 1);
    packet.trust_epoch = 2;
    ASSERT_TRUE(signPacket(packet, cfg).accepted());
    // HKDF-SHA256 vector generated independently with Python hmac/hashlib and
    // struct.pack(">IQ", 7, 2), using the documented salt and info label.
    constexpr std::array<uint8_t, 32> expected{0x22, 0xd5, 0xda, 0xff, 0xea, 0x5a, 0x7f, 0x1f,
                                               0xf6, 0x22, 0x77, 0xc6, 0x3f, 0x7e, 0x2a, 0x25,
                                               0x87, 0x05, 0x96, 0xc9, 0xd1, 0x4f, 0x5b, 0x92,
                                               0x90, 0xf3, 0x1f, 0xe2, 0xa8, 0x69, 0xdb, 0xe1};
    auto direct = cfg;
    direct.derive_per_node_epoch_keys = false;
    direct.local_signing_secret =
        std::string(reinterpret_cast<const char*>(expected.data()), expected.size());
    auto direct_packet = packet;
    ASSERT_TRUE(signPacket(direct_packet, direct).accepted());
    EXPECT_EQ(packet.auth_hook.substr(packet.auth_hook.find(':') + 1u),
              direct_packet.auth_hook.substr(direct_packet.auth_hook.find(':') + 1u));
    direct.trusted_node_secrets.emplace(7u, direct.local_signing_secret);
    EXPECT_EQ(verifyPacket(packet, direct, 10000).result, PacketAuthResult::INVALID_SIGNATURE);
}

TEST(PeerPacketAuth, BoundedPreviousEpochAdmissionCannotRollBackSenderLedger) {
    auto sender = auth_config();
    sender.mode = AuthMode::PER_NODE_HMAC_SHA256;
    sender.local_node_id = 7;
    sender.local_signing_secret = std::string(32, 'A');
    sender.derive_per_node_epoch_keys = true;
    auto receiver = sender;
    receiver.local_node_id = 9;
    receiver.local_signing_secret = std::string(32, 'C');
    receiver.trust_epoch = 2;
    receiver.previous_epoch_accept_until_ms = 10020;
    receiver.trusted_node_secrets.emplace(7u, std::string(32, 'A'));
    receiver.trusted_node_secrets.emplace(8u, std::string(32, 'B'));
    ASSERT_TRUE(validatePacketAuthConfig(receiver).accepted());
    auto old = heartbeat(7, 10000, 1);
    auto old_next = heartbeat(7, 10000, 2);
    ASSERT_TRUE(signPacket(old, sender).accepted());
    ASSERT_TRUE(signPacket(old_next, sender).accepted());
    EXPECT_TRUE(verifyPacket(old, receiver, 10020).accepted());
    EXPECT_EQ(verifyPacket(old, receiver, 10021).result, PacketAuthResult::STALE_EPOCH);
    SwarmStateCache cache;
    cache.configure_freshness({receiver.max_clock_skew_ms, receiver.max_packet_ttl_ms});
    ASSERT_TRUE(verifyPacket(old, receiver, 10000).accepted());
    ASSERT_TRUE(cache.observe_packet(old, 10000).accepted);
    EXPECT_FALSE(cache.observe_packet(old, 10000).accepted);
    sender.trust_epoch = 2;
    auto current = heartbeat(7, 10000, 0);
    current.trust_epoch = 2;
    ASSERT_TRUE(signPacket(current, sender).accepted());
    ASSERT_TRUE(verifyPacket(current, receiver, 10000).accepted());
    ASSERT_TRUE(cache.observe_packet(current, 10000).accepted);
    ASSERT_TRUE(verifyPacket(old_next, receiver, 10000).accepted());
    EXPECT_FALSE(cache.observe_packet(old_next, 10000).accepted);
    EXPECT_EQ(cache.last_sequence_number(7).value_or(1), 0u);
    const auto state = cache.peer_state(7);
    ASSERT_TRUE(state.has_value());
    EXPECT_EQ(state.value_or(CachedPeerState{}).trust_epoch, 2u);
    auto impersonator = sender;
    impersonator.local_node_id = 8; // Still holds only sender 7's root.
    auto forged = heartbeat(8, 10000, 1);
    forged.trust_epoch = 2;
    ASSERT_TRUE(signPacket(forged, impersonator).accepted());
    EXPECT_EQ(verifyPacket(forged, receiver, 10000).result, PacketAuthResult::INVALID_SIGNATURE);
    receiver.revoked_sender_ids.insert(7);
    EXPECT_EQ(verifyPacket(current, receiver, 10000).result, PacketAuthResult::UNTRUSTED_SENDER);
    EXPECT_EQ(verifyPacket(old, receiver, 10000).result, PacketAuthResult::UNTRUSTED_SENDER);
}

TEST(PeerPacketAuth, PerNodeProvisioningRejectsReuseAndIsTransactional) {
    auto cfg = auth_config();
    cfg.mode = AuthMode::PER_NODE_HMAC_SHA256;
    cfg.derive_per_node_epoch_keys = true;
    const auto local = std::string("local 7 ") + std::string(64, 'a') + "\n";
    const auto peer = std::string("peer 8 ") + std::string(64, 'b') + "\n";
    std::istringstream valid(local + peer + "revoke 12\n");
    ASSERT_TRUE(loadPerNodeHmacProvisioning(valid, cfg, 7).accepted());
    EXPECT_EQ(cfg.local_node_id, 7u);
    EXPECT_EQ(cfg.local_signing_secret.size(), 32u);
    EXPECT_EQ(cfg.trusted_node_secrets.size(), 1u);
    EXPECT_TRUE(cfg.revoked_sender_ids.contains(12));
    auto previous = cfg;
    std::istringstream reused(local + "peer 8 " + std::string(64, 'a') + "\n");
    EXPECT_FALSE(loadPerNodeHmacProvisioning(reused, cfg, 7).accepted());
    std::istringstream duplicated(local + peer + peer);
    EXPECT_FALSE(loadPerNodeHmacProvisioning(duplicated, cfg, 7).accepted());
    std::istringstream revoked_local(local + peer + "revoke 7\n");
    EXPECT_FALSE(loadPerNodeHmacProvisioning(revoked_local, cfg, 7).accepted());
    EXPECT_EQ(cfg.local_signing_secret, previous.local_signing_secret);
    EXPECT_EQ(cfg.trusted_node_secrets, previous.trusted_node_secrets);
    EXPECT_EQ(cfg.revoked_sender_ids, previous.revoked_sender_ids);
}

TEST(EdgePeerProtocol, OutboundSequenceExhaustionNeverWraps) {
    std::atomic<uint64_t> counter{std::numeric_limits<uint32_t>::max() - 1u};
    EXPECT_EQ(reserve_edge_sequence(counter), std::numeric_limits<uint32_t>::max());
    EXPECT_EQ(reserve_edge_sequence(counter), 0u);
    EXPECT_EQ(reserve_edge_sequence(counter), 0u);
    EXPECT_EQ(counter.load(), std::numeric_limits<uint32_t>::max());
}

TEST(PeerPacketAuth, HmacSignedPacketVerifies) {
    auto packet = heartbeat(7, 1000, 1);
    auto cfg = auth_config();
    ASSERT_TRUE(signPacket(packet, cfg).accepted());

    const auto verified = verifyPacket(packet, cfg, 1000);
    EXPECT_EQ(verified.result, PacketAuthResult::ACCEPTED);
}

TEST(PeerPacketAuth, TamperedPayloadRejected) {
    auto packet = heartbeat(7, 1000, 1);
    auto cfg = auth_config();
    ASSERT_TRUE(signPacket(packet, cfg).accepted());
    if (!packet.heartbeat.has_value()) {
        ADD_FAILURE() << "Missing heartbeat fixture payload";
        return;
    }
    packet.heartbeat->battery_pct = 12.0;

    const auto verified = verifyPacket(packet, cfg, 1000);
    EXPECT_EQ(verified.result, PacketAuthResult::INVALID_SIGNATURE);
}

TEST(PeerPacketAuth, TamperedSenderRejected) {
    auto packet = heartbeat(7, 1000, 1);
    auto cfg = auth_config();
    ASSERT_TRUE(signPacket(packet, cfg).accepted());
    packet.sender_id = 8;

    const auto verified = verifyPacket(packet, cfg, 1000);
    EXPECT_EQ(verified.result, PacketAuthResult::INVALID_SIGNATURE);
}

TEST(PeerPacketAuth, MissingSignatureRejectedInEdgeSwarm) {
    auto packet = heartbeat(7, 1000, 1);
    packet.auth_hook = "unsigned";

    const auto verified = verifyPacket(packet, auth_config("edge_swarm"), 1000);
    EXPECT_EQ(verified.result, PacketAuthResult::MISSING_SIGNATURE);
}

TEST(PeerPacketAuth, UnsignedAllowedOnlyInSimulationWhenConfigured) {
    auto packet = heartbeat(7, 1000, 1);
    packet.source = "simulation";
    packet.auth_hook = "unsigned";
    auto cfg = auth_config("simulation");
    cfg.mode = AuthMode::NONE;
    cfg.allow_unsigned_in_simulation = true;
    EXPECT_EQ(verifyPacket(packet, cfg, 1000).result, PacketAuthResult::ACCEPTED);

    cfg.runtime_profile = "edge_swarm";
    EXPECT_EQ(verifyPacket(packet, cfg, 1000).result, PacketAuthResult::MISSING_SIGNATURE);
}

TEST(PeerPacketAuth, StaleTrustEpochRejected) {
    auto packet = heartbeat(7, 1000, 1);
    auto cfg = auth_config();
    ASSERT_TRUE(signPacket(packet, cfg).accepted());
    packet.trust_epoch = 2;

    EXPECT_EQ(verifyPacket(packet, cfg, 1000).result, PacketAuthResult::INVALID_SIGNATURE);
    ASSERT_TRUE(signPacket(packet, cfg).accepted());
    EXPECT_EQ(verifyPacket(packet, cfg, 1000).result, PacketAuthResult::STALE_EPOCH);
}

TEST(PeerPacketAuth, InvalidMacDoesNotClassifyReceiverPolicy) {
    auto cfg = auth_config();
    auto packet = heartbeat(7, 10000, 1);
    ASSERT_TRUE(signPacket(packet, cfg).accepted());
    packet.sequence_number = 2;
    packet.trust_epoch = 2;
    packet.ttl_ms = 0;
    EXPECT_EQ(verifyPacket(packet, cfg, 10000).result, PacketAuthResult::INVALID_SIGNATURE);
    packet.ttl_ms = 1000;
    packet.timestamp_ms = 1;
    EXPECT_EQ(verifyPacket(packet, cfg, 10000).result, PacketAuthResult::INVALID_SIGNATURE);
    packet.timestamp_ms = 20000;
    EXPECT_EQ(verifyPacket(packet, cfg, 10000).result, PacketAuthResult::INVALID_SIGNATURE);
}

TEST(PeerPacketAuth, StaleSequenceRejected) {
    auto packet = heartbeat(7, 1000, 10);
    auto cfg = auth_config();
    ASSERT_TRUE(signPacket(packet, cfg).accepted());

    EXPECT_EQ(verifyPacket(packet, cfg, 1000, 10).result, PacketAuthResult::REPLAY_DETECTED);
}

TEST(PeerPacketAuth, FutureTimestampBoundDoesNotGrowWithTtl) {
    auto packet = heartbeat(7, 4000, 1);
    auto cfg = auth_config();
    packet.ttl_ms = 5000;
    ASSERT_TRUE(signPacket(packet, cfg).accepted());
    EXPECT_EQ(verifyPacket(packet, cfg, 2000).result, PacketAuthResult::ACCEPTED);
    EXPECT_EQ(verifyPacket(packet, cfg, 1999).result, PacketAuthResult::FUTURE_TIMESTAMP);
}

TEST(PeerPacketAuth, SenderControlledTtlHasAnUpperBound) {
    auto packet = heartbeat(7, 1000, 1);
    auto cfg = auth_config();
    packet.ttl_ms = cfg.max_packet_ttl_ms + 1;
    ASSERT_TRUE(signPacket(packet, cfg).accepted());
    EXPECT_EQ(verifyPacket(packet, cfg, 1000).result, PacketAuthResult::INVALID_TTL);
    packet.ttl_ms = 0;
    ASSERT_TRUE(signPacket(packet, cfg).accepted());
    EXPECT_EQ(verifyPacket(packet, cfg, 1000).result, PacketAuthResult::INVALID_TTL);
}

TEST(PeerPacketAuth, StaleTimestampBoundary) {
    auto packet = heartbeat(7, 1000, 1);
    auto cfg = auth_config();
    ASSERT_TRUE(signPacket(packet, cfg).accepted());
    EXPECT_EQ(verifyPacket(packet, cfg, 4000).result, PacketAuthResult::ACCEPTED);
    EXPECT_EQ(verifyPacket(packet, cfg, 4001).result, PacketAuthResult::STALE_TIMESTAMP);
}

TEST(PeerPacketAuth, ZeroClockSkewIsStrictNotDisabled) {
    auto packet = heartbeat(7, 1000, 1);
    auto cfg = auth_config();
    cfg.max_clock_skew_ms = 0;
    ASSERT_TRUE(signPacket(packet, cfg).accepted());
    EXPECT_EQ(verifyPacket(packet, cfg, 1000).result, PacketAuthResult::ACCEPTED);
    EXPECT_EQ(verifyPacket(packet, cfg, 999).result, PacketAuthResult::FUTURE_TIMESTAMP);
    EXPECT_EQ(verifyPacket(packet, cfg, 2001).result, PacketAuthResult::STALE_TIMESTAMP);
}

TEST(PeerPacketAuth, AuthenticateBeforeClassifyingReplay) {
    auto packet = heartbeat(7, 1000, 10);
    auto cfg = auth_config();
    ASSERT_TRUE(signPacket(packet, cfg).accepted());
    packet.sender_id = 8;
    EXPECT_EQ(verifyPacket(packet, cfg, 1000, 10).result, PacketAuthResult::INVALID_SIGNATURE);
}

TEST(PeerPacketAuth, ValidReorderedPacketRejectedByStrictSequence) {
    auto older = heartbeat(7, 1000, 10);
    auto newer = heartbeat(7, 1001, 11);
    auto cfg = auth_config();
    ASSERT_TRUE(signPacket(older, cfg).accepted());
    ASSERT_TRUE(signPacket(newer, cfg).accepted());
    EXPECT_EQ(verifyPacket(newer, cfg, 1001, 10).result, PacketAuthResult::ACCEPTED);
    EXPECT_EQ(verifyPacket(older, cfg, 1001, 11).result, PacketAuthResult::REPLAY_DETECTED);
}

TEST(PeerPacketAuth, SharedSecretDoesNotAttributeOnePhysicalSender) {
    auto forged = heartbeat(8, 1000, 12);
    auto cfg = auth_config();
    // The holder of the group key can sign a packet using another sender ID.
    ASSERT_TRUE(signPacket(forged, cfg).accepted());
    EXPECT_EQ(verifyPacket(forged, cfg, 1000).result, PacketAuthResult::ACCEPTED);
}

TEST(EdgePeerProtocol, CborUint32TruncationRejected) {
    auto wire = serialize_edge_packet_cbor(heartbeat(7, 1000, 1));
    ASSERT_GE(wire.size(), 4u);
    ASSERT_EQ(wire[0], 0x8au);
    ASSERT_EQ(wire[3], 7u);
    // Replace the 1-byte sender ID with 2^32 + 7 (CBOR 64-bit integer).
    std::vector<uint8_t> malformed(wire.begin(), wire.begin() + 3);
    malformed.insert(malformed.end(), {0x1b, 0, 0, 0, 1, 0, 0, 0, 7});
    malformed.insert(malformed.end(), wire.begin() + 4, wire.end());
    const auto parsed = parse_edge_packet_cbor(malformed);
    EXPECT_FALSE(parsed.ok);
    EXPECT_EQ(parsed.error, "cbor integer field exceeds uint32 range");
}

TEST(EdgePeerProtocol, RawWireLimitIsEnforcedBeforeDecode) {
    auto json = serialize_edge_packet_json(heartbeat(7, 1000, 1));
    ASSERT_LT(json.size(), kMaxEdgeWireBytes);
    json.resize(kMaxEdgeWireBytes, ' ');
    EXPECT_TRUE(parse_edge_packet_json(json).ok);
    json.push_back(' ');
    EXPECT_EQ(parse_edge_packet_json(json).error, "packet exceeds max size");
    const std::vector<uint8_t> oversized(kMaxEdgeWireBytes + 1u, 0u);
    EXPECT_EQ(parse_edge_packet_cbor(oversized).error, "packet exceeds max size");

    SwarmStateCache cache;
    auto packet = heartbeat(7, 1000, 1);
    EXPECT_FALSE(cache.observe_packet(packet, 1000, kMaxEdgeWireBytes + 1u).accepted);
    EXPECT_FALSE(cache.last_sequence_number(7).has_value());
    EXPECT_TRUE(cache.observe_packet(packet, 1000, kMaxEdgeWireBytes).accepted);
}

TEST(EdgePeerProtocol, CborPayloadIntegerOverflowIsRejected) {
    const auto wire = serialize_edge_packet_cbor(heartbeat(7, 1000, 1));
    const std::array<uint8_t, 4> marker{0x88, 0x02, 0x00, 0xfb};
    const auto at = std::search(wire.begin(), wire.end(), marker.begin(), marker.end());
    ASSERT_NE(at, wire.end());
    const std::array<std::vector<uint8_t>, 3> overflow = {{
        {0x1a, 0x80, 0, 0, 0},
        {0x3a, 0x80, 0, 0, 0},
        {0x1b, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff},
    }};
    for (const auto& encoded : overflow) {
        std::vector<uint8_t> malformed(wire.begin(), at + 1);
        malformed.insert(malformed.end(), encoded.begin(), encoded.end());
        malformed.insert(malformed.end(), at + 2, wire.end());
        EXPECT_FALSE(parse_edge_packet_cbor(malformed).ok);
    }
    const auto obstacle = serialize_edge_packet_cbor(obstacle_digest(8, 2000, 3));
    // The test fixture ends in a fixed digest ID; use a serialized max-uint32
    // field as an unambiguous marker for the unsigned payload boundary.
    auto packet = obstacle_digest(8, 2000, 3);
    auto payload = packet.obstacle_digest.value_or(ObstacleDigestPayload{});
    payload.freshness_ms = std::numeric_limits<uint32_t>::max();
    packet.obstacle_digest = payload;
    const auto max_wire = serialize_edge_packet_cbor(packet);
    ASSERT_TRUE(parse_edge_packet_cbor(max_wire).ok);
    const std::array<uint8_t, 5> limit{0x1a, 0xff, 0xff, 0xff, 0xff};
    const auto pos = std::search(max_wire.begin(), max_wire.end(), limit.begin(), limit.end());
    ASSERT_NE(pos, max_wire.end());
    std::vector<uint8_t> malformed(max_wire.begin(), pos);
    malformed.insert(malformed.end(), {0x1b, 0, 0, 0, 1, 0, 0, 0, 0});
    malformed.insert(malformed.end(), pos + 5, max_wire.end());
    EXPECT_FALSE(parse_edge_packet_cbor(malformed).ok);
    EXPECT_TRUE(parse_edge_packet_cbor(obstacle).ok);
}

TEST(EdgePeerProtocol, CborNonFinitePayloadIsRejected) {
    auto packet = heartbeat(7, 1000, 1);
    auto payload = packet.heartbeat.value_or(HeartbeatPayload{});
    payload.battery_pct = std::numeric_limits<double>::infinity();
    packet.heartbeat = payload;
    EXPECT_FALSE(parse_edge_packet_cbor(serialize_edge_packet_cbor(packet)).ok);
    payload.battery_pct = std::numeric_limits<double>::quiet_NaN();
    packet.heartbeat = payload;
    EXPECT_FALSE(parse_edge_packet_cbor(serialize_edge_packet_cbor(packet)).ok);
}

TEST(EdgePeerProtocol, JsonIntegerParsingIsExactAndRangeChecked) {
    auto packet = heartbeat(7, std::numeric_limits<uint64_t>::max(), 1);
    packet.trust_epoch = 9007199254740993ull;
    const auto json = serialize_edge_packet_json(packet);
    const auto parsed = parse_edge_packet_json(json);
    ASSERT_TRUE(parsed.ok);
    EXPECT_EQ(parsed.packet.timestamp_ms, packet.timestamp_ms);
    EXPECT_EQ(parsed.packet.trust_epoch, packet.trust_epoch);
    const std::string sender = "\"sender_id\":7";
    const auto at = json.find(sender);
    ASSERT_NE(at, std::string::npos);
    for (const auto* token : {"4294967303", "-1", "7.5", "7e0"}) {
        auto malformed = json;
        malformed.replace(at, sender.size(), std::string("\"sender_id\":") + token);
        EXPECT_FALSE(parse_edge_packet_json(malformed).ok);
    }
    auto malformed = json;
    const std::string count = "\"peer_count\":2";
    const auto count_at = malformed.find(count);
    ASSERT_NE(count_at, std::string::npos);
    malformed.replace(count_at, count.size(), "\"peer_count\":2147483648");
    EXPECT_FALSE(parse_edge_packet_json(malformed).ok);
}

TEST(EdgePeerProtocol, ExpirationArithmeticDoesNotWrap) {
    auto packet = heartbeat(7, std::numeric_limits<uint64_t>::max() - 4, 1);
    packet.ttl_ms = 1000;
    EXPECT_FALSE(packet_is_expired(packet, std::numeric_limits<uint64_t>::max() - 3));
    EXPECT_FALSE(packet_is_expired(packet, 1000));
}

TEST(SwarmStateCache, AuthenticatedClockSkewMatchesFreshnessWindow) {
    SwarmStateCache cache({8, 100, 5000});
    cache.configure_freshness({2000, 5000});
    const auto packet = heartbeat(7, 1000, 10);
    EXPECT_TRUE(cache.observe_packet(packet, 4000).accepted);
    SwarmStateCache stale_cache({8, 100, 5000});
    stale_cache.configure_freshness({2000, 5000});
    EXPECT_FALSE(stale_cache.observe_packet(packet, 4001).accepted);
}

TEST(SwarmStateCache, ReplayMemorySurvivesShortPeerExpiry) {
    SwarmStateCache cache({8, 100, 500});
    cache.configure_freshness({2000, 1000});
    ASSERT_TRUE(cache.observe_packet(heartbeat(7, 1000, 10), 1000).accepted);
    cache.expire(2500);
    ASSERT_TRUE(cache.last_sequence_number(7).has_value());
    EXPECT_EQ(cache.last_sequence_number(7).value_or(0), 10u);
    const auto replay = cache.observe_packet(heartbeat(7, 1000, 10), 2500);
    EXPECT_FALSE(replay.accepted);
    EXPECT_EQ(replay.reason, "stale sequence number");
}

TEST(SwarmStateCache, VolatileLedgerRefusesNewPeersAtCapacityWithoutEviction) {
    SwarmStateCache cache;
    auto cfg = auth_config();
    cache.configure_freshness({cfg.max_clock_skew_ms, cfg.max_packet_ttl_ms});
    for (uint32_t sender = 1; sender <= 32; ++sender) {
        auto packet = heartbeat(sender, 10000, 1);
        ASSERT_TRUE(signPacket(packet, cfg).accepted());
        ASSERT_TRUE(verifyPacket(packet, cfg, 10000).accepted());
        ASSERT_TRUE(cache.observe_packet(packet, 10000).accepted);
    }
    auto overflow = heartbeat(33, 10000, 1);
    ASSERT_TRUE(signPacket(overflow, cfg).accepted());
    ASSERT_TRUE(verifyPacket(overflow, cfg, 10000).accepted());
    EXPECT_FALSE(cache.observe_packet(overflow, 10000).accepted);
    EXPECT_FALSE(cache.peer_state(33).has_value());
    EXPECT_FALSE(cache.last_sequence_number(33).has_value());
    EXPECT_EQ(cache.peer_count(), 32u);
    for (uint32_t sender = 1; sender <= 32; ++sender) {
        auto packet = heartbeat(sender, 10000, 1);
        ASSERT_TRUE(signPacket(packet, cfg).accepted());
        ASSERT_TRUE(verifyPacket(packet, cfg, 10001).accepted());
        EXPECT_FALSE(cache.observe_packet(packet, 10001).accepted);
        EXPECT_EQ(cache.last_sequence_number(sender).value_or(0), 1u);
    }
    auto next = heartbeat(1, 10001, 2);
    ASSERT_TRUE(signPacket(next, cfg).accepted());
    ASSERT_TRUE(verifyPacket(next, cfg, 10001).accepted());
    EXPECT_TRUE(cache.observe_packet(next, 10001).accepted);
}

TEST(SwarmStateCache, VolatileLedgerSurvivesNonMonotonicTimestampExpiry) {
    SwarmStateCache cache;
    auto cfg = auth_config();
    cache.configure_freshness({cfg.max_clock_skew_ms, cfg.max_packet_ttl_ms});
    auto first = heartbeat(7, 12000, 1);
    first.ttl_ms = 5000;
    auto second = heartbeat(7, 8000, 2);
    second.ttl_ms = 5000;
    ASSERT_TRUE(signPacket(first, cfg).accepted());
    ASSERT_TRUE(signPacket(second, cfg).accepted());
    ASSERT_TRUE(verifyPacket(first, cfg, 10000).accepted());
    ASSERT_TRUE(cache.observe_packet(first, 10000).accepted);
    ASSERT_TRUE(verifyPacket(second, cfg, 10000).accepted());
    ASSERT_TRUE(cache.observe_packet(second, 10000).accepted);
    ASSERT_FALSE(cache.observe_packet(first, 10000).accepted);
    cache.expire(15001);
    ASSERT_EQ(cache.peer_count(), 0u);
    ASSERT_TRUE(verifyPacket(first, cfg, 15001).accepted());
    EXPECT_FALSE(cache.observe_packet(first, 15001).accepted);
    EXPECT_EQ(cache.peer_count(), 0u);
    EXPECT_EQ(cache.last_sequence_number(7).value_or(0), 2u);
    EXPECT_FALSE(cache.peer_state(7).has_value());
    auto next = heartbeat(7, 15001, 3);
    ASSERT_TRUE(signPacket(next, cfg).accepted());
    ASSERT_TRUE(verifyPacket(next, cfg, 15001).accepted());
    EXPECT_TRUE(cache.observe_packet(next, 15001).accepted);
}

TEST(SwarmStateCache, VolatileClearDoesNotResetReplayLedger) {
    SwarmStateCache cache({1, 100, 200});
    ASSERT_TRUE(cache.observe_packet(heartbeat(7, 1000, 0), 1000).accepted);
    cache.clear();
    EXPECT_EQ(cache.peer_count(), 0u);
    EXPECT_EQ(cache.last_sequence_number(7).value_or(1), 0u);
    EXPECT_FALSE(cache.observe_packet(heartbeat(7, 1000, 0), 1000).accepted);
    EXPECT_FALSE(cache.observe_packet(heartbeat(8, 1000, 1), 1000).accepted);
    EXPECT_EQ(cache.peer_count(), 0u);
    EXPECT_TRUE(cache.observe_packet(heartbeat(7, 1000, 1), 1000).accepted);
}

TEST(SwarmStateCache, DurableReplayWindowSurvivesRestartAndClear) {
    const auto timestamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto path = std::filesystem::temp_directory_path() /
                      ("uav-replay-window-" + std::to_string(timestamp) + ".log");
    {
        SwarmStateCache cache;
        ASSERT_TRUE(cache.configure_replay_ledger(path.string(), true));
        ASSERT_TRUE(cache.observe_packet(heartbeat(7, 1000, 12), 1000).accepted);
        ASSERT_TRUE(cache.observe_packet(heartbeat(7, 1000, 10), 1000).accepted);
        cache.clear();
        EXPECT_FALSE(cache.observe_packet(heartbeat(7, 1000, 12), 1000).accepted);
        EXPECT_FALSE(cache.observe_packet(heartbeat(7, 1000, 10), 1000).accepted);
    }
    {
        SwarmStateCache restarted;
        ASSERT_TRUE(restarted.configure_replay_ledger(path.string()));
        EXPECT_EQ(restarted.last_sequence_number(7).value_or(0), 12u);
        EXPECT_FALSE(restarted.observe_packet(heartbeat(7, 1000, 12), 1000).accepted);
        EXPECT_FALSE(restarted.observe_packet(heartbeat(7, 1000, 10), 1000).accepted);
        ASSERT_TRUE(restarted.observe_packet(heartbeat(7, 1000, 11), 1000).accepted);
        EXPECT_FALSE(restarted.observe_packet(heartbeat(7, 1000, 11), 1000).accepted);
        EXPECT_TRUE(restarted.observe_packet(heartbeat(7, 1000, 13), 1000).accepted);
    }
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
}

TEST(SwarmStateCache, AuthenticatedJournalRejectsWrongKeyAndModifiedRecord) {
    const auto timestamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto path = std::filesystem::temp_directory_path() /
                      ("uav-authenticated-replay-" + std::to_string(timestamp) + ".log");
    const std::string key(32, 'k');
    {
        SwarmStateCache cache;
        ASSERT_TRUE(cache.configure_replay_ledger(path.string(), true, key));
        ASSERT_TRUE(cache.observe_packet(heartbeat(7, 1000, 1), 1000).accepted);
        ASSERT_TRUE(cache.observe_packet(heartbeat(7, 1000, 2), 1000).accepted);
    }
    {
        SwarmStateCache cache;
        ASSERT_TRUE(cache.configure_replay_ledger(path.string(), false, key));
        EXPECT_FALSE(cache.observe_packet(heartbeat(7, 1000, 1), 1000).accepted);
        EXPECT_FALSE(cache.observe_packet(heartbeat(7, 1000, 2), 1000).accepted);
        EXPECT_EQ(cache.last_sequence_number(7).value_or(0), 2u);
    }
    {
        SwarmStateCache cache;
        EXPECT_FALSE(cache.configure_replay_ledger(path.string(), false, std::string(32, 'x')));
        EXPECT_FALSE(cache.observe_packet(heartbeat(7, 1000, 3), 1000).accepted);
    }
    {
        SwarmStateCache cache;
        EXPECT_FALSE(cache.configure_replay_ledger(path.string(), false));
        EXPECT_FALSE(cache.observe_packet(heartbeat(7, 1000, 3), 1000).accepted);
    }
    std::string contents;
    {
        std::ifstream input(path, std::ios::binary);
        std::ostringstream bytes;
        bytes << input.rdbuf();
        contents = bytes.str();
    }
    const auto row = contents.find("R 7 1 2 3 ");
    ASSERT_NE(row, std::string::npos);
    contents.replace(row, 10u, "R 7 1 3 3 ");
    {
        std::ofstream output(path, std::ios::binary | std::ios::trunc);
        output << contents;
        ASSERT_TRUE(output.good());
    }
    {
        SwarmStateCache cache;
        EXPECT_FALSE(cache.configure_replay_ledger(path.string(), false, key));
        EXPECT_FALSE(cache.observe_packet(heartbeat(7, 1000, 3), 1000).accepted);
        EXPECT_EQ(cache.peer_count(), 0u);
    }
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
}

TEST(SwarmStateCache, MissingReplayJournalFailsClosed) {
    const auto timestamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto path = std::filesystem::temp_directory_path() /
                      ("uav-missing-replay-" + std::to_string(timestamp) + ".log");
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
    SwarmStateCache cache;
    EXPECT_FALSE(cache.configure_replay_ledger(path.string()));
    const auto observed = cache.observe_packet(heartbeat(7, 1000, 1), 1000);
    EXPECT_FALSE(observed.accepted);
    EXPECT_EQ(observed.reason, "replay journal unavailable");
}

TEST(SwarmStateCache, TornReplayJournalFailsClosed) {
    const auto timestamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto path = std::filesystem::temp_directory_path() /
                      ("uav-torn-replay-" + std::to_string(timestamp) + ".log");
    {
        std::ofstream file(path, std::ios::binary);
        file << "UAV_REPLAY_LEDGER_V1\nR 7 1 12 1";
    }
    SwarmStateCache cache;
    EXPECT_FALSE(cache.configure_replay_ledger(path.string()));
    EXPECT_FALSE(cache.observe_packet(heartbeat(7, 1000, 13), 1000).accepted);
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
}

TEST(SwarmStateCache, DurableReplayWindowSurvivesPeerExpiry) {
    const auto timestamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto path = std::filesystem::temp_directory_path() /
                      ("uav-expired-replay-" + std::to_string(timestamp) + ".log");
    {
        SwarmStateCache cache({8, 100, 200});
        ASSERT_TRUE(cache.configure_replay_ledger(path.string(), true));
        ASSERT_TRUE(cache.observe_packet(heartbeat(7, 1000, 20), 1000).accepted);
        cache.expire(8000);
        EXPECT_EQ(cache.peer_count(), 0u);
        EXPECT_FALSE(cache.observe_packet(heartbeat(7, 1000, 20), 1000).accepted);
    }
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
}

TEST(SwarmStateCache, SlidingWindowAcceptsUnseenReorderingAndRejectsDuplicates) {
    SwarmStateCache cache;
    ASSERT_TRUE(cache.observe_packet(heartbeat(7, 1000, 10), 1000).accepted);
    ASSERT_TRUE(cache.observe_packet(heartbeat(7, 1000, 12), 1000).accepted);
    ASSERT_TRUE(cache.observe_packet(heartbeat(7, 1000, 11), 1000).accepted);
    EXPECT_EQ(cache.last_sequence_number(7).value_or(0), 12u);
    EXPECT_FALSE(cache.observe_packet(heartbeat(7, 1000, 11), 1000).accepted);
    EXPECT_FALSE(cache.observe_packet(heartbeat(7, 1000, 12), 1000).accepted);
    EXPECT_EQ(cache.last_sequence_number(7).value_or(0), 12u);
}

TEST(SwarmStateCache, SlidingWindowBoundsOldPacketsAndLargeJumps) {
    SwarmStateCache cache;
    ASSERT_TRUE(cache.observe_packet(heartbeat(7, 1000, 2), 1000).accepted);
    ASSERT_TRUE(cache.observe_packet(heartbeat(7, 1000, 70), 1000).accepted);
    ASSERT_TRUE(cache.observe_packet(heartbeat(7, 1000, 7), 1000).accepted);
    const auto too_old = cache.observe_packet(heartbeat(7, 1000, 6), 1000);
    EXPECT_FALSE(too_old.accepted);
    EXPECT_EQ(too_old.reason, "sequence outside replay window");
    EXPECT_FALSE(cache.observe_packet(heartbeat(7, 1000, 7), 1000).accepted);
    EXPECT_EQ(cache.last_sequence_number(7).value_or(0), 70u);
}

TEST(SwarmStateCache, ReorderedPacketsDoNotRollbackPeerState) {
    SwarmStateCache cache;
    auto newer = heartbeat(7, 1000, 11);
    auto latest_heartbeat = newer.heartbeat.value_or(HeartbeatPayload{});
    latest_heartbeat.peer_count = 81;
    newer.heartbeat = latest_heartbeat;
    auto older = heartbeat(7, 999, 10);
    auto previous_heartbeat = older.heartbeat.value_or(HeartbeatPayload{});
    previous_heartbeat.peer_count = 25;
    older.heartbeat = previous_heartbeat;
    ASSERT_TRUE(cache.observe_packet(newer, 1000).accepted);
    ASSERT_TRUE(cache.observe_packet(older, 1000).accepted);
    const auto state = cache.peer_state(7);
    ASSERT_TRUE(state.has_value());
    const auto cached = state.value_or(CachedPeerState{});
    EXPECT_EQ(cached.last_sequence_number, 11u);
    EXPECT_EQ(cached.last_packet_timestamp_ms, 1000u);
    EXPECT_EQ(cached.last_heartbeat_timestamp_ms, 1000u);
    EXPECT_EQ(cached.peer_count, 81);
}

TEST(SwarmStateCache, EpochChangeResetsWindowButRollbackFails) {
    SwarmStateCache cache;
    const auto max_sequence = heartbeat(7, 1000, std::numeric_limits<uint32_t>::max());
    ASSERT_TRUE(cache.observe_packet(max_sequence, 1000).accepted);
    EXPECT_FALSE(cache.observe_packet(heartbeat(7, 1000, 0), 1000).accepted);
    auto fresh_epoch = heartbeat(7, 1000, 0);
    fresh_epoch.trust_epoch = 2;
    ASSERT_TRUE(cache.observe_packet(fresh_epoch, 1000).accepted);
    EXPECT_EQ(cache.last_sequence_number(7).value_or(1), 0u);
    EXPECT_FALSE(cache.observe_packet(heartbeat(7, 1000, 1), 1000).accepted);
}

TEST(PeerPacketAuth, SlidingWindowAdmissionAuthenticatesBeforeCacheUpdate) {
    auto cfg = auth_config();
    SwarmStateCache cache;
    for (const auto sequence : {12u, 11u}) {
        auto packet = heartbeat(7, 1000, sequence);
        ASSERT_TRUE(signPacket(packet, cfg).accepted());
        ASSERT_TRUE(verifyPacket(packet, cfg, 1000).accepted());
        EXPECT_TRUE(cache.observe_packet(packet, 1000).accepted);
    }
    auto tampered = heartbeat(7, 1000, 10);
    ASSERT_TRUE(signPacket(tampered, cfg).accepted());
    tampered.sender_id = 8;
    EXPECT_EQ(verifyPacket(tampered, cfg, 1000).result, PacketAuthResult::INVALID_SIGNATURE);
    EXPECT_FALSE(cache.last_sequence_number(8).has_value());
}

TEST(PeerPacketAuth, SyntheticPacketReorderingAndLossStudy) {
    // Deterministic delivery traces, not measurements from a physical FANET radio.
    struct Trace {
        const char* name;
        size_t swap_every;
        size_t drop_every;
    };
    const std::array<Trace, 4> traces = {{
        {"ordered", 0, 0},
        {"adjacent_reorder", 2, 0},
        {"sparse_reorder", 10, 0},
        {"loss_and_reorder", 8, 13},
    }};
    auto cfg = auth_config();
    for (const auto& trace : traces) {
        std::vector<EdgePeerPacket> packets;
        for (uint32_t seq = 1; seq <= 128; ++seq) {
            if (trace.drop_every > 0 && seq % trace.drop_every == 0) {
                continue;
            }
            auto packet = heartbeat(7, 1000, seq);
            ASSERT_TRUE(signPacket(packet, cfg).accepted());
            packets.push_back(std::move(packet));
        }
        if (trace.swap_every > 0) {
            for (size_t i = 0; i + 1 < packets.size(); i += trace.swap_every) {
                std::swap(packets[i], packets[i + 1]);
            }
        }
        SwarmStateCache cache;
        std::optional<uint32_t> highest_arrival;
        size_t out_of_order = 0;
        size_t accepted = 0;
        size_t rejected = 0;
        for (const auto& packet : packets) {
            if (highest_arrival && packet.sequence_number <= *highest_arrival) {
                ++out_of_order;
            }
            const auto outcome = verifyPacket(packet, cfg, 1000);
            ASSERT_TRUE(outcome.accepted());
            const auto observed = cache.observe_packet(packet, 1000);
            if (observed.accepted) {
                ++accepted;
            } else {
                ++rejected;
            }
            if (!highest_arrival || packet.sequence_number > *highest_arrival) {
                highest_arrival = packet.sequence_number;
            }
        }
        EXPECT_EQ(rejected, 0u);
        EXPECT_EQ(accepted + rejected, packets.size());
        std::cout << "[peer-auth-synthetic-delivery] name=" << trace.name;
        std::cout << " transmitted=128 delivered=" << packets.size();
        std::cout << " accepted=" << accepted << " false_rejected=" << rejected;
        const double delivered_count = static_cast<double>(packets.size());
        const double out_of_order_rate = static_cast<double>(out_of_order) / delivered_count;
        std::cout << " out_of_order_rate=" << out_of_order_rate;
        std::cout << '\n';
    }
}

TEST(PeerPacketAuth, HmacSha256KnownAnswer) {
    const std::string message = "The quick brown fox jumps over the lazy dog";
    const std::vector<uint8_t> input(message.begin(), message.end());
    const auto digest = hmacSha256Digest("key", input);
    constexpr char hex[] = "0123456789abcdef";
    std::string actual;
    actual.reserve(digest.size() * 2);
    for (const auto byte : digest) {
        actual.push_back(hex[byte >> 4]);
        actual.push_back(hex[byte & 0x0f]);
    }
    EXPECT_EQ(actual, "f7bc83f430538424b13298e6aa6fb143ef4d59a14946175997479dbc2d1a3cd8");
}

TEST(PeerPacketAuth, InProcessComponentLatencySamples) {
    auto packet = heartbeat(7, 1000, 1);
    auto cfg = auth_config();
    packet.auth_hook.clear();
    const auto data = serialize_edge_packet_cbor(packet);
    constexpr size_t samples = 10000;
    std::array<std::vector<uint64_t>, 5> durations;
    for (auto& group : durations) {
        group.reserve(samples);
    }
    uint8_t digest_sink = 0;
    using clock = std::chrono::steady_clock;
    for (size_t i = 0; i < samples; ++i) {
        auto begin = clock::now();
        const auto encoded = serialize_edge_packet_cbor(packet);
        auto finish = clock::now();
        durations[0].push_back(static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(finish - begin).count()));
        digest_sink ^= static_cast<uint8_t>(encoded.size());

        begin = clock::now();
        const auto mac = hmacSha256Digest(cfg.shared_secret, data);
        finish = clock::now();
        durations[1].push_back(static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(finish - begin).count()));
        digest_sink ^= mac[i % mac.size()];

        auto signed_packet = packet;
        begin = clock::now();
        const auto signed_result = signPacket(signed_packet, cfg);
        finish = clock::now();
        ASSERT_TRUE(signed_result.accepted());
        durations[2].push_back(static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(finish - begin).count()));

        begin = clock::now();
        const auto verified = verifyPacket(signed_packet, cfg, 1000);
        finish = clock::now();
        ASSERT_TRUE(verified.accepted());
        durations[3].push_back(static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(finish - begin).count()));

        const ReplayLedgerRecord replay{7, 1, 128, static_cast<uint64_t>(i) | 1u};
        const auto seq = 64u + static_cast<uint32_t>(i % 66u);
        begin = clock::now();
        const auto decision = classify_replay_sequence(replay, seq);
        finish = clock::now();
        durations[4].push_back(static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(finish - begin).count()));
        digest_sink ^= static_cast<uint8_t>(decision.bitmap);
    }
    const std::array<const char*, 5> names = {"cbor_serialize", "hmac_sha256", "sign_path",
                                              "verify_path", "bitmap_decision"};
    for (size_t i = 0; i < names.size(); ++i) {
        auto& values = durations[i];
        std::sort(values.begin(), values.end());
        const auto sum = std::accumulate(values.begin(), values.end(), 0.0);
        std::cout << "[peer-auth-inprocess] " << names[i] << " n=" << values.size();
        std::cout << " mean_ns=" << sum / static_cast<double>(values.size());
        std::cout << " p50_ns=" << values[values.size() / 2];
        std::cout << " p95_ns=" << values[values.size() * 95 / 100];
        std::cout << " p99_ns=" << values[values.size() * 99 / 100];
        std::cout << " min_ns=" << values.front() << " max_ns=" << values.back() << '\n';
    }
    std::cout << "[peer-auth-inprocess] canonical_cbor_bytes=" << data.size()
              << " digest_sink=" << static_cast<unsigned>(digest_sink) << "\n";
}

TEST(PeerPacketAuth, WireAdmissionRejectionsPreservePeerAndConsensusState) {
    auto cfg = auth_config();
    SwarmStateCache cache({1, 100, 500});
    cache.configure_freshness({cfg.max_clock_skew_ms, cfg.max_packet_ttl_ms});
    EdgeConsensusManager manager(1, 2);
    manager.propose(ConsensusProposalType::COLLECTIVE_HALT, 1, 2);
    size_t actions = 0;
    // Component integration harness uses the production CBOR parser, authentication,
    // cache and consensus manager in receiver order; it is not a network/socket test.
    auto receive = [&](const std::vector<uint8_t>& wire, uint64_t now) {
        const auto parsed = parse_edge_packet_cbor(wire);
        if (!parsed.ok || !verifyPacket(parsed.packet, cfg, now).accepted()) {
            return false;
        }
        if (!cache.observe_packet(parsed.packet, now, wire.size()).accepted) {
            return false;
        }
        manager.observe_packet(parsed.packet, cache);
        ++actions;
        return true;
    };
    auto initial = heartbeat(7, 10000, 70);
    initial.ttl_ms = 5000;
    ASSERT_TRUE(signPacket(initial, cfg).accepted());
    ASSERT_TRUE(receive(serialize_edge_packet_cbor(initial), 10000));
    const auto before = cache.peer_state(7);
    ASSERT_TRUE(before.has_value());
    const auto saved = before.value_or(CachedPeerState{});
    const auto consensus_before = manager.snapshot(cache);
    auto reject = [&](const char* name, const std::vector<uint8_t>& wire, uint64_t now) {
        SCOPED_TRACE(name);
        EXPECT_FALSE(receive(wire, now));
        EXPECT_EQ(actions, 1u);
        EXPECT_EQ(cache.peer_count(), 1u);
        const auto after = cache.peer_state(7);
        ASSERT_TRUE(after.has_value());
        const auto actual = after.value_or(CachedPeerState{});
        EXPECT_EQ(actual.last_sequence_number, saved.last_sequence_number);
        EXPECT_EQ(actual.replay_window_bitmap, saved.replay_window_bitmap);
        EXPECT_EQ(actual.last_packet_timestamp_ms, saved.last_packet_timestamp_ms);
        EXPECT_EQ(actual.trust_epoch, saved.trust_epoch);
        EXPECT_EQ(actual.peer_count, saved.peer_count);
        EXPECT_EQ(actual.stale, saved.stale);
        const auto state = manager.snapshot(cache);
        EXPECT_EQ(state.consensus_epoch, consensus_before.consensus_epoch);
        EXPECT_EQ(state.proposal_type, consensus_before.proposal_type);
        EXPECT_EQ(state.supporting_peer_count, consensus_before.supporting_peer_count);
        EXPECT_EQ(state.quorum_met, consensus_before.quorum_met);
        EXPECT_FALSE(manager.should_apply_collective_action());
        std::cout << "[peer-wire-negative] case=" << name << " expected=reject"
                  << " dispatched=" << actions << '\n';
    };
    reject("malformed_cbor", {0xff}, 10000);
    reject("duplicate", serialize_edge_packet_cbor(initial), 10000);
    auto candidate = consensus(7, 10000, 71, 1, ConsensusProposalType::COLLECTIVE_HALT);
    candidate.auth_hook = "unsigned";
    reject("unsigned", serialize_edge_packet_cbor(candidate), 10000);
    ASSERT_TRUE(signPacket(candidate, cfg).accepted());
    auto tampered = candidate;
    tampered.sequence_number = 72;
    reject("tampered_sequence", serialize_edge_packet_cbor(tampered), 10000);
    auto wrong_epoch = candidate;
    wrong_epoch.trust_epoch = 2;
    ASSERT_TRUE(signPacket(wrong_epoch, cfg).accepted());
    reject("wrong_epoch", serialize_edge_packet_cbor(wrong_epoch), 10000);
    auto future = candidate;
    future.timestamp_ms = 12001;
    ASSERT_TRUE(signPacket(future, cfg).accepted());
    reject("future_skew", serialize_edge_packet_cbor(future), 10000);
    auto stale = candidate;
    stale.timestamp_ms = 6999;
    ASSERT_TRUE(signPacket(stale, cfg).accepted());
    reject("stale_time", serialize_edge_packet_cbor(stale), 10000);
    auto oversized_ttl = candidate;
    oversized_ttl.ttl_ms = 5001;
    ASSERT_TRUE(signPacket(oversized_ttl, cfg).accepted());
    reject("ttl_cap", serialize_edge_packet_cbor(oversized_ttl), 10000);
    auto outside = candidate;
    outside.sequence_number = 6;
    ASSERT_TRUE(signPacket(outside, cfg).accepted());
    reject("outside_window", serialize_edge_packet_cbor(outside), 10000);
    auto capacity = candidate;
    capacity.sender_id = 8;
    ASSERT_TRUE(signPacket(capacity, cfg).accepted());
    reject("ledger_capacity", serialize_edge_packet_cbor(capacity), 10000);
    ASSERT_TRUE(receive(serialize_edge_packet_cbor(candidate), 10000));
    EXPECT_EQ(actions, 2u);
    EXPECT_TRUE(manager.should_apply_collective_action());
}

TEST(PeerPacketAuth, InProcessRejectionTimingCharacterization) {
    auto cfg = auth_config();
    auto valid = heartbeat(7, 10000, 1);
    ASSERT_TRUE(signPacket(valid, cfg).accepted());
    auto invalid_mac = valid;
    invalid_mac.sequence_number = 2;
    auto wrong_epoch = valid;
    wrong_epoch.trust_epoch = 2;
    ASSERT_TRUE(signPacket(wrong_epoch, cfg).accepted());
    auto stale = valid;
    stale.timestamp_ms = 6999;
    ASSERT_TRUE(signPacket(stale, cfg).accepted());
    auto future = valid;
    future.timestamp_ms = 12001;
    ASSERT_TRUE(signPacket(future, cfg).accepted());
    auto unsigned_packet = valid;
    unsigned_packet.auth_hook = "unsigned";
    struct Case {
        const char* name;
        EdgePeerPacket packet;
        PacketAuthResult expected;
    };
    const std::array<Case, 6> cases = {{
        {"valid", valid, PacketAuthResult::ACCEPTED},
        {"invalid_mac", invalid_mac, PacketAuthResult::INVALID_SIGNATURE},
        {"wrong_epoch", wrong_epoch, PacketAuthResult::STALE_EPOCH},
        {"stale", stale, PacketAuthResult::STALE_TIMESTAMP},
        {"future", future, PacketAuthResult::FUTURE_TIMESTAMP},
        {"unsigned", unsigned_packet, PacketAuthResult::MISSING_SIGNATURE},
    }};
    constexpr size_t samples = 10000;
    std::array<std::vector<uint64_t>, 6> durations;
    for (auto& values : durations) {
        values.reserve(samples);
    }
    // Rotate case order per round to reduce systematic ordering bias.
    for (size_t sample = 0; sample < samples; ++sample) {
        for (size_t index = 0; index < cases.size(); ++index) {
            const size_t selected = (index + sample) % cases.size();
            const auto& item = cases[selected];
            const auto begin = std::chrono::steady_clock::now();
            const auto result = verifyPacket(item.packet, cfg, 10000);
            const auto end = std::chrono::steady_clock::now();
            ASSERT_EQ(result.result, item.expected);
            const auto ns =
                std::chrono::duration_cast<std::chrono::nanoseconds>(end - begin).count();
            durations[selected].push_back(static_cast<uint64_t>(ns));
        }
    }
    // Export in original measurement order, outside the measured interval.
    std::ofstream raw("peer-auth-rejection-timing.csv", std::ios::trunc);
    ASSERT_TRUE(raw.is_open());
    raw << "round,position,case,elapsed_ns\n";
    for (size_t sample = 0; sample < samples; ++sample) {
        for (size_t position = 0; position < cases.size(); ++position) {
            const size_t selected = (position + sample) % cases.size();
            raw << sample << ',' << position << ',' << cases[selected].name << ','
                << durations[selected][sample] << '\n';
        }
    }
    raw.close();
    ASSERT_TRUE(raw.good());
    for (size_t index = 0; index < cases.size(); ++index) {
        auto& values = durations[index];
        std::sort(values.begin(), values.end());
        const auto sum = std::accumulate(values.begin(), values.end(), 0.0);
        std::cout << "[peer-auth-reject-timing] case=" << cases[index].name;
        std::cout << " n=" << values.size() << " mean_ns=" << sum / static_cast<double>(samples);
        std::cout << " p50_ns=" << values[values.size() / 2];
        std::cout << " p95_ns=" << values[values.size() * 95 / 100];
        std::cout << " p99_ns=" << values[values.size() * 99 / 100] << '\n';
    }
}

TEST(PeerPacketAuth, BoundedHoldoverRejectsExhaustionAndTimestampOverflow) {
    const PeerClockHoldoverPolicy policy{7200000, 100, 100, 500};
    const auto at_limit = read_peer_clock_holdover(10000, 4000000, policy);
    ASSERT_TRUE(at_limit.has_value());
    const auto reading = at_limit.value_or(PeerClockReading{});
    EXPECT_EQ(reading.timestamp_ms, 4010000u);
    EXPECT_EQ(reading.uncertainty_ms, 500u);
    EXPECT_FALSE(read_peer_clock_holdover(10000, 4000001, policy).has_value());
    EXPECT_FALSE(read_peer_clock_holdover(10000, 7200001, policy).has_value());
    const auto maximum = std::numeric_limits<uint64_t>::max();
    EXPECT_FALSE(read_peer_clock_holdover(maximum, 1, policy).has_value());
    auto cfg = auth_config();
    cfg.clock_holdover = policy;
    EXPECT_TRUE(validatePacketAuthConfig(cfg).accepted());
    cfg.clock_holdover.max_uncertainty_ms = cfg.max_clock_skew_ms + 1;
    EXPECT_FALSE(validatePacketAuthConfig(cfg).accepted());
}

TEST(PeerPacketAuth, HoldoverUncertaintyCannotWidenFreshnessWindow) {
    auto cfg = auth_config();
    auto packet = heartbeat(7, 11500, 1);
    packet.ttl_ms = 1000;
    ASSERT_TRUE(signPacket(packet, cfg).accepted());
    EXPECT_TRUE(verifyPacket(packet, cfg, 10000, std::nullopt, 500).accepted());
    EXPECT_EQ(verifyPacket(packet, cfg, 10000, std::nullopt, 501).result,
              PacketAuthResult::FUTURE_TIMESTAMP);
    packet.timestamp_ms = 7500;
    ASSERT_TRUE(signPacket(packet, cfg).accepted());
    EXPECT_TRUE(verifyPacket(packet, cfg, 10000, std::nullopt, 500).accepted());
    EXPECT_EQ(verifyPacket(packet, cfg, 10000, std::nullopt, 501).result,
              PacketAuthResult::STALE_TIMESTAMP);
    EXPECT_FALSE(verifyPacket(packet, cfg, 10000, std::nullopt, 2001).accepted());
}

TEST(PeerPacketAuth, SyntheticClockDriftSensitivity) {
    const PeerClockHoldoverPolicy policy{21600000, 100, 100, 2000};
    auto cfg = auth_config();
    constexpr uint64_t anchor = 10000000;
    constexpr uint64_t interval = 60000;
    constexpr uint64_t mission = 21600000;
    const std::array<int64_t, 5> sender_ppm = {-200, -100, 0, 100, 200};
    for (const auto ppm : sender_ppm) {
        size_t nominal = 0;
        size_t bounded = 0;
        size_t unavailable = 0;
        size_t attempts = 0;
        for (uint64_t elapsed = 0; elapsed <= mission; elapsed += interval) {
            const auto offset = static_cast<int64_t>(elapsed) * ppm / 1000000;
            const auto signed_timestamp = static_cast<int64_t>(anchor + elapsed) + offset;
            const auto timestamp = static_cast<uint64_t>(signed_timestamp);
            auto packet = heartbeat(7, timestamp, static_cast<uint32_t>(attempts + 1u));
            packet.ttl_ms = 1000;
            ASSERT_TRUE(signPacket(packet, cfg).accepted());
            const auto now = anchor + elapsed + 100u;
            nominal += verifyPacket(packet, cfg, now).accepted() ? 1u : 0u;
            const auto holdover = read_peer_clock_holdover(anchor, elapsed + 100u, policy);
            if (!holdover.has_value()) {
                ++unavailable;
            } else {
                const auto reading = holdover.value_or(PeerClockReading{});
                const auto result = verifyPacket(packet, cfg, reading.timestamp_ms, std::nullopt,
                                                 reading.uncertainty_ms);
                bounded += result.accepted() ? 1u : 0u;
            }
            ++attempts;
        }
        EXPECT_LE(bounded, nominal);
        EXPECT_GT(unavailable, 0u);
        std::cout << "[peer-clock-drift] sender_ppm=" << ppm << " attempts=" << attempts;
        std::cout << " nominal_accepted=" << nominal << " holdover_accepted=" << bounded;
        std::cout << " holdover_unavailable=" << unavailable << '\n';
    }
}

TEST(PeerPacketAuth, SyntheticBurstLossAndDelayedArrivalBeyondWindow) {
    auto cfg = auth_config();
    SwarmStateCache cache;
    cache.configure_freshness({cfg.max_clock_skew_ms, cfg.max_packet_ttl_ms});
    size_t first_admitted = 0;
    size_t first_rejected = 0;
    // 128 transmissions: 2..70 missing, 1 delayed until after 71..128.
    auto receive = [&](uint32_t seq) {
        auto packet = heartbeat(7, 10000, seq);
        if (!signPacket(packet, cfg).accepted() || !verifyPacket(packet, cfg, 10000).accepted()) {
            ADD_FAILURE() << "fixture authentication failed";
            return false;
        }
        return cache.observe_packet(packet, 10000).accepted;
    };
    for (uint32_t seq = 71; seq <= 128; ++seq) {
        if (receive(seq)) {
            ++first_admitted;
        } else {
            ++first_rejected;
        }
    }
    if (receive(1)) {
        ++first_admitted;
    } else {
        ++first_rejected;
    }
    const bool repeat = receive(128);
    EXPECT_EQ(first_admitted, 58u);
    EXPECT_EQ(first_rejected, 1u);
    EXPECT_FALSE(repeat);
    std::cout << "[peer-auth-burst] transmitted=128 missing=69 first_delivered=59";
    std::cout << " first_admitted=" << first_admitted << " first_rejected=" << first_rejected;
    std::cout << " duplicate_admitted=" << repeat << '\n';
}

TEST(PeerPacketAuth, SerializedAuthenticationOverheadByPacketType) {
    auto cfg = auth_config();
    const std::array<EdgePeerPacket, 4> packets = {
        heartbeat(7, 1000, 1), obstacle_digest(7, 1000, 2),
        consensus(7, 1000, 3, 1, ConsensusProposalType::NONE), emergency_corridor(7, 1000, 4)};
    for (auto packet : packets) {
        packet.auth_hook.clear();
        const auto before = serialize_edge_packet_cbor(packet).size();
        ASSERT_GT(before, 0u);
        ASSERT_TRUE(signPacket(packet, cfg).accepted());
        const auto wire = serialize_edge_packet_cbor(packet);
        const auto after = wire.size();
        ASSERT_GT(after, before);
        const auto parsed = parse_edge_packet_cbor(wire);
        ASSERT_TRUE(parsed.ok);
        ASSERT_TRUE(verifyPacket(parsed.packet, cfg, 1000).accepted());
        const double ratio = static_cast<double>(after - before) / static_cast<double>(before);
        std::cout << "[peer-auth-wire] type=" << to_string(packet.packet_type);
        std::cout << " unsigned_bytes=" << before << " signed_bytes=" << after;
        std::cout << " added_bytes=" << after - before << " eta_auth=" << ratio << '\n';
    }
}

TEST(SwarmStateCache, InProcessLedgerAdmissionLatencySamples) {
    constexpr uint32_t samples = 10000;
    const auto timestamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto directory = std::filesystem::temp_directory_path();
    const std::array<const char*, 3> modes = {"volatile", "journal_v1", "journal_v2"};
    for (size_t mode = 0; mode < modes.size(); ++mode) {
        const auto prefix = "uav-ledger-bench-" + std::to_string(timestamp) + "-";
        const auto path = directory / (prefix + std::to_string(mode) + ".log");
        std::vector<uint64_t> durations;
        durations.reserve(samples);
        {
            SwarmStateCache cache;
            if (mode != 0u) {
                const auto key = mode == 2u ? std::string(32, 'k') : std::string{};
                ASSERT_TRUE(cache.configure_replay_ledger(path.string(), true, key));
            }
            auto cfg = auth_config();
            cache.configure_freshness({cfg.max_clock_skew_ms, cfg.max_packet_ttl_ms});
            for (uint32_t sequence = 1; sequence <= samples; ++sequence) {
                auto packet = heartbeat(7, 1000, sequence);
                ASSERT_TRUE(signPacket(packet, cfg).accepted());
                ASSERT_TRUE(verifyPacket(packet, cfg, 1000).accepted());
                const auto begin = std::chrono::steady_clock::now();
                const auto admission = cache.observe_packet(packet, 1000);
                const auto end = std::chrono::steady_clock::now();
                ASSERT_TRUE(admission.accepted);
                const auto ns =
                    std::chrono::duration_cast<std::chrono::nanoseconds>(end - begin).count();
                durations.push_back(static_cast<uint64_t>(ns));
            }
            EXPECT_EQ(cache.last_sequence_number(7).value_or(0), samples);
        }
        std::sort(durations.begin(), durations.end());
        const auto sum = std::accumulate(durations.begin(), durations.end(), 0.0);
        std::cout << "[peer-ledger-inprocess] mode=" << modes[mode] << " n=" << durations.size();
        std::cout << " mean_ns=" << sum / static_cast<double>(durations.size());
        std::cout << " p50_ns=" << durations[durations.size() / 2];
        std::cout << " p95_ns=" << durations[durations.size() * 95 / 100];
        std::cout << " p99_ns=" << durations[durations.size() * 99 / 100];
        std::cout << " min_ns=" << durations.front() << " max_ns=" << durations.back() << '\n';
        std::error_code ignored;
        std::filesystem::remove(path, ignored);
    }
}

TEST(PeerPacketAuth, PqcPlaceholderReturnsUnsupported) {
    auto packet = heartbeat(7, 1000, 1);
    auto cfg = auth_config();
    cfg.mode = AuthMode::PQC_HYBRID_PLACEHOLDER;

    const auto verified = verifyPacket(packet, cfg, 1000);
    EXPECT_EQ(verified.result, PacketAuthResult::UNSUPPORTED);
    EXPECT_EQ(verified.reason, "PQC hybrid auth is roadmap-only in this build.");
}

TEST(PeerPacketAuth, AuthFailurePreventsCacheUpdate) {
    SwarmStateCache cache;
    auto packet = heartbeat(7, 1000, 1);
    auto cfg = auth_config();

    const auto verified = verifyPacket(packet, cfg, 1000);
    ASSERT_FALSE(verified.accepted());
    EXPECT_EQ(cache.peer_count(), 0u);
}

TEST(PeerPacketAuth, EmergencyCorridorRequiresAuthBeforePeerAction) {
    auto packet = emergency_corridor(2, 2000, 1);
    packet.auth_hook = "unsigned";
    auto cfg = auth_config();
    EdgeConsensusManager manager(1, 2);
    manager.set_local_safety_override(true);

    EXPECT_EQ(verifyPacket(packet, cfg, 2000).result, PacketAuthResult::MISSING_SIGNATURE);
    ASSERT_TRUE(signPacket(packet, cfg).accepted());
    EXPECT_EQ(verifyPacket(packet, cfg, 2000).result, PacketAuthResult::ACCEPTED);
    EXPECT_TRUE(manager.should_accept_emergency_packet(packet));
}

TEST(SwarmStateCache, PeerBecomesStaleAfterTimeout) {
    SwarmStateCache cache({8, 100, 5000});
    ASSERT_TRUE(cache.observe_packet(heartbeat(7, 1000, 1), 1000).accepted);
    EXPECT_EQ(cache.stale_peer_count(), 0u);

    cache.expire(1150);
    EXPECT_EQ(cache.peer_count(), 1u);
    EXPECT_EQ(cache.stale_peer_count(), 1u);
    EXPECT_EQ(cache.safety_eligible_peer_count(), 0u);
    EXPECT_TRUE(cache.split_swarm_isolated());
}

TEST(EdgeConsensusManager, StalePeerExcludedFromConsensus) {
    SwarmStateCache cache({8, 100, 5000});
    EdgeConsensusManager manager(1, 2);
    manager.propose(ConsensusProposalType::COLLECTIVE_HALT, 10, 2);

    ASSERT_TRUE(cache.observe_packet(heartbeat(2, 1000, 1), 1000).accepted);
    const auto peer_vote = consensus(2, 1050, 2, 10, ConsensusProposalType::COLLECTIVE_HALT);
    ASSERT_TRUE(cache.observe_packet(peer_vote, 1050).accepted);
    manager.observe_packet(peer_vote, cache);
    EXPECT_TRUE(manager.should_apply_collective_action());

    cache.expire(1200);
    manager.expire(cache);
    EXPECT_FALSE(manager.should_apply_collective_action());
    EXPECT_EQ(manager.snapshot(cache).state, "split_swarm_recovery");
}

TEST(EdgeConsensusManager, EmergencyPacketAcceptedDuringDegradedState) {
    EdgeConsensusManager manager(1, 2);
    manager.set_local_safety_override(true);

    const auto packet = emergency_corridor(2, 2000, 1);
    const auto validation =
        validate_edge_packet(packet, EdgePacketValidationOptions{2000, 0, false, 1400});
    ASSERT_TRUE(validation.ok) << validation.error;
    EXPECT_TRUE(manager.should_accept_emergency_packet(packet));
}

TEST(EdgeConsensusManager, LocalSafetyPriorityOverConsensus) {
    EdgeConsensusManager manager(1, 1);
    manager.propose(ConsensusProposalType::EMERGENCY_REROUTE, 4, 1);
    ASSERT_TRUE(manager.should_apply_collective_action());

    manager.set_local_safety_override(true);
    EXPECT_FALSE(manager.should_apply_collective_action());
}
