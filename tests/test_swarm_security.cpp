// System Designer and Developer: Md Shahanur Islam Shagor
// Project: UVA GPS Denied Navigation in Dynamic Environments
// Technology: C++, Python, Go, CMake

#include <gtest/gtest.h>
#include <chrono>

#include "sensors/MotorSensor.hpp"
#include "swarm/SwarmSecurity.hpp"
#include "swarm/V2XMeshNetwork.hpp"

using namespace drone::swarm;

namespace {

// The two integer fields represent distinct protocol fields, not interchangeable values.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
SwarmMessage make_message(uint32_t src, uint32_t seq,
                          SwarmMessage::Type type = SwarmMessage::Type::MISSION_SYNC) {
    SwarmMessage msg;
    msg.src_id = src;
    msg.dst_id = 0xFFFFFFFF;
    msg.seq_num = seq;
    msg.timestamp = 1234.0 + static_cast<double>(seq);
    msg.type = type;
    msg.payload = {0x10, 0x20, 0x30, static_cast<uint8_t>(seq & 0xFF)};
    msg.payload_len = static_cast<uint16_t>(msg.payload.size());
    return msg;
}

SwarmSecurityConfig secure_cfg() {
    SwarmSecurityConfig cfg;
    cfg.enabled = true;
    cfg.swarm_secret = "unit-test-swarm-secret";
    cfg.pbkdf2_iterations = 2000;
    return cfg;
}

} // namespace

TEST(SwarmSecurity, SecureRoundTripWorks) {
    SwarmSecurityContext sender(1, secure_cfg());
    SwarmSecurityContext receiver(2, secure_cfg());

    const auto frame = sender.seal(make_message(1, 1));
    const auto opened = receiver.open(frame.data(), frame.size());

    ASSERT_TRUE(opened.has_value());
    // ASSERT_TRUE stops the test before dereference; clang-tidy does not model that macro.
    // NOLINTBEGIN(bugprone-unchecked-optional-access)
    EXPECT_EQ(opened->src_id, 1u);
    EXPECT_EQ(opened->seq_num, 1u);
    EXPECT_EQ(opened->type, SwarmMessage::Type::MISSION_SYNC);
    // NOLINTEND(bugprone-unchecked-optional-access)
}

TEST(SwarmSecurity, TamperedFrameIsRejected) {
    SwarmSecurityContext sender(1, secure_cfg());
    SwarmSecurityContext receiver(2, secure_cfg());

    auto frame = sender.seal(make_message(1, 2));
    frame.back() ^= 0x7A;

    const auto opened = receiver.open(frame.data(), frame.size());
    EXPECT_FALSE(opened.has_value());
}

TEST(SwarmSecurity, ReplayIsRejected) {
    SwarmSecurityContext sender(1, secure_cfg());
    SwarmSecurityContext receiver(2, secure_cfg());

    const auto frame = sender.seal(make_message(1, 3));
    ASSERT_TRUE(receiver.open(frame.data(), frame.size()).has_value());
    EXPECT_FALSE(receiver.open(frame.data(), frame.size()).has_value());
}

TEST(SwarmSecurity, WrongSecretIsRejected) {
    SwarmSecurityContext sender(1, secure_cfg());
    auto bad_cfg = secure_cfg();
    bad_cfg.swarm_secret = "wrong-secret";
    SwarmSecurityContext receiver(2, std::move(bad_cfg));

    const auto frame = sender.seal(make_message(1, 4));
    EXPECT_FALSE(receiver.open(frame.data(), frame.size()).has_value());
}

TEST(SwarmSecurity, LedgerChainRejectsBrokenLeaderCommandHistory) {
    SwarmSecurityContext sender(1, secure_cfg());
    SwarmSecurityContext receiver(2, secure_cfg());

    const auto first = sender.seal(make_message(1, 5, SwarmMessage::Type::FORMATION_CMD));
    ASSERT_TRUE(receiver.open(first.data(), first.size()).has_value());

    SwarmSecurityContext restarted_sender(1, secure_cfg());
    const auto second =
        restarted_sender.seal(make_message(1, 6, SwarmMessage::Type::FORMATION_CMD));
    EXPECT_FALSE(receiver.open(second.data(), second.size()).has_value());
}

TEST(V2XElection, LeadershipScoreRewardsHealthyCandidates) {
    SwarmHealthMetrics strong;
    strong.battery_pct = 92.0f;
    strong.motor_health = 0.96f;
    strong.link_quality = 0.90f;
    strong.cpu_headroom = 0.75f;
    strong.thermal_headroom = 0.82f;

    SwarmHealthMetrics weak;
    weak.battery_pct = 28.0f;
    weak.motor_health = 0.41f;
    weak.link_quality = 0.33f;
    weak.cpu_headroom = 0.36f;
    weak.thermal_headroom = 0.40f;

    EXPECT_GT(V2XMeshNetwork::compute_leadership_score(strong),
              V2XMeshNetwork::compute_leadership_score(weak));
}

TEST(V2XElection, EmergencyFaultZeroesLeadershipScore) {
    SwarmHealthMetrics faulted;
    faulted.battery_pct = 90.0f;
    faulted.motor_health = 0.95f;
    faulted.link_quality = 0.9f;
    faulted.cpu_headroom = 0.7f;
    faulted.thermal_headroom = 0.8f;
    faulted.emergency_fault = true;

    EXPECT_FLOAT_EQ(V2XMeshNetwork::compute_leadership_score(faulted), 0.0f);
}

TEST(MotorSensor, ProducesHealthMeasurement) {
    drone::sensors::MotorSensor sensor("motor-test");
    ASSERT_TRUE(sensor.initialize());
    sensor.poll();
    const auto measurement = sensor.latest();
    ASSERT_TRUE(measurement.has_value());
    // See the checked optional assertion above.
    // NOLINTBEGIN(bugprone-unchecked-optional-access)
    EXPECT_GT(measurement->average_health, 0.0f);
    EXPECT_LE(measurement->average_health, 1.0f);
    // NOLINTEND(bugprone-unchecked-optional-access)
}

// Native controller checks: software geometry and command bounds, not flight safety.
TEST(V2XFormation, NominalDiamondTargetsAreDistinct) {
    LeaderFollowerController controller(2, {});
    FormationCommand cmd;
    cmd.shape = FormationCommand::Formation::DIAMOND;
    cmd.spacing_m = 3.0f;
    const Eigen::Vector3d leader(10.0, 20.0, 5.0);
    const auto first = controller.compute_target(leader, cmd, 0);
    const auto second = controller.compute_target(leader, cmd, 1);
    EXPECT_NEAR(first.x(), 13.0, 1e-8);
    EXPECT_NEAR(second.x(), 7.0, 1e-8);
    EXPECT_NEAR(first.y(), 20.0, 1e-8);
    EXPECT_NEAR(second.y(), 20.0, 1e-8);
    EXPECT_GT((first - second).norm(), 5.9);
}

TEST(V2XFormation, VelocityCommandIsBoundedAndReducesNominalError) {
    LeaderFollowerController controller(2, {});
    const Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    const Eigen::Vector3d goal(10.0, 2.0, 0.0);
    const auto velocity = controller.velocity_command(origin, origin, goal, 1.5f, 2.0f);
    EXPECT_LE(velocity.norm(), 2.0 + 1e-8);
    EXPECT_LT((goal - velocity * 0.1).norm(), goal.norm());
}

TEST(V2XFormation, NearbyPeerProducesRepulsion) {
    LeaderFollowerController controller(2, {});
    PeerInfo peer;
    peer.id = 3;
    peer.reachable = true;
    peer.position = Eigen::Vector3d(1.5, 0.0, 0.0);
    peer.velocity = Eigen::Vector3d(-0.5, 0.0, 0.0);
    const Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    const std::vector<PeerInfo> peers{peer};
    const auto velocity = controller.compute_avoidance_velocity(origin, origin, peers);
    EXPECT_LT(velocity.x(), 0.0);
    EXPECT_GT(velocity.norm(), 0.0);
    EXPECT_LE(velocity.norm(), 3.0 + 1e-8);
}

TEST(V2XFormation, AvoidanceStillRespectsOverallCommandSpeedLimit) {
    LeaderFollowerController controller(2, {});
    PeerInfo peer;
    peer.id = 3;
    peer.reachable = true;
    peer.position = Eigen::Vector3d(1.5, 0.0, 0.0);
    const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
    const Eigen::Vector3d goal(20.0, 0.0, 0.0);
    const std::vector<PeerInfo> peers{peer};
    const auto command = controller.velocity_command(zero, zero, goal, peers, {}, 1.5f, 2.0f);
    EXPECT_LE(command.norm(), 2.0 + 1e-8);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
// System Designer and Developer: Md Shahanur Islam Shagor
// Project: UVA GPS Denied Navigation in Dynamic Environments
// Technology: C++, Python, Go, CMake

namespace drone::swarm {
struct EdgeAdmissionTestAccess {
    static void dispatch(V2XMeshNetwork& net, const SwarmMessage& msg) {
        net.dispatch_received_message(msg);
    }
};
} // namespace drone::swarm

TEST(PeerPacketAuth, ProductionDispatchRejectsBeforeApplicationCallback) {
    using namespace drone::security;
    V2XMeshNetwork net(1);
    PacketAuthConfig cfg;
    cfg.shared_secret = "synthetic-regression-secret";
    net.configure_packet_auth(cfg);
    net.set_edge_serialization_mode(EdgeSerializationMode::CBOR);
    size_t messages = 0;
    size_t peers = 0;
    net.on_message([&](const SwarmMessage&) { ++messages; });
    net.on_peer_update([&](const PeerInfo&) { ++peers; });

    EdgePeerPacket packet;
    packet.packet_type = EdgePacketType::HEARTBEAT;
    packet.sender_id = 7;
    packet.sequence_number = 1;
    packet.trust_epoch = 1;
    packet.source = "real";
    packet.ttl_ms = 5000;
    const auto now = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch());
    packet.timestamp_ms = static_cast<uint64_t>(now.count());
    packet.heartbeat = HeartbeatPayload{
        2, 0, 88.0, 0.96, 0.84, false, "nominal", "distributed_autonomy",
    };
    ASSERT_TRUE(signPacket(packet, cfg).accepted());
    SwarmMessage msg;
    msg.type = SwarmMessage::Type::EDGE_PACKET;
    msg.src_id = packet.sender_id;
    const auto dispatch = [&](const EdgePeerPacket& candidate) {
        msg.payload = serialize_edge_packet_cbor(candidate);
        EdgeAdmissionTestAccess::dispatch(net, msg);
    };
    dispatch(packet);
    ASSERT_EQ(messages, 1u);
    ASSERT_EQ(peers, 1u);
    const auto admitted = net.edge_serialization_metrics();
    dispatch(packet);
    auto invalid = packet;
    invalid.sequence_number = 2;
    dispatch(invalid);
    invalid.auth_hook = "unsigned";
    dispatch(invalid);
    msg.payload = {0xff};
    EdgeAdmissionTestAccess::dispatch(net, msg);
    EXPECT_EQ(messages, 1u);
    EXPECT_EQ(peers, 1u);
    const auto rejected = net.edge_serialization_metrics();
    EXPECT_EQ(rejected.last_auth_result, "rejected");
    EXPECT_EQ(rejected.auth_failures, 4u);
    EXPECT_EQ(rejected.encoded_packet_size_bytes, admitted.encoded_packet_size_bytes);
    packet.sequence_number = 2;
    ASSERT_TRUE(signPacket(packet, cfg).accepted());
    dispatch(packet);
    EXPECT_EQ(messages, 2u);
    EXPECT_EQ(peers, 2u);
    EXPECT_EQ(net.edge_serialization_metrics().last_auth_result, "accepted");
}
