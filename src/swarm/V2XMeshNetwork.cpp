// System Designer and Developer: Md Shahanur Islam Shagor
// Project: UVA GPS Denied Navigation in Dynamic Environments
// Technology: C++, Python, Go, CMake

// V2XMeshNetwork.cpp    Swarm comms, leader election, formation control
// Drone Swarm Sensor Fusion  |  Phase 3

#include "swarm/V2XMeshNetwork.hpp"
#include "swarm/EdgePeerProtocol.hpp"
#include "swarm/SwarmSecurity.hpp"
#include "security/PeerPacketAuth.hpp"
#include <cstring>
#include <stdexcept>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>

#ifdef _WIN32
#define _WINSOCK_DEPRECATED_NO_WARNINGS
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "Ws2_32.lib")
#elif defined(__linux__)
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace drone::swarm {

namespace {

constexpr double kAvoidanceEps = 1e-6;
constexpr double kTwoPi = 6.28318530717958647692;
constexpr double kDegToRad = 0.01745329251994329577;
constexpr double kDeadlockEscapeSpeed = 0.8;
constexpr size_t kHeartbeatPayloadSize = 1 + (sizeof(float) * 6) + 1;

Eigen::Vector3d deterministic_separation_axis(uint32_t local_id, uint32_t peer_id) {
    const uint32_t mixed = (local_id * 2654435761u) ^ (peer_id * 2246822519u);
    const double angle = static_cast<double>(mixed) *
                         (kTwoPi / static_cast<double>(std::numeric_limits<uint32_t>::max()));
    return {std::cos(angle), std::sin(angle), 0.15};
}

Eigen::Vector3d deterministic_lateral_axis(const Eigen::Vector3d& preferred_velocity) {
    Eigen::Vector3d axis = preferred_velocity.cross(Eigen::Vector3d::UnitZ());
    if (axis.norm() < kAvoidanceEps) {
        axis = Eigen::Vector3d::UnitY();
    }
    axis.z() = 0.0;
    return axis.normalized();
}

double closing_speed_along(const Eigen::Vector3d& relative_position,
                           const Eigen::Vector3d& relative_velocity) {
    const double distance = std::max(relative_position.norm(), kAvoidanceEps);
    return -relative_velocity.dot(relative_position / distance);
}

} // namespace

//  Wire format header (little-endian)
// [4B magic][4B src_id][4B dst_id][4B seq][8B timestamp][1B type][1B hop]
// [1B ttl][1B pad][2B payload_len][payload...]
static constexpr uint32_t kMagic = 0x56325831; // "V2X1"
static constexpr size_t kHdrSize = 30;

std::vector<uint8_t> SwarmMessage::serialize() const {
    std::vector<uint8_t> out;
    out.reserve(kHdrSize + payload.size());

    auto push32 = [&](uint32_t v) {
        out.push_back(v & 0xFF);
        out.push_back((v >> 8) & 0xFF);
        out.push_back((v >> 16) & 0xFF);
        out.push_back((v >> 24) & 0xFF);
    };
    auto push64 = [&](uint64_t v) {
        for (int i = 0; i < 8; ++i)
            out.push_back((v >> (8 * i)) & 0xFF);
    };
    auto push16 = [&](uint16_t v) {
        out.push_back(v & 0xFF);
        out.push_back((v >> 8) & 0xFF);
    };

    push32(kMagic);
    push32(src_id);
    push32(dst_id);
    push32(seq_num);

    // Timestamp as fixed-point (ns)
    push64(static_cast<uint64_t>(timestamp * 1e9));

    out.push_back(static_cast<uint8_t>(type));
    out.push_back(hop_count);
    out.push_back(ttl);
    out.push_back(0x00); // pad

    push16(static_cast<uint16_t>(payload.size()));
    out.insert(out.end(), payload.begin(), payload.end());

    return out;
}

std::optional<SwarmMessage> SwarmMessage::deserialize(const uint8_t* data, size_t len) {
    if (!data || len < kHdrSize)
        return std::nullopt;

    auto r32 = [&](size_t off) -> uint32_t {
        return static_cast<uint32_t>(data[off]) | (static_cast<uint32_t>(data[off + 1]) << 8) |
               (static_cast<uint32_t>(data[off + 2]) << 16) |
               (static_cast<uint32_t>(data[off + 3]) << 24);
    };
    auto r64 = [&](size_t off) -> uint64_t {
        uint64_t v = 0;
        for (int i = 0; i < 8; ++i)
            v |= static_cast<uint64_t>(data[off + i]) << (8 * i);
        return v;
    };
    auto r16 = [&](size_t off) -> uint16_t {
        return static_cast<uint16_t>(data[off]) | (static_cast<uint16_t>(data[off + 1]) << 8);
    };

    if (r32(0) != kMagic)
        return std::nullopt;

    SwarmMessage msg;
    msg.src_id = r32(4);
    msg.dst_id = r32(8);
    msg.seq_num = r32(12);
    msg.timestamp = static_cast<double>(r64(16)) * 1e-9;
    msg.type = static_cast<Type>(data[24]);
    msg.hop_count = data[25];
    msg.ttl = data[26];
    // data[27] = pad
    msg.payload_len = r16(28);

    if (kHdrSize + msg.payload_len > len)
        return std::nullopt;

    msg.payload.assign(data + kHdrSize, data + kHdrSize + msg.payload_len);
    return msg;
}

// PeerInfo

bool PeerInfo::is_stale(double timeout_s) const {
    const double now =
        std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    return (now - last_seen_ts) > timeout_s;
}

// V2XMeshNetwork

V2XMeshNetwork::V2XMeshNetwork(uint32_t local_id, std::string multicast_group, uint16_t port)
    : local_id_(local_id), multicast_group_(std::move(multicast_group)), port_(port),
      edge_state_cache_({}), edge_consensus_(local_id) {
    logger_ = spdlog::get("V2X");
    if (!logger_)
        logger_ = spdlog::stdout_color_mt("V2X");
}

V2XMeshNetwork::~V2XMeshNetwork() {
    stop();
}

bool V2XMeshNetwork::start() {
    if (running_.exchange(true))
        return true;

#ifdef _WIN32
    WSADATA wsa_data;
    if (WSAStartup(MAKEWORD(2, 2), &wsa_data) != 0) {
        running_.store(false);
        return false;
    }

    sock_ = static_cast<int>(::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP));
    if (sock_ < 0) {
        running_.store(false);
        return false;
    }

    BOOL yes = TRUE;
    ::setsockopt(sock_, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&yes), sizeof(yes));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port_);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (::bind(sock_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        stop();
        return false;
    }

    u_long non_blocking = 1;
    ::ioctlsocket(static_cast<SOCKET>(sock_), FIONBIO, &non_blocking);
#elif defined(__linux__)
    // Create UDP socket
    sock_ = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock_ < 0) {
        logger_->error("V2X socket creation failed");
        running_.store(false);
        return false;
    }

    // Enable broadcast + multicast
    int yes = 1;
    ::setsockopt(sock_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    ::setsockopt(sock_, SOL_SOCKET, SO_REUSEPORT, &yes, sizeof(yes));

    // Bind
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port_);
    addr.sin_addr.s_addr = INADDR_ANY;
    if (::bind(sock_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        logger_->error("V2X bind failed on port {}", port_);
    }

    // Join multicast group
    ip_mreq mreq{};
    mreq.imr_multiaddr.s_addr = ::inet_addr(multicast_group_.c_str());
    mreq.imr_interface.s_addr = INADDR_ANY;
    ::setsockopt(sock_, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq, sizeof(mreq));

    // Set TTL for multicast
    int ttl = 16;
    ::setsockopt(sock_, IPPROTO_IP, IP_MULTICAST_TTL, &ttl, sizeof(ttl));
#endif

    recv_thread_ = std::thread([this] { recv_loop(); });
    heartbeat_thread_ = std::thread([this] { heartbeat_loop(); });

    logger_->info("V2X mesh started. ID={} group={} port={}", local_id_, multicast_group_, port_);
    return true;
}

void V2XMeshNetwork::stop() {
    if (!running_.exchange(false))
        return;

    if (sock_ >= 0) {
        broadcast_edge_packet(build_edge_goodbye_packet());
    }

#ifdef _WIN32
    if (sock_ >= 0) {
        ::closesocket(static_cast<SOCKET>(sock_));
        sock_ = -1;
    }
    WSACleanup();
#elif defined(__linux__)
    if (sock_ >= 0) {
        ::close(sock_);
        sock_ = -1;
    }
#endif

    if (recv_thread_.joinable())
        recv_thread_.join();
    if (heartbeat_thread_.joinable())
        heartbeat_thread_.join();

    logger_->info("V2X mesh stopped. TX={} RX={} loss={:.1f}%", tx_count_, rx_count_,
                  packet_loss_pct_);
}

bool V2XMeshNetwork::broadcast(SwarmMessage::Type type, std::vector<uint8_t> payload) {
    SwarmMessage msg;
    msg.src_id = local_id_;
    msg.dst_id = 0xFFFFFFFF;
    msg.seq_num = ++seq_counter_;
    msg.timestamp =
        std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    msg.type = type;
    msg.ttl = 8;
    msg.payload = std::move(payload);
    msg.payload_len = static_cast<uint16_t>(msg.payload.size());

    const auto bytes = (security_ && security_->enabled()) ? security_->seal(msg) : msg.serialize();
    if (bytes.size() > kMaxPayload)
        return false;

#if defined(_WIN32) || defined(__linux__)
    sockaddr_in dest{};
    dest.sin_family = AF_INET;
    dest.sin_port = htons(port_);
    dest.sin_addr.s_addr = ::inet_addr(multicast_group_.c_str());

#ifdef _WIN32
    const int sent = ::sendto(
        static_cast<SOCKET>(sock_), reinterpret_cast<const char*>(bytes.data()),
        static_cast<int>(bytes.size()), 0, reinterpret_cast<const sockaddr*>(&dest), sizeof(dest));
#else
    const ssize_t sent = ::sendto(sock_, bytes.data(), bytes.size(), 0,
                                  reinterpret_cast<sockaddr*>(&dest), sizeof(dest));
#endif

    if (sent < 0) {
        logger_->warn("V2X broadcast failed (type={})", static_cast<int>(type));
        return false;
    }
#endif

    ++tx_count_;
    if (type == SwarmMessage::Type::EDGE_PACKET) {
        edge_tx_bytes_.fetch_add(bytes.size());
    }
    return true;
}

bool V2XMeshNetwork::unicast(uint32_t dst, SwarmMessage::Type type, std::vector<uint8_t> payload) {
    SwarmMessage msg;
    msg.src_id = local_id_;
    msg.dst_id = dst;
    msg.seq_num = ++seq_counter_;
    msg.timestamp =
        std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    msg.type = type;
    msg.ttl = 8;
    msg.payload = std::move(payload);
    msg.payload_len = static_cast<uint16_t>(msg.payload.size());

    const auto bytes = (security_ && security_->enabled()) ? security_->seal(msg) : msg.serialize();
    if (bytes.size() > kMaxPayload)
        return false;

#if defined(_WIN32) || defined(__linux__)
    sockaddr_in dest{};
    dest.sin_family = AF_INET;
    dest.sin_port = htons(port_);
    dest.sin_addr.s_addr = ::inet_addr(multicast_group_.c_str());

#ifdef _WIN32
    const int sent = ::sendto(
        static_cast<SOCKET>(sock_), reinterpret_cast<const char*>(bytes.data()),
        static_cast<int>(bytes.size()), 0, reinterpret_cast<const sockaddr*>(&dest), sizeof(dest));
#else
    const ssize_t sent = ::sendto(sock_, bytes.data(), bytes.size(), 0,
                                  reinterpret_cast<sockaddr*>(&dest), sizeof(dest));
#endif

    if (sent < 0) {
        logger_->warn("V2X unicast failed (dst={} type={})", dst, static_cast<int>(type));
        return false;
    }
#endif

    ++tx_count_;
    if (type == SwarmMessage::Type::EDGE_PACKET) {
        edge_tx_bytes_.fetch_add(bytes.size());
    }
    return true;
}

bool V2XMeshNetwork::send_formation(const FormationCommand& cmd) {
    if (role_.load() != DroneRole::LEADER) {
        logger_->warn("V2X: node {} rejected formation broadcast because it is not leader",
                      local_id_);
        return false;
    }

    std::vector<uint8_t> payload(sizeof(uint8_t) + sizeof(float) * 3 + sizeof(double) * 3);
    size_t offset = 0;

    payload[offset++] = static_cast<uint8_t>(cmd.shape);

    std::memcpy(payload.data() + offset, &cmd.spacing_m, sizeof(cmd.spacing_m));
    offset += sizeof(cmd.spacing_m);

    std::memcpy(payload.data() + offset, &cmd.altitude_m, sizeof(cmd.altitude_m));
    offset += sizeof(cmd.altitude_m);

    std::memcpy(payload.data() + offset, cmd.leader_target.data(), sizeof(double) * 3);
    offset += sizeof(double) * 3;

    std::memcpy(payload.data() + offset, &cmd.velocity_mps, sizeof(cmd.velocity_mps));
    return broadcast(SwarmMessage::Type::FORMATION_CMD, std::move(payload));
}

void V2XMeshNetwork::recv_loop() {
    std::vector<uint8_t> buf(kMaxPayload);

    while (running_.load()) {
#if defined(_WIN32) || defined(__linux__)
        sockaddr_in sender{};
#ifdef _WIN32
        int sender_len = sizeof(sender);
#else
        socklen_t sender_len = sizeof(sender);
#endif

#ifdef _WIN32
        const int n = ::recvfrom(static_cast<SOCKET>(sock_), reinterpret_cast<char*>(buf.data()),
                                 static_cast<int>(buf.size()), 0,
                                 reinterpret_cast<sockaddr*>(&sender), &sender_len);
#else
        const ssize_t n = ::recvfrom(sock_, buf.data(), buf.size(), MSG_DONTWAIT,
                                     reinterpret_cast<sockaddr*>(&sender), &sender_len);
#endif

        if (n <= 0) {
            std::this_thread::sleep_for(std::chrono::microseconds(500));
            continue;
        }

        ++rx_count_;
        std::optional<SwarmMessage> msg;
        if (security_ && security_->enabled()) {
            msg = security_->open(buf.data(), static_cast<size_t>(n));
            if (!msg.has_value() && logger_) {
                logger_->warn("V2X secure frame rejected: {}", security_->last_error());
            }
        } else {
            msg = SwarmMessage::deserialize(buf.data(), static_cast<size_t>(n));
        }
        if (msg && msg->src_id != local_id_) { // ignore own broadcasts
            if (msg->type == SwarmMessage::Type::EDGE_PACKET) {
                edge_rx_bytes_.fetch_add(static_cast<uint64_t>(n));
            }
            handle_message(*msg);
            if (msg_cb_)
                msg_cb_(*msg);
        }
#else
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
#endif
    }
}

void V2XMeshNetwork::heartbeat_loop() {
    uint32_t loop_count = 0;
    while (running_.load()) {
        broadcast(SwarmMessage::Type::HEARTBEAT, build_heartbeat_payload());
        broadcast_edge_packet(build_edge_heartbeat_packet());
        if ((loop_count % 2u) == 0u) {
            broadcast_edge_packet(build_edge_pose_packet());
            broadcast_edge_packet(build_edge_health_packet());
        }
        if ((loop_count % 3u) == 0u) {
            broadcast_edge_packet(build_edge_obstacle_packet());
            broadcast_edge_packet(build_edge_consensus_packet());
        }
        if ((loop_count % 5u) == 0u) {
            const auto threat_packet = build_edge_threat_packet();
            if (threat_packet.threat_digest.has_value() &&
                threat_packet.threat_digest->threat_level != "none") {
                broadcast_edge_packet(threat_packet);
            }
        }
        if (local_health().emergency_fault) {
            broadcast_edge_packet(build_edge_emergency_packet());
        }
        expire_stale_peers();
        std::this_thread::sleep_for(std::chrono::duration<double>(kHeartbeatInterval_s));
        ++loop_count;
    }
}

void V2XMeshNetwork::handle_heartbeat(const SwarmMessage& msg) {
    std::optional<PeerInfo> updated_peer;
    bool force_re_election = false;
    {
        std::lock_guard lock(peers_mutex_);
        auto& peer = peers_[msg.src_id];
        peer.id = msg.src_id;
        peer.last_seen_ts = msg.timestamp;
        peer.seq_last = msg.seq_num;
        peer.reachable = true;

        if (msg.payload.size() >= kHeartbeatPayloadSize) {
            peer.role = static_cast<DroneRole>(msg.payload[0]);
            size_t offset = 1;
            auto read_metric = [&](float& value) {
                std::memcpy(&value, msg.payload.data() + offset, sizeof(float));
                offset += sizeof(float);
            };
            read_metric(peer.health.battery_pct);
            read_metric(peer.health.motor_health);
            read_metric(peer.health.link_quality);
            read_metric(peer.health.cpu_headroom);
            read_metric(peer.health.thermal_headroom);
            read_metric(peer.health.leadership_score);
            peer.health.emergency_fault = (msg.payload[offset] != 0);
            peer.battery_pct = peer.health.battery_pct;
        } else if (msg.payload.size() >= 5) {
            peer.role = static_cast<DroneRole>(msg.payload[0]);
            std::memcpy(&peer.battery_pct, &msg.payload[1], sizeof(float));
            peer.health.battery_pct = peer.battery_pct;
            peer.health.leadership_score = compute_leadership_score(peer.health);
        }

        if (peer.role == DroneRole::LEADER) {
            leader_id_.store(peer.id);
            force_re_election = should_force_re_election(peer);
        }
        updated_peer = peer;
    }

    if (updated_peer && peer_cb_) {
        peer_cb_(*updated_peer);
    }
    if (force_re_election) {
        logger_->warn("V2X: leader {} degraded, triggering MCSS re-election", msg.src_id);
        trigger_election();
    }
}

void V2XMeshNetwork::handle_message(const SwarmMessage& msg) {
    switch (msg.type) {
    case SwarmMessage::Type::HEARTBEAT:
        handle_heartbeat(msg);
        break;
    case SwarmMessage::Type::LEADER_ELECT:
        handle_election(msg);
        break;
    case SwarmMessage::Type::POSE_UPDATE:
        handle_pose_update(msg);
        break;
    case SwarmMessage::Type::EDGE_PACKET:
        handle_edge_packet(msg);
        break;
    case SwarmMessage::Type::FORMATION_CMD:
    default:
        break;
    }
}

// MCSS-style leader election

void V2XMeshNetwork::trigger_election() {
    if (election_ongoing_.exchange(true))
        return;
    logger_->info("V2X election triggered by node {}", local_id_);

    auto health = local_health();
    health.leadership_score = compute_leadership_score(health);
    set_local_health(health);

    std::vector<uint8_t> payload(sizeof(uint32_t) + sizeof(float));
    std::memcpy(payload.data(), &local_id_, 4);
    std::memcpy(payload.data() + sizeof(uint32_t), &health.leadership_score, sizeof(float));
    broadcast(SwarmMessage::Type::LEADER_ELECT, payload);

    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    uint32_t best_id = local_id_;
    float best_score = health.leadership_score;
    float best_battery = health.battery_pct;
    {
        std::lock_guard lock(peers_mutex_);
        for (const auto& [id, peer] : peers_) {
            if (!peer.reachable)
                continue;

            const bool better_score = peer.health.leadership_score > best_score;
            const bool better_battery =
                std::abs(peer.health.leadership_score - best_score) < 1e-4f &&
                peer.health.battery_pct > best_battery;
            const bool tie_break = std::abs(peer.health.leadership_score - best_score) < 1e-4f &&
                                   std::abs(peer.health.battery_pct - best_battery) < 1e-4f &&
                                   id > best_id;
            if (better_score || better_battery || tie_break) {
                best_id = id;
                best_score = peer.health.leadership_score;
                best_battery = peer.health.battery_pct;
            }
        }
    }

    if (best_id == local_id_) {
        role_.store(DroneRole::LEADER);
        leader_id_.store(local_id_);
        logger_->info("V2X: node {} elected LEADER with score {:.3f}", local_id_, best_score);
    } else {
        role_.store(DroneRole::FOLLOWER);
        leader_id_.store(best_id);
        logger_->info("V2X: node {} is FOLLOWER (leader={} score {:.3f})", local_id_, best_id,
                      best_score);
    }
    election_ongoing_.store(false);
}

void V2XMeshNetwork::handle_election(const SwarmMessage& msg) {
    if (msg.payload.size() < sizeof(uint32_t))
        return;
    uint32_t candidate_id;
    std::memcpy(&candidate_id, msg.payload.data(), sizeof(uint32_t));

    float candidate_score = 0.0f;
    if (msg.payload.size() >= sizeof(uint32_t) + sizeof(float)) {
        std::memcpy(&candidate_score, msg.payload.data() + sizeof(uint32_t), sizeof(float));
    }

    {
        std::lock_guard lock(peers_mutex_);
        auto& peer = peers_[candidate_id];
        peer.id = candidate_id;
        peer.reachable = true;
        peer.last_seen_ts = msg.timestamp;
        peer.health.leadership_score = candidate_score;
    }

    const auto local = local_health();
    const bool remote_wins =
        (candidate_score > local.leadership_score) ||
        (std::abs(candidate_score - local.leadership_score) < 1e-4f && candidate_id > local_id_);
    if (remote_wins && role_.load() == DroneRole::LEADER) {
        role_.store(DroneRole::FOLLOWER);
        leader_id_.store(candidate_id);
        logger_->info("V2X: stepping down, new leader={} score={:.3f}", candidate_id,
                      candidate_score);
    }
}

void V2XMeshNetwork::handle_pose_update(const SwarmMessage& msg) {
    if (msg.payload.size() < 24)
        return;
    Eigen::Vector3d pos;
    std::memcpy(pos.data(), msg.payload.data(), 24);

    std::lock_guard lock(peers_mutex_);
    auto& peer = peers_[msg.src_id];
    peer.id = msg.src_id;
    peer.position = pos;
    if (msg.payload.size() >= 48) {
        std::memcpy(peer.velocity.data(), msg.payload.data() + 24, 24);
    }
    peer.last_seen_ts = msg.timestamp;
}

void V2XMeshNetwork::handle_edge_packet(const SwarmMessage& msg) {
    EdgeSerializationMode mode;
    {
        std::lock_guard lock(edge_serialization_metrics_mutex_);
        mode = edge_serialization_mode_;
    }
    EdgeSerializationMetrics parse_metrics;
    const auto parsed = parse_edge_packet(msg.payload, mode, &parse_metrics);
    if (!parsed.ok) {
        if (logger_) {
            logger_->warn("V2X edge packet parse rejected from {}: {}", msg.src_id, parsed.error);
        }
        return;
    }
    if (parsed.packet.sender_id != msg.src_id) {
        if (logger_) {
            logger_->warn("V2X edge packet rejected from {}: envelope sender mismatch ({})",
                          msg.src_id, parsed.packet.sender_id);
        }
        return;
    }

    {
        std::lock_guard lock(edge_serialization_metrics_mutex_);
        edge_serialization_metrics_.mode = mode;
        edge_serialization_metrics_.encoded_packet_size_bytes =
            parse_metrics.encoded_packet_size_bytes;
        edge_serialization_metrics_.json_equivalent_size_bytes =
            parse_metrics.json_equivalent_size_bytes;
        edge_serialization_metrics_.deserialization_time_us = parse_metrics.deserialization_time_us;
        edge_serialization_metrics_.compression_ratio_vs_json =
            parse_metrics.compression_ratio_vs_json;
        edge_serialization_metrics_.estimated = false;
    }
    edge_rx_bytes_.fetch_add(msg.payload.size(), std::memory_order_relaxed);

    const auto clock = edge_clock_now();
    if (!clock.has_value()) {
        if (logger_) {
            logger_->warn("V2X edge packet rejected: trusted clock holdover exhausted");
        }
        return;
    }
    const auto reading = clock.value_or(drone::security::PeerClockReading{});
    const auto now_ms = reading.timestamp_ms;

    // Authenticate first; the cache performs atomic sliding-window replay admission.
    // Passing the monotonic watermark here would incorrectly reject valid reordering.
    const auto uncertainty = reading.uncertainty_ms;
    const auto auth = drone::security::verifyPacket(parsed.packet, packet_auth_config_, now_ms,
                                                    std::nullopt, uncertainty);
    {
        std::lock_guard lock(edge_serialization_metrics_mutex_);
        edge_serialization_metrics_.auth_mode =
            std::string(drone::security::to_string(packet_auth_config_.mode));
        edge_serialization_metrics_.last_auth_result =
            std::string(drone::security::to_string(auth.result));
        edge_serialization_metrics_.pqc_ready_status =
            packet_auth_config_.mode == drone::security::AuthMode::PQC_HYBRID_PLACEHOLDER
                ? "roadmap_only"
                : "planned";
        edge_last_auth_result_ = edge_serialization_metrics_.last_auth_result;
        if (auth.result == drone::security::PacketAuthResult::MISSING_SIGNATURE) {
            edge_serialization_metrics_.unsigned_packets = edge_unsigned_packets_.fetch_add(1) + 1;
        } else {
            edge_serialization_metrics_.unsigned_packets = edge_unsigned_packets_.load();
        }
    }
    if (!auth.accepted()) {
        const auto failures = edge_auth_failures_.fetch_add(1) + 1;
        {
            std::lock_guard lock(edge_serialization_metrics_mutex_);
            edge_serialization_metrics_.auth_failures = failures;
        }
        if (logger_) {
            logger_->warn("V2X edge packet auth rejected from {}: {} ({})", msg.src_id,
                          drone::security::to_string(auth.result), auth.reason);
        }
        return;
    }

    const auto observed =
        edge_state_cache_.observe_packet(parsed.packet, now_ms, msg.payload.size());
    if (!observed.accepted) {
        if (logger_) {
            logger_->warn("V2X edge packet rejected from {}: {}", msg.src_id, observed.reason);
        }
        return;
    }

    edge_consensus_.observe_packet(parsed.packet, edge_state_cache_);

    std::optional<PeerInfo> updated_peer;
    if (const auto cached = edge_state_cache_.peer_state(parsed.packet.sender_id);
        cached.has_value()) {
        std::lock_guard lock(peers_mutex_);
        auto& peer = peers_[parsed.packet.sender_id];
        peer.id = parsed.packet.sender_id;
        // Use the local monotonic clock for liveness, independent of wire timestamp skew.
        const auto peer_seen_at = std::chrono::steady_clock::now();
        peer.last_seen_ts = std::chrono::duration<double>(peer_seen_at.time_since_epoch()).count();
        peer.seq_last = cached->last_sequence_number;
        peer.reachable = !cached->stale;
        peer.position = cached->position;
        peer.velocity = cached->velocity;
        if (parsed.packet.heartbeat.has_value()) {
            peer.battery_pct = static_cast<float>(parsed.packet.heartbeat->battery_pct);
            peer.health.battery_pct = static_cast<float>(parsed.packet.heartbeat->battery_pct);
            peer.health.motor_health = static_cast<float>(parsed.packet.heartbeat->motor_health);
            peer.health.link_quality = static_cast<float>(parsed.packet.heartbeat->link_quality);
        }
        peer.health.link_quality =
            static_cast<float>(std::clamp(cached->mesh_bandwidth_kbps / 256.0, 0.0, 1.0));
        peer.health.emergency_fault = cached->emergency_fault;
        updated_peer = peer;
    }
    if (updated_peer.has_value() && peer_cb_) {
        peer_cb_(*updated_peer);
    }
}

// peer liveness and leader-loss detection
void V2XMeshNetwork::expire_stale_peers() {
    bool leader_lost = false;
    const auto clock = edge_clock_now();
    if (clock.has_value()) {
        edge_state_cache_.expire(clock.value_or(drone::security::PeerClockReading{}).timestamp_ms);
    } else {
        // Loss of trusted time invalidates presentation, not security history.
        edge_state_cache_.clear();
    }
    edge_consensus_.expire(edge_state_cache_);
    {
        std::lock_guard lock(peers_mutex_);
        for (auto& [id, peer] : peers_) {
            if (peer.is_stale(kPeerTimeout_s)) {
                peer.reachable = false;
                logger_->warn("V2X: peer {} marked unreachable (last seen {:.1f}s ago)", id,
                              std::chrono::duration<double>(
                                  std::chrono::steady_clock::now().time_since_epoch())
                                      .count() -
                                  peer.last_seen_ts);
                if (leader_id_.load() == id) {
                    leader_lost = true;
                }
            }
        }
    }

    if (leader_lost) {
        leader_id_.store(0);
        role_.store(DroneRole::CANDIDATE);
        logger_->warn("V2X: current leader lost, triggering decentralized re-election");
        trigger_election();
    }
}

// active peer snapshot
std::vector<PeerInfo> V2XMeshNetwork::active_peers() const {
    std::lock_guard lock(peers_mutex_);
    std::vector<PeerInfo> out;
    out.reserve(peers_.size());
    for (const auto& [id, p] : peers_)
        if (p.reachable)
            out.push_back(p);
    return out;
}

size_t V2XMeshNetwork::peer_count() const {
    return edge_state_cache_.peer_count();
}

size_t V2XMeshNetwork::stale_peer_count() const {
    return edge_state_cache_.stale_peer_count();
}

size_t V2XMeshNetwork::safety_eligible_peer_count() const {
    return edge_state_cache_.safety_eligible_peer_count();
}

std::string V2XMeshNetwork::consensus_state() const {
    return edge_consensus_.snapshot(edge_state_cache_).state;
}

uint64_t V2XMeshNetwork::consensus_epoch() const {
    return edge_consensus_.snapshot(edge_state_cache_).consensus_epoch;
}

std::string V2XMeshNetwork::edge_health_status() const {
    std::lock_guard lock(local_edge_state_mutex_);
    return local_edge_state_.edge_health_status;
}

std::string V2XMeshNetwork::autonomy_state() const {
    std::lock_guard lock(local_edge_state_mutex_);
    return local_edge_state_.autonomy_state;
}

float V2XMeshNetwork::mesh_bandwidth_kbps() const {
    std::lock_guard lock(local_edge_state_mutex_);
    const double transmitted = static_cast<double>(edge_tx_bytes_.load());
    const double received = static_cast<double>(edge_rx_bytes_.load());
    return static_cast<float>(local_edge_state_.mesh_bandwidth_kbps +
                              (transmitted + received) / 128.0);
}

bool V2XMeshNetwork::disconnected_operation() const {
    std::lock_guard lock(local_edge_state_mutex_);
    return local_edge_state_.disconnected_operation || edge_state_cache_.disconnected_operation();
}

bool V2XMeshNetwork::split_swarm_isolated() const {
    return edge_state_cache_.split_swarm_isolated();
}

EdgeSerializationMode V2XMeshNetwork::edge_serialization_mode() const {
    std::lock_guard lock(edge_serialization_metrics_mutex_);
    return edge_serialization_mode_;
}

EdgeSerializationMetrics V2XMeshNetwork::edge_serialization_metrics() const {
    std::lock_guard lock(edge_serialization_metrics_mutex_);
    return edge_serialization_metrics_;
}

std::vector<uint8_t> V2XMeshNetwork::build_heartbeat_payload() const {
    const auto health = local_health();
    std::vector<uint8_t> p(kHeartbeatPayloadSize);
    p[0] = static_cast<uint8_t>(role_.load());
    size_t offset = 1;
    auto write_metric = [&](float value) {
        std::memcpy(p.data() + offset, &value, sizeof(float));
        offset += sizeof(float);
    };
    write_metric(health.battery_pct);
    write_metric(health.motor_health);
    write_metric(health.link_quality);
    write_metric(health.cpu_headroom);
    write_metric(health.thermal_headroom);
    write_metric(health.leadership_score);
    p[offset] = static_cast<uint8_t>(health.emergency_fault ? 1 : 0);
    return p;
}

std::optional<drone::security::PeerClockReading> V2XMeshNetwork::edge_clock_now() const {
    using namespace std::chrono;
    if (packet_auth_config_.clock_holdover.max_elapsed_ms == 0u) {
        const auto wall = duration_cast<milliseconds>(system_clock::now().time_since_epoch());
        if (wall.count() < 0) {
            return std::nullopt;
        }
        return drone::security::PeerClockReading{static_cast<uint64_t>(wall.count()), 0u};
    }
    const auto elapsed =
        duration_cast<milliseconds>(steady_clock::now() - edge_clock_anchor_steady_);
    if (elapsed.count() < 0) {
        return std::nullopt;
    }
    const auto elapsed_ms = static_cast<uint64_t>(elapsed.count());
    const auto& policy = packet_auth_config_.clock_holdover;
    return drone::security::read_peer_clock_holdover(edge_clock_anchor_ms_, elapsed_ms, policy);
}

bool V2XMeshNetwork::broadcast_edge_packet(const EdgePeerPacket& packet) {
    if (packet.sequence_number == 0u) {
        if (logger_) {
            logger_->warn("V2X outbound sequence exhausted; provision a new epoch before restart");
        }
        return false;
    }
    EdgeSerializationMode mode;
    {
        std::lock_guard lock(edge_serialization_metrics_mutex_);
        mode = edge_serialization_mode_;
    }
    EdgeSerializationMetrics metrics;
    auto signed_packet = packet;
    if (packet_auth_config_.clock_holdover.max_elapsed_ms != 0u) {
        const auto clock = edge_clock_now();
        if (!clock.has_value()) {
            return false;
        }
        signed_packet.timestamp_ms =
            clock.value_or(drone::security::PeerClockReading{}).timestamp_ms;
    }
    if (packet_auth_config_.derive_per_node_epoch_keys) {
        // The configured packet-key epoch is distinct from firmware/telemetry state.
        signed_packet.trust_epoch = packet_auth_config_.trust_epoch;
    }
    const auto auth = drone::security::signPacket(signed_packet, packet_auth_config_);
    {
        std::lock_guard lock(edge_serialization_metrics_mutex_);
        edge_serialization_metrics_.auth_mode =
            std::string(drone::security::to_string(packet_auth_config_.mode));
        edge_serialization_metrics_.last_auth_result =
            std::string(drone::security::to_string(auth.result));
        edge_serialization_metrics_.pqc_ready_status =
            packet_auth_config_.mode == drone::security::AuthMode::PQC_HYBRID_PLACEHOLDER
                ? "roadmap_only"
                : "planned";
        edge_last_auth_result_ = edge_serialization_metrics_.last_auth_result;
        edge_serialization_metrics_.auth_failures = edge_auth_failures_.load();
        edge_serialization_metrics_.unsigned_packets = edge_unsigned_packets_.load();
    }
    if (!auth.accepted()) {
        if (logger_) {
            logger_->warn("V2X edge packet signing skipped: {} ({})",
                          drone::security::to_string(auth.result), auth.reason);
        }
        return false;
    }
    auto wire = serialize_edge_packet(signed_packet, mode, &metrics);
    if (wire.size() > kMaxEdgeWireBytes) {
        return false;
    }
    const bool ok = broadcast(SwarmMessage::Type::EDGE_PACKET, wire);
    if (ok) {
        std::lock_guard lock(edge_serialization_metrics_mutex_);
        edge_serialization_metrics_.mode = mode;
        edge_serialization_metrics_.encoded_packet_size_bytes = metrics.encoded_packet_size_bytes;
        edge_serialization_metrics_.json_equivalent_size_bytes = metrics.json_equivalent_size_bytes;
        edge_serialization_metrics_.serialization_time_us = metrics.serialization_time_us;
        edge_serialization_metrics_.compression_ratio_vs_json = metrics.compression_ratio_vs_json;
        edge_serialization_metrics_.auth_mode =
            std::string(drone::security::to_string(packet_auth_config_.mode));
        edge_serialization_metrics_.last_auth_result =
            std::string(drone::security::to_string(auth.result));
        edge_serialization_metrics_.auth_failures = edge_auth_failures_.load();
        edge_serialization_metrics_.unsigned_packets = edge_unsigned_packets_.load();
        edge_serialization_metrics_.pqc_ready_status =
            packet_auth_config_.mode == drone::security::AuthMode::PQC_HYBRID_PLACEHOLDER
                ? "roadmap_only"
                : "planned";
        edge_serialization_metrics_.estimated = false;
        edge_tx_bytes_.fetch_add(wire.size(), std::memory_order_relaxed);
    }
    return ok;
}

EdgePeerPacket V2XMeshNetwork::build_edge_heartbeat_packet() const {
    LocalEdgeState edge_state;
    {
        std::lock_guard lock(local_edge_state_mutex_);
        edge_state = local_edge_state_;
    }
    const auto health = local_health();
    EdgePeerPacket packet;
    packet.packet_type = EdgePacketType::HEARTBEAT;
    packet.sender_id = local_id_;
    packet.timestamp_ms =
        static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::system_clock::now().time_since_epoch())
                                  .count());
    packet.sequence_number = reserve_edge_sequence(last_edge_sequence_);
    packet.trust_epoch = edge_state.trust_epoch;
    packet.source = edge_state.source;
    packet.ttl_ms = 900;
    packet.auth_hook = security_enabled() ? "swarm-security-hook" : "unsigned";
    packet.heartbeat = HeartbeatPayload{
        static_cast<int>(peer_count()),
        static_cast<int>(stale_peer_count()),
        health.battery_pct,
        health.motor_health,
        health.link_quality,
        health.emergency_fault,
        edge_health_status(),
        autonomy_state(),
    };
    return packet;
}

EdgePeerPacket V2XMeshNetwork::build_edge_pose_packet() const {
    std::lock_guard lock(local_edge_state_mutex_);
    EdgePeerPacket packet;
    packet.packet_type = EdgePacketType::POSE_STATE;
    packet.sender_id = local_id_;
    packet.timestamp_ms =
        static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::system_clock::now().time_since_epoch())
                                  .count());
    packet.sequence_number = reserve_edge_sequence(last_edge_sequence_);
    packet.trust_epoch = local_edge_state_.trust_epoch;
    packet.source = local_edge_state_.source;
    packet.ttl_ms = 700;
    packet.auth_hook = security_enabled() ? "swarm-security-hook" : "unsigned";
    packet.pose_state = PoseStatePayload{
        local_edge_state_.position,
        local_edge_state_.velocity,
        local_edge_state_.localization_confidence,
    };
    return packet;
}

EdgePeerPacket V2XMeshNetwork::build_edge_health_packet() const {
    std::lock_guard lock(local_edge_state_mutex_);
    EdgePeerPacket packet;
    packet.packet_type = EdgePacketType::EDGE_HEALTH;
    packet.sender_id = local_id_;
    packet.timestamp_ms =
        static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::system_clock::now().time_since_epoch())
                                  .count());
    packet.sequence_number = reserve_edge_sequence(last_edge_sequence_);
    packet.trust_epoch = local_edge_state_.trust_epoch;
    packet.source = local_edge_state_.source;
    packet.ttl_ms = 1000;
    packet.auth_hook = security_enabled() ? "swarm-security-hook" : "unsigned";
    packet.edge_health = EdgeHealthPayload{
        local_edge_state_.edge_health_status,
        local_edge_state_.autonomy_state,
        edge_consensus_.snapshot(edge_state_cache_).state,
        local_edge_state_.mesh_bandwidth_kbps,
        local_edge_state_.disconnected_operation,
    };
    return packet;
}

EdgePeerPacket V2XMeshNetwork::build_edge_obstacle_packet() const {
    std::lock_guard lock(local_edge_state_mutex_);
    EdgePeerPacket packet;
    packet.packet_type = EdgePacketType::OBSTACLE_DIGEST;
    packet.sender_id = local_id_;
    packet.timestamp_ms =
        static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::system_clock::now().time_since_epoch())
                                  .count());
    packet.sequence_number = reserve_edge_sequence(last_edge_sequence_);
    packet.trust_epoch = local_edge_state_.trust_epoch;
    packet.source = local_edge_state_.source;
    packet.ttl_ms = 1200;
    packet.auth_hook = security_enabled() ? "swarm-security-hook" : "unsigned";
    packet.obstacle_digest = ObstacleDigestPayload{
        local_edge_state_.local_obstacle_count,
        local_edge_state_.shared_obstacle_count,
        600,
        "edge-obstacles",
    };
    return packet;
}

EdgePeerPacket V2XMeshNetwork::build_edge_threat_packet() const {
    std::lock_guard lock(local_edge_state_mutex_);
    EdgePeerPacket packet;
    packet.packet_type = EdgePacketType::THREAT_DIGEST;
    packet.sender_id = local_id_;
    packet.timestamp_ms =
        static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::system_clock::now().time_since_epoch())
                                  .count());
    packet.sequence_number = reserve_edge_sequence(last_edge_sequence_);
    packet.trust_epoch = local_edge_state_.trust_epoch;
    packet.source = local_edge_state_.source;
    packet.ttl_ms = 1000;
    packet.auth_hook = security_enabled() ? "swarm-security-hook" : "unsigned";
    packet.threat_digest = ThreatDigestPayload{
        local_edge_state_.threat_level,
        local_edge_state_.threat_summary,
        local_edge_state_.threat_level == "none" ? 0.0 : 0.8,
    };
    return packet;
}

EdgePeerPacket V2XMeshNetwork::build_edge_consensus_packet() const {
    std::lock_guard lock(local_edge_state_mutex_);
    const auto consensus = edge_consensus_.snapshot(edge_state_cache_);
    EdgePeerPacket packet;
    packet.packet_type = EdgePacketType::CONSENSUS_STATE;
    packet.sender_id = local_id_;
    packet.timestamp_ms =
        static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::system_clock::now().time_since_epoch())
                                  .count());
    packet.sequence_number = reserve_edge_sequence(last_edge_sequence_);
    packet.trust_epoch = local_edge_state_.trust_epoch;
    packet.source = local_edge_state_.source;
    packet.ttl_ms = 1400;
    packet.auth_hook = security_enabled() ? "swarm-security-hook" : "unsigned";
    packet.consensus_state = ConsensusStatePayload{
        consensus.proposal_type,
        consensus.state,
        std::max(consensus.consensus_epoch, local_edge_state_.consensus_epoch),
        std::max(
            consensus.quorum_count,
            static_cast<int>(safety_eligible_peer_count() > 0 ? safety_eligible_peer_count() : 1)),
        consensus.local_safety_override,
    };
    return packet;
}

EdgePeerPacket V2XMeshNetwork::build_edge_emergency_packet() const {
    std::lock_guard lock(local_edge_state_mutex_);
    EdgePeerPacket packet;
    packet.packet_type = EdgePacketType::EMERGENCY_CORRIDOR;
    packet.sender_id = local_id_;
    packet.timestamp_ms =
        static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::system_clock::now().time_since_epoch())
                                  .count());
    packet.sequence_number = reserve_edge_sequence(last_edge_sequence_);
    packet.trust_epoch = local_edge_state_.trust_epoch;
    packet.source = local_edge_state_.source;
    packet.ttl_ms = 1500;
    packet.auth_hook = security_enabled() ? "swarm-security-hook" : "unsigned";
    packet.emergency_corridor = EmergencyCorridorPayload{
        local_edge_state_.position,
        2.5,
        1500,
        "local emergency corridor reservation",
    };
    return packet;
}

EdgePeerPacket V2XMeshNetwork::build_edge_goodbye_packet() const {
    LocalEdgeState edge_state;
    {
        std::lock_guard lock(local_edge_state_mutex_);
        edge_state = local_edge_state_;
    }
    EdgePeerPacket packet;
    packet.packet_type = EdgePacketType::PEER_GOODBYE;
    packet.sender_id = local_id_;
    packet.timestamp_ms =
        static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::system_clock::now().time_since_epoch())
                                  .count());
    packet.sequence_number = reserve_edge_sequence(last_edge_sequence_);
    packet.trust_epoch = edge_state.trust_epoch;
    packet.source = edge_state.source;
    packet.ttl_ms = 500;
    packet.auth_hook = security_enabled() ? "swarm-security-hook" : "unsigned";
    packet.peer_goodbye = PeerGoodbyePayload{"shutdown"};
    return packet;
}

void V2XMeshNetwork::configure_security(SwarmSecurityConfig cfg) {
    security_ = std::make_unique<SwarmSecurityContext>(local_id_, std::move(cfg));
}
void V2XMeshNetwork::configure_packet_auth(drone::security::PacketAuthConfig cfg) {
    if (running_.load() || packet_auth_configured_) {
        throw std::logic_error("packet authentication configuration is startup-only");
    }
    const auto policy = drone::security::validatePacketAuthConfig(cfg);
    if (!policy.accepted()) {
        throw std::invalid_argument(policy.reason);
    }
    if ((cfg.mode == drone::security::AuthMode::PER_NODE_HMAC_SHA256 ||
         cfg.mode == drone::security::AuthMode::MONOCYPHER_EDDSA_BLAKE2B) &&
        cfg.local_node_id != local_id_) {
        throw std::invalid_argument("per-node signing identity must match local UAV ID");
    }
    if (cfg.clock_holdover.max_elapsed_ms != 0u) {
        const auto wall = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch());
        if (wall.count() < 0) {
            throw std::invalid_argument("invalid startup clock anchor");
        }
        edge_clock_anchor_ms_ = static_cast<uint64_t>(wall.count());
        edge_clock_anchor_steady_ = std::chrono::steady_clock::now();
    }
    packet_auth_config_ = std::move(cfg);
    packet_auth_configured_ = true;
    edge_state_cache_.configure_freshness(
        {packet_auth_config_.max_clock_skew_ms, packet_auth_config_.max_packet_ttl_ms});
    if (!packet_auth_config_.replay_ledger_path.empty()) {
        const bool ready = edge_state_cache_.configure_replay_ledger(
            packet_auth_config_.replay_ledger_path,
            packet_auth_config_.initialize_new_replay_ledger,
            packet_auth_config_.replay_ledger_integrity_key);
        if (!ready && logger_) {
            logger_->error("V2X replay journal unavailable; rejecting peer packets");
        }
    }
    {
        std::lock_guard lock(edge_serialization_metrics_mutex_);
        edge_serialization_metrics_.auth_mode =
            std::string(drone::security::to_string(packet_auth_config_.mode));
        edge_serialization_metrics_.pqc_ready_status =
            packet_auth_config_.mode == drone::security::AuthMode::PQC_HYBRID_PLACEHOLDER
                ? "roadmap_only"
                : "planned";
    }
    if (logger_) {
        if (packet_auth_config_.mode == drone::security::AuthMode::NONE &&
            !(packet_auth_config_.runtime_profile == "simulation" &&
              packet_auth_config_.allow_unsigned_in_simulation)) {
            logger_->warn("V2X packet auth mode is none outside explicit simulation allowance");
        }
        if (packet_auth_config_.mode == drone::security::AuthMode::PQC_HYBRID_PLACEHOLDER) {
            logger_->warn("PQC hybrid auth is roadmap-only in this build.");
        }
    }
}
void V2XMeshNetwork::set_edge_serialization_mode(EdgeSerializationMode mode) {
    if (mode == EdgeSerializationMode::PROTOBUF_PLACEHOLDER) {
        if (logger_) {
            logger_->warn("V2X: protobuf_placeholder requested; falling back to JSON until "
                          "protobuf transport is implemented");
        }
        mode = EdgeSerializationMode::JSON;
    }
    std::lock_guard lock(edge_serialization_metrics_mutex_);
    edge_serialization_mode_ = mode;
    edge_serialization_metrics_.mode = mode;
}
bool V2XMeshNetwork::security_enabled() const {
    return security_ && security_->enabled();
}
std::string V2XMeshNetwork::security_last_error() const {
    return security_ ? security_->last_error() : std::string{};
}
void V2XMeshNetwork::set_local_health(SwarmHealthMetrics health) {
    health.battery_pct = std::clamp(health.battery_pct, 0.0f, 100.0f);
    health.motor_health = std::clamp(health.motor_health, 0.0f, 1.0f);
    health.link_quality = std::clamp(health.link_quality, 0.0f, 1.0f);
    health.cpu_headroom = std::clamp(health.cpu_headroom, 0.0f, 1.0f);
    health.thermal_headroom = std::clamp(health.thermal_headroom, 0.0f, 1.0f);
    health.leadership_score = compute_leadership_score(health);
    std::lock_guard lock(health_mutex_);
    local_health_ = health;
}
void V2XMeshNetwork::set_local_edge_state(const LocalEdgeState& state) {
    {
        std::lock_guard lock(local_edge_state_mutex_);
        local_edge_state_ = state;
    }
    set_edge_serialization_mode(state.serialization_mode);
    edge_consensus_.set_local_safety_override(state.disconnected_operation);
}
SwarmHealthMetrics V2XMeshNetwork::local_health() const {
    std::lock_guard lock(health_mutex_);
    return local_health_;
}
float V2XMeshNetwork::compute_leadership_score(const SwarmHealthMetrics& health) {
    if (health.emergency_fault) {
        return 0.0f;
    }
    const float battery_norm = std::clamp(health.battery_pct / 100.0f, 0.0f, 1.0f);
    const float score = (0.32f * battery_norm) +
                        (0.28f * std::clamp(health.motor_health, 0.0f, 1.0f)) +
                        (0.18f * std::clamp(health.link_quality, 0.0f, 1.0f)) +
                        (0.12f * std::clamp(health.cpu_headroom, 0.0f, 1.0f)) +
                        (0.10f * std::clamp(health.thermal_headroom, 0.0f, 1.0f));
    return std::clamp(score, 0.0f, 1.0f);
}
bool V2XMeshNetwork::should_force_re_election(const PeerInfo& peer) const {
    return peer.health.emergency_fault || peer.health.motor_health < 0.35f ||
           peer.health.link_quality < 0.25f || peer.health.battery_pct < 18.0f ||
           peer.health.leadership_score < 0.40f;
}
// -----------------------------------------------------------------------------
// LeaderFollowerController

Eigen::Vector3d LeaderFollowerController::compute_target(const Eigen::Vector3d& leader_pos,
                                                         const FormationCommand& cmd,
                                                         uint32_t follower_index) const {

    const float s = cmd.spacing_m;
    Eigen::Vector3d offset;

    switch (cmd.shape) {
    case FormationCommand::Formation::DIAMOND: {
        // 4-drone diamond: [right, left, back-right, back-left]
        static const std::array<Eigen::Vector3f, 4> diamond = {{
            {s, 0, 0},
            {-s, 0, 0},
            {s * 0.7f, -s, 0},
            {-s * 0.7f, -s, 0},
        }};
        const auto& o = diamond[follower_index % 4];
        offset = Eigen::Vector3d(o.x(), o.y(), o.z());
        break;
    }
    case FormationCommand::Formation::VEE: {
        const double angle = 30.0 * kDegToRad;
        const double side = (follower_index % 2 == 0) ? 1.0 : -1.0;
        // Two followers share each formation row; retain intentional integer grouping.
        const uint32_t row_index = follower_index / 2u;
        const double row = static_cast<double>(row_index) + 1.0;
        const double spacing = static_cast<double>(s);
        offset = Eigen::Vector3d(side * row * spacing * std::sin(angle),
                                 -row * spacing * std::cos(angle), 0.0);
        break;
    }
    case FormationCommand::Formation::LINE: {
        const double follower_row = static_cast<double>(follower_index) + 1.0;
        offset = Eigen::Vector3d(0.0, -follower_row * static_cast<double>(s), 0.0);
        break;
    }
    default:
        offset = Eigen::Vector3d::Zero();
    }

    return leader_pos + offset;
}

Eigen::Vector3d LeaderFollowerController::velocity_command(const Eigen::Vector3d& current_pos,
                                                           const Eigen::Vector3d& current_velocity,
                                                           const Eigen::Vector3d& target_pos,
                                                           float kp, float max_speed_mps) const {
    const auto peers = net_ ? net_->active_peers() : std::vector<PeerInfo>{};
    return velocity_command(current_pos, current_velocity, target_pos, peers, {}, kp,
                            max_speed_mps);
}

// Positional controller arguments are retained for source compatibility.
// NOLINTBEGIN(bugprone-easily-swappable-parameters)
Eigen::Vector3d LeaderFollowerController::velocity_command(
    const Eigen::Vector3d& current_pos, const Eigen::Vector3d& current_velocity,
    const Eigen::Vector3d& target_pos, const std::vector<PeerInfo>& peers,
    const std::vector<AvoidanceObstacle>& obstacles, float kp, float max_speed_mps) const {
    // NOLINTEND(bugprone-easily-swappable-parameters)
    Eigen::Vector3d error = target_pos - current_pos;
    Eigen::Vector3d preferred_vel = kp * error;

    // Blend goal tracking with VO-aware peer/static obstacle avoidance.
    Eigen::Vector3d vel =
        preferred_vel + compute_avoidance_velocity(current_pos, current_velocity, peers, obstacles);

    // Escape local minima by injecting a small tangential move when the
    // desired tracking velocity and avoidance field nearly cancel out.
    if (preferred_vel.norm() > 0.5 && vel.norm() < 0.25) {
        vel += deterministic_lateral_axis(preferred_vel) * kDeadlockEscapeSpeed;
    }

    // Clamp to max speed
    const double speed = vel.norm();
    if (speed > max_speed_mps)
        vel = vel * (max_speed_mps / speed);

    return vel;
}

// Vector and distance parameters are distinguished by the public controller interface.
// NOLINTBEGIN(bugprone-easily-swappable-parameters)
Eigen::Vector3d LeaderFollowerController::compute_avoidance_velocity(
    const Eigen::Vector3d& current_pos, const Eigen::Vector3d& current_velocity,
    const std::vector<PeerInfo>& peers, const std::vector<AvoidanceObstacle>& obstacles,
    float min_separation_m, float influence_radius_m, float max_avoid_speed_mps,
    float prediction_horizon_s) const {
    // NOLINTEND(bugprone-easily-swappable-parameters)
    if (peers.empty() && obstacles.empty()) {
        return Eigen::Vector3d::Zero();
    }
    if (influence_radius_m <= min_separation_m) {
        return Eigen::Vector3d::Zero();
    }

    Eigen::Vector3d repulsion = Eigen::Vector3d::Zero();
    double strongest_hazard = 0.0;
    const double separation_band =
        std::max(static_cast<double>(influence_radius_m - min_separation_m), kAvoidanceEps);

    for (const auto& peer : peers) {
        if (!peer.reachable || peer.id == id_) {
            continue;
        }

        Eigen::Vector3d delta = current_pos - peer.position;
        double distance = delta.norm();
        if (distance > influence_radius_m) {
            continue;
        }

        if (distance < kAvoidanceEps) {
            delta = deterministic_separation_axis(id_, peer.id);
            distance = delta.norm();
        }

        Eigen::Vector3d direction = delta / std::max(distance, kAvoidanceEps);
        direction.z() *= 0.35;
        if (direction.norm() > kAvoidanceEps) {
            direction.normalize();
        }

        const double normalized_gap = std::clamp(
            (static_cast<double>(influence_radius_m) - distance) / separation_band, 0.0, 1.0);

        double weight = normalized_gap * normalized_gap;
        if (distance < min_separation_m) {
            weight += 1.0 + ((static_cast<double>(min_separation_m) - distance) /
                             std::max(static_cast<double>(min_separation_m), kAvoidanceEps));
        }

        const Eigen::Vector3d relative_velocity = peer.velocity - current_velocity;
        const double closing_speed = closing_speed_along(delta, relative_velocity);
        if (closing_speed > 0.0) {
            const double time_to_collision = distance / std::max(closing_speed, kAvoidanceEps);
            if (time_to_collision < prediction_horizon_s) {
                weight += (prediction_horizon_s - time_to_collision) /
                          std::max(prediction_horizon_s, 0.1f);
            }
        }

        repulsion += direction * weight;
        strongest_hazard = std::max(strongest_hazard, weight);
    }

    for (const auto& obstacle : obstacles) {
        Eigen::Vector3d delta = current_pos - obstacle.position;
        double distance = delta.norm() - obstacle.radius_m;
        if (distance > influence_radius_m) {
            continue;
        }

        if (distance < kAvoidanceEps) {
            delta = deterministic_separation_axis(
                id_, static_cast<uint32_t>(obstacle.radius_m * 1000.0f + 1.0f));
            distance = delta.norm();
        }

        Eigen::Vector3d direction = delta / std::max(delta.norm(), kAvoidanceEps);
        direction.z() *= obstacle.dynamic ? 0.45 : 0.25;
        if (direction.norm() > kAvoidanceEps) {
            direction.normalize();
        }

        const double normalized_gap = std::clamp(
            (static_cast<double>(influence_radius_m) - distance) / separation_band, 0.0, 1.0);

        double weight = 0.8 * normalized_gap * normalized_gap;
        if (distance < min_separation_m) {
            weight += 1.1 + ((static_cast<double>(min_separation_m) - distance) /
                             std::max(static_cast<double>(min_separation_m), kAvoidanceEps));
        }

        const Eigen::Vector3d relative_velocity = obstacle.velocity - current_velocity;
        const double closing_speed = closing_speed_along(delta, relative_velocity);
        if (obstacle.dynamic && closing_speed > 0.0) {
            const double time_to_collision =
                std::max(distance, 0.0) / std::max(closing_speed, kAvoidanceEps);
            if (time_to_collision < prediction_horizon_s) {
                weight += 0.75 * (prediction_horizon_s - time_to_collision) /
                          std::max(prediction_horizon_s, 0.1f);
            }
        }

        repulsion += direction * weight;
        strongest_hazard = std::max(strongest_hazard, weight);
    }

    if (repulsion.norm() < kAvoidanceEps) {
        return Eigen::Vector3d::Zero();
    }

    repulsion.normalize();
    repulsion *= std::min<double>(max_avoid_speed_mps, max_avoid_speed_mps * strongest_hazard);
    return repulsion;
}

// Existing LiDAR stride and obstacle radius parameters have distinct roles.
// NOLINTBEGIN(bugprone-easily-swappable-parameters)
std::vector<AvoidanceObstacle>
LeaderFollowerController::obstacles_from_lidar(const sensors::LidarMeasurement& scan,
                                               const Eigen::Vector3d& drone_position, size_t stride,
                                               float obstacle_radius_m) {
    // NOLINTEND(bugprone-easily-swappable-parameters)
    std::vector<AvoidanceObstacle> out;
    if (!scan.cloud || scan.cloud->empty()) {
        return out;
    }

    const size_t step = std::max<size_t>(1, stride);
    out.reserve((scan.cloud->size() / step) + 1);

    for (size_t i = 0; i < scan.cloud->size(); i += step) {
        const auto& pt = scan.cloud->points[i];
        AvoidanceObstacle obstacle;
        obstacle.position = drone_position + Eigen::Vector3d(pt.x, pt.y, pt.z);
        obstacle.radius_m = obstacle_radius_m;
        obstacle.dynamic = false;
        out.push_back(obstacle);
    }

    return out;
}

} // namespace drone::swarm

// System Designer and Developer: Md Shahanur Islam Shagor
// Project: UVA GPS Denied Navigation in Dynamic Environments
// Technology: C++, Python, Go, CMake
