#include "visualization/bridge.hpp"

#include <omp.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <sstream>

#include "core/config.hpp"

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "ws2_32.lib")
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <csignal>
#endif

namespace sim {

namespace {

inline float safe_float(float v) {
    return (std::isnan(v) || std::isinf(v)) ? 0.0f : v;
}

std::string escape_json(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (char c : s) {
        if (c == '"' || c == '\\') out.push_back('\\');
        if (static_cast<unsigned char>(c) >= 0x20) out.push_back(c);
    }
    return out;
}

const char* health_state_name(NodeHealthState s) {
    switch (s) {
        case NodeHealthState::HEALTHY:
            return "HEALTHY";
        case NodeHealthState::DEGRADED:
            return "DEGRADED";
        case NodeHealthState::PARTITIONED:
            return "PARTITIONED";
        case NodeHealthState::FAILED:
            return "FAILED";
        default:
            return "UNKNOWN";
    }
}

void close_raw_socket(
#ifdef _WIN32
    uintptr_t sock
#else
    int sock
#endif
) {
#ifdef _WIN32
    if (sock != INVALID_SOCKET) {
        closesocket(static_cast<SOCKET>(sock));
    }
#else
    if (sock >= 0) {
        close(sock);
    }
#endif
}

}  // namespace

TelemetryBridge::TelemetryBridge(int rank, uint16_t base_port, int target_fps)
    : rank_(rank),
      port_(static_cast<uint16_t>(base_port + rank)),
      min_interval_ms_(std::max(50, 1000 / std::max(1, std::min(20, target_fps)))) {}

TelemetryBridge::~TelemetryBridge() {
    stop();
}

bool TelemetryBridge::start() {
    if (running_.load()) return true;

#ifdef _WIN32
    WSADATA wsa_data;
    if (WSAStartup(MAKEWORD(2, 2), &wsa_data) != 0) {
        return false;
    }
    SOCKET s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (s == INVALID_SOCKET) return false;
#else
    int s = socket(AF_INET, SOCK_STREAM, 0);
    if (s < 0) return false;
#endif

    int opt = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&opt), sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(port_);

    if (bind(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 || listen(s, 8) < 0) {
        close_raw_socket(s);
        std::cerr << "[TelemetryBridge] Rank " << rank_ << " failed to bind port " << port_
                  << " (continuing headless).\n";
        return false;
    }

#ifdef _WIN32
    u_long non_blocking = 1;
    ioctlsocket(s, FIONBIO, &non_blocking);
    listen_socket_ = static_cast<uintptr_t>(s);
#else
    // Prevent SIGPIPE from terminating simulation_node if browser closes tab mid-send
    std::signal(SIGPIPE, SIG_IGN);
    int flags = fcntl(s, F_GETFL, 0);
    fcntl(s, F_SETFL, flags | O_NONBLOCK);
    listen_socket_ = s;
#endif

    running_.store(true);
    server_thread_ = std::thread(&TelemetryBridge::server_loop, this);
    std::cout << "[TelemetryBridge] Node " << rank_
              << " streaming JSON telemetry on http://localhost:" << port_ << "/state\n";
    return true;
}

void TelemetryBridge::stop() {
    if (!running_.exchange(false)) return;
    if (server_thread_.joinable()) {
        server_thread_.join();
    }
    close_raw_socket(listen_socket_);
#ifdef _WIN32
    listen_socket_ = INVALID_SOCKET;
    WSACleanup();
#else
    listen_socket_ = -1;
#endif
}

std::string TelemetryBridge::get_latest_json() const {
    std::lock_guard<std::mutex> lock(json_mutex_);
    return latest_json_;
}

void TelemetryBridge::server_loop() {
    while (running_.load()) {
#ifdef _WIN32
        SOCKET client = accept(static_cast<SOCKET>(listen_socket_), nullptr, nullptr);
        if (client == INVALID_SOCKET) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }
        DWORD timeout_ms = 250;
        setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout_ms),
                   sizeof(timeout_ms));
        setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&timeout_ms),
                   sizeof(timeout_ms));
#else
        int client = accept(listen_socket_, nullptr, nullptr);
        if (client < 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }
        // Clear inherited O_NONBLOCK on macOS/BSD so SO_RCVTIMEO/SO_SNDTIMEO work reliably
        int cflags = fcntl(client, F_GETFL, 0);
        if (cflags >= 0 && (cflags & O_NONBLOCK)) {
            fcntl(client, F_SETFL, cflags & ~O_NONBLOCK);
        }
        timeval tv{0, 250000};  // 250ms timeout avoids hangs on browser preconnects / Wi-Fi stalls
        setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
#ifdef SO_NOSIGPIPE
        int nosig = 1;
        setsockopt(client, SOL_SOCKET, SO_NOSIGPIPE, &nosig, sizeof(nosig));
#endif
#endif
        char req_buf[512];
        int n = static_cast<int>(recv(client, req_buf, sizeof(req_buf), 0));
        if (n <= 0) {
            close_raw_socket(client);
            continue;
        }

        std::string payload = get_latest_json();
        std::ostringstream resp;
        resp << "HTTP/1.1 200 OK\r\n"
             << "Content-Type: application/json\r\n"
             << "Access-Control-Allow-Origin: *\r\n"
             << "Cache-Control: no-store\r\n"
             << "Connection: close\r\n"
             << "Content-Length: " << payload.size() << "\r\n\r\n"
             << payload;

        std::string resp_str = resp.str();
        size_t total_sent = 0;
        while (total_sent < resp_str.size()) {
            const char* chunk = resp_str.data() + total_sent;
            int rem = static_cast<int>(resp_str.size() - total_sent);
#ifdef MSG_NOSIGNAL
            int sent = static_cast<int>(send(client, chunk, rem, MSG_NOSIGNAL));
#else
            int sent = static_cast<int>(send(client, chunk, rem, 0));
#endif
            if (sent <= 0) break;
            total_sent += static_cast<size_t>(sent);
        }
        close_raw_socket(client);
    }
}

void TelemetryBridge::record_observations(const std::vector<SensorObservation>& obs) {
    if (obs.empty()) return;
    constexpr size_t kMaxRecentObs = 48;
    // Stride slightly if hundreds arrive in a single step so both ranks & all targets stay
    // represented
    size_t stride = std::max<size_t>(1, obs.size() / 16);
    for (size_t i = 0; i < obs.size(); i += stride) {
        recent_obs_.push_back(obs[i]);
        if (recent_obs_.size() > kMaxRecentObs) {
            recent_obs_.pop_front();
        }
    }
}

void TelemetryBridge::record_event(uint32_t step, const std::string& type, const std::string& msg) {
    constexpr size_t kMaxRecentEvents = 24;
    recent_events_.push_back(TelemetryEvent{next_event_seq_++, step, type, msg});
    if (recent_events_.size() > kMaxRecentEvents) {
        recent_events_.pop_front();
    }
}

void TelemetryBridge::publish_snapshot(uint32_t step, const SimulationEngine& engine,
                                       const SensorFusionManager& fusion,
                                       const MigrationManager& migration,
                                       const FaultManager& fault) {
    while (!recent_obs_.empty() && step > recent_obs_.front().step &&
           (step - recent_obs_.front().step) > 25) {
        recent_obs_.pop_front();
    }

    auto now = std::chrono::steady_clock::now();
    if (last_publish_.time_since_epoch().count() != 0 && (now - last_publish_) < min_interval_ms_) {
        return;  // Throttled to 10-20 FPS
    }
    last_publish_ = now;

    std::string json =
        build_json_snapshot(step, engine, fusion, migration, fault, &recent_obs_, &recent_events_);
    std::lock_guard<std::mutex> lock(json_mutex_);
    latest_json_ = std::move(json);
}

std::string TelemetryBridge::build_json_snapshot(uint32_t step, const SimulationEngine& engine,
                                                 const SensorFusionManager& fusion,
                                                 const MigrationManager& migration,
                                                 const FaultManager& fault,
                                                 const std::deque<SensorObservation>* observations,
                                                 const std::deque<TelemetryEvent>* events) {
    const auto& cfg = get_global_config();
    const auto& drones = engine.get_drones();
    const auto& targets = engine.get_target_entities();
    std::ostringstream os;
    os << std::fixed << std::setprecision(2);

    os << "{"
       << "\"step\":" << step << ","
       << "\"rank\":" << engine.get_rank() << ","
       << "\"mpi_ranks\":" << engine.get_num_ranks() << ","
       << "\"omp_threads\":" << omp_get_max_threads() << ","
       << "\"checkpoint_step\":" << fault.get_last_checkpoint_step() << ","
       << "\"checkpoint_count\":" << fault.get_checkpoint_count() << ","
       << "\"world_width\":" << safe_float(cfg.world_width) << ","
       << "\"world_length\":" << safe_float(cfg.world_length) << ","
       << "\"boundary_x\":" << safe_float(cfg.partition_boundary_x) << ","
       << "\"peer_state\":\"" << health_state_name(fault.get_peer_state()) << "\","
       << "\"autonomous_mode\":" << (fault.is_autonomous_mode() ? "true" : "false") << ","
       << "\"migrated_out\":" << migration.get_total_migrated_out() << ","
       << "\"migrated_in\":" << migration.get_total_migrated_in() << ","
       << "\"active_drones\":" << engine.get_active_drone_count() << ",";

    // Drones array
    os << "\"drones\":[";
    const float live_fire_range = cfg.firing_range * 1.1f;
    for (size_t i = 0; i < drones.size(); ++i) {
        const auto& s = drones[i].get_state();
        int32_t active_ft = -1;
        if (s.status == DroneStatus::TARGET_ELIMINATION && s.firing_target_id >= 0) {
            for (const auto& t : targets) {
                if (t.id == s.firing_target_id && t.alive &&
                    s.position.distance_to(t.position) <= live_fire_range) {
                    active_ft = s.firing_target_id;
                    break;
                }
            }
        }
        if (i > 0) os << ",";
        os << "{\"id\":" << s.id << ",\"x\":" << safe_float(s.position.x)
           << ",\"y\":" << safe_float(s.position.y) << ",\"z\":" << safe_float(s.position.z)
           << ",\"vx\":" << safe_float(s.velocity.x) << ",\"vy\":" << safe_float(s.velocity.y)
           << ",\"hp\":" << safe_float(s.hp) << ",\"bat\":" << safe_float(s.battery)
           << ",\"st\":" << static_cast<int>(s.status) << ",\"thr\":" << safe_float(s.threat_level)
           << ",\"ft\":" << active_ft << ",\"wx\":" << safe_float(s.target_waypoint.x)
           << ",\"wy\":" << safe_float(s.target_waypoint.y) << "}";
    }
    os << "],";

    // Target entities array (with authoritative C++ enemy counter-fire target ID)
    os << "\"targets\":[";
    for (size_t i = 0; i < targets.size(); ++i) {
        const auto& t = targets[i];
        int32_t firing_at_drone = -1;
        if (t.alive && t.is_hostile) {
            float best_d = t.threat_radius;
            for (const auto& d : drones) {
                const auto& ds = d.get_state();
                if (ds.status == DroneStatus::FAILED || ds.status == DroneStatus::MIGRATING_OUT) {
                    continue;
                }
                float dist = ds.position.distance_to(t.position);
                if (dist <= best_d) {
                    best_d = dist;
                    firing_at_drone = ds.id;
                }
            }
        }
        if (i > 0) os << ",";
        os << "{\"id\":" << t.id << ",\"x\":" << safe_float(t.position.x)
           << ",\"y\":" << safe_float(t.position.y) << ",\"hp\":" << safe_float(t.hp)
           << ",\"hostile\":" << (t.is_hostile ? "true" : "false")
           << ",\"rad\":" << safe_float(t.threat_radius)
           << ",\"alive\":" << (t.alive ? "true" : "false")
           << ",\"firing_at_drone\":" << firing_at_drone << "}";
    }
    os << "],";

    // Fused tracks array
    os << "\"tracks\":[";
    bool first_tr = true;
    for (const auto& [tid, tr] : fusion.get_tracks()) {
        if (!first_tr) os << ",";
        first_tr = false;
        os << "{\"id\":" << tid << ",\"x\":" << safe_float(tr.estimated_position.x)
           << ",\"y\":" << safe_float(tr.estimated_position.y)
           << ",\"conf\":" << safe_float(tr.cumulative_confidence)
           << ",\"cls\":" << (tr.classified ? "true" : "false")
           << ",\"hostile\":" << (tr.is_hostile ? "true" : "false")
           << ",\"alive\":" << (tr.alive ? "true" : "false") << "}";
    }
    os << "],";

    // Raw noisy sensor observations (for Sensor Fusion crosshairs from Rank 0 & Rank 1)
    os << "\"observations\":[";
    if (observations != nullptr) {
        for (size_t i = 0; i < observations->size(); ++i) {
            const auto& ob = (*observations)[i];
            if (i > 0) os << ",";
            os << "{\"tid\":" << ob.target_id << ",\"did\":" << ob.drone_id
               << ",\"r\":" << ob.source_rank << ",\"x\":" << safe_float(ob.estimated_position.x)
               << ",\"y\":" << safe_float(ob.estimated_position.y) << "}";
        }
    }
    os << "],";

    // Discrete event log ring buffer
    os << "\"events\":[";
    if (events != nullptr) {
        for (size_t i = 0; i < events->size(); ++i) {
            const auto& ev = (*events)[i];
            if (i > 0) os << ",";
            os << "{\"seq\":" << ev.seq << ",\"step\":" << ev.step << ",\"type\":\""
               << escape_json(ev.type) << "\""
               << ",\"msg\":\"" << escape_json(ev.msg) << "\"}";
        }
    }
    os << "]}";

    return os.str();
}

}  // namespace sim
