#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "core/types.hpp"
#include "fault_tolerance/fault_manager.hpp"
#include "fusion/sensor_fusion.hpp"
#include "migration/migration_manager.hpp"
#include "simulation/engine.hpp"

namespace sim {

struct TelemetryEvent {
    uint64_t seq{0};
    uint32_t step{0};
    std::string type;
    std::string msg;
};

class TelemetryBridge {
public:
    explicit TelemetryBridge(int rank, uint16_t base_port = 8080, int target_fps = 15);
    ~TelemetryBridge();

    TelemetryBridge(const TelemetryBridge&) = delete;
    TelemetryBridge& operator=(const TelemetryBridge&) = delete;

    // Start/stop non-blocking background HTTP/JSON telemetry server
    bool start();
    void stop();

    // Record raw sensor observations & discrete distributed events for visualizer overlays
    void record_observations(const std::vector<SensorObservation>& obs);
    void record_event(uint32_t step, const std::string& type, const std::string& msg);

    // Throttled (10-20 FPS) NaN-safe snapshot publication from simulation loop
    void publish_snapshot(uint32_t step, const SimulationEngine& engine,
                          const SensorFusionManager& fusion, const MigrationManager& migration,
                          const FaultManager& fault);

    // Build NaN-safe JSON string (also useful for unit testing / file export)
    static std::string build_json_snapshot(
        uint32_t step, const SimulationEngine& engine, const SensorFusionManager& fusion,
        const MigrationManager& migration, const FaultManager& fault,
        const std::deque<SensorObservation>* observations = nullptr,
        const std::deque<TelemetryEvent>* events = nullptr);

    uint16_t get_port() const { return port_; }
    bool is_running() const { return running_.load(); }
    std::string get_latest_json() const;

private:
    void server_loop();

    int rank_{0};
    uint16_t port_{8080};
    std::chrono::milliseconds min_interval_ms_{66};
    std::chrono::steady_clock::time_point last_publish_{};

    std::atomic<bool> running_{false};
    std::thread server_thread_;
    mutable std::mutex json_mutex_;
    std::string latest_json_{"{\"status\":\"initializing\"}"};
    std::deque<SensorObservation> recent_obs_;
    std::deque<TelemetryEvent> recent_events_;
    uint64_t next_event_seq_{1};

#ifdef _WIN32
    uintptr_t listen_socket_{~uintptr_t(0)};
#else
    int listen_socket_{-1};
#endif
};

}  // namespace sim
