#pragma once

#include "comm/protocol.hpp"
#include "core/types.hpp"
#include "fusion/sensor_fusion.hpp"
#include "simulation/engine.hpp"
#include <chrono>
#include <cstdint>
#include <vector>

namespace sim {

enum class NodeHealthState {
    HEALTHY,
    DEGRADED,
    PARTITIONED,
    FAILED
};

class FaultManager {
public:
    FaultManager(int rank, int peer_rank);

    // Record incoming heartbeat (overloads keep backward compatibility)
    void record_heartbeat(const HeartbeatPayload& hb);
    void record_heartbeat(const HeartbeatPayload& hb, uint32_t local_step);

    // Check heartbeat expiration at current step
    void check_liveness(uint32_t current_step);

    // Explicitly mark partition/recovery state (useful for partition injection tests)
    void mark_partitioned(uint32_t current_step);
    bool consume_reconnection_event();

    // Asynchronous checkpointing & split-brain reconciliation
    CheckpointSyncPayload build_checkpoint(uint32_t step, const SimulationEngine& engine) const;
    void store_peer_checkpoint(const CheckpointSyncPayload& cp);
    double reconcile_after_partition(SimulationEngine& engine, SensorFusionManager& fusion);

    NodeHealthState get_peer_state() const { return peer_state_; }
    bool is_autonomous_mode() const { return autonomous_mode_; }
    bool has_peer_checkpoint() const { return has_peer_checkpoint_; }
    uint32_t get_last_peer_step() const { return last_peer_step_; }
    uint32_t get_last_heartbeat_step() const { return last_heartbeat_step_; }
    uint64_t get_failure_count() const { return failure_count_; }
    uint64_t get_total_reconciliations() const { return total_reconciliations_; }
    double get_last_recovery_us() const { return last_recovery_us_; }
    uint32_t get_last_checkpoint_step() const { return last_local_checkpoint_step_; }
    uint64_t get_checkpoint_count() const { return checkpoint_count_; }

private:
    int rank_{0};
    int peer_rank_{1};
    uint32_t last_heartbeat_step_{0};
    uint32_t last_peer_step_{0};
    std::chrono::steady_clock::time_point last_heartbeat_time_{};
    NodeHealthState peer_state_{NodeHealthState::HEALTHY};
    bool autonomous_mode_{false};
    bool reconnection_pending_{false};
    uint64_t failure_count_{0};

    mutable uint32_t last_local_checkpoint_step_{0};
    mutable uint64_t checkpoint_count_{0};
    bool has_peer_checkpoint_{false};
    CheckpointSyncPayload latest_peer_checkpoint_{};
    uint64_t total_reconciliations_{0};
    double last_recovery_us_{0.0};
};

}  // namespace sim
