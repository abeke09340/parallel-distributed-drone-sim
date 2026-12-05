#include "fault_tolerance/fault_manager.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>

#include "core/config.hpp"

namespace sim {

FaultManager::FaultManager(int rank, int peer_rank)
    : rank_(rank), peer_rank_(peer_rank), last_heartbeat_time_(std::chrono::steady_clock::now()) {}

void FaultManager::record_heartbeat(const HeartbeatPayload& hb) {
    record_heartbeat(hb, hb.step);
}

void FaultManager::record_heartbeat(const HeartbeatPayload& hb, uint32_t local_step) {
    last_heartbeat_step_ = local_step;
    last_peer_step_ = hb.step;
    last_heartbeat_time_ = std::chrono::steady_clock::now();

    if (autonomous_mode_ || peer_state_ == NodeHealthState::FAILED ||
        peer_state_ == NodeHealthState::PARTITIONED) {
        reconnection_pending_ = true;
        std::cout << "[Recovery] Node " << rank_ << ": Peer Node " << peer_rank_
                  << " RECONNECTED (peer step=" << hb.step << ", local step=" << local_step
                  << ") -> Resuming distributed mode!\n";
    }

    autonomous_mode_ = false;
    peer_state_ = NodeHealthState::HEALTHY;
}

void FaultManager::mark_partitioned(uint32_t current_step) {
    if (!autonomous_mode_) {
        autonomous_mode_ = true;
        peer_state_ = NodeHealthState::PARTITIONED;
        failure_count_++;
        std::cerr << "[Partition] Node " << rank_ << ": Network partition detected at step "
                  << current_step << " -> Freezing border migration (autonomous mode).\n";
    }
}

bool FaultManager::consume_reconnection_event() {
    if (reconnection_pending_) {
        reconnection_pending_ = false;
        return true;
    }
    return false;
}

void FaultManager::check_liveness(uint32_t current_step) {
    const auto& config = get_global_config();
    const uint32_t timeout = static_cast<uint32_t>(config.heartbeat_timeout_steps);
    const uint32_t degraded_threshold = std::max<uint32_t>(1u, timeout / 2u);
    uint32_t elapsed =
        (current_step > last_heartbeat_step_) ? (current_step - last_heartbeat_step_) : 0u;
    const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::steady_clock::now() - last_heartbeat_time_)
                                .count();

    // Require both step and wall-clock thresholds so temporary step-rate skew never causes false
    // FAILED
    if (elapsed > timeout && elapsed_ms > 3000) {
        if (peer_state_ != NodeHealthState::FAILED && peer_state_ != NodeHealthState::PARTITIONED) {
            peer_state_ = NodeHealthState::FAILED;
            autonomous_mode_ = true;
            failure_count_++;
            std::cerr << "[Fault Alert] Node " << rank_ << ": Peer Node " << peer_rank_
                      << " is UNREACHABLE (Missed " << elapsed << " steps / " << elapsed_ms
                      << " ms) -> Entering autonomous mode (border frozen)!\n";
        }
    } else if (elapsed >= degraded_threshold && elapsed_ms >= 1500) {
        if (peer_state_ == NodeHealthState::HEALTHY) {
            peer_state_ = NodeHealthState::DEGRADED;
        }
    }
}

CheckpointSyncPayload FaultManager::build_checkpoint(uint32_t step,
                                                     const SimulationEngine& engine) const {
    CheckpointSyncPayload cp;
    cp.sender_rank = rank_;
    cp.step = step;
    cp.active_drone_count = static_cast<int32_t>(engine.get_active_drone_count());

    const auto& entities = engine.get_target_entities();
    int32_t t_count =
        std::min<int32_t>(static_cast<int32_t>(entities.size()), MAX_CHECKPOINT_TARGETS);
    cp.target_count = t_count;
    size_t t_offset =
        (entities.size() > static_cast<size_t>(MAX_CHECKPOINT_TARGETS))
            ? ((static_cast<size_t>(checkpoint_count_) * static_cast<size_t>(MAX_CHECKPOINT_TARGETS)) %
               entities.size())
            : 0u;
    for (int32_t i = 0; i < t_count; ++i) {
        cp.targets[i] = entities[(t_offset + static_cast<size_t>(i)) % entities.size()];
    }

    const float boundary_x = get_global_config().partition_boundary_x;
    int32_t b_count = 0;
    for (const auto& drone : engine.get_drones()) {
        if (b_count >= MAX_CHECKPOINT_BORDER_DRONES) break;
        if (std::abs(drone.get_position().x - boundary_x) <= 2000.0f) {
            cp.border_drones[b_count++] = drone.get_state();
        }
    }
    cp.border_drone_count = b_count;

    last_local_checkpoint_step_ = step;
    checkpoint_count_++;
    return cp;
}

void FaultManager::store_peer_checkpoint(const CheckpointSyncPayload& cp) {
    if (!has_peer_checkpoint_ || cp.step >= latest_peer_checkpoint_.step) {
        latest_peer_checkpoint_ = cp;
        has_peer_checkpoint_ = true;
    }
}

double FaultManager::reconcile_after_partition(SimulationEngine& engine,
                                               SensorFusionManager& fusion) {
    if (!has_peer_checkpoint_) {
        return 0.0;
    }

    auto t0 = std::chrono::high_resolution_clock::now();

    auto& local_entities = engine.get_mutable_target_entities();
    int reconciled_targets = 0;

    for (int32_t i = 0; i < latest_peer_checkpoint_.target_count; ++i) {
        const auto& remote_t = latest_peer_checkpoint_.targets[i];
        for (auto& local_t : local_entities) {
            if (local_t.id == remote_t.id) {
                bool changed = false;
                if (remote_t.hp < local_t.hp) {
                    local_t.hp = remote_t.hp;
                    changed = true;
                }
                if (!remote_t.alive && local_t.alive) {
                    local_t.alive = false;
                    local_t.hp = 0.0f;
                    fusion.mark_target_eliminated(local_t.id);
                    changed = true;
                }
                if (changed) {
                    reconciled_targets++;
                }
                break;
            }
        }
    }

    auto t1 = std::chrono::high_resolution_clock::now();
    last_recovery_us_ = std::chrono::duration<double, std::micro>(t1 - t0).count();
    total_reconciliations_++;

    std::cout << "[Reconcile] Node " << rank_ << ": Reconciled " << reconciled_targets
              << " target state(s) from peer checkpoint (step=" << latest_peer_checkpoint_.step
              << ", recovery=" << last_recovery_us_ << " us)\n";

    return last_recovery_us_;
}

}  // namespace sim
