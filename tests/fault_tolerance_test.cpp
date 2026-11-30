#include "comm/mpi_manager.hpp"
#include "core/config.hpp"
#include "fault_tolerance/fault_manager.hpp"
#include "fusion/sensor_fusion.hpp"
#include "migration/migration_manager.hpp"
#include "simulation/engine.hpp"

#include <iostream>
#include <mpi.h>
#include <vector>

int main(int argc, char** argv) {
    sim::MpiManager mpi(&argc, &argv);
    const int rank = mpi.get_rank();
    const int size = mpi.get_size();
    const int peer_rank = mpi.get_peer_rank();

    if (size != 2) {
        if (rank == 0) {
            std::cerr << "[FAIL] fault_tolerance_test requires 2 MPI ranks (mpirun -np 2).\n";
        }
        return 1;
    }

    auto& config = sim::get_global_config();
    sim::SimulationEngine engine(rank, size);
    engine.initialize_agents(config.drones_per_node);

    std::vector<sim::TargetEntity> entities = {
        sim::TargetEntity{1, sim::Vector3{12500.0f, 12500.0f, 50.0f}, 100.0f, false, 200.0f, true},
        sim::TargetEntity{2, sim::Vector3{37500.0f, 12500.0f, 50.0f}, 100.0f, true,  200.0f, true}
    };
    engine.set_target_entities(entities);

    sim::MigrationManager migration_mgr(engine, mpi);
    sim::SensorFusionManager fusion_mgr(rank);
    sim::FaultManager fault_mgr(rank, peer_rank);

    mpi.barrier();

    // Phase A: Healthy execution (steps 1..30)
    // Phase B: Simulated network partition (steps 31..65)
    // Phase C: Reconnection & checkpoint reconciliation (steps 66..90)
    for (int step = 1; step <= 90; ++step) {
        bool partitioned = (step >= 31 && step <= 65);

        engine.step(config.delta_time);

        if (partitioned) {
            fault_mgr.mark_partitioned(static_cast<uint32_t>(step));
            migration_mgr.set_border_frozen(true);

            // During partition, Rank 1 eliminates Target #2 locally
            if (rank == 1 && step == 45) {
                engine.apply_damage_event(sim::DamageEvent{2, 10000, 1, static_cast<uint32_t>(step), 100.0f, true});
                fusion_mgr.mark_target_eliminated(2);
            }
            continue;
        }

        // Normal / Reconnected communication
        if (step % 5 == 0 || step == 66) {
            mpi.send_heartbeat(peer_rank, static_cast<uint32_t>(step),
                               static_cast<int>(engine.get_active_drone_count()));
            auto cp = fault_mgr.build_checkpoint(static_cast<uint32_t>(step), engine);
            mpi.send_checkpoint_sync(peer_rank, cp);
        }

        migration_mgr.set_border_frozen(fault_mgr.is_autonomous_mode());
        migration_mgr.process_outbound_migrations();

        std::vector<sim::MigrationPayload> in_mig;
        std::vector<sim::MigrationAckPayload> in_ack;
        std::vector<sim::HeartbeatPayload> in_hb;
        std::vector<sim::SensorObservation> in_obs;
        std::vector<sim::CheckpointSyncPayload> in_cp;

        mpi.poll_incoming_messages(
            in_mig, in_ack, in_hb, in_obs,
            nullptr, nullptr, nullptr, nullptr, &in_cp
        );

        if (!in_mig.empty()) migration_mgr.handle_incoming_migrations(in_mig);
        if (!in_ack.empty()) migration_mgr.handle_incoming_acks(in_ack);
        for (const auto& hb : in_hb) {
            fault_mgr.record_heartbeat(hb, static_cast<uint32_t>(step));
        }
        for (const auto& cp : in_cp) {
            fault_mgr.store_peer_checkpoint(cp);
        }
        if (fault_mgr.consume_reconnection_event() || (step >= 66 && fault_mgr.has_peer_checkpoint())) {
            fault_mgr.reconcile_after_partition(engine, fusion_mgr);
        }

        fault_mgr.check_liveness(static_cast<uint32_t>(step));
        mpi.barrier();
    }

    int local_count = static_cast<int>(engine.get_drones().size());
    int global_count = 0;
    MPI_Allreduce(&local_count, &global_count, 1, MPI_INT, MPI_SUM, MPI_COMM_WORLD);

    bool target2_dead = !engine.get_target_entities()[1].alive;
    int local_dead = target2_dead ? 1 : 0;
    int global_dead = 0;
    MPI_Allreduce(&local_dead, &global_dead, 1, MPI_INT, MPI_MIN, MPI_COMM_WORLD);

    bool healthy_again = (!fault_mgr.is_autonomous_mode()) &&
                         (fault_mgr.get_peer_state() == sim::NodeHealthState::HEALTHY);
    int local_healthy = healthy_again ? 1 : 0;
    int global_healthy = 0;
    MPI_Allreduce(&local_healthy, &global_healthy, 1, MPI_INT, MPI_MIN, MPI_COMM_WORLD);

    bool passed = (global_count == config.drones_per_node * 2) &&
                  (global_dead == 1) &&
                  (global_healthy == 1);

    if (rank == 0) {
        std::cout << "\n==============================================================\n";
        std::cout << " Phase 4 Split-Brain & Checkpoint Reconciliation Test\n";
        std::cout << "==============================================================\n";
        std::cout << " Total Drones Conserved  : " << global_count << " / " << (config.drones_per_node * 2) << "\n";
        std::cout << " Target #2 Reconciled    : " << (global_dead == 1 ? "YES (Dead on both)" : "NO") << "\n";
        std::cout << " Peer Healthy Restored   : " << (global_healthy == 1 ? "YES" : "NO") << "\n";
        std::cout << " Last Recovery Time (us) : " << fault_mgr.get_last_recovery_us() << " us\n";
        std::cout << " Status                  : " << (passed ? "PASSED" : "FAILED") << "\n";
        std::cout << "==============================================================\n";
    }

    return passed ? 0 : 1;
}
