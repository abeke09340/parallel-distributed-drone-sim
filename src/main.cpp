#include "comm/mpi_manager.hpp"
#include "core/config.hpp"
#include "simulation/engine.hpp"
#include "migration/migration_manager.hpp"
#include "fusion/sensor_fusion.hpp"
#include "task_allocation/task_coordinator.hpp"
#include "fault_tolerance/fault_manager.hpp"
#include "visualization/bridge.hpp"

#include <iostream>
#include <vector>
#include <chrono>
#include <thread>
#include <omp.h>

int main(int argc, char** argv) {
    // 1. Initialize Distributed MPI Environment
    sim::MpiManager mpi(&argc, &argv);
    int rank = mpi.get_rank();
    int size = mpi.get_size();
    int peer_rank = mpi.get_peer_rank();

    auto& config = sim::get_global_config();

    // 2. Display Startup Banner
    if (rank == 0) {
        std::cout << "==============================================================\n";
        std::cout << " Distributed Multi-Agent Simulation: Startup\n";
        std::cout << " Group 207 | Abdirakhman Tangirbergen & Meiirlan Meirambek\n";
        std::cout << " Nodes / MPI Ranks: " << size << "\n";
        std::cout << " OpenMP Threads per node: " << omp_get_max_threads() << "\n";
        std::cout << " Drones per node: " << config.drones_per_node << "\n";
        std::cout << "==============================================================\n";
    }

    mpi.barrier();

    // 3. Initialize Core Simulation Engine
    sim::SimulationEngine engine(rank, size);
    engine.initialize_agents(config.drones_per_node);

    // Seed shared simulated TargetEntity objects (hostile and non-hostile)
    std::vector<sim::TargetEntity> world_entities = {
        sim::TargetEntity{0, sim::Vector3{12500.0f, 12500.0f, 50.0f}, 100.0f, false, 200.0f, true},
        sim::TargetEntity{1, sim::Vector3{24900.0f, 12600.0f, 50.0f}, 100.0f, true,  200.0f, true},
        sim::TargetEntity{2, sim::Vector3{37500.0f, 12500.0f, 50.0f}, 100.0f, true,  200.0f, true}
    };
    engine.set_target_entities(world_entities);

    // 4. Initialize Subsystem Managers
    sim::MigrationManager migration_mgr(engine, mpi);
    sim::SensorFusionManager fusion_mgr(rank);
    sim::TaskCoordinator task_coord(rank, engine);
    sim::FaultManager fault_mgr(rank, peer_rank);
    sim::TelemetryBridge telemetry_bridge(rank, 8080, 15);
    telemetry_bridge.start();

    // Inject an initial mission
    sim::Task mission;
    mission.task_id = (rank * 100) + 1;
    mission.location = (rank == 0) ? sim::Vector3{20000.0f, 12000.0f, 80.0f} : sim::Vector3{30000.0f, 13000.0f, 80.0f};
    mission.type = sim::TaskType::RECONNAISSANCE;
    task_coord.submit_task(mission);

    std::cout << "[Node " << rank << "] Initialized "
              << engine.get_drones().size() << " drones in bounds ["
              << engine.get_bounds().min_x << ", " << engine.get_bounds().max_x << "]\n";

    mpi.barrier();

    // 5. Main Simulation Loop
    const int total_steps = 150; // Demo run 150 steps
    auto start_time = std::chrono::high_resolution_clock::now();

    for (int step = 1; step <= total_steps; ++step) {
        // Step A: Parallel update with OpenMP
        engine.step(config.delta_time);

        // Step B: Sensor observations, local combat events & local fusion
        auto local_obs = engine.collect_sensor_observations();
        fusion_mgr.add_observations(local_obs);

        auto local_damage = engine.collect_damage_events();
        for (const auto& dmg : local_damage) {
            if (dmg.hit) {
                fusion_mgr.apply_damage_to_track(dmg.target_id, dmg.damage);
                sim::CombatEventPayload evt{
                    dmg.target_id, dmg.attacker_drone_id, dmg.source_rank,
                    dmg.step, dmg.damage, dmg.hit
                };
                mpi.send_combat_event(peer_rank, evt);
            }
        }

        // Batch-broadcast observations to peer node via non-blocking MPI_Isend
        mpi.send_sensor_observations_batch(peer_rank, local_obs);

        // Step C: Detect boundary crossings and trigger outbound migrations
        migration_mgr.process_outbound_migrations();

        // Step D: Send periodic heartbeat & asynchronous state checkpoint
        if (step % config.heartbeat_interval_steps == 0) {
            mpi.send_heartbeat(peer_rank, step, static_cast<int>(engine.get_active_drone_count()));
        }
        if (step % config.checkpoint_interval_steps == 0 && !fault_mgr.is_autonomous_mode()) {
            auto cp = fault_mgr.build_checkpoint(static_cast<uint32_t>(step), engine);
            mpi.send_checkpoint_sync(peer_rank, cp);
        }

        // Step E: Non-blocking MPI message polling
        std::vector<sim::MigrationPayload> incoming_migrations;
        std::vector<sim::MigrationAckPayload> incoming_acks;
        std::vector<sim::HeartbeatPayload> incoming_heartbeats;
        std::vector<sim::SensorObservation> incoming_observations;
        std::vector<sim::CombatEventPayload> incoming_combat;
        std::vector<sim::TaskAuctionPayload> incoming_announces;
        std::vector<sim::TaskBidPayload> incoming_bids;
        std::vector<sim::TaskClaimPayload> incoming_claims;
        std::vector<sim::CheckpointSyncPayload> incoming_checkpoints;

        mpi.poll_incoming_messages(
            incoming_migrations,
            incoming_acks,
            incoming_heartbeats,
            incoming_observations,
            &incoming_combat,
            &incoming_announces,
            &incoming_bids,
            &incoming_claims,
            &incoming_checkpoints
        );

        // Step F: Handle incoming MPI data
        if (!incoming_migrations.empty()) {
            migration_mgr.handle_incoming_migrations(incoming_migrations);
        }
        if (!incoming_acks.empty()) {
            migration_mgr.handle_incoming_acks(incoming_acks);
        }
        if (!incoming_observations.empty()) {
            fusion_mgr.add_observations(incoming_observations);
        }
        for (const auto& evt : incoming_combat) {
            if (evt.hit) {
                sim::DamageEvent dmg{
                    evt.target_id, evt.attacker_drone_id, evt.source_rank,
                    evt.step, evt.damage, evt.hit
                };
                engine.apply_damage_event(dmg);
                fusion_mgr.apply_damage_to_track(evt.target_id, evt.damage);
            }
        }
        for (const auto& hb : incoming_heartbeats) {
            fault_mgr.record_heartbeat(hb, static_cast<uint32_t>(step));
        }
        for (const auto& cp : incoming_checkpoints) {
            fault_mgr.store_peer_checkpoint(cp);
        }
        if (fault_mgr.consume_reconnection_event()) {
            fault_mgr.reconcile_after_partition(engine, fusion_mgr);
        }

        // Step G: Process tasks, force-ratio auctions, decay stale tracks, check timeouts & liveness
        task_coord.process_pending_tasks();
        task_coord.update_active_tasks(fusion_mgr);
        task_coord.evaluate_force_ratios(fusion_mgr);

        for (const auto& ann : task_coord.pop_outbound_announcements()) {
            mpi.send_task_announce(peer_rank, ann);
        }
        for (const auto& bid : task_coord.handle_incoming_announcements(incoming_announces)) {
            mpi.send_task_bid(bid.announcing_rank, bid);
        }
        for (const auto& claim : task_coord.handle_incoming_bids(incoming_bids)) {
            mpi.send_task_claim(claim.winning_rank, claim);
        }
        task_coord.handle_incoming_claims(incoming_claims);

        fusion_mgr.decay_tracks(step);
        migration_mgr.check_timeouts(static_cast<uint32_t>(step));
        fault_mgr.check_liveness(step);
        migration_mgr.set_border_frozen(fault_mgr.is_autonomous_mode());

        // Throttled (15 FPS) non-blocking JSON telemetry snapshot
        telemetry_bridge.publish_snapshot(
            static_cast<uint32_t>(step), engine, fusion_mgr, migration_mgr, fault_mgr
        );

        // Step H: Telemetry log every 30 steps
        if (step % 30 == 0 || step == total_steps) {
            std::cout << "[Step " << step << " | Node " << rank << "] "
                      << "Active Drones: " << engine.get_active_drone_count()
                      << " | Migrated Out: " << migration_mgr.get_total_migrated_out()
                      << " | Migrated In: " << migration_mgr.get_total_migrated_in()
                      << " | Fused Tracks: " << fusion_mgr.get_track_count()
                      << "\n";
        }

        // Pace simulation to mimic 20 Hz
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    auto end_time = std::chrono::high_resolution_clock::now();
    double total_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();

    mpi.barrier();

    if (rank == 0) {
        std::cout << "\n==============================================================\n";
        std::cout << " Simulation Completed Successfully!\n";
        std::cout << " Total Time: " << total_ms << " ms (" << (total_ms / total_steps) << " ms/step)\n";
        std::cout << "==============================================================\n";
    }

    return 0;
}
