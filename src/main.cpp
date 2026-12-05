#include <omp.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "comm/mpi_manager.hpp"
#include "core/config.hpp"
#include "fault_tolerance/fault_manager.hpp"
#include "fusion/sensor_fusion.hpp"
#include "migration/migration_manager.hpp"
#include "simulation/engine.hpp"
#include "task_allocation/task_coordinator.hpp"
#include "visualization/bridge.hpp"

namespace {
std::atomic<bool> g_stop_requested{false};

void handle_signal(int) {
    g_stop_requested.store(true);
}

std::vector<sim::TargetEntity> generate_world_entities() {
    std::vector<sim::TargetEntity> entities;
    entities.reserve(105);

    // 5 non-hostile civilian landmarks for friend-vs-foe OBJECT_INSPECTION
    const sim::Vector3 civilian_coords[5] = {
        {12500.0f, 12500.0f, 50.0f},
        {8000.0f, 18500.0f, 50.0f},
        {21000.0f, 6500.0f, 50.0f},
        {31500.0f, 8000.0f, 50.0f},
        {41500.0f, 17500.0f, 50.0f},
    };
    for (int32_t id = 0; id < 5; ++id) {
        entities.push_back(sim::TargetEntity{id, civilian_coords[id], 100.0f, false, 200.0f, true});
    }

    // 100 deterministic hostile enemies spread across West Sector, border handoff zone, and East Sector
    for (int32_t idx = 0; idx < 100; ++idx) {
        int32_t id = 5 + idx;
        uint32_t h1 = static_cast<uint32_t>(id) * 2654435761u ^ 0x9E3779B9u;
        h1 ^= (h1 >> 16);
        h1 *= 0x85ebca6bu;
        h1 ^= (h1 >> 13);

        uint32_t h2 = static_cast<uint32_t>(id) * 2246822519u ^ 0x7F4A7C15u;
        h2 ^= (h2 >> 16);
        h2 *= 0xc2b2ae35u;
        h2 ^= (h2 >> 13);

        float x = 0.0f;
        if (idx < 10) {
            // 10 border enemies near X = 25,000 m to trigger cross-sector fusion & reinforcements
            x = 24250.0f + static_cast<float>(h1 % 1500u);
        } else if (idx < 55) {
            // 45 enemies in West Sector (Node 0)
            x = 1500.0f + static_cast<float>(h1 % 22500u);
        } else {
            // 45 enemies in East Sector (Node 1)
            x = 26000.0f + static_cast<float>(h1 % 22500u);
        }
        float y = 1500.0f + static_cast<float>(h2 % 22000u);
        entities.push_back(
            sim::TargetEntity{id, sim::Vector3{x, y, 50.0f}, 100.0f, true, 200.0f, true});
    }
    return entities;
}
}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    // 1. Initialize Distributed MPI Environment
    sim::MpiManager mpi(&argc, &argv);
    int rank = mpi.get_rank();
    int size = mpi.get_size();
    int peer_rank = mpi.get_peer_rank();

    auto& config = sim::get_global_config();

    int total_steps = 0;  // 0 = continuous live mode until Ctrl+C
    int drones_per_node = config.drones_per_node;
    int pace_ms = 50;  // 20 Hz real-time pacing

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--steps" && i + 1 < argc) {
            total_steps = std::max(0, std::stoi(argv[++i]));
        } else if (arg == "--drones" && i + 1 < argc) {
            drones_per_node = std::max(1, std::stoi(argv[++i]));
        } else if (arg == "--pace-ms" && i + 1 < argc) {
            pace_ms = std::max(0, std::stoi(argv[++i]));
        }
    }

    // Balance OpenMP threads across local ranks when OMP_NUM_THREADS is not explicitly set
    if (size > 1 && config.openmp_threads <= 0 && std::getenv("OMP_NUM_THREADS") == nullptr) {
        omp_set_num_threads(std::max(1, omp_get_num_procs() / size));
    }

    // 2. Display Startup Banner
    if (rank == 0) {
        std::cout << "==============================================================\n";
        std::cout << " Distributed Multi-Agent Simulation: Startup\n";
        std::cout << " Group 207 | Abdirakhman Tangirbergen & Meiirlan Meirambek\n";
        std::cout << " Nodes / MPI Ranks: " << size << "\n";
        std::cout << " OpenMP Threads per node: " << omp_get_max_threads() << "\n";
        std::cout << " Drones per node: " << drones_per_node << "\n";
        std::cout << " Mode: "
                  << (total_steps == 0 ? "LIVE CONTINUOUS (Ctrl+C to stop)"
                                       : (std::to_string(total_steps) + " steps"))
                  << " | Pace: " << pace_ms << " ms/step\n";
        std::cout << "==============================================================\n";
    }

    mpi.barrier();

    // 3. Initialize Core Simulation Engine
    sim::SimulationEngine engine(rank, size);
    engine.initialize_agents(drones_per_node);

    // Seed shared simulated TargetEntity objects (5 civilian + 100 hostile enemies)
    std::vector<sim::TargetEntity> world_entities = generate_world_entities();
    engine.set_target_entities(world_entities);
    std::vector<bool> kill_logged(world_entities.size(), false);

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
    mission.location = (rank == 0) ? sim::Vector3{20000.0f, 12000.0f, 80.0f}
                                   : sim::Vector3{30000.0f, 13000.0f, 80.0f};
    mission.type = sim::TaskType::RECONNAISSANCE;
    task_coord.submit_task(mission);

    std::cout << "[Node " << rank << "] Initialized " << engine.get_drones().size()
              << " drones in bounds [" << engine.get_bounds().min_x << ", "
              << engine.get_bounds().max_x << "]\n";

    mpi.barrier();

    // 5. Main Simulation Loop
    auto start_time = std::chrono::high_resolution_clock::now();
    int executed_steps = 0;
    size_t prev_mig_out = 0;
    sim::NodeHealthState prev_peer_state = fault_mgr.get_peer_state();

    for (int step = 1; !g_stop_requested.load() && (total_steps == 0 || step <= total_steps);
         ++step) {
        auto step_t0 = std::chrono::steady_clock::now();
        executed_steps = step;
        // Step A: Parallel update with OpenMP
        engine.step(config.delta_time);

        // Step B: Sensor observations, local combat events & local fusion
        auto local_obs = engine.collect_sensor_observations();
        fusion_mgr.add_observations(local_obs);
        telemetry_bridge.record_observations(local_obs);

        auto local_damage = engine.collect_damage_events();
        for (const auto& dmg : local_damage) {
            if (dmg.hit) {
                fusion_mgr.apply_damage_to_track(dmg.target_id, dmg.damage);
                bool target_killed = false;
                for (const auto& te : engine.get_target_entities()) {
                    if (te.id == dmg.target_id && !te.alive) target_killed = true;
                }
                if (target_killed) {
                    fusion_mgr.mark_target_eliminated(dmg.target_id);
                    size_t tid_idx = static_cast<size_t>(dmg.target_id);
                    if (tid_idx < kill_logged.size() && !kill_logged[tid_idx]) {
                        kill_logged[tid_idx] = true;
                        telemetry_bridge.record_event(
                            static_cast<uint32_t>(step), "KILL",
                            "Enemy #" + std::to_string(dmg.target_id) + " ELIMINATED by Drone #" +
                                std::to_string(dmg.attacker_drone_id) + " (2/2 hits)");
                    }
                } else {
                    telemetry_bridge.record_event(
                        static_cast<uint32_t>(step), "COMBAT",
                        "Drone #" + std::to_string(dmg.attacker_drone_id) + " hit Enemy #" +
                            std::to_string(dmg.target_id) + " (-50 HP)");
                }
                sim::CombatEventPayload evt{dmg.target_id,   dmg.attacker_drone_id,
                                            dmg.source_rank, dmg.step,
                                            dmg.damage,      dmg.hit};
                mpi.send_combat_event(peer_rank, evt);
            }
        }

        // Batch-broadcast observations to peer node every 3 steps (~7 Hz) to keep MPI queue responsive
        if (step % 3 == 0 && !local_obs.empty()) {
            mpi.send_sensor_observations_batch(peer_rank, local_obs);
        }

        // Step C: Detect boundary crossings and trigger outbound migrations
        migration_mgr.process_outbound_migrations();

        // Step D: Send periodic heartbeat & asynchronous state checkpoint
        if (step % config.heartbeat_interval_steps == 0) {
            mpi.send_heartbeat(peer_rank, step, static_cast<int>(engine.get_active_drone_count()));
        }
        if (step % config.checkpoint_interval_steps == 0 && !fault_mgr.is_autonomous_mode()) {
            auto cp = fault_mgr.build_checkpoint(static_cast<uint32_t>(step), engine);
            mpi.send_checkpoint_sync(peer_rank, cp);
            telemetry_bridge.record_event(
                static_cast<uint32_t>(step), "CHECKPOINT",
                "Checkpoint #" + std::to_string(fault_mgr.get_checkpoint_count()) +
                    " saved & synced (Step " + std::to_string(step) + ")");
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

        mpi.poll_incoming_messages(incoming_migrations, incoming_acks, incoming_heartbeats,
                                   incoming_observations, &incoming_combat, &incoming_announces,
                                   &incoming_bids, &incoming_claims, &incoming_checkpoints);

        // Step F: Handle incoming MPI data
        if (!incoming_migrations.empty()) {
            size_t before_in = migration_mgr.get_total_migrated_in();
            migration_mgr.handle_incoming_migrations(incoming_migrations);
            if (migration_mgr.get_total_migrated_in() > before_in) {
                const auto& st0 = incoming_migrations.front().drone_state;
                telemetry_bridge.record_event(static_cast<uint32_t>(step), "MIGRATE",
                                              "Accepted Drone #" + std::to_string(st0.id) +
                                                  " (HP " +
                                                  std::to_string(static_cast<int>(st0.hp)) +
                                                  "%) from Node " + std::to_string(st0.owner_rank));
            }
        }
        if (!incoming_acks.empty()) {
            migration_mgr.handle_incoming_acks(incoming_acks);
            size_t now_out = migration_mgr.get_total_migrated_out();
            if (now_out > prev_mig_out) {
                telemetry_bridge.record_event(static_cast<uint32_t>(step), "ACK",
                                              "ACK received -> purged " +
                                                  std::to_string(now_out - prev_mig_out) +
                                                  " migrated drone(s) (Zero Duplicates)");
                prev_mig_out = now_out;
            }
        }
        if (!incoming_observations.empty()) {
            fusion_mgr.add_observations(incoming_observations);
            telemetry_bridge.record_observations(incoming_observations);
        }
        for (const auto& evt : incoming_combat) {
            if (evt.hit) {
                sim::DamageEvent dmg{evt.target_id,   evt.attacker_drone_id,
                                     evt.source_rank, evt.step,
                                     evt.damage,      evt.hit};
                engine.apply_damage_event(dmg);
                fusion_mgr.apply_damage_to_track(evt.target_id, evt.damage);
                for (const auto& te : engine.get_target_entities()) {
                    if (te.id == dmg.target_id && !te.alive) {
                        fusion_mgr.mark_target_eliminated(dmg.target_id);
                        size_t tid_idx = static_cast<size_t>(dmg.target_id);
                        if (tid_idx < kill_logged.size()) kill_logged[tid_idx] = true;
                        break;
                    }
                }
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
            telemetry_bridge.record_event(
                static_cast<uint32_t>(step), "RECOVER",
                "Peer Node " + std::to_string(peer_rank) + " reconnected -> Checkpoint reconciled");
        }

        // Step G: Process tasks, force-ratio auctions, decay stale tracks, check timeouts &
        // liveness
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
        if (fault_mgr.get_peer_state() != prev_peer_state) {
            prev_peer_state = fault_mgr.get_peer_state();
            if (prev_peer_state == sim::NodeHealthState::FAILED ||
                prev_peer_state == sim::NodeHealthState::PARTITIONED) {
                telemetry_bridge.record_event(
                    static_cast<uint32_t>(step), "FAULT",
                    "Peer Node " + std::to_string(peer_rank) + " unreachable -> Border frozen");
            }
        }

        // Eliminated targets remain dead so Enemies (alive / elim.) updates accurately throughout the run

        // Throttled (15 FPS) non-blocking JSON telemetry snapshot
        telemetry_bridge.publish_snapshot(static_cast<uint32_t>(step), engine, fusion_mgr,
                                          migration_mgr, fault_mgr);

        // Step H: Telemetry log every 30 steps
        if (step % 30 == 0 || (total_steps > 0 && step == total_steps)) {
            std::cout << "[Step " << step << " | Node " << rank << "] "
                      << "Active Drones: " << engine.get_active_drone_count()
                      << " | Migrated Out: " << migration_mgr.get_total_migrated_out()
                      << " | Migrated In: " << migration_mgr.get_total_migrated_in()
                      << " | Fused Tracks: " << fusion_mgr.get_track_count() << "\n";
        }

        // Pace simulation to 20 Hz real-time deadline while keeping MPI non-blocking sends
        // progressing
        if (pace_ms > 0) {
            auto deadline = step_t0 + std::chrono::milliseconds(pace_ms);
            while (std::chrono::steady_clock::now() < deadline) {
                mpi.flush_completed_sends();
                auto rem = std::chrono::duration_cast<std::chrono::milliseconds>(
                    deadline - std::chrono::steady_clock::now());
                if (rem.count() <= 0) break;
                std::this_thread::sleep_for(std::min(rem, std::chrono::milliseconds(5)));
            }
        }
    }

    auto end_time = std::chrono::high_resolution_clock::now();
    double total_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();
    telemetry_bridge.stop();

    if (!g_stop_requested.load()) {
        mpi.barrier();
    }

    if (rank == 0) {
        double avg_ms = executed_steps > 0 ? (total_ms / executed_steps) : 0.0;
        std::cout << "\n==============================================================\n";
        std::cout << " Simulation Completed Successfully (" << executed_steps << " steps)!\n";
        std::cout << " Total Time: " << total_ms << " ms (" << avg_ms << " ms/step)\n";
        std::cout << "==============================================================\n";
    }

    return 0;
}
