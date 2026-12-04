#pragma once

#include "comm/protocol.hpp"
#include <cstdint>
#include <list>
#ifdef SIM_HAS_MPI
#include <mpi.h>
#endif
#include <string>
#include <vector>

namespace sim {

class MpiManager {
public:
    MpiManager(int* argc, char*** argv);
    ~MpiManager();

    // Prevent copies
    MpiManager(const MpiManager&) = delete;
    MpiManager& operator=(const MpiManager&) = delete;

    int get_rank() const { return rank_; }
    int get_size() const { return size_; }
    int get_peer_rank() const { return (rank_ == 0) ? 1 : 0; }
    const std::string& get_hostname() const { return hostname_; }
    bool is_tcp_mode() const { return tcp_mode_; }
#ifdef SIM_HAS_MPI
    size_t get_pending_send_count() const { return pending_sends_.size(); }
#else
    size_t get_pending_send_count() const { return tcp_send_buf_.size(); }
#endif

    // Non-blocking send methods (MPI_Isend or direct TCP frame)
    void send_migration_request(int dest_rank, const DroneState& drone);
    void send_migration_batch(int dest_rank, const std::vector<DroneState>& drones);
    void send_migration_ack(int dest_rank, int drone_id, uint32_t seq, bool accepted);
    void send_heartbeat(int dest_rank, uint32_t step, int active_drones);
    void send_sensor_observation(int dest_rank, const SensorObservation& obs);
    void send_sensor_observations_batch(int dest_rank, const std::vector<SensorObservation>& observations);
    void send_combat_event(int dest_rank, const CombatEventPayload& evt);
    void send_task_announce(int dest_rank, const TaskAuctionPayload& announce);
    void send_task_bid(int dest_rank, const TaskBidPayload& bid);
    void send_task_claim(int dest_rank, const TaskClaimPayload& claim);
    void send_checkpoint_sync(int dest_rank, const CheckpointSyncPayload& checkpoint);

    // Reclaim completed non-blocking send buffers / flush TCP send queue
    void flush_completed_sends();

    // Non-blocking poll for incoming messages (supports single & batched payloads)
    void poll_incoming_messages(
        std::vector<MigrationPayload>& incoming_migrations,
        std::vector<MigrationAckPayload>& incoming_acks,
        std::vector<HeartbeatPayload>& incoming_heartbeats,
        std::vector<SensorObservation>& incoming_observations,
        std::vector<CombatEventPayload>* incoming_combat_events = nullptr,
        std::vector<TaskAuctionPayload>* incoming_task_announces = nullptr,
        std::vector<TaskBidPayload>* incoming_task_bids = nullptr,
        std::vector<TaskClaimPayload>* incoming_task_claims = nullptr,
        std::vector<CheckpointSyncPayload>* incoming_checkpoints = nullptr
    );

    // Barrier sync
    void barrier();

private:
#ifdef SIM_HAS_MPI
    struct PendingSend {
        MPI_Request request{MPI_REQUEST_NULL};
        std::vector<uint8_t> buffer;
    };
    std::list<PendingSend> pending_sends_;
#endif

    void post_isend(int dest_rank, MpiMessageTag tag, const void* data, size_t bytes);
    bool init_tcp_transport(int* argc, char*** argv);
    void tcp_ensure_connected();
    bool tcp_handshake(intptr_t fd);
    void tcp_send_frame(int32_t tag, const void* data, size_t bytes);
    void tcp_flush_send_buf();
    void tcp_poll_frames(
        std::vector<MigrationPayload>& incoming_migrations,
        std::vector<MigrationAckPayload>& incoming_acks,
        std::vector<HeartbeatPayload>& incoming_heartbeats,
        std::vector<SensorObservation>& incoming_observations,
        std::vector<CombatEventPayload>* incoming_combat_events,
        std::vector<TaskAuctionPayload>* incoming_task_announces,
        std::vector<TaskBidPayload>* incoming_task_bids,
        std::vector<TaskClaimPayload>* incoming_task_claims,
        std::vector<CheckpointSyncPayload>* incoming_checkpoints
    );

    int rank_{0};
    int size_{1};
    std::string hostname_;

    // Direct TCP transport mode (--tcp --rank R --port P --peer IP:PORT)
    bool tcp_mode_{false};
    bool tcp_wsa_started_{false};
    intptr_t tcp_listen_fd_{-1};
    intptr_t tcp_peer_fd_{-1};
    uint16_t tcp_listen_port_{9000};
    std::string tcp_peer_ip_;
    uint16_t tcp_peer_port_{9000};
    std::vector<uint8_t> tcp_send_buf_;
    std::vector<uint8_t> tcp_recv_buf_;
};

}  // namespace sim
