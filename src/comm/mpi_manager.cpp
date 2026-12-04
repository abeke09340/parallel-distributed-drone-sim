#include "comm/mpi_manager.hpp"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <iostream>
#include <thread>
#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif

namespace sim {

MpiManager::MpiManager(int* argc, char*** argv) {
    if (init_tcp_transport(argc, argv)) {
        return;
    }

    int provided = 0;
    MPI_Init_thread(argc, argv, MPI_THREAD_FUNNELED, &provided);
    MPI_Comm_rank(MPI_COMM_WORLD, &rank_);
    MPI_Comm_size(MPI_COMM_WORLD, &size_);

    char proc_name[MPI_MAX_PROCESSOR_NAME];
    int name_len = 0;
    MPI_Get_processor_name(proc_name, &name_len);
    hostname_ = std::string(proc_name, static_cast<size_t>(name_len));

    std::cout << "[MPI Init] Rank " << rank_ << " / " << size_ << " running on host: " << hostname_
              << " (Thread level: " << provided << ")\n";
}

MpiManager::~MpiManager() {
    if (tcp_mode_) {
        if (tcp_peer_fd_ >= 0) close(tcp_peer_fd_);
        if (tcp_listen_fd_ >= 0) close(tcp_listen_fd_);
        return;
    }

    // Ensure all pending non-blocking sends complete before MPI_Finalize
    for (auto& pending : pending_sends_) {
        if (pending.request != MPI_REQUEST_NULL) {
            MPI_Wait(&pending.request, MPI_STATUS_IGNORE);
        }
    }
    pending_sends_.clear();

    int finalized = 0;
    MPI_Finalized(&finalized);
    if (!finalized) {
        // Drain any trailing non-blocking messages so MPICH MPI_Finalize sees 0 unmatched messages
        MPI_Barrier(MPI_COMM_WORLD);
        int flag = 0;
        MPI_Status status;
        while (true) {
            MPI_Iprobe(MPI_ANY_SOURCE, MPI_ANY_TAG, MPI_COMM_WORLD, &flag, &status);
            if (!flag) break;
            int count = 0;
            MPI_Get_count(&status, MPI_BYTE, &count);
            std::vector<uint8_t> tmp(static_cast<size_t>(std::max(0, count)));
            MPI_Recv(tmp.data(), count, MPI_BYTE, status.MPI_SOURCE, status.MPI_TAG, MPI_COMM_WORLD,
                     MPI_STATUS_IGNORE);
        }
        MPI_Barrier(MPI_COMM_WORLD);
        MPI_Finalize();
    }
}

void MpiManager::barrier() {
    if (tcp_mode_) {
        tcp_ensure_connected();
        return;
    }
    if (size_ > 1) {
        MPI_Barrier(MPI_COMM_WORLD);
    }
}

void MpiManager::flush_completed_sends() {
    for (auto it = pending_sends_.begin(); it != pending_sends_.end();) {
        int completed = 0;
        MPI_Test(&it->request, &completed, MPI_STATUS_IGNORE);
        if (completed) {
            it = pending_sends_.erase(it);
        } else {
            ++it;
        }
    }
}

void MpiManager::post_isend(int dest_rank, MpiMessageTag tag, const void* data, size_t bytes) {
    if (size_ <= 1 || bytes == 0) {
        return;
    }
    if (tcp_mode_) {
        (void)dest_rank;
        tcp_send_frame(static_cast<int32_t>(tag), data, bytes);
        return;
    }

    flush_completed_sends();

    PendingSend& entry = pending_sends_.emplace_back();
    entry.buffer.resize(bytes);
    std::memcpy(entry.buffer.data(), data, bytes);

    MPI_Isend(entry.buffer.data(), static_cast<int>(bytes), MPI_BYTE, dest_rank, tag,
              MPI_COMM_WORLD, &entry.request);
}

void MpiManager::send_migration_request(int dest_rank, const DroneState& drone) {
    MigrationPayload payload{drone};
    post_isend(dest_rank, TAG_MIGRATION_REQ, &payload, sizeof(MigrationPayload));
}

void MpiManager::send_migration_batch(int dest_rank, const std::vector<DroneState>& drones) {
    if (drones.empty()) return;
    // Chunk below MPICH eager threshold (~16 KB) so MPI_Recv never blocks on rendezvous
    constexpr size_t kMaxBatch = 32;
    std::vector<MigrationPayload> payloads;
    for (size_t offset = 0; offset < drones.size(); offset += kMaxBatch) {
        size_t count = std::min(kMaxBatch, drones.size() - offset);
        payloads.clear();
        payloads.reserve(count);
        for (size_t i = 0; i < count; ++i) {
            payloads.push_back(MigrationPayload{drones[offset + i]});
        }
        post_isend(dest_rank, TAG_MIGRATION_REQ, payloads.data(),
                   payloads.size() * sizeof(MigrationPayload));
    }
}

void MpiManager::send_migration_ack(int dest_rank, int drone_id, uint32_t seq, bool accepted) {
    MigrationAckPayload ack{drone_id, rank_, dest_rank, seq, accepted};
    post_isend(dest_rank, TAG_MIGRATION_ACK, &ack, sizeof(MigrationAckPayload));
}

void MpiManager::send_heartbeat(int dest_rank, uint32_t step, int active_drones) {
    auto now = std::chrono::duration_cast<std::chrono::milliseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
                   .count();

    HeartbeatPayload hb{rank_, step, active_drones, static_cast<double>(now)};
    post_isend(dest_rank, TAG_HEARTBEAT, &hb, sizeof(HeartbeatPayload));
}

void MpiManager::send_sensor_observation(int dest_rank, const SensorObservation& obs) {
    post_isend(dest_rank, TAG_SENSOR_OBSERVATION, &obs, sizeof(SensorObservation));
}

void MpiManager::send_sensor_observations_batch(
    int dest_rank, const std::vector<SensorObservation>& observations) {
    if (observations.empty()) return;
    // Chunk below MPICH eager threshold so receiver poll never stalls waiting for sender progress
    constexpr size_t kMaxObsBatch = 64;
    for (size_t offset = 0; offset < observations.size(); offset += kMaxObsBatch) {
        size_t count = std::min(kMaxObsBatch, observations.size() - offset);
        post_isend(dest_rank, TAG_SENSOR_OBSERVATION, observations.data() + offset,
                   count * sizeof(SensorObservation));
    }
}

void MpiManager::send_combat_event(int dest_rank, const CombatEventPayload& evt) {
    post_isend(dest_rank, TAG_COMBAT_EVENT, &evt, sizeof(CombatEventPayload));
}

void MpiManager::send_task_announce(int dest_rank, const TaskAuctionPayload& announce) {
    post_isend(dest_rank, TAG_TASK_ANNOUNCE, &announce, sizeof(TaskAuctionPayload));
}

void MpiManager::send_task_bid(int dest_rank, const TaskBidPayload& bid) {
    post_isend(dest_rank, TAG_TASK_BID, &bid, sizeof(TaskBidPayload));
}

void MpiManager::send_task_claim(int dest_rank, const TaskClaimPayload& claim) {
    post_isend(dest_rank, TAG_TASK_CLAIM, &claim, sizeof(TaskClaimPayload));
}

void MpiManager::send_checkpoint_sync(int dest_rank, const CheckpointSyncPayload& checkpoint) {
    post_isend(dest_rank, TAG_CHECKPOINT_SYNC, &checkpoint, sizeof(CheckpointSyncPayload));
}

namespace {
template <typename T>
void recv_typed_batch(MPI_Status& probe_status, std::vector<T>& out) {
    int byte_count = 0;
    MPI_Get_count(&probe_status, MPI_BYTE, &byte_count);
    if (byte_count <= 0) return;

    size_t elem_count = static_cast<size_t>(byte_count) / sizeof(T);
    if (elem_count == 0) {
        std::vector<uint8_t> discard(static_cast<size_t>(byte_count));
        MPI_Recv(discard.data(), byte_count, MPI_BYTE, probe_status.MPI_SOURCE,
                 probe_status.MPI_TAG, MPI_COMM_WORLD, MPI_STATUS_IGNORE);
        return;
    }

    size_t old_size = out.size();
    out.resize(old_size + elem_count);
    MPI_Recv(out.data() + old_size, static_cast<int>(elem_count * sizeof(T)), MPI_BYTE,
             probe_status.MPI_SOURCE, probe_status.MPI_TAG, MPI_COMM_WORLD, MPI_STATUS_IGNORE);
}
}  // namespace

void MpiManager::poll_incoming_messages(std::vector<MigrationPayload>& incoming_migrations,
                                        std::vector<MigrationAckPayload>& incoming_acks,
                                        std::vector<HeartbeatPayload>& incoming_heartbeats,
                                        std::vector<SensorObservation>& incoming_observations,
                                        std::vector<CombatEventPayload>* incoming_combat_events,
                                        std::vector<TaskAuctionPayload>* incoming_task_announces,
                                        std::vector<TaskBidPayload>* incoming_task_bids,
                                        std::vector<TaskClaimPayload>* incoming_task_claims,
                                        std::vector<CheckpointSyncPayload>* incoming_checkpoints) {
    if (size_ <= 1) return;
    if (tcp_mode_) {
        tcp_poll_frames(incoming_migrations, incoming_acks, incoming_heartbeats,
                        incoming_observations, incoming_combat_events, incoming_task_announces,
                        incoming_task_bids, incoming_task_claims, incoming_checkpoints);
        return;
    }

    flush_completed_sends();

    int flag = 0;
    MPI_Status status;

    // Drain all available messages non-blockingly
    while (true) {
        MPI_Iprobe(MPI_ANY_SOURCE, MPI_ANY_TAG, MPI_COMM_WORLD, &flag, &status);
        if (!flag) {
            break;  // No more pending messages right now
        }

        switch (status.MPI_TAG) {
            case TAG_MIGRATION_REQ:
                recv_typed_batch(status, incoming_migrations);
                break;
            case TAG_MIGRATION_ACK:
                recv_typed_batch(status, incoming_acks);
                break;
            case TAG_HEARTBEAT:
                recv_typed_batch(status, incoming_heartbeats);
                break;
            case TAG_SENSOR_OBSERVATION:
                recv_typed_batch(status, incoming_observations);
                break;
            case TAG_COMBAT_EVENT:
                if (incoming_combat_events != nullptr) {
                    recv_typed_batch(status, *incoming_combat_events);
                } else {
                    int byte_count = 0;
                    MPI_Get_count(&status, MPI_BYTE, &byte_count);
                    std::vector<uint8_t> discard(static_cast<size_t>(std::max(0, byte_count)));
                    MPI_Recv(discard.data(), byte_count, MPI_BYTE, status.MPI_SOURCE,
                             status.MPI_TAG, MPI_COMM_WORLD, MPI_STATUS_IGNORE);
                }
                break;
            case TAG_TASK_ANNOUNCE:
                if (incoming_task_announces != nullptr) {
                    recv_typed_batch(status, *incoming_task_announces);
                } else {
                    int byte_count = 0;
                    MPI_Get_count(&status, MPI_BYTE, &byte_count);
                    std::vector<uint8_t> discard(static_cast<size_t>(std::max(0, byte_count)));
                    MPI_Recv(discard.data(), byte_count, MPI_BYTE, status.MPI_SOURCE,
                             status.MPI_TAG, MPI_COMM_WORLD, MPI_STATUS_IGNORE);
                }
                break;
            case TAG_TASK_BID:
                if (incoming_task_bids != nullptr) {
                    recv_typed_batch(status, *incoming_task_bids);
                } else {
                    int byte_count = 0;
                    MPI_Get_count(&status, MPI_BYTE, &byte_count);
                    std::vector<uint8_t> discard(static_cast<size_t>(std::max(0, byte_count)));
                    MPI_Recv(discard.data(), byte_count, MPI_BYTE, status.MPI_SOURCE,
                             status.MPI_TAG, MPI_COMM_WORLD, MPI_STATUS_IGNORE);
                }
                break;
            case TAG_TASK_CLAIM:
                if (incoming_task_claims != nullptr) {
                    recv_typed_batch(status, *incoming_task_claims);
                } else {
                    int byte_count = 0;
                    MPI_Get_count(&status, MPI_BYTE, &byte_count);
                    std::vector<uint8_t> discard(static_cast<size_t>(std::max(0, byte_count)));
                    MPI_Recv(discard.data(), byte_count, MPI_BYTE, status.MPI_SOURCE,
                             status.MPI_TAG, MPI_COMM_WORLD, MPI_STATUS_IGNORE);
                }
                break;
            case TAG_CHECKPOINT_SYNC:
                if (incoming_checkpoints != nullptr) {
                    recv_typed_batch(status, *incoming_checkpoints);
                } else {
                    int byte_count = 0;
                    MPI_Get_count(&status, MPI_BYTE, &byte_count);
                    std::vector<uint8_t> discard(static_cast<size_t>(std::max(0, byte_count)));
                    MPI_Recv(discard.data(), byte_count, MPI_BYTE, status.MPI_SOURCE,
                             status.MPI_TAG, MPI_COMM_WORLD, MPI_STATUS_IGNORE);
                }
                break;
            default: {
                int byte_count = 0;
                MPI_Get_count(&status, MPI_BYTE, &byte_count);
                std::vector<uint8_t> discard(static_cast<size_t>(std::max(0, byte_count)));
                MPI_Recv(discard.data(), byte_count, MPI_BYTE, status.MPI_SOURCE, status.MPI_TAG,
                         MPI_COMM_WORLD, MPI_STATUS_IGNORE);
                break;
            }
        }
    }
}

bool MpiManager::init_tcp_transport(int* argc, char*** argv) {
    if (argc == nullptr || argv == nullptr) return false;
    bool found_tcp = false;
    int parsed_rank = 0;
    uint16_t parsed_port = 9000;
    std::string parsed_peer;

    for (int i = 1; i < *argc; ++i) {
        std::string arg = (*argv)[i];
        if (arg == "--tcp") {
            found_tcp = true;
        } else if (arg == "--rank" && i + 1 < *argc) {
            parsed_rank = std::stoi((*argv)[++i]);
        } else if (arg == "--port" && i + 1 < *argc) {
            parsed_port = static_cast<uint16_t>(std::stoi((*argv)[++i]));
        } else if (arg == "--peer" && i + 1 < *argc) {
            parsed_peer = (*argv)[++i];
        }
    }
    if (!found_tcp) return false;

    tcp_mode_ = true;
    rank_ = parsed_rank;
    size_ = 2;
    tcp_listen_port_ = parsed_port;

    auto colon = parsed_peer.find(':');
    if (colon != std::string::npos) {
        tcp_peer_ip_ = parsed_peer.substr(0, colon);
        tcp_peer_port_ = static_cast<uint16_t>(std::stoi(parsed_peer.substr(colon + 1)));
    } else {
        tcp_peer_ip_ = parsed_peer;
        tcp_peer_port_ = parsed_port;
    }

    char hostbuf[256]{};
    gethostname(hostbuf, sizeof(hostbuf));
    hostname_ = hostbuf;

    tcp_listen_fd_ = socket(AF_INET, SOCK_STREAM, 0);
    int opt = 1;
    setsockopt(tcp_listen_fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(tcp_listen_port_);
    if (bind(tcp_listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 ||
        listen(tcp_listen_fd_, 4) < 0) {
        std::cerr << "[TCP Init] Failed to bind port " << tcp_listen_port_ << "\n";
    }
    fcntl(tcp_listen_fd_, F_SETFL, fcntl(tcp_listen_fd_, F_GETFL, 0) | O_NONBLOCK);

    std::cout << "[TCP Init] Rank " << rank_ << " / 2 on " << hostname_
              << " listening :" << tcp_listen_port_ << " -> peer " << tcp_peer_ip_ << ":"
              << tcp_peer_port_ << "\n";
    return true;
}

void MpiManager::tcp_ensure_connected() {
    if (tcp_peer_fd_ >= 0) return;

    // Wait up to 30 seconds for peer connection during startup
    for (int attempt = 0; attempt < 150 && tcp_peer_fd_ < 0; ++attempt) {
        if (tcp_listen_fd_ >= 0) {
            int accepted = accept(tcp_listen_fd_, nullptr, nullptr);
            if (accepted >= 0) {
                tcp_peer_fd_ = accepted;
                break;
            }
        }
        if (rank_ == 0 && !tcp_peer_ip_.empty()) {
            int s = socket(AF_INET, SOCK_STREAM, 0);
            if (s >= 0) {
                sockaddr_in peer_addr{};
                peer_addr.sin_family = AF_INET;
                peer_addr.sin_port = htons(tcp_peer_port_);
                if (inet_pton(AF_INET, tcp_peer_ip_.c_str(), &peer_addr.sin_addr) == 1 &&
                    connect(s, reinterpret_cast<sockaddr*>(&peer_addr), sizeof(peer_addr)) == 0) {
                    tcp_peer_fd_ = s;
                    break;
                }
                close(s);
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    if (tcp_peer_fd_ >= 0) {
        int flag = 1;
        setsockopt(tcp_peer_fd_, IPPROTO_TCP, TCP_NODELAY, &flag, sizeof(flag));
        fcntl(tcp_peer_fd_, F_SETFL, fcntl(tcp_peer_fd_, F_GETFL, 0) | O_NONBLOCK);
        std::cout << "[TCP Connected] Rank " << rank_ << " linked with peer!\n";
    }
}

void MpiManager::tcp_send_frame(int32_t tag, const void* data, size_t bytes) {
    if (tcp_peer_fd_ < 0) return;
    uint32_t len = static_cast<uint32_t>(bytes);
    uint8_t hdr[8];
    std::memcpy(hdr, &tag, 4);
    std::memcpy(hdr + 4, &len, 4);

    ssize_t s1 = send(tcp_peer_fd_, hdr, 8, MSG_NOSIGNAL);
    ssize_t s2 = send(tcp_peer_fd_, data, len, MSG_NOSIGNAL);
    if (s1 < 0 || s2 < 0) {
        if (errno != EAGAIN && errno != EWOULDBLOCK) {
            close(tcp_peer_fd_);
            tcp_peer_fd_ = -1;
        }
    }
}

namespace {
template <typename T>
void append_from_bytes(const uint8_t* ptr, size_t bytes, std::vector<T>& out) {
    size_t count = bytes / sizeof(T);
    size_t old_sz = out.size();
    out.resize(old_sz + count);
    if (count > 0) {
        std::memcpy(out.data() + old_sz, ptr, count * sizeof(T));
    }
}
}  // namespace

void MpiManager::tcp_poll_frames(std::vector<MigrationPayload>& incoming_migrations,
                                 std::vector<MigrationAckPayload>& incoming_acks,
                                 std::vector<HeartbeatPayload>& incoming_heartbeats,
                                 std::vector<SensorObservation>& incoming_observations,
                                 std::vector<CombatEventPayload>* incoming_combat_events,
                                 std::vector<TaskAuctionPayload>* incoming_task_announces,
                                 std::vector<TaskBidPayload>* incoming_task_bids,
                                 std::vector<TaskClaimPayload>* incoming_task_claims,
                                 std::vector<CheckpointSyncPayload>* incoming_checkpoints) {
    if (tcp_peer_fd_ < 0) return;

    uint8_t tmp[65536];
    while (true) {
        ssize_t n = recv(tcp_peer_fd_, tmp, sizeof(tmp), 0);
        if (n > 0) {
            tcp_recv_buf_.insert(tcp_recv_buf_.end(), tmp, tmp + n);
        } else {
            break;
        }
    }

    size_t offset = 0;
    while (tcp_recv_buf_.size() - offset >= 8) {
        int32_t tag = 0;
        uint32_t len = 0;
        std::memcpy(&tag, tcp_recv_buf_.data() + offset, 4);
        std::memcpy(&len, tcp_recv_buf_.data() + offset + 4, 4);
        if (tcp_recv_buf_.size() - offset < 8 + static_cast<size_t>(len)) {
            break;
        }
        const uint8_t* payload = tcp_recv_buf_.data() + offset + 8;
        switch (tag) {
            case TAG_MIGRATION_REQ:
                append_from_bytes(payload, len, incoming_migrations);
                break;
            case TAG_MIGRATION_ACK:
                append_from_bytes(payload, len, incoming_acks);
                break;
            case TAG_HEARTBEAT:
                append_from_bytes(payload, len, incoming_heartbeats);
                break;
            case TAG_SENSOR_OBSERVATION:
                append_from_bytes(payload, len, incoming_observations);
                break;
            case TAG_COMBAT_EVENT:
                if (incoming_combat_events)
                    append_from_bytes(payload, len, *incoming_combat_events);
                break;
            case TAG_TASK_ANNOUNCE:
                if (incoming_task_announces)
                    append_from_bytes(payload, len, *incoming_task_announces);
                break;
            case TAG_TASK_BID:
                if (incoming_task_bids) append_from_bytes(payload, len, *incoming_task_bids);
                break;
            case TAG_TASK_CLAIM:
                if (incoming_task_claims) append_from_bytes(payload, len, *incoming_task_claims);
                break;
            case TAG_CHECKPOINT_SYNC:
                if (incoming_checkpoints) append_from_bytes(payload, len, *incoming_checkpoints);
                break;
            default:
                break;
        }
        offset += 8 + static_cast<size_t>(len);
    }
    if (offset > 0) {
        tcp_recv_buf_.erase(tcp_recv_buf_.begin(),
                            tcp_recv_buf_.begin() + static_cast<std::ptrdiff_t>(offset));
    }
}

}  // namespace sim
