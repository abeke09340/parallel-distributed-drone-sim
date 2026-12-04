#include "comm/mpi_manager.hpp"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "ws2_32.lib")
#else
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#include <csignal>
#endif

#include <algorithm>
#include <chrono>
#include <cstring>
#include <iostream>
#include <thread>

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif

namespace sim {

namespace {

constexpr intptr_t kInvalidSock = -1;

#ifdef _WIN32
using NativeSock = SOCKET;
inline NativeSock to_native(intptr_t fd) { return static_cast<NativeSock>(fd); }
inline intptr_t from_native(NativeSock s) {
    return (s == INVALID_SOCKET) ? kInvalidSock : static_cast<intptr_t>(s);
}
inline void close_sock(intptr_t& fd) {
    if (fd != kInvalidSock) {
        closesocket(to_native(fd));
        fd = kInvalidSock;
    }
}
inline bool set_nonblocking(intptr_t fd, bool nb) {
    u_long mode = nb ? 1 : 0;
    return ioctlsocket(to_native(fd), FIONBIO, &mode) == 0;
}
inline bool last_err_would_block() {
    int e = WSAGetLastError();
    return e == WSAEWOULDBLOCK || e == WSAEINPROGRESS;
}
#else
using NativeSock = int;
inline NativeSock to_native(intptr_t fd) { return static_cast<NativeSock>(fd); }
inline intptr_t from_native(NativeSock s) { return (s < 0) ? kInvalidSock : static_cast<intptr_t>(s); }
inline void close_sock(intptr_t& fd) {
    if (fd != kInvalidSock) {
        close(to_native(fd));
        fd = kInvalidSock;
    }
}
inline bool set_nonblocking(intptr_t fd, bool nb) {
    int flags = fcntl(to_native(fd), F_GETFL, 0);
    if (flags < 0) return false;
    return fcntl(to_native(fd), F_SETFL, nb ? (flags | O_NONBLOCK) : (flags & ~O_NONBLOCK)) == 0;
}
inline bool last_err_would_block() {
    return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINPROGRESS;
}
#endif

bool connect_with_timeout(intptr_t fd, const sockaddr_in& peer_addr, int timeout_ms) {
    set_nonblocking(fd, true);
    int rc = connect(to_native(fd), reinterpret_cast<const sockaddr*>(&peer_addr), sizeof(peer_addr));
    if (rc == 0) {
        set_nonblocking(fd, false);
        return true;
    }
    if (!last_err_would_block()) {
        return false;
    }
    fd_set wfds;
    FD_ZERO(&wfds);
    FD_SET(to_native(fd), &wfds);
    timeval tv{};
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;
    int sel = select(static_cast<int>(to_native(fd)) + 1, nullptr, &wfds, nullptr, &tv);
    if (sel <= 0) return false;
    int so_err = 0;
    socklen_t len = sizeof(so_err);
    if (getsockopt(to_native(fd), SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&so_err), &len) != 0 ||
        so_err != 0) {
        return false;
    }
    set_nonblocking(fd, false);
    return true;
}

bool send_exact_blocking(intptr_t fd, const uint8_t* data, size_t len) {
    size_t sent = 0;
    while (sent < len) {
        int n = static_cast<int>(
            send(to_native(fd), reinterpret_cast<const char*>(data + sent),
                 static_cast<int>(len - sent), MSG_NOSIGNAL));
        if (n <= 0) return false;
        sent += static_cast<size_t>(n);
    }
    return true;
}

bool recv_exact_with_timeout(intptr_t fd, uint8_t* dst, size_t len, int timeout_ms) {
    size_t got = 0;
    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (got < len) {
        auto rem = std::chrono::duration_cast<std::chrono::milliseconds>(
                       deadline - std::chrono::steady_clock::now())
                       .count();
        if (rem <= 0) return false;
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(to_native(fd), &rfds);
        timeval tv{};
        tv.tv_sec = static_cast<long>(rem / 1000);
        tv.tv_usec = static_cast<long>((rem % 1000) * 1000);
        int sel = select(static_cast<int>(to_native(fd)) + 1, &rfds, nullptr, nullptr, &tv);
        if (sel <= 0) return false;
        int n = static_cast<int>(recv(to_native(fd), reinterpret_cast<char*>(dst + got),
                                      static_cast<int>(len - got), 0));
        if (n <= 0) return false;
        got += static_cast<size_t>(n);
    }
    return true;
}

}  // namespace

MpiManager::MpiManager(int* argc, char*** argv) {
    if (init_tcp_transport(argc, argv)) {
        return;
    }

#ifdef SIM_HAS_MPI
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
#else
    rank_ = 0;
    size_ = 1;
    hostname_ = "localhost";
    std::cout << "[Standalone Init] Built without MPI; running single-node (pass --tcp for 2-PC mode)\n";
#endif
}

MpiManager::~MpiManager() {
    if (tcp_mode_) {
        close_sock(tcp_peer_fd_);
        close_sock(tcp_listen_fd_);
#ifdef _WIN32
        if (tcp_wsa_started_) {
            WSACleanup();
            tcp_wsa_started_ = false;
        }
#endif
        return;
    }

#ifdef SIM_HAS_MPI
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
#endif
}

void MpiManager::barrier() {
    if (tcp_mode_) {
        tcp_ensure_connected();
        return;
    }
#ifdef SIM_HAS_MPI
    if (size_ > 1) {
        MPI_Barrier(MPI_COMM_WORLD);
    }
#endif
}

void MpiManager::flush_completed_sends() {
    if (tcp_mode_) {
        tcp_flush_send_buf();
        return;
    }
#ifdef SIM_HAS_MPI
    for (auto it = pending_sends_.begin(); it != pending_sends_.end();) {
        int completed = 0;
        MPI_Test(&it->request, &completed, MPI_STATUS_IGNORE);
        if (completed) {
            it = pending_sends_.erase(it);
        } else {
            ++it;
        }
    }
#endif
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

#ifdef SIM_HAS_MPI
    flush_completed_sends();

    PendingSend& entry = pending_sends_.emplace_back();
    entry.buffer.resize(bytes);
    std::memcpy(entry.buffer.data(), data, bytes);

    MPI_Isend(entry.buffer.data(), static_cast<int>(bytes), MPI_BYTE, dest_rank, tag,
              MPI_COMM_WORLD, &entry.request);
#else
    (void)dest_rank;
    (void)tag;
    (void)data;
#endif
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

#ifdef SIM_HAS_MPI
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
#endif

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
        tcp_flush_send_buf();
        tcp_poll_frames(incoming_migrations, incoming_acks, incoming_heartbeats,
                        incoming_observations, incoming_combat_events, incoming_task_announces,
                        incoming_task_bids, incoming_task_claims, incoming_checkpoints);
        return;
    }

#ifdef SIM_HAS_MPI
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
#endif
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

#ifdef _WIN32
    WSADATA wsa_data{};
    if (WSAStartup(MAKEWORD(2, 2), &wsa_data) == 0) {
        tcp_wsa_started_ = true;
    } else {
        std::cerr << "[TCP Init] WSAStartup failed\n";
        return true;
    }
#else
    std::signal(SIGPIPE, SIG_IGN);
#endif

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

    tcp_listen_fd_ = from_native(socket(AF_INET, SOCK_STREAM, 0));
    if (tcp_listen_fd_ != kInvalidSock) {
        int opt = 1;
        setsockopt(to_native(tcp_listen_fd_), SOL_SOCKET, SO_REUSEADDR,
                   reinterpret_cast<const char*>(&opt), sizeof(opt));

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = INADDR_ANY;
        addr.sin_port = htons(tcp_listen_port_);
        if (bind(to_native(tcp_listen_fd_), reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) !=
                0 ||
            listen(to_native(tcp_listen_fd_), 4) != 0) {
            std::cerr << "[TCP Init] Failed to bind port " << tcp_listen_port_ << "\n";
            close_sock(tcp_listen_fd_);
        } else {
            set_nonblocking(tcp_listen_fd_, true);
        }
    }

    std::cout << "[TCP Init] Rank " << rank_ << " / 2 on " << hostname_
              << " listening :" << tcp_listen_port_ << " -> peer " << tcp_peer_ip_ << ":"
              << tcp_peer_port_ << "\n";
    return true;
}

bool MpiManager::tcp_handshake(intptr_t fd) {
    uint8_t out[12]{};
    std::memcpy(out, "SIMTCP01", 8);
    uint32_t hash = protocol_layout_hash();
    std::memcpy(out + 8, &hash, 4);

    if (!send_exact_blocking(fd, out, sizeof(out))) {
        std::cerr << "[TCP Handshake] Failed to send handshake\n";
        return false;
    }
    uint8_t in[12]{};
    if (!recv_exact_with_timeout(fd, in, sizeof(in), 5000)) {
        std::cerr << "[TCP Handshake] Timed out waiting for peer handshake\n";
        return false;
    }
    if (std::memcmp(in, "SIMTCP01", 8) != 0) {
        std::cerr << "[TCP Handshake] Invalid protocol magic from peer\n";
        return false;
    }
    uint32_t peer_hash = 0;
    std::memcpy(&peer_hash, in + 8, 4);
    if (peer_hash != hash) {
        std::cerr << "[TCP Handshake] Protocol layout mismatch (local=" << hash
                  << ", peer=" << peer_hash << "). Rebuild both PCs from the same version.\n";
        return false;
    }
    return true;
}

void MpiManager::tcp_ensure_connected() {
    if (tcp_peer_fd_ != kInvalidSock) return;

    // Wait up to 30 seconds for peer connection during startup
    for (int attempt = 0; attempt < 150 && tcp_peer_fd_ == kInvalidSock; ++attempt) {
        if (tcp_listen_fd_ != kInvalidSock) {
            intptr_t accepted = from_native(accept(to_native(tcp_listen_fd_), nullptr, nullptr));
            if (accepted != kInvalidSock) {
                set_nonblocking(accepted, false);
                if (tcp_handshake(accepted)) {
                    tcp_peer_fd_ = accepted;
                    break;
                }
                close_sock(accepted);
            }
        }
        if (rank_ == 0 && !tcp_peer_ip_.empty()) {
            intptr_t s = from_native(socket(AF_INET, SOCK_STREAM, 0));
            if (s != kInvalidSock) {
                sockaddr_in peer_addr{};
                peer_addr.sin_family = AF_INET;
                peer_addr.sin_port = htons(tcp_peer_port_);
                if (inet_pton(AF_INET, tcp_peer_ip_.c_str(), &peer_addr.sin_addr) == 1 &&
                    connect_with_timeout(s, peer_addr, 500) && tcp_handshake(s)) {
                    tcp_peer_fd_ = s;
                    break;
                }
                close_sock(s);
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }

    if (tcp_peer_fd_ != kInvalidSock) {
        int flag = 1;
        setsockopt(to_native(tcp_peer_fd_), IPPROTO_TCP, TCP_NODELAY,
                   reinterpret_cast<const char*>(&flag), sizeof(flag));
        set_nonblocking(tcp_peer_fd_, true);
        std::cout << "[TCP Connected] Rank " << rank_ << " linked with peer (handshake OK)!\n";
    }
}

void MpiManager::tcp_flush_send_buf() {
    if (tcp_peer_fd_ == kInvalidSock || tcp_send_buf_.empty()) return;
    size_t sent = 0;
    while (sent < tcp_send_buf_.size()) {
        int chunk = static_cast<int>(std::min<size_t>(tcp_send_buf_.size() - sent, 65536));
        int n = static_cast<int>(
            send(to_native(tcp_peer_fd_),
                 reinterpret_cast<const char*>(tcp_send_buf_.data() + sent), chunk, MSG_NOSIGNAL));
        if (n > 0) {
            sent += static_cast<size_t>(n);
        } else if (n < 0 && last_err_would_block()) {
            break;
        } else {
            close_sock(tcp_peer_fd_);
            tcp_send_buf_.clear();
            return;
        }
    }
    if (sent > 0) {
        tcp_send_buf_.erase(tcp_send_buf_.begin(),
                            tcp_send_buf_.begin() + static_cast<std::ptrdiff_t>(sent));
    }
}

void MpiManager::tcp_send_frame(int32_t tag, const void* data, size_t bytes) {
    if (tcp_peer_fd_ == kInvalidSock) return;
    // Cap queued outbound bytes (~4 MB) so a stalled link cannot exhaust RAM
    constexpr size_t kMaxSendQueue = 4 * 1024 * 1024;
    if (tcp_send_buf_.size() + 8 + bytes > kMaxSendQueue) {
        tcp_flush_send_buf();
        if (tcp_peer_fd_ == kInvalidSock || tcp_send_buf_.size() + 8 + bytes > kMaxSendQueue) {
            return;
        }
    }

    uint32_t len = static_cast<uint32_t>(bytes);
    size_t old_sz = tcp_send_buf_.size();
    tcp_send_buf_.resize(old_sz + 8 + bytes);
    std::memcpy(tcp_send_buf_.data() + old_sz, &tag, 4);
    std::memcpy(tcp_send_buf_.data() + old_sz + 4, &len, 4);
    if (bytes > 0) {
        std::memcpy(tcp_send_buf_.data() + old_sz + 8, data, bytes);
    }
    tcp_flush_send_buf();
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
    if (tcp_peer_fd_ == kInvalidSock) return;

    uint8_t tmp[65536];
    while (true) {
        int n = static_cast<int>(
            recv(to_native(tcp_peer_fd_), reinterpret_cast<char*>(tmp), sizeof(tmp), 0));
        if (n > 0) {
            tcp_recv_buf_.insert(tcp_recv_buf_.end(), tmp, tmp + n);
        } else if (n == 0) {
            close_sock(tcp_peer_fd_);
            break;
        } else {
            if (!last_err_would_block()) {
                close_sock(tcp_peer_fd_);
            }
            break;
        }
    }

    size_t offset = 0;
    while (tcp_recv_buf_.size() - offset >= 8) {
        int32_t tag = 0;
        uint32_t len = 0;
        std::memcpy(&tag, tcp_recv_buf_.data() + offset, 4);
        std::memcpy(&len, tcp_recv_buf_.data() + offset + 4, 4);
        // Sanity check frame size against corrupted stream
        if (len > 4 * 1024 * 1024) {
            close_sock(tcp_peer_fd_);
            tcp_recv_buf_.clear();
            return;
        }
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
