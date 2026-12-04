#pragma once

#include "core/types.hpp"
#include <type_traits>

namespace sim {

// MPI message tags for communication multiplexing
enum MpiMessageTag : int32_t {
    TAG_HEARTBEAT = 10,
    TAG_MIGRATION_REQ = 20,
    TAG_MIGRATION_ACK = 21,
    TAG_SENSOR_OBSERVATION = 30,
    TAG_COMBAT_EVENT = 35,
    TAG_TASK_ANNOUNCE = 40,
    TAG_TASK_BID = 41,
    TAG_TASK_CLAIM = 42,
    TAG_CHECKPOINT_SYNC = 50
};

// Packed migration message structure
struct MigrationPayload {
    DroneState drone_state;
};

// Migration Acknowledgement structure
struct MigrationAckPayload {
    int32_t drone_id{0};
    int32_t source_rank{0};
    int32_t target_rank{0};
    uint32_t seq_num{0};
    bool accepted{true};
};

// Heartbeat message payload
struct HeartbeatPayload {
    int32_t sender_rank{0};
    uint32_t step{0};
    int32_t active_drone_count{0};
    double timestamp_ms{0.0};
};

// Cross-node combat hit synchronization payload
struct CombatEventPayload {
    int32_t target_id{0};
    int32_t attacker_drone_id{0};
    int32_t source_rank{0};
    uint32_t step{0};
    float damage{50.0f};
    bool hit{true};
};

// Task Auction announcement
struct TaskAuctionPayload {
    int32_t task_id{0};
    TaskType type{TaskType::RECONNAISSANCE};
    Vector3 location;
    int32_t target_id{-1};
    int32_t priority{1};
    int32_t announcing_rank{0};
    int32_t remote_deficit{1};
};

// Task Auction bid response
struct TaskBidPayload {
    int32_t task_id{0};
    int32_t target_id{-1};
    int32_t candidate_drone_id{-1};
    int32_t bidder_rank{0};
    int32_t announcing_rank{0};
    float utility{0.0f};
};

// Task Claim confirmation
struct TaskClaimPayload {
    int32_t task_id{0};
    int32_t target_id{-1};
    int32_t winning_drone_id{0};
    int32_t winning_rank{0};
    float winning_bid{0.0f};
    Vector3 location;
};

// Asynchronous state checkpoint & replication payload (TAG_CHECKPOINT_SYNC)
constexpr int32_t MAX_CHECKPOINT_TARGETS = 16;
constexpr int32_t MAX_CHECKPOINT_BORDER_DRONES = 16;

struct CheckpointSyncPayload {
    int32_t sender_rank{0};
    uint32_t step{0};
    int32_t active_drone_count{0};
    int32_t target_count{0};
    TargetEntity targets[MAX_CHECKPOINT_TARGETS]{};
    int32_t border_drone_count{0};
    DroneState border_drones[MAX_CHECKPOINT_BORDER_DRONES]{};
};

static_assert(std::is_trivially_copyable_v<CheckpointSyncPayload>,
              "CheckpointSyncPayload must be trivially copyable for MPI");

static_assert(std::is_trivially_copyable_v<MigrationPayload>,
              "MigrationPayload must be trivially copyable for MPI");
static_assert(std::is_trivially_copyable_v<MigrationAckPayload>,
              "MigrationAckPayload must be trivially copyable for MPI");
static_assert(std::is_trivially_copyable_v<HeartbeatPayload>,
              "HeartbeatPayload must be trivially copyable for MPI");
static_assert(std::is_trivially_copyable_v<CombatEventPayload>,
              "CombatEventPayload must be trivially copyable for MPI");
static_assert(std::is_trivially_copyable_v<TaskAuctionPayload>,
              "TaskAuctionPayload must be trivially copyable for MPI");
static_assert(std::is_trivially_copyable_v<TaskBidPayload>,
              "TaskBidPayload must be trivially copyable for MPI");
static_assert(std::is_trivially_copyable_v<TaskClaimPayload>,
              "TaskClaimPayload must be trivially copyable for MPI");

// Cross-OS (macOS AppleClang ARM64 <-> Windows MSVC x64) ABI layout checks
static_assert(sizeof(DroneState) == 76, "DroneState wire size mismatch");
static_assert(sizeof(TargetEntity) == 32, "TargetEntity wire size mismatch");
static_assert(sizeof(SensorObservation) == 36, "SensorObservation wire size mismatch");
static_assert(sizeof(MigrationAckPayload) == 20, "MigrationAckPayload wire size mismatch");
static_assert(sizeof(HeartbeatPayload) == 24, "HeartbeatPayload wire size mismatch");
static_assert(sizeof(CombatEventPayload) == 24, "CombatEventPayload wire size mismatch");
static_assert(sizeof(TaskAuctionPayload) == 36, "TaskAuctionPayload wire size mismatch");
static_assert(sizeof(TaskBidPayload) == 24, "TaskBidPayload wire size mismatch");
static_assert(sizeof(TaskClaimPayload) == 32, "TaskClaimPayload wire size mismatch");
static_assert(sizeof(CheckpointSyncPayload) == 1748, "CheckpointSyncPayload wire size mismatch");

// Compact fingerprint exchanged during TCP handshake to catch build/ABI mismatches immediately
constexpr uint32_t protocol_layout_hash() {
    uint32_t h = 2166136261u;
    const uint32_t sizes[] = {
        static_cast<uint32_t>(sizeof(DroneState)),
        static_cast<uint32_t>(sizeof(TargetEntity)),
        static_cast<uint32_t>(sizeof(SensorObservation)),
        static_cast<uint32_t>(sizeof(MigrationAckPayload)),
        static_cast<uint32_t>(sizeof(HeartbeatPayload)),
        static_cast<uint32_t>(sizeof(CombatEventPayload)),
        static_cast<uint32_t>(sizeof(TaskAuctionPayload)),
        static_cast<uint32_t>(sizeof(TaskBidPayload)),
        static_cast<uint32_t>(sizeof(TaskClaimPayload)),
        static_cast<uint32_t>(sizeof(CheckpointSyncPayload)),
    };
    for (uint32_t v : sizes) {
        h = (h ^ v) * 16777619u;
    }
    return h;
}

}  // namespace sim
