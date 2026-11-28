#pragma once

#include "adas/Types.hpp"
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <type_traits>

#ifdef __QNXNTO__
#include <sys/neutrino.h>
#endif

namespace ipc {

inline constexpr const char* IPC_NAME_SAFETY = "adas/safety";
inline constexpr const char* IPC_NAME_PERCEPTION = "adas/perception";
inline constexpr const char* IPC_NAME_CONTROL = "adas/control";

inline constexpr uint32_t MAX_IPC_OBSTACLES = 48;
inline constexpr uint32_t MAX_IPC_LIDAR_RAYS = 180;
inline constexpr uint32_t MAX_STATUS_MSG_LEN = 192;

// Message type headers (strictly above QNX _IO_MAX = 0x01FF)
enum IpcMsgType : uint16_t {
    MSG_PERCEPTION_REQ = 0x4001,
    MSG_CONTROL_REQ    = 0x4002,
    MSG_SAFETY_VET_REQ = 0x4003,
    MSG_HEARTBEAT      = 0x4004
};

#ifdef __QNXNTO__
enum IpcPulseCode : int8_t {
    PULSE_WATCHDOG_TICK = _PULSE_CODE_MINAVAIL + 1,
    PULSE_CHILD_EXIT    = _PULSE_CODE_MINAVAIL + 2,
    PULSE_SHUTDOWN      = _PULSE_CODE_MINAVAIL + 3
};
#endif

enum class IpcProcessId : uint32_t {
    SUPERVISOR = 0,
    PERCEPTION = 1,
    CONTROL    = 2,
    GATEWAY    = 3
};

inline const char* processIdToName(IpcProcessId id) {
    switch (id) {
        case IpcProcessId::SUPERVISOR: return "adas_safety_supervisor";
        case IpcProcessId::PERCEPTION: return "adas_perception";
        case IpcProcessId::CONTROL:    return "adas_control";
        case IpcProcessId::GATEWAY:    return "adas_gateway";
        default:                       return "unknown";
    }
}

// Matches initial header layout of QNX struct _pulse (_Uint16t type, _Uint16t subtype)
struct IpcMsgHeader {
    uint16_t type;
    uint16_t subtype;
};

struct IpcVehicleState {
    float x;
    float y;
    float z;
    float speed;
    float heading;
    float steer_angle;
    int32_t current_lane;
    int32_t target_lane;
    uint64_t seq;
    uint8_t has_route;
    uint8_t in_intersection;
    uint8_t drive_profile;
    uint8_t reserved0;
    float ref_x;
    float ref_z;
    float ref_heading;
    float path_curvature;
    float next_curvature;
    float dist_to_goal;
    int32_t turn_signal_hint;
    int32_t pre_turn_lane_hint;
    float dist_to_next_turn;
    uint32_t reserved1;
};

struct IpcObstacle {
    float x;
    float z;
    float speed;
    float vx;
    float vz;
    float heading;
    float width;
    float length;
    int32_t id;
    int32_t type;
};

struct IpcPerceptionResult {
    float lead_distance;
    float lead_rel_speed;
    float lead_lat;
    float time_to_collision;
    uint8_t pedestrian_ahead;
    uint8_t is_lead_stop_line;
    uint8_t left_bsm;
    uint8_t right_bsm;
    int32_t lead_type;
    uint32_t obstacle_count;
    uint64_t ack_seq;
    uint8_t valid;
    uint8_t tracked_object_count;
    uint8_t reserved[6];
};

struct IpcAdasOutput {
    float throttle;
    float brake;
    float steer_cmd;
    uint8_t left_turn_signal;
    uint8_t right_turn_signal;
    uint8_t hazard_lights;
    uint8_t horn_active;
    uint8_t brake_lights;
    uint8_t left_mirror_blind_spot;
    uint8_t right_mirror_blind_spot;
    uint8_t watchdog_ok;
    int32_t drive_mode;
    int32_t drive_profile;
    float lateral_nudge;
    float lead_distance;
    float lead_rel_speed;
    float time_to_collision;
    uint64_t ack_seq;
    char status_message[MAX_STATUS_MSG_LEN];
};

struct PerceptionRequestMsg {
    IpcMsgHeader hdr;
    float dt;
    uint8_t reset_tracker;
    uint8_t has_lidar;
    uint16_t lidar_ray_count;
    uint32_t obstacle_count;
    IpcVehicleState ego;
    IpcObstacle obstacles[MAX_IPC_OBSTACLES];
    uint16_t lidar_ranges_mm[MAX_IPC_LIDAR_RAYS];
};

struct PerceptionReplyMsg {
    IpcMsgHeader hdr;
    uint32_t tracked_obstacle_count;
    IpcPerceptionResult result;
    IpcObstacle tracked_obstacles[MAX_IPC_OBSTACLES];
};

struct ControlRequestMsg {
    IpcMsgHeader hdr;
    float dt;
    uint32_t reset_controller;
    uint32_t obstacle_count;
    IpcVehicleState ego;
    IpcPerceptionResult perception;
    IpcObstacle obstacles[MAX_IPC_OBSTACLES];
};

struct ControlReplyMsg {
    IpcMsgHeader hdr;
    uint8_t valid;
    uint8_t reserved[3];
    IpcAdasOutput output;
};

struct SafetyVetRequestMsg {
    IpcMsgHeader hdr;
    uint8_t perception_ok;
    uint8_t control_ok;
    uint8_t reserved[2];
    IpcVehicleState ego;
    IpcPerceptionResult perception;
    IpcAdasOutput proposed;
};

struct SafetyVetReplyMsg {
    IpcMsgHeader hdr;
    uint8_t safe_fail_stop_active;
    uint8_t clamped;
    uint8_t supervisor_healthy;
    uint8_t reserved;
    IpcAdasOutput vetted;
};

struct HeartbeatMsg {
    IpcMsgHeader hdr;
    uint32_t process_id;
    int32_t pid;
    uint32_t reserved;
    uint64_t cycle_count;
    uint64_t timestamp_ns;
};

struct HeartbeatReplyMsg {
    IpcMsgHeader hdr;
    uint8_t ack;
    uint8_t shutdown_requested;
    uint8_t reserved[2];
};

static_assert(std::is_trivially_copyable<IpcMsgHeader>::value, "IpcMsgHeader must be POD");
static_assert(std::is_trivially_copyable<IpcVehicleState>::value, "IpcVehicleState must be POD");
static_assert(std::is_trivially_copyable<IpcObstacle>::value, "IpcObstacle must be POD");
static_assert(std::is_trivially_copyable<IpcPerceptionResult>::value, "IpcPerceptionResult must be POD");
static_assert(std::is_trivially_copyable<IpcAdasOutput>::value, "IpcAdasOutput must be POD");
static_assert(std::is_trivially_copyable<PerceptionRequestMsg>::value, "PerceptionRequestMsg must be POD");
static_assert(std::is_trivially_copyable<PerceptionReplyMsg>::value, "PerceptionReplyMsg must be POD");
static_assert(std::is_trivially_copyable<ControlRequestMsg>::value, "ControlRequestMsg must be POD");
static_assert(std::is_trivially_copyable<ControlReplyMsg>::value, "ControlReplyMsg must be POD");
static_assert(std::is_trivially_copyable<SafetyVetRequestMsg>::value, "SafetyVetRequestMsg must be POD");
static_assert(std::is_trivially_copyable<SafetyVetReplyMsg>::value, "SafetyVetReplyMsg must be POD");
static_assert(std::is_trivially_copyable<HeartbeatMsg>::value, "HeartbeatMsg must be POD");
static_assert(std::is_trivially_copyable<HeartbeatReplyMsg>::value, "HeartbeatReplyMsg must be POD");

#ifdef __QNXNTO__
static_assert(sizeof(IpcMsgHeader) == sizeof(uint16_t) * 2, "IpcMsgHeader must match _pulse type/subtype");
static_assert(offsetof(struct _pulse, type) == offsetof(IpcMsgHeader, type), "Header type alignment mismatch");
static_assert(offsetof(struct _pulse, subtype) == offsetof(IpcMsgHeader, subtype), "Header subtype alignment mismatch");
#endif

// Zero-allocation POD <-> domain conversion helpers

inline void toIpcVehicleState(const adas::VehicleState& src, IpcVehicleState& dst) {
    dst.x = src.x;
    dst.y = src.y;
    dst.z = src.z;
    dst.speed = src.speed;
    dst.heading = src.heading;
    dst.steer_angle = src.steer_angle;
    dst.current_lane = src.current_lane;
    dst.target_lane = src.target_lane;
    dst.seq = src.seq;
    dst.has_route = src.has_route ? 1 : 0;
    dst.in_intersection = src.in_intersection ? 1 : 0;
    dst.drive_profile = static_cast<uint8_t>(src.drive_profile);
    dst.reserved0 = 0;
    dst.ref_x = src.ref_x;
    dst.ref_z = src.ref_z;
    dst.ref_heading = src.ref_heading;
    dst.path_curvature = src.path_curvature;
    dst.next_curvature = src.next_curvature;
    dst.dist_to_goal = src.dist_to_goal;
    dst.turn_signal_hint = src.turn_signal_hint;
    dst.pre_turn_lane_hint = src.pre_turn_lane_hint;
    dst.dist_to_next_turn = src.dist_to_next_turn;
    dst.reserved1 = 0;
}

inline void fromIpcVehicleState(const IpcVehicleState& src, adas::VehicleState& dst) {
    dst.x = src.x;
    dst.y = src.y;
    dst.z = src.z;
    dst.speed = src.speed;
    dst.heading = src.heading;
    dst.steer_angle = src.steer_angle;
    dst.current_lane = src.current_lane;
    dst.target_lane = src.target_lane;
    dst.seq = src.seq;
    dst.has_route = (src.has_route != 0);
    dst.in_intersection = (src.in_intersection != 0);
    if (src.drive_profile == 0) {
        dst.drive_profile = adas::DriveProfile::CHILL;
    } else if (src.drive_profile == 2) {
        dst.drive_profile = adas::DriveProfile::HURRY;
    } else {
        dst.drive_profile = adas::DriveProfile::STANDARD;
    }
    dst.ref_x = src.ref_x;
    dst.ref_z = src.ref_z;
    dst.ref_heading = src.ref_heading;
    dst.path_curvature = src.path_curvature;
    dst.next_curvature = src.next_curvature;
    dst.dist_to_goal = src.dist_to_goal;
    dst.turn_signal_hint = src.turn_signal_hint;
    dst.pre_turn_lane_hint = src.pre_turn_lane_hint;
    dst.dist_to_next_turn = src.dist_to_next_turn;
}

inline void toIpcObstacle(const adas::Obstacle& src, IpcObstacle& dst) {
    dst.x = src.x;
    dst.z = src.z;
    dst.speed = src.speed;
    dst.vx = src.vx;
    dst.vz = src.vz;
    dst.heading = src.heading;
    dst.width = src.width;
    dst.length = src.length;
    dst.id = src.id;
    dst.type = src.type;
}

inline void fromIpcObstacle(const IpcObstacle& src, adas::Obstacle& dst) {
    dst.x = src.x;
    dst.z = src.z;
    dst.speed = src.speed;
    dst.vx = src.vx;
    dst.vz = src.vz;
    dst.heading = src.heading;
    dst.width = src.width;
    dst.length = src.length;
    dst.id = src.id;
    dst.type = src.type;
}

inline void toIpcAdasOutput(const adas::AdasOutput& src, IpcAdasOutput& dst) {
    dst.throttle = src.throttle;
    dst.brake = src.brake;
    dst.steer_cmd = src.steer_cmd;
    dst.left_turn_signal = src.left_turn_signal ? 1 : 0;
    dst.right_turn_signal = src.right_turn_signal ? 1 : 0;
    dst.hazard_lights = src.hazard_lights ? 1 : 0;
    dst.horn_active = src.horn_active ? 1 : 0;
    dst.brake_lights = src.brake_lights ? 1 : 0;
    dst.left_mirror_blind_spot = src.left_mirror_blind_spot ? 1 : 0;
    dst.right_mirror_blind_spot = src.right_mirror_blind_spot ? 1 : 0;
    dst.watchdog_ok = src.watchdog_ok ? 1 : 0;
    dst.drive_mode = static_cast<int32_t>(src.drive_mode);
    dst.drive_profile = static_cast<int32_t>(src.drive_profile);
    dst.lateral_nudge = src.lateral_nudge;
    dst.lead_distance = src.lead_distance;
    dst.lead_rel_speed = src.lead_rel_speed;
    dst.time_to_collision = src.time_to_collision;
    dst.ack_seq = src.ack_seq;
    std::snprintf(dst.status_message, sizeof(dst.status_message), "%s", src.status_message.c_str());
}

inline void fromIpcAdasOutput(const IpcAdasOutput& src, adas::AdasOutput& dst) {
    dst.throttle = src.throttle;
    dst.brake = src.brake;
    dst.steer_cmd = src.steer_cmd;
    dst.left_turn_signal = (src.left_turn_signal != 0);
    dst.right_turn_signal = (src.right_turn_signal != 0);
    dst.hazard_lights = (src.hazard_lights != 0);
    dst.horn_active = (src.horn_active != 0);
    dst.brake_lights = (src.brake_lights != 0);
    dst.left_mirror_blind_spot = (src.left_mirror_blind_spot != 0);
    dst.right_mirror_blind_spot = (src.right_mirror_blind_spot != 0);
    dst.watchdog_ok = (src.watchdog_ok != 0);
    dst.drive_mode = static_cast<adas::DriveMode>(src.drive_mode);
    dst.drive_profile = static_cast<adas::DriveProfile>(src.drive_profile);
    dst.lateral_nudge = src.lateral_nudge;
    dst.lead_distance = src.lead_distance;
    dst.lead_rel_speed = src.lead_rel_speed;
    dst.time_to_collision = src.time_to_collision;
    dst.ack_seq = src.ack_seq;
    dst.status_message.assign(src.status_message, strnlen(src.status_message, sizeof(src.status_message)));
}

inline void setSafeFailStopOutput(IpcAdasOutput& out, uint64_t ack_seq, int32_t drive_profile, const char* msg) {
    std::memset(&out, 0, sizeof(out));
    out.throttle = 0.0f;
    out.brake = 1.0f;
    out.steer_cmd = 0.0f;
    out.hazard_lights = 1;
    out.horn_active = 1;
    out.brake_lights = 1;
    out.watchdog_ok = 0;
    out.drive_mode = static_cast<int32_t>(adas::DriveMode::AEB_EMERGENCY);
    out.drive_profile = drive_profile;
    out.lead_distance = 999.0f;
    out.time_to_collision = 999.0f;
    out.ack_seq = ack_seq;
    std::snprintf(out.status_message, sizeof(out.status_message), "%s", msg ? msg : "QNX SUPERVISOR: Safe Stop");
}

} // namespace ipc
