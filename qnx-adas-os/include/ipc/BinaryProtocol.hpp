#pragma once

#include "adas/Types.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <type_traits>
#include <vector>

namespace ipc {

inline constexpr uint32_t BINARY_TELEMETRY_MAGIC = 0x41445342U; // "ADSB"
inline constexpr uint32_t BINARY_ACTUATOR_MAGIC  = 0x41445352U; // "ADSR"
inline constexpr uint16_t BINARY_PROTOCOL_VERSION = 2U;

inline constexpr uint8_t BINARY_MAX_OBSTACLES = 32U;
inline constexpr uint16_t BINARY_MAX_LIDAR_RAYS = 180U;
inline constexpr uint16_t BINARY_LIDAR_NO_RETURN = 0xFFFFU;
inline constexpr size_t BINARY_STATUS_MSG_LEN = 96U;

// TelemetryFrame::flags bitmask
enum TelemetryFlags : uint16_t {
    TELEM_FLAG_HAS_ROUTE       = (1U << 0),
    TELEM_FLAG_IN_INTERSECTION = (1U << 1),
    TELEM_FLAG_HAS_LIDAR       = (1U << 2)
};

// ActuatorFrame::flags bitmask
enum ActuatorFlags : uint16_t {
    ACT_FLAG_LEFT_TURN_SIGNAL    = (1U << 0),
    ACT_FLAG_RIGHT_TURN_SIGNAL   = (1U << 1),
    ACT_FLAG_HAZARD_LIGHTS       = (1U << 2),
    ACT_FLAG_HORN_ACTIVE         = (1U << 3),
    ACT_FLAG_BRAKE_LIGHTS        = (1U << 4),
    ACT_FLAG_LEFT_BSM            = (1U << 5),
    ACT_FLAG_RIGHT_BSM           = (1U << 6),
    ACT_FLAG_WATCHDOG_OK         = (1U << 7),
    ACT_FLAG_SUPERVISOR_OVERRIDE = (1U << 8),
    ACT_FLAG_CRC_FAULT           = (1U << 9)
};

// ActuatorFrame::active_fault_code values
enum ActiveFaultCode : uint8_t {
    FAULT_NONE              = 0U,
    FAULT_SUPERVISOR_PROC   = 1U,
    FAULT_CRC_SINGLE        = 2U,
    FAULT_CRC_CONSECUTIVE   = 3U,
    FAULT_SUPERVISOR_BOUNDS = 4U
};

#pragma pack(push, 1)

struct BinaryObstacle {
    float x;
    float z;
    float speed;
    float vx;
    float vz;
    float width;
    float length;
    uint8_t obs_type;
};

struct TelemetryFrame {
    uint32_t magic;
    uint16_t version;
    uint16_t flags;
    uint32_t seq;
    uint64_t timestamp_us;
    float x;
    float y;
    float z;
    float speed;
    float heading;
    float steer_angle;
    float dt;
    float ref_x;
    float ref_z;
    float ref_heading;
    float path_curvature;
    float next_curvature;
    float dist_to_goal;
    float dist_to_next_turn;
    int8_t current_lane;
    int8_t target_lane;
    int8_t turn_signal_hint;
    int8_t pre_turn_lane_hint;
    uint8_t drive_profile;
    uint8_t obstacle_count;
    BinaryObstacle obstacles[BINARY_MAX_OBSTACLES];
    uint16_t lidar_ray_count;
    uint16_t lidar_ranges_mm[BINARY_MAX_LIDAR_RAYS];
    uint32_t crc32;
};

struct ActuatorFrame {
    uint32_t magic;
    uint16_t version;
    uint16_t flags;
    uint32_t ack_seq;
    uint32_t qnx_proc_us;
    uint8_t drive_mode;
    uint8_t active_fault_code;
    uint8_t drive_profile;
    uint8_t tracked_objects;
    float throttle;
    float brake;
    float steer_cmd;
    float lateral_nudge;
    float lead_distance;
    float lead_rel_speed;
    float time_to_collision;
    uint8_t status_msg[BINARY_STATUS_MSG_LEN];
    uint32_t crc32;
};

#pragma pack(pop)

static_assert(sizeof(BinaryObstacle) == 29, "BinaryObstacle packed size must be 29 bytes");
static_assert(sizeof(TelemetryFrame) == 1376, "TelemetryFrame packed size must be 1376 bytes");
static_assert(sizeof(ActuatorFrame) == 148, "ActuatorFrame packed size must be 148 bytes");
static_assert(offsetof(TelemetryFrame, crc32) == 1372, "TelemetryFrame::crc32 offset must be 1372");
static_assert(offsetof(ActuatorFrame, crc32) == 144, "ActuatorFrame::crc32 offset must be 144");
static_assert(std::is_trivially_copyable<BinaryObstacle>::value, "BinaryObstacle must be POD");
static_assert(std::is_trivially_copyable<TelemetryFrame>::value, "TelemetryFrame must be POD");
static_assert(std::is_trivially_copyable<ActuatorFrame>::value, "ActuatorFrame must be POD");

#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__)
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "Target must be little-endian");
#endif

constexpr std::array<uint32_t, 256> makeCrc32Table() {
    std::array<uint32_t, 256> table{};
    for (uint32_t i = 0; i < 256U; ++i) {
        uint32_t c = i;
        for (int b = 0; b < 8; ++b) {
            c = (c & 1U) ? (0xEDB88320U ^ (c >> 1U)) : (c >> 1U);
        }
        table[i] = c;
    }
    return table;
}

inline constexpr std::array<uint32_t, 256> CRC32_IEEE_TABLE = makeCrc32Table();

inline uint32_t computeCrc32(const void* data, size_t len) {
    const auto* bytes = static_cast<const uint8_t*>(data);
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc = CRC32_IEEE_TABLE[(crc ^ bytes[i]) & 0xFFU] ^ (crc >> 8U);
    }
    return crc ^ 0xFFFFFFFFU;
}

inline bool verifyTelemetryCrc32(const TelemetryFrame& frame) {
    const uint32_t expected = computeCrc32(&frame, offsetof(TelemetryFrame, crc32));
    return frame.magic == BINARY_TELEMETRY_MAGIC &&
           frame.version == BINARY_PROTOCOL_VERSION &&
           frame.crc32 == expected;
}

inline void finalizeActuatorCrc32(ActuatorFrame& frame) {
    frame.magic = BINARY_ACTUATOR_MAGIC;
    frame.version = BINARY_PROTOCOL_VERSION;
    frame.crc32 = computeCrc32(&frame, offsetof(ActuatorFrame, crc32));
}

inline bool verifyActuatorCrc32(const ActuatorFrame& frame) {
    const uint32_t expected = computeCrc32(&frame, offsetof(ActuatorFrame, crc32));
    return frame.magic == BINARY_ACTUATOR_MAGIC &&
           frame.version == BINARY_PROTOCOL_VERSION &&
           frame.crc32 == expected;
}

inline uint32_t readU32LE(const uint8_t* ptr) {
    return static_cast<uint32_t>(ptr[0]) |
           (static_cast<uint32_t>(ptr[1]) << 8U) |
           (static_cast<uint32_t>(ptr[2]) << 16U) |
           (static_cast<uint32_t>(ptr[3]) << 24U);
}

inline void decodeTelemetryFrame(
    const TelemetryFrame& frame,
    adas::VehicleState& ego,
    std::vector<adas::Obstacle>& obstacles,
    float& dt
) {
    ego.x = frame.x;
    ego.y = frame.y;
    ego.z = frame.z;
    ego.speed = frame.speed;
    ego.heading = frame.heading;
    ego.steer_angle = frame.steer_angle;
    ego.current_lane = static_cast<int>(frame.current_lane);
    ego.target_lane = static_cast<int>(frame.target_lane);
    ego.seq = static_cast<uint64_t>(frame.seq);

    if (frame.drive_profile == 0U) {
        ego.drive_profile = adas::DriveProfile::CHILL;
    } else if (frame.drive_profile == 2U) {
        ego.drive_profile = adas::DriveProfile::HURRY;
    } else {
        ego.drive_profile = adas::DriveProfile::STANDARD;
    }

    const uint16_t fl = frame.flags;
    ego.has_route = (fl & TELEM_FLAG_HAS_ROUTE) != 0U;
    ego.in_intersection = (fl & TELEM_FLAG_IN_INTERSECTION) != 0U;
    if (ego.has_route) {
        ego.ref_x = frame.ref_x;
        ego.ref_z = frame.ref_z;
        ego.ref_heading = frame.ref_heading;
        ego.path_curvature = frame.path_curvature;
        ego.next_curvature = frame.next_curvature;
        ego.dist_to_goal = frame.dist_to_goal;
        ego.turn_signal_hint = static_cast<int>(frame.turn_signal_hint);
        ego.dist_to_next_turn = frame.dist_to_next_turn;
        ego.pre_turn_lane_hint = static_cast<int>(frame.pre_turn_lane_hint);
    } else {
        ego.ref_x = 0.0f;
        ego.ref_z = 0.0f;
        ego.ref_heading = 0.0f;
        ego.path_curvature = 0.0f;
        ego.next_curvature = 0.0f;
        ego.dist_to_goal = 99999.0f;
        ego.turn_signal_hint = 0;
        ego.dist_to_next_turn = 999.0f;
        ego.pre_turn_lane_hint = 0;
    }

    const float raw_dt = frame.dt;
    dt = (std::isfinite(raw_dt) && raw_dt > 0.001f && raw_dt < 0.1f) ? raw_dt : 0.016f;

    obstacles.clear();
    const uint8_t count = std::min(frame.obstacle_count, BINARY_MAX_OBSTACLES);
    for (uint8_t i = 0; i < count; ++i) {
        const BinaryObstacle& src = frame.obstacles[i];
        adas::Obstacle dst{};
        dst.x = src.x;
        dst.z = src.z;
        dst.speed = src.speed;
        dst.vx = src.vx;
        dst.vz = src.vz;
        dst.type = static_cast<int>(src.obs_type);
        dst.length = (src.length > 0.0f)
            ? src.length
            : ((dst.type == 1) ? 7.0f : (dst.type == 3 ? 1.0f : 4.5f));
        dst.width = (src.width > 0.0f)
            ? src.width
            : ((dst.type == 1) ? 2.4f : (dst.type == 3 ? 3.6f : 2.0f));
        obstacles.push_back(dst);
    }
}

inline void encodeActuatorFrame(
    const adas::AdasOutput& out,
    uint32_t qnx_proc_us,
    uint8_t active_fault_code,
    bool supervisor_override,
    bool crc_fault,
    ActuatorFrame& frame,
    uint8_t tracked_objects = 0U
) {
    std::memset(&frame, 0, sizeof(frame));
    frame.magic = BINARY_ACTUATOR_MAGIC;
    frame.version = BINARY_PROTOCOL_VERSION;

    uint16_t flags = 0U;
    if (out.left_turn_signal)        flags |= ACT_FLAG_LEFT_TURN_SIGNAL;
    if (out.right_turn_signal)       flags |= ACT_FLAG_RIGHT_TURN_SIGNAL;
    if (out.hazard_lights)           flags |= ACT_FLAG_HAZARD_LIGHTS;
    if (out.horn_active)             flags |= ACT_FLAG_HORN_ACTIVE;
    if (out.brake_lights)            flags |= ACT_FLAG_BRAKE_LIGHTS;
    if (out.left_mirror_blind_spot)  flags |= ACT_FLAG_LEFT_BSM;
    if (out.right_mirror_blind_spot) flags |= ACT_FLAG_RIGHT_BSM;
    if (out.watchdog_ok)             flags |= ACT_FLAG_WATCHDOG_OK;
    if (supervisor_override)         flags |= ACT_FLAG_SUPERVISOR_OVERRIDE;
    if (crc_fault)                   flags |= ACT_FLAG_CRC_FAULT;
    frame.flags = flags;

    frame.ack_seq = static_cast<uint32_t>(out.ack_seq);
    frame.qnx_proc_us = qnx_proc_us;
    frame.drive_mode = static_cast<uint8_t>(out.drive_mode);
    frame.active_fault_code = active_fault_code;
    frame.drive_profile = static_cast<uint8_t>(out.drive_profile);
    frame.tracked_objects = tracked_objects;

    frame.throttle = out.throttle;
    frame.brake = out.brake;
    frame.steer_cmd = out.steer_cmd;
    frame.lateral_nudge = out.lateral_nudge;
    frame.lead_distance = out.lead_distance;
    frame.lead_rel_speed = out.lead_rel_speed;
    frame.time_to_collision = out.time_to_collision;

    if (!out.status_message.empty()) {
        std::snprintf(reinterpret_cast<char*>(frame.status_msg),
                      BINARY_STATUS_MSG_LEN, "%s", out.status_message.c_str());
    }

    finalizeActuatorCrc32(frame);
}

} // namespace ipc
