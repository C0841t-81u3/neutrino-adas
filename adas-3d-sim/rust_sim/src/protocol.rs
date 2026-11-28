//! Packed little-endian binary automotive wire protocol with IEEE 802.3 CRC-32 integrity
//! verification, maintaining exact byte-for-byte parity with `qnx-adas-os/include/ipc/BinaryProtocol.hpp`.

use std::mem::{align_of, offset_of, size_of};

pub const BINARY_TELEMETRY_MAGIC: u32 = 0x4144_5342; // "ADSB"
pub const BINARY_ACTUATOR_MAGIC: u32 = 0x4144_5352; // "ADSR"
pub const BINARY_PROTOCOL_VERSION: u16 = 2;

pub const BINARY_MAX_OBSTACLES: usize = 32;
pub const BINARY_MAX_LIDAR_RAYS: usize = 180;
pub const BINARY_LIDAR_NO_RETURN: u16 = 0xFFFF;
pub const BINARY_STATUS_MSG_LEN: usize = 96;

pub const TELEMETRY_FRAME_SIZE: usize = 1376;
pub const ACTUATOR_FRAME_SIZE: usize = 148;

// TelemetryFrame::flags bitmask
pub const TELEM_FLAG_HAS_ROUTE: u16 = 1 << 0;
pub const TELEM_FLAG_IN_INTERSECTION: u16 = 1 << 1;
pub const TELEM_FLAG_HAS_LIDAR: u16 = 1 << 2;

// ActuatorFrame::flags bitmask
pub const ACT_FLAG_LEFT_TURN_SIGNAL: u16 = 1 << 0;
pub const ACT_FLAG_RIGHT_TURN_SIGNAL: u16 = 1 << 1;
pub const ACT_FLAG_HAZARD_LIGHTS: u16 = 1 << 2;
pub const ACT_FLAG_HORN_ACTIVE: u16 = 1 << 3;
pub const ACT_FLAG_BRAKE_LIGHTS: u16 = 1 << 4;
pub const ACT_FLAG_LEFT_BSM: u16 = 1 << 5;
pub const ACT_FLAG_RIGHT_BSM: u16 = 1 << 6;
pub const ACT_FLAG_WATCHDOG_OK: u16 = 1 << 7;
pub const ACT_FLAG_SUPERVISOR_OVERRIDE: u16 = 1 << 8;
pub const ACT_FLAG_CRC_FAULT: u16 = 1 << 9;

// ActuatorFrame::active_fault_code values
pub const FAULT_NONE: u8 = 0;
pub const FAULT_SUPERVISOR_PROC: u8 = 1;
pub const FAULT_CRC_SINGLE: u8 = 2;
pub const FAULT_CRC_CONSECUTIVE: u8 = 3;
pub const FAULT_SUPERVISOR_BOUNDS: u8 = 4;

#[repr(C, packed)]
#[derive(Debug, Clone, Copy, Default)]
pub struct BinaryObstacle {
    pub x: f32,
    pub z: f32,
    pub speed: f32,
    pub vx: f32,
    pub vz: f32,
    pub width: f32,
    pub length: f32,
    pub obs_type: u8,
}

#[repr(C, packed)]
#[derive(Clone, Copy)]
pub struct TelemetryFrame {
    pub magic: u32,
    pub version: u16,
    pub flags: u16,
    pub seq: u32,
    pub timestamp_us: u64,
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub speed: f32,
    pub heading: f32,
    pub steer_angle: f32,
    pub dt: f32,
    pub ref_x: f32,
    pub ref_z: f32,
    pub ref_heading: f32,
    pub path_curvature: f32,
    pub next_curvature: f32,
    pub dist_to_goal: f32,
    pub dist_to_next_turn: f32,
    pub current_lane: i8,
    pub target_lane: i8,
    pub turn_signal_hint: i8,
    pub pre_turn_lane_hint: i8,
    pub drive_profile: u8,
    pub obstacle_count: u8,
    pub obstacles: [BinaryObstacle; BINARY_MAX_OBSTACLES],
    pub lidar_ray_count: u16,
    pub lidar_ranges_mm: [u16; BINARY_MAX_LIDAR_RAYS],
    pub crc32: u32,
}

#[repr(C, packed)]
#[derive(Clone, Copy)]
pub struct ActuatorFrame {
    pub magic: u32,
    pub version: u16,
    pub flags: u16,
    pub ack_seq: u32,
    pub qnx_proc_us: u32,
    pub drive_mode: u8,
    pub active_fault_code: u8,
    pub drive_profile: u8,
    pub tracked_objects: u8,
    pub throttle: f32,
    pub brake: f32,
    pub steer_cmd: f32,
    pub lateral_nudge: f32,
    pub lead_distance: f32,
    pub lead_rel_speed: f32,
    pub time_to_collision: f32,
    pub status_msg: [u8; BINARY_STATUS_MSG_LEN],
    pub crc32: u32,
}

// Compile-time layout parity assertions with BinaryProtocol.hpp
const _: () = assert!(cfg!(target_endian = "little"));
const _: () = assert!(size_of::<BinaryObstacle>() == 29);
const _: () = assert!(size_of::<TelemetryFrame>() == TELEMETRY_FRAME_SIZE);
const _: () = assert!(size_of::<ActuatorFrame>() == ACTUATOR_FRAME_SIZE);
const _: () = assert!(align_of::<TelemetryFrame>() == 1);
const _: () = assert!(align_of::<ActuatorFrame>() == 1);
const _: () = assert!(offset_of!(TelemetryFrame, crc32) == 1372);
const _: () = assert!(offset_of!(ActuatorFrame, crc32) == 144);

const fn make_crc32_table() -> [u32; 256] {
    let mut table = [0u32; 256];
    let mut i = 0usize;
    while i < 256 {
        let mut c = i as u32;
        let mut b = 0;
        while b < 8 {
            c = if (c & 1) != 0 {
                0xEDB8_8320 ^ (c >> 1)
            } else {
                c >> 1
            };
            b += 1;
        }
        table[i] = c;
        i += 1;
    }
    table
}

const CRC32_IEEE_TABLE: [u32; 256] = make_crc32_table();

/// IEEE 802.3 CRC-32 (reflected polynomial 0xEDB88320).
#[inline]
pub fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &byte in data {
        let idx = ((crc ^ (byte as u32)) & 0xFF) as usize;
        crc = CRC32_IEEE_TABLE[idx] ^ (crc >> 8);
    }
    crc ^ 0xFFFF_FFFFu32
}

impl Default for TelemetryFrame {
    fn default() -> Self {
        Self {
            magic: BINARY_TELEMETRY_MAGIC,
            version: BINARY_PROTOCOL_VERSION,
            flags: 0,
            seq: 0,
            timestamp_us: 0,
            x: 0.0,
            y: 0.0,
            z: 0.0,
            speed: 0.0,
            heading: 0.0,
            steer_angle: 0.0,
            dt: 0.016,
            ref_x: 0.0,
            ref_z: 0.0,
            ref_heading: 0.0,
            path_curvature: 0.0,
            next_curvature: 0.0,
            dist_to_goal: 99999.0,
            dist_to_next_turn: 999.0,
            current_lane: 1,
            target_lane: 1,
            turn_signal_hint: 0,
            pre_turn_lane_hint: 0,
            drive_profile: 1,
            obstacle_count: 0,
            obstacles: [BinaryObstacle::default(); BINARY_MAX_OBSTACLES],
            lidar_ray_count: 0,
            lidar_ranges_mm: [BINARY_LIDAR_NO_RETURN; BINARY_MAX_LIDAR_RAYS],
            crc32: 0,
        }
    }
}

impl TelemetryFrame {
    #[inline]
    pub fn as_bytes(&self) -> &[u8; TELEMETRY_FRAME_SIZE] {
        // SAFETY: TelemetryFrame is #[repr(C, packed)] with align=1 and no padding bytes.
        unsafe { &*(self as *const Self).cast::<[u8; TELEMETRY_FRAME_SIZE]>() }
    }

    #[inline]
    pub fn as_bytes_mut(&mut self) -> &mut [u8; TELEMETRY_FRAME_SIZE] {
        // SAFETY: TelemetryFrame is #[repr(C, packed)] with align=1 and no padding bytes.
        unsafe { &mut *(self as *mut Self).cast::<[u8; TELEMETRY_FRAME_SIZE]>() }
    }

    #[inline]
    pub fn finalize_crc(&mut self) {
        self.magic = BINARY_TELEMETRY_MAGIC;
        self.version = BINARY_PROTOCOL_VERSION;
        let payload_len = offset_of!(TelemetryFrame, crc32);
        self.crc32 = crc32_ieee(&self.as_bytes()[..payload_len]);
    }

    #[inline]
    pub fn verify_crc(&self) -> bool {
        let payload_len = offset_of!(TelemetryFrame, crc32);
        let expected = crc32_ieee(&self.as_bytes()[..payload_len]);
        self.magic == BINARY_TELEMETRY_MAGIC
            && self.version == BINARY_PROTOCOL_VERSION
            && self.crc32 == expected
    }
}

impl Default for ActuatorFrame {
    fn default() -> Self {
        Self {
            magic: BINARY_ACTUATOR_MAGIC,
            version: BINARY_PROTOCOL_VERSION,
            flags: 0,
            ack_seq: 0,
            qnx_proc_us: 0,
            drive_mode: 1,
            active_fault_code: FAULT_NONE,
            drive_profile: 1,
            tracked_objects: 0,
            throttle: 0.0,
            brake: 0.0,
            steer_cmd: 0.0,
            lateral_nudge: 0.0,
            lead_distance: 999.0,
            lead_rel_speed: 0.0,
            time_to_collision: 999.0,
            status_msg: [0u8; BINARY_STATUS_MSG_LEN],
            crc32: 0,
        }
    }
}

impl ActuatorFrame {
    #[inline]
    pub fn as_bytes(&self) -> &[u8; ACTUATOR_FRAME_SIZE] {
        // SAFETY: ActuatorFrame is #[repr(C, packed)] with align=1 and no padding bytes.
        unsafe { &*(self as *const Self).cast::<[u8; ACTUATOR_FRAME_SIZE]>() }
    }

    #[inline]
    pub fn from_bytes(buf: &[u8; ACTUATOR_FRAME_SIZE]) -> Self {
        // SAFETY: ActuatorFrame is #[repr(C, packed)] Copy POD with align=1.
        unsafe { std::ptr::read_unaligned(buf.as_ptr().cast::<Self>()) }
    }

    #[inline]
    pub fn finalize_crc(&mut self) {
        self.magic = BINARY_ACTUATOR_MAGIC;
        self.version = BINARY_PROTOCOL_VERSION;
        let payload_len = offset_of!(ActuatorFrame, crc32);
        self.crc32 = crc32_ieee(&self.as_bytes()[..payload_len]);
    }

    #[inline]
    pub fn verify_crc(&self) -> bool {
        let payload_len = offset_of!(ActuatorFrame, crc32);
        let expected = crc32_ieee(&self.as_bytes()[..payload_len]);
        self.magic == BINARY_ACTUATOR_MAGIC
            && self.version == BINARY_PROTOCOL_VERSION
            && self.crc32 == expected
    }

    pub fn status_str(&self) -> String {
        let end = self
            .status_msg
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(self.status_msg.len());
        String::from_utf8_lossy(&self.status_msg[..end]).into_owned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_crc32_ieee_standard_vectors() {
        assert_eq!(crc32_ieee(b"123456789"), 0xCBF4_3926);
        assert_eq!(crc32_ieee(b"ADSB"), 0x7C3B_EB73);
        assert_eq!(crc32_ieee(b"ADSR"), 0x618C_FB17);
        assert_eq!(crc32_ieee(b""), 0x0000_0000);
    }
}
