//! Persistent TCP_NODELAY QNX 8.0 Safety Kernel client using packed binary framing (`ADSB`/`ADSR`)
//! with IEEE 802.3 CRC-32 integrity verification, p50/p95 RTT measurement, and 450 ms Watchdog Fail-Stop.

use crate::protocol::{
    ActuatorFrame, BinaryObstacle, TelemetryFrame, ACTUATOR_FRAME_SIZE, ACT_FLAG_BRAKE_LIGHTS,
    ACT_FLAG_CRC_FAULT, ACT_FLAG_HAZARD_LIGHTS, ACT_FLAG_HORN_ACTIVE, ACT_FLAG_LEFT_BSM,
    ACT_FLAG_LEFT_TURN_SIGNAL, ACT_FLAG_RIGHT_BSM, ACT_FLAG_RIGHT_TURN_SIGNAL,
    ACT_FLAG_SUPERVISOR_OVERRIDE, ACT_FLAG_WATCHDOG_OK, BINARY_ACTUATOR_MAGIC,
    BINARY_LIDAR_NO_RETURN, BINARY_MAX_LIDAR_RAYS, BINARY_MAX_OBSTACLES,
    TELEM_FLAG_HAS_LIDAR, TELEM_FLAG_HAS_ROUTE, TELEM_FLAG_IN_INTERSECTION,
};
use serde::Deserialize;
use std::collections::VecDeque;
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream, ToSocketAddrs};
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Deserialize)]
pub struct AdasOutput {
    #[serde(default)]
    pub throttle: f32,
    #[serde(default)]
    pub brake: f32,
    #[serde(default)]
    pub steer_cmd: f32,
    #[serde(default)]
    pub left_turn_signal: bool,
    #[serde(default)]
    pub right_turn_signal: bool,
    #[serde(default)]
    pub hazard_lights: bool,
    #[serde(default)]
    pub horn_active: bool,
    #[serde(default)]
    pub brake_lights: bool,
    #[serde(default)]
    pub left_mirror_blind_spot: bool,
    #[serde(default)]
    pub right_mirror_blind_spot: bool,
    #[serde(default = "default_mode")]
    pub drive_mode: i32,
    #[serde(default = "default_profile")]
    pub drive_profile: i32,
    #[serde(default)]
    pub lateral_nudge: f32,
    #[serde(default = "default_lead")]
    pub lead_distance: f32,
    #[serde(default)]
    pub lead_rel_speed: f32,
    #[serde(default = "default_lead")]
    pub time_to_collision: f32,
    #[serde(default)]
    pub ack_seq: u64,
    #[serde(default = "default_true")]
    pub watchdog_ok: bool,
    #[serde(default)]
    pub status_message: String,
    #[serde(skip)]
    pub rtt_us: f64,
    #[serde(skip)]
    pub qnx_proc_us: u32,
    #[serde(skip)]
    pub active_fault_code: u8,
    #[serde(skip)]
    pub supervisor_override: bool,
    #[serde(skip)]
    pub crc_fault: bool,
    #[serde(skip)]
    pub tracked_objects: u8,
}

fn default_mode() -> i32 {
    1
}
fn default_profile() -> i32 {
    1
}
fn default_lead() -> f32 {
    999.0
}
fn default_true() -> bool {
    true
}

impl Default for AdasOutput {
    fn default() -> Self {
        Self {
            throttle: 0.0,
            brake: 0.0,
            steer_cmd: 0.0,
            left_turn_signal: false,
            right_turn_signal: false,
            hazard_lights: false,
            horn_active: false,
            brake_lights: false,
            left_mirror_blind_spot: false,
            right_mirror_blind_spot: false,
            drive_mode: 1,
            drive_profile: 1,
            lateral_nudge: 0.0,
            lead_distance: 999.0,
            lead_rel_speed: 0.0,
            time_to_collision: 999.0,
            ack_seq: 0,
            watchdog_ok: true,
            status_message: "INITIALIZING".to_string(),
            rtt_us: 0.0,
            qnx_proc_us: 0,
            active_fault_code: 0,
            supervisor_override: false,
            crc_fault: false,
            tracked_objects: 0,
        }
    }
}

impl AdasOutput {
    pub fn mode_name(&self) -> &'static str {
        match self.drive_mode {
            0 => "MANUAL",
            1 => "CRUISING",
            2 => "ACC_FOLLOWING",
            3 => "LANE_CHANGING",
            4 => "TURNING_INTERSECTION",
            5 => "AEB_EMERGENCY",
            6 => "STOPPED",
            _ => "UNKNOWN",
        }
    }

    pub fn fail_stop(reason: &str, ack_seq: u64, rtt_us: f64) -> Self {
        Self {
            throttle: 0.0,
            brake: 1.0,
            steer_cmd: 0.0,
            left_turn_signal: false,
            right_turn_signal: false,
            hazard_lights: true,
            horn_active: true,
            brake_lights: true,
            left_mirror_blind_spot: false,
            right_mirror_blind_spot: false,
            drive_mode: 5,
            drive_profile: 1,
            lateral_nudge: 0.0,
            lead_distance: 999.0,
            lead_rel_speed: 0.0,
            time_to_collision: 999.0,
            ack_seq,
            watchdog_ok: false,
            status_message: reason.to_string(),
            rtt_us,
            qnx_proc_us: 0,
            active_fault_code: 1,
            supervisor_override: true,
            crc_fault: false,
            tracked_objects: 0,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct TelemetryObstacle {
    pub x: f32,
    pub z: f32,
    pub speed: f32,
    pub vx: f32,
    pub vz: f32,
    pub obs_type: i32, // 0=car, 1=truck, 2=ped, 3=stop_line
}

#[derive(Debug, Clone)]
pub struct TelemetryPacket<'a> {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub speed: f32,
    pub heading: f32,
    pub steer_angle: f32,
    pub current_lane: i32,
    pub target_lane: i32,
    pub has_route: i32,
    pub ref_x: f32,
    pub ref_z: f32,
    pub ref_heading: f32,
    pub path_curvature: f32,
    pub next_curvature: f32,
    pub dist_to_goal: f32,
    pub turn_signal_hint: i32,
    pub dist_to_next_turn: f32,
    pub pre_turn_lane_hint: i32,
    pub in_intersection: i32,
    pub dt: f32,
    pub seq: u64,
    pub drive_profile: i32,
    pub obs: &'a [TelemetryObstacle],
    pub has_lidar: bool,
    pub lidar_ranges_mm: Option<&'a [u16; BINARY_MAX_LIDAR_RAYS]>,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct RttStats {
    pub samples: usize,
    pub p50_us: f64,
    pub p95_us: f64,
    pub max_us: f64,
}

pub struct QnxTcpClient {
    host: String,
    port: u16,
    watchdog_timeout: Duration,
    stream: Option<TcpStream>,
    tx_frame: TelemetryFrame,
    rx_frame_buf: [u8; ACTUATOR_FRAME_SIZE],
    rtt_samples_us: VecDeque<f64>,
    last_connect_attempt: Option<Instant>,
    session_start: Instant,
    pub connected: bool,
    pub crc_errors: u64,
    pub gateway_crc_errors: u64,
    pub last_qnx_proc_us: u32,
}

impl QnxTcpClient {
    pub fn new(host: impl Into<String>, port: u16, watchdog_timeout_ms: u64) -> Self {
        Self {
            host: host.into(),
            port,
            watchdog_timeout: Duration::from_millis(watchdog_timeout_ms.max(20)),
            stream: None,
            tx_frame: TelemetryFrame::default(),
            rx_frame_buf: [0u8; ACTUATOR_FRAME_SIZE],
            rtt_samples_us: VecDeque::with_capacity(2048),
            last_connect_attempt: None,
            session_start: Instant::now(),
            connected: false,
            crc_errors: 0,
            gateway_crc_errors: 0,
            last_qnx_proc_us: 0,
        }
    }

    pub fn connect(&mut self) -> bool {
        self.disconnect();
        self.last_connect_attempt = Some(Instant::now());

        let addr_str = format!("{}:{}", self.host, self.port);
        let addr: SocketAddr = match addr_str.to_socket_addrs().ok().and_then(|mut it| it.next()) {
            Some(a) => a,
            None => return false,
        };

        let stream = match TcpStream::connect_timeout(&addr, Duration::from_millis(350)) {
            Ok(s) => s,
            Err(_) => return false,
        };

        let _ = stream.set_nodelay(true);
        let _ = stream.set_read_timeout(Some(self.watchdog_timeout));
        let _ = stream.set_write_timeout(Some(self.watchdog_timeout));

        self.stream = Some(stream);
        self.connected = true;
        true
    }

    pub fn disconnect(&mut self) {
        self.stream = None;
        self.connected = false;
    }

    pub fn build_telemetry_frame(&mut self, pkt: &TelemetryPacket<'_>) -> &TelemetryFrame {
        let mut flags = 0u16;
        if pkt.has_route != 0 {
            flags |= TELEM_FLAG_HAS_ROUTE;
        }
        if pkt.in_intersection != 0 {
            flags |= TELEM_FLAG_IN_INTERSECTION;
        }
        if pkt.has_lidar && pkt.lidar_ranges_mm.is_some() {
            flags |= TELEM_FLAG_HAS_LIDAR;
        }

        let obs_count = pkt.obs.len().min(BINARY_MAX_OBSTACLES);
        self.tx_frame.flags = flags;
        self.tx_frame.seq = pkt.seq as u32;
        self.tx_frame.timestamp_us = self.session_start.elapsed().as_micros() as u64;
        self.tx_frame.x = pkt.x;
        self.tx_frame.y = pkt.y;
        self.tx_frame.z = pkt.z;
        self.tx_frame.speed = pkt.speed;
        self.tx_frame.heading = pkt.heading;
        self.tx_frame.steer_angle = pkt.steer_angle;
        self.tx_frame.dt = pkt.dt.clamp(0.002, 0.095);
        self.tx_frame.ref_x = pkt.ref_x;
        self.tx_frame.ref_z = pkt.ref_z;
        self.tx_frame.ref_heading = pkt.ref_heading;
        self.tx_frame.path_curvature = pkt.path_curvature;
        self.tx_frame.next_curvature = pkt.next_curvature;
        self.tx_frame.dist_to_goal = pkt.dist_to_goal;
        self.tx_frame.dist_to_next_turn = pkt.dist_to_next_turn;
        self.tx_frame.current_lane = pkt.current_lane.clamp(-128, 127) as i8;
        self.tx_frame.target_lane = pkt.target_lane.clamp(-128, 127) as i8;
        self.tx_frame.turn_signal_hint = pkt.turn_signal_hint.clamp(-128, 127) as i8;
        self.tx_frame.pre_turn_lane_hint = pkt.pre_turn_lane_hint.clamp(-128, 127) as i8;
        self.tx_frame.drive_profile = pkt.drive_profile.clamp(0, 2) as u8;
        self.tx_frame.obstacle_count = obs_count as u8;

        for i in 0..obs_count {
            let o = &pkt.obs[i];
            let (width, length) = match o.obs_type {
                1 => (2.4, 7.0),
                3 => (3.6, 1.0),
                _ => (2.0, 4.5),
            };
            self.tx_frame.obstacles[i] = BinaryObstacle {
                x: o.x,
                z: o.z,
                speed: o.speed,
                vx: o.vx,
                vz: o.vz,
                width,
                length,
                obs_type: o.obs_type.clamp(0, 255) as u8,
            };
        }
        for i in obs_count..BINARY_MAX_OBSTACLES {
            self.tx_frame.obstacles[i] = BinaryObstacle::default();
        }

        if pkt.has_lidar {
            if let Some(ranges) = pkt.lidar_ranges_mm {
                self.tx_frame.lidar_ray_count = BINARY_MAX_LIDAR_RAYS as u16;
                self.tx_frame.lidar_ranges_mm = *ranges;
            } else {
                self.tx_frame.lidar_ray_count = 0;
                self.tx_frame.lidar_ranges_mm = [BINARY_LIDAR_NO_RETURN; BINARY_MAX_LIDAR_RAYS];
            }
        } else {
            self.tx_frame.lidar_ray_count = 0;
            self.tx_frame.lidar_ranges_mm = [BINARY_LIDAR_NO_RETURN; BINARY_MAX_LIDAR_RAYS];
        }
        self.tx_frame.finalize_crc();
        &self.tx_frame
    }

    pub fn decode_actuator_bytes(
        &mut self,
        bytes: &[u8; ACTUATOR_FRAME_SIZE],
        seq: u64,
        elapsed_us: f64,
    ) -> AdasOutput {
        let frame = ActuatorFrame::from_bytes(bytes);
        if !frame.verify_crc() {
            self.crc_errors += 1;
            let magic = frame.magic;
            if magic != BINARY_ACTUATOR_MAGIC {
                self.disconnect();
            }
            let mut out = AdasOutput::fail_stop(
                "CRC-32 FAULT: Corrupted QNX ActuatorFrame",
                seq,
                elapsed_us,
            );
            out.crc_fault = true;
            return out;
        }

        let flags = frame.flags;
        let crc_fault = (flags & ACT_FLAG_CRC_FAULT) != 0;
        if crc_fault {
            self.gateway_crc_errors += 1;
        }
        self.last_qnx_proc_us = frame.qnx_proc_us;

        if self.rtt_samples_us.len() >= 2000 {
            self.rtt_samples_us.pop_front();
        }
        self.rtt_samples_us.push_back(elapsed_us);

        AdasOutput {
            throttle: frame.throttle,
            brake: frame.brake,
            steer_cmd: frame.steer_cmd,
            left_turn_signal: (flags & ACT_FLAG_LEFT_TURN_SIGNAL) != 0,
            right_turn_signal: (flags & ACT_FLAG_RIGHT_TURN_SIGNAL) != 0,
            hazard_lights: (flags & ACT_FLAG_HAZARD_LIGHTS) != 0,
            horn_active: (flags & ACT_FLAG_HORN_ACTIVE) != 0,
            brake_lights: (flags & ACT_FLAG_BRAKE_LIGHTS) != 0,
            left_mirror_blind_spot: (flags & ACT_FLAG_LEFT_BSM) != 0,
            right_mirror_blind_spot: (flags & ACT_FLAG_RIGHT_BSM) != 0,
            drive_mode: frame.drive_mode as i32,
            drive_profile: frame.drive_profile as i32,
            lateral_nudge: frame.lateral_nudge,
            lead_distance: frame.lead_distance,
            lead_rel_speed: frame.lead_rel_speed,
            time_to_collision: frame.time_to_collision,
            ack_seq: frame.ack_seq as u64,
            watchdog_ok: (flags & ACT_FLAG_WATCHDOG_OK) != 0,
            status_message: frame.status_str(),
            rtt_us: elapsed_us,
            qnx_proc_us: frame.qnx_proc_us,
            active_fault_code: frame.active_fault_code,
            supervisor_override: (flags & ACT_FLAG_SUPERVISOR_OVERRIDE) != 0,
            crc_fault,
            tracked_objects: frame.tracked_objects,
        }
    }

    pub fn send_telemetry(&mut self, pkt: &TelemetryPacket<'_>) -> AdasOutput {
        if !self.connected {
            let should_retry = self
                .last_connect_attempt
                .map(|t| t.elapsed() >= Duration::from_secs(1))
                .unwrap_or(true);
            if !should_retry || !self.connect() {
                return AdasOutput::fail_stop(
                    "WATCHDOG SAFE FAIL-STOP: QNX 8.0 RTOS Unreachable",
                    pkt.seq,
                    0.0,
                );
            }
        }

        self.build_telemetry_frame(pkt);
        let t0 = Instant::now();

        let io_res: Result<(), std::io::Error> = (|| {
            let stream = self
                .stream
                .as_mut()
                .ok_or_else(|| std::io::Error::other("no stream"))?;
            stream.write_all(self.tx_frame.as_bytes())?;
            stream.read_exact(&mut self.rx_frame_buf)?;
            Ok(())
        })();

        let elapsed_us = t0.elapsed().as_secs_f64() * 1_000_000.0;

        match io_res {
            Ok(()) => {
                let buf = self.rx_frame_buf;
                self.decode_actuator_bytes(&buf, pkt.seq, elapsed_us)
            }
            Err(err) if err.kind() == std::io::ErrorKind::UnexpectedEof => {
                self.disconnect();
                AdasOutput::fail_stop("WATCHDOG SAFE FAIL-STOP: QNX Link Closed", pkt.seq, elapsed_us)
            }
            Err(err) => {
                self.disconnect();
                AdasOutput::fail_stop(
                    &format!(
                        "WATCHDOG SAFE FAIL-STOP ({}ms): {}",
                        self.watchdog_timeout.as_millis(),
                        err
                    ),
                    pkt.seq,
                    elapsed_us,
                )
            }
        }
    }

    pub fn rtt_stats(&self) -> RttStats {
        if self.rtt_samples_us.is_empty() {
            return RttStats::default();
        }
        let mut sorted: Vec<f64> = self.rtt_samples_us.iter().copied().collect();
        sorted.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let n = sorted.len();
        RttStats {
            samples: n,
            p50_us: sorted[((0.50 * (n.saturating_sub(1)) as f64) as usize).min(n - 1)],
            p95_us: sorted[((0.95 * (n.saturating_sub(1)) as f64) as usize).min(n - 1)],
            max_us: sorted[n - 1],
        }
    }
}
