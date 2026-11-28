//! Virtual 360-degree 2D LiDAR raycaster (180 rays @ 2 deg, max range 85 m).
//! Uses pre-transformed ego-frame OBB bounding-circle culling + analytical slab
//! intersection to run well under 0.15 ms per frame on integrated graphics CPUs.

use crate::coordinate_mapper::DeterministicRng;
use crate::protocol::{BINARY_LIDAR_NO_RETURN, BINARY_MAX_LIDAR_RAYS};
use crate::traffic::TrafficDirector;
use std::f32::consts::TAU;
use std::time::Instant;

pub const LIDAR_RAY_COUNT: usize = BINARY_MAX_LIDAR_RAYS;
pub const LIDAR_MAX_RANGE_M: f32 = 85.0;
pub const LIDAR_WIRE_MAX_M: f32 = 65.534;
pub const LIDAR_MIN_RANGE_M: f32 = 0.45;
pub const LIDAR_CLOSE_ALERT_M: f32 = 15.0;

#[derive(Debug, Clone, Copy)]
struct EgoObb {
    c_fwd: f32,
    c_lat: f32,
    cos_dh: f32,
    sin_dh: f32,
    half_len: f32,
    half_wid: f32,
    r_bound: f32,
}

#[derive(Debug, Clone)]
pub struct LidarScan {
    pub ranges_m: [f32; LIDAR_RAY_COUNT],
    pub ranges_mm: [u16; LIDAR_RAY_COUNT],
    pub hit_close: [bool; LIDAR_RAY_COUNT],
    pub hit_count: usize,
    pub last_raycast_us: f64,
}

impl Default for LidarScan {
    fn default() -> Self {
        Self {
            ranges_m: [f32::INFINITY; LIDAR_RAY_COUNT],
            ranges_mm: [BINARY_LIDAR_NO_RETURN; LIDAR_RAY_COUNT],
            hit_close: [false; LIDAR_RAY_COUNT],
            hit_count: 0,
            last_raycast_us: 0.0,
        }
    }
}

pub struct VirtualLidar {
    cos_lut: [f32; LIDAR_RAY_COUNT],
    sin_lut: [f32; LIDAR_RAY_COUNT],
    rng: DeterministicRng,
    pub noise_enabled: bool,
    scratch_boxes: Vec<EgoObb>,
}

impl VirtualLidar {
    pub fn new(noise_enabled: bool, seed: u64) -> Self {
        let mut cos_lut = [0.0f32; LIDAR_RAY_COUNT];
        let mut sin_lut = [0.0f32; LIDAR_RAY_COUNT];
        for i in 0..LIDAR_RAY_COUNT {
            let theta = (TAU * (i as f32)) / (LIDAR_RAY_COUNT as f32);
            cos_lut[i] = theta.cos();
            sin_lut[i] = theta.sin();
        }
        Self {
            cos_lut,
            sin_lut,
            rng: DeterministicRng::new(seed ^ 0x1D4A_91B3),
            noise_enabled,
            scratch_boxes: Vec::with_capacity(64),
        }
    }

    pub fn reseed(&mut self, seed: u64) {
        self.rng.reseed(seed ^ 0x1D4A_91B3);
    }

    #[inline]
    pub fn ray_dir(&self, idx: usize) -> (f32, f32) {
        (self.cos_lut[idx], self.sin_lut[idx])
    }

    #[inline]
    fn push_actor_obb(
        &mut self,
        ax: f32,
        az: f32,
        a_heading: f32,
        length_m: f32,
        width_m: f32,
        ego_x: f32,
        ego_z: f32,
        ego_heading: f32,
        sin_eh: f32,
        cos_eh: f32,
    ) {
        let dx = ax - ego_x;
        let dz = az - ego_z;
        let half_len = 0.5 * length_m;
        let half_wid = 0.5 * width_m;
        let r_bound = (half_len * half_len + half_wid * half_wid).sqrt();
        let cull = LIDAR_MAX_RANGE_M + r_bound;
        if (dx * dx + dz * dz) > (cull * cull) {
            return;
        }
        let c_fwd = dx * sin_eh + dz * cos_eh;
        let c_lat = dx * cos_eh - dz * sin_eh;
        let dh = a_heading - ego_heading;
        self.scratch_boxes.push(EgoObb {
            c_fwd,
            c_lat,
            cos_dh: dh.cos(),
            sin_dh: dh.sin(),
            half_len,
            half_wid,
            r_bound,
        });
    }

    #[inline]
    fn intersect_obb(d_fwd: f32, d_lat: f32, obb: &EgoObb, max_t: f32) -> Option<f32> {
        let proj = obb.c_fwd * d_fwd + obb.c_lat * d_lat;
        if proj + obb.r_bound < LIDAR_MIN_RANGE_M || proj - obb.r_bound > max_t {
            return None;
        }
        let perp = (obb.c_fwd * d_lat - obb.c_lat * d_fwd).abs();
        if perp > obb.r_bound {
            return None;
        }

        // Ray origin & direction expressed in OBB local (forward, lateral) coordinates
        let o_f = -obb.c_fwd * obb.cos_dh - obb.c_lat * obb.sin_dh;
        let o_l = obb.c_fwd * obb.sin_dh - obb.c_lat * obb.cos_dh;
        let r_f = d_fwd * obb.cos_dh + d_lat * obb.sin_dh;
        let r_l = -d_fwd * obb.sin_dh + d_lat * obb.cos_dh;

        let mut tmin = LIDAR_MIN_RANGE_M;
        let mut tmax = max_t;

        if r_f.abs() < 1e-6 {
            if o_f < -obb.half_len || o_f > obb.half_len {
                return None;
            }
        } else {
            let inv = 1.0 / r_f;
            let mut t1 = (-obb.half_len - o_f) * inv;
            let mut t2 = (obb.half_len - o_f) * inv;
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
            }
            tmin = tmin.max(t1);
            tmax = tmax.min(t2);
            if tmin > tmax {
                return None;
            }
        }

        if r_l.abs() < 1e-6 {
            if o_l < -obb.half_wid || o_l > obb.half_wid {
                return None;
            }
        } else {
            let inv = 1.0 / r_l;
            let mut t1 = (-obb.half_wid - o_l) * inv;
            let mut t2 = (obb.half_wid - o_l) * inv;
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
            }
            tmin = tmin.max(t1);
            tmax = tmax.min(t2);
            if tmin > tmax {
                return None;
            }
        }

        if tmin >= LIDAR_MIN_RANGE_M && tmin <= tmax {
            Some(tmin)
        } else {
            None
        }
    }

    pub fn scan(
        &mut self,
        director: &TrafficDirector,
        ego_x: f32,
        ego_z: f32,
        ego_heading: f32,
    ) -> LidarScan {
        let t0 = Instant::now();
        let sin_eh = ego_heading.sin();
        let cos_eh = ego_heading.cos();

        self.scratch_boxes.clear();

        for v in &director.vehicles {
            self.push_actor_obb(
                v.x,
                v.z,
                v.heading,
                v.class.length_m(),
                v.class.width_m(),
                ego_x,
                ego_z,
                ego_heading,
                sin_eh,
                cos_eh,
            );
        }

        for p in &director.pedestrians {
            self.push_actor_obb(
                p.x,
                p.z,
                p.heading,
                0.85,
                0.85,
                ego_x,
                ego_z,
                ego_heading,
                sin_eh,
                cos_eh,
            );
        }

        for cyc in &director.cyclists {
            self.push_actor_obb(
                cyc.x,
                cyc.z,
                cyc.heading,
                cyc.length_m,
                cyc.width_m,
                ego_x,
                ego_z,
                ego_heading,
                sin_eh,
                cos_eh,
            );
        }

        for cone in &director.cones {
            self.push_actor_obb(
                cone.x,
                cone.z,
                ego_heading,
                0.55,
                0.55,
                ego_x,
                ego_z,
                ego_heading,
                sin_eh,
                cos_eh,
            );
        }

        let mut out = LidarScan::default();
        let mut hits = 0usize;

        for i in 0..LIDAR_RAY_COUNT {
            let d_fwd = self.cos_lut[i];
            let d_lat = self.sin_lut[i];
            let mut best_t = LIDAR_MAX_RANGE_M;
            let mut got_hit = false;

            for obb in &self.scratch_boxes {
                if let Some(t) = Self::intersect_obb(d_fwd, d_lat, obb, best_t) {
                    best_t = t;
                    got_hit = true;
                }
            }

            if got_hit {
                let mut dist_m = best_t;
                if self.noise_enabled {
                    dist_m = (dist_m + self.rng.gauss(0.0, 0.05))
                        .clamp(LIDAR_MIN_RANGE_M, LIDAR_MAX_RANGE_M);
                }
                out.ranges_m[i] = dist_m;
                out.hit_close[i] = dist_m < LIDAR_CLOSE_ALERT_M;
                if dist_m <= LIDAR_WIRE_MAX_M {
                    let mm = (dist_m * 1000.0).round().clamp(1.0, 65534.0) as u16;
                    out.ranges_mm[i] = mm;
                } else {
                    out.ranges_mm[i] = BINARY_LIDAR_NO_RETURN;
                }
                hits += 1;
            }
        }

        out.hit_count = hits;
        out.last_raycast_us = t0.elapsed().as_secs_f64() * 1_000_000.0;
        out
    }
}
