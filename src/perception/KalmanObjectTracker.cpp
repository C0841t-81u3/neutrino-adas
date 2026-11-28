#include "perception/KalmanObjectTracker.hpp"

#include <algorithm>
#include <cmath>

namespace adas {
namespace perception {

namespace {
constexpr float kMeasVarPos = 0.03f;       // (~0.17 m)^2 LiDAR cluster centroid variance
constexpr float kProcessAccelPsd = 16.0f;  // (4.0 m/s^2)^2 continuous white-noise accel PSD
constexpr float kInitVelVar = 64.0f;       // (8.0 m/s)^2 initial vel uncertainty (tames 1->2 ray jumps, converges in <10 frames)
constexpr float kMaxSpeedComponent = 45.0f;
constexpr float kLongRange1RayMinM = 24.0f; // Distant (>=24m) corridor M-of-N single-ray tracking range
} // namespace

void KalmanObjectTracker::reset() {
    for (auto& t : tracks_) {
        t = Track{};
    }
    next_id_ = 1;
}

void KalmanObjectTracker::predictAxis(
    float& pos, float& vel, float& p00, float& p01, float& p11, float dt
) {
    pos += vel * dt;

    const float dt2 = dt * dt;
    const float dt3 = dt2 * dt;

    const float q00 = kProcessAccelPsd * (dt3 / 3.0f);
    const float q01 = kProcessAccelPsd * (dt2 * 0.5f);
    const float q11 = kProcessAccelPsd * dt;

    // P_pred = F * P * F^T + Q, where F = [[1, dt], [0, 1]]
    const float np00 = p00 + 2.0f * dt * p01 + dt2 * p11 + q00;
    const float np01 = p01 + dt * p11 + q01;
    const float np11 = p11 + q11;

    p00 = np00;
    p01 = np01;
    p11 = np11;
}

void KalmanObjectTracker::updateAxis(
    float& pos, float& vel, float& p00, float& p01, float& p11, float meas
) {
    const float innov = meas - pos;
    const float s = std::max(1e-5f, p00 + kMeasVarPos);
    const float k0 = p00 / s;
    const float k1 = p01 / s;

    pos += k0 * innov;
    vel = std::clamp(vel + k1 * innov, -kMaxSpeedComponent, kMaxSpeedComponent);

    const float p00_old = p00;
    const float p01_old = p01;

    p00 = std::max(1e-5f, p00_old - k0 * p00_old);
    p01 = p01_old - k0 * p01_old;
    p11 = std::max(1e-4f, p11 - k1 * p01_old);
}

int KalmanObjectTracker::allocateSlot() {
    for (size_t i = 0; i < MAX_TRACKS; ++i) {
        if (!tracks_[i].active) {
            return static_cast<int>(i);
        }
    }

    // Evict track with most missed frames (or lowest hit count) if pool is saturated
    size_t evict_idx = 0U;
    for (size_t i = 1; i < MAX_TRACKS; ++i) {
        if (tracks_[i].missed_frames > tracks_[evict_idx].missed_frames ||
            (tracks_[i].missed_frames == tracks_[evict_idx].missed_frames &&
             tracks_[i].hits < tracks_[evict_idx].hits)) {
            evict_idx = i;
        }
    }
    return static_cast<int>(evict_idx);
}

void KalmanObjectTracker::update(
    const LidarCluster* clusters,
    size_t cluster_count,
    float dt,
    const LidarCluster* isolated_pts,
    size_t isolated_count
) {
    const float safe_dt = (std::isfinite(dt) && dt > 0.002f && dt < 0.25f) ? dt : 0.016f;
    const size_t n_clusters = (clusters == nullptr) ? 0U : std::min(cluster_count, LidarClusterer::MAX_CLUSTERS);
    const size_t n_iso = (isolated_pts == nullptr) ? 0U : std::min(isolated_count, LidarClusterer::MAX_CLUSTERS);

    // 1. Predict all active tracks forward by dt
    for (size_t i = 0; i < MAX_TRACKS; ++i) {
        Track& t = tracks_[i];
        if (!t.active) continue;
        predictAxis(t.x, t.vx, t.px00, t.px01, t.px11, safe_dt);
        predictAxis(t.z, t.vz, t.pz00, t.pz01, t.pz11, safe_dt);
        t.age_s += safe_dt;
    }

    std::array<bool, MAX_TRACKS> track_matched{};
    std::array<bool, LidarClusterer::MAX_CLUSTERS> cluster_matched{};

    // 2. Greedy global nearest-neighbor assignment within gating distance (>=2-ray clusters)
    const float gate_sq = GATE_DISTANCE_M * GATE_DISTANCE_M;
    while (true) {
        float best_dist_sq = gate_sq;
        int best_t = -1;
        int best_c = -1;

        for (size_t ti = 0; ti < MAX_TRACKS; ++ti) {
            if (!tracks_[ti].active || track_matched[ti]) continue;
            const float tx = tracks_[ti].x;
            const float tz = tracks_[ti].z;

            for (size_t ci = 0; ci < n_clusters; ++ci) {
                if (cluster_matched[ci]) continue;
                const float dx = clusters[ci].world_x - tx;
                const float dz = clusters[ci].world_z - tz;
                const float d2 = dx * dx + dz * dz;
                if (d2 < best_dist_sq) {
                    best_dist_sq = d2;
                    best_t = static_cast<int>(ti);
                    best_c = static_cast<int>(ci);
                }
            }
        }

        if (best_t < 0 || best_c < 0) {
            break;
        }

        const size_t ti = static_cast<size_t>(best_t);
        const size_t ci = static_cast<size_t>(best_c);
        track_matched[ti] = true;
        cluster_matched[ci] = true;

        Track& t = tracks_[ti];
        const LidarCluster& c = clusters[ci];

        updateAxis(t.x, t.vx, t.px00, t.px01, t.px11, c.world_x);
        updateAxis(t.z, t.vz, t.pz00, t.pz01, t.pz11, c.world_z);

        const bool first_cluster = !t.upgraded_to_cluster;
        t.hits += 1;
        t.missed_frames = 0;
        t.upgraded_to_cluster = true;
        t.width = 0.7f * t.width + 0.3f * c.width;
        t.length = 0.7f * t.length + 0.3f * c.length;

        // Upgrade class if larger measurements establish a vehicle/truck cleanly,
        // or promote narrow moving pedestrian clusters (0 -> 2) once close enough
        if (first_cluster || t.hits <= 2 || c.estimated_type == 1 ||
            (c.estimated_type == 0 && t.obj_type == 2) ||
            (c.estimated_type == 2 && t.width < 1.05f)) {
            t.obj_type = c.estimated_type;
        }
    }

    // 2B. Tight single-ray continuation for already-active tracks (prevents distant >24m drop-outs)
    std::array<bool, LidarClusterer::MAX_CLUSTERS> iso_used{};
    if (n_iso > 0U) {
        constexpr float kIsoGateSq = 1.40f * 1.40f;
        for (size_t ti = 0; ti < MAX_TRACKS; ++ti) {
            Track& t = tracks_[ti];
            if (!t.active || track_matched[ti]) continue;

            float best_d2 = kIsoGateSq;
            int best_iso = -1;
            for (size_t ii = 0; ii < n_iso; ++ii) {
                if (iso_used[ii]) continue;
                const float dx = isolated_pts[ii].world_x - t.x;
                const float dz = isolated_pts[ii].world_z - t.z;
                const float d2 = dx * dx + dz * dz;
                if (d2 < best_d2) {
                    best_d2 = d2;
                    best_iso = static_cast<int>(ii);
                }
            }
            if (best_iso >= 0) {
                const size_t ii = static_cast<size_t>(best_iso);
                iso_used[ii] = true;
                track_matched[ti] = true;
                updateAxis(t.x, t.vx, t.px00, t.px01, t.px11, isolated_pts[ii].world_x);
                updateAxis(t.z, t.vz, t.pz00, t.pz01, t.pz11, isolated_pts[ii].world_z);
                t.hits += 1;
                t.missed_frames = 0;
            }
        }
    }

    // 3. Age and prune unmatched tracks (coast confirmed tracks across brief occlusions)
    for (size_t ti = 0; ti < MAX_TRACKS; ++ti) {
        Track& t = tracks_[ti];
        if (!t.active || track_matched[ti]) continue;

        t.missed_frames += 1;
        const bool confirmed = (t.hits >= t.confirm_hits) || (t.confirm_hits == 3 && t.hits >= 2);
        const int max_miss = confirmed ? MAX_MISSED_FRAMES : 0;
        if (t.missed_frames > max_miss) {
            t.active = false;
        }
    }

    // 4. Spawn new tracks for unmatched >=2-ray clusters
    for (size_t ci = 0; ci < n_clusters; ++ci) {
        if (cluster_matched[ci]) continue;

        const int slot = allocateSlot();
        if (slot < 0) break;

        const LidarCluster& c = clusters[ci];
        Track& t = tracks_[static_cast<size_t>(slot)];
        t = Track{};
        t.active = true;
        t.id = next_id_++;
        t.obj_type = c.estimated_type;
        t.hits = 1;
        t.confirm_hits = 3;
        t.missed_frames = 0;
        t.from_single_ray = false;
        t.upgraded_to_cluster = true;
        t.x = c.world_x;
        t.vx = 0.0f;
        t.px00 = kMeasVarPos;
        t.px01 = 0.0f;
        t.px11 = kInitVelVar;
        t.z = c.world_z;
        t.vz = 0.0f;
        t.pz00 = kMeasVarPos;
        t.pz01 = 0.0f;
        t.pz11 = kInitVelVar;
        t.init_x = c.world_x;
        t.init_z = c.world_z;
        t.age_s = 0.0f;
        t.width = c.width;
        t.length = c.length;
    }

    // 4B. Coherent M-of-N single-ray candidate tracks (>=24m; requires 4/4 consecutive hits before emitting)
    for (size_t ii = 0; ii < n_iso; ++ii) {
        if (iso_used[ii] || isolated_pts[ii].range_m < kLongRange1RayMinM) continue;

        const int slot = allocateSlot();
        if (slot < 0) break;

        const LidarCluster& p = isolated_pts[ii];
        Track& t = tracks_[static_cast<size_t>(slot)];
        t = Track{};
        t.active = true;
        t.id = next_id_++;
        t.obj_type = 0;
        t.hits = 1;
        t.confirm_hits = 4;
        t.missed_frames = 0;
        t.from_single_ray = true;
        t.upgraded_to_cluster = false;
        t.x = p.world_x;
        t.vx = 0.0f;
        t.px00 = kMeasVarPos;
        t.px01 = 0.0f;
        t.px11 = kInitVelVar;
        t.z = p.world_z;
        t.vz = 0.0f;
        t.pz00 = kMeasVarPos;
        t.pz01 = 0.0f;
        t.pz11 = kInitVelVar;
        t.init_x = p.world_x;
        t.init_z = p.world_z;
        t.age_s = 0.0f;
        t.width = 1.90f;
        t.length = 0.50f;
    }
}

size_t KalmanObjectTracker::extractObstacles(
    float ego_heading, adas::Obstacle* out_obs, size_t max_obs
) const {
    if (out_obs == nullptr || max_obs == 0U) {
        return 0U;
    }

    const float sin_h = std::sin(ego_heading);
    const float cos_h = std::cos(ego_heading);

    size_t count = 0U;
    for (size_t i = 0; i < MAX_TRACKS && count < max_obs; ++i) {
        const Track& t = tracks_[i];
        if (!t.active || t.hits < t.confirm_hits) continue;

        const float speed_total = std::hypot(t.vx, t.vz);
        const float net_speed = (t.age_s >= 0.14f)
            ? (std::hypot(t.x - t.init_x, t.z - t.init_z) / t.age_s)
            : 0.0f;
        const float v_fwd = t.vx * sin_h + t.vz * cos_h;
        const float v_lat = t.vx * cos_h - t.vz * sin_h;
        int out_type = t.obj_type;
        if (t.obj_type == 2) {
            // Static narrow cones/poles (< 1.20 m/s net displacement over >=0.14s) keep type=0 so shoulder cones do not trip ped AEB
            if (speed_total < 1.20f || net_speed < 1.20f) {
                out_type = 0;
            }
        } else if (t.width < 1.05f && t.age_s >= 0.14f &&
                   speed_total >= 1.20f && speed_total <= 4.5f && net_speed >= 1.20f &&
                   std::abs(v_lat) > 0.95f && std::abs(v_lat) > std::abs(v_fwd)) {
            // Confirmed narrow target crossing laterally across road -> Pedestrian/VRU detection even > 20.5m
            out_type = 2;
        }

        adas::Obstacle obs{};
        obs.x = t.x;
        obs.z = t.z;
        obs.vx = t.vx;
        obs.vz = t.vz;
        obs.speed = v_fwd;
        obs.heading = (speed_total > 0.25f) ? std::atan2(t.vx, t.vz) : ego_heading;
        obs.width = (out_type == 2) ? 0.80f : t.width;
        obs.length = (out_type == 2) ? 0.80f : t.length;
        obs.id = t.id;
        obs.type = out_type;
        out_obs[count++] = obs;
    }
    return count;
}

size_t KalmanObjectTracker::activeCount() const {
    size_t n = 0U;
    for (const auto& t : tracks_) {
        if (t.active) {
            ++n;
        }
    }
    return n;
}

} // namespace perception
} // namespace adas
