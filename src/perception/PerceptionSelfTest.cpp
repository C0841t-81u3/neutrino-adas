#include "perception/PerceptionSelfTest.hpp"
#include "perception/KalmanObjectTracker.hpp"
#include "perception/LidarClusterer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

namespace adas {
namespace perception {

namespace {

struct SynthBox {
    float cx;
    float cz;
    float heading;
    float width;
    float length;
};

void raycastSynthScan(
    float ego_x,
    float ego_z,
    float ego_heading,
    const SynthBox* boxes,
    size_t box_count,
    std::array<uint16_t, LidarClusterer::MAX_RAYS>& out_ranges
) {
    out_ranges.fill(LidarClusterer::NO_RETURN_MM);
    constexpr float kTwoPi = 6.28318530717958647692f;

    const float sin_h = std::sin(ego_heading);
    const float cos_h = std::cos(ego_heading);

    for (size_t i = 0; i < LidarClusterer::MAX_RAYS; ++i) {
        const float rel_a = (kTwoPi * static_cast<float>(i)) / static_cast<float>(LidarClusterer::MAX_RAYS);
        const float ca = std::cos(rel_a);
        const float sa = std::sin(rel_a);

        // Ray world direction
        const float dir_x = ca * sin_h + sa * cos_h;
        const float dir_z = ca * cos_h - sa * sin_h;

        float best_t = 65.5f;
        bool hit = false;

        for (size_t b = 0; b < box_count; ++b) {
            const SynthBox& box = boxes[b];
            const float bs = std::sin(box.heading);
            const float bc = std::cos(box.heading);

            const float ox = ego_x - box.cx;
            const float oz = ego_z - box.cz;

            // Transform ray origin & dir into box local (fwd, lat)
            const float o_fwd = ox * bs + oz * bc;
            const float o_lat = ox * bc - oz * bs;
            const float d_fwd = dir_x * bs + dir_z * bc;
            const float d_lat = dir_x * bc - dir_z * bs;

            const float hf = box.length * 0.5f;
            const float hl = box.width * 0.5f;

            float tmin = 0.0f;
            float tmax = best_t;

            // Slab X (fwd)
            if (std::abs(d_fwd) < 1e-6f) {
                if (o_fwd < -hf || o_fwd > hf) continue;
            } else {
                const float inv_d = 1.0f / d_fwd;
                float t1 = (-hf - o_fwd) * inv_d;
                float t2 = (hf - o_fwd) * inv_d;
                if (t1 > t2) std::swap(t1, t2);
                tmin = std::max(tmin, t1);
                tmax = std::min(tmax, t2);
                if (tmin > tmax) continue;
            }

            // Slab Z (lat)
            if (std::abs(d_lat) < 1e-6f) {
                if (o_lat < -hl || o_lat > hl) continue;
            } else {
                const float inv_d = 1.0f / d_lat;
                float t1 = (-hl - o_lat) * inv_d;
                float t2 = (hl - o_lat) * inv_d;
                if (t1 > t2) std::swap(t1, t2);
                tmin = std::max(tmin, t1);
                tmax = std::min(tmax, t2);
                if (tmin > tmax) continue;
            }

            if (tmin > 0.25f && tmin < best_t) {
                best_t = tmin;
                hit = true;
            }
        }

        if (hit && best_t <= 65.50f) {
            const uint32_t mm = static_cast<uint32_t>(std::lround(best_t * 1000.0f));
            out_ranges[i] = static_cast<uint16_t>(std::min<uint32_t>(mm, 65534U));
        }
    }
}

} // namespace

int runPerceptionSelfTest() {
    LidarClusterer clusterer;
    KalmanObjectTracker tracker;
    std::array<uint16_t, LidarClusterer::MAX_RAYS> scan{};
    std::array<LidarCluster, LidarClusterer::MAX_CLUSTERS> clusters{};

    // Test 1: Wrap-around seam clustering, noise filtering, and size classification
    const SynthBox static_scene[3] = {
        {0.0f, 18.0f, 0.0f, 1.90f, 4.50f},     // Car dead ahead across 358 deg / 0 deg seam
        {2.5f, 12.0f, 0.0f, 0.72f, 0.72f},     // Pedestrian right of lane
        {-4.0f, -15.0f, 1.5708f, 2.45f, 7.20f} // Truck broadside behind-left (>= 5m span)
    };
    raycastSynthScan(0.0f, 0.0f, 0.0f, static_scene, 3, scan);
    scan[90] = 30000U; // Single-ray isolated glitch straight behind -> must be filtered!

    const size_t n_static = clusterer.clusterScan(scan.data(), scan.size(), 0.0f, 0.0f, 0.0f, clusters);
    if (n_static != 3U) {
        std::fprintf(stderr, "[PerceptionSelfTest] FAIL: expected 3 clusters, got %zu\n", n_static);
        return 1;
    }

    bool saw_car = false;
    bool saw_ped = false;
    bool saw_truck = false;
    for (size_t i = 0; i < n_static; ++i) {
        const LidarCluster& c = clusters[i];
        if (c.estimated_type == 0 && std::abs(c.ego_fwd - 16.0f) < 0.4f && std::abs(c.ego_lat) < 0.4f) {
            saw_car = true;
        } else if (c.estimated_type == 2 && std::hypot(c.ego_fwd - 12.0f, c.ego_lat - 2.5f) < 0.55f) {
            saw_ped = true;
        } else if (c.estimated_type == 1 && c.ego_fwd < -12.0f) {
            saw_truck = true;
        }
    }
    if (!saw_car || !saw_ped || !saw_truck) {
        std::fprintf(
            stderr,
            "[PerceptionSelfTest] FAIL: classification mismatch (car=%d, ped=%d, truck=%d)\n",
            saw_car ? 1 : 0, saw_ped ? 1 : 0, saw_truck ? 1 : 0
        );
        return 2;
    }

    // Test 2: Kalman multi-object velocity convergence within <= 10 frames (error < 0.8 m/s)
    // Tests both 20 Hz LiDAR cadence (dt=0.05s) and 60 Hz sim cadence (dt=1/60s) in ego + world frames
    auto runVelocityScenario = [&](float sim_dt) -> float {
        tracker.reset();
        float ex = 0.0f;
        float ez = 0.0f;
        constexpr float eh = 0.35f; // Moving obliquely to exercise world-frame transform
        constexpr float es = 11.0f;

        // Target 1: Lead car driving straight down ego's corridor at 15.0 m/s
        float cx = 19.0f * std::sin(eh);
        float cz = 19.0f * std::cos(eh);
        constexpr float cvx = 15.0f * 0.3428978f; // 15 * sin(0.35)
        constexpr float cvz = 15.0f * 0.9393727f; // 15 * cos(0.35)

        // Target 2: Pedestrian at fwd=10.5m, lat=-1.5m walking toward sidewalk (-lat) so it stays clear of car shadow
        float px = 10.5f * std::sin(eh) - 1.5f * std::cos(eh);
        float pz = 10.5f * std::cos(eh) + 1.5f * std::sin(eh);
        constexpr float pvx = -2.2f * 0.9393727f;
        constexpr float pvz = 2.2f * 0.3428978f;

        std::array<adas::Obstacle, KalmanObjectTracker::MAX_TRACKS> obs_buf{};
        for (int frame = 0; frame < 10; ++frame) {
            const SynthBox dyn_scene[2] = {
                {cx, cz, std::atan2(cvx, cvz), 1.90f, 4.50f},
                {px, pz, std::atan2(pvx, pvz), 0.72f, 0.72f}
            };
            raycastSynthScan(ex, ez, eh, dyn_scene, 2, scan);
            const size_t nc = clusterer.clusterScan(scan.data(), scan.size(), ex, ez, eh, clusters);
            tracker.update(clusters.data(), nc, sim_dt);

            ex += es * std::sin(eh) * sim_dt;
            ez += es * std::cos(eh) * sim_dt;
            cx += cvx * sim_dt;
            cz += cvz * sim_dt;
            px += pvx * sim_dt;
            pz += pvz * sim_dt;
        }

        const size_t n_obs = tracker.extractObstacles(eh, obs_buf.data(), obs_buf.size());
        if (n_obs != 2U) {
            std::fprintf(stderr, "[PerceptionSelfTest] FAIL (dt=%.4f): expected 2 tracked objects, got %zu\n",
                         sim_dt, n_obs);
            return -1.0f;
        }

        float worst_err = 0.0f;
        bool c_ok = false;
        bool p_ok = false;
        for (size_t i = 0; i < n_obs; ++i) {
            const float ec = std::hypot(obs_buf[i].vx - cvx, obs_buf[i].vz - cvz);
            const float ep = std::hypot(obs_buf[i].vx - pvx, obs_buf[i].vz - pvz);
            if (ec < 0.80f) {
                c_ok = true;
                worst_err = std::max(worst_err, ec);
            } else if (ep < 0.80f) {
                p_ok = true;
                worst_err = std::max(worst_err, ep);
            }
        }
        if (!c_ok || !p_ok) {
            std::fprintf(stderr,
                         "[PerceptionSelfTest] FAIL (dt=%.4f): velocity convergence (car_ok=%d ped_ok=%d)\n",
                         sim_dt, c_ok ? 1 : 0, p_ok ? 1 : 0);
            for (size_t i = 0; i < n_obs; ++i) {
                std::fprintf(stderr, "  track[%zu] type=%d v=(%.2f, %.2f) vs car=(%.2f,%.2f) ped=(%.2f,%.2f)\n",
                             i, obs_buf[i].type, obs_buf[i].vx, obs_buf[i].vz, cvx, cvz, pvx, pvz);
            }
            return -2.0f;
        }
        return worst_err;
    };

    const float err_20hz = runVelocityScenario(0.05f);
    if (err_20hz < 0.0f) return 3;

    const float err_60hz = runVelocityScenario(1.0f / 60.0f);
    if (err_60hz < 0.0f) return 4;
    const float max_vel_err = std::max(err_20hz, err_60hz);
    constexpr float dt = 1.0f / 60.0f;

    // Test 3: Occlusion coasting (2 missed frames) & stale pruning (> MAX_MISSED_FRAMES)
    scan.fill(LidarClusterer::NO_RETURN_MM);
    for (int miss = 0; miss < 2; ++miss) {
        tracker.update(clusters.data(), 0U, dt);
        if (tracker.activeCount() != 2U) {
            std::fprintf(stderr, "[PerceptionSelfTest] FAIL: track dropped too early during occlusion\n");
            return 5;
        }
    }
    for (int miss = 0; miss < KalmanObjectTracker::MAX_MISSED_FRAMES; ++miss) {
        tracker.update(clusters.data(), 0U, dt);
    }
    if (tracker.activeCount() != 0U) {
        std::fprintf(stderr, "[PerceptionSelfTest] FAIL: stale track not pruned (%zu remain)\n",
                     tracker.activeCount());
        return 6;
    }

    std::printf(
        "[PerceptionSelfTest] PASS: 3 static clusters + 2 Kalman tracks converged in 10 frames (max_vel_err=%.3f m/s) + coast/prune verified\n",
        max_vel_err
    );
    return 0;
}

} // namespace perception
} // namespace adas
