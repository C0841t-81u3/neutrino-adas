#pragma once

#include "adas/Types.hpp"
#include "perception/LidarClusterer.hpp"

#include <array>
#include <cstddef>

namespace adas {
namespace perception {

/**
 * Fixed-pool 2D constant-velocity Kalman multi-object tracker in world (X, Z) coordinates.
 * Uses decoupled (x, vx) and (z, vz) state-space updates with zero heap allocations.
 */
class KalmanObjectTracker {
public:
    static constexpr size_t MAX_TRACKS = 32U;
    static constexpr float GATE_DISTANCE_M = 2.50f;
    static constexpr int MAX_MISSED_FRAMES = 4;

    KalmanObjectTracker() = default;

    /// Clear all active tracks (used on scenario reset or ego teleport).
    void reset();

    /// Advance all active tracks by dt and associate with extracted LiDAR clusters.
    /// Optional single-ray returns can sustain already-active distant tracks (>30m) without spawning noise tracks.
    void update(
        const LidarCluster* clusters,
        size_t cluster_count,
        float dt,
        const LidarCluster* isolated_pts = nullptr,
        size_t isolated_count = 0U
    );

    /// Export active tracks as adas::Obstacle structs using ego_heading for signed forward speed.
    size_t extractObstacles(float ego_heading, adas::Obstacle* out_obs, size_t max_obs) const;

    size_t activeCount() const;

private:
    struct Track {
        bool active = false;
        int id = 0;
        int obj_type = 0;   // 0: Car, 1: Truck, 2: Pedestrian/Cyclist
        int hits = 0;
        int confirm_hits = 3;
        int missed_frames = 0;
        bool from_single_ray = false;
        bool upgraded_to_cluster = false;

        float x = 0.0f;
        float vx = 0.0f;
        float px00 = 0.03f;
        float px01 = 0.0f;
        float px11 = 64.0f;

        float z = 0.0f;
        float vz = 0.0f;
        float pz00 = 0.03f;
        float pz01 = 0.0f;
        float pz11 = 64.0f;

        float init_x = 0.0f;
        float init_z = 0.0f;
        float age_s = 0.0f;

        float width = 1.8f;
        float length = 4.2f;
    };

    std::array<Track, MAX_TRACKS> tracks_{};
    int next_id_ = 1;

    static void predictAxis(float& pos, float& vel, float& p00, float& p01, float& p11, float dt);
    static void updateAxis(float& pos, float& vel, float& p00, float& p01, float& p11, float meas);
    int allocateSlot();
};

} // namespace perception
} // namespace adas
