#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace adas {
namespace perception {

/**
 * Geometric cluster extracted from a 360-degree 180-ray 2D LiDAR scan.
 * All fields are fixed-size POD so hot loops perform zero heap allocations.
 */
struct LidarCluster {
    float ego_fwd = 0.0f;     // Estimated center longitudinal offset in ego frame (m)
    float ego_lat = 0.0f;     // Estimated center lateral offset in ego frame (m)
    float world_x = 0.0f;     // World X position (m)
    float world_z = 0.0f;     // World Z position (m)
    float width = 0.5f;       // Cluster width / tangential span (m)
    float length = 0.5f;      // Cluster depth / longitudinal span (m)
    float range_m = 0.0f;     // Distance from ego LiDAR origin (m)
    int point_count = 0;      // Number of rays in cluster (>= 2)
    int estimated_type = 0;   // 0: Car, 1: Truck, 2: Pedestrian/Cyclist
};

class LidarClusterer {
public:
    static constexpr size_t MAX_RAYS = 180U;
    static constexpr size_t MAX_CLUSTERS = 48U;
    static constexpr uint16_t NO_RETURN_MM = 0xFFFFU;
    static constexpr float MIN_RANGE_M = 0.40f;
    static constexpr float MAX_RANGE_M = 65.50f;
    static constexpr float BASE_BREAK_DIST_M = 1.20f;
    static constexpr float ANGULAR_BREAK_SCALE = 0.038f;
    static constexpr int MIN_CLUSTER_POINTS = 2;

    LidarClusterer();

    /**
     * Extract clusters from packed millimeter LiDAR ranges (180 rays at 2-deg spacing,
     * index 0 straight ahead +fwd, clockwise around +lat right).
     * Returns number of clusters written into out_clusters (at most MAX_CLUSTERS).
     */
    size_t clusterScan(
        const uint16_t* ranges_mm,
        size_t ray_count,
        float ego_x,
        float ego_z,
        float ego_heading,
        std::array<LidarCluster, MAX_CLUSTERS>& out_clusters,
        LidarCluster* out_isolated = nullptr,
        size_t* out_isolated_count = nullptr,
        size_t max_isolated = 0U
    ) const;

private:
    struct CartesianRay {
        bool valid = false;
        float range_m = 0.0f;
        float fwd = 0.0f;
        float lat = 0.0f;
    };

    std::array<float, MAX_RAYS> cos_lut_{};
    std::array<float, MAX_RAYS> sin_lut_{};

    static bool isConnected(const CartesianRay& a, const CartesianRay& b);
    static void finalizeCluster(
        const CartesianRay* rays,
        const size_t* indices,
        size_t count,
        float ego_x,
        float ego_z,
        float sin_h,
        float cos_h,
        LidarCluster& out
    );
};

} // namespace perception
} // namespace adas
