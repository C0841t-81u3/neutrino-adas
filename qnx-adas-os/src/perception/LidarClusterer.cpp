#include "perception/LidarClusterer.hpp"

#include <algorithm>
#include <cmath>

namespace adas {
namespace perception {

namespace {
constexpr float kTwoPi = 6.28318530717958647692f;
} // namespace

LidarClusterer::LidarClusterer() {
    for (size_t i = 0; i < MAX_RAYS; ++i) {
        const float angle = (kTwoPi * static_cast<float>(i)) / static_cast<float>(MAX_RAYS);
        cos_lut_[i] = std::cos(angle);
        sin_lut_[i] = std::sin(angle);
    }
}

bool LidarClusterer::isConnected(const CartesianRay& a, const CartesianRay& b) {
    if (!a.valid || !b.valid) {
        return false;
    }
    const float df = a.fwd - b.fwd;
    const float dl = a.lat - b.lat;
    const float dist_sq = df * df + dl * dl;
    const float thresh = std::max(BASE_BREAK_DIST_M, std::min(a.range_m, b.range_m) * ANGULAR_BREAK_SCALE);
    return dist_sq <= (thresh * thresh);
}

void LidarClusterer::finalizeCluster(
    const CartesianRay* rays,
    const size_t* indices,
    size_t count,
    float ego_x,
    float ego_z,
    float sin_h,
    float cos_h,
    LidarCluster& out
) {
    float sum_fwd = 0.0f;
    float sum_lat = 0.0f;
    float min_fwd = rays[indices[0]].fwd;
    float max_fwd = min_fwd;
    float min_lat = rays[indices[0]].lat;
    float max_lat = min_lat;

    for (size_t k = 0; k < count; ++k) {
        const CartesianRay& p = rays[indices[k]];
        sum_fwd += p.fwd;
        sum_lat += p.lat;
        if (p.fwd < min_fwd) min_fwd = p.fwd;
        if (p.fwd > max_fwd) max_fwd = p.fwd;
        if (p.lat < min_lat) min_lat = p.lat;
        if (p.lat > max_lat) max_lat = p.lat;
    }

    const float inv_n = 1.0f / static_cast<float>(count);
    const float mean_fwd = sum_fwd * inv_n;
    const float mean_lat = sum_lat * inv_n;
    const float r_mean = std::hypot(mean_fwd, mean_lat);

    // Compute radial and tangential spans around the cluster centroid line-of-sight
    const float u_fwd = (r_mean > 0.01f) ? (mean_fwd / r_mean) : 1.0f;
    const float u_lat = (r_mean > 0.01f) ? (mean_lat / r_mean) : 0.0f;
    const float t_fwd = -u_lat;
    const float t_lat = u_fwd;

    float min_t = 1e9f;
    float max_t = -1e9f;
    for (size_t k = 0; k < count; ++k) {
        const CartesianRay& p = rays[indices[k]];
        const float tang = p.fwd * t_fwd + p.lat * t_lat;
        if (tang < min_t) min_t = tang;
        if (tang > max_t) max_t = tang;
    }

    const CartesianRay& p_first = rays[indices[0]];
    const CartesianRay& p_last = rays[indices[count - 1U]];
    const float chord_span = std::hypot(p_last.fwd - p_first.fwd, p_last.lat - p_first.lat);
    const float tang_span = std::max(0.0f, max_t - min_t);
    const float ext_fwd = std::max(0.0f, max_fwd - min_fwd);
    const float ext_lat = std::max(0.0f, max_lat - min_lat);

    const float max_span = std::max({tang_span, chord_span, ext_fwd, ext_lat});

    int est_type = 0; // Car / SUV
    if (max_span < 0.90f && (count >= 3U || r_mean <= 20.5f)) {
        est_type = 2; // Pedestrian / Cyclist / Narrow cone
    } else if (max_span >= 5.00f) {
        est_type = 1; // Truck / Bus
    }

    // Shift surface hit radially outward slightly to reflect physical body center vs bumper face
    const float surface_shift = (est_type == 2) ? 0.40f : 0.25f;
    const float center_fwd = mean_fwd + u_fwd * surface_shift;
    const float center_lat = mean_lat + u_lat * surface_shift;

    out.ego_fwd = center_fwd;
    out.ego_lat = center_lat;
    out.world_x = ego_x + center_fwd * sin_h + center_lat * cos_h;
    out.world_z = ego_z + center_fwd * cos_h - center_lat * sin_h;
    out.width = (est_type == 2 || max_span < 0.85f)
        ? std::max(0.45f, max_span)
        : std::max(1.20f, tang_span);
    out.length = (est_type == 2) ? 0.80f : std::max(0.50f, ext_fwd);
    out.range_m = std::hypot(center_fwd, center_lat);
    out.point_count = static_cast<int>(count);
    out.estimated_type = est_type;
}

size_t LidarClusterer::clusterScan(
    const uint16_t* ranges_mm,
    size_t ray_count,
    float ego_x,
    float ego_z,
    float ego_heading,
    std::array<LidarCluster, MAX_CLUSTERS>& out_clusters,
    LidarCluster* out_isolated,
    size_t* out_isolated_count,
    size_t max_isolated
) const {
    if (out_isolated_count != nullptr) {
        *out_isolated_count = 0U;
    }
    if (ranges_mm == nullptr || ray_count == 0U) {
        return 0U;
    }

    const size_t n = std::min(ray_count, MAX_RAYS);
    std::array<CartesianRay, MAX_RAYS> rays{};

    for (size_t i = 0; i < n; ++i) {
        const uint16_t mm = ranges_mm[i];
        if (mm == NO_RETURN_MM) {
            continue;
        }
        const float r = static_cast<float>(mm) * 0.001f;
        if (r < MIN_RANGE_M || r > MAX_RANGE_M) {
            continue;
        }
        rays[i].valid = true;
        rays[i].range_m = r;
        rays[i].fwd = r * cos_lut_[i];
        rays[i].lat = r * sin_lut_[i];
    }

    // Find a circular seam start where a break occurs so objects dead-ahead (0 deg) do not split
    size_t start_idx = 0U;
    for (size_t i = 0; i < n; ++i) {
        const size_t prev = (i + n - 1U) % n;
        if (!isConnected(rays[prev], rays[i])) {
            start_idx = i;
            break;
        }
    }

    const float sin_h = std::sin(ego_heading);
    const float cos_h = std::cos(ego_heading);

    std::array<size_t, MAX_RAYS> cur_indices{};
    size_t cur_count = 0U;
    size_t cluster_count = 0U;
    size_t isolated_count = 0U;

    auto flushCurrent = [&]() {
        if (cur_count >= static_cast<size_t>(MIN_CLUSTER_POINTS)) {
            if (cluster_count < MAX_CLUSTERS) {
                finalizeCluster(
                    rays.data(), cur_indices.data(), cur_count,
                    ego_x, ego_z, sin_h, cos_h, out_clusters[cluster_count++]
                );
            }
        } else if (cur_count == 1U && out_isolated != nullptr && isolated_count < max_isolated) {
            finalizeCluster(
                rays.data(), cur_indices.data(), 1U,
                ego_x, ego_z, sin_h, cos_h, out_isolated[isolated_count++]
            );
        }
        cur_count = 0U;
    };

    for (size_t step = 0; step < n; ++step) {
        const size_t idx = (start_idx + step) % n;
        const CartesianRay& ray = rays[idx];

        if (!ray.valid) {
            flushCurrent();
            continue;
        }

        if (cur_count > 0U) {
            const size_t prev_idx = cur_indices[cur_count - 1U];
            if (!isConnected(rays[prev_idx], ray)) {
                flushCurrent();
            }
        }

        cur_indices[cur_count++] = idx;
    }

    flushCurrent();
    if (out_isolated_count != nullptr) {
        *out_isolated_count = isolated_count;
    }

    return cluster_count;
}

} // namespace perception
} // namespace adas
