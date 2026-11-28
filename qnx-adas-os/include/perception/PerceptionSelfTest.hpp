#pragma once

namespace adas {
namespace perception {

/// Execute C++ self-tests for LidarClusterer and KalmanObjectTracker.
/// Returns 0 on pass, non-zero on failure.
int runPerceptionSelfTest();

} // namespace perception
} // namespace adas
