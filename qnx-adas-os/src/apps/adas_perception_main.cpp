#include "adas/BlindSpotMonitor.hpp"
#include "adas/ForwardRadar.hpp"
#include "ipc/QnxIpcCommon.hpp"
#include "ipc/QnxIpcMessages.hpp"
#include "perception/KalmanObjectTracker.hpp"
#include "perception/LidarClusterer.hpp"
#include "perception/PerceptionSelfTest.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <vector>

#ifdef __QNXNTO__
#include <sys/dispatch.h>
#include <sys/iomsg.h>
#include <sys/neutrino.h>
#endif

namespace {

std::atomic<bool> g_running{true};

void handleSignal(int) {
    g_running.store(false, std::memory_order_relaxed);
}

void installSignalHandlers() {
    std::signal(SIGPIPE, SIG_IGN);
    struct sigaction sa {};
    sa.sa_handler = handleSignal;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0; // Interrupt blocking MsgReceive cleanly
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
}

#ifdef __QNXNTO__
union PerceptionRecvBuf {
    struct _pulse pulse;
    struct _io_connect io_connect;
    ipc::PerceptionRequestMsg req;
};
#endif

} // namespace

int main(int argc, char* argv[]) {
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--self-test") == 0) {
            return adas::perception::runPerceptionSelfTest();
        }
    }

    installSignalHandlers();
    ipc::setRealtimePriority(22, "adas_perception");

#ifndef __QNXNTO__
    std::fprintf(stderr, "[adas_perception] QNX Neutrino OS required.\n");
    return 1;
#else
    name_attach_t* attach = ipc::attachFixedPriorityChannel(ipc::IPC_NAME_PERCEPTION);
    if (!attach) {
        std::fprintf(stderr, "[adas_perception] name_attach(%s) failed: %s\n",
                     ipc::IPC_NAME_PERCEPTION, std::strerror(errno));
        return 1;
    }

    std::printf("[adas_perception] Attached /dev/name/local/%s (pid=%d, SCHED_FIFO prio=22)\n",
                ipc::IPC_NAME_PERCEPTION, static_cast<int>(getpid()));
    std::fflush(stdout);

    std::atomic<uint64_t> cycle_counter{0};
    ipc::HeartbeatReporter heartbeat(ipc::IpcProcessId::PERCEPTION, 22, g_running, cycle_counter, 50);
    heartbeat.start();

    adas::ForwardRadar forward_radar;
    adas::BlindSpotMonitor bsm;
    adas::perception::LidarClusterer lidar_clusterer;
    adas::perception::KalmanObjectTracker kalman_tracker;

    std::array<adas::perception::LidarCluster, adas::perception::LidarClusterer::MAX_CLUSTERS> clusters{};
    std::array<adas::perception::LidarCluster, adas::perception::LidarClusterer::MAX_CLUSTERS> isolated_pts{};
    std::array<adas::Obstacle, ipc::MAX_IPC_OBSTACLES> tracked_obs{};
    std::vector<adas::Obstacle> obstacles;
    obstacles.reserve(ipc::MAX_IPC_OBSTACLES);
    adas::VehicleState ego{};

    bool has_prev_frame = false;
    uint64_t prev_seq = 0;
    float prev_ego_x = 0.0f;
    float prev_ego_z = 0.0f;
    uint8_t prev_has_lidar = 0U;

    PerceptionRecvBuf buf{};
    struct _msg_info info {};

    while (g_running.load(std::memory_order_relaxed)) {
        rcvid_t rcvid = MsgReceive(attach->chid, &buf, sizeof(buf), &info);
        if (rcvid < 0) {
            if (errno == EINTR) {
                continue;
            }
            std::fprintf(stderr, "[adas_perception] MsgReceive error: %s\n", std::strerror(errno));
            break;
        }

        if (ipc::handleSystemIpcMessage(rcvid, buf.pulse)) {
            continue;
        }

        if (buf.req.hdr.type == ipc::MSG_PERCEPTION_REQ) {
            if (static_cast<size_t>(info.srcmsglen) < sizeof(ipc::PerceptionRequestMsg)) {
                MsgError(rcvid, EMSGSIZE);
                continue;
            }

            ipc::fromIpcVehicleState(buf.req.ego, ego);
            const uint32_t in_count = std::min(buf.req.obstacle_count, ipc::MAX_IPC_OBSTACLES);
            obstacles.clear();

            uint8_t tracked_object_count = 0U;

            if (buf.req.has_lidar != 0U) {
                const bool teleported = !has_prev_frame ||
                                        (prev_has_lidar == 0U) ||
                                        (ego.seq <= prev_seq) ||
                                        (std::hypot(ego.x - prev_ego_x, ego.z - prev_ego_z) > 15.0f);
                if (buf.req.reset_tracker != 0U || teleported) {
                    kalman_tracker.reset();
                }

                size_t n_isolated = 0U;
                const size_t n_clusters = lidar_clusterer.clusterScan(
                    buf.req.lidar_ranges_mm,
                    buf.req.lidar_ray_count,
                    ego.x,
                    ego.z,
                    ego.heading,
                    clusters,
                    isolated_pts.data(),
                    &n_isolated,
                    isolated_pts.size()
                );
                kalman_tracker.update(clusters.data(), n_clusters, buf.req.dt, isolated_pts.data(), n_isolated);

                const size_t n_tracked = kalman_tracker.extractObstacles(
                    ego.heading,
                    tracked_obs.data(),
                    ipc::MAX_IPC_OBSTACLES
                );
                tracked_object_count = static_cast<uint8_t>(std::min<size_t>(n_tracked, 255U));

                for (size_t i = 0; i < n_tracked; ++i) {
                    obstacles.push_back(tracked_obs[i]);
                }

                // Append V2I/camera traffic light stop lines (obs_type == 3)
                for (uint32_t i = 0; i < in_count && obstacles.size() < ipc::MAX_IPC_OBSTACLES; ++i) {
                    if (buf.req.obstacles[i].type == 3) {
                        adas::Obstacle o;
                        ipc::fromIpcObstacle(buf.req.obstacles[i], o);
                        obstacles.push_back(o);
                    }
                }
            } else {
                for (uint32_t i = 0; i < in_count; ++i) {
                    adas::Obstacle o;
                    ipc::fromIpcObstacle(buf.req.obstacles[i], o);
                    obstacles.push_back(o);
                }
                tracked_object_count = static_cast<uint8_t>(std::min<uint32_t>(in_count, 255U));
            }

            has_prev_frame = true;
            prev_seq = ego.seq;
            prev_ego_x = ego.x;
            prev_ego_z = ego.z;
            prev_has_lidar = buf.req.has_lidar;

            const adas::ForwardScanResult fwd = forward_radar.scan(ego, obstacles);
            const adas::BlindSpotResult bsm_res = bsm.scan(ego, obstacles);

            ipc::PerceptionReplyMsg rep{};
            rep.hdr.type = ipc::MSG_PERCEPTION_REQ;
            rep.hdr.subtype = 0;
            const uint32_t out_count = static_cast<uint32_t>(
                std::min<size_t>(obstacles.size(), ipc::MAX_IPC_OBSTACLES)
            );
            rep.tracked_obstacle_count = out_count;
            for (uint32_t i = 0; i < out_count; ++i) {
                ipc::toIpcObstacle(obstacles[i], rep.tracked_obstacles[i]);
            }

            rep.result.lead_distance = fwd.lead_distance;
            rep.result.lead_rel_speed = fwd.lead_rel_speed;
            rep.result.lead_lat = fwd.lead_lat;
            rep.result.time_to_collision = fwd.time_to_collision;
            rep.result.pedestrian_ahead = fwd.pedestrian_ahead ? 1 : 0;
            rep.result.is_lead_stop_line = fwd.is_lead_stop_line ? 1 : 0;
            rep.result.left_bsm = bsm_res.left_bsm ? 1 : 0;
            rep.result.right_bsm = bsm_res.right_bsm ? 1 : 0;
            rep.result.lead_type = fwd.lead_type;
            rep.result.obstacle_count = out_count;
            rep.result.ack_seq = ego.seq;
            rep.result.valid = 1;
            rep.result.tracked_object_count = tracked_object_count;

            MsgReply(rcvid, EOK, &rep, sizeof(rep));
            cycle_counter.fetch_add(1, std::memory_order_relaxed);
        } else {
            MsgError(rcvid, ENOSYS);
        }
    }

    g_running.store(false, std::memory_order_relaxed);
    heartbeat.stop();
    ipc::detachFixedPriorityChannel(attach);
    return 0;
#endif
}
