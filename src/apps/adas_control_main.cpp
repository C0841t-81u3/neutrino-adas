#include "adas/BehaviorPlanner.hpp"
#include "adas/JerkLimiter.hpp"
#include "adas/LateralController.hpp"
#include "adas/LongitudinalController.hpp"
#include "adas/SignalActuatorManager.hpp"
#include "ipc/QnxIpcCommon.hpp"
#include "ipc/QnxIpcMessages.hpp"
#include <algorithm>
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
union ControlRecvBuf {
    struct _pulse pulse;
    struct _io_connect io_connect;
    ipc::ControlRequestMsg req;
};
#endif

} // namespace

int main() {
    installSignalHandlers();
    ipc::setRealtimePriority(20, "adas_control");

#ifndef __QNXNTO__
    std::fprintf(stderr, "[adas_control] QNX Neutrino OS required.\n");
    return 1;
#else
    name_attach_t* attach = ipc::attachFixedPriorityChannel(ipc::IPC_NAME_CONTROL);
    if (!attach) {
        std::fprintf(stderr, "[adas_control] name_attach(%s) failed: %s\n",
                     ipc::IPC_NAME_CONTROL, std::strerror(errno));
        return 1;
    }

    std::printf("[adas_control] Attached /dev/name/local/%s (pid=%d, SCHED_FIFO prio=20)\n",
                ipc::IPC_NAME_CONTROL, static_cast<int>(getpid()));
    std::fflush(stdout);

    std::atomic<uint64_t> cycle_counter{0};
    ipc::HeartbeatReporter heartbeat(ipc::IpcProcessId::CONTROL, 20, g_running, cycle_counter, 50);
    heartbeat.start();

    adas::AdasConfig config;
    adas::DriveProfile current_profile = config.profile;
    adas::LongitudinalController longitudinal_ctrl(config);
    adas::LateralController lateral_ctrl(config);
    adas::SignalActuatorManager signal_mgr;
    adas::BehaviorPlanner behavior_planner(config);
    adas::JerkLimiter jerk_limiter(config);

    std::vector<adas::Obstacle> obstacles;
    obstacles.reserve(ipc::MAX_IPC_OBSTACLES);
    adas::VehicleState ego{};
    bool first_frame = true;

    ControlRecvBuf buf{};
    struct _msg_info info {};

    while (g_running.load(std::memory_order_relaxed)) {
        rcvid_t rcvid = MsgReceive(attach->chid, &buf, sizeof(buf), &info);
        if (rcvid < 0) {
            if (errno == EINTR) {
                continue;
            }
            std::fprintf(stderr, "[adas_control] MsgReceive error: %s\n", std::strerror(errno));
            break;
        }

        if (ipc::handleSystemIpcMessage(rcvid, buf.pulse)) {
            continue;
        }

        if (buf.req.hdr.type == ipc::MSG_CONTROL_REQ) {
            if (static_cast<size_t>(info.srcmsglen) < sizeof(ipc::ControlRequestMsg)) {
                MsgError(rcvid, EMSGSIZE);
                continue;
            }

            if (buf.req.reset_controller != 0) {
                longitudinal_ctrl.reset();
                lateral_ctrl.reset();
                signal_mgr.reset();
                behavior_planner.reset();
                jerk_limiter.reset();
                current_profile = adas::DriveProfile::STANDARD;
                config.applyProfile(current_profile);
                longitudinal_ctrl.setConfig(config);
                lateral_ctrl.setConfig(config);
                behavior_planner.setConfig(config);
                jerk_limiter.setConfig(config);
                first_frame = true;
            }

            ipc::fromIpcVehicleState(buf.req.ego, ego);
            const uint32_t count = std::min(buf.req.obstacle_count, ipc::MAX_IPC_OBSTACLES);
            obstacles.clear();
            for (uint32_t i = 0; i < count; ++i) {
                adas::Obstacle o;
                ipc::fromIpcObstacle(buf.req.obstacles[i], o);
                obstacles.push_back(o);
            }

            const float dt = (buf.req.dt > 0.001f && buf.req.dt < 0.1f) ? buf.req.dt : 0.016f;

            if (first_frame) {
                first_frame = false;
                if (ego.current_lane >= 0 && ego.current_lane <= 2) {
                    behavior_planner.setDesiredLane(ego.current_lane);
                    lateral_ctrl.setDesiredLane(ego.current_lane);
                }
            }

            // 0. Dynamic Drive Profile Tuning (CHILL / STANDARD / HURRY)
            if (ego.drive_profile != current_profile) {
                current_profile = ego.drive_profile;
                config.applyProfile(current_profile);
                longitudinal_ctrl.setConfig(config);
                lateral_ctrl.setConfig(config);
                behavior_planner.setConfig(config);
                jerk_limiter.setConfig(config);
            }

            // 1. Update signal clock and timers
            signal_mgr.updateTimers(dt);

            // 2. Unpack PerceptionResult from adas_perception
            adas::ForwardScanResult fwd;
            fwd.lead_distance = buf.req.perception.lead_distance;
            fwd.lead_rel_speed = buf.req.perception.lead_rel_speed;
            fwd.lead_lat = buf.req.perception.lead_lat;
            fwd.time_to_collision = buf.req.perception.time_to_collision;
            fwd.pedestrian_ahead = (buf.req.perception.pedestrian_ahead != 0);
            fwd.is_lead_stop_line = (buf.req.perception.is_lead_stop_line != 0);
            fwd.lead_type = buf.req.perception.lead_type;

            adas::BlindSpotResult bsm;
            bsm.left_bsm = (buf.req.perception.left_bsm != 0);
            bsm.right_bsm = (buf.req.perception.right_bsm != 0);

            // 3. Human-Like Behavior Planner
            const adas::BehaviorDecision plan = behavior_planner.plan(ego, fwd, bsm, obstacles, dt);

            // 4. Lateral control with in-lane lateral nudge and pre-turn positioning
            const adas::LateralOutput lat = lateral_ctrl.step(
                ego, fwd, bsm, dt, plan.target_lane, plan.lateral_nudge
            );

            // 5. Longitudinal control with predictive cornering limit & intersection creep
            const adas::LongitudinalOutput lon = longitudinal_ctrl.step(
                ego, fwd, dt, plan.speed_limit_override
            );

            // 6. S-Curve Jerk Limiting (100% bypass on AEB)
            float final_throttle = 0.0f;
            float final_brake = 0.0f;
            float final_steer = 0.0f;
            jerk_limiter.process(
                lon.throttle, lon.brake, lat.steer_cmd, lon.mode, dt,
                final_throttle, final_brake, final_steer
            );

            // 7. Arbitrate hazard and horn actuators
            const bool hazard = lat.hazard || lon.hazard;
            const bool horn = lat.horn || lon.horn;
            if (lat.horn_timer > 0.0f) {
                signal_mgr.triggerHorn(lat.horn_timer);
            }
            if (lon.horn_timer > 0.0f) {
                signal_mgr.triggerHorn(lon.horn_timer);
            }

            // 8. Actuator and light signal synthesis
            bool lane_change_sig_active = lat.lane_change_active || plan.lane_change_blinker;
            int lane_change_dir = plan.lane_change_direction;
            if (lane_change_dir == 0 && lat.lane_change_active) {
                lane_change_dir = (lat.desired_lane < ego.current_lane)
                    ? -1
                    : ((lat.desired_lane > ego.current_lane) ? 1 : 0);
            }
            if (!lat.lane_change_active && !plan.lane_change_blinker &&
                std::abs(lat.lateral_error) <= 0.25f && ego.current_lane == lat.desired_lane) {
                lane_change_sig_active = false;
                lane_change_dir = 0;
            }

            const adas::SignalOutput sig = signal_mgr.computeSignals(
                hazard, horn, lane_change_sig_active, lat.lateral_error,
                final_brake, ego.turn_signal_hint, lane_change_dir
            );

            // 9. Assemble flat ControlReplyMsg
            ipc::ControlReplyMsg rep{};
            rep.hdr.type = ipc::MSG_CONTROL_REQ;
            rep.hdr.subtype = 0;
            rep.valid = 1;

            ipc::IpcAdasOutput& out = rep.output;
            out.throttle = final_throttle;
            out.brake = final_brake;
            out.steer_cmd = final_steer;
            out.left_turn_signal = sig.left_turn_signal ? 1 : 0;
            out.right_turn_signal = sig.right_turn_signal ? 1 : 0;
            out.hazard_lights = sig.hazard_lights ? 1 : 0;
            out.horn_active = sig.horn_active ? 1 : 0;
            out.brake_lights = sig.brake_lights ? 1 : 0;
            out.left_mirror_blind_spot = bsm.left_bsm ? 1 : 0;
            out.right_mirror_blind_spot = bsm.right_bsm ? 1 : 0;
            out.watchdog_ok = 1;
            out.drive_mode = static_cast<int32_t>(lon.mode);
            out.drive_profile = static_cast<int32_t>(ego.drive_profile);
            out.lateral_nudge = plan.lateral_nudge;
            out.lead_distance = fwd.lead_distance;
            out.lead_rel_speed = fwd.lead_rel_speed;
            out.time_to_collision = fwd.time_to_collision;
            out.ack_seq = ego.seq;

            const std::string* status_src = &lon.status_message;
            if (!lat.bsm_status_message.empty() &&
                lon.mode != adas::DriveMode::AEB_EMERGENCY &&
                lon.mode != adas::DriveMode::STOPPED) {
                status_src = &lat.bsm_status_message;
            } else if (!plan.behavior_status.empty() &&
                       lon.mode != adas::DriveMode::AEB_EMERGENCY &&
                       lon.mode != adas::DriveMode::STOPPED) {
                status_src = &plan.behavior_status;
            }
            std::snprintf(out.status_message, sizeof(out.status_message), "%s", status_src->c_str());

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
