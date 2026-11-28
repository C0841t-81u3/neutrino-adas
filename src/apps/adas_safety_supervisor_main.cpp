#include "ipc/QnxIpcCommon.hpp"
#include "ipc/QnxIpcMessages.hpp"
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <limits.h>
#include <pthread.h>
#include <spawn.h>
#include <string>
#include <sys/wait.h>
#include <unistd.h>

#ifdef __QNXNTO__
#include <sys/dispatch.h>
#include <sys/iomsg.h>
#include <sys/netmgr.h>
#include <sys/neutrino.h>
#endif

extern char** environ;

namespace {

constexpr uint64_t HEARTBEAT_TIMEOUT_NS = 230000000ULL;   // <= 250 ms deadline (with 10 ms tick)
constexpr uint64_t RECOVERY_HOLD_NS     = 180000000ULL;   // 180 ms Safe Fail-Stop latch
constexpr uint64_t WATCHDOG_PERIOD_NS   = 10000000ULL;    // 10 ms supervisor poll tick

struct SupervisedChild {
    ipc::IpcProcessId id;
    const char* name;
    const char* ipc_path;
    int sched_prio;
    bool critical_for_driving;
    pid_t pid;
    bool alive;
    bool heartbeat_seen;
    uint64_t spawn_time_ns;
    uint64_t last_heartbeat_ns;
    uint64_t last_cycle_count;
    uint32_t restart_count;
    std::string exe_path;
};

#ifdef __QNXNTO__
union SupervisorRecvBuf {
    struct _pulse pulse;
    struct _io_connect io_connect;
    ipc::SafetyVetRequestMsg vet_req;
    ipc::HeartbeatMsg hb_req;
};

struct SignalMonitorCtx {
    int self_coid;
    sigset_t wait_set;
    std::atomic<bool>* running;
};

void* signalMonitorEntry(void* arg) {
    ipc::setRealtimePriority(28, "adas_safety_supervisor_sig");
    auto* ctx = static_cast<SignalMonitorCtx*>(arg);
    while (ctx->running->load(std::memory_order_relaxed)) {
        siginfo_t si {};
        int sig = sigwaitinfo(&ctx->wait_set, &si);
        if (sig < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }
        if (sig == SIGCHLD) {
            MsgSendPulse(ctx->self_coid, 28, ipc::PULSE_CHILD_EXIT, 0);
        } else if (sig == SIGINT || sig == SIGTERM) {
            MsgSendPulse(ctx->self_coid, 28, ipc::PULSE_SHUTDOWN, sig);
            break;
        }
    }
    return nullptr;
}
#endif

std::string resolveSelfDir(const char* argv0) {
    char buf[PATH_MAX];
#ifdef __QNXNTO__
    int fd = open("/proc/self/exefile", O_RDONLY);
    if (fd >= 0) {
        ssize_t n = read(fd, buf, sizeof(buf) - 1);
        close(fd);
        if (n > 0) {
            buf[n] = '\0';
            // Strip any trailing newline or NUL
            for (ssize_t i = 0; i < n; ++i) {
                if (buf[i] == '\n' || buf[i] == '\r') {
                    buf[i] = '\0';
                    break;
                }
            }
            std::string p(buf);
            size_t slash = p.rfind('/');
            if (slash != std::string::npos) {
                return (slash == 0) ? "/" : p.substr(0, slash);
            }
        }
    }
#endif
    if (argv0 && realpath(argv0, buf) != nullptr) {
        std::string p(buf);
        size_t slash = p.rfind('/');
        if (slash != std::string::npos) {
            return (slash == 0) ? "/" : p.substr(0, slash);
        }
    }
    if (argv0) {
        std::string p(argv0);
        size_t slash = p.rfind('/');
        if (slash != std::string::npos) {
            return (slash == 0) ? "/" : p.substr(0, slash);
        }
    }
    return ".";
}

bool spawnChild(SupervisedChild& child, const char* gateway_port_str) {
    posix_spawnattr_t attr;
    posix_spawnattr_init(&attr);

    short flags = POSIX_SPAWN_SETSCHEDULER | POSIX_SPAWN_SETSCHEDPARAM |
                  POSIX_SPAWN_SETSIGMASK | POSIX_SPAWN_SETSIGDEF;
    posix_spawnattr_setflags(&attr, flags);

    posix_spawnattr_setschedpolicy(&attr, SCHED_FIFO);
    struct sched_param sp {};
    sp.sched_priority = child.sched_prio;
    posix_spawnattr_setschedparam(&attr, &sp);

    sigset_t empty_mask;
    sigemptyset(&empty_mask);
    posix_spawnattr_setsigmask(&attr, &empty_mask);

    sigset_t def_sigs;
    sigemptyset(&def_sigs);
    sigaddset(&def_sigs, SIGINT);
    sigaddset(&def_sigs, SIGTERM);
    sigaddset(&def_sigs, SIGCHLD);
    posix_spawnattr_setsigdefault(&attr, &def_sigs);

    char arg0[PATH_MAX];
    std::snprintf(arg0, sizeof(arg0), "%s", child.exe_path.c_str());

    pid_t pid = -1;
    int rc = 0;
    if (child.id == ipc::IpcProcessId::GATEWAY) {
        char flag_port[] = "--port";
        char port_arg[16];
        std::snprintf(port_arg, sizeof(port_arg), "%s", gateway_port_str);
        char* argv_gw[] = {arg0, flag_port, port_arg, nullptr};
        rc = posix_spawn(&pid, child.exe_path.c_str(), nullptr, &attr, argv_gw, environ);
    } else {
        char* argv_std[] = {arg0, nullptr};
        rc = posix_spawn(&pid, child.exe_path.c_str(), nullptr, &attr, argv_std, environ);
    }

    posix_spawnattr_destroy(&attr);

    if (rc != 0) {
        std::fprintf(stderr, "[adas_safety_supervisor] posix_spawn(%s) failed: %s\n",
                     child.exe_path.c_str(), std::strerror(rc));
        child.pid = -1;
        child.alive = false;
        return false;
    }

    const uint64_t now = ipc::monotonicNowNs();
    child.pid = pid;
    child.alive = true;
    child.heartbeat_seen = false;
    child.spawn_time_ns = now;
    child.last_heartbeat_ns = now;
    child.last_cycle_count = 0;

    std::printf("[adas_safety_supervisor] Spawned %s (pid=%d, SCHED_FIFO prio=%d, restarts=%u)\n",
                child.name, static_cast<int>(pid), child.sched_prio, child.restart_count);
    std::fflush(stdout);
    return true;
}

int childIndexFromId(uint32_t proc_id) {
    switch (static_cast<ipc::IpcProcessId>(proc_id)) {
        case ipc::IpcProcessId::PERCEPTION: return 0;
        case ipc::IpcProcessId::CONTROL:    return 1;
        case ipc::IpcProcessId::GATEWAY:    return 2;
        default:                            return -1;
    }
}

void reapAndRespawn(SupervisedChild children[3],
                    int num_to_manage,
                    const char* gateway_port_str,
                    uint64_t now_ns,
                    uint64_t& fault_hold_until_ns,
                    bool allow_respawn) {
    while (true) {
        int status = 0;
        pid_t dead = waitpid(-1, &status, WNOHANG);
        if (dead <= 0) {
            break;
        }
        for (int i = 0; i < num_to_manage; ++i) {
            if (children[i].pid == dead) {
                const int sig = WIFSIGNALED(status) ? WTERMSIG(status) : 0;
                const int code = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
                std::fprintf(stderr,
                             "[adas_safety_supervisor] FAULT: %s (pid=%d) exited (sig=%d, code=%d)\n",
                             children[i].name, static_cast<int>(dead), sig, code);
                std::fflush(stderr);

                children[i].pid = -1;
                children[i].alive = false;
                children[i].heartbeat_seen = false;

                if (children[i].critical_for_driving) {
                    fault_hold_until_ns = std::max(fault_hold_until_ns, now_ns + RECOVERY_HOLD_NS);
                }
                if (allow_respawn) {
                    children[i].restart_count += 1;
                    spawnChild(children[i], gateway_port_str);
                }
                break;
            }
        }
    }
}

void checkHeartbeats(SupervisedChild children[3],
                     int num_to_manage,
                     const char* gateway_port_str,
                     uint64_t now_ns,
                     uint64_t& fault_hold_until_ns,
                     bool allow_respawn) {
    for (int i = 0; i < num_to_manage; ++i) {
        if (!children[i].alive || children[i].pid <= 0) {
            if (allow_respawn) {
                children[i].restart_count += 1;
                spawnChild(children[i], gateway_port_str);
            }
            continue;
        }
        const uint64_t ref_ns = children[i].heartbeat_seen
            ? children[i].last_heartbeat_ns
            : children[i].spawn_time_ns;
        if (now_ns > ref_ns && (now_ns - ref_ns) > HEARTBEAT_TIMEOUT_NS) {
            const uint64_t age_ms = (now_ns - ref_ns) / 1000000ULL;
            std::fprintf(stderr,
                         "[adas_safety_supervisor] HEARTBEAT TIMEOUT: %s (pid=%d) silent for %llu ms\n",
                         children[i].name, static_cast<int>(children[i].pid),
                         static_cast<unsigned long long>(age_ms));
            std::fflush(stderr);

            kill(children[i].pid, SIGKILL);
            int status = 0;
            waitpid(children[i].pid, &status, 0);

            children[i].pid = -1;
            children[i].alive = false;
            children[i].heartbeat_seen = false;

            if (children[i].critical_for_driving) {
                fault_hold_until_ns = std::max(fault_hold_until_ns, now_ns + RECOVERY_HOLD_NS);
            }
            if (allow_respawn) {
                children[i].restart_count += 1;
                spawnChild(children[i], gateway_port_str);
            }
        }
    }
}

bool isChildHealthy(const SupervisedChild& child, uint64_t now_ns) {
    if (!child.alive || child.pid <= 0 || !child.heartbeat_seen) {
        return false;
    }
    return (now_ns >= child.last_heartbeat_ns) &&
           ((now_ns - child.last_heartbeat_ns) <= HEARTBEAT_TIMEOUT_NS);
}

void vetOutputCommands(const ipc::SafetyVetRequestMsg& req,
                       ipc::SafetyVetReplyMsg& rep,
                       bool system_healthy) {
    rep.hdr.type = ipc::MSG_SAFETY_VET_REQ;
    rep.hdr.subtype = 0;

    if (!system_healthy || req.perception_ok == 0 || req.control_ok == 0) {
        ipc::setSafeFailStopOutput(
            rep.vetted,
            req.ego.seq,
            static_cast<int32_t>(req.ego.drive_profile),
            "QNX SUPERVISOR: Process Fault - Safe Stop & Hot Restart"
        );
        rep.safe_fail_stop_active = 1;
        rep.clamped = 1;
        rep.supervisor_healthy = 0;
        return;
    }

    rep.vetted = req.proposed;
    rep.safe_fail_stop_active = 0;
    rep.clamped = 0;
    rep.supervisor_healthy = 1;

    auto sanitizeRange = [&](float& val, float lo, float hi, float fallback) {
        if (!std::isfinite(val)) {
            val = fallback;
            rep.clamped = 1;
        } else if (val < lo) {
            val = lo;
            rep.clamped = 1;
        } else if (val > hi) {
            val = hi;
            rep.clamped = 1;
        }
    };

    // 1. Validate / clamp NaN and out-of-range actuator commands
    sanitizeRange(rep.vetted.throttle, 0.0f, 1.0f, 0.0f);
    sanitizeRange(rep.vetted.brake, 0.0f, 1.0f, 1.0f);
    sanitizeRange(rep.vetted.steer_cmd, -1.0f, 1.0f, 0.0f);
    sanitizeRange(rep.vetted.lateral_nudge, -0.45f, 0.45f, 0.0f);

    if (!std::isfinite(rep.vetted.lead_distance)) {
        rep.vetted.lead_distance = 999.0f;
        rep.clamped = 1;
    }
    if (!std::isfinite(rep.vetted.lead_rel_speed)) {
        rep.vetted.lead_rel_speed = 0.0f;
        rep.clamped = 1;
    }
    if (!std::isfinite(rep.vetted.time_to_collision)) {
        rep.vetted.time_to_collision = 999.0f;
        rep.clamped = 1;
    }

    // Never allow simultaneous throttle and active braking
    if (rep.vetted.brake > 0.05f && rep.vetted.throttle > 0.0f) {
        rep.vetted.throttle = 0.0f;
        rep.clamped = 1;
    }

    if (rep.vetted.drive_mode < 0 || rep.vetted.drive_mode > 6) {
        rep.vetted.drive_mode = static_cast<int32_t>(adas::DriveMode::CRUISING);
        rep.clamped = 1;
    }
    if (rep.vetted.drive_profile < 0 || rep.vetted.drive_profile > 2) {
        rep.vetted.drive_profile = static_cast<int32_t>(adas::DriveProfile::STANDARD);
        rep.clamped = 1;
    }

    // 2. Independent AEB safety bound verification against perception result
    if (req.perception.valid != 0 && req.perception.is_lead_stop_line == 0) {
        const float closing_speed = -req.perception.lead_rel_speed;
        const bool imminence_gap = (req.perception.lead_distance < 4.5f && closing_speed > 0.8f);
        const bool imminence_ped = (req.perception.pedestrian_ahead != 0 && req.perception.lead_distance < 12.0f);
        const bool imminence_ttc = (req.perception.time_to_collision < 1.05f &&
                                    closing_speed > 3.5f &&
                                    std::abs(req.perception.lead_lat) < 1.25f);

        if ((imminence_gap || imminence_ped || imminence_ttc) &&
            (rep.vetted.throttle > 0.05f || rep.vetted.brake < 0.80f)) {
            rep.vetted.throttle = 0.0f;
            rep.vetted.brake = 1.0f;
            rep.vetted.brake_lights = 1;
            rep.vetted.hazard_lights = 1;
            rep.vetted.horn_active = 1;
            rep.vetted.drive_mode = static_cast<int32_t>(adas::DriveMode::AEB_EMERGENCY);
            std::snprintf(rep.vetted.status_message, sizeof(rep.vetted.status_message),
                          "QNX SUPERVISOR: Independent AEB Safety Override!");
            rep.clamped = 1;
        }
    }

    // 3. Independent BSM safety bound enforcement
    rep.vetted.left_mirror_blind_spot = req.perception.left_bsm;
    rep.vetted.right_mirror_blind_spot = req.perception.right_bsm;

    if (req.ego.target_lane < req.ego.current_lane && req.perception.left_bsm != 0) {
        if (rep.vetted.steer_cmd < 0.0f) {
            rep.vetted.steer_cmd = 0.0f;
            rep.clamped = 1;
        }
        rep.vetted.hazard_lights = 1;
        rep.vetted.horn_active = 1;
        std::snprintf(rep.vetted.status_message, sizeof(rep.vetted.status_message),
                      "QNX SUPERVISOR: BSM Left Bound Enforced - Lane Change Blocked");
    } else if (req.ego.target_lane > req.ego.current_lane && req.perception.right_bsm != 0) {
        if (rep.vetted.steer_cmd > 0.0f) {
            rep.vetted.steer_cmd = 0.0f;
            rep.clamped = 1;
        }
        rep.vetted.hazard_lights = 1;
        rep.vetted.horn_active = 1;
        std::snprintf(rep.vetted.status_message, sizeof(rep.vetted.status_message),
                      "QNX SUPERVISOR: BSM Right Bound Enforced - Lane Change Blocked");
    }

    if (rep.vetted.brake > 0.15f) {
        rep.vetted.brake_lights = 1;
    }
    rep.vetted.ack_seq = req.ego.seq;
    rep.vetted.watchdog_ok = 1;
}

} // namespace

int main(int argc, char* argv[]) {
    int port = 9090;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            port = std::atoi(argv[++i]);
        }
    }
    if (port <= 0 || port > 65535) {
        port = 9090;
    }
    char port_str[16];
    std::snprintf(port_str, sizeof(port_str), "%d", port);

    std::signal(SIGPIPE, SIG_IGN);
    ipc::setRealtimePriority(28, "adas_safety_supervisor");

#ifndef __QNXNTO__
    (void)port_str;
    std::fprintf(stderr, "[adas_safety_supervisor] QNX Neutrino OS required.\n");
    return 1;
#else
    // Block SIGCHLD, SIGINT, SIGTERM before creating threads so signalMonitorEntry handles them cleanly
    sigset_t sigset;
    sigemptyset(&sigset);
    sigaddset(&sigset, SIGCHLD);
    sigaddset(&sigset, SIGINT);
    sigaddset(&sigset, SIGTERM);
    pthread_sigmask(SIG_BLOCK, &sigset, nullptr);

    name_attach_t* attach = ipc::attachFixedPriorityChannel(ipc::IPC_NAME_SAFETY);
    if (!attach) {
        std::fprintf(stderr, "[adas_safety_supervisor] name_attach(%s) failed: %s\n",
                     ipc::IPC_NAME_SAFETY, std::strerror(errno));
        return 1;
    }

    const int self_coid = ConnectAttach(ND_LOCAL_NODE, 0, attach->chid, _NTO_SIDE_CHANNEL, 0);
    if (self_coid < 0) {
        std::fprintf(stderr, "[adas_safety_supervisor] ConnectAttach failed: %s\n", std::strerror(errno));
        name_detach(attach, 0);
        return 1;
    }

    std::printf("[adas_safety_supervisor] Attached /dev/name/local/%s (pid=%d, SCHED_FIFO prio=28)\n",
                ipc::IPC_NAME_SAFETY, static_cast<int>(getpid()));
    std::fflush(stdout);

    std::atomic<bool> running{true};
    SignalMonitorCtx sig_ctx{self_coid, sigset, &running};
    pthread_t sig_thread{};
    pthread_create(&sig_thread, nullptr, signalMonitorEntry, &sig_ctx);

    // Periodic 25 ms watchdog timer pulse
    timer_t watchdog_timer{};
    struct sigevent timer_ev {};
    SIGEV_PULSE_INIT(&timer_ev, self_coid, 28, ipc::PULSE_WATCHDOG_TICK, 0);
    if (timer_create(CLOCK_MONOTONIC, &timer_ev, &watchdog_timer) == 0) {
        struct itimerspec its {};
        its.it_value.tv_nsec = WATCHDOG_PERIOD_NS;
        its.it_interval.tv_nsec = WATCHDOG_PERIOD_NS;
        timer_settime(watchdog_timer, 0, &its, nullptr);
    }

    const std::string bin_dir = resolveSelfDir(argc > 0 ? argv[0] : nullptr);
    SupervisedChild children[3] = {
        {ipc::IpcProcessId::PERCEPTION, "adas_perception", "/dev/name/local/adas/perception", 22, true, -1, false, false, 0, 0, 0, 0, bin_dir + "/adas_perception"},
        {ipc::IpcProcessId::CONTROL,    "adas_control",    "/dev/name/local/adas/control",    20, true, -1, false, false, 0, 0, 0, 0, bin_dir + "/adas_control"},
        {ipc::IpcProcessId::GATEWAY,    "adas_gateway",    nullptr,                           18, false, -1, false, false, 0, 0, 0, 0, bin_dir + "/adas_gateway"}
    };

    // Launch perception & control first and wait briefly until their channels + initial heartbeats are live
    spawnChild(children[0], port_str);
    spawnChild(children[1], port_str);

    const uint64_t boot_deadline_ns = ipc::monotonicNowNs() + 2000000000ULL;
    uint64_t fault_hold_until_ns = 0;
    bool gateway_launched = false;

    auto tryLaunchGateway = [&]() {
        if (!gateway_launched &&
            children[0].heartbeat_seen && children[1].heartbeat_seen &&
            access(children[0].ipc_path, F_OK) == 0 &&
            access(children[1].ipc_path, F_OK) == 0) {
            spawnChild(children[2], port_str);
            gateway_launched = true;
        }
    };

    SupervisorRecvBuf buf{};
    struct _msg_info info {};

    while (running.load(std::memory_order_relaxed)) {
        if (!gateway_launched) {
            tryLaunchGateway();
            if (!gateway_launched && ipc::monotonicNowNs() >= boot_deadline_ns) {
                spawnChild(children[2], port_str);
                gateway_launched = true;
            }
        }

        rcvid_t rcvid = MsgReceive(attach->chid, &buf, sizeof(buf), &info);
        if (rcvid < 0) {
            if (errno == EINTR) {
                continue;
            }
            std::fprintf(stderr, "[adas_safety_supervisor] MsgReceive error: %s\n", std::strerror(errno));
            break;
        }

        const uint64_t now_ns = ipc::monotonicNowNs();

        if (rcvid == 0) {
            if (buf.pulse.code == ipc::PULSE_SHUTDOWN) {
                running.store(false, std::memory_order_relaxed);
                break;
            }
            if (buf.pulse.code == ipc::PULSE_CHILD_EXIT) {
                reapAndRespawn(children, gateway_launched ? 3 : 2, port_str, now_ns, fault_hold_until_ns, true);
                continue;
            }
            if (buf.pulse.code == ipc::PULSE_WATCHDOG_TICK) {
                const int active_count = gateway_launched ? 3 : 2;
                reapAndRespawn(children, active_count, port_str, now_ns, fault_hold_until_ns, true);
                checkHeartbeats(children, active_count, port_str, now_ns, fault_hold_until_ns, true);
                continue;
            }
            ipc::handleSystemIpcMessage(rcvid, buf.pulse);
            continue;
        }

        if (ipc::handleSystemIpcMessage(rcvid, buf.pulse)) {
            continue;
        }

        if (buf.hb_req.hdr.type == ipc::MSG_HEARTBEAT) {
            if (static_cast<size_t>(info.srcmsglen) < sizeof(ipc::HeartbeatMsg)) {
                MsgError(rcvid, EMSGSIZE);
                continue;
            }
            const int idx = childIndexFromId(buf.hb_req.process_id);
            if (idx >= 0 && children[idx].pid == static_cast<pid_t>(buf.hb_req.pid)) {
                children[idx].last_heartbeat_ns = now_ns;
                children[idx].last_cycle_count = buf.hb_req.cycle_count;
                children[idx].heartbeat_seen = true;
            }
            ipc::HeartbeatReplyMsg rep{};
            rep.hdr.type = ipc::MSG_HEARTBEAT;
            rep.ack = 1;
            rep.shutdown_requested = running.load(std::memory_order_relaxed) ? 0 : 1;
            MsgReply(rcvid, EOK, &rep, sizeof(rep));
        } else if (buf.vet_req.hdr.type == ipc::MSG_SAFETY_VET_REQ) {
            if (static_cast<size_t>(info.srcmsglen) < sizeof(ipc::SafetyVetRequestMsg)) {
                MsgError(rcvid, EMSGSIZE);
                continue;
            }

            if (buf.vet_req.perception_ok == 0 || buf.vet_req.control_ok == 0) {
                reapAndRespawn(children, gateway_launched ? 3 : 2, port_str, now_ns, fault_hold_until_ns, true);
                fault_hold_until_ns = std::max(fault_hold_until_ns, now_ns + RECOVERY_HOLD_NS);
            }

            const bool perc_ok = isChildHealthy(children[0], now_ns);
            const bool ctrl_ok = isChildHealthy(children[1], now_ns);
            const bool hold_active = (now_ns < fault_hold_until_ns);
            const bool system_healthy = perc_ok && ctrl_ok && !hold_active;

            ipc::SafetyVetReplyMsg rep{};
            vetOutputCommands(buf.vet_req, rep, system_healthy);
            MsgReply(rcvid, EOK, &rep, sizeof(rep));
        } else {
            MsgError(rcvid, ENOSYS);
        }
    }

    std::printf("[adas_safety_supervisor] Shutting down process tree...\n");
    std::fflush(stdout);

    timer_delete(watchdog_timer);

    // Gracefully terminate children in reverse dependency order (gateway -> control -> perception)
    for (int i = 2; i >= 0; --i) {
        if (children[i].alive && children[i].pid > 0) {
            kill(children[i].pid, SIGTERM);
        }
    }
    ipc::sleepMs(120);
    for (int i = 2; i >= 0; --i) {
        if (children[i].alive && children[i].pid > 0) {
            int st = 0;
            if (waitpid(children[i].pid, &st, WNOHANG) == 0) {
                kill(children[i].pid, SIGKILL);
                waitpid(children[i].pid, &st, 0);
            }
        }
    }

    pthread_join(sig_thread, nullptr);
    ConnectDetach(self_coid);
    ipc::detachFixedPriorityChannel(attach);
    return 0;
#endif
}
