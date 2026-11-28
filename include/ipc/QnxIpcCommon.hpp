#pragma once

#include "ipc/QnxIpcMessages.hpp"
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <pthread.h>
#include <sched.h>
#include <unistd.h>

#ifdef __QNXNTO__
#include <sys/dispatch.h>
#include <sys/iomsg.h>
#include <sys/neutrino.h>
#endif

namespace ipc {

inline uint64_t monotonicNowNs() {
    struct timespec ts {};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

inline bool setRealtimePriority(int sched_fifo_prio, const char* label) {
#ifdef __QNXNTO__
    struct sched_param sp {};
    sp.sched_priority = sched_fifo_prio;
    int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc != 0) {
        std::fprintf(stderr, "[%s] Warning: SCHED_FIFO prio %d failed: %s\n",
                     label, sched_fifo_prio, std::strerror(rc));
        return false;
    }
    return true;
#else
    (void)sched_fifo_prio;
    (void)label;
    return true;
#endif
}

inline void sleepMs(uint32_t ms) {
    struct timespec req {};
    req.tv_sec = static_cast<time_t>(ms / 1000U);
    req.tv_nsec = static_cast<long>((ms % 1000U) * 1000000UL);
    while (nanosleep(&req, &req) == -1 && errno == EINTR) {
    }
}

#ifdef __QNXNTO__

inline name_attach_t* attachFixedPriorityChannel(const char* name) {
    const int chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY | _NTO_CHF_DISCONNECT | _NTO_CHF_UNBLOCK);
    if (chid < 0) {
        return name_attach(nullptr, name, 0);
    }
    dispatch_t* dpp = dispatch_create_channel(chid, 0);
    if (!dpp) {
        ChannelDestroy(chid);
        return name_attach(nullptr, name, 0);
    }
    name_attach_t* attach = name_attach(dpp, name, 0);
    if (!attach) {
        dispatch_destroy(dpp);
        return nullptr;
    }
    return attach;
}

inline void detachFixedPriorityChannel(name_attach_t* attach) {
    if (!attach) {
        return;
    }
    dispatch_t* dpp = attach->dpp;
    name_detach(attach, 0);
    if (dpp) {
        dispatch_destroy(dpp);
    }
}

inline bool handleSystemIpcMessage(rcvid_t rcvid, const struct _pulse& pulse) {
    if (rcvid == 0) {
        if (pulse.code == _PULSE_CODE_DISCONNECT) {
            ConnectDetach(pulse.scoid);
        }
        return true;
    }
    if (pulse.type == _IO_CONNECT) {
        MsgReply(rcvid, EOK, nullptr, 0);
        return true;
    }
    if (pulse.type >= _IO_BASE && pulse.type <= _IO_MAX) {
        MsgError(rcvid, ENOSYS);
        return true;
    }
    return false;
}

class IpcChannelClient {
public:
    explicit IpcChannelClient(const char* name) : name_(name), coid_(-1) {}

    ~IpcChannelClient() { disconnect(); }

    IpcChannelClient(const IpcChannelClient&) = delete;
    IpcChannelClient& operator=(const IpcChannelClient&) = delete;

    bool isConnected() const { return coid_ >= 0; }

    bool ensureConnected() {
        if (coid_ >= 0) {
            return true;
        }
        coid_ = name_open(name_, 0);
        return coid_ >= 0;
    }

    void disconnect() {
        if (coid_ >= 0) {
            name_close(coid_);
            coid_ = -1;
        }
    }

    template <typename Req, typename Rep>
    bool send(const Req& req, Rep& rep, uint64_t timeout_ns = 100000000ULL) {
        for (int attempt = 0; attempt < 2; ++attempt) {
            if (!ensureConnected()) {
                return false;
            }
            if (timeout_ns > 0) {
                TimerTimeout(CLOCK_MONOTONIC,
                             _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY,
                             nullptr, &timeout_ns, nullptr);
            }
            long rc = MsgSend(coid_, &req, sizeof(req), &rep, sizeof(rep));
            if (rc >= 0) {
                return true;
            }
            disconnect();
        }
        return false;
    }

private:
    const char* name_;
    int coid_;
};

class HeartbeatReporter {
public:
    HeartbeatReporter(IpcProcessId proc_id,
                      int sched_fifo_prio,
                      std::atomic<bool>& running,
                      std::atomic<uint64_t>& cycle_counter,
                      uint32_t interval_ms = 50)
        : proc_id_(proc_id),
          sched_fifo_prio_(sched_fifo_prio),
          running_(running),
          cycle_counter_(cycle_counter),
          interval_ms_(interval_ms),
          started_(false) {}

    ~HeartbeatReporter() { stop(); }

    HeartbeatReporter(const HeartbeatReporter&) = delete;
    HeartbeatReporter& operator=(const HeartbeatReporter&) = delete;

    bool start() {
        if (started_) {
            return true;
        }
        pthread_attr_t attr;
        pthread_attr_init(&attr);
        pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
        pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
        struct sched_param sp {};
        sp.sched_priority = sched_fifo_prio_;
        pthread_attr_setschedparam(&attr, &sp);

        int rc = pthread_create(&thread_, &attr, &HeartbeatReporter::threadEntry, this);
        pthread_attr_destroy(&attr);
        if (rc != 0) {
            rc = pthread_create(&thread_, nullptr, &HeartbeatReporter::threadEntry, this);
        }
        started_ = (rc == 0);
        return started_;
    }

    void stop() {
        if (started_) {
            pthread_join(thread_, nullptr);
            started_ = false;
        }
    }

private:
    static void* threadEntry(void* arg) {
        auto* self = static_cast<HeartbeatReporter*>(arg);
        self->run();
        return nullptr;
    }

    void run() {
        setRealtimePriority(sched_fifo_prio_, processIdToName(proc_id_));
        IpcChannelClient safety_client(IPC_NAME_SAFETY);
        const int32_t my_pid = static_cast<int32_t>(getpid());

        while (running_.load(std::memory_order_relaxed)) {
            HeartbeatMsg msg{};
            msg.hdr.type = MSG_HEARTBEAT;
            msg.hdr.subtype = 0;
            msg.process_id = static_cast<uint32_t>(proc_id_);
            msg.pid = my_pid;
            msg.cycle_count = cycle_counter_.load(std::memory_order_relaxed);
            msg.timestamp_ns = monotonicNowNs();

            HeartbeatReplyMsg rep{};
            if (safety_client.send(msg, rep, 100000000ULL)) {
                if (rep.shutdown_requested != 0) {
                    running_.store(false, std::memory_order_relaxed);
                    break;
                }
            }
            sleepMs(interval_ms_);
        }
    }

    IpcProcessId proc_id_;
    int sched_fifo_prio_;
    std::atomic<bool>& running_;
    std::atomic<uint64_t>& cycle_counter_;
    uint32_t interval_ms_;
    pthread_t thread_{};
    bool started_;
};

#endif // __QNXNTO__

} // namespace ipc
