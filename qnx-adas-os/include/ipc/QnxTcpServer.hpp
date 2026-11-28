#pragma once

#include "adas/Types.hpp"
#include "ipc/BinaryProtocol.hpp"
#include "ipc/QnxIpcCommon.hpp"
#include <atomic>
#include <cstdint>
#include <vector>

namespace ipc {

struct IpcPipelineMeta {
    uint32_t qnx_proc_us = 0;
    uint8_t active_fault_code = FAULT_NONE;
    uint8_t tracked_objects = 0;
    bool supervisor_override = false;
};

class QnxTcpServer {
public:
    explicit QnxTcpServer(int port = 9090);
    ~QnxTcpServer();

    // Prevent copies
    QnxTcpServer(const QnxTcpServer&) = delete;
    QnxTcpServer& operator=(const QnxTcpServer&) = delete;

    // Server lifecycle
    bool start();
    void run();
    void stop();

    int getPort() const { return port_; }
    bool isRunning() const { return running_.load(std::memory_order_relaxed); }
    std::atomic<uint64_t>& getCycleCounter() { return cycle_counter_; }
    uint64_t getCrcErrors() const { return crc_errors_.load(std::memory_order_relaxed); }

private:
    int port_;
    int server_fd_ = -1;
    std::atomic<bool> running_{false};
    std::atomic<uint64_t> cycle_counter_{0};
    std::atomic<uint64_t> crc_errors_{0};

    void handleClient(int client_sock);
    void processFrame(
        const adas::VehicleState& ego,
        const std::vector<adas::Obstacle>& obstacles,
        const TelemetryFrame* bin_frame,
        float dt,
        bool& first_frame_for_session,
#ifdef __QNXNTO__
        IpcChannelClient& perception_client,
        IpcChannelClient& control_client,
        IpcChannelClient& safety_client,
        PerceptionRequestMsg& perc_req,
        PerceptionReplyMsg& perc_rep,
        ControlRequestMsg& ctrl_req,
        ControlReplyMsg& ctrl_rep,
        SafetyVetRequestMsg& vet_req,
        SafetyVetReplyMsg& vet_rep,
#endif
        adas::AdasOutput& out,
        IpcPipelineMeta& meta
    );
};

} // namespace ipc
