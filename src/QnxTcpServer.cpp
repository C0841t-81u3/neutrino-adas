#include "ipc/QnxTcpServer.hpp"
#include "ipc/TelemetryCodec.hpp"
#include <algorithm>
#include <arpa/inet.h>
#include <cerrno>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <memory>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>
#include <vector>

namespace ipc {

namespace {

bool sendAll(int sock, const void* data, size_t len) {
    const auto* ptr = static_cast<const char*>(data);
    size_t sent = 0;
    while (sent < len) {
        ssize_t n = send(sock, ptr + sent, len - sent, 0);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        if (n == 0) {
            return false;
        }
        sent += static_cast<size_t>(n);
    }
    return true;
}

size_t findNextSyncOffset(const uint8_t* data, size_t len) {
    for (size_t i = 1; i < len; ++i) {
        if (data[i] == '{') {
            return i;
        }
        if (i + 4 <= len && readU32LE(data + i) == BINARY_TELEMETRY_MAGIC) {
            return i;
        }
    }
    return len;
}

void buildCrcFaultActuatorFrame(
    uint32_t ack_seq,
    uint32_t consecutive_crc_errors,
    ActuatorFrame& frame
) {
    adas::AdasOutput err_out{};
    err_out.throttle = 0.0f;
    err_out.brake = 1.0f;
    err_out.steer_cmd = 0.0f;
    err_out.hazard_lights = true;
    err_out.horn_active = (consecutive_crc_errors >= 2U);
    err_out.brake_lights = true;
    err_out.drive_mode = adas::DriveMode::AEB_EMERGENCY;
    err_out.drive_profile = adas::DriveProfile::STANDARD;
    err_out.lead_distance = 999.0f;
    err_out.time_to_collision = 999.0f;
    err_out.ack_seq = static_cast<uint64_t>(ack_seq);
    err_out.watchdog_ok = (consecutive_crc_errors < 2U);
    err_out.status_message = (consecutive_crc_errors >= 2U)
        ? "QNX GATEWAY: Consecutive Telemetry CRC-32 Fault"
        : "QNX GATEWAY: Telemetry CRC-32 Rejected";

    const uint8_t fault_code = (consecutive_crc_errors >= 2U)
        ? FAULT_CRC_CONSECUTIVE
        : FAULT_CRC_SINGLE;
    encodeActuatorFrame(err_out, 0U, fault_code, true, true, frame);
}

} // namespace

QnxTcpServer::QnxTcpServer(int port)
    : port_(port), server_fd_(-1), running_(false) {}

QnxTcpServer::~QnxTcpServer() {
    stop();
}

void QnxTcpServer::stop() {
    running_.store(false, std::memory_order_relaxed);
    if (server_fd_ >= 0) {
        close(server_fd_);
        server_fd_ = -1;
    }
}

bool QnxTcpServer::start() {
    std::cout << "[adas_gateway] Initializing QNX Multi-Process Binary/JSON TCP Gateway on Port "
              << port_ << "...\n";

    server_fd_ = socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd_ < 0) {
        perror("socket failed");
        return false;
    }

    int opt = 1;
    setsockopt(server_fd_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in address {};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = INADDR_ANY;
    address.sin_port = htons(static_cast<uint16_t>(port_));

    if (bind(server_fd_, reinterpret_cast<struct sockaddr*>(&address), sizeof(address)) < 0) {
        perror("bind failed");
        close(server_fd_);
        server_fd_ = -1;
        return false;
    }

    if (listen(server_fd_, 8) < 0) {
        perror("listen failed");
        close(server_fd_);
        server_fd_ = -1;
        return false;
    }

    std::cout << "[adas_gateway] Listening on TCP:" << port_
              << " (Binary ADSB v2 CRC-32 + JSON fallback; IPC: perception -> control -> safety)\n";
    running_.store(true, std::memory_order_relaxed);
    return true;
}

void QnxTcpServer::processFrame(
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
) {
    meta = IpcPipelineMeta{};
#ifdef __QNXNTO__
    const uint64_t t_ipc_start_ns = monotonicNowNs();
    const uint32_t count = static_cast<uint32_t>(
        std::min<size_t>(obstacles.size(), MAX_IPC_OBSTACLES)
    );

    // 1. Hop 1: adas_gateway -> adas_perception
    perc_req.hdr.type = MSG_PERCEPTION_REQ;
    perc_req.hdr.subtype = 0;
    perc_req.dt = dt;
    perc_req.reset_tracker = first_frame_for_session ? 1U : 0U;
    perc_req.obstacle_count = count;
    toIpcVehicleState(ego, perc_req.ego);
    for (uint32_t i = 0; i < count; ++i) {
        toIpcObstacle(obstacles[i], perc_req.obstacles[i]);
    }

    if (bin_frame != nullptr && (bin_frame->flags & TELEM_FLAG_HAS_LIDAR) != 0U) {
        const uint16_t ray_count = static_cast<uint16_t>(
            std::min<uint32_t>(bin_frame->lidar_ray_count, MAX_IPC_LIDAR_RAYS)
        );
        perc_req.has_lidar = 1U;
        perc_req.lidar_ray_count = ray_count;
        if (ray_count > 0U) {
            std::memcpy(
                perc_req.lidar_ranges_mm,
                bin_frame->lidar_ranges_mm,
                static_cast<size_t>(ray_count) * sizeof(uint16_t)
            );
        }
    } else {
        perc_req.has_lidar = 0U;
        perc_req.lidar_ray_count = 0U;
    }

    std::memset(&perc_rep, 0, sizeof(perc_rep));
    const bool perc_ok = perception_client.send(perc_req, perc_rep, 100000000ULL) &&
                         (perc_rep.result.valid != 0);

    // 2. Hop 2: adas_gateway -> adas_control
    bool ctrl_ok = false;
    std::memset(&ctrl_rep, 0, sizeof(ctrl_rep));
    if (perc_ok) {
        meta.tracked_objects = perc_rep.result.tracked_object_count;
        const uint32_t ctrl_obs_count = std::min(perc_rep.tracked_obstacle_count, MAX_IPC_OBSTACLES);
        ctrl_req.hdr.type = MSG_CONTROL_REQ;
        ctrl_req.hdr.subtype = 0;
        ctrl_req.dt = dt;
        ctrl_req.reset_controller = first_frame_for_session ? 1U : 0U;
        ctrl_req.obstacle_count = ctrl_obs_count;
        ctrl_req.ego = perc_req.ego;
        ctrl_req.perception = perc_rep.result;
        for (uint32_t i = 0; i < ctrl_obs_count; ++i) {
            ctrl_req.obstacles[i] = perc_rep.tracked_obstacles[i];
        }

        ctrl_ok = control_client.send(ctrl_req, ctrl_rep, 100000000ULL) &&
                  (ctrl_rep.valid != 0);
        if (ctrl_ok) {
            first_frame_for_session = false;
        }
    }

    // 3. Hop 3: adas_gateway -> adas_safety_supervisor (always vet every frame!)
    vet_req.hdr.type = MSG_SAFETY_VET_REQ;
    vet_req.hdr.subtype = 0;
    vet_req.perception_ok = perc_ok ? 1 : 0;
    vet_req.control_ok = ctrl_ok ? 1 : 0;
    vet_req.reserved[0] = 0;
    vet_req.reserved[1] = 0;
    vet_req.ego = perc_req.ego;
    vet_req.perception = perc_rep.result;
    vet_req.proposed = ctrl_rep.output;

    std::memset(&vet_rep, 0, sizeof(vet_rep));
    if (safety_client.send(vet_req, vet_rep, 100000000ULL)) {
        fromIpcAdasOutput(vet_rep.vetted, out);
        meta.supervisor_override = (vet_rep.safe_fail_stop_active != 0) ||
                                   (vet_rep.clamped != 0) ||
                                   (vet_rep.supervisor_healthy == 0);
        if (vet_rep.safe_fail_stop_active != 0 || vet_rep.supervisor_healthy == 0) {
            meta.active_fault_code = FAULT_SUPERVISOR_PROC;
        } else if (vet_rep.clamped != 0) {
            meta.active_fault_code = FAULT_SUPERVISOR_BOUNDS;
        } else {
            meta.active_fault_code = FAULT_NONE;
        }
    } else {
        IpcAdasOutput fallback {};
        setSafeFailStopOutput(
            fallback,
            ego.seq,
            static_cast<int32_t>(ego.drive_profile),
            "QNX GATEWAY: Supervisor Unreachable - Fail Stop"
        );
        fromIpcAdasOutput(fallback, out);
        meta.supervisor_override = true;
        meta.active_fault_code = FAULT_SUPERVISOR_PROC;
    }

    const uint64_t t_ipc_end_ns = monotonicNowNs();
    meta.qnx_proc_us = (t_ipc_end_ns >= t_ipc_start_ns)
        ? static_cast<uint32_t>((t_ipc_end_ns - t_ipc_start_ns) / 1000ULL)
        : 0U;
#else
    (void)ego;
    (void)obstacles;
    (void)bin_frame;
    (void)dt;
    (void)first_frame_for_session;
    out = adas::AdasOutput{};
    out.brake = 1.0f;
    out.hazard_lights = true;
    out.watchdog_ok = false;
    out.status_message = "QNX IPC unavailable";
    meta.supervisor_override = true;
    meta.active_fault_code = FAULT_SUPERVISOR_PROC;
#endif
}

void QnxTcpServer::handleClient(int client_sock) {
    int nodelay_opt = 1;
    setsockopt(client_sock, IPPROTO_TCP, TCP_NODELAY, &nodelay_opt, sizeof(nodelay_opt));

    setRealtimePriority(18, "adas_gateway");

    uint8_t recv_tmp[4096];
    std::vector<uint8_t> rx_buf;
    rx_buf.reserve(8192);
    std::string json_packet;
    json_packet.reserve(4096);

    std::vector<adas::Obstacle> obstacles;
    obstacles.reserve(MAX_IPC_OBSTACLES);
    adas::VehicleState ego {};
    adas::AdasOutput out {};
    IpcPipelineMeta meta {};
    bool first_frame_for_session = true;
    uint32_t consecutive_crc_errors = 0;

    TelemetryFrame bin_req {};
    ActuatorFrame bin_resp {};

#ifdef __QNXNTO__
    IpcChannelClient perception_client(IPC_NAME_PERCEPTION);
    IpcChannelClient control_client(IPC_NAME_CONTROL);
    IpcChannelClient safety_client(IPC_NAME_SAFETY);

    perception_client.ensureConnected();
    control_client.ensureConnected();
    safety_client.ensureConnected();

    // Allocate reusable flat IPC buffers once per connection (zero heap allocation in hot loop)
    auto perc_req = std::make_unique<PerceptionRequestMsg>();
    auto perc_rep = std::make_unique<PerceptionReplyMsg>();
    auto ctrl_req = std::make_unique<ControlRequestMsg>();
    auto ctrl_rep = std::make_unique<ControlReplyMsg>();
    auto vet_req = std::make_unique<SafetyVetRequestMsg>();
    auto vet_rep = std::make_unique<SafetyVetReplyMsg>();
#endif

    while (running_.load(std::memory_order_relaxed)) {
        ssize_t bytes_read = recv(client_sock, recv_tmp, sizeof(recv_tmp), 0);
        if (bytes_read < 0) {
            if (errno == EINTR) {
                continue;
            }
            std::cout << "[adas_gateway] 3D Car Disconnected.\n";
            break;
        }
        if (bytes_read == 0) {
            std::cout << "[adas_gateway] 3D Car Disconnected.\n";
            break;
        }

        rx_buf.insert(rx_buf.end(), recv_tmp, recv_tmp + bytes_read);

        size_t head = 0;
        bool write_failed = false;

        while (head < rx_buf.size()) {
            const uint8_t* ptr = rx_buf.data() + head;
            const size_t avail = rx_buf.size() - head;

            // 1. Legacy JSON line fallback (auto-detected by leading '{')
            if (ptr[0] == '{') {
                const void* nl = std::memchr(ptr, '\n', avail);
                if (!nl) {
                    if (avail > 16384U) {
                        head = rx_buf.size(); // Drop unbounded malformed text
                    }
                    break;
                }
                const size_t line_len = static_cast<const uint8_t*>(nl) - ptr;
                json_packet.assign(reinterpret_cast<const char*>(ptr), line_len);
                head += line_len + 1U;

                float dt = 0.016f;
                if (TelemetryCodec::parseTelemetryJson(json_packet, ego, obstacles, dt)) {
                    consecutive_crc_errors = 0;
                    processFrame(
                        ego,
                        obstacles,
                        nullptr,
                        dt,
                        first_frame_for_session,
#ifdef __QNXNTO__
                        perception_client,
                        control_client,
                        safety_client,
                        *perc_req,
                        *perc_rep,
                        *ctrl_req,
                        *ctrl_rep,
                        *vet_req,
                        *vet_rep,
#endif
                        out,
                        meta
                    );
                    cycle_counter_.fetch_add(1, std::memory_order_relaxed);
                    std::string resp = TelemetryCodec::generateResponseJson(out);
                    if (!sendAll(client_sock, resp.data(), resp.size())) {
                        write_failed = true;
                        break;
                    }
                }
                continue;
            }

            // 2. Skip stray whitespace only between JSON packets
            if (avail < sizeof(TelemetryFrame) &&
                (ptr[0] == ' ' || ptr[0] == '\n' || ptr[0] == '\r' || ptr[0] == '\t')) {
                ++head;
                continue;
            }

            // Need at least 4 bytes to inspect binary magic
            if (avail < 4U) {
                break;
            }

            // 3. Binary TelemetryFrame (magic 0x41445342)
            if (readU32LE(ptr) == BINARY_TELEMETRY_MAGIC) {
                if (avail < sizeof(TelemetryFrame)) {
                    break; // Wait for full 1376-byte TelemetryFrame
                }

                std::memcpy(&bin_req, ptr, sizeof(TelemetryFrame));
                head += sizeof(TelemetryFrame);

                if (!verifyTelemetryCrc32(bin_req)) {
                    const uint64_t total_err = crc_errors_.fetch_add(1, std::memory_order_relaxed) + 1ULL;
                    ++consecutive_crc_errors;
                    std::fprintf(stderr,
                                 "[adas_gateway] CRC-32 mismatch (seq=%u, crc_errors=%llu, consecutive=%u)\n",
                                 bin_req.seq,
                                 static_cast<unsigned long long>(total_err),
                                 consecutive_crc_errors);
                    std::fflush(stderr);

                    buildCrcFaultActuatorFrame(bin_req.seq, consecutive_crc_errors, bin_resp);
                    if (!sendAll(client_sock, &bin_resp, sizeof(bin_resp))) {
                        write_failed = true;
                        break;
                    }
                    continue;
                }

                consecutive_crc_errors = 0;
                float dt = 0.016f;
                decodeTelemetryFrame(bin_req, ego, obstacles, dt);
                processFrame(
                    ego,
                    obstacles,
                    &bin_req,
                    dt,
                    first_frame_for_session,
#ifdef __QNXNTO__
                    perception_client,
                    control_client,
                    safety_client,
                    *perc_req,
                    *perc_rep,
                    *ctrl_req,
                    *ctrl_rep,
                    *vet_req,
                    *vet_rep,
#endif
                    out,
                    meta
                );
                cycle_counter_.fetch_add(1, std::memory_order_relaxed);

                encodeActuatorFrame(
                    out,
                    meta.qnx_proc_us,
                    meta.active_fault_code,
                    meta.supervisor_override,
                    false,
                    bin_resp,
                    meta.tracked_objects
                );
                if (!sendAll(client_sock, &bin_resp, sizeof(bin_resp))) {
                    write_failed = true;
                    break;
                }
                continue;
            }

            // 4. Corrupted magic/header handling & stream resynchronization
            const size_t sync_off = findNextSyncOffset(ptr, avail);
            if (sync_off < avail) {
                head += sync_off;
                const uint64_t total_err = crc_errors_.fetch_add(1, std::memory_order_relaxed) + 1ULL;
                ++consecutive_crc_errors;
                std::fprintf(stderr,
                             "[adas_gateway] Corrupted frame header resync (%zu bytes dropped, crc_errors=%llu)\n",
                             sync_off, static_cast<unsigned long long>(total_err));
                std::fflush(stderr);
                buildCrcFaultActuatorFrame(0U, consecutive_crc_errors, bin_resp);
                if (!sendAll(client_sock, &bin_resp, sizeof(bin_resp))) {
                    write_failed = true;
                    break;
                }
                continue;
            }

            if (avail < sizeof(TelemetryFrame)) {
                break; // Wait in case full 1376-byte frame with corrupted magic is still arriving
            }

            head += sizeof(TelemetryFrame);
            const uint64_t total_err = crc_errors_.fetch_add(1, std::memory_order_relaxed) + 1ULL;
            ++consecutive_crc_errors;
            std::fprintf(stderr,
                         "[adas_gateway] Corrupted binary header rejected (crc_errors=%llu, consecutive=%u)\n",
                         static_cast<unsigned long long>(total_err), consecutive_crc_errors);
            std::fflush(stderr);
            buildCrcFaultActuatorFrame(0U, consecutive_crc_errors, bin_resp);
            if (!sendAll(client_sock, &bin_resp, sizeof(bin_resp))) {
                write_failed = true;
                break;
            }
        }

        if (write_failed) {
            break;
        }
        if (head == rx_buf.size()) {
            rx_buf.clear();
        } else if (head > 0) {
            rx_buf.erase(rx_buf.begin(), rx_buf.begin() + static_cast<std::ptrdiff_t>(head));
        }
    }

    close(client_sock);
}

void QnxTcpServer::run() {
    if (server_fd_ < 0) {
        if (!start()) {
            return;
        }
    }

    while (running_.load(std::memory_order_relaxed)) {
        sockaddr_in client_addr {};
        socklen_t addrlen = sizeof(client_addr);
        std::cout << "[adas_gateway] Waiting for 3D Car Connection...\n";

        int client_sock = accept(server_fd_, reinterpret_cast<struct sockaddr*>(&client_addr), &addrlen);
        if (client_sock < 0) {
            if (errno == EINTR) {
                continue;
            }
            if (!running_.load(std::memory_order_relaxed)) {
                break;
            }
            perror("accept failed");
            continue;
        }

        char client_ip[INET_ADDRSTRLEN];
        inet_ntop(AF_INET, &client_addr.sin_addr, client_ip, INET_ADDRSTRLEN);
        std::cout << "[adas_gateway] 3D Car Connected from: " << client_ip << "!\n";

        handleClient(client_sock);
    }
}

} // namespace ipc
