#include "ipc/QnxIpcCommon.hpp"
#include "ipc/QnxIpcMessages.hpp"
#include "ipc/QnxTcpServer.hpp"
#include <atomic>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {

std::atomic<bool> g_running{true};
ipc::QnxTcpServer* g_server = nullptr;

void handleSignal(int) {
    g_running.store(false, std::memory_order_relaxed);
    if (g_server) {
        g_server->stop();
    }
}

void installSignalHandlers() {
    std::signal(SIGPIPE, SIG_IGN);
    struct sigaction sa {};
    sa.sa_handler = handleSignal;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0; // Interrupt blocking accept/recv cleanly
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
}

} // namespace

int main(int argc, char* argv[]) {
    int port = 9090;
    for (int i = 1; i < argc; ++i) {
        if ((std::strcmp(argv[i], "--port") == 0 || std::strcmp(argv[i], "-p") == 0) &&
            i + 1 < argc) {
            port = std::atoi(argv[++i]);
        }
    }
    if (port <= 0 || port > 65535) {
        port = 9090;
    }

    installSignalHandlers();
    ipc::setRealtimePriority(18, "adas_gateway");

    ipc::QnxTcpServer server(port);
    g_server = &server;

#ifdef __QNXNTO__
    ipc::HeartbeatReporter heartbeat(
        ipc::IpcProcessId::GATEWAY, 18, g_running, server.getCycleCounter(), 50
    );
    heartbeat.start();
#endif

    server.run();

    g_running.store(false, std::memory_order_relaxed);
#ifdef __QNXNTO__
    heartbeat.stop();
#endif
    g_server = nullptr;
    return 0;
}
