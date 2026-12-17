#pragma once

// WsTransport: moves bb-gateway Frames over WebSocket (IXWebSocket). Transport only: it knows
// nothing about devices, topics or policy; every decision is made by gateway::Gateway/Session.
//
// Safeguards:
//   - loopback bind only (host fixed to 127.0.0.1)
//   - Origin allow-list checked on the handshake (cross-site WebSocket hijacking)
//   - the first frame must be `auth` within auth_timeout_ms, else the socket is closed
//   - binary frames only; text frames, undecodable frames x3 and oversized messages close the socket
//   - outbound pacing: every authenticated connection has its own sender thread, so a stalled client
//     (IXWebSocket sends can block until the peer reads) can never delay the others. A connection whose
//     send buffer exceeds max_buffered_bytes is skipped until it drains, so its (bounded) subscription
//     queues fill and apply backpressure

#include "blackbox/gateway/gateway.hpp"

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace ix {
class WebSocketServer;
class WebSocket;
}  // namespace ix

namespace cea::studio {

struct WsOptions {
    int port{0};  ///< 0 = ephemeral; read it back with port()
    std::vector<std::string> allowed_origins{"http://localhost:5173", "http://127.0.0.1:5173"};
    int auth_timeout_ms{5000};
    std::size_t max_connections{64};  ///< further connections are closed at once (1013): bounds sockets, threads and sessions
    std::size_t max_inbound_bytes{1u << 20};
    std::size_t max_buffered_bytes{4u << 20};
    int drain_interval_ms{25};
};

class WsTransport {
public:
    WsTransport(blackbox::gateway::Gateway& gateway, WsOptions options);
    ~WsTransport();
    WsTransport(const WsTransport&) = delete;
    WsTransport& operator=(const WsTransport&) = delete;

    /// Returns an empty string on success, otherwise the listen error.
    [[nodiscard]] std::string start();
    void stop();
    [[nodiscard]] int port() const noexcept { return port_; }
    [[nodiscard]] std::size_t connection_count() const;
    [[nodiscard]] std::size_t authenticated_count() const;

private:
    struct Conn;
    void on_connection(std::weak_ptr<ix::WebSocket> ws, const std::string& id);
    std::string try_listen();
    void supervise_loop();
    void sender_loop(const std::shared_ptr<Conn>& conn);
    void close_conn(const std::shared_ptr<Conn>& conn);
    void remove(const std::string& id);

    blackbox::gateway::Gateway& gateway_;
    WsOptions options_;
    std::unique_ptr<ix::WebSocketServer> server_;
    int port_{0};
    mutable std::mutex mutex_;
    std::vector<std::shared_ptr<Conn>> conns_;
    std::atomic<bool> running_{false};
    std::thread supervisor_;
};

}  // namespace cea::studio
