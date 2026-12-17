#include "ws_transport.hpp"

#include <ixwebsocket/IXGetFreePort.h>
#include <ixwebsocket/IXNetSystem.h>
#include <ixwebsocket/IXSocketConnect.h>
#include <ixwebsocket/IXSocket.h>
#include <ixwebsocket/IXWebSocket.h>
#include <ixwebsocket/IXWebSocketServer.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <thread>

namespace cea::studio {
namespace gw = blackbox::gateway;

struct WsTransport::Conn {
    std::string id;
    std::weak_ptr<ix::WebSocket> ws;
    std::chrono::steady_clock::time_point opened{std::chrono::steady_clock::now()};
    std::mutex mutex;  // guards session + bad_frames
    std::shared_ptr<gw::Session> session;
    int bad_frames{0};
    std::atomic<bool> stop{false};
    std::atomic<bool> rejected{false};  // handshake Origin was not allowed: every later message is ignored
    std::thread sender;  // started once the session exists; joined by close_conn()
};

namespace {

std::string to_wire(const gw::Frame& f) {
    const auto bytes = gw::encode(f);
    return std::string(reinterpret_cast<const char*>(bytes.data()), bytes.size());
}

gw::Frame error_frame(std::uint64_t request_id, std::string text) {
    gw::Frame f;
    f.type = gw::FrameType::error;
    f.request_id = request_id;
    f.text = std::move(text);
    return f;
}

void send(const std::shared_ptr<ix::WebSocket>& ws, const gw::Frame& f) { (void)ws->sendBinary(to_wire(f)); }

}  // namespace

WsTransport::WsTransport(gw::Gateway& gateway, WsOptions options) : gateway_(gateway), options_(std::move(options)) {}

WsTransport::~WsTransport() { stop(); }

std::string WsTransport::start() {
    ix::initNetSystem();
    // IXWebSocket reports the configured port, so an ephemeral request is resolved up front. Another process may
    // grab the port between getFreePort() and listen(): an ephemeral request retries with a new port.
    const bool ephemeral = options_.port == 0;
    std::string last_error;
    for (int attempt = 0; attempt < (ephemeral ? 10 : 1); ++attempt) {
        if (ephemeral) options_.port = ix::getFreePort();
        last_error = try_listen();
        if (last_error.empty()) break;
    }
    if (!last_error.empty()) return last_error;
    port_ = options_.port;
    server_->start();
    running_ = true;
    supervisor_ = std::thread([this] { supervise_loop(); });
    return {};
}

std::string WsTransport::try_listen() {
    // IXWebSocket binds with SO_REUSEADDR, which on Windows lets a second process share a live port
    // (and so intercept clients). Refuse to start if something already listens there.
    {
        std::string probe_error;
        const int fd = ix::SocketConnect::connect("127.0.0.1", options_.port, probe_error, [] { return false; });
        if (fd != -1) {
            ix::Socket::closeSocket(fd);
            return "port " + std::to_string(options_.port) + " is already in use";
        }
    }
    server_ = std::make_unique<ix::WebSocketServer>(options_.port, "127.0.0.1");
    server_->disablePerMessageDeflate();
    server_->setOnConnectionCallback([this](std::weak_ptr<ix::WebSocket> ws, std::shared_ptr<ix::ConnectionState> state) {
        on_connection(std::move(ws), state->getId());
    });
    const auto [ok, error] = server_->listen();
    if (!ok) {
        server_.reset();
        return error.empty() ? "listen failed" : error;
    }
    return {};
}

void WsTransport::stop() {
    if (!running_.exchange(false) && !server_) return;
    if (supervisor_.joinable()) supervisor_.join();
    if (server_) server_->stop();  // closes every socket, which also ends any blocked send
    std::vector<std::shared_ptr<Conn>> conns;
    {
        const std::lock_guard lock(mutex_);
        conns.swap(conns_);
    }
    for (auto& c : conns) close_conn(c);
    server_.reset();
}

std::size_t WsTransport::connection_count() const {
    const std::lock_guard lock(mutex_);
    return conns_.size();
}

std::size_t WsTransport::authenticated_count() const {
    std::vector<std::shared_ptr<Conn>> conns;
    {
        const std::lock_guard lock(mutex_);
        conns = conns_;
    }
    return static_cast<std::size_t>(std::count_if(conns.begin(), conns.end(), [](const auto& c) {
        const std::lock_guard lock(c->mutex);
        return c->session != nullptr;
    }));
}

void WsTransport::close_conn(const std::shared_ptr<Conn>& conn) {
    conn->stop = true;
    if (conn->sender.joinable()) {
        // IXWebSocket can deliver the Close event on the thread that was sending when the peer vanished.
        // That thread cannot join itself, and the Conn it keeps alive would otherwise be destroyed (inside
        // that same thread) with a joinable std::thread member, which calls std::terminate.
        if (conn->sender.get_id() == std::this_thread::get_id()) conn->sender.detach();
        else conn->sender.join();
    }
    const std::lock_guard lock(conn->mutex);
    if (conn->session) gateway_.close_session(conn->session->id());
    conn->session.reset();
}

void WsTransport::remove(const std::string& id) {
    std::shared_ptr<Conn> found;
    {
        const std::lock_guard lock(mutex_);
        const auto it = std::find_if(conns_.begin(), conns_.end(), [&](const auto& c) { return c->id == id; });
        if (it == conns_.end()) return;
        found = *it;
        conns_.erase(it);
    }
    close_conn(found);
}

void WsTransport::on_connection(std::weak_ptr<ix::WebSocket> weak, const std::string& id) {
    const auto ws = weak.lock();
    if (!ws) return;
    auto conn = std::make_shared<Conn>();
    conn->id = id;
    conn->ws = weak;
    {
        const std::lock_guard lock(mutex_);
        if (conns_.size() >= options_.max_connections) {  // resource exhaustion: refuse rather than spawn another sender thread and session
            ws->close(1013, "too many connections");
            return;
        }
        conns_.push_back(conn);
    }
    ws->setOnMessageCallback([this, conn](const ix::WebSocketMessagePtr& msg) {
        const auto sock = conn->ws.lock();
        if (!sock) return;
        switch (msg->type) {
            case ix::WebSocketMessageType::Open: {
                const auto it = msg->openInfo.headers.find("Origin");
                const bool allowed = it != msg->openInfo.headers.end() &&
                                     std::find(options_.allowed_origins.begin(), options_.allowed_origins.end(), it->second) !=
                                         options_.allowed_origins.end();
                if (!allowed) {
                    conn->rejected = true;  // close() is asynchronous: frames already in flight must not be honoured
                    sock->close(1008, "origin not allowed");
                }
                return;
            }
            case ix::WebSocketMessageType::Close:
                remove(conn->id);
                return;
            case ix::WebSocketMessageType::Message:
                if (conn->rejected) return;
                break;
            default:
                return;
        }
        if (!msg->binary) { sock->close(1003, "binary frames only"); return; }
        if (msg->wireSize > options_.max_inbound_bytes || msg->str.size() > options_.max_inbound_bytes) {
            sock->close(1009, "message too large");
            return;
        }
        const auto frame = gw::decode_frame(std::as_bytes(std::span(msg->str.data(), msg->str.size())));
        const std::lock_guard lock(conn->mutex);
        if (!frame) {
            send(sock, error_frame(0, "malformed frame"));
            if (++conn->bad_frames >= 3) sock->close(1007, "too many malformed frames");
            return;
        }
        if (!conn->session) {
            auto [reply, session] = gateway_.authenticate(*frame);
            send(sock, reply);
            if (session) {
                conn->session = std::move(session);
                conn->sender = std::thread([this, conn] { sender_loop(conn); });
            } else {
                sock->close(1008, "authentication failed");
            }
            return;
        }
        if (frame->type == gw::FrameType::auth) {
            send(sock, error_frame(frame->request_id, "already authenticated"));
            return;
        }
        send(sock, conn->session->handle(*frame));
    });
}

void WsTransport::sender_loop(const std::shared_ptr<Conn>& conn) {
    while (running_ && !conn->stop) {
        const auto ws = conn->ws.lock();
        if (!ws) break;
        std::vector<gw::Frame> frames;
        {
            const std::lock_guard lock(conn->mutex);
            if (!conn->session) break;
            if (ws->bufferedAmount() <= options_.max_buffered_bytes) frames = conn->session->drain(64);
            else conn->session->pump_analysis();  // a throttled (slow) client must not let its live-analysis queues sit full
        }
        for (const gw::Frame& f : frames) {  // may block on a slow peer: only this thread is affected
            if (conn->stop) break;
            send(ws, f);
        }
        // Only a saturated batch (a backlog) is followed straight away by another; anything smaller waits one interval,
        // so a stream of tiny frames (status updates) can never turn this loop into a busy spin.
        if (frames.size() < 64) std::this_thread::sleep_for(std::chrono::milliseconds(options_.drain_interval_ms));
    }
}

/// Closes connections that never authenticate.
void WsTransport::supervise_loop() {
    while (running_) {
        std::vector<std::shared_ptr<Conn>> conns;
        {
            const std::lock_guard lock(mutex_);
            conns = conns_;
        }
        const auto now = std::chrono::steady_clock::now();
        for (const auto& c : conns) {
            const auto ws = c->ws.lock();
            if (!ws) continue;
            const std::lock_guard lock(c->mutex);
            if (!c->session && now - c->opened > std::chrono::milliseconds(options_.auth_timeout_ms)) ws->close(1008, "authentication timeout");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(options_.drain_interval_ms));
    }
}

}  // namespace cea::studio
