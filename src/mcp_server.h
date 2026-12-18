#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

class SpicboardUi;

namespace atmegavm {

// Opt-in, single-threaded, non-blocking local MCP server (Streamable HTTP JSON-RPC 2.0)
// bound strictly to 127.0.0.1 (INADDR_LOOPBACK) with Host & Origin DNS-rebinding guards.
// Exposes live inspection, stepping, register/memory access, inputs/sensors, firmware
// loading, and PNG region screenshots directly against a SpicboardUi instance.
class McpServer {
public:
    static constexpr size_t kMaxHeaderBytes = 16u * 1024u;
    static constexpr size_t kMaxBodyBytes   = 4u * 1024u * 1024u;
    static constexpr size_t kMaxClients     = 8u;
    static constexpr int64_t kIdleTimeoutMs = 30000;

    explicit McpServer(SpicboardUi *ui);
    ~McpServer();

    McpServer(const McpServer &) = delete;
    McpServer &operator=(const McpServer &) = delete;
    McpServer(McpServer &&) = delete;
    McpServer &operator=(McpServer &&) = delete;

    // Binds strictly to 127.0.0.1:<port>. Pass port == 0 for an ephemeral OS port (tests).
    bool start(uint16_t port, std::string &err);
    void stop();

    bool is_listening() const { return listening_; }
    uint16_t bound_port() const { return bound_port_; }
    uint64_t request_count() const { return request_count_; }
    std::string endpoint() const;

    // Non-blocking poll; returns true if at least one MCP request was handled.
    bool poll(int64_t now_ms);

    // Direct in-process JSON-RPC 2.0 dispatch (also used by unit tests).
    bool handle_jsonrpc(const std::string &body, std::string &reply_out, bool &is_notification);

    // Validates HTTP Host / Origin headers against loopback-only DNS-rebinding rules.
    static bool is_allowed_host(const std::string &host, uint16_t bound_port);
    static bool is_allowed_origin(const std::string &origin);

    // Decodes a 7-segment bitmask (bit 0=A..6=G) into a printable ASCII character.
    static char decode_seg7_mask(uint8_t mask);

private:
    struct Client {
#ifdef _WIN32
        uintptr_t sock = static_cast<uintptr_t>(~0ull);
#else
        int fd = -1;
#endif
        std::string rx;
        std::string tx;
        size_t tx_off = 0;
        bool headers_done = false;
        bool response_ready = false;
        bool chunked = false;
        size_t header_end = 0;
        size_t content_length = 0;
        int64_t last_active_ms = 0;
    };

    SpicboardUi *ui_ = nullptr;
    bool listening_ = false;
    uint16_t bound_port_ = 0;
    uint64_t request_count_ = 0;
    std::string session_id_;
    std::vector<Client> clients_;
#ifdef _WIN32
    uintptr_t listen_sock_ = static_cast<uintptr_t>(~0ull);
    bool wsa_started_ = false;
#else
    int listen_fd_ = -1;
#endif

    void close_client(Client &c);
    void accept_pending(int64_t now_ms);
    void service_client(Client &c, int64_t now_ms, bool &handled_any);
    void process_http_request(Client &c, const std::string &headers_raw, const std::string &body, bool &handled_any);
    void queue_http(Client &c, int status, const char *reason, const std::string &body,
                    const char *content_type = "application/json; charset=utf-8",
                    const std::string &extra_headers = {});
};

} // namespace atmegavm
