#pragma once

#include <cstdint>
#include <deque>
#include <string>

#include "stk500.h"

namespace atmegavm {

// Opt-in, single-threaded, non-blocking transport bridging `avrdude` / Arduino IDE
// to Stk500Bootloader and the AVR USART. Opens nothing unless explicitly requested.
//   - TCP:    binds strictly to 127.0.0.1 (works with `avrdude -P net:127.0.0.1:<port>`).
//   - Serial: opens a host serial / com0com port at 115200 8N1 and watches DSR for DTR reset.
//   - PTY:    (POSIX only) creates a pseudo-terminal + optional symlink (no root/drivers).
class ArduinoLink {
public:
    static constexpr size_t kMaxTxQueueBytes = 16u * 1024u;
    static constexpr size_t kMaxRxPerPoll = 4096u;

    ArduinoLink();
    ~ArduinoLink();

    ArduinoLink(const ArduinoLink &) = delete;
    ArduinoLink &operator=(const ArduinoLink &) = delete;
    ArduinoLink(ArduinoLink &&) = delete;
    ArduinoLink &operator=(ArduinoLink &&) = delete;

    // Pass port == 0 to bind an OS-assigned ephemeral loopback port (useful for tests).
    bool open_tcp(uint16_t port, std::string &err);
    bool open_serial(const std::string &port_name, std::string &err);
    bool open_pty(const std::string &symlink_path, std::string &err);
    void close();

    bool is_open() const { return kind_ != Kind::None; }
    uint16_t bound_port() const { return bound_port_; }
    const std::string &endpoint() const { return endpoint_; }
    const std::string &pty_slave_path() const { return pty_slave_; }

    Stk500Bootloader &bootloader() { return stk_; }
    const Stk500Bootloader &bootloader() const { return stk_; }
    bool is_programming() const { return stk_.is_programming(); }

    void poll(int64_t now_ms);
    void send_mcu_tx(uint8_t byte);
    void arm_bootloader(int64_t now_ms, int64_t window_ms = 2000, bool trigger_reset = false);

private:
    enum class Kind { None, Tcp, Serial, Pty };

    void queue_tx(const uint8_t *data, size_t len);
    void flush_tx();
    void close_tcp_client();

    Kind kind_ = Kind::None;
    Stk500Bootloader stk_{};
    std::deque<uint8_t> tx_buf_;
    std::string endpoint_;
    std::string pty_slave_;
    std::string pty_symlink_;
    uint16_t bound_port_ = 0;

    bool has_prev_dsr_ = false;
    bool prev_dsr_ = false;
    bool pty_peer_closed_ = true;

#ifdef _WIN32
    uintptr_t listen_sock_ = static_cast<uintptr_t>(~0ull);
    uintptr_t client_sock_ = static_cast<uintptr_t>(~0ull);
    void *serial_handle_ = reinterpret_cast<void *>(static_cast<intptr_t>(-1));
    bool wsa_started_ = false;
#else
    int listen_fd_ = -1;
    int client_fd_ = -1;
    int stream_fd_ = -1;
#endif
};

} // namespace atmegavm
