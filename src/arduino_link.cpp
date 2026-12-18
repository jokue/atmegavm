#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#endif

#include "arduino_link.h"
#include "path_util.h"

#include <algorithm>
#include <cstring>
#include <filesystem>
#include <system_error>

#ifndef _WIN32
#include <cerrno>
#include <cstdlib>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace atmegavm {
namespace {

#ifdef _WIN32
constexpr SOCKET kBadSock = INVALID_SOCKET;
bool is_valid_sock(uintptr_t s) { return static_cast<SOCKET>(s) != INVALID_SOCKET; }
#endif

} // namespace

ArduinoLink::ArduinoLink() {
    stk_.set_serial_tx([this](const uint8_t *data, size_t len) {
        queue_tx(data, len);
        flush_tx();
    });
}

ArduinoLink::~ArduinoLink() {
    close();
}

void ArduinoLink::queue_tx(const uint8_t *data, size_t len) {
    if (!data || len == 0u) return;
    if (len >= kMaxTxQueueBytes) {
        tx_buf_.clear();
        tx_buf_.insert(tx_buf_.end(), data + (len - kMaxTxQueueBytes), data + len);
        return;
    }
    const size_t avail = kMaxTxQueueBytes - tx_buf_.size();
    if (len > avail) {
        tx_buf_.erase(tx_buf_.begin(), tx_buf_.begin() + static_cast<ptrdiff_t>(len - avail));
    }
    tx_buf_.insert(tx_buf_.end(), data, data + len);
}

void ArduinoLink::close_tcp_client() {
#ifdef _WIN32
    if (is_valid_sock(client_sock_)) {
        closesocket(static_cast<SOCKET>(client_sock_));
        client_sock_ = static_cast<uintptr_t>(kBadSock);
    }
#else
    if (client_fd_ >= 0) {
        ::close(client_fd_);
        client_fd_ = -1;
    }
#endif
    tx_buf_.clear();
}

void ArduinoLink::close() {
    close_tcp_client();
#ifdef _WIN32
    if (is_valid_sock(listen_sock_)) {
        closesocket(static_cast<SOCKET>(listen_sock_));
        listen_sock_ = static_cast<uintptr_t>(kBadSock);
    }
    if (serial_handle_ != INVALID_HANDLE_VALUE) {
        CloseHandle(static_cast<HANDLE>(serial_handle_));
        serial_handle_ = INVALID_HANDLE_VALUE;
    }
    if (wsa_started_) {
        WSACleanup();
        wsa_started_ = false;
    }
#else
    if (listen_fd_ >= 0) {
        ::close(listen_fd_);
        listen_fd_ = -1;
    }
    if (stream_fd_ >= 0) {
        ::close(stream_fd_);
        stream_fd_ = -1;
    }
    if (!pty_symlink_.empty()) {
        std::error_code ec;
        std::filesystem::path sp(pty_symlink_);
        if (std::filesystem::is_symlink(sp, ec) && !ec) {
            std::filesystem::remove(sp, ec);
        }
    }
#endif
    kind_ = Kind::None;
    tx_buf_.clear();
    endpoint_.clear();
    pty_slave_.clear();
    pty_symlink_.clear();
    bound_port_ = 0;
    has_prev_dsr_ = false;
    prev_dsr_ = false;
    pty_peer_closed_ = true;
}

bool ArduinoLink::open_tcp(uint16_t port, std::string &err) {
    close();
#ifdef _WIN32
    WSADATA wsa{};
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        err = "WSAStartup failed";
        return false;
    }
    wsa_started_ = true;

    SOCKET s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (s == INVALID_SOCKET) {
        err = "Failed to create loopback TCP socket";
        close();
        return false;
    }
    BOOL reuse = TRUE;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char *>(&reuse), sizeof(reuse));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK); // 127.0.0.1 only
    addr.sin_port = htons(port);
    if (bind(s, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)) != 0) {
        err = "Failed to bind 127.0.0.1:" + std::to_string(port);
        closesocket(s);
        close();
        return false;
    }
    if (listen(s, 2) != 0) {
        err = "Failed to listen on 127.0.0.1:" + std::to_string(port);
        closesocket(s);
        close();
        return false;
    }
    u_long nb = 1;
    ioctlsocket(s, FIONBIO, &nb);

    sockaddr_in actual{};
    int actual_len = sizeof(actual);
    if (getsockname(s, reinterpret_cast<sockaddr *>(&actual), &actual_len) == 0) {
        bound_port_ = ntohs(actual.sin_port);
    } else {
        bound_port_ = port;
    }
    listen_sock_ = static_cast<uintptr_t>(s);
#else
    int s = ::socket(AF_INET, SOCK_STREAM, 0);
    if (s < 0) {
        err = "Failed to create loopback TCP socket";
        return false;
    }
    int reuse = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK); // 127.0.0.1 only
    addr.sin_port = htons(port);
    if (::bind(s, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)) != 0) {
        err = "Failed to bind 127.0.0.1:" + std::to_string(port) + ": " + std::strerror(errno);
        ::close(s);
        return false;
    }
    if (::listen(s, 2) != 0) {
        err = "Failed to listen on 127.0.0.1:" + std::to_string(port);
        ::close(s);
        return false;
    }
    int flags = fcntl(s, F_GETFL, 0);
    if (flags >= 0) fcntl(s, F_SETFL, flags | O_NONBLOCK);

    sockaddr_in actual{};
    socklen_t actual_len = sizeof(actual);
    if (getsockname(s, reinterpret_cast<sockaddr *>(&actual), &actual_len) == 0) {
        bound_port_ = ntohs(actual.sin_port);
    } else {
        bound_port_ = port;
    }
    listen_fd_ = s;
#endif
    kind_ = Kind::Tcp;
    endpoint_ = "net:127.0.0.1:" + std::to_string(bound_port_);
    return true;
}

bool ArduinoLink::open_serial(const std::string &port_name, std::string &err) {
    close();
    if (port_name.empty()) {
        err = "Empty serial port name";
        return false;
    }
#ifdef _WIN32
    std::string full = port_name;
    if (full.rfind("\\\\.\\", 0) != 0) {
        full = "\\\\.\\" + full;
    }
    std::wstring wpath = path_from_string(full).wstring();
    HANDLE h = CreateFileW(wpath.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr,
                           OPEN_EXISTING, 0, nullptr);
    if (h == INVALID_HANDLE_VALUE) {
        err = "Could not open serial port: " + port_name;
        return false;
    }
    DCB dcb{};
    dcb.DCBlength = sizeof(dcb);
    if (GetCommState(h, &dcb)) {
        dcb.BaudRate = CBR_115200;
        dcb.ByteSize = 8;
        dcb.Parity = NOPARITY;
        dcb.StopBits = ONESTOPBIT;
        dcb.fBinary = TRUE;
        dcb.fOutxCtsFlow = FALSE;
        dcb.fOutxDsrFlow = FALSE;
        dcb.fDtrControl = DTR_CONTROL_ENABLE;
        dcb.fRtsControl = RTS_CONTROL_ENABLE;
        dcb.fOutX = FALSE;
        dcb.fInX = FALSE;
        SetCommState(h, &dcb);
    }
    COMMTIMEOUTS to{};
    to.ReadIntervalTimeout = MAXDWORD; // Non-blocking ReadFile
    SetCommTimeouts(h, &to);
    PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);

    DWORD status = 0;
    if (GetCommModemStatus(h, &status)) {
        has_prev_dsr_ = true;
        prev_dsr_ = (status & MS_DSR_ON) != 0;
    }
    serial_handle_ = h;
#else
    int fd = ::open(port_name.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        err = "Could not open serial port '" + port_name + "': " + std::strerror(errno);
        return false;
    }
    termios tio{};
    if (tcgetattr(fd, &tio) == 0) {
        cfmakeraw(&tio);
        cfsetispeed(&tio, B115200);
        cfsetospeed(&tio, B115200);
        tio.c_cflag |= (CLOCAL | CREAD);
        tio.c_cc[VMIN] = 0;
        tio.c_cc[VTIME] = 0;
        tcsetattr(fd, TCSANOW, &tio);
    }
    int status = 0;
    if (ioctl(fd, TIOCMGET, &status) == 0) {
        has_prev_dsr_ = true;
        prev_dsr_ = (status & TIOCM_DSR) != 0;
    }
    stream_fd_ = fd;
#endif
    kind_ = Kind::Serial;
    endpoint_ = port_name;
    return true;
}

bool ArduinoLink::open_pty(const std::string &symlink_path, std::string &err) {
    close();
#ifdef _WIN32
    (void) symlink_path;
    err = "--arduino-pty is only supported on POSIX/Linux (on Windows, use --arduino-tcp or --arduino-serial with com0com)";
    return false;
#else
    int fd = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        err = std::string("posix_openpt failed: ") + std::strerror(errno);
        return false;
    }
    if (grantpt(fd) != 0 || unlockpt(fd) != 0) {
        err = std::string("grantpt/unlockpt failed: ") + std::strerror(errno);
        ::close(fd);
        return false;
    }
    char slave_buf[256]{};
    if (ptsname_r(fd, slave_buf, sizeof(slave_buf)) != 0) {
        err = std::string("ptsname_r failed: ") + std::strerror(errno);
        ::close(fd);
        return false;
    }
    // Put slave into raw mode so avrdude bytes (0x30, 0x20, binary flash) are never echoed/cooked.
    int sfd = ::open(slave_buf, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (sfd >= 0) {
        termios tio{};
        if (tcgetattr(sfd, &tio) == 0) {
            cfmakeraw(&tio);
            cfsetispeed(&tio, B115200);
            cfsetospeed(&tio, B115200);
            tcsetattr(sfd, TCSANOW, &tio);
        }
        ::close(sfd);
    }

    if (!symlink_path.empty()) {
        std::error_code ec;
        std::filesystem::path sp(symlink_path);
        std::filesystem::file_status st = std::filesystem::symlink_status(sp, ec);
        if (!ec && std::filesystem::exists(st)) {
            if (!std::filesystem::is_symlink(st)) {
                err = "Refusing to overwrite non-symlink PTY path: " + symlink_path;
                ::close(fd);
                return false;
            }
            std::filesystem::remove(sp, ec);
            if (ec) {
                err = "Failed to replace existing PTY symlink: " + symlink_path;
                ::close(fd);
                return false;
            }
        }
        std::filesystem::create_symlink(slave_buf, sp, ec);
        if (ec) {
            err = "Failed to create PTY symlink '" + symlink_path + "': " + ec.message();
            ::close(fd);
            return false;
        }
        pty_symlink_ = symlink_path;
    }

    stream_fd_ = fd;
    pty_slave_ = slave_buf;
    pty_peer_closed_ = true;
    kind_ = Kind::Pty;
    endpoint_ = pty_symlink_.empty() ? pty_slave_ : (pty_symlink_ + " -> " + pty_slave_);
    return true;
#endif
}

void ArduinoLink::arm_bootloader(int64_t now_ms, int64_t window_ms, bool trigger_reset) {
    stk_.arm(now_ms, window_ms, trigger_reset);
}

void ArduinoLink::send_mcu_tx(uint8_t byte) {
    if (kind_ == Kind::None) return;
    if (kind_ == Kind::Tcp) {
#ifdef _WIN32
        if (!is_valid_sock(client_sock_)) return;
#else
        if (client_fd_ < 0) return;
#endif
    }
    stk_.on_mcu_tx_byte(byte);
}

void ArduinoLink::flush_tx() {
    if (tx_buf_.empty()) return;
    uint8_t chunk[1024];
    while (!tx_buf_.empty()) {
        const size_t n = std::min(tx_buf_.size(), sizeof(chunk));
        for (size_t i = 0; i < n; ++i) chunk[i] = tx_buf_[i];
        size_t sent = 0;
        bool drop_client = false;

        if (kind_ == Kind::Tcp) {
#ifdef _WIN32
            if (!is_valid_sock(client_sock_)) { tx_buf_.clear(); return; }
            int r = send(static_cast<SOCKET>(client_sock_), reinterpret_cast<const char *>(chunk),
                         static_cast<int>(n), 0);
            if (r > 0) sent = static_cast<size_t>(r);
            else if (r == 0 || WSAGetLastError() != WSAEWOULDBLOCK) drop_client = true;
#else
            if (client_fd_ < 0) { tx_buf_.clear(); return; }
#ifdef MSG_NOSIGNAL
            ssize_t r = ::send(client_fd_, chunk, n, MSG_NOSIGNAL);
#else
            ssize_t r = ::send(client_fd_, chunk, n, 0);
#endif
            if (r > 0) sent = static_cast<size_t>(r);
            else if (r == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) drop_client = true;
#endif
        } else if (kind_ == Kind::Serial || kind_ == Kind::Pty) {
#ifdef _WIN32
            if (serial_handle_ == INVALID_HANDLE_VALUE) { tx_buf_.clear(); return; }
            DWORD written = 0;
            if (WriteFile(static_cast<HANDLE>(serial_handle_), chunk, static_cast<DWORD>(n), &written, nullptr)) {
                sent = static_cast<size_t>(written);
            }
#else
            if (stream_fd_ < 0) { tx_buf_.clear(); return; }
            ssize_t r = ::write(stream_fd_, chunk, n);
            if (r > 0) sent = static_cast<size_t>(r);
#endif
        }

        if (drop_client) {
            close_tcp_client();
            return;
        }
        if (sent == 0u) break;
        tx_buf_.erase(tx_buf_.begin(), tx_buf_.begin() + static_cast<ptrdiff_t>(sent));
    }
}

void ArduinoLink::poll(int64_t now_ms) {
    if (kind_ == Kind::None) return;

    uint8_t buf[kMaxRxPerPoll];
    size_t got = 0;

    if (kind_ == Kind::Tcp) {
#ifdef _WIN32
        if (is_valid_sock(listen_sock_)) {
            SOCKET c = accept(static_cast<SOCKET>(listen_sock_), nullptr, nullptr);
            if (c != INVALID_SOCKET) {
                close_tcp_client();
                u_long nb = 1;
                ioctlsocket(c, FIONBIO, &nb);
                BOOL nodelay = TRUE;
                setsockopt(c, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char *>(&nodelay), sizeof(nodelay));
                client_sock_ = static_cast<uintptr_t>(c);
                stk_.arm(now_ms, 2000, /*trigger_reset=*/true);
            }
        }
        if (is_valid_sock(client_sock_)) {
            int r = recv(static_cast<SOCKET>(client_sock_), reinterpret_cast<char *>(buf),
                         static_cast<int>(sizeof(buf)), 0);
            if (r > 0) {
                got = static_cast<size_t>(r);
            } else if (r == 0 || WSAGetLastError() != WSAEWOULDBLOCK) {
                close_tcp_client();
            }
        }
#else
        if (listen_fd_ >= 0) {
            int c = ::accept(listen_fd_, nullptr, nullptr);
            if (c >= 0) {
                close_tcp_client();
                int flags = fcntl(c, F_GETFL, 0);
                if (flags >= 0) fcntl(c, F_SETFL, flags | O_NONBLOCK);
                int nodelay = 1;
                setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
                client_fd_ = c;
                stk_.arm(now_ms, 2000, /*trigger_reset=*/true);
            }
        }
        if (client_fd_ >= 0) {
            ssize_t r = ::recv(client_fd_, buf, sizeof(buf), 0);
            if (r > 0) {
                got = static_cast<size_t>(r);
            } else if (r == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) {
                close_tcp_client();
            }
        }
#endif
    } else if (kind_ == Kind::Serial) {
#ifdef _WIN32
        if (serial_handle_ != INVALID_HANDLE_VALUE) {
            DWORD status = 0;
            if (GetCommModemStatus(static_cast<HANDLE>(serial_handle_), &status)) {
                bool dsr = (status & MS_DSR_ON) != 0;
                if (has_prev_dsr_ && prev_dsr_ && !dsr) {
                    stk_.arm(now_ms, 2000, /*trigger_reset=*/true);
                }
                has_prev_dsr_ = true;
                prev_dsr_ = dsr;
            }
            DWORD nread = 0;
            if (ReadFile(static_cast<HANDLE>(serial_handle_), buf, static_cast<DWORD>(sizeof(buf)), &nread, nullptr)) {
                got = static_cast<size_t>(nread);
            }
        }
#else
        if (stream_fd_ >= 0) {
            int status = 0;
            if (ioctl(stream_fd_, TIOCMGET, &status) == 0) {
                bool dsr = (status & TIOCM_DSR) != 0;
                if (has_prev_dsr_ && prev_dsr_ && !dsr) {
                    stk_.arm(now_ms, 2000, /*trigger_reset=*/true);
                }
                has_prev_dsr_ = true;
                prev_dsr_ = dsr;
            }
            ssize_t r = ::read(stream_fd_, buf, sizeof(buf));
            if (r > 0) got = static_cast<size_t>(r);
        }
#endif
    } else if (kind_ == Kind::Pty) {
#ifndef _WIN32
        if (stream_fd_ >= 0) {
            ssize_t r = ::read(stream_fd_, buf, sizeof(buf));
            if (r > 0) {
                if (pty_peer_closed_) {
                    pty_peer_closed_ = false;
                    // Fresh PTY client opened: arm bootloader sync window before delivering bytes.
                    stk_.arm(now_ms, 2000, /*trigger_reset=*/false);
                }
                got = static_cast<size_t>(r);
            } else if (r == 0 || (r < 0 && errno == EIO)) {
                pty_peer_closed_ = true;
            }
        }
#endif
    }

    for (size_t i = 0; i < got; ++i) {
        stk_.on_host_byte(buf[i], now_ms);
    }
    stk_.poll(now_ms);
    flush_tx();
}

} // namespace atmegavm
