#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace atmegavm {

// Virtual Optiboot (STK500v1) bootloader state machine for `avrdude -c arduino`.
// Intercepts the STK500v1 handshake after a reset/connect window and commits uploaded
// flash pages atomically on STK_LEAVE_PROGMODE; otherwise forwards bytes transparently
// between the host port and the AVR USART (so Arduino Serial Monitor works on the same link).
class Stk500Bootloader {
public:
    static constexpr size_t kMaxFlashBytes = 32u * 1024u;
    static constexpr size_t kMaxPageBytes = 256u;

    enum class Mode { Idle, Armed, Programming };

    Stk500Bootloader();

    // Default signature is ATmega328P (Arduino Uno): 0x1E, 0x95, 0x0F.
    void set_signature(uint8_t s0, uint8_t s1, uint8_t s2);
    void set_flash_reader(std::function<uint8_t(size_t byte_addr)> fn);
    void set_flash_commit(std::function<void(const std::vector<uint8_t> &flash)> fn);
    void set_reset_callback(std::function<void()> fn);
    void set_serial_tx(std::function<void(const uint8_t *data, size_t len)> fn);
    void set_uart_rx(std::function<void(uint8_t byte)> fn);

    // Opens the bootloader sync window (e.g. on DTR/DSR reset or new TCP/PTY client).
    void arm(int64_t now_ms, int64_t window_ms = 2000, bool trigger_reset = true);
    void poll(int64_t now_ms);

    void on_host_byte(uint8_t byte, int64_t now_ms);
    void on_mcu_tx_byte(uint8_t byte);

    Mode mode() const { return mode_; }
    bool is_armed() const { return mode_ == Mode::Armed; }
    bool is_programming() const { return mode_ == Mode::Programming; }

private:
    enum class ParseState {
        Cmd,
        ExpectEop,
        Param,
        FixedArgs,
        ExtLen,
        ExtArgs,
        PageLenHi,
        PageLenLo,
        PageMemType,
        ProgData,
    };

    void send_bytes(const uint8_t *data, size_t len);
    void send_ok();
    void send_ok_byte(uint8_t val);
    void send_nosync();
    void reset_parser();
    void enter_programming(int64_t now_ms);
    void start_command(uint8_t cmd);
    void finish_command();

    Mode mode_ = Mode::Idle;
    int64_t deadline_ms_ = 0;
    bool pending_sync_byte_ = false; // Saw 0x30 while Armed; waiting for 0x20 (CRC_EOP)

    uint8_t sig_[3] = {0x1Eu, 0x95u, 0x0Fu};
    std::function<uint8_t(size_t)> flash_reader_;
    std::function<void(const std::vector<uint8_t> &)> flash_commit_;
    std::function<void()> reset_cb_;
    std::function<void(const uint8_t *, size_t)> serial_tx_;
    std::function<void(uint8_t)> uart_rx_;

    ParseState parse_ = ParseState::Cmd;
    uint8_t cmd_ = 0;
    uint8_t args_[24]{};
    size_t arg_pos_ = 0;
    size_t arg_expected_ = 0;
    uint16_t page_len_ = 0;
    uint8_t mem_type_ = 0;
    uint8_t page_buf_[kMaxPageBytes]{};
    size_t page_pos_ = 0;

    uint16_t word_addr_ = 0;
    std::vector<uint8_t> staged_flash_;
    bool flash_dirty_ = false;
    size_t max_written_ = 0;
};

} // namespace atmegavm
