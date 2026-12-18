#include "stk500.h"

#include <algorithm>
#include <cstring>

namespace atmegavm {
namespace {

constexpr uint8_t kStkOk          = 0x10u;
constexpr uint8_t kStkInsync      = 0x14u;
constexpr uint8_t kStkNosync      = 0x15u;
constexpr uint8_t kCrcEop         = 0x20u;

constexpr uint8_t kCmdGetSync     = 0x30u;
constexpr uint8_t kCmdGetSignOn   = 0x31u;
constexpr uint8_t kCmdGetParam    = 0x41u;
constexpr uint8_t kCmdSetDevice   = 0x42u;
constexpr uint8_t kCmdSetDevExt   = 0x45u;
constexpr uint8_t kCmdEnterProg   = 0x50u;
constexpr uint8_t kCmdLeaveProg   = 0x51u;
constexpr uint8_t kCmdChipErase   = 0x52u;
constexpr uint8_t kCmdLoadAddr    = 0x55u;
constexpr uint8_t kCmdUniversal   = 0x56u;
constexpr uint8_t kCmdProgPage    = 0x64u;
constexpr uint8_t kCmdReadPage    = 0x74u;
constexpr uint8_t kCmdReadSign    = 0x75u;

constexpr int64_t kProgIdleTimeoutMs = 10000;

} // namespace

Stk500Bootloader::Stk500Bootloader() : staged_flash_(kMaxFlashBytes, 0xFFu) {}

void Stk500Bootloader::set_signature(uint8_t s0, uint8_t s1, uint8_t s2) {
    sig_[0] = s0;
    sig_[1] = s1;
    sig_[2] = s2;
}

void Stk500Bootloader::set_flash_reader(std::function<uint8_t(size_t)> fn) {
    flash_reader_ = std::move(fn);
}

void Stk500Bootloader::set_flash_commit(std::function<void(const std::vector<uint8_t> &)> fn) {
    flash_commit_ = std::move(fn);
}

void Stk500Bootloader::set_reset_callback(std::function<void()> fn) {
    reset_cb_ = std::move(fn);
}

void Stk500Bootloader::set_serial_tx(std::function<void(const uint8_t *, size_t)> fn) {
    serial_tx_ = std::move(fn);
}

void Stk500Bootloader::set_uart_rx(std::function<void(uint8_t)> fn) {
    uart_rx_ = std::move(fn);
}

void Stk500Bootloader::arm(int64_t now_ms, int64_t window_ms, bool trigger_reset) {
    mode_ = Mode::Armed;
    deadline_ms_ = now_ms + std::max<int64_t>(100, window_ms);
    pending_sync_byte_ = false;
    reset_parser();
    flash_dirty_ = false;
    max_written_ = 0;
    if (trigger_reset && reset_cb_) {
        reset_cb_();
    }
}

void Stk500Bootloader::poll(int64_t now_ms) {
    if (mode_ == Mode::Armed && now_ms >= deadline_ms_) {
        mode_ = Mode::Idle;
        if (pending_sync_byte_) {
            pending_sync_byte_ = false;
            if (uart_rx_) uart_rx_(kCmdGetSync);
        }
    } else if (mode_ == Mode::Programming && now_ms >= deadline_ms_) {
        // Stalled upload session: discard uncommitted staged flash and return to app.
        mode_ = Mode::Idle;
        flash_dirty_ = false;
        max_written_ = 0;
        reset_parser();
    }
}

void Stk500Bootloader::send_bytes(const uint8_t *data, size_t len) {
    if (serial_tx_ && data && len > 0u) {
        serial_tx_(data, len);
    }
}

void Stk500Bootloader::send_ok() {
    const uint8_t resp[2] = {kStkInsync, kStkOk};
    send_bytes(resp, sizeof(resp));
}

void Stk500Bootloader::send_ok_byte(uint8_t val) {
    const uint8_t resp[3] = {kStkInsync, val, kStkOk};
    send_bytes(resp, sizeof(resp));
}

void Stk500Bootloader::send_nosync() {
    const uint8_t resp = kStkNosync;
    send_bytes(&resp, 1u);
}

void Stk500Bootloader::reset_parser() {
    parse_ = ParseState::Cmd;
    cmd_ = 0;
    arg_pos_ = 0;
    arg_expected_ = 0;
    page_len_ = 0;
    mem_type_ = 0;
    page_pos_ = 0;
}

void Stk500Bootloader::enter_programming(int64_t now_ms) {
    mode_ = Mode::Programming;
    deadline_ms_ = now_ms + kProgIdleTimeoutMs;
    pending_sync_byte_ = false;
    reset_parser();
    word_addr_ = 0;
    std::fill(staged_flash_.begin(), staged_flash_.end(), 0xFFu);
    flash_dirty_ = false;
    max_written_ = 0;
    send_ok();
}

void Stk500Bootloader::on_mcu_tx_byte(uint8_t byte) {
    if (mode_ == Mode::Idle) {
        send_bytes(&byte, 1u);
    }
}

void Stk500Bootloader::on_host_byte(uint8_t byte, int64_t now_ms) {
    poll(now_ms);

    if (mode_ == Mode::Idle) {
        if (uart_rx_) uart_rx_(byte);
        return;
    }

    if (mode_ == Mode::Armed) {
        if (!pending_sync_byte_) {
            if (byte == kCmdGetSync) {
                pending_sync_byte_ = true;
                return;
            }
            mode_ = Mode::Idle;
            if (uart_rx_) uart_rx_(byte);
            return;
        }
        if (byte == kCrcEop) {
            enter_programming(now_ms);
            return;
        }
        // Not a valid STK_GET_SYNC + CRC_EOP pair: pass both bytes to UART.
        pending_sync_byte_ = false;
        mode_ = Mode::Idle;
        if (uart_rx_) {
            uart_rx_(kCmdGetSync);
            uart_rx_(byte);
        }
        return;
    }

    // Mode::Programming
    deadline_ms_ = now_ms + kProgIdleTimeoutMs;
    switch (parse_) {
        case ParseState::Cmd:
            start_command(byte);
            break;

        case ParseState::ExpectEop:
            if (byte == kCrcEop) {
                finish_command();
            } else {
                reset_parser();
                send_nosync();
            }
            break;

        case ParseState::Param:
            args_[0] = byte;
            parse_ = ParseState::ExpectEop;
            break;

        case ParseState::FixedArgs:
            args_[arg_pos_++] = byte;
            if (arg_pos_ >= arg_expected_) {
                parse_ = ParseState::ExpectEop;
            }
            break;

        case ParseState::ExtLen:
            // AVR061: count byte includes itself (typically 5 -> 4 trailing bytes).
            if (byte < 1u || byte > 16u) {
                reset_parser();
                send_nosync();
            } else if (byte == 1u) {
                parse_ = ParseState::ExpectEop;
            } else {
                arg_pos_ = 0;
                arg_expected_ = static_cast<size_t>(byte - 1u);
                parse_ = ParseState::ExtArgs;
            }
            break;

        case ParseState::ExtArgs:
            args_[arg_pos_++] = byte;
            if (arg_pos_ >= arg_expected_) {
                parse_ = ParseState::ExpectEop;
            }
            break;

        case ParseState::PageLenHi:
            page_len_ = static_cast<uint16_t>(static_cast<uint16_t>(byte) << 8u);
            parse_ = ParseState::PageLenLo;
            break;

        case ParseState::PageLenLo:
            page_len_ = static_cast<uint16_t>(page_len_ | byte);
            if (page_len_ > kMaxPageBytes) {
                reset_parser();
                send_nosync();
            } else {
                parse_ = ParseState::PageMemType;
            }
            break;

        case ParseState::PageMemType:
            mem_type_ = byte;
            if (cmd_ == kCmdProgPage && page_len_ > 0u) {
                page_pos_ = 0;
                parse_ = ParseState::ProgData;
            } else {
                parse_ = ParseState::ExpectEop;
            }
            break;

        case ParseState::ProgData:
            page_buf_[page_pos_++] = byte;
            if (page_pos_ >= page_len_) {
                parse_ = ParseState::ExpectEop;
            }
            break;
    }
}

void Stk500Bootloader::start_command(uint8_t cmd) {
    cmd_ = cmd;
    arg_pos_ = 0;
    arg_expected_ = 0;
    switch (cmd) {
        case kCmdGetSync:
        case kCmdGetSignOn:
        case kCmdEnterProg:
        case kCmdLeaveProg:
        case kCmdChipErase:
        case kCmdReadSign:
            parse_ = ParseState::ExpectEop;
            break;
        case kCmdGetParam:
            parse_ = ParseState::Param;
            break;
        case kCmdSetDevice:
            arg_expected_ = 20u;
            parse_ = ParseState::FixedArgs;
            break;
        case kCmdSetDevExt:
            parse_ = ParseState::ExtLen;
            break;
        case kCmdLoadAddr:
            arg_expected_ = 2u;
            parse_ = ParseState::FixedArgs;
            break;
        case kCmdUniversal:
            arg_expected_ = 4u;
            parse_ = ParseState::FixedArgs;
            break;
        case kCmdProgPage:
        case kCmdReadPage:
            parse_ = ParseState::PageLenHi;
            break;
        default:
            // Unknown command: ignore trailing sync and return NOSYNC.
            reset_parser();
            send_nosync();
            break;
    }
}

void Stk500Bootloader::finish_command() {
    const uint8_t cmd = cmd_;
    switch (cmd) {
        case kCmdGetSync:
            send_ok();
            break;

        case kCmdGetSignOn: {
            const uint8_t resp[9] = {kStkInsync, 'A', 'V', 'R', ' ', 'S', 'T', 'K', kStkOk};
            send_bytes(resp, sizeof(resp));
            break;
        }

        case kCmdGetParam: {
            uint8_t val = 0x00u;
            if (args_[0] == 0x80u) val = 0x03u;      // HW_VER
            else if (args_[0] == 0x81u) val = 0x08u; // SW_MAJOR (Optiboot 8.0)
            else if (args_[0] == 0x82u) val = 0x00u; // SW_MINOR
            else if (args_[0] == 0x98u) val = 0x03u; // TOPCARD_DETECT
            send_ok_byte(val);
            break;
        }

        case kCmdSetDevice:
        case kCmdSetDevExt:
            send_ok();
            break;

        case kCmdEnterProg:
            send_ok();
            break;

        case kCmdChipErase:
            std::fill(staged_flash_.begin(), staged_flash_.end(), 0xFFu);
            flash_dirty_ = true;
            max_written_ = 0;
            send_ok();
            break;

        case kCmdLoadAddr:
            word_addr_ = static_cast<uint16_t>(args_[0] | (static_cast<uint16_t>(args_[1]) << 8u));
            send_ok();
            break;

        case kCmdUniversal: {
            uint8_t resp = 0x00u;
            if (args_[0] == 0x30u && args_[2] < 3u) {
                resp = sig_[args_[2]];
            } else if (args_[0] == 0xACu && args_[1] == 0x80u) {
                std::fill(staged_flash_.begin(), staged_flash_.end(), 0xFFu);
                flash_dirty_ = true;
                max_written_ = 0;
            }
            send_ok_byte(resp);
            break;
        }

        case kCmdProgPage: {
            if (mem_type_ == 'F') {
                flash_dirty_ = true;
                const size_t base = static_cast<size_t>(word_addr_) * 2u;
                for (size_t i = 0; i < page_len_; ++i) {
                    const size_t dst = base + i;
                    if (dst < kMaxFlashBytes) {
                        staged_flash_[dst] = page_buf_[i];
                        max_written_ = std::max(max_written_, dst + 1u);
                    }
                }
                word_addr_ = static_cast<uint16_t>(word_addr_ + (page_len_ / 2u));
            }
            send_ok();
            break;
        }

        case kCmdReadPage: {
            uint8_t out[kMaxPageBytes + 2u];
            out[0] = kStkInsync;
            if (mem_type_ == 'F') {
                const size_t base = static_cast<size_t>(word_addr_) * 2u;
                for (size_t i = 0; i < page_len_; ++i) {
                    const size_t src = base + i;
                    if (src >= kMaxFlashBytes) {
                        out[1u + i] = 0xFFu;
                    } else if (flash_dirty_) {
                        out[1u + i] = staged_flash_[src];
                    } else if (flash_reader_) {
                        out[1u + i] = flash_reader_(src);
                    } else {
                        out[1u + i] = 0x00u;
                    }
                }
                word_addr_ = static_cast<uint16_t>(word_addr_ + (page_len_ / 2u));
            } else {
                std::memset(out + 1u, 0xFF, page_len_);
            }
            out[1u + page_len_] = kStkOk;
            send_bytes(out, static_cast<size_t>(page_len_) + 2u);
            break;
        }

        case kCmdReadSign: {
            const uint8_t resp[5] = {kStkInsync, sig_[0], sig_[1], sig_[2], kStkOk};
            send_bytes(resp, sizeof(resp));
            break;
        }

        case kCmdLeaveProg: {
            send_ok();
            if (flash_dirty_) {
                size_t len = max_written_;
                if (len & 1u) ++len;
                len = std::min(len, kMaxFlashBytes);
                std::vector<uint8_t> image(staged_flash_.begin(), staged_flash_.begin() + len);
                flash_dirty_ = false;
                max_written_ = 0;
                mode_ = Mode::Idle;
                reset_parser();
                if (flash_commit_) {
                    flash_commit_(image);
                }
                return;
            }
            mode_ = Mode::Idle;
            break;
        }

        default:
            send_nosync();
            break;
    }
    reset_parser();
}

} // namespace atmegavm
