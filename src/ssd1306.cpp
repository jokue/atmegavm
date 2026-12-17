#include "ssd1306.h"

Ssd1306Display::Ssd1306Display(uint8_t addr_7bit) : addr_(addr_7bit) {
    reset();
}

void Ssd1306Display::reset() {
    gddram_.fill(0u);
    phase_ = Phase::Control;
    pending_cmd_ = 0;
    pending_args_ = 0;
    arg_pos_ = 0;
    addr_mode_ = 2u;
    col_start_ = 0u;
    col_end_ = 127u;
    page_start_ = 0u;
    page_end_ = 7u;
    col_ = 0u;
    page_ = 0u;
    start_line_ = 0u;
    display_offset_ = 0u;
    contrast_ = 0x7Fu;
    seg_remap_ = false;
    com_flip_ = false;
    inverse_ = false;
    entire_on_ = false;
    display_on_ = false;
    ever_touched_ = false;
}

bool Ssd1306Display::i2c_begin(bool is_read) {
    (void) is_read;
    phase_ = Phase::Control;
    ever_touched_ = true;
    return true;
}

bool Ssd1306Display::i2c_write(uint8_t byte) {
    ever_touched_ = true;
    switch (phase_) {
        case Phase::Control: {
            bool co = (byte & 0x80u) != 0u;
            bool dc = (byte & 0x40u) != 0u;
            if (dc) {
                phase_ = Phase::DataStream;
            } else {
                phase_ = co ? Phase::CmdSingle : Phase::CmdStream;
            }
            return true;
        }
        case Phase::CmdSingle:
            handle_command(byte);
            phase_ = Phase::Control;
            return true;
        case Phase::CmdStream:
            handle_command(byte);
            return true;
        case Phase::DataStream:
            write_data(byte);
            return true;
    }
    return true;
}

uint8_t Ssd1306Display::i2c_read(bool ack) {
    (void) ack;
    // Status register: bit 6 = display off
    return display_on_ ? 0x00u : 0x40u;
}

void Ssd1306Display::i2c_stop() {
    phase_ = Phase::Control;
}

void Ssd1306Display::handle_command(uint8_t cmd) {
    if (pending_args_ > 0u) {
        if (arg_pos_ < sizeof(arg_buf_)) {
            arg_buf_[arg_pos_++] = cmd;
        }
        --pending_args_;
        if (pending_args_ > 0u) {
            return;
        }
        switch (pending_cmd_) {
            case 0x20u: // Set Memory Addressing Mode
                addr_mode_ = arg_buf_[0] & 0x03u;
                break;
            case 0x21u: // Set Column Address
                col_start_ = arg_buf_[0] & 0x7Fu;
                col_end_ = arg_buf_[1] & 0x7Fu;
                if (col_start_ > col_end_) col_end_ = col_start_;
                col_ = col_start_;
                break;
            case 0x22u: // Set Page Address
                page_start_ = arg_buf_[0] & 0x07u;
                page_end_ = arg_buf_[1] & 0x07u;
                if (page_start_ > page_end_) page_end_ = page_start_;
                page_ = page_start_;
                break;
            case 0x81u: // Contrast
                contrast_ = arg_buf_[0];
                break;
            case 0xD3u: // Display Offset
                display_offset_ = arg_buf_[0] & 0x3Fu;
                break;
            default:
                break;
        }
        pending_cmd_ = 0;
        arg_pos_ = 0;
        return;
    }

    if (cmd <= 0x0Fu) {
        col_ = static_cast<uint8_t>((col_ & 0x70u) | (cmd & 0x0Fu));
    } else if (cmd >= 0x10u && cmd <= 0x1Fu) {
        col_ = static_cast<uint8_t>((col_ & 0x0Fu) | ((cmd & 0x07u) << 4u));
    } else if (cmd >= 0x40u && cmd <= 0x7Fu) {
        start_line_ = cmd & 0x3Fu;
    } else if (cmd >= 0xB0u && cmd <= 0xB7u) {
        page_ = cmd & 0x07u;
    } else {
        switch (cmd) {
            case 0x20u: case 0x81u: case 0x8Du: case 0xA8u: case 0xD3u:
            case 0xD5u: case 0xD9u: case 0xDAu: case 0xDBu:
                pending_cmd_ = cmd; pending_args_ = 1u; arg_pos_ = 0;
                break;
            case 0x21u: case 0x22u: case 0xA3u:
                pending_cmd_ = cmd; pending_args_ = 2u; arg_pos_ = 0;
                break;
            case 0x29u: case 0x2Au:
                pending_cmd_ = cmd; pending_args_ = 5u; arg_pos_ = 0;
                break;
            case 0x26u: case 0x27u:
                pending_cmd_ = cmd; pending_args_ = 6u; arg_pos_ = 0;
                break;
            case 0xA0u: seg_remap_ = false; break;
            case 0xA1u: seg_remap_ = true;  break;
            case 0xA4u: entire_on_ = false; break;
            case 0xA5u: entire_on_ = true;  break;
            case 0xA6u: inverse_ = false;   break;
            case 0xA7u: inverse_ = true;    break;
            case 0xAEu: display_on_ = false; break;
            case 0xAFu: display_on_ = true;  break;
            case 0xC0u: com_flip_ = false;  break;
            case 0xC8u: com_flip_ = true;   break;
            default: break;
        }
    }
}

void Ssd1306Display::write_data(uint8_t byte) {
    if (page_ < kPages && col_ < kWidth) {
        gddram_[static_cast<size_t>(page_) * kWidth + col_] = byte;
    }
    if (addr_mode_ == 0u) { // Horizontal
        if (col_ >= col_end_) {
            col_ = col_start_;
            page_ = (page_ >= page_end_) ? page_start_ : static_cast<uint8_t>(page_ + 1u);
        } else {
            ++col_;
        }
    } else if (addr_mode_ == 1u) { // Vertical
        if (page_ >= page_end_) {
            page_ = page_start_;
            col_ = (col_ >= col_end_) ? col_start_ : static_cast<uint8_t>(col_ + 1u);
        } else {
            ++page_;
        }
    } else { // Page addressing (default)
        col_ = static_cast<uint8_t>((col_ + 1u) & 0x7Fu);
    }
}

bool Ssd1306Display::pixel(int x, int y) const {
    if (!display_on_ || x < 0 || x >= kWidth || y < 0 || y >= kHeight) {
        return false;
    }
    if (entire_on_) {
        return !inverse_;
    }
    // Standard 0.96" SSD1306 modules mount the glass 180 deg rotated (4-pin header at top),
    // so firmware sends 0xA1 (segment remap) + 0xC8 (COM scan dec) for upright (0,0) = top-left.
    int sx = seg_remap_ ? x : (kWidth - 1 - x);
    int sy = com_flip_ ? y : (kHeight - 1 - y);
    sy = (sy + static_cast<int>(start_line_) + static_cast<int>(display_offset_)) & 63;
    uint8_t b = gddram_[static_cast<size_t>(sy >> 3) * kWidth + static_cast<size_t>(sx)];
    bool lit = ((b >> (sy & 7)) & 1u) != 0u;
    return inverse_ ? !lit : lit;
}
