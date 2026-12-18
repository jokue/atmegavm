#include "i2c_devices.h"

#include <algorithm>
#include <cmath>
#include <ctime>

namespace atmegavm {
namespace {

uint8_t to_bcd(int v) {
    v = std::clamp(v, 0, 99);
    return static_cast<uint8_t>(((v / 10) << 4) | (v % 10));
}

} // namespace

// --- Bme280Device ---

Bme280Device::Bme280Device(uint8_t addr_7bit, bool is_bmp280)
    : addr_(static_cast<uint8_t>(addr_7bit & 0x7Fu)), is_bmp280_(is_bmp280) {}

void Bme280Device::reset() {
    ctrl_hum_ = 0;
    ctrl_meas_ = 0;
    config_ = 0;
    reg_ptr_ = 0;
    expect_reg_ = true;
}

void Bme280Device::set_temperature_c(float c) { temp_c_ = std::clamp(c, -40.0f, 85.0f); }
void Bme280Device::set_pressure_hpa(float hpa) { pressure_hpa_ = std::clamp(hpa, 300.0f, 1100.0f); }
void Bme280Device::set_humidity_pct(float pct) { humidity_pct_ = std::clamp(pct, 0.0f, 100.0f); }

bool Bme280Device::i2c_begin(bool is_read) {
    expect_reg_ = !is_read;
    return true;
}

bool Bme280Device::i2c_write(uint8_t byte) {
    if (expect_reg_) {
        reg_ptr_ = byte;
        expect_reg_ = false;
        return true;
    }
    if (reg_ptr_ == 0xE0u && byte == 0xB6u) {
        reset();
    } else if (reg_ptr_ == 0xF2u) {
        ctrl_hum_ = byte;
    } else if (reg_ptr_ == 0xF4u) {
        ctrl_meas_ = byte;
    } else if (reg_ptr_ == 0xF5u) {
        config_ = byte;
    }
    // On BME280, writes are register/value pairs inside a single I2C transfer.
    expect_reg_ = true;
    return true;
}

uint8_t Bme280Device::read_register(uint8_t reg) const {
    // Simplified exact calibration constants (all unused terms = 0):
    //   dig_T1 = 20000 (0x4E20), dig_T2 = 16384 (0x4000), dig_T3 = 0
    //     -> t_fine = adc_T - 320000, T_C = t_fine / 5120.0
    //   dig_P1 = 32768 (0x8000), dig_P2..P9 = 0
    //     -> P_Pa = (1048576 - adc_P) * 6250.0 / 32768.0
    //   dig_H2 = 128   (0x0080), dig_H1/H3..H6 = 0
    //     -> H_%  = adc_H / 512.0
    switch (reg) {
        case 0x88u: return 0x20u; // dig_T1 LSB
        case 0x89u: return 0x4Eu; // dig_T1 MSB
        case 0x8Au: return 0x00u; // dig_T2 LSB
        case 0x8Bu: return 0x40u; // dig_T2 MSB
        case 0x8Eu: return 0x00u; // dig_P1 LSB
        case 0x8Fu: return 0x80u; // dig_P1 MSB
        case 0xD0u: return is_bmp280_ ? 0x58u : 0x60u; // Chip ID
        case 0xE1u: return is_bmp280_ ? 0x00u : 0x80u; // dig_H2 LSB
        case 0xE2u: return 0x00u;                      // dig_H2 MSB
        case 0xF2u: return ctrl_hum_;
        case 0xF3u: return 0x00u; // Status: idle / ready
        case 0xF4u: return ctrl_meas_;
        case 0xF5u: return config_;
        default: break;
    }

    if (reg >= 0xF7u && reg <= 0xFEu) {
        const uint32_t adc_t = static_cast<uint32_t>(
            std::clamp<long long>(std::llround(320000.0 + static_cast<double>(temp_c_) * 5120.0),
                                  0, 0xFFFFF));
        const uint32_t adc_p = static_cast<uint32_t>(
            std::clamp<long long>(std::llround(1048576.0 - static_cast<double>(pressure_hpa_) * 100.0 * 32768.0 / 6250.0),
                                  0, 0xFFFFF));
        const uint16_t adc_h = is_bmp280_ ? 0u : static_cast<uint16_t>(
            std::clamp<long long>(std::llround(static_cast<double>(humidity_pct_) * 512.0),
                                  0, 0xFFFF));
        switch (reg) {
            case 0xF7u: return static_cast<uint8_t>((adc_p >> 12u) & 0xFFu);
            case 0xF8u: return static_cast<uint8_t>((adc_p >> 4u) & 0xFFu);
            case 0xF9u: return static_cast<uint8_t>((adc_p & 0x0Fu) << 4u);
            case 0xFAu: return static_cast<uint8_t>((adc_t >> 12u) & 0xFFu);
            case 0xFBu: return static_cast<uint8_t>((adc_t >> 4u) & 0xFFu);
            case 0xFCu: return static_cast<uint8_t>((adc_t & 0x0Fu) << 4u);
            case 0xFDu: return static_cast<uint8_t>((adc_h >> 8u) & 0xFFu);
            case 0xFEu: return static_cast<uint8_t>(adc_h & 0xFFu);
            default: break;
        }
    }
    return 0x00u;
}

uint8_t Bme280Device::i2c_read(bool ack) {
    (void) ack;
    const uint8_t v = read_register(reg_ptr_);
    reg_ptr_ = static_cast<uint8_t>(reg_ptr_ + 1u);
    return v;
}

void Bme280Device::i2c_stop() {
    expect_reg_ = true;
}

// --- Ds3231Device ---

Ds3231Device::Ds3231Device(uint8_t addr_7bit)
    : addr_(static_cast<uint8_t>(addr_7bit & 0x7Fu)) {
    latch_time_regs();
}

void Ds3231Device::reset() {
    ctrl_ = 0x1Cu;
    status_ = 0x00u;
    reg_ptr_ = 0;
    expect_reg_ = true;
    time_dirty_ = false;
}

void Ds3231Device::set_fixed_datetime(int year, int month, int day, int dow, int hour, int minute, int second) {
    has_fixed_time_ = true;
    regs_[0] = to_bcd(second);
    regs_[1] = to_bcd(minute);
    regs_[2] = to_bcd(hour);
    regs_[3] = to_bcd(std::clamp(dow, 1, 7));
    regs_[4] = to_bcd(std::clamp(day, 1, 31));
    regs_[5] = to_bcd(std::clamp(month, 1, 12));
    regs_[6] = to_bcd(std::clamp(year - 2000, 0, 99));
}

void Ds3231Device::latch_time_regs() {
    if (has_fixed_time_) return;
    std::time_t now = std::time(nullptr);
    std::tm tm_val{};
#ifdef _WIN32
    localtime_s(&tm_val, &now);
#else
    localtime_r(&now, &tm_val);
#endif
    regs_[0] = to_bcd(tm_val.tm_sec);
    regs_[1] = to_bcd(tm_val.tm_min);
    regs_[2] = to_bcd(tm_val.tm_hour);
    regs_[3] = to_bcd(tm_val.tm_wday == 0 ? 7 : tm_val.tm_wday);
    regs_[4] = to_bcd(tm_val.tm_mday);
    regs_[5] = to_bcd(tm_val.tm_mon + 1);
    regs_[6] = to_bcd(std::clamp(tm_val.tm_year - 100, 0, 99));
}

void Ds3231Device::commit_written_time() {
    if (time_dirty_) {
        has_fixed_time_ = true;
        time_dirty_ = false;
    }
}

bool Ds3231Device::i2c_begin(bool is_read) {
    if (is_read) {
        commit_written_time();
        latch_time_regs();
    }
    expect_reg_ = !is_read;
    return true;
}

bool Ds3231Device::i2c_write(uint8_t byte) {
    if (expect_reg_) {
        reg_ptr_ = static_cast<uint8_t>(byte % 0x13u);
        expect_reg_ = false;
        return true;
    }
    if (reg_ptr_ < 7u) {
        regs_[reg_ptr_] = byte;
        time_dirty_ = true;
    } else if (reg_ptr_ == 0x0Eu) {
        ctrl_ = byte;
    } else if (reg_ptr_ == 0x0Fu) {
        status_ = byte;
    }
    reg_ptr_ = static_cast<uint8_t>((reg_ptr_ + 1u) % 0x13u);
    return true;
}

uint8_t Ds3231Device::i2c_read(bool ack) {
    (void) ack;
    uint8_t v = 0x00u;
    if (reg_ptr_ < 7u) {
        v = regs_[reg_ptr_];
    } else if (reg_ptr_ == 0x0Eu) {
        v = ctrl_;
    } else if (reg_ptr_ == 0x0Fu) {
        v = status_;
    } else if (reg_ptr_ == 0x11u || reg_ptr_ == 0x12u) {
        int q = static_cast<int>(std::lround(std::clamp(temp_c_, -55.0f, 125.0f) * 4.0f));
        if (reg_ptr_ == 0x11u) v = static_cast<uint8_t>((q >> 2) & 0xFF);
        else v = static_cast<uint8_t>((q & 0x03) << 6);
    }
    reg_ptr_ = static_cast<uint8_t>((reg_ptr_ + 1u) % 0x13u);
    return v;
}

void Ds3231Device::i2c_stop() {
    commit_written_time();
    expect_reg_ = true;
}

// --- Pcf8574LcdDevice ---

Pcf8574LcdDevice::Pcf8574LcdDevice(uint8_t addr_7bit, int cols, int rows)
    : addr_(static_cast<uint8_t>(addr_7bit & 0x7Fu)),
      cols_(std::clamp(cols, 8, 20)),
      rows_(rows >= 4 ? 4 : 2) {
    reset();
}

void Pcf8574LcdDevice::reset() {
    ddram_.fill(' ');
    last_pcf_ = 0;
    backlight_ = true;
    display_on_ = true;
    four_bit_mode_ = false;
    have_high_nibble_ = false;
    high_nibble_ = 0;
    increment_ = true;
    ddram_addr_ = 0;
    writing_cgram_ = false;
}

bool Pcf8574LcdDevice::i2c_begin(bool is_read) {
    (void) is_read;
    return true;
}

bool Pcf8574LcdDevice::i2c_write(uint8_t byte) {
    const bool prev_en = (last_pcf_ & 0x04u) != 0u;
    const bool prev_rw = (last_pcf_ & 0x02u) != 0u;
    const bool prev_rs = (last_pcf_ & 0x01u) != 0u;
    const bool en = (byte & 0x04u) != 0u;
    backlight_ = (byte & 0x08u) != 0u;
    if (prev_en && !en && !prev_rw) {
        latch_nibble(static_cast<uint8_t>((last_pcf_ >> 4u) & 0x0Fu), prev_rs);
    }
    last_pcf_ = byte;
    return true;
}

uint8_t Pcf8574LcdDevice::i2c_read(bool ack) {
    (void) ack;
    return last_pcf_;
}

void Pcf8574LcdDevice::i2c_stop() {}

void Pcf8574LcdDevice::latch_nibble(uint8_t nibble, bool rs) {
    if (!four_bit_mode_) {
        // Standard HD44780 4-bit entry: 0x03, 0x03, 0x03, 0x02 (RS=0).
        if (!rs && nibble == 0x02u) {
            four_bit_mode_ = true;
            have_high_nibble_ = false;
        }
        return;
    }
    if (!have_high_nibble_) {
        high_nibble_ = nibble;
        have_high_nibble_ = true;
        return;
    }
    have_high_nibble_ = false;
    const uint8_t full = static_cast<uint8_t>((high_nibble_ << 4u) | nibble);
    if (rs) write_char(full);
    else exec_command(full);
}

void Pcf8574LcdDevice::exec_command(uint8_t cmd) {
    if (cmd == 0x01u) {
        ddram_.fill(' ');
        ddram_addr_ = 0;
        writing_cgram_ = false;
    } else if ((cmd & 0xFEu) == 0x02u) {
        ddram_addr_ = 0;
        writing_cgram_ = false;
    } else if ((cmd & 0xFCu) == 0x04u) {
        increment_ = (cmd & 0x02u) != 0u;
    } else if ((cmd & 0xF8u) == 0x08u) {
        display_on_ = (cmd & 0x04u) != 0u;
    } else if ((cmd & 0xE0u) == 0x20u) {
        four_bit_mode_ = (cmd & 0x10u) == 0u;
    } else if ((cmd & 0xC0u) == 0x40u) {
        writing_cgram_ = true;
    } else if ((cmd & 0x80u) != 0u) {
        ddram_addr_ = static_cast<uint8_t>(cmd & 0x7Fu);
        writing_cgram_ = false;
    }
}

void Pcf8574LcdDevice::write_char(uint8_t ch) {
    if (writing_cgram_) return;
    char c = (ch >= 0x20u && ch <= 0x7Eu) ? static_cast<char>(ch) : ' ';
    ddram_[ddram_addr_ & 0x7Fu] = c;
    advance_cursor();
}

void Pcf8574LcdDevice::advance_cursor() {
    if (increment_) ddram_addr_ = static_cast<uint8_t>((ddram_addr_ + 1u) & 0x7Fu);
    else ddram_addr_ = static_cast<uint8_t>((ddram_addr_ - 1u) & 0x7Fu);
}

char Pcf8574LcdDevice::char_at(int row, int col) const {
    if (!display_on_ || row < 0 || row >= rows_ || col < 0 || col >= cols_) return ' ';
    static const uint8_t kRowBase[4] = {0x00u, 0x40u, 0x14u, 0x54u};
    return ddram_[(kRowBase[row] + static_cast<uint8_t>(col)) & 0x7Fu];
}

std::string Pcf8574LcdDevice::line(int row) const {
    if (row < 0 || row >= rows_) return {};
    std::string out(static_cast<size_t>(cols_), ' ');
    for (int c = 0; c < cols_; ++c) out[static_cast<size_t>(c)] = char_at(row, c);
    return out;
}

// --- At24cEepromDevice ---

At24cEepromDevice::At24cEepromDevice(uint8_t addr_7bit, size_t size_bytes)
    : addr_(static_cast<uint8_t>(addr_7bit & 0x7Fu)),
      mem_(std::clamp<size_t>(size_bytes, 256u, 65536u), 0xFFu) {}

void At24cEepromDevice::clear() {
    std::fill(mem_.begin(), mem_.end(), 0xFFu);
    addr_ptr_ = 0;
    addr_bytes_seen_ = 0;
}

bool At24cEepromDevice::i2c_begin(bool is_read) {
    if (!is_read) addr_bytes_seen_ = 0;
    return true;
}

bool At24cEepromDevice::i2c_write(uint8_t byte) {
    if (addr_bytes_seen_ == 0u) {
        addr_ptr_ = static_cast<uint16_t>((static_cast<uint16_t>(byte) << 8u) | (addr_ptr_ & 0x00FFu));
        addr_bytes_seen_ = 1u;
        return true;
    }
    if (addr_bytes_seen_ == 1u) {
        addr_ptr_ = static_cast<uint16_t>((addr_ptr_ & 0xFF00u) | byte);
        addr_bytes_seen_ = 2u;
        return true;
    }
    mem_[static_cast<size_t>(addr_ptr_) % mem_.size()] = byte;
    addr_ptr_ = static_cast<uint16_t>(addr_ptr_ + 1u);
    return true;
}

uint8_t At24cEepromDevice::i2c_read(bool ack) {
    (void) ack;
    const uint8_t v = mem_[static_cast<size_t>(addr_ptr_) % mem_.size()];
    addr_ptr_ = static_cast<uint16_t>(addr_ptr_ + 1u);
    return v;
}

void At24cEepromDevice::i2c_stop() {
    addr_bytes_seen_ = 0;
}

// --- Bh1750Device ---

Bh1750Device::Bh1750Device(uint8_t addr_7bit)
    : addr_(static_cast<uint8_t>(addr_7bit & 0x7Fu)) {}

void Bh1750Device::reset() {
    read_idx_ = 0;
}

void Bh1750Device::set_lux(float lux) {
    lux_ = std::clamp(lux, 0.0f, 54612.0f);
}

bool Bh1750Device::i2c_begin(bool is_read) {
    if (is_read) read_idx_ = 0;
    return true;
}

bool Bh1750Device::i2c_write(uint8_t byte) {
    if (byte == 0x07u || byte == 0x00u) read_idx_ = 0;
    return true;
}

uint8_t Bh1750Device::i2c_read(bool ack) {
    (void) ack;
    const uint16_t raw = static_cast<uint16_t>(
        std::clamp<long long>(std::llround(static_cast<double>(lux_) * 1.2), 0, 65535));
    const uint8_t v = (read_idx_ == 0u) ? static_cast<uint8_t>(raw >> 8u) : static_cast<uint8_t>(raw & 0xFFu);
    read_idx_ ^= 1u;
    return v;
}

void Bh1750Device::i2c_stop() {
    read_idx_ = 0;
}

} // namespace atmegavm
