#pragma once

#include <array>
#include <cstdint>

#include "vtwi.h"

// 128x64 monochrome SSD1306 OLED controller over I2C (7-bit address 0x3C / 8-bit 0x78).
class Ssd1306Display : public I2cDevice {
public:
    static constexpr int kWidth = 128;
    static constexpr int kHeight = 64;
    static constexpr int kPages = 8;

    explicit Ssd1306Display(uint8_t addr_7bit = 0x3Cu);

    void reset();
    void set_address(uint8_t addr_7bit) { addr_ = static_cast<uint8_t>(addr_7bit & 0x7Fu); }

    uint8_t address_7bit() const override { return addr_; }
    bool i2c_begin(bool is_read) override;
    bool i2c_write(uint8_t byte) override;
    uint8_t i2c_read(bool ack) override;
    void i2c_stop() override;

    bool is_on() const { return display_on_; }
    bool has_activity() const { return ever_touched_; }
    uint8_t contrast() const { return contrast_; }
    bool pixel(int x, int y) const;

private:
    uint8_t addr_ = 0x3Cu;
    std::array<uint8_t, kWidth * kPages> gddram_{};

    enum class Phase { Control, CmdSingle, CmdStream, DataStream };
    Phase phase_ = Phase::Control;

    uint8_t pending_cmd_ = 0;
    uint8_t pending_args_ = 0;
    uint8_t arg_buf_[8]{};
    uint8_t arg_pos_ = 0;

    uint8_t addr_mode_ = 2u; // 0=Horizontal, 1=Vertical, 2=Page (power-on default)
    uint8_t col_start_ = 0u;
    uint8_t col_end_ = 127u;
    uint8_t page_start_ = 0u;
    uint8_t page_end_ = 7u;
    uint8_t col_ = 0u;
    uint8_t page_ = 0u;
    uint8_t start_line_ = 0u;
    uint8_t display_offset_ = 0u;
    uint8_t contrast_ = 0x7Fu;
    bool seg_remap_ = false;
    bool com_flip_ = false;
    bool inverse_ = false;
    bool entire_on_ = false;
    bool display_on_ = false;
    bool ever_touched_ = false;

    void handle_command(uint8_t cmd);
    void write_data(uint8_t byte);
};
