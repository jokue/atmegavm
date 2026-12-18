#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "vtwi.h"

namespace atmegavm {

// Bosch BME280 / BMP280 environmental sensor over I2C (default 0x76, alt 0x77).
// Uses exact simplified calibration coefficients so the official Bosch datasheet
// int32/int64/float compensation formulas (e.g. Adafruit_BME280 / Adafruit_BMP280)
// recover the configured temperature, pressure, and humidity directly.
class Bme280Device : public I2cDevice {
public:
    explicit Bme280Device(uint8_t addr_7bit = 0x76u, bool is_bmp280 = false);

    void reset();
    void set_temperature_c(float c);
    void set_pressure_hpa(float hpa);
    void set_humidity_pct(float pct);

    float temperature_c() const { return temp_c_; }
    float pressure_hpa() const { return pressure_hpa_; }
    float humidity_pct() const { return humidity_pct_; }

    uint8_t address_7bit() const override { return addr_; }
    bool i2c_begin(bool is_read) override;
    bool i2c_write(uint8_t byte) override;
    uint8_t i2c_read(bool ack) override;
    void i2c_stop() override;

private:
    uint8_t read_register(uint8_t reg) const;

    uint8_t addr_ = 0x76u;
    bool is_bmp280_ = false;
    float temp_c_ = 22.5f;
    float pressure_hpa_ = 1013.25f;
    float humidity_pct_ = 48.0f;

    uint8_t ctrl_hum_ = 0;
    uint8_t ctrl_meas_ = 0;
    uint8_t config_ = 0;
    uint8_t reg_ptr_ = 0;
    bool expect_reg_ = true;
};

// Maxim/Analog DS3231 precision I2C real-time clock (default 0x68).
// Returns host local wall-clock time plus any offset written via RTClib::adjust().
class Ds3231Device : public I2cDevice {
public:
    explicit Ds3231Device(uint8_t addr_7bit = 0x68u);

    void reset();
    void set_temperature_c(float c) { temp_c_ = c; }
    // Sets a fixed BCD snapshot (year 2000..2099) for deterministic tests.
    void set_fixed_datetime(int year, int month, int day, int dow, int hour, int minute, int second);

    uint8_t address_7bit() const override { return addr_; }
    bool i2c_begin(bool is_read) override;
    bool i2c_write(uint8_t byte) override;
    uint8_t i2c_read(bool ack) override;
    void i2c_stop() override;

private:
    void latch_time_regs();
    void commit_written_time();

    uint8_t addr_ = 0x68u;
    float temp_c_ = 22.5f;
    uint8_t ctrl_ = 0x1Cu;
    uint8_t status_ = 0x00u; // OSF = 0 (oscillator valid)
    uint8_t regs_[7]{};
    bool has_fixed_time_ = false;
    bool time_dirty_ = false;
    uint8_t reg_ptr_ = 0;
    bool expect_reg_ = true;
};

// HD44780 16x2 / 20x4 character LCD behind a standard PCF8574 I2C backpack (0x27 / 0x3F).
// Pin mapping: P0=RS, P1=RW, P2=EN, P3=Backlight, P4..P7=D4..D7 (LiquidCrystal_I2C default).
class Pcf8574LcdDevice : public I2cDevice {
public:
    Pcf8574LcdDevice(uint8_t addr_7bit = 0x27u, int cols = 16, int rows = 2);

    void reset();
    int cols() const { return cols_; }
    int rows() const { return rows_; }
    bool backlight() const { return backlight_; }
    bool display_on() const { return display_on_; }
    std::string line(int row) const;
    char char_at(int row, int col) const;

    uint8_t address_7bit() const override { return addr_; }
    bool i2c_begin(bool is_read) override;
    bool i2c_write(uint8_t byte) override;
    uint8_t i2c_read(bool ack) override;
    void i2c_stop() override;

private:
    void latch_nibble(uint8_t nibble, bool rs);
    void exec_command(uint8_t cmd);
    void write_char(uint8_t ch);
    void advance_cursor();

    uint8_t addr_ = 0x27u;
    int cols_ = 16;
    int rows_ = 2;
    std::array<char, 128> ddram_{};

    uint8_t last_pcf_ = 0;
    bool backlight_ = true;
    bool display_on_ = true;
    bool four_bit_mode_ = false;
    bool have_high_nibble_ = false;
    uint8_t high_nibble_ = 0;
    bool increment_ = true;
    uint8_t ddram_addr_ = 0;
    bool writing_cgram_ = false;
};

// AT24C32 / AT24C256 16-bit-addressed I2C serial EEPROM (default 0x50, 4 KiB..64 KiB).
class At24cEepromDevice : public I2cDevice {
public:
    At24cEepromDevice(uint8_t addr_7bit = 0x50u, size_t size_bytes = 4096u);

    void clear();
    size_t size() const { return mem_.size(); }
    uint8_t read_byte(size_t addr) const { return (addr < mem_.size()) ? mem_[addr] : 0xFFu; }
    void write_byte(size_t addr, uint8_t val) { if (addr < mem_.size()) mem_[addr] = val; }

    uint8_t address_7bit() const override { return addr_; }
    bool i2c_begin(bool is_read) override;
    bool i2c_write(uint8_t byte) override;
    uint8_t i2c_read(bool ack) override;
    void i2c_stop() override;

private:
    uint8_t addr_ = 0x50u;
    std::vector<uint8_t> mem_;
    uint16_t addr_ptr_ = 0;
    uint8_t addr_bytes_seen_ = 0;
};

// ROHM BH1750 ambient light sensor over I2C (default 0x23, alt 0x5C).
class Bh1750Device : public I2cDevice {
public:
    explicit Bh1750Device(uint8_t addr_7bit = 0x23u);

    void reset();
    void set_lux(float lux);
    float lux() const { return lux_; }

    uint8_t address_7bit() const override { return addr_; }
    bool i2c_begin(bool is_read) override;
    bool i2c_write(uint8_t byte) override;
    uint8_t i2c_read(bool ack) override;
    void i2c_stop() override;

private:
    uint8_t addr_ = 0x23u;
    float lux_ = 450.0f;
    uint8_t read_idx_ = 0;
};

} // namespace atmegavm
