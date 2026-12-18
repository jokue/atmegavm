#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "soc.h"

namespace atmegavm {

struct PinRef {
    enum class Kind : uint8_t { NC = 0, VCC, GND, PA, PB, PC, PD, PE };

    Kind    kind = Kind::NC;
    uint8_t bit  = 0; // 0..7 for PA..PE

    bool is_gpio() const {
        return kind == Kind::PA || kind == Kind::PB || kind == Kind::PC ||
               kind == Kind::PD || kind == Kind::PE;
    }

    int port_index() const {
        switch (kind) {
            case Kind::PA: return 0;
            case Kind::PB: return 1;
            case Kind::PC: return 2;
            case Kind::PD: return 3;
            case Kind::PE: return 4;
            default: return -1;
        }
    }

    std::string to_string() const;
    static bool parse(const std::string &name, PinRef &out);

    static PinRef gpio(Kind k, uint8_t b) { return PinRef{k, static_cast<uint8_t>(b & 7u)}; }
    static PinRef vcc() { return PinRef{Kind::VCC, 0}; }
    static PinRef gnd() { return PinRef{Kind::GND, 0}; }
    static PinRef nc()  { return PinRef{Kind::NC, 0}; }
};

enum class PullMode : uint8_t {
    None = 0, // Relies on internal MCU pull-up or external circuit
    Up   = 1, // External weak pull-up resistor to VCC
    Down = 2  // External weak pull-down resistor to GND
};

struct LedSpec {
    std::string label;
    PinRef  pin;
    bool    active_low = true; // true: anode=VCC, cathode=pin; false: anode=pin, cathode=GND
    uint8_t r = 0xEF, g = 0x44, b = 0x44;
};

struct ButtonSpec {
    std::string label;
    PinRef   pin;
    PullMode pull = PullMode::None;
    bool     toggle = false;      // false = momentary push button, true = latching switch
    bool     press_high = false;  // false = presses to GND, true = presses to VCC
    char     hotkey = 0;          // Optional '1'..'9' keyboard shortcut
};

struct Seg7Spec {
    std::string label;
    bool    common_anode = true;      // true = Common Anode (active-low segments), false = Common Cathode (active-high segments)
    PinRef  enable_pin = PinRef::vcc();
    bool    enable_active_high = true;
    PinRef  segments[8]{};            // 0=A, 1=B, 2=C, 3=D, 4=E, 5=F, 6=G, 7=DP
    uint8_t r = 0xEF, g = 0x44, b = 0x44;
};

struct AnalogSpec {
    std::string label;
    PinRef pin; // PA0..PA7 (ADC0..ADC7)
    int    initial_pct = 50; // 0..100%
};

struct I2cLcdSpec {
    std::string label = "LCD";
    uint8_t addr = 0x27u;
    int cols = 16;
    int rows = 2;
    bool blue = false;
};

struct I2cDeviceSpec {
    enum class Kind : uint8_t { Bme280 = 0, Bmp280, Bh1750, Ds3231, At24c };
    Kind kind = Kind::Bme280;
    std::string label;
    uint8_t addr = 0x76u;
    float temp_c = 22.5f;
    float pressure_hpa = 1013.25f;
    float humidity_pct = 48.0f;
    float lux = 450.0f;
    size_t size_bytes = 4096u;
};

struct BoardConfig {
    std::string name;
    std::string description;
    bool has_mcu = false;
    McuModel mcu = McuModel::ATmega32;
    bool has_oled = false;
    uint8_t oled_addr = 0x3Cu;
    bool oled_rotate_180 = false;
    bool has_shift_seg7 = false; // SPiCboard v3: 2x CA 7-seg on 74HC595 via SPI0 + PB2
    std::string skin;            // "", "ampel", "coffee", "arduino"
    std::vector<LedSpec>       leds;
    std::vector<ButtonSpec>    buttons;
    std::vector<Seg7Spec>      seg7s;
    std::vector<AnalogSpec>    analogs;
    std::vector<I2cLcdSpec>    lcds;
    std::vector<I2cDeviceSpec> i2c_devices;
};

// Built-in virtual board presets
BoardConfig make_preset_spicboard();
BoardConfig make_preset_breadboard();
BoardConfig make_preset_gpio_auto();
BoardConfig make_preset_spicboard_v3();
BoardConfig make_preset_ampel();
BoardConfig make_preset_coffee();
BoardConfig make_preset_arduino_uno();
BoardConfig make_preset_arduino_i2c_lab();

// Load a JSON .board configuration from text or file (supports // line comments)
bool load_board_config_from_string(const std::string &json_text, BoardConfig &out, std::string &err);
bool load_board_config_from_file(const std::string &path, BoardConfig &out, std::string &err);

// Resolve either a built-in preset name ("spicboard", "breadboard", "gpio") or a .board file path
bool load_board_preset_or_file(const std::string &spec, BoardConfig &out, std::string &err);

} // namespace atmegavm
