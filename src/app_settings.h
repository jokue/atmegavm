#pragma once

#include <cstdint>
#include <string>

namespace atmegavm {

// Persistent user preferences for the GUI (saved explicitly via the Settings panel).
// Network services remain strictly bound to 127.0.0.1 (loopback only) regardless of file contents.
struct AppSettings {
    bool mcp_enabled = false;
    uint16_t mcp_port = 7742u;
    bool arduino_tcp_enabled = false;
    uint16_t arduino_tcp_port = 4000u;
    uint8_t adc_noise_lsb = 0u;
    bool auto_reload = true;
    bool i2c_trace = false;
    bool oled_rotate_180 = false;
};

std::string default_settings_path();
bool load_app_settings(const std::string &path, AppSettings &out, std::string &err);
bool save_app_settings(const std::string &path, const AppSettings &cfg, std::string &err);

} // namespace atmegavm
