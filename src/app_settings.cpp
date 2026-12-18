#include "app_settings.h"
#include "path_util.h"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace atmegavm {
namespace {

std::string trim(std::string s) {
    size_t a = 0;
    while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    size_t b = s.size();
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1u]))) --b;
    return s.substr(a, b - a);
}

bool parse_bool(const std::string &v, bool &out) {
    if (v == "1" || v == "true" || v == "yes" || v == "on") { out = true; return true; }
    if (v == "0" || v == "false" || v == "no" || v == "off") { out = false; return true; }
    return false;
}

bool parse_int(const std::string &v, int lo, int hi, int &out) {
    if (v.empty()) return false;
    errno = 0;
    char *endp = nullptr;
    long long n = std::strtoll(v.c_str(), &endp, 10);
    if (errno != 0 || !endp || *endp != '\0' || n < lo || n > hi) return false;
    out = static_cast<int>(n);
    return true;
}

} // namespace

std::string default_settings_path() {
#ifdef _WIN32
    wchar_t buf[1024]{};
    DWORD n = GetEnvironmentVariableW(L"APPDATA", buf, static_cast<DWORD>(sizeof(buf) / sizeof(buf[0])));
    if (n > 0u && n < static_cast<DWORD>(sizeof(buf) / sizeof(buf[0]))) {
        return utf8_from_wide(buf) + "\\atmegavm\\settings.cfg";
    }
    return "atmegavm_settings.cfg";
#else
    if (const char *xdg = std::getenv("XDG_CONFIG_HOME"); xdg && *xdg) {
        return std::string(xdg) + "/atmegavm/settings.cfg";
    }
    if (const char *home = std::getenv("HOME"); home && *home) {
        return std::string(home) + "/.config/atmegavm/settings.cfg";
    }
    return "atmegavm_settings.cfg";
#endif
}

bool load_app_settings(const std::string &path, AppSettings &out, std::string &err) {
    std::vector<uint8_t> buf;
    if (!read_file_bounded(path, 64u * 1024u, buf, err)) {
        return false;
    }
    std::string text(reinterpret_cast<const char *>(buf.data()), buf.size());
    std::istringstream iss(text);
    std::string line;
    AppSettings cfg = out;
    while (std::getline(iss, line)) {
        size_t hash = line.find('#');
        if (hash != std::string::npos) line.erase(hash);
        line = trim(line);
        if (line.empty()) continue;
        size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string k = trim(line.substr(0, eq));
        std::string v = trim(line.substr(eq + 1u));
        bool bv = false;
        int iv = 0;
        if (k == "mcp_enabled" && parse_bool(v, bv)) cfg.mcp_enabled = bv;
        else if (k == "mcp_port" && parse_int(v, 1, 65535, iv)) cfg.mcp_port = static_cast<uint16_t>(iv);
        else if (k == "arduino_tcp_enabled" && parse_bool(v, bv)) cfg.arduino_tcp_enabled = bv;
        else if (k == "arduino_tcp_port" && parse_int(v, 1, 65535, iv)) cfg.arduino_tcp_port = static_cast<uint16_t>(iv);
        else if (k == "adc_noise_lsb" && parse_int(v, 0, 16, iv)) cfg.adc_noise_lsb = static_cast<uint8_t>(iv);
        else if (k == "auto_reload" && parse_bool(v, bv)) cfg.auto_reload = bv;
        else if (k == "i2c_trace" && parse_bool(v, bv)) cfg.i2c_trace = bv;
        else if (k == "oled_rotate_180" && parse_bool(v, bv)) cfg.oled_rotate_180 = bv;
    }
    out = cfg;
    return true;
}

bool save_app_settings(const std::string &path, const AppSettings &cfg, std::string &err) {
    const std::filesystem::path fspath = path_from_string(path);
    std::error_code ec;
    if (fspath.has_parent_path()) {
        std::filesystem::create_directories(fspath.parent_path(), ec);
        if (ec) {
            err = "Could not create config directory: " + ec.message();
            return false;
        }
    }
    std::ofstream ofs(fspath, std::ios::binary | std::ios::trunc);
    if (!ofs.good()) {
        err = "Could not write settings file: " + path;
        return false;
    }
    ofs << "# atmegavm settings (network endpoints always bind 127.0.0.1)\n"
        << "mcp_enabled=" << (cfg.mcp_enabled ? "1" : "0") << "\n"
        << "mcp_port=" << static_cast<unsigned>(std::clamp<uint16_t>(cfg.mcp_port, 1u, 65535u)) << "\n"
        << "arduino_tcp_enabled=" << (cfg.arduino_tcp_enabled ? "1" : "0") << "\n"
        << "arduino_tcp_port=" << static_cast<unsigned>(std::clamp<uint16_t>(cfg.arduino_tcp_port, 1u, 65535u)) << "\n"
        << "adc_noise_lsb=" << static_cast<unsigned>(std::min<uint8_t>(cfg.adc_noise_lsb, 16u)) << "\n"
        << "auto_reload=" << (cfg.auto_reload ? "1" : "0") << "\n"
        << "i2c_trace=" << (cfg.i2c_trace ? "1" : "0") << "\n"
        << "oled_rotate_180=" << (cfg.oled_rotate_180 ? "1" : "0") << "\n";
    if (!ofs.good()) {
        err = "Failed to flush settings file: " + path;
        return false;
    }
    return true;
}

} // namespace atmegavm
