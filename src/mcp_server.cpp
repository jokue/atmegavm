#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <cerrno>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>
#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif
#endif

#include "mcp_server.h"
#include "gui/spicboard_ui.h"
#include "i2c_devices.h"
#include "json_lite.h"
#include "png_encode.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace atmegavm {
namespace {

std::string to_lower_str(std::string s) {
    for (char &c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

std::string trim_str(std::string s) {
    size_t a = 0;
    while (a < s.size() && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r' || s[a] == '\n')) ++a;
    size_t b = s.size();
    while (b > a && (s[b - 1u] == ' ' || s[b - 1u] == '\t' || s[b - 1u] == '\r' || s[b - 1u] == '\n')) --b;
    return s.substr(a, b - a);
}

#ifdef _WIN32
bool set_nonblock(SOCKET s) {
    u_long mode = 1;
    return ioctlsocket(s, FIONBIO, &mode) == 0;
}
#else
bool set_nonblock(int fd) {
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0) return false;
    return fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}
#endif

enum class ChunkState { Incomplete, Ok, Error };

ChunkState decode_chunked(const std::string &in, size_t max_bytes, std::string &out) {
    out.clear();
    size_t pos = 0;
    while (true) {
        size_t crlf = in.find("\r\n", pos);
        if (crlf == std::string::npos) return ChunkState::Incomplete;
        std::string sz_line = in.substr(pos, crlf - pos);
        size_t semi = sz_line.find(';');
        if (semi != std::string::npos) sz_line.erase(semi);
        sz_line = trim_str(sz_line);
        if (sz_line.empty()) return ChunkState::Error;
        char *endp = nullptr;
        unsigned long long sz = std::strtoull(sz_line.c_str(), &endp, 16);
        if (!endp || *endp != '\0') return ChunkState::Error;
        pos = crlf + 2u;
        if (sz == 0ull) {
            if (pos + 2u <= in.size() && in[pos] == '\r' && in[pos + 1u] == '\n') {
                return ChunkState::Ok;
            }
            size_t end_trail = in.find("\r\n\r\n", pos);
            return (end_trail != std::string::npos) ? ChunkState::Ok : ChunkState::Incomplete;
        }
        if (sz > max_bytes || out.size() > max_bytes - static_cast<size_t>(sz)) {
            return ChunkState::Error;
        }
        if (pos + static_cast<size_t>(sz) + 2u > in.size()) return ChunkState::Incomplete;
        if (in[pos + static_cast<size_t>(sz)] != '\r' || in[pos + static_cast<size_t>(sz) + 1u] != '\n') {
            return ChunkState::Error;
        }
        out.append(in, pos, static_cast<size_t>(sz));
        pos += static_cast<size_t>(sz) + 2u;
    }
}

bool parse_addr_json(const Json &args, const std::string &key, int &out) {
    const Json *v = args.get(key);
    if (!v) return false;
    if (v->is_number()) {
        int64_t n = args.get_i64(key, -1);
        if (n < 0 || n > 0x1000000) return false;
        out = static_cast<int>(n);
        return true;
    }
    if (v->is_string() && !v->s.empty()) {
        char *endp = nullptr;
        unsigned long n = std::strtoul(v->s.c_str(), &endp, 0);
        if (!endp || *endp != '\0' || n > 0x1000000ul) return false;
        out = static_cast<int>(n);
        return true;
    }
    return false;
}

Json tool_def(const char *name, const char *desc, Json props, const std::vector<const char *> &req = {}) {
    Json schema = Json::object();
    schema.set("type", "object").set("properties", std::move(props));
    if (!req.empty()) {
        Json ra = Json::array();
        for (const char *r : req) ra.push(Json::string(r));
        schema.set("required", std::move(ra));
    }
    Json t = Json::object();
    t.set("name", name).set("description", desc).set("inputSchema", std::move(schema));
    return t;
}

Json prop_str(const char *desc) { return Json::object().set("type", "string").set("description", desc); }
Json prop_int(const char *desc) { return Json::object().set("type", "integer").set("description", desc); }
Json prop_num(const char *desc) { return Json::object().set("type", "number").set("description", desc); }
Json prop_bool(const char *desc) { return Json::object().set("type", "boolean").set("description", desc); }
Json prop_arr(const char *desc, Json items) {
    return Json::object().set("type", "array").set("description", desc).set("items", std::move(items));
}
Json prop_obj(const char *desc, Json props) {
    return Json::object().set("type", "object").set("description", desc).set("properties", std::move(props));
}

Json make_tool_ok(const Json &payload) {
    Json content = Json::array();
    content.push(Json::object().set("type", "text").set("text", payload.dump()));
    Json res = Json::object();
    res.set("content", std::move(content)).set("isError", Json::boolean(false));
    if (payload.is_object()) res.set("structuredContent", payload);
    return res;
}

Json make_tool_err(const std::string &msg) {
    Json content = Json::array();
    content.push(Json::object().set("type", "text").set("text", msg));
    return Json::object().set("content", std::move(content)).set("isError", Json::boolean(true));
}

Json make_rpc_ok(const Json *id, Json result) {
    Json r = Json::object();
    r.set("jsonrpc", "2.0");
    r.set("id", id ? *id : Json::null());
    r.set("result", std::move(result));
    return r;
}

Json make_rpc_err(const Json *id, int code, const std::string &msg) {
    Json e = Json::object();
    e.set("code", Json::integer(code)).set("message", msg);
    Json r = Json::object();
    r.set("jsonrpc", "2.0");
    r.set("id", id ? *id : Json::null());
    r.set("error", std::move(e));
    return r;
}

Json build_tools_list() {
    Json tools = Json::array();
    tools.push(tool_def("get_state", "Return full structured snapshot of the MCU, ports, LEDs, 7-segment displays, buttons, analog/sensor sliders, LCDs, OLED, I2C bus, and USART tail.",
                        Json::object().set("refresh", prop_bool("Refresh duty-cycle/7-seg brightness before reading (default true)"))));
    tools.push(tool_def("get_registers", "Read AVR PC, SP, SREG (with decoded I/T/H/S/V/N/Z/C flags), R0..R31, X/Y/Z pairs, GPIO ports, and optional JIT stats.",
                        Json::object().set("include_jit", prop_bool("Include x86-64 JIT compiler stats"))));
    tools.push(tool_def("set_register", "Modify an AVR register (r0..r31, pc, sp, or sreg).",
                        Json::object()
                            .set("name", prop_str("Register name: r0..r31, pc (word address), sp, or sreg"))
                            .set("value", prop_int("Integer value to assign")),
                        {"name", "value"}));
    tools.push(tool_def("read_memory", "Read bytes from SRAM, Flash, internal EEPROM, AT24C I2C EEPROM, or I/O registers.",
                        Json::object()
                            .set("space", prop_str("Memory space: sram, flash, eeprom, at24c, or io"))
                            .set("address", prop_int("Start byte address (or hex string)"))
                            .set("length", prop_int("Number of bytes to read (1..4096)"))
                            .set("i2c_addr", prop_int("Optional 7-bit I2C address for at24c (default first attached)")),
                        {"space", "address", "length"}));
    tools.push(tool_def("write_memory", "Write bytes to SRAM, internal EEPROM, AT24C I2C EEPROM, or I/O registers.",
                        Json::object()
                            .set("space", prop_str("Memory space: sram, eeprom, at24c, or io"))
                            .set("address", prop_int("Start byte address"))
                            .set("hex", prop_str("Hex bytes string (e.g. 'deadbeef')"))
                            .set("bytes", prop_arr("Alternative array of byte integers 0..255", prop_int("Byte 0..255")))
                            .set("i2c_addr", prop_int("Optional 7-bit I2C address for at24c")),
                        {"space", "address"}));
    tools.push(tool_def("step", "Pause free-run and deterministically execute AVR instructions, clock cycles, or simulated milliseconds; refreshes LED/PWM and 7-segment brightness.",
                        Json::object()
                            .set("count", prop_int("Instruction count (1..10000000, default 1 if cycles/ms omitted)"))
                            .set("cycles", prop_int("AVR clock cycles to run (1..80000000)"))
                            .set("ms", prop_num("Simulated milliseconds at MCU default clock (0.001..5000)"))
                            .set("jit", prop_bool("Optional override: true=JIT, false=interpreter"))
                            .set("include_state", prop_bool("Attach full get_state object to result"))));
    tools.push(tool_def("control", "Control emulation execution and settings.",
                        Json::object()
                            .set("action", prop_str("Action: run, pause, reset, set_jit, set_turbo, set_mcu, set_adc_noise, set_oled_rotate, set_i2c_trace, set_auto_reload"))
                            .set("enabled", prop_bool("Boolean value for set_* toggles"))
                            .set("model", prop_str("MCU model for set_mcu: atmega32, atmega328p, atmega328pb"))
                            .set("lsb", prop_int("ADC noise LSB 0..16 for set_adc_noise"))
                            .set("rotated", prop_bool("180-deg OLED rotation for set_oled_rotate")),
                        {"action"}));
    tools.push(tool_def("list_boards", "List all built-in virtual board presets.", Json::object()));
    tools.push(tool_def("set_board", "Switch board preset by name/index, load a .board file path, or apply inline .board JSON.",
                        Json::object()
                            .set("spec", prop_str("Preset name (spicboard, breadboard, gpio, v3, ampel, coffee, uno, uno_i2c) or .board path"))
                            .set("preset", prop_int("Built-in preset index 0..7"))
                            .set("json", prop_str("Inline .board JSON text"))));
    tools.push(tool_def("load_firmware", "Load firmware from file path (.elf/.hex/.bin), inline Intel HEX, inline base64 bytes, or built-in demo 1..4.",
                        Json::object()
                            .set("path", prop_str("Local path to .elf, .hex, or .bin"))
                            .set("ihex", prop_str("Inline Intel HEX text"))
                            .set("base64", prop_str("Inline base64-encoded .bin/.elf/.hex bytes"))
                            .set("format", prop_str("Format hint for base64: bin, elf, or hex (default bin)"))
                            .set("label", prop_str("Optional display label"))
                            .set("demo", prop_int("Built-in demo index 1..4"))
                            .set("pause", prop_bool("Pause CPU immediately after loading (default false)"))));
    tools.push(tool_def("get_leds", "Return current LED states (lit, brightness 0..1, pin, label, active_low).", Json::object()));
    tools.push(tool_def("get_seg7", "Return 7-segment display data as structured JSON (segments a..g/dp, brightness, bitmask, decoded_char, combined text).", Json::object()));
    tools.push(tool_def("get_lcd", "Return PCF8574 HD44780 I2C character LCD contents (lines, backlight, display_on, address).", Json::object()));
    tools.push(tool_def("get_oled", "Return SSD1306 OLED status and optional Unicode Braille/ASCII preview.",
                        Json::object()
                            .set("ascii", prop_bool("Include text preview of the 128x64 framebuffer (default false)"))
                            .set("mode", prop_str("Preview mode when ascii=true: braille (default, 64x16) or ascii (64x32)"))));
    tools.push(tool_def("set_button", "Press, release, toggle, or pulse a board button or switch.",
                        Json::object()
                            .set("index", prop_int("Button index (0-based)"))
                            .set("label", prop_str("Button label (case-insensitive)"))
                            .set("pressed", prop_bool("Target state (true=pressed/on, false=released/off)"))
                            .set("toggle", prop_bool("Invert current button state"))
                            .set("pulse_cycles", prop_int("Press, step N cycles, then release"))));
    tools.push(tool_def("set_analog", "Set an analog potentiometer or sensor slider by index or label.",
                        Json::object()
                            .set("index", prop_int("Slider index (0-based)"))
                            .set("label", prop_str("Slider label (case-insensitive)"))
                            .set("pct", prop_int("Slider percentage 0..100"))
                            .set("mv", prop_int("Millivolts 0..5000 (for analog ADC sliders)"))
                            .set("temp_c", prop_num("Temperature in Celsius (for BME280 TEMP slider)"))
                            .set("humidity_pct", prop_num("Relative humidity 0..100% (for BME280 HUM slider)"))
                            .set("lux", prop_num("Illuminance in lux (for BH1750 LUX slider)"))));
    tools.push(tool_def("set_sensor", "Directly configure an attached I2C sensor (bme280/bmp280, bh1750, ds3231) and sync GUI sliders.",
                        Json::object()
                            .set("type", prop_str("Sensor type: bme280, bh1750, or ds3231"))
                            .set("addr", prop_int("Optional 7-bit I2C address"))
                            .set("temp_c", prop_num("Temperature in Celsius (bme280/ds3231)"))
                            .set("pressure_hpa", prop_num("Pressure in hPa 300..1100 (bme280)"))
                            .set("humidity_pct", prop_num("Humidity 0..100% (bme280)"))
                            .set("lux", prop_num("Illuminance 0..54612 lux (bh1750)"))
                            .set("year", prop_int("DS3231 fixed year 2000..2099"))
                            .set("month", prop_int("DS3231 fixed month 1..12"))
                            .set("day", prop_int("DS3231 fixed day 1..31"))
                            .set("dow", prop_int("DS3231 day of week 1..7"))
                            .set("hour", prop_int("DS3231 hour 0..23"))
                            .set("minute", prop_int("DS3231 minute 0..59"))
                            .set("second", prop_int("DS3231 second 0..59")),
                        {"type"}));
    tools.push(tool_def("set_gpio", "Drive an external logic level on a GPIO pin (or clear all injections).",
                        Json::object()
                            .set("port", prop_str("Port letter A..E"))
                            .set("bit", prop_int("Pin bit 0..7"))
                            .set("mode", prop_str("Mode: floating, low, or high"))
                            .set("clear_all", prop_bool("Clear all pin injections"))));
    tools.push(tool_def("usart_read", "Read USART/console output incrementally using monotonic byte offsets.",
                        Json::object()
                            .set("since", prop_int("Start byte offset (default 0)"))
                            .set("clear", prop_bool("Clear console buffer after reading"))));
    tools.push(tool_def("usart_send", "Inject bytes into the MCU USART RX queue.",
                        Json::object()
                            .set("text", prop_str("UTF-8/ASCII text to send"))
                            .set("hex", prop_str("Alternative hex bytes string"))));
    tools.push(tool_def("get_i2c_state", "List attached I2C device addresses, sensor readings, and recent I2C trace lines.",
                        Json::object().set("clear_trace", prop_bool("Clear stored trace history after reading"))));
    tools.push(tool_def("i2c_transfer", "Execute a raw I2C write and/or read (with Repeated START) on the MCU TWI controller.",
                        Json::object()
                            .set("addr", prop_int("7-bit I2C address (0x03..0x77)"))
                            .set("write_hex", prop_str("Optional hex bytes to write"))
                            .set("read_len", prop_int("Optional number of bytes to read (0..256)")),
                        {"addr"}));
    tools.push(tool_def("screenshot", "Capture a PNG screenshot of the full workbench or a cropped component region (e.g. seg7, lcd, oled, pcb, leds, gpio, console, cpu, i2c).",
                        Json::object()
                            .set("region", prop_str("Region name: full, pcb, leds, seg7, seg7:0, lcd, lcd:0, oled, i2c, gpio, console, cpu, settings"))
                            .set("rect", prop_obj("Optional custom crop {x, y, w, h}",
                                                  Json::object()
                                                      .set("x", prop_int("Left X coordinate in pixels"))
                                                      .set("y", prop_int("Top Y coordinate in pixels"))
                                                      .set("w", prop_int("Width in pixels"))
                                                      .set("h", prop_int("Height in pixels"))))
                            .set("scale", prop_num("1 (native, default) or 0.5 (half resolution)"))));
    tools.push(tool_def("vcd_control", "Inspect, start, or stop VCD logic-analyzer recording.",
                        Json::object()
                            .set("action", prop_str("Action: status, start, or stop"))
                            .set("path", prop_str("Output .vcd file path for start (default atmegavm_trace.vcd)")),
                        {"action"}));
    return Json::object().set("tools", std::move(tools));
}

Json build_resources_list() {
    auto res = [](const char *uri, const char *name, const char *desc, const char *mime) {
        return Json::object()
            .set("uri", uri)
            .set("name", name)
            .set("description", desc)
            .set("mimeType", mime);
    };
    Json arr = Json::array();
    arr.push(res("atmegavm://state", "Board & MCU State", "Complete JSON snapshot of CPU, GPIO, LEDs, 7-seg, LCD, OLED, I2C, and USART", "application/json"));
    arr.push(res("atmegavm://registers", "CPU Registers", "PC, SP, SREG, R0..R31, X/Y/Z, and GPIO port registers", "application/json"));
    arr.push(res("atmegavm://seg7", "7-Segment Displays", "Decoded 7-segment display states and per-segment brightness", "application/json"));
    arr.push(res("atmegavm://leds", "LED States", "LED lit flags and PWM brightness", "application/json"));
    arr.push(res("atmegavm://lcd", "I2C LCD Displays", "PCF8574 HD44780 text lines and backlight state", "application/json"));
    arr.push(res("atmegavm://usart", "USART Console Log", "Current USART console text buffer", "text/plain"));
    return Json::object().set("resources", std::move(arr));
}

} // namespace

char McpServer::decode_seg7_mask(uint8_t mask) {
    switch (mask & 0x7Fu) {
        case 0x00u: return ' ';
        case 0x3Fu: return '0';
        case 0x06u: return '1';
        case 0x5Bu: return '2';
        case 0x4Fu: return '3';
        case 0x66u: return '4';
        case 0x6Du: return '5';
        case 0x7Du: return '6';
        case 0x07u: return '7';
        case 0x7Fu: return '8';
        case 0x6Fu: return '9';
        case 0x77u: return 'A';
        case 0x7Cu: return 'b';
        case 0x39u: return 'C';
        case 0x58u: return 'c';
        case 0x5Eu: return 'd';
        case 0x79u: return 'E';
        case 0x71u: return 'F';
        case 0x76u: return 'H';
        case 0x74u: return 'h';
        case 0x1Eu: return 'J';
        case 0x38u: return 'L';
        case 0x37u: return 'n';
        case 0x54u: return 'n';
        case 0x5Cu: return 'o';
        case 0x73u: return 'P';
        case 0x50u: return 'r';
        case 0x78u: return 't';
        case 0x3Eu: return 'U';
        case 0x1Cu: return 'u';
        case 0x6Eu: return 'y';
        case 0x40u: return '-';
        case 0x08u: return '_';
        case 0x63u: return '^';
        default:    return '?';
    }
}

bool McpServer::is_allowed_host(const std::string &host, uint16_t bound_port) {
    const std::string h = to_lower_str(trim_str(host));
    if (h == "127.0.0.1" || h == "localhost") return true;
    const size_t colon = h.find(':');
    if (colon == std::string::npos) return false;
    const std::string name = h.substr(0, colon);
    const std::string port_s = h.substr(colon + 1u);
    if (name != "127.0.0.1" && name != "localhost") return false;
    if (port_s.empty() || port_s.size() > 5u) return false;
    int p = 0;
    for (char c : port_s) {
        if (c < '0' || c > '9') return false;
        p = p * 10 + (c - '0');
    }
    if (p < 1 || p > 65535) return false;
    return (bound_port == 0u) || (static_cast<uint16_t>(p) == bound_port);
}

bool McpServer::is_allowed_origin(const std::string &origin) {
    const std::string o = to_lower_str(trim_str(origin));
    if (o.empty()) return true;
    const char *p1 = "http://127.0.0.1";
    const char *p2 = "http://localhost";
    size_t rest_pos = 0;
    if (o.rfind(p1, 0) == 0) rest_pos = std::strlen(p1);
    else if (o.rfind(p2, 0) == 0) rest_pos = std::strlen(p2);
    else return false;
    if (rest_pos == o.size()) return true;
    if (o[rest_pos] == '/') return true;
    if (o[rest_pos] != ':') return false;
    size_t i = rest_pos + 1u;
    if (i >= o.size() || !std::isdigit(static_cast<unsigned char>(o[i]))) return false;
    while (i < o.size() && std::isdigit(static_cast<unsigned char>(o[i]))) ++i;
    return (i == o.size() || o[i] == '/');
}

McpServer::McpServer(SpicboardUi *ui) : ui_(ui) {}

McpServer::~McpServer() { stop(); }

std::string McpServer::endpoint() const {
    if (!listening_) return {};
    return "http://127.0.0.1:" + std::to_string(bound_port_) + "/mcp";
}

bool McpServer::start(uint16_t port, std::string &err) {
    stop();
#ifdef _WIN32
    WSADATA wsa{};
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        err = "WSAStartup failed";
        return false;
    }
    wsa_started_ = true;
    SOCKET s = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (s == INVALID_SOCKET) {
        err = "socket() failed (" + std::to_string(WSAGetLastError()) + ")";
        stop();
        return false;
    }
    BOOL reuse = TRUE;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char *>(&reuse), sizeof(reuse));
    if (!set_nonblock(s)) {
        closesocket(s);
        err = "ioctlsocket(FIONBIO) failed";
        stop();
        return false;
    }
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK); // Strictly 127.0.0.1
    addr.sin_port = htons(port);
    if (::bind(s, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)) != 0) {
        err = "bind(127.0.0.1:" + std::to_string(port) + ") failed (" + std::to_string(WSAGetLastError()) + ")";
        closesocket(s);
        stop();
        return false;
    }
    if (::listen(s, 8) != 0) {
        err = "listen() failed";
        closesocket(s);
        stop();
        return false;
    }
    sockaddr_in bound{};
    int blen = sizeof(bound);
    if (::getsockname(s, reinterpret_cast<sockaddr *>(&bound), &blen) == 0) {
        bound_port_ = ntohs(bound.sin_port);
    } else {
        bound_port_ = port;
    }
    listen_sock_ = static_cast<uintptr_t>(s);
#else
    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        err = "socket() failed";
        return false;
    }
    int reuse = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    if (!set_nonblock(fd)) {
        ::close(fd);
        err = "fcntl(O_NONBLOCK) failed";
        return false;
    }
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK); // Strictly 127.0.0.1
    addr.sin_port = htons(port);
    if (::bind(fd, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)) != 0) {
        err = "bind(127.0.0.1:" + std::to_string(port) + ") failed (errno " + std::to_string(errno) + ")";
        ::close(fd);
        return false;
    }
    if (::listen(fd, 8) != 0) {
        err = "listen() failed";
        ::close(fd);
        return false;
    }
    sockaddr_in bound{};
    socklen_t blen = sizeof(bound);
    if (::getsockname(fd, reinterpret_cast<sockaddr *>(&bound), &blen) == 0) {
        bound_port_ = ntohs(bound.sin_port);
    } else {
        bound_port_ = port;
    }
    listen_fd_ = fd;
#endif
    uint64_t seed = static_cast<uint64_t>(
                        std::chrono::steady_clock::now().time_since_epoch().count()) ^
                    reinterpret_cast<uintptr_t>(this) ^
                    (static_cast<uint64_t>(bound_port_) << 48u);
    char sbuf[24];
    snprintf(sbuf, sizeof(sbuf), "%016llx", static_cast<unsigned long long>(seed));
    session_id_ = sbuf;
    listening_ = true;
    err.clear();
    return true;
}

void McpServer::close_client(Client &c) {
#ifdef _WIN32
    if (static_cast<SOCKET>(c.sock) != INVALID_SOCKET) {
        closesocket(static_cast<SOCKET>(c.sock));
        c.sock = static_cast<uintptr_t>(INVALID_SOCKET);
    }
#else
    if (c.fd >= 0) {
        ::close(c.fd);
        c.fd = -1;
    }
#endif
}

void McpServer::stop() {
    for (auto &c : clients_) close_client(c);
    clients_.clear();
#ifdef _WIN32
    if (static_cast<SOCKET>(listen_sock_) != INVALID_SOCKET) {
        closesocket(static_cast<SOCKET>(listen_sock_));
        listen_sock_ = static_cast<uintptr_t>(INVALID_SOCKET);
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
#endif
    listening_ = false;
    bound_port_ = 0;
}

void McpServer::accept_pending(int64_t now_ms) {
    while (clients_.size() < kMaxClients) {
#ifdef _WIN32
        SOCKET cs = ::accept(static_cast<SOCKET>(listen_sock_), nullptr, nullptr);
        if (cs == INVALID_SOCKET) break;
        if (!set_nonblock(cs)) { closesocket(cs); continue; }
        BOOL nodelay = TRUE;
        setsockopt(cs, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char *>(&nodelay), sizeof(nodelay));
        Client c{};
        c.sock = static_cast<uintptr_t>(cs);
        c.last_active_ms = now_ms;
        clients_.push_back(std::move(c));
#else
        int cfd = ::accept(listen_fd_, nullptr, nullptr);
        if (cfd < 0) break;
        if (!set_nonblock(cfd)) { ::close(cfd); continue; }
        int nodelay = 1;
        setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
        Client c{};
        c.fd = cfd;
        c.last_active_ms = now_ms;
        clients_.push_back(std::move(c));
#endif
    }
}

void McpServer::queue_http(Client &c, int status, const char *reason, const std::string &body,
                           const char *content_type, const std::string &extra_headers) {
    char hdr[512];
    snprintf(hdr, sizeof(hdr),
             "HTTP/1.1 %d %s\r\n"
             "Content-Type: %s\r\n"
             "Content-Length: %zu\r\n"
             "Cache-Control: no-store\r\n"
             "Connection: close\r\n",
             status, reason, content_type, body.size());
    c.tx = hdr;
    c.tx += extra_headers;
    c.tx += "\r\n";
    c.tx += body;
    c.tx_off = 0;
    c.response_ready = true;
}

void McpServer::process_http_request(Client &c, const std::string &headers_raw, const std::string &body, bool &handled_any) {
    size_t line_end = headers_raw.find("\r\n");
    std::string req_line = (line_end == std::string::npos) ? headers_raw : headers_raw.substr(0, line_end);
    size_t sp1 = req_line.find(' ');
    size_t sp2 = (sp1 == std::string::npos) ? std::string::npos : req_line.find(' ', sp1 + 1u);
    if (sp1 == std::string::npos || sp2 == std::string::npos) {
        queue_http(c, 400, "Bad Request", "{\"error\":\"Malformed request line\"}");
        return;
    }
    const std::string method = req_line.substr(0, sp1);
    std::string target = req_line.substr(sp1 + 1u, sp2 - sp1 - 1u);
    size_t qpos = target.find('?');
    if (qpos != std::string::npos) target.erase(qpos);

    std::string host;
    std::string origin;
    size_t pos = (line_end == std::string::npos) ? headers_raw.size() : (line_end + 2u);
    while (pos < headers_raw.size()) {
        size_t e = headers_raw.find("\r\n", pos);
        if (e == std::string::npos) e = headers_raw.size();
        std::string line = headers_raw.substr(pos, e - pos);
        size_t col = line.find(':');
        if (col != std::string::npos) {
            std::string k = to_lower_str(trim_str(line.substr(0, col)));
            std::string v = trim_str(line.substr(col + 1u));
            if (k == "host") host = v;
            else if (k == "origin") origin = v;
        }
        pos = e + 2u;
    }

    if (host.empty()) {
        queue_http(c, 400, "Bad Request", "{\"error\":\"Missing Host header\"}");
        return;
    }
    if (!is_allowed_host(host, bound_port_)) {
        queue_http(c, 403, "Forbidden", "{\"error\":\"Forbidden Host header (loopback only)\"}");
        return;
    }
    if (!is_allowed_origin(origin)) {
        queue_http(c, 403, "Forbidden", "{\"error\":\"Forbidden Origin header (loopback only)\"}");
        return;
    }
    std::string cors;
    if (!origin.empty()) {
        cors = "Access-Control-Allow-Origin: " + origin + "\r\nVary: Origin\r\n"
               "Access-Control-Allow-Methods: POST, GET, DELETE, OPTIONS\r\n"
               "Access-Control-Allow-Headers: Content-Type, Accept, Mcp-Session-Id, MCP-Protocol-Version\r\n"
               "Access-Control-Expose-Headers: Mcp-Session-Id\r\n";
    }

    if (method == "OPTIONS") {
        queue_http(c, 204, "No Content", "", "text/plain", cors);
        return;
    }
    if (target == "/health" && method == "GET") {
        Json h = Json::object()
            .set("status", "ok")
            .set("service", "atmegavm-mcp")
            .set("loopback_only", Json::boolean(true))
            .set("port", Json::integer(bound_port_))
            .set("requests", Json::uinteger(request_count_));
        queue_http(c, 200, "OK", h.dump(), "application/json; charset=utf-8", cors);
        return;
    }
    if (target != "/mcp") {
        queue_http(c, 404, "Not Found", "{\"error\":\"Use POST /mcp or GET /health\"}",
                   "application/json; charset=utf-8", cors);
        return;
    }
    if (method == "DELETE") {
        queue_http(c, 204, "No Content", "", "text/plain", cors);
        return;
    }
    if (method != "POST") {
        queue_http(c, 405, "Method Not Allowed", "{\"error\":\"Use POST /mcp\"}",
                   "application/json; charset=utf-8", cors + "Allow: POST, DELETE, OPTIONS\r\n");
        return;
    }

    std::string reply;
    bool is_notif = false;
    bool parse_ok = handle_jsonrpc(body, reply, is_notif);
    handled_any = true;
    ++request_count_;
    std::string extra = cors + "Mcp-Session-Id: " + session_id_ + "\r\nMCP-Protocol-Version: 2025-03-26\r\n";
    if (is_notif) {
        queue_http(c, 202, "Accepted", "", "application/json; charset=utf-8", extra);
    } else if (!parse_ok) {
        queue_http(c, 400, "Bad Request", reply, "application/json; charset=utf-8", extra);
    } else {
        queue_http(c, 200, "OK", reply, "application/json; charset=utf-8", extra);
    }
}

void McpServer::service_client(Client &c, int64_t now_ms, bool &handled_any) {
    if (!c.response_ready) {
        char buf[8192];
        for (int iter = 0; iter < 16; ++iter) {
#ifdef _WIN32
            int n = ::recv(static_cast<SOCKET>(c.sock), buf, sizeof(buf), 0);
            if (n < 0) {
                int e = WSAGetLastError();
                if (e == WSAEWOULDBLOCK) break;
                close_client(c);
                return;
            }
#else
            ssize_t n = ::recv(c.fd, buf, sizeof(buf), 0);
            if (n < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK) break;
                close_client(c);
                return;
            }
#endif
            if (n == 0) {
                close_client(c);
                return;
            }
            c.last_active_ms = now_ms;
            if (c.rx.size() + static_cast<size_t>(n) > kMaxHeaderBytes + kMaxBodyBytes + 65536u) {
                queue_http(c, 413, "Payload Too Large", "{\"error\":\"Request too large\"}");
                break;
            }
            c.rx.append(buf, static_cast<size_t>(n));
        }
    }

    if (!c.response_ready && !c.headers_done) {
        size_t pos = c.rx.find("\r\n\r\n");
        if (pos == std::string::npos) {
            if (c.rx.size() > kMaxHeaderBytes) {
                queue_http(c, 431, "Request Header Fields Too Large", "{\"error\":\"Headers too large\"}");
            }
        } else if (pos > kMaxHeaderBytes) {
            queue_http(c, 431, "Request Header Fields Too Large", "{\"error\":\"Headers too large\"}");
        } else {
            c.headers_done = true;
            c.header_end = pos + 4u;
            std::string hraw = c.rx.substr(0, pos);
            size_t lp = hraw.find("\r\n");
            while (lp != std::string::npos && lp + 2u < hraw.size()) {
                size_t ne = hraw.find("\r\n", lp + 2u);
                if (ne == std::string::npos) ne = hraw.size();
                std::string line = hraw.substr(lp + 2u, ne - (lp + 2u));
                size_t col = line.find(':');
                if (col != std::string::npos) {
                    std::string k = to_lower_str(trim_str(line.substr(0, col)));
                    std::string v = to_lower_str(trim_str(line.substr(col + 1u)));
                    if (k == "content-length") {
                        char *endp = nullptr;
                        unsigned long long cl = std::strtoull(v.c_str(), &endp, 10);
                        if (!endp || *endp != '\0' || cl > kMaxBodyBytes) {
                            queue_http(c, (cl > kMaxBodyBytes) ? 413 : 400,
                                       (cl > kMaxBodyBytes) ? "Payload Too Large" : "Bad Request",
                                       "{\"error\":\"Invalid Content-Length\"}");
                            break;
                        }
                        c.content_length = static_cast<size_t>(cl);
                    } else if (k == "transfer-encoding" && v.find("chunked") != std::string::npos) {
                        c.chunked = true;
                    }
                }
                lp = ne;
            }
        }
    }

    if (!c.response_ready && c.headers_done) {
        if (c.chunked) {
            std::string decoded;
            ChunkState st = decode_chunked(c.rx.substr(c.header_end), kMaxBodyBytes, decoded);
            if (st == ChunkState::Error) {
                queue_http(c, 400, "Bad Request", "{\"error\":\"Invalid chunked body\"}");
            } else if (st == ChunkState::Ok) {
                process_http_request(c, c.rx.substr(0, c.header_end - 4u), decoded, handled_any);
            }
        } else if (c.rx.size() - c.header_end >= c.content_length) {
            process_http_request(c, c.rx.substr(0, c.header_end - 4u),
                                 c.rx.substr(c.header_end, c.content_length), handled_any);
        }
    }

    if (c.response_ready) {
        while (c.tx_off < c.tx.size()) {
            const char *ptr = c.tx.data() + c.tx_off;
            const size_t rem = c.tx.size() - c.tx_off;
#ifdef _WIN32
            int n = ::send(static_cast<SOCKET>(c.sock), ptr, static_cast<int>(std::min<size_t>(rem, 65536u)), 0);
            if (n < 0) {
                if (WSAGetLastError() == WSAEWOULDBLOCK) return;
                close_client(c);
                return;
            }
#else
            ssize_t n = ::send(c.fd, ptr, std::min<size_t>(rem, 65536u), MSG_NOSIGNAL);
            if (n < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK) return;
                close_client(c);
                return;
            }
#endif
            if (n == 0) break;
            c.tx_off += static_cast<size_t>(n);
            c.last_active_ms = now_ms;
        }
        if (c.tx_off >= c.tx.size()) {
            close_client(c);
        }
    }
}

bool McpServer::poll(int64_t now_ms) {
    if (!listening_) return false;
    accept_pending(now_ms);
    bool handled_any = false;
    for (auto it = clients_.begin(); it != clients_.end(); ) {
        if (now_ms - it->last_active_ms > kIdleTimeoutMs) {
            close_client(*it);
            it = clients_.erase(it);
            continue;
        }
        service_client(*it, now_ms, handled_any);
#ifdef _WIN32
        bool closed = (static_cast<SOCKET>(it->sock) == INVALID_SOCKET);
#else
        bool closed = (it->fd < 0);
#endif
        if (closed) it = clients_.erase(it);
        else ++it;
    }
    return handled_any;
}

bool McpServer::handle_jsonrpc(const std::string &body, std::string &reply_out, bool &is_notification) {
    is_notification = false;
    Json req;
    std::string perr;
    if (!Json::parse(body, req, perr) || !req.is_object()) {
        reply_out = make_rpc_err(nullptr, -32700, "Parse error: " + perr).dump();
        return false;
    }
    const Json *id = req.get("id");
    const std::string method = req.get_str("method");
    if (method.empty()) {
        reply_out = make_rpc_err(id, -32600, "Invalid Request: missing method").dump();
        return true;
    }
    if (!id || method.rfind("notifications/", 0) == 0) {
        is_notification = true;
        reply_out.clear();
        return true;
    }
    const Json *params = req.get("params");
    Json empty_obj = Json::object();
    const Json &p = (params && params->is_object()) ? *params : empty_obj;

    if (method == "ping") {
        reply_out = make_rpc_ok(id, Json::object()).dump();
        return true;
    }
    if (method == "initialize") {
        std::string req_ver = p.get_str("protocolVersion", "2025-03-26");
        std::string ver = (req_ver == "2024-11-05") ? "2024-11-05" : "2025-03-26";
        Json caps = Json::object()
            .set("tools", Json::object().set("listChanged", Json::boolean(false)))
            .set("resources", Json::object().set("listChanged", Json::boolean(false)));
        Json info = Json::object().set("name", "atmegavm").set("version", "0.2.0");
        Json res = Json::object()
            .set("protocolVersion", ver)
            .set("capabilities", std::move(caps))
            .set("serverInfo", std::move(info))
            .set("instructions",
                 "Local AVR ATmega32/ATmega328PB workbench (127.0.0.1). Load .elf/.hex/.bin via load_firmware, "
                 "pick presets via set_board, execute deterministically with step, inspect get_state/get_registers/"
                 "get_seg7/get_leds/get_lcd/usart_read, drive inputs with set_button/set_analog/set_sensor/set_gpio, "
                 "and capture cropped PNGs via screenshot.");
        reply_out = make_rpc_ok(id, std::move(res)).dump();
        return true;
    }
    if (method == "tools/list") {
        reply_out = make_rpc_ok(id, build_tools_list()).dump();
        return true;
    }
    if (method == "resources/list") {
        reply_out = make_rpc_ok(id, build_resources_list()).dump();
        return true;
    }

    if (!ui_ || !ui_->mcu_) {
        reply_out = make_rpc_err(id, -32603, "Emulator instance unavailable").dump();
        return true;
    }
    atmega32 *mcu = ui_->mcu_.get();
    vcpu *cpu = mcu->cpu();

    auto build_ports = [&]() {
        Json po = Json::object();
        const char *names[5] = {"A", "B", "C", "D", "E"};
        portx *ps[5] = {mcu->port_a(), mcu->port_b(), mcu->port_c(), mcu->port_d(), mcu->port_e()};
        for (int i = 0; i < 5; ++i) {
            if (!ps[i]) continue;
            po.set(names[i], Json::object()
                .set("ddr", Json::integer(ps[i]->ddr_value()))
                .set("port", Json::integer(ps[i]->port_value()))
                .set("pin", Json::integer(ps[i]->pin_value())));
        }
        return po;
    };

    auto build_registers = [&](bool include_jit) {
        const uint16_t pc = cpu->get_pc();
        const uint8_t sr = cpu->get_sreg();
        Json regs = Json::array();
        for (uint8_t r = 0; r < 32u; ++r) regs.push(Json::integer(cpu->get_reg(r)));
        Json flags = Json::object()
            .set("I", Json::boolean((sr & 0x80u) != 0u))
            .set("T", Json::boolean((sr & 0x40u) != 0u))
            .set("H", Json::boolean((sr & 0x20u) != 0u))
            .set("S", Json::boolean((sr & 0x10u) != 0u))
            .set("V", Json::boolean((sr & 0x08u) != 0u))
            .set("N", Json::boolean((sr & 0x04u) != 0u))
            .set("Z", Json::boolean((sr & 0x02u) != 0u))
            .set("C", Json::boolean((sr & 0x01u) != 0u));
        Json out = Json::object()
            .set("pc", Json::integer(pc))
            .set("pc_byte", Json::integer(pc * 2u))
            .set("sp", Json::integer(cpu->get_sp()))
            .set("sreg", Json::integer(sr))
            .set("flags", std::move(flags))
            .set("regs", std::move(regs))
            .set("X", Json::integer(cpu->get_reg(26) | (cpu->get_reg(27) << 8u)))
            .set("Y", Json::integer(cpu->get_reg(28) | (cpu->get_reg(29) << 8u)))
            .set("Z", Json::integer(cpu->get_reg(30) | (cpu->get_reg(31) << 8u)))
            .set("ports", build_ports());
        if (include_jit && mcu->jit()) {
            const JitStats &st = mcu->jit()->stats();
            out.set("jit_stats", Json::object()
                .set("blocks", Json::uinteger(st.compiled_blocks))
                .set("code_bytes", Json::uinteger(st.code_bytes_used))
                .set("native_insns", Json::uinteger(st.native_insns_compiled))
                .set("fallback_insns", Json::uinteger(st.fallback_insns_compiled))
                .set("dfe", Json::uinteger(st.dead_flags_elided))
                .set("fused_branches", Json::uinteger(st.fused_branches))
                .set("cached_regs", Json::uinteger(st.cached_regs_allocated))
                .set("self_loops", Json::uinteger(st.self_loops_optimized))
                .set("chained", Json::uinteger(st.patched_jumps)));
        }
        return out;
    };

    auto build_leds = [&]() {
        Json arr = Json::array();
        for (size_t i = 0; i < ui_->leds_.size(); ++i) {
            const auto &l = ui_->leds_[i];
            arr.push(Json::object()
                .set("index", Json::uinteger(i))
                .set("label", l.spec.label)
                .set("pin", l.spec.pin.to_string())
                .set("active_low", Json::boolean(l.spec.active_low))
                .set("lit", Json::boolean(l.lit() || l.brightness >= 0.05f))
                .set("brightness", Json::number(l.brightness)));
        }
        return Json::object().set("count", Json::uinteger(ui_->leds_.size())).set("leds", std::move(arr));
    };

    auto build_seg7 = [&]() {
        static const char *kNames[8] = {"a", "b", "c", "d", "e", "f", "g", "dp"};
        Json arr = Json::array();
        std::string combined;
        for (size_t i = 0; i < ui_->seg7s_.size(); ++i) {
            const auto &s = ui_->seg7s_[i];
            Json segs = Json::object();
            Json br = Json::array();
            uint8_t mask = 0;
            for (int k = 0; k < 8; ++k) {
                bool on = s.brightness[k] >= 0.15f;
                segs.set(kNames[k], Json::boolean(on));
                br.push(Json::number(s.brightness[k]));
                if (on && k < 7) mask |= static_cast<uint8_t>(1u << k);
            }
            const bool dp = s.brightness[7] >= 0.15f;
            const char ch = decode_seg7_mask(mask);
            combined.push_back(ch);
            if (dp) combined.push_back('.');
            arr.push(Json::object()
                .set("index", Json::uinteger(i))
                .set("label", s.spec.label)
                .set("common_anode", Json::boolean(s.spec.common_anode))
                .set("shift_595", Json::boolean(s.is_shift_v3))
                .set("mask", Json::integer(mask))
                .set("dp", Json::boolean(dp))
                .set("decoded_char", std::string(1, ch))
                .set("segments", std::move(segs))
                .set("brightness", std::move(br)));
        }
        return Json::object()
            .set("count", Json::uinteger(ui_->seg7s_.size()))
            .set("text", combined)
            .set("displays", std::move(arr));
    };

    auto build_lcds = [&]() {
        Json arr = Json::array();
        for (size_t i = 0; i < ui_->lcds_.size(); ++i) {
            const auto &l = ui_->lcds_[i];
            Json lines = Json::array();
            if (l.dev) {
                for (int r = 0; r < l.dev->rows(); ++r) lines.push(Json::string(l.dev->line(r)));
            }
            arr.push(Json::object()
                .set("index", Json::uinteger(i))
                .set("label", l.spec.label)
                .set("addr", Json::integer(l.dev ? l.dev->address_7bit() : l.spec.addr))
                .set("cols", Json::integer(l.dev ? l.dev->cols() : l.spec.cols))
                .set("rows", Json::integer(l.dev ? l.dev->rows() : l.spec.rows))
                .set("backlight", Json::boolean(l.dev && l.dev->backlight()))
                .set("display_on", Json::boolean(l.dev && l.dev->display_on()))
                .set("lines", std::move(lines)));
        }
        return Json::object().set("count", Json::uinteger(ui_->lcds_.size())).set("lcds", std::move(arr));
    };

    auto build_i2c_devices = [&]() {
        Json addrs = Json::array();
        for (uint8_t a : ui_->i2c_addrs_) addrs.push(Json::integer(a));
        Json devs = Json::array();
        for (const auto &d : ui_->owned_i2c_) {
            if (auto *bme = dynamic_cast<Bme280Device *>(d.get())) {
                devs.push(Json::object().set("type", "bme280").set("addr", Json::integer(bme->address_7bit()))
                    .set("temp_c", Json::number(bme->temperature_c()))
                    .set("pressure_hpa", Json::number(bme->pressure_hpa()))
                    .set("humidity_pct", Json::number(bme->humidity_pct())));
            } else if (auto *bh = dynamic_cast<Bh1750Device *>(d.get())) {
                devs.push(Json::object().set("type", "bh1750").set("addr", Json::integer(bh->address_7bit()))
                    .set("lux", Json::number(bh->lux())));
            } else if (auto *rtc = dynamic_cast<Ds3231Device *>(d.get())) {
                devs.push(Json::object().set("type", "ds3231").set("addr", Json::integer(rtc->address_7bit())));
            } else if (auto *eep = dynamic_cast<At24cEepromDevice *>(d.get())) {
                devs.push(Json::object().set("type", "at24c").set("addr", Json::integer(eep->address_7bit()))
                    .set("size", Json::uinteger(eep->size())));
            } else if (auto *lcd = dynamic_cast<Pcf8574LcdDevice *>(d.get())) {
                devs.push(Json::object().set("type", "lcd").set("addr", Json::integer(lcd->address_7bit()))
                    .set("cols", Json::integer(lcd->cols())).set("rows", Json::integer(lcd->rows())));
            }
        }
        return Json::object()
            .set("addrs", std::move(addrs))
            .set("trace_enabled", Json::boolean(ui_->i2c_trace_))
            .set("devices", std::move(devs));
    };

    auto build_state = [&](bool refresh) {
        if (refresh && !ui_->running_) {
            ui_->sample_seg7();
            ui_->finalize_seg7_frame(false);
        }
        Json btns = Json::array();
        for (size_t i = 0; i < ui_->buttons_.size(); ++i) {
            const auto &b = ui_->buttons_[i];
            btns.push(Json::object()
                .set("index", Json::uinteger(i))
                .set("label", b.spec.label)
                .set("pin", b.spec.pin.to_string())
                .set("toggle", Json::boolean(b.spec.toggle))
                .set("pressed", Json::boolean(b.pressed)));
        }
        Json an = Json::array();
        for (size_t i = 0; i < ui_->analogs_.size(); ++i) {
            const auto &a = ui_->analogs_[i];
            const char *kind = (a.kind == SpicboardUi::AnalogRuntime::Kind::BmeTemp) ? "bme_temp"
                             : (a.kind == SpicboardUi::AnalogRuntime::Kind::BmeHum)  ? "bme_hum"
                             : (a.kind == SpicboardUi::AnalogRuntime::Kind::BhLux)   ? "bh_lux"
                                                                                     : "analog_pin";
            Json item = Json::object()
                .set("index", Json::uinteger(i))
                .set("label", a.spec.label)
                .set("kind", kind)
                .set("value_pct", Json::integer(a.value_pct));
            if (a.kind == SpicboardUi::AnalogRuntime::Kind::AnalogPin) {
                item.set("pin", a.spec.pin.to_string()).set("mv", Json::integer((a.value_pct * 5000) / 100));
            } else if (a.kind == SpicboardUi::AnalogRuntime::Kind::BmeTemp && a.bme) {
                item.set("temp_c", Json::number(a.bme->temperature_c()));
            } else if (a.kind == SpicboardUi::AnalogRuntime::Kind::BmeHum && a.bme) {
                item.set("humidity_pct", Json::number(a.bme->humidity_pct()));
            } else if (a.kind == SpicboardUi::AnalogRuntime::Kind::BhLux && a.bh) {
                item.set("lux", Json::number(a.bh->lux()));
            }
            an.push(std::move(item));
        }
        const std::string &ulog = ui_->usart_log_;
        std::string tail = (ulog.size() > 512u) ? ulog.substr(ulog.size() - 512u) : ulog;
        Json mcu_j = Json::object()
            .set("model", mcu->is_328pb() ? "ATmega328PB" : "ATmega32")
            .set("clock_hz", Json::uinteger(mcu->default_clock_hz()))
            .set("running", Json::boolean(ui_->running_))
            .set("jit", Json::boolean(ui_->use_jit_))
            .set("turbo", Json::boolean(ui_->turbo_mode_))
            .set("sleeping", Json::boolean(mcu->is_sleeping()))
            .set("adc_noise_lsb", Json::integer(mcu->adc_noise_lsb()))
            .set("total_steps", Json::uinteger(ui_->total_steps_))
            .set("total_cycles", Json::uinteger(mcu->total_cycles()))
            .set("irq_count", Json::uinteger(mcu->irq_count()))
            .set("measured_mips", Json::number(ui_->measured_mips_))
            .set("registers", build_registers(false));
        Json board_j = Json::object()
            .set("name", ui_->board_cfg_.name)
            .set("preset", Json::integer(ui_->active_preset_))
            .set("skin", ui_->board_cfg_.skin)
            .set("firmware", ui_->loaded_label_);
        Json leds_j = build_leds();
        Json lcds_j = build_lcds();
        return Json::object()
            .set("mcu", std::move(mcu_j))
            .set("board", std::move(board_j))
            .set("leds", leds_j.get("leds") ? *leds_j.get("leds") : Json::array())
            .set("seg7", build_seg7())
            .set("buttons", std::move(btns))
            .set("analogs", std::move(an))
            .set("lcds", lcds_j.get("lcds") ? *lcds_j.get("lcds") : Json::array())
            .set("oled", Json::object()
                .set("present", Json::boolean(ui_->board_cfg_.has_oled))
                .set("addr", Json::integer(mcu->oled().address_7bit()))
                .set("on", Json::boolean(mcu->oled().is_on()))
                .set("rotate_180", Json::boolean(ui_->oled_rotate_180_)))
            .set("i2c", build_i2c_devices())
            .set("usart", Json::object()
                .set("next_offset", Json::uinteger(ui_->usart_total_bytes()))
                .set("tail", tail));
    };

    if (method == "resources/read") {
        const std::string uri = p.get_str("uri");
        std::string text;
        std::string mime = "application/json";
        if (uri == "atmegavm://state") text = build_state(true).dump();
        else if (uri == "atmegavm://registers") text = build_registers(true).dump();
        else if (uri == "atmegavm://seg7") text = build_seg7().dump();
        else if (uri == "atmegavm://leds") text = build_leds().dump();
        else if (uri == "atmegavm://lcd") text = build_lcds().dump();
        else if (uri == "atmegavm://usart") { text = ui_->usart_log_; mime = "text/plain"; }
        else {
            reply_out = make_rpc_err(id, -32002, "Unknown resource URI: " + uri).dump();
            return true;
        }
        Json contents = Json::array();
        contents.push(Json::object().set("uri", uri).set("mimeType", mime).set("text", text));
        reply_out = make_rpc_ok(id, Json::object().set("contents", std::move(contents))).dump();
        return true;
    }

    if (method != "tools/call") {
        reply_out = make_rpc_err(id, -32601, "Method not found: " + method).dump();
        return true;
    }

    const std::string tname = p.get_str("name");
    const Json *a_ptr = p.get("arguments");
    const Json &args = (a_ptr && a_ptr->is_object()) ? *a_ptr : empty_obj;

    auto find_at24c = [&](int req_addr) -> At24cEepromDevice * {
        for (const auto &d : ui_->owned_i2c_) {
            if (auto *e = dynamic_cast<At24cEepromDevice *>(d.get())) {
                if (req_addr < 0 || e->address_7bit() == static_cast<uint8_t>(req_addr)) return e;
            }
        }
        return nullptr;
    };

    auto sync_sensor_sliders = [&]() {
        for (auto &a : ui_->analogs_) {
            float v = 0.0f;
            bool upd = false;
            if (a.kind == SpicboardUi::AnalogRuntime::Kind::BmeTemp && a.bme) { v = a.bme->temperature_c(); upd = true; }
            else if (a.kind == SpicboardUi::AnalogRuntime::Kind::BmeHum && a.bme) { v = a.bme->humidity_pct(); upd = true; }
            else if (a.kind == SpicboardUi::AnalogRuntime::Kind::BhLux && a.bh) { v = a.bh->lux(); upd = true; }
            if (upd && a.max_val > a.min_val) {
                a.value_pct = std::clamp(static_cast<int>(std::lround((v - a.min_val) * 100.0f / (a.max_val - a.min_val))), 0, 100);
            }
        }
        ui_->last_render_ns_ = 0;
    };

    Json tool_res;
    if (tname == "get_state") {
        tool_res = make_tool_ok(build_state(args.get_bool("refresh", true)));
    } else if (tname == "get_registers") {
        tool_res = make_tool_ok(build_registers(args.get_bool("include_jit", false)));
    } else if (tname == "set_register") {
        const std::string rn = to_lower_str(args.get_str("name"));
        int val = args.get_int("value", 0);
        if (rn == "pc") cpu->set_pc(static_cast<uint16_t>(val & 0x3FFF));
        else if (rn == "sp") cpu->set_sp(static_cast<uint16_t>(val & 0xFFFF));
        else if (rn == "sreg") cpu->set_sreg(static_cast<uint8_t>(val & 0xFF));
        else if (rn.size() >= 2u && rn[0] == 'r') {
            char *endp = nullptr;
            long idx = std::strtol(rn.c_str() + 1, &endp, 10);
            if (!endp || *endp != '\0' || idx < 0 || idx > 31) {
                tool_res = make_tool_err("Invalid register name: " + rn);
                reply_out = make_rpc_ok(id, std::move(tool_res)).dump();
                return true;
            }
            cpu->set_reg(static_cast<uint8_t>(idx), static_cast<uint8_t>(val & 0xFF));
        } else {
            tool_res = make_tool_err("Invalid register name (expected r0..r31, pc, sp, sreg)");
            reply_out = make_rpc_ok(id, std::move(tool_res)).dump();
            return true;
        }
        ui_->last_render_ns_ = 0;
        tool_res = make_tool_ok(build_registers(false));
    } else if (tname == "read_memory") {
        const std::string space = to_lower_str(args.get_str("space"));
        int addr = 0;
        if (!parse_addr_json(args, "address", addr)) {
            tool_res = make_tool_err("Missing or invalid address");
        } else {
            const int len = std::clamp(args.get_int("length", 16), 1, 4096);
            std::vector<uint8_t> out(static_cast<size_t>(len), 0u);
            if (space == "sram") {
                uint8_t *ram = cpu->ram_base();
                const uint16_t dsz = cpu->data_space_size();
                for (int i = 0; i < len; ++i) {
                    int a = addr + i;
                    out[static_cast<size_t>(i)] = (ram && a >= 0 && a < dsz) ? ram[a] : 0u;
                }
            } else if (space == "io") {
                for (int i = 0; i < len; ++i) {
                    int a = addr + i;
                    out[static_cast<size_t>(i)] = (a >= 0 && a < 0xE0) ? cpu->read_data_byte(static_cast<uint16_t>(0x20 + a)) : 0u;
                }
            } else if (space == "flash") {
                for (int i = 0; i < len; ++i) {
                    int ba = addr + i;
                    if (ba >= 0 && ba < 32768) {
                        uint16_t w = cpu->fetch_flash_word(static_cast<uint16_t>(ba >> 1));
                        out[static_cast<size_t>(i)] = (ba & 1) ? static_cast<uint8_t>(w >> 8u) : static_cast<uint8_t>(w & 0xFFu);
                    }
                }
            } else if (space == "eeprom") {
                veeprom *ee = mcu->eeprom();
                for (int i = 0; i < len; ++i) {
                    out[static_cast<size_t>(i)] = ee ? ee->read_byte(static_cast<size_t>(addr + i)) : 0xFFu;
                }
            } else if (space == "at24c") {
                int i2a = -1;
                (void) parse_addr_json(args, "i2c_addr", i2a);
                At24cEepromDevice *ee = find_at24c(i2a);
                if (!ee) {
                    tool_res = make_tool_err("No AT24C I2C EEPROM attached");
                    reply_out = make_rpc_ok(id, std::move(tool_res)).dump();
                    return true;
                }
                for (int i = 0; i < len; ++i) out[static_cast<size_t>(i)] = ee->read_byte(static_cast<size_t>(addr + i));
            } else {
                tool_res = make_tool_err("Unknown memory space: " + space);
                reply_out = make_rpc_ok(id, std::move(tool_res)).dump();
                return true;
            }
            Json barr = Json::array();
            for (uint8_t b : out) barr.push(Json::integer(b));
            tool_res = make_tool_ok(Json::object()
                .set("space", space)
                .set("address", Json::integer(addr))
                .set("length", Json::integer(len))
                .set("hex", hex_encode(out.data(), out.size()))
                .set("bytes", std::move(barr)));
        }
    } else if (tname == "write_memory") {
        const std::string space = to_lower_str(args.get_str("space"));
        int addr = 0;
        std::vector<uint8_t> data;
        bool ok_data = false;
        if (const Json *hx = args.get("hex"); hx && hx->is_string()) {
            ok_data = hex_decode(hx->s, data);
        } else if (const Json *ba = args.get("bytes"); ba && ba->is_array()) {
            ok_data = true;
            for (const auto &v : ba->arr) {
                int64_t bv = (v.type == Json::Type::Int) ? v.i
                           : (v.type == Json::Type::UInt) ? static_cast<int64_t>(v.u)
                           : static_cast<int64_t>(v.d);
                data.push_back(static_cast<uint8_t>(bv & 0xFF));
            }
        }
        if (!parse_addr_json(args, "address", addr) || !ok_data || data.size() > 4096u) {
            tool_res = make_tool_err("Invalid address or data (max 4096 bytes)");
        } else if (space == "sram") {
            uint8_t *ram = cpu->ram_base();
            const uint16_t dsz = cpu->data_space_size();
            for (size_t i = 0; i < data.size(); ++i) {
                if (ram && addr + static_cast<int>(i) < dsz) ram[addr + static_cast<int>(i)] = data[i];
            }
            tool_res = make_tool_ok(Json::object().set("written", Json::uinteger(data.size())));
        } else if (space == "io") {
            for (size_t i = 0; i < data.size(); ++i) {
                int a = addr + static_cast<int>(i);
                if (a >= 0 && a < 0xE0) cpu->write_data_byte(static_cast<uint16_t>(0x20 + a), data[i]);
            }
            tool_res = make_tool_ok(Json::object().set("written", Json::uinteger(data.size())));
        } else if (space == "eeprom") {
            veeprom *ee = mcu->eeprom();
            for (size_t i = 0; i < data.size(); ++i) {
                if (ee) ee->write_byte(static_cast<size_t>(addr) + i, data[i]);
            }
            tool_res = make_tool_ok(Json::object().set("written", Json::uinteger(data.size())));
        } else if (space == "at24c") {
            int i2a = -1;
            (void) parse_addr_json(args, "i2c_addr", i2a);
            At24cEepromDevice *ee = find_at24c(i2a);
            if (!ee) tool_res = make_tool_err("No AT24C I2C EEPROM attached");
            else {
                for (size_t i = 0; i < data.size(); ++i) ee->write_byte(static_cast<size_t>(addr) + i, data[i]);
                tool_res = make_tool_ok(Json::object().set("written", Json::uinteger(data.size())));
            }
        } else {
            tool_res = make_tool_err("Unknown or read-only memory space: " + space);
        }
        ui_->last_render_ns_ = 0;
    } else if (tname == "step") {
        int jit_ov = -1;
        if (const Json *jv = args.get("jit"); jv && jv->is_bool()) jit_ov = jv->b ? 1 : 0;
        uint64_t ran = 0;
        if (args.get("cycles")) {
            uint64_t cyc = static_cast<uint64_t>(std::clamp<int64_t>(args.get_i64("cycles", 1), 1, 80000000));
            ran = ui_->step_cycles(cyc, jit_ov);
        } else if (args.get("ms")) {
            double ms = std::clamp(args.get_double("ms", 1.0), 0.001, 5000.0);
            uint64_t cyc = static_cast<uint64_t>(std::max<long long>(1, std::llround(ms * static_cast<double>(mcu->default_clock_hz()) / 1000.0)));
            ran = ui_->step_cycles(cyc, jit_ov);
        } else {
            uint64_t cnt = static_cast<uint64_t>(std::clamp<int64_t>(args.get_i64("count", 1), 1, 10000000));
            ran = ui_->step_instructions(cnt, jit_ov);
        }
        Json out = Json::object()
            .set("executed", Json::uinteger(ran))
            .set("total_steps", Json::uinteger(ui_->total_steps_))
            .set("total_cycles", Json::uinteger(mcu->total_cycles()))
            .set("pc", Json::integer(cpu->get_pc()))
            .set("pc_byte", Json::integer(cpu->get_pc() * 2u))
            .set("sp", Json::integer(cpu->get_sp()))
            .set("sreg", Json::integer(cpu->get_sreg()))
            .set("sleeping", Json::boolean(mcu->is_sleeping()))
            .set("irq_count", Json::uinteger(mcu->irq_count()));
        if (args.get_bool("include_state", false)) out.set("state", build_state(false));
        tool_res = make_tool_ok(out);
    } else if (tname == "control") {
        const std::string act = to_lower_str(args.get_str("action"));
        if (act == "run") ui_->set_running(true);
        else if (act == "pause") ui_->set_running(false);
        else if (act == "reset") ui_->reset_mcu();
        else if (act == "set_jit") ui_->set_use_jit(args.get_bool("enabled", true));
        else if (act == "set_turbo") ui_->set_turbo(args.get_bool("enabled", true));
        else if (act == "set_adc_noise") ui_->set_adc_noise(static_cast<uint8_t>(std::clamp(args.get_int("lsb", 0), 0, 16)));
        else if (act == "set_oled_rotate") ui_->set_oled_rotate_180(args.get_bool("rotated", args.get_bool("enabled", false)));
        else if (act == "set_i2c_trace") ui_->set_i2c_trace(args.get_bool("enabled", true));
        else if (act == "set_auto_reload") ui_->set_auto_reload(args.get_bool("enabled", true));
        else if (act == "set_mcu") {
            std::string ms = to_lower_str(args.get_str("model"));
            if (ms == "atmega32" || ms == "m32") ui_->set_mcu_model(McuModel::ATmega32);
            else if (ms == "atmega328p" || ms == "atmega328pb" || ms == "328p" || ms == "328pb") ui_->set_mcu_model(McuModel::ATmega328PB);
            else {
                tool_res = make_tool_err("Unknown MCU model: " + ms);
                reply_out = make_rpc_ok(id, std::move(tool_res)).dump();
                return true;
            }
        } else {
            tool_res = make_tool_err("Unknown control action: " + act);
            reply_out = make_rpc_ok(id, std::move(tool_res)).dump();
            return true;
        }
        tool_res = make_tool_ok(Json::object()
            .set("ok", Json::boolean(true))
            .set("running", Json::boolean(ui_->is_running()))
            .set("jit", Json::boolean(ui_->use_jit()))
            .set("turbo", Json::boolean(ui_->turbo_mode()))
            .set("model", mcu->is_328pb() ? "ATmega328PB" : "ATmega32"));
    } else if (tname == "list_boards") {
        const BoardConfig presets[8] = {
            make_preset_spicboard(), make_preset_breadboard(), make_preset_gpio_auto(),
            make_preset_spicboard_v3(), make_preset_ampel(), make_preset_coffee(),
            make_preset_arduino_uno(), make_preset_arduino_i2c_lab()
        };
        const char *aliases[8] = {"spicboard", "breadboard", "gpio", "v3", "ampel", "coffee", "uno", "uno_i2c"};
        Json arr = Json::array();
        for (int i = 0; i < 8; ++i) {
            arr.push(Json::object()
                .set("index", Json::integer(i))
                .set("alias", aliases[i])
                .set("name", presets[i].name)
                .set("description", presets[i].description));
        }
        tool_res = make_tool_ok(Json::object().set("active", ui_->board_cfg_.name).set("presets", std::move(arr)));
    } else if (tname == "set_board") {
        bool ok = false;
        std::string err;
        if (const Json *js = args.get("json"); js && js->is_string()) {
            BoardConfig cfg;
            if (load_board_config_from_string(js->s, cfg, err)) {
                ui_->apply_board_config(cfg, true);
                ok = true;
            }
        } else if (const Json *pi = args.get("preset"); pi && pi->is_number()) {
            ui_->select_board_preset(args.get_int("preset", 0));
            ui_->board_explicitly_set_ = true;
            ok = true;
        } else if (const Json *sp = args.get("spec"); sp && sp->is_string()) {
            ok = ui_->load_board_spec(sp->s);
            if (!ok) err = "Failed to load board spec: " + sp->s;
        } else {
            err = "Provide 'spec', 'preset', or 'json'";
        }
        if (!ok) tool_res = make_tool_err(err);
        else tool_res = make_tool_ok(Json::object()
            .set("name", ui_->board_cfg_.name)
            .set("model", mcu->is_328pb() ? "ATmega328PB" : "ATmega32")
            .set("leds", Json::uinteger(ui_->leds_.size()))
            .set("seg7", Json::uinteger(ui_->seg7s_.size()))
            .set("lcds", Json::uinteger(ui_->lcds_.size()))
            .set("i2c", Json::uinteger(ui_->i2c_addrs_.size())));
    } else if (tname == "load_firmware") {
        bool ok = false;
        std::string err;
        if (const Json *dm = args.get("demo"); dm && dm->is_number()) {
            int d = std::clamp(args.get_int("demo", 1), 1, 4);
            ui_->load_builtin_demo(d - 1);
            ok = true;
        } else if (const Json *fp = args.get("path"); fp && fp->is_string()) {
            ok = ui_->load_binary_file(fp->s);
            if (!ok) err = "Failed to load firmware file: " + fp->s;
        } else if (const Json *ih = args.get("ihex"); ih && ih->is_string()) {
            ok = ui_->load_firmware_from_bytes(reinterpret_cast<const uint8_t *>(ih->s.data()),
                                               ih->s.size(), "upload.hex", args.get_str("label", "MCP hex"), err);
        } else if (const Json *b64 = args.get("base64"); b64 && b64->is_string()) {
            std::vector<uint8_t> raw;
            if (!base64_decode(b64->s, raw)) {
                err = "Invalid base64 payload";
            } else {
                std::string fmt = to_lower_str(args.get_str("format", "bin"));
                ok = ui_->load_firmware_from_bytes(raw.data(), raw.size(), "upload." + fmt,
                                                   args.get_str("label", "MCP " + fmt), err);
            }
        } else {
            err = "Provide 'path', 'ihex', 'base64', or 'demo'";
        }
        if (ok && args.get_bool("pause", false)) ui_->set_running(false);
        if (!ok) tool_res = make_tool_err(err);
        else tool_res = make_tool_ok(Json::object()
            .set("loaded", Json::boolean(true))
            .set("label", ui_->loaded_label_)
            .set("bytes", Json::uinteger(ui_->loaded_image_.size()))
            .set("model", mcu->is_328pb() ? "ATmega328PB" : "ATmega32")
            .set("running", Json::boolean(ui_->is_running())));
    } else if (tname == "get_leds") {
        tool_res = make_tool_ok(build_leds());
    } else if (tname == "get_seg7") {
        tool_res = make_tool_ok(build_seg7());
    } else if (tname == "get_lcd") {
        tool_res = make_tool_ok(build_lcds());
    } else if (tname == "get_oled") {
        const Ssd1306Display &oled = mcu->oled();
        Json out = Json::object()
            .set("present", Json::boolean(ui_->board_cfg_.has_oled))
            .set("addr", Json::integer(oled.address_7bit()))
            .set("on", Json::boolean(oled.is_on()))
            .set("rotate_180", Json::boolean(ui_->oled_rotate_180_));
        if (args.get_bool("ascii", false)) {
            const std::string mode = to_lower_str(args.get_str("mode", "braille"));
            auto px_at = [&](int x, int y) -> bool {
                if (!oled.is_on()) return false;
                int px = ui_->oled_rotate_180_ ? (Ssd1306Display::kWidth - 1 - x) : x;
                int py = ui_->oled_rotate_180_ ? (Ssd1306Display::kHeight - 1 - y) : y;
                return oled.pixel(px, py);
            };
            Json rows = Json::array();
            if (mode == "ascii") {
                for (int y = 0; y < 64; y += 2) {
                    std::string line;
                    line.reserve(64);
                    for (int x = 0; x < 128; x += 2) {
                        bool on = px_at(x, y) || px_at(x + 1, y) || px_at(x, y + 1) || px_at(x + 1, y + 1);
                        line.push_back(on ? '#' : '.');
                    }
                    rows.push(Json::string(std::move(line)));
                }
            } else {
                // 2x4 Unicode Braille cells (64x16)
                static const uint8_t kBit[4][2] = {{0x01, 0x08}, {0x02, 0x10}, {0x04, 0x20}, {0x40, 0x80}};
                for (int y = 0; y < 64; y += 4) {
                    std::string line;
                    line.reserve(64 * 3);
                    for (int x = 0; x < 128; x += 2) {
                        uint8_t bits = 0;
                        for (int dy = 0; dy < 4; ++dy) {
                            for (int dx = 0; dx < 2; ++dx) {
                                if (px_at(x + dx, y + dy)) bits |= kBit[dy][dx];
                            }
                        }
                        uint32_t cp = 0x2800u + bits;
                        line.push_back(static_cast<char>(0xE0u | (cp >> 12u)));
                        line.push_back(static_cast<char>(0x80u | ((cp >> 6u) & 0x3Fu)));
                        line.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
                    }
                    rows.push(Json::string(std::move(line)));
                }
            }
            out.set("rows", std::move(rows));
        }
        tool_res = make_tool_ok(out);
    } else if (tname == "set_button") {
        int idx = -1;
        if (const Json *iv = args.get("index"); iv && iv->is_number()) {
            idx = args.get_int("index", -1);
        } else if (const Json *lv = args.get("label"); lv && lv->is_string()) {
            std::string want = to_lower_str(lv->s);
            for (size_t i = 0; i < ui_->buttons_.size(); ++i) {
                if (to_lower_str(ui_->buttons_[i].spec.label) == want) { idx = static_cast<int>(i); break; }
            }
        }
        if (idx < 0 || static_cast<size_t>(idx) >= ui_->buttons_.size()) {
            tool_res = make_tool_err("Button not found");
        } else {
            const size_t bi = static_cast<size_t>(idx);
            if (args.get("pulse_cycles")) {
                uint64_t cyc = static_cast<uint64_t>(std::clamp<int64_t>(args.get_i64("pulse_cycles", 1000), 1, 16000000));
                ui_->set_button_state(bi, true);
                ui_->step_cycles(cyc, -1);
                ui_->set_button_state(bi, false);
            } else if (args.get_bool("toggle", false)) {
                ui_->set_button_state(bi, !ui_->buttons_[bi].pressed);
            } else {
                ui_->set_button_state(bi, args.get_bool("pressed", true));
            }
            tool_res = make_tool_ok(Json::object()
                .set("index", Json::uinteger(bi))
                .set("label", ui_->buttons_[bi].spec.label)
                .set("pressed", Json::boolean(ui_->buttons_[bi].pressed)));
        }
    } else if (tname == "set_analog") {
        int idx = -1;
        if (const Json *iv = args.get("index"); iv && iv->is_number()) {
            idx = args.get_int("index", -1);
        } else if (const Json *lv = args.get("label"); lv && lv->is_string()) {
            std::string want = to_lower_str(lv->s);
            for (size_t i = 0; i < ui_->analogs_.size(); ++i) {
                if (to_lower_str(ui_->analogs_[i].spec.label) == want) { idx = static_cast<int>(i); break; }
            }
        }
        if (idx < 0 || static_cast<size_t>(idx) >= ui_->analogs_.size()) {
            tool_res = make_tool_err("Analog slider not found");
        } else {
            const size_t ai = static_cast<size_t>(idx);
            auto &a = ui_->analogs_[ai];
            if (args.get("pct")) {
                ui_->set_analog_pct(ai, args.get_int("pct", 50));
            } else if (args.get("mv") && a.kind == SpicboardUi::AnalogRuntime::Kind::AnalogPin) {
                ui_->set_analog_pct(ai, (args.get_int("mv", 2500) * 100 + 2500) / 5000);
            } else if (args.get("temp_c") && a.kind == SpicboardUi::AnalogRuntime::Kind::BmeTemp && a.bme) {
                a.bme->set_temperature_c(static_cast<float>(args.get_double("temp_c", 22.5)));
                sync_sensor_sliders();
            } else if (args.get("humidity_pct") && a.kind == SpicboardUi::AnalogRuntime::Kind::BmeHum && a.bme) {
                a.bme->set_humidity_pct(static_cast<float>(args.get_double("humidity_pct", 48.0)));
                sync_sensor_sliders();
            } else if (args.get("lux") && a.kind == SpicboardUi::AnalogRuntime::Kind::BhLux && a.bh) {
                a.bh->set_lux(static_cast<float>(args.get_double("lux", 450.0)));
                sync_sensor_sliders();
            } else {
                tool_res = make_tool_err("Provide matching pct/mv/temp_c/humidity_pct/lux");
                reply_out = make_rpc_ok(id, std::move(tool_res)).dump();
                return true;
            }
            tool_res = make_tool_ok(Json::object().set("index", Json::uinteger(ai)).set("value_pct", Json::integer(a.value_pct)));
        }
    } else if (tname == "set_sensor") {
        const std::string st = to_lower_str(args.get_str("type"));
        int want_addr = -1;
        (void) parse_addr_json(args, "addr", want_addr);
        bool found = false;
        for (const auto &d : ui_->owned_i2c_) {
            if (want_addr >= 0 && d->address_7bit() != static_cast<uint8_t>(want_addr)) continue;
            if ((st == "bme280" || st == "bmp280")) {
                if (auto *bme = dynamic_cast<Bme280Device *>(d.get())) {
                    if (args.get("temp_c")) bme->set_temperature_c(static_cast<float>(args.get_double("temp_c", bme->temperature_c())));
                    if (args.get("pressure_hpa")) bme->set_pressure_hpa(static_cast<float>(args.get_double("pressure_hpa", bme->pressure_hpa())));
                    if (args.get("humidity_pct")) bme->set_humidity_pct(static_cast<float>(args.get_double("humidity_pct", bme->humidity_pct())));
                    sync_sensor_sliders();
                    found = true;
                    break;
                }
            } else if (st == "bh1750") {
                if (auto *bh = dynamic_cast<Bh1750Device *>(d.get())) {
                    if (args.get("lux")) bh->set_lux(static_cast<float>(args.get_double("lux", bh->lux())));
                    sync_sensor_sliders();
                    found = true;
                    break;
                }
            } else if (st == "ds3231") {
                if (auto *rtc = dynamic_cast<Ds3231Device *>(d.get())) {
                    if (args.get("temp_c")) rtc->set_temperature_c(static_cast<float>(args.get_double("temp_c", 22.5)));
                    if (args.get("year") && args.get("month") && args.get("day")) {
                        rtc->set_fixed_datetime(
                            args.get_int("year", 2026), args.get_int("month", 1), args.get_int("day", 1),
                            args.get_int("dow", 1), args.get_int("hour", 0),
                            args.get_int("minute", 0), args.get_int("second", 0));
                    }
                    found = true;
                    break;
                }
            }
        }
        if (!found) tool_res = make_tool_err("Sensor not attached: " + st);
        else tool_res = make_tool_ok(build_i2c_devices());
    } else if (tname == "set_gpio") {
        if (args.get_bool("clear_all", false)) {
            ui_->clear_gpio_modes();
            tool_res = make_tool_ok(Json::object().set("cleared", Json::boolean(true)));
        } else {
            const std::string ps = to_lower_str(args.get_str("port"));
            const int bit = args.get_int("bit", -1);
            const std::string ms = to_lower_str(args.get_str("mode", "floating"));
            int pidx = (ps == "a") ? 0 : (ps == "b") ? 1 : (ps == "c") ? 2 : (ps == "d") ? 3 : (ps == "e") ? 4 : -1;
            int mode = (ms == "low" || ms == "0") ? 1 : (ms == "high" || ms == "1") ? 2 : 0;
            if (!ui_->set_gpio_mode(pidx, bit, mode)) tool_res = make_tool_err("Invalid port (A..E) or bit (0..7)");
            else tool_res = make_tool_ok(Json::object().set("port", ps).set("bit", Json::integer(bit)).set("mode", ms));
        }
    } else if (tname == "usart_read") {
        uint64_t since = static_cast<uint64_t>(std::max<int64_t>(0, args.get_i64("since", 0)));
        uint64_t next = 0;
        bool trunc = false;
        std::string txt = ui_->usart_log_since(since, next, trunc);
        if (args.get_bool("clear", false)) ui_->clear_usart_log();
        tool_res = make_tool_ok(Json::object()
            .set("text", txt)
            .set("next_offset", Json::uinteger(next))
            .set("truncated", Json::boolean(trunc)));
    } else if (tname == "usart_send") {
        std::vector<uint8_t> data;
        if (const Json *tx = args.get("text"); tx && tx->is_string()) {
            data.assign(tx->s.begin(), tx->s.end());
        } else if (const Json *hx = args.get("hex"); hx && hx->is_string()) {
            if (!hex_decode(hx->s, data)) {
                tool_res = make_tool_err("Invalid hex string");
                reply_out = make_rpc_ok(id, std::move(tool_res)).dump();
                return true;
            }
        }
        size_t sent = 0;
        if (mcu->usart()) {
            for (uint8_t b : data) { mcu->usart()->push_rx_byte(b); ++sent; }
        }
        tool_res = make_tool_ok(Json::object().set("queued", Json::uinteger(sent)));
    } else if (tname == "get_i2c_state") {
        Json out = build_i2c_devices();
        Json tr = Json::array();
        for (const auto &l : ui_->i2c_history_) tr.push(Json::string(l));
        out.set("trace", std::move(tr));
        if (args.get_bool("clear_trace", false)) ui_->i2c_history_.clear();
        tool_res = make_tool_ok(out);
    } else if (tname == "i2c_transfer") {
        vtwi *twi = mcu->twi();
        int addr = -1;
        if (!twi || !parse_addr_json(args, "addr", addr) || addr < 0x03 || addr > 0x77) {
            tool_res = make_tool_err("TWI unavailable or invalid 7-bit addr (0x03..0x77)");
        } else {
            std::vector<uint8_t> wr;
            if (const Json *wh = args.get("write_hex"); wh && wh->is_string() && !wh->s.empty()) {
                if (!hex_decode(wh->s, wr) || wr.size() > 256u) {
                    tool_res = make_tool_err("Invalid write_hex (max 256 bytes)");
                    reply_out = make_rpc_ok(id, std::move(tool_res)).dump();
                    return true;
                }
            }
            const int rlen = std::clamp(args.get_int("read_len", 0), 0, 256);
            const int r_twsr = mcu->is_328pb() ? 0x99 : 0x01;
            const int r_twdr = mcu->is_328pb() ? 0x9B : 0x03;
            const int r_twcr = mcu->is_328pb() ? 0x9C : 0x36;
            auto rd_sr = [&]() -> uint8_t { uint16_t v = 0; twi->in(r_twsr, &v); return static_cast<uint8_t>(v & 0xF8u); };
            auto rd_dr = [&]() -> uint8_t { uint16_t v = 0; twi->in(r_twdr, &v); return static_cast<uint8_t>(v & 0xFFu); };
            bool ack = true;
            uint8_t status = 0xF8u;
            bool started = false;
            if (!wr.empty() || rlen == 0) {
                twi->out(r_twcr, 0xA4u); started = true;
                twi->out(r_twdr, static_cast<uint8_t>(addr << 1));
                twi->out(r_twcr, 0x84u);
                status = rd_sr();
                ack = (status == 0x18u);
                for (size_t i = 0; ack && i < wr.size(); ++i) {
                    twi->out(r_twdr, wr[i]);
                    twi->out(r_twcr, 0x84u);
                    status = rd_sr();
                    ack = (status == 0x28u);
                }
            }
            std::vector<uint8_t> rd;
            if (ack && rlen > 0) {
                twi->out(r_twcr, 0xA4u); started = true; // START or Sr
                twi->out(r_twdr, static_cast<uint8_t>((addr << 1) | 1));
                twi->out(r_twcr, 0x84u);
                status = rd_sr();
                ack = (status == 0x40u);
                if (ack) {
                    rd.resize(static_cast<size_t>(rlen));
                    for (int i = 0; i < rlen; ++i) {
                        twi->out(r_twcr, (i + 1 < rlen) ? 0xC4u : 0x84u);
                        rd[static_cast<size_t>(i)] = rd_dr();
                    }
                    status = rd_sr();
                }
            }
            if (started) twi->out(r_twcr, 0x94u);
            Json rbarr = Json::array();
            for (uint8_t b : rd) rbarr.push(Json::integer(b));
            tool_res = make_tool_ok(Json::object()
                .set("ack", Json::boolean(ack))
                .set("status", Json::integer(status))
                .set("read_hex", hex_encode(rd.data(), rd.size()))
                .set("read_bytes", std::move(rbarr)));
        }
    } else if (tname == "screenshot") {
        ui_->force_render();
        int rx = 0, ry = 0, rw = ui_->width(), rh = ui_->height();
        std::string region = args.get_str("region", "full");
        if (const Json *rc = args.get("rect"); rc && rc->is_object()) {
            rx = rc->get_int("x", 0);
            ry = rc->get_int("y", 0);
            rw = rc->get_int("w", 0);
            rh = rc->get_int("h", 0);
            region = "custom";
        } else if (!ui_->region_rect(region, rx, ry, rw, rh)) {
            tool_res = make_tool_err("Region unavailable on current board: " + region);
            reply_out = make_rpc_ok(id, std::move(tool_res)).dump();
            return true;
        }
        const int step = (args.get_double("scale", 1.0) <= 0.6) ? 2 : 1;
        const int cx0 = std::clamp(rx, 0, ui_->width());
        const int cy0 = std::clamp(ry, 0, ui_->height());
        const int cx1 = std::clamp(rx + rw, cx0, ui_->width());
        const int cy1 = std::clamp(ry + rh, cy0, ui_->height());
        std::vector<uint8_t> png;
        if (!encode_png_rgb24(ui_->pixels(), ui_->width(), ui_->height(), cx0, cy0, cx1 - cx0, cy1 - cy0, step, png)) {
            tool_res = make_tool_err("PNG encoding failed (empty region)");
        } else {
            const int ow = (cx1 - cx0 + step - 1) / step;
            const int oh = (cy1 - cy0 + step - 1) / step;
            Json meta = Json::object()
                .set("region", region)
                .set("x", Json::integer(cx0))
                .set("y", Json::integer(cy0))
                .set("width", Json::integer(ow))
                .set("height", Json::integer(oh))
                .set("bytes", Json::uinteger(png.size()));
            Json content = Json::array();
            content.push(Json::object().set("type", "text").set("text", meta.dump()));
            content.push(Json::object()
                .set("type", "image")
                .set("data", base64_encode(png.data(), png.size()))
                .set("mimeType", "image/png"));
            tool_res = Json::object().set("content", std::move(content)).set("isError", Json::boolean(false));
        }
    } else if (tname == "vcd_control") {
        const std::string act = to_lower_str(args.get_str("action", "status"));
        if (act == "start") {
            std::string path = args.get_str("path", "atmegavm_trace.vcd");
            if (!mcu->start_vcd(path)) {
                tool_res = make_tool_err("Failed to open VCD file: " + path);
                reply_out = make_rpc_ok(id, std::move(tool_res)).dump();
                return true;
            }
        } else if (act == "stop") {
            mcu->stop_vcd();
        }
        tool_res = make_tool_ok(Json::object().set("recording", Json::boolean(mcu->is_vcd_recording())));
    } else {
        tool_res = make_tool_err("Unknown tool: " + tname);
    }

    reply_out = make_rpc_ok(id, std::move(tool_res)).dump();
    return true;
}

} // namespace atmegavm
