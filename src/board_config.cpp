#include "board_config.h"
#include "path_util.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <locale>
#include <map>
#include <sstream>

namespace atmegavm {

namespace {

std::string to_upper(std::string s) {
    for (char &c : s) {
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    }
    return s;
}

std::string to_lower(std::string s) {
    for (char &c : s) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return s;
}

bool parse_color(const std::string &s, uint8_t &r, uint8_t &g, uint8_t &b) {
    std::string low = to_lower(s);
    if (low == "red")    { r = 0xEF; g = 0x44; b = 0x44; return true; }
    if (low == "green")  { r = 0x22; g = 0xC5; b = 0x5E; return true; }
    if (low == "yellow") { r = 0xFA; g = 0xCC; b = 0x15; return true; }
    if (low == "amber")  { r = 0xF5; g = 0x9E; b = 0x0B; return true; }
    if (low == "orange") { r = 0xFB; g = 0x92; b = 0x3C; return true; }
    if (low == "blue")   { r = 0x3B; g = 0x82; b = 0xF6; return true; }
    if (low == "cyan")   { r = 0x06; g = 0xB6; b = 0xD4; return true; }
    if (low == "purple") { r = 0xA8; g = 0x55; b = 0xF7; return true; }
    if (low == "white")  { r = 0xE2; g = 0xE8; b = 0xF0; return true; }

    std::string hex = low;
    if (!hex.empty() && hex[0] == '#') {
        hex.erase(0, 1);
    }
    if (hex.size() == 6) {
        char *endp = nullptr;
        unsigned long v = std::strtoul(hex.c_str(), &endp, 16);
        if (endp && *endp == '\0') {
            r = static_cast<uint8_t>((v >> 16u) & 0xFFu);
            g = static_cast<uint8_t>((v >> 8u) & 0xFFu);
            b = static_cast<uint8_t>(v & 0xFFu);
            return true;
        }
    }
    return false;
}

// --- Minimal zero-dependency JSON parser (supports // and /* */ comments) ---
struct JsonVal {
    enum class Type { Null, Bool, Number, String, Array, Object };
    Type type = Type::Null;
    bool b = false;
    double num = 0.0;
    std::string str;
    std::vector<JsonVal> arr;
    std::map<std::string, JsonVal> obj;

    const JsonVal *get(const std::string &k) const {
        if (type != Type::Object) return nullptr;
        auto it = obj.find(k);
        return (it != obj.end()) ? &it->second : nullptr;
    }

    std::string get_str(const std::string &k, const std::string &def = {}) const {
        const JsonVal *v = get(k);
        return (v && v->type == Type::String) ? v->str : def;
    }

    bool get_bool(const std::string &k, bool def = false) const {
        const JsonVal *v = get(k);
        return (v && v->type == Type::Bool) ? v->b : def;
    }

    int get_int(const std::string &k, int def = 0) const {
        const JsonVal *v = get(k);
        if (!v || v->type != Type::Number || !std::isfinite(v->num)) return def;
        if (v->num < static_cast<double>(std::numeric_limits<int>::min())) {
            return std::numeric_limits<int>::min();
        }
        if (v->num > static_cast<double>(std::numeric_limits<int>::max())) {
            return std::numeric_limits<int>::max();
        }
        return static_cast<int>(v->num);
    }

    float get_float(const std::string &k, float def = 0.0f) const {
        const JsonVal *v = get(k);
        if (!v || v->type != Type::Number || !std::isfinite(v->num)) return def;
        return static_cast<float>(v->num);
    }
};

uint8_t parse_i2c_addr_val(const JsonVal *v, uint8_t def) {
    if (!v) return def;
    unsigned long parsed = 0;
    if (v->type == JsonVal::Type::Number && std::isfinite(v->num) && v->num >= 0.0 && v->num <= 127.0) {
        parsed = static_cast<unsigned long>(std::llround(v->num));
    } else if (v->type == JsonVal::Type::String && !v->str.empty()) {
        char *endp = nullptr;
        parsed = std::strtoul(v->str.c_str(), &endp, 0);
        if (!endp || *endp != '\0') return def;
    } else {
        return def;
    }
    if (parsed < 0x03ul || parsed > 0x77ul) return def;
    return static_cast<uint8_t>(parsed);
}

uint8_t parse_i2c_addr(const JsonVal &obj, uint8_t def) {
    const JsonVal *v = obj.get("addr");
    if (!v) v = obj.get("address");
    return parse_i2c_addr_val(v, def);
}

class JsonParser {
public:
    explicit JsonParser(const std::string &src) : src_(src) {}

    bool parse(JsonVal &out, std::string &err) {
        skip_ws();
        if (unterminated_comment_) {
            err = "Unterminated block comment";
            return false;
        }
        if (!parse_value(out, err)) {
            return false;
        }
        skip_ws();
        if (unterminated_comment_) {
            err = "Unterminated block comment";
            return false;
        }
        if (pos_ != src_.size()) {
            err = "Unexpected trailing characters at offset " + std::to_string(pos_);
            return false;
        }
        return true;
    }

private:
    static constexpr int kMaxDepth = 32;
    const std::string &src_;
    size_t pos_ = 0;
    int depth_ = 0;
    bool unterminated_comment_ = false;

    void skip_ws() {
        while (pos_ < src_.size()) {
            char c = src_[pos_];
            if (std::isspace(static_cast<unsigned char>(c))) {
                ++pos_;
            } else if (c == '/' && pos_ + 1 < src_.size() && src_[pos_ + 1] == '/') {
                pos_ += 2;
                while (pos_ < src_.size() && src_[pos_] != '\n') ++pos_;
            } else if (c == '/' && pos_ + 1 < src_.size() && src_[pos_ + 1] == '*') {
                pos_ += 2;
                bool closed = false;
                while (pos_ + 1 < src_.size()) {
                    if (src_[pos_] == '*' && src_[pos_ + 1] == '/') {
                        pos_ += 2;
                        closed = true;
                        break;
                    }
                    ++pos_;
                }
                if (!closed) {
                    pos_ = src_.size();
                    unterminated_comment_ = true;
                    break;
                }
            } else {
                break;
            }
        }
    }

    bool consume(char expected) {
        skip_ws();
        if (pos_ < src_.size() && src_[pos_] == expected) {
            ++pos_;
            return true;
        }
        return false;
    }

    bool parse_value(JsonVal &out, std::string &err) {
        skip_ws();
        if (pos_ >= src_.size()) {
            err = "Unexpected end of JSON input";
            return false;
        }
        char c = src_[pos_];
        if (c == '{') return parse_object(out, err);
        if (c == '[') return parse_array(out, err);
        if (c == '"') {
            out.type = JsonVal::Type::String;
            return parse_string(out.str, err);
        }
        if (c == 't' && src_.compare(pos_, 4, "true") == 0) {
            out.type = JsonVal::Type::Bool; out.b = true; pos_ += 4; return true;
        }
        if (c == 'f' && src_.compare(pos_, 5, "false") == 0) {
            out.type = JsonVal::Type::Bool; out.b = false; pos_ += 5; return true;
        }
        if (c == 'n' && src_.compare(pos_, 4, "null") == 0) {
            out.type = JsonVal::Type::Null; pos_ += 4; return true;
        }
        if (c == '-' || std::isdigit(static_cast<unsigned char>(c))) {
            return parse_number(out, err);
        }
        err = std::string("Unexpected character '") + c + "' at offset " + std::to_string(pos_);
        return false;
    }

    bool parse_string(std::string &out, std::string &err) {
        if (!consume('"')) {
            err = "Expected '\"' at offset " + std::to_string(pos_);
            return false;
        }
        out.clear();
        while (pos_ < src_.size()) {
            char c = src_[pos_++];
            if (c == '"') return true;
            if (c == '\\') {
                if (pos_ >= src_.size()) {
                    err = "Unterminated escape sequence";
                    return false;
                }
                char esc = src_[pos_++];
                switch (esc) {
                    case '"':  out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/':  out.push_back('/'); break;
                    case 'n':  out.push_back('\n'); break;
                    case 'r':  out.push_back('\r'); break;
                    case 't':  out.push_back('\t'); break;
                    default:   out.push_back(esc); break;
                }
            } else {
                out.push_back(c);
            }
        }
        err = "Unterminated string literal";
        return false;
    }

    bool parse_number(JsonVal &out, std::string &err) {
        skip_ws();
        size_t start = pos_;
        if (pos_ < src_.size() && src_[pos_] == '-') ++pos_;
        while (pos_ < src_.size() &&
               (std::isdigit(static_cast<unsigned char>(src_[pos_])) || src_[pos_] == '.' ||
                src_[pos_] == 'e' || src_[pos_] == 'E' || src_[pos_] == '+' || src_[pos_] == '-')) {
            ++pos_;
        }
        std::string token = src_.substr(start, pos_ - start);
        if (token.empty() || token == "-") {
            err = "Invalid number at offset " + std::to_string(start);
            return false;
        }
        // Parse strictly in the classic "C" locale so GTK3/system LC_NUMERIC (e.g. de_DE)
        // never rejects JSON decimal dots.
        std::istringstream iss(token);
        iss.imbue(std::locale::classic());
        double val = 0.0;
        iss >> val;
        if (iss.fail() || !iss.eof() || !std::isfinite(val)) {
            err = "Invalid number at offset " + std::to_string(start);
            return false;
        }
        out.num = val;
        out.type = JsonVal::Type::Number;
        return true;
    }

    bool parse_array(JsonVal &out, std::string &err) {
        if (depth_ >= kMaxDepth) {
            err = "Maximum JSON nesting depth exceeded";
            return false;
        }
        if (!consume('[')) return false;
        ++depth_;
        out.type = JsonVal::Type::Array;
        out.arr.clear();
        skip_ws();
        if (pos_ < src_.size() && src_[pos_] == ']') {
            ++pos_;
            --depth_;
            return true;
        }
        while (true) {
            JsonVal elem;
            if (!parse_value(elem, err)) {
                --depth_;
                return false;
            }
            out.arr.push_back(std::move(elem));
            skip_ws();
            if (consume(',')) {
                skip_ws();
                if (pos_ < src_.size() && src_[pos_] == ']') {
                    ++pos_; // Allow trailing comma
                    --depth_;
                    return true;
                }
                continue;
            }
            if (consume(']')) {
                --depth_;
                return true;
            }
            err = "Expected ',' or ']' in array at offset " + std::to_string(pos_);
            --depth_;
            return false;
        }
    }

    bool parse_object(JsonVal &out, std::string &err) {
        if (depth_ >= kMaxDepth) {
            err = "Maximum JSON nesting depth exceeded";
            return false;
        }
        if (!consume('{')) return false;
        ++depth_;
        out.type = JsonVal::Type::Object;
        out.obj.clear();
        skip_ws();
        if (pos_ < src_.size() && src_[pos_] == '}') {
            ++pos_;
            --depth_;
            return true;
        }
        while (true) {
            skip_ws();
            std::string key;
            if (!parse_string(key, err)) {
                --depth_;
                return false;
            }
            if (!consume(':')) {
                err = "Expected ':' after key '" + key + "'";
                --depth_;
                return false;
            }
            JsonVal val;
            if (!parse_value(val, err)) {
                --depth_;
                return false;
            }
            out.obj[std::move(key)] = std::move(val);
            skip_ws();
            if (consume(',')) {
                skip_ws();
                if (pos_ < src_.size() && src_[pos_] == '}') {
                    ++pos_; // Allow trailing comma
                    --depth_;
                    return true;
                }
                continue;
            }
            if (consume('}')) {
                --depth_;
                return true;
            }
            err = "Expected ',' or '}' in object at offset " + std::to_string(pos_);
            --depth_;
            return false;
        }
    }
};

} // namespace

std::string PinRef::to_string() const {
    switch (kind) {
        case Kind::VCC: return "VCC";
        case Kind::GND: return "GND";
        case Kind::PA:  return "PA" + std::to_string(bit);
        case Kind::PB:  return "PB" + std::to_string(bit);
        case Kind::PC:  return "PC" + std::to_string(bit);
        case Kind::PD:  return "PD" + std::to_string(bit);
        case Kind::PE:  return "PE" + std::to_string(bit);
        case Kind::NC:
        default:        return "NC";
    }
}

bool PinRef::parse(const std::string &name, PinRef &out) {
    std::string u = to_upper(name);
    if (u.empty() || u == "NC" || u == "NONE") {
        out = PinRef::nc();
        return true;
    }
    if (u == "VCC" || u == "5V" || u == "HIGH") {
        out = PinRef::vcc();
        return true;
    }
    if (u == "GND" || u == "0V" || u == "LOW") {
        out = PinRef::gnd();
        return true;
    }
    // Support "PA0".."PD7" or "ADC0".."ADC7"
    if (u.size() == 4 && u.rfind("ADC", 0) == 0 && u[3] >= '0' && u[3] <= '7') {
        out = PinRef::gpio(Kind::PA, static_cast<uint8_t>(u[3] - '0'));
        return true;
    }
    if (u.size() == 3 && u[0] == 'P' && u[2] >= '0' && u[2] <= '7') {
        uint8_t b = static_cast<uint8_t>(u[2] - '0');
        switch (u[1]) {
            case 'A': out = PinRef::gpio(Kind::PA, b); return true;
            case 'B': out = PinRef::gpio(Kind::PB, b); return true;
            case 'C': out = PinRef::gpio(Kind::PC, b); return true;
            case 'D': out = PinRef::gpio(Kind::PD, b); return true;
            case 'E': out = PinRef::gpio(Kind::PE, b); return true;
            default: break;
        }
    }
    return false;
}

BoardConfig make_preset_spicboard() {
    BoardConfig cfg;
    cfg.name = "SPiCboard";
    cfg.description = "Classic ATmega32 board: 8 active-low LEDs, 2x CA 7-Seg, 2 buttons, Poti + Photo";
    cfg.has_mcu = true;
    cfg.mcu = McuModel::ATmega32;

    cfg.leds = {
        {"RED0", PinRef::gpio(PinRef::Kind::PD, 7), true, 0xEF, 0x44, 0x44},
        {"GRN0", PinRef::gpio(PinRef::Kind::PC, 0), true, 0x22, 0xC5, 0x5E},
        {"YEL0", PinRef::gpio(PinRef::Kind::PC, 1), true, 0xFA, 0xCC, 0x15},
        {"BLU0", PinRef::gpio(PinRef::Kind::PC, 6), true, 0x3B, 0x82, 0xF6},
        {"RED1", PinRef::gpio(PinRef::Kind::PC, 7), true, 0xEF, 0x44, 0x44},
        {"GRN1", PinRef::gpio(PinRef::Kind::PA, 7), true, 0x22, 0xC5, 0x5E},
        {"YEL1", PinRef::gpio(PinRef::Kind::PA, 6), true, 0xFA, 0xCC, 0x15},
        {"BLU1", PinRef::gpio(PinRef::Kind::PA, 5), true, 0x3B, 0x82, 0xF6},
    };

    auto make_spic_seg = [](const char *label, uint8_t pd_bit) {
        Seg7Spec s;
        s.label = label;
        s.common_anode = true;
        s.enable_pin = PinRef::gpio(PinRef::Kind::PD, pd_bit);
        s.enable_active_high = true;
        // A=PB4, B=PB5, C=PB6, D=PB0, E=PB1, F=PB3, G=PB2, DP=VCC (always off)
        s.segments[0] = PinRef::gpio(PinRef::Kind::PB, 4);
        s.segments[1] = PinRef::gpio(PinRef::Kind::PB, 5);
        s.segments[2] = PinRef::gpio(PinRef::Kind::PB, 6);
        s.segments[3] = PinRef::gpio(PinRef::Kind::PB, 0);
        s.segments[4] = PinRef::gpio(PinRef::Kind::PB, 1);
        s.segments[5] = PinRef::gpio(PinRef::Kind::PB, 3);
        s.segments[6] = PinRef::gpio(PinRef::Kind::PB, 2);
        s.segments[7] = PinRef::vcc();
        return s;
    };
    cfg.seg7s.push_back(make_spic_seg("DIS2", 1)); // Left (tens)
    cfg.seg7s.push_back(make_spic_seg("DIS1", 0)); // Right (ones)

    cfg.buttons = {
        {"BTN 0", PinRef::gpio(PinRef::Kind::PD, 3), PullMode::None, false, false, '1'},
        {"BTN 1", PinRef::gpio(PinRef::Kind::PD, 2), PullMode::None, false, false, '2'},
    };

    cfg.analogs = {
        {"POTI",  PinRef::gpio(PinRef::Kind::PA, 1), 50},
        {"PHOTO", PinRef::gpio(PinRef::Kind::PA, 0), 50},
    };
    return cfg;
}

BoardConfig make_preset_breadboard() {
    BoardConfig cfg;
    cfg.name = "Breadboard XL";
    cfg.description = "16 active-high LEDs (PORTC + PORTA/B), 4x CC 7-Seg, 4 PU/PD buttons & switches, 3x ADC";
    cfg.has_mcu = true;
    cfg.mcu = McuModel::ATmega32;

    // Row 1: 8 active-high LEDs on PORTC (PC0..PC7)
    static const uint8_t kBarCols[8][3] = {
        {0x22, 0xC5, 0x5E}, {0x22, 0xC5, 0x5E}, {0x22, 0xC5, 0x5E}, {0xFA, 0xCC, 0x15},
        {0xFA, 0xCC, 0x15}, {0xFB, 0x92, 0x3C}, {0xEF, 0x44, 0x44}, {0xEF, 0x44, 0x44},
    };
    for (uint8_t i = 0; i < 8; ++i) {
        cfg.leds.push_back({
            "C" + std::to_string(i),
            PinRef::gpio(PinRef::Kind::PC, i),
            /*active_low=*/false,
            kBarCols[i][0], kBarCols[i][1], kBarCols[i][2]
        });
    }
    // Row 2: 8 active-high LEDs on PORTB (PB0..PB7, also shows live 7-seg bus!)
    for (uint8_t i = 0; i < 8; ++i) {
        cfg.leds.push_back({
            "B" + std::to_string(i),
            PinRef::gpio(PinRef::Kind::PB, i),
            /*active_low=*/false,
            0x06, 0xB6, 0xD4 // Cyan
        });
    }

    // 4x Common-Cathode 7-Segment Displays (standard bit-order A=PB0..G=PB6, DP=PB7; digit enable PA4..PA7)
    for (int d = 3; d >= 0; --d) {
        Seg7Spec s;
        s.label = "D" + std::to_string(d);
        s.common_anode = false; // Common-Cathode (active-high segments!)
        s.enable_pin = PinRef::gpio(PinRef::Kind::PA, static_cast<uint8_t>(4 + d));
        s.enable_active_high = true;
        for (uint8_t seg = 0; seg < 8; ++seg) {
            s.segments[seg] = PinRef::gpio(PinRef::Kind::PB, seg);
        }
        s.r = 0x38; s.g = 0xBD; s.b = 0xF8; // Crisp ice-blue digits
        cfg.seg7s.push_back(s);
    }

    // 4 Buttons / Switches demonstrating external Pull-Up, Pull-Down, Momentary, and Toggle!
    cfg.buttons = {
        {"PU-BTN", PinRef::gpio(PinRef::Kind::PD, 2), PullMode::Up,   false, false, '1'},
        {"PD-BTN", PinRef::gpio(PinRef::Kind::PD, 3), PullMode::Down, false, true,  '2'},
        {"PU-SW",  PinRef::gpio(PinRef::Kind::PD, 4), PullMode::Up,   true,  false, '3'},
        {"PD-SW",  PinRef::gpio(PinRef::Kind::PD, 5), PullMode::Down, true,  true,  '4'},
    };

    // 3 Analog Potentiometers (ADC0..ADC2)
    cfg.analogs = {
        {"ADC0", PinRef::gpio(PinRef::Kind::PA, 0), 30},
        {"ADC1", PinRef::gpio(PinRef::Kind::PA, 1), 65},
        {"ADC2", PinRef::gpio(PinRef::Kind::PA, 2), 90},
    };
    return cfg;
}

BoardConfig make_preset_gpio_auto() {
    BoardConfig cfg;
    cfg.name = "GPIO Auto";
    cfg.description = "Bare-chip mode: interact directly with all GPIO pins in the Live-GPIO Auto-Panel below";
    return cfg;
}

BoardConfig make_preset_spicboard_v3() {
    BoardConfig cfg;
    cfg.name = "SPiCboard v3";
    cfg.description = "ATmega328PB @ 16 MHz: 8 active-low LEDs, 74HC595 2x 7-Seg, 128x64 OLED, 2 btns, Poti+Photo";
    cfg.has_mcu = true;
    cfg.mcu = McuModel::ATmega328PB;
    cfg.has_oled = true;
    cfg.has_shift_seg7 = true;

    // SPiCboard v3 active-low LEDs (L0..L7)
    cfg.leds = {
        {"RED0", PinRef::gpio(PinRef::Kind::PD, 6), true, 0xEF, 0x44, 0x44},
        {"YEL0", PinRef::gpio(PinRef::Kind::PD, 5), true, 0xFA, 0xCC, 0x15},
        {"GRN0", PinRef::gpio(PinRef::Kind::PD, 4), true, 0x22, 0xC5, 0x5E},
        {"BLU0", PinRef::gpio(PinRef::Kind::PD, 7), true, 0x3B, 0x82, 0xF6},
        {"RED1", PinRef::gpio(PinRef::Kind::PB, 0), true, 0xEF, 0x44, 0x44},
        {"YEL1", PinRef::gpio(PinRef::Kind::PB, 1), true, 0xFA, 0xCC, 0x15},
        {"GRN1", PinRef::gpio(PinRef::Kind::PC, 3), true, 0x22, 0xC5, 0x5E},
        {"BLU1", PinRef::gpio(PinRef::Kind::PC, 2), true, 0x3B, 0x82, 0xF6},
    };

    // 2x Common-Anode 7-Segment displays driven via 74HC595 (SPI0 + PB2)
    Seg7Spec d1; d1.label = "DIG1"; d1.common_anode = true; d1.r = 0x22; d1.g = 0xC5; d1.b = 0x5E;
    Seg7Spec d2; d2.label = "DIG2"; d2.common_anode = true; d2.r = 0x22; d2.g = 0xC5; d2.b = 0x5E;
    cfg.seg7s = {d1, d2};

    cfg.buttons = {
        {"BTN 0", PinRef::gpio(PinRef::Kind::PD, 2), PullMode::None, false, false, '1'},
        {"BTN 1", PinRef::gpio(PinRef::Kind::PD, 3), PullMode::None, false, false, '2'},
    };

    cfg.analogs = {
        {"POTI",  PinRef::gpio(PinRef::Kind::PC, 0), 50},
        {"PHOTO", PinRef::gpio(PinRef::Kind::PC, 1), 50},
    };
    return cfg;
}

BoardConfig make_preset_ampel() {
    BoardConfig cfg = make_preset_spicboard_v3();
    cfg.name = "Ampel (v3)";
    cfg.description = "SPiCboard v3 Traffic-Light skin (ATmega328PB @ 16 MHz): Car & Pedestrian signals";
    cfg.has_oled = false;
    cfg.skin = "ampel";
    cfg.leds[0].label = "R-MAIN";
    cfg.leds[1].label = "Y-MAIN";
    cfg.leds[2].label = "G-MAIN";
    cfg.leds[3].label = "REQ";
    cfg.leds[4].label = "R-SIDE";
    cfg.leds[5].label = "Y-SIDE";
    cfg.leds[6].label = "G-SIDE";
    cfg.leds[7].label = "NIGHT";
    cfg.buttons[0].label = "WALK";
    cfg.buttons[1].label = "MODE";
    return cfg;
}

BoardConfig make_preset_coffee() {
    BoardConfig cfg = make_preset_spicboard_v3();
    cfg.name = "Coffee (v3)";
    cfg.description = "SPiCboard v3 Coffee-Machine skin (ATmega328PB @ 16 MHz): status LEDs, timer & brew";
    cfg.has_oled = false;
    cfg.skin = "coffee";
    cfg.leds[0].label = "ERR";
    cfg.leds[1].label = "HEAT";
    cfg.leds[2].label = "READY";
    cfg.leds[3].label = "WATER";
    cfg.leds[4].label = "EMPTY";
    cfg.leds[5].label = "CLEAN";
    cfg.leds[6].label = "BREW";
    cfg.leds[7].label = "STEAM";
    cfg.buttons[0].label = "BREW";
    cfg.buttons[1].label = "PWR";
    cfg.analogs[0].label = "SIZE";
    cfg.analogs[1].label = "STR";
    return cfg;
}

BoardConfig make_preset_arduino_uno() {
    BoardConfig cfg;
    cfg.name = "Arduino Uno";
    cfg.description = "ATmega328P-compat @ 16 MHz: L (D13), 6x PWM LEDs (~), 2 btns (D2/D4), 2 potis (A0/A1)";
    cfg.has_mcu = true;
    cfg.mcu = McuModel::ATmega328PB;
    cfg.skin = "arduino";

    // Onboard LED L (D13 = PB5) + all 6 Uno hardware PWM pins (~)
    cfg.leds = {
        {"L D13", PinRef::gpio(PinRef::Kind::PB, 5), false, 0xFA, 0xCC, 0x15},
        {"D11~",  PinRef::gpio(PinRef::Kind::PB, 3), false, 0xEF, 0x44, 0x44},
        {"D10~",  PinRef::gpio(PinRef::Kind::PB, 2), false, 0x22, 0xC5, 0x5E},
        {"D9~",   PinRef::gpio(PinRef::Kind::PB, 1), false, 0x3B, 0x82, 0xF6},
        {"D6~",   PinRef::gpio(PinRef::Kind::PD, 6), false, 0xF9, 0x73, 0x16},
        {"D5~",   PinRef::gpio(PinRef::Kind::PD, 5), false, 0x06, 0xB6, 0xD4},
        {"D3~",   PinRef::gpio(PinRef::Kind::PD, 3), false, 0xA8, 0x55, 0xF7},
    };
    cfg.buttons = {
        {"BTN D2", PinRef::gpio(PinRef::Kind::PD, 2), PullMode::Up, false, false, '1'},
        {"SW D4",  PinRef::gpio(PinRef::Kind::PD, 4), PullMode::Up, true,  false, '2'},
    };
    cfg.analogs = {
        {"A0", PinRef::gpio(PinRef::Kind::PC, 0), 50},
        {"A1", PinRef::gpio(PinRef::Kind::PC, 1), 50},
    };
    return cfg;
}

BoardConfig make_preset_arduino_i2c_lab() {
    BoardConfig cfg;
    cfg.name = "Arduino I2C Lab";
    cfg.description = "ATmega328P @ 16 MHz: 16x2 LCD (0x27), OLED (0x3C), BME280, BH1750, DS3231, AT24C32";
    cfg.has_mcu = true;
    cfg.mcu = McuModel::ATmega328PB;
    cfg.has_oled = true;
    cfg.oled_addr = 0x3Cu;
    cfg.skin = "arduino";

    cfg.leds = {
        {"L D13", PinRef::gpio(PinRef::Kind::PB, 5), false, 0xFA, 0xCC, 0x15},
        {"D9~",   PinRef::gpio(PinRef::Kind::PB, 1), false, 0x3B, 0x82, 0xF6},
        {"D6~",   PinRef::gpio(PinRef::Kind::PD, 6), false, 0xF9, 0x73, 0x16},
        {"D5~",   PinRef::gpio(PinRef::Kind::PD, 5), false, 0x06, 0xB6, 0xD4},
        {"D3~",   PinRef::gpio(PinRef::Kind::PD, 3), false, 0xA8, 0x55, 0xF7},
    };
    cfg.lcds.push_back({"LCD", 0x27u, 16, 2, false});

    I2cDeviceSpec bme;
    bme.kind = I2cDeviceSpec::Kind::Bme280;
    bme.label = "BME280";
    bme.addr = 0x76u;
    cfg.i2c_devices.push_back(bme);

    I2cDeviceSpec bh;
    bh.kind = I2cDeviceSpec::Kind::Bh1750;
    bh.label = "BH1750";
    bh.addr = 0x23u;
    cfg.i2c_devices.push_back(bh);

    I2cDeviceSpec rtc;
    rtc.kind = I2cDeviceSpec::Kind::Ds3231;
    rtc.label = "DS3231";
    rtc.addr = 0x68u;
    cfg.i2c_devices.push_back(rtc);

    I2cDeviceSpec eep;
    eep.kind = I2cDeviceSpec::Kind::At24c;
    eep.label = "AT24C32";
    eep.addr = 0x50u;
    eep.size_bytes = 4096u;
    cfg.i2c_devices.push_back(eep);
    return cfg;
}

bool load_board_config_from_string(const std::string &json_text, BoardConfig &out, std::string &err) {
    JsonVal root;
    JsonParser parser(json_text);
    if (!parser.parse(root, err)) {
        return false;
    }
    if (root.type != JsonVal::Type::Object) {
        err = "Root of .board file must be a JSON object";
        return false;
    }

    BoardConfig cfg;
    cfg.name = root.get_str("name", "Custom Board");
    cfg.description = root.get_str("description", "");
    std::string mcu_s = to_lower(root.get_str("mcu", ""));
    if (mcu_s == "atmega328pb" || mcu_s == "atmega328p" || mcu_s == "328pb" || mcu_s == "328p") {
        cfg.has_mcu = true;
        cfg.mcu = McuModel::ATmega328PB;
    } else if (mcu_s == "atmega32" || mcu_s == "m32") {
        cfg.has_mcu = true;
        cfg.mcu = McuModel::ATmega32;
    }
    cfg.has_oled = root.get_bool("oled", false);
    cfg.oled_addr = parse_i2c_addr_val(root.get("oled_addr"), 0x3Cu);
    cfg.oled_rotate_180 = root.get_bool("oled_rotate_180", false);
    cfg.has_shift_seg7 = root.get_bool("shift_seg7", false);
    cfg.skin = to_lower(root.get_str("skin", ""));

    const JsonVal *comps = root.get("components");
    if (!comps || comps->type != JsonVal::Type::Array) {
        err = "Missing 'components' array in .board file";
        return false;
    }

    constexpr size_t kMaxComponents = 256u;
    if (comps->arr.size() > kMaxComponents) {
        err = "Too many components in .board file (max " + std::to_string(kMaxComponents) + ")";
        return false;
    }
    auto check_component_budget = [&](size_t add) -> bool {
        size_t total = cfg.leds.size() + cfg.seg7s.size() + cfg.buttons.size() +
                       cfg.analogs.size() + cfg.lcds.size() + cfg.i2c_devices.size();
        if (add > kMaxComponents || total > kMaxComponents - add) {
            err = "Too many components in .board file (max " + std::to_string(kMaxComponents) + ")";
            return false;
        }
        return true;
    };

    for (size_t idx = 0; idx < comps->arr.size(); ++idx) {
        const JsonVal &c = comps->arr[idx];
        if (c.type != JsonVal::Type::Object) {
            err = "Component #" + std::to_string(idx) + " must be an object";
            return false;
        }
        std::string type = to_lower(c.get_str("type"));

        if (type == "led") {
            if (!check_component_budget(1u)) return false;
            LedSpec led;
            led.label = c.get_str("label", "LED" + std::to_string(cfg.leds.size()));
            if (!PinRef::parse(c.get_str("pin"), led.pin)) {
                err = "Invalid pin for LED '" + led.label + "'";
                return false;
            }
            std::string act = to_lower(c.get_str("active", "low"));
            led.active_low = (act != "high");
            parse_color(c.get_str("color", "red"), led.r, led.g, led.b);
            cfg.leds.push_back(led);
        } else if (type == "led_bar") {
            const JsonVal *pins = c.get("pins");
            if (!pins || pins->type != JsonVal::Type::Array) {
                err = "led_bar requires a 'pins' array";
                return false;
            }
            if (!check_component_budget(pins->arr.size())) return false;
            std::string prefix = c.get_str("label", "L");
            std::string act = to_lower(c.get_str("active", "high"));
            bool active_low = (act == "low");
            uint8_t r = 0x22, g = 0xC5, b = 0x5E;
            parse_color(c.get_str("color", "green"), r, g, b);
            for (size_t i = 0; i < pins->arr.size(); ++i) {
                if (pins->arr[i].type != JsonVal::Type::String) {
                    err = "led_bar pin entry must be a string";
                    return false;
                }
                PinRef pr;
                if (!PinRef::parse(pins->arr[i].str, pr)) {
                    err = "Invalid pin '" + pins->arr[i].str + "' in led_bar";
                    return false;
                }
                cfg.leds.push_back({prefix + std::to_string(i), pr, active_low, r, g, b});
            }
        } else if (type == "button" || type == "switch") {
            if (!check_component_budget(1u)) return false;
            ButtonSpec btn;
            btn.label = c.get_str("label", (type == "switch" ? "SW" : "BTN") + std::to_string(cfg.buttons.size()));
            if (!PinRef::parse(c.get_str("pin"), btn.pin)) {
                err = "Invalid pin for button '" + btn.label + "'";
                return false;
            }
            std::string pull_s = to_lower(c.get_str("pull", "none"));
            if (pull_s == "up" || pull_s == "pullup" || pull_s == "pull_up") {
                btn.pull = PullMode::Up;
            } else if (pull_s == "down" || pull_s == "pulldown" || pull_s == "pull_down") {
                btn.pull = PullMode::Down;
            } else {
                btn.pull = PullMode::None;
            }
            std::string mode_s = to_lower(c.get_str("mode", type == "switch" ? "toggle" : "momentary"));
            btn.toggle = (mode_s == "toggle" || mode_s == "switch");
            // Default press direction: Pull-Down presses to VCC (+5V), Pull-Up/None presses to GND (0V)
            bool default_press_high = (btn.pull == PullMode::Down);
            if (c.get("press_high") != nullptr) {
                btn.press_high = c.get_bool("press_high", default_press_high);
            } else if (c.get("active") != nullptr) {
                btn.press_high = (to_lower(c.get_str("active")) == "high");
            } else {
                btn.press_high = default_press_high;
            }
            std::string hk = c.get_str("key", "");
            if (!hk.empty()) {
                btn.hotkey = static_cast<char>(std::toupper(static_cast<unsigned char>(hk[0])));
            }
            cfg.buttons.push_back(btn);
        } else if (type == "seg7" || type == "7seg") {
            if (!check_component_budget(1u)) return false;
            Seg7Spec seg;
            seg.label = c.get_str("label", "D" + std::to_string(cfg.seg7s.size()));
            std::string common = to_lower(c.get_str("common", "anode"));
            seg.common_anode = (common != "cathode");
            if (!PinRef::parse(c.get_str("enable", "VCC"), seg.enable_pin)) {
                err = "Invalid enable pin for seg7 '" + seg.label + "'";
                return false;
            }
            std::string en_act = to_lower(c.get_str("enable_active", "high"));
            seg.enable_active_high = (en_act != "low");
            parse_color(c.get_str("color", "red"), seg.r, seg.g, seg.b);

            const JsonVal *segs = c.get("segments");
            static const char *kSegKeys[8] = {"a", "b", "c", "d", "e", "f", "g", "dp"};
            if (segs && segs->type == JsonVal::Type::Object) {
                for (int s = 0; s < 8; ++s) {
                    std::string pname = segs->get_str(kSegKeys[s], seg.common_anode ? "VCC" : "GND");
                    if (!PinRef::parse(pname, seg.segments[s])) {
                        err = "Invalid segment pin '" + pname + "' in seg7 '" + seg.label + "'";
                        return false;
                    }
                }
            } else if (segs && segs->type == JsonVal::Type::Array) {
                for (int s = 0; s < 8; ++s) {
                    if (static_cast<size_t>(s) < segs->arr.size() &&
                        segs->arr[s].type == JsonVal::Type::String) {
                        if (!PinRef::parse(segs->arr[s].str, seg.segments[s])) {
                            err = "Invalid segment pin '" + segs->arr[s].str + "' in seg7 '" + seg.label + "'";
                            return false;
                        }
                    } else {
                        seg.segments[s] = seg.common_anode ? PinRef::vcc() : PinRef::gnd();
                    }
                }
            } else {
                // Default standard wiring A=PB0..G=PB6, DP=PB7
                for (uint8_t s = 0; s < 8; ++s) {
                    seg.segments[s] = PinRef::gpio(PinRef::Kind::PB, s);
                }
            }
            cfg.seg7s.push_back(seg);
        } else if (type == "poti" || type == "analog" || type == "sensor") {
            if (!check_component_budget(1u)) return false;
            AnalogSpec an;
            an.label = c.get_str("label", "ADC" + std::to_string(cfg.analogs.size()));
            std::string pstr = to_upper(c.get_str("pin", cfg.mcu == McuModel::ATmega328PB ? "PC0" : "PA0"));
            if (!PinRef::parse(pstr, an.pin) ||
                (an.pin.kind != PinRef::Kind::PA && an.pin.kind != PinRef::Kind::PC)) {
                err = "Analog component '" + an.label + "' must be connected to PA0..PA7 or PC0..PC5";
                return false;
            }
            if (cfg.mcu == McuModel::ATmega328PB && pstr.rfind("ADC", 0) == 0 && an.pin.bit <= 5u) {
                an.pin.kind = PinRef::Kind::PC;
            }
            an.initial_pct = std::clamp(c.get_int("initial", 50), 0, 100);
            cfg.analogs.push_back(an);
        } else if (type == "oled" || type == "ssd1306") {
            if (!check_component_budget(1u)) return false;
            cfg.has_oled = true;
            cfg.oled_addr = parse_i2c_addr(c, cfg.oled_addr);
            if (c.get("rotate_180") != nullptr) {
                cfg.oled_rotate_180 = c.get_bool("rotate_180", false);
            }
        } else if (type == "lcd1602" || type == "lcd2004" || type == "lcd_i2c") {
            if (!check_component_budget(1u)) return false;
            I2cLcdSpec lcd;
            lcd.label = c.get_str("label", "LCD");
            lcd.addr = parse_i2c_addr(c, 0x27u);
            const int def_cols = (type == "lcd2004") ? 20 : 16;
            const int def_rows = (type == "lcd2004") ? 4 : 2;
            lcd.cols = std::clamp(c.get_int("cols", def_cols), 8, 20);
            lcd.rows = (c.get_int("rows", def_rows) >= 4) ? 4 : 2;
            lcd.blue = c.get_bool("blue", to_lower(c.get_str("color", "")) == "blue");
            cfg.lcds.push_back(lcd);
        } else if (type == "bme280" || type == "bmp280") {
            if (!check_component_budget(1u)) return false;
            I2cDeviceSpec dev;
            dev.kind = (type == "bmp280") ? I2cDeviceSpec::Kind::Bmp280 : I2cDeviceSpec::Kind::Bme280;
            dev.label = c.get_str("label", type == "bmp280" ? "BMP280" : "BME280");
            dev.addr = parse_i2c_addr(c, 0x76u);
            dev.temp_c = std::clamp(c.get_float("temp_c", c.get_float("temp", 22.5f)), -40.0f, 85.0f);
            dev.pressure_hpa = std::clamp(c.get_float("pressure_hpa", c.get_float("pressure", 1013.25f)), 300.0f, 1100.0f);
            dev.humidity_pct = std::clamp(c.get_float("humidity_pct", c.get_float("humidity", 48.0f)), 0.0f, 100.0f);
            cfg.i2c_devices.push_back(dev);
        } else if (type == "bh1750") {
            if (!check_component_budget(1u)) return false;
            I2cDeviceSpec dev;
            dev.kind = I2cDeviceSpec::Kind::Bh1750;
            dev.label = c.get_str("label", "BH1750");
            dev.addr = parse_i2c_addr(c, 0x23u);
            dev.lux = std::clamp(c.get_float("lux", 450.0f), 0.0f, 54612.0f);
            cfg.i2c_devices.push_back(dev);
        } else if (type == "ds3231") {
            if (!check_component_budget(1u)) return false;
            I2cDeviceSpec dev;
            dev.kind = I2cDeviceSpec::Kind::Ds3231;
            dev.label = c.get_str("label", "DS3231");
            dev.addr = parse_i2c_addr(c, 0x68u);
            cfg.i2c_devices.push_back(dev);
        } else if (type == "at24c" || type == "eeprom_i2c") {
            if (!check_component_budget(1u)) return false;
            I2cDeviceSpec dev;
            dev.kind = I2cDeviceSpec::Kind::At24c;
            dev.label = c.get_str("label", "AT24C");
            dev.addr = parse_i2c_addr(c, 0x50u);
            int sz = std::clamp(c.get_int("size", 4096), 256, 65536);
            dev.size_bytes = static_cast<size_t>(sz);
            cfg.i2c_devices.push_back(dev);
        } else {
            err = "Unknown component type '" + type + "' at index " + std::to_string(idx);
            return false;
        }
    }

    out = std::move(cfg);
    return true;
}

bool load_board_config_from_file(const std::string &path, BoardConfig &out, std::string &err) {
    constexpr size_t kMaxBoardFileBytes = 1u * 1024u * 1024u; // 1 MiB
    std::vector<uint8_t> buf;
    if (!read_file_bounded(path, kMaxBoardFileBytes, buf, err)) {
        return false;
    }
    std::string text(reinterpret_cast<const char *>(buf.data()), buf.size());
    return load_board_config_from_string(text, out, err);
}

bool load_board_preset_or_file(const std::string &spec, BoardConfig &out, std::string &err) {
    std::string low = to_lower(spec);
    if (low == "spicboard" || low == "spic" || low == "spicboard2" || low == "v2" || low == "default") {
        out = make_preset_spicboard();
        return true;
    }
    if (low == "spicboard3" || low == "spicboard_v3" || low == "spic3" || low == "v3" || low == "328pb") {
        out = make_preset_spicboard_v3();
        return true;
    }
    if (low == "ampel" || low == "traffic") {
        out = make_preset_ampel();
        return true;
    }
    if (low == "coffee" || low == "kaffee" || low == "kaffeemaschine") {
        out = make_preset_coffee();
        return true;
    }
    if (low == "breadboard" || low == "xl" || low == "breadboard_xl") {
        out = make_preset_breadboard();
        return true;
    }
    if (low == "gpio" || low == "gpio_auto" || low == "auto" || low == "bare") {
        out = make_preset_gpio_auto();
        return true;
    }
    if (low == "uno" || low == "arduino" || low == "arduino_uno" || low == "arduino-uno") {
        out = make_preset_arduino_uno();
        return true;
    }
    if (low == "uno_i2c" || low == "uno-i2c" || low == "arduino_i2c" || low == "i2c" || low == "i2c_lab") {
        out = make_preset_arduino_i2c_lab();
        return true;
    }
    return load_board_config_from_file(spec, out, err);
}

} // namespace atmegavm
