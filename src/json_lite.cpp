#include "json_lite.h"

#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <locale>
#include <sstream>

namespace atmegavm {
namespace {

void append_escaped(std::string &out, const std::string &s) {
    out.push_back('"');
    for (unsigned char c : s) {
        switch (c) {
            case '"':  out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b";  break;
            case '\f': out += "\\f";  break;
            case '\n': out += "\\n";  break;
            case '\r': out += "\\r";  break;
            case '\t': out += "\\t";  break;
            default:
                if (c < 0x20u) {
                    char buf[8];
                    snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned>(c));
                    out += buf;
                } else {
                    out.push_back(static_cast<char>(c));
                }
                break;
        }
    }
    out.push_back('"');
}

void dump_into(const Json &j, std::string &out) {
    switch (j.type) {
        case Json::Type::Null:
            out += "null";
            break;
        case Json::Type::Bool:
            out += j.b ? "true" : "false";
            break;
        case Json::Type::Int: {
            char buf[32];
            snprintf(buf, sizeof(buf), "%lld", static_cast<long long>(j.i));
            out += buf;
            break;
        }
        case Json::Type::UInt: {
            char buf[32];
            snprintf(buf, sizeof(buf), "%llu", static_cast<unsigned long long>(j.u));
            out += buf;
            break;
        }
        case Json::Type::Double: {
            if (!std::isfinite(j.d)) {
                out += "null";
            } else {
                std::ostringstream oss;
                oss.imbue(std::locale::classic());
                oss.precision(12);
                oss << j.d;
                out += oss.str();
            }
            break;
        }
        case Json::Type::String:
            append_escaped(out, j.s);
            break;
        case Json::Type::Array:
            out.push_back('[');
            for (size_t k = 0; k < j.arr.size(); ++k) {
                if (k > 0u) out.push_back(',');
                dump_into(j.arr[k], out);
            }
            out.push_back(']');
            break;
        case Json::Type::Object:
            out.push_back('{');
            for (size_t k = 0; k < j.obj.size(); ++k) {
                if (k > 0u) out.push_back(',');
                append_escaped(out, j.obj[k].first);
                out.push_back(':');
                dump_into(j.obj[k].second, out);
            }
            out.push_back('}');
            break;
    }
}

void append_utf8(std::string &out, uint32_t cp) {
    if (cp <= 0x7Fu) {
        out.push_back(static_cast<char>(cp));
    } else if (cp <= 0x7FFu) {
        out.push_back(static_cast<char>(0xC0u | (cp >> 6u)));
        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    } else if (cp <= 0xFFFFu) {
        out.push_back(static_cast<char>(0xE0u | (cp >> 12u)));
        out.push_back(static_cast<char>(0x80u | ((cp >> 6u) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    } else if (cp <= 0x10FFFFu) {
        out.push_back(static_cast<char>(0xF0u | (cp >> 18u)));
        out.push_back(static_cast<char>(0x80u | ((cp >> 12u) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | ((cp >> 6u) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    }
}

int hex_val(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

class Parser {
public:
    explicit Parser(const std::string &src) : src_(src) {}

    bool run(Json &out, std::string &err) {
        skip_ws();
        if (!parse_val(out, err)) return false;
        skip_ws();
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

    void skip_ws() {
        while (pos_ < src_.size()) {
            char c = src_[pos_];
            if (c == ' ' || c == '\t' || c == '\r' || c == '\n') ++pos_;
            else break;
        }
    }

    bool parse_hex4(uint16_t &out) {
        if (pos_ + 4u > src_.size()) return false;
        uint16_t v = 0;
        for (int k = 0; k < 4; ++k) {
            int hv = hex_val(src_[pos_++]);
            if (hv < 0) return false;
            v = static_cast<uint16_t>((v << 4u) | hv);
        }
        out = v;
        return true;
    }

    bool parse_str(std::string &out, std::string &err) {
        if (pos_ >= src_.size() || src_[pos_] != '"') {
            err = "Expected '\"'";
            return false;
        }
        ++pos_;
        out.clear();
        while (pos_ < src_.size()) {
            unsigned char c = static_cast<unsigned char>(src_[pos_++]);
            if (c == '"') return true;
            if (c < 0x20u) {
                err = "Unescaped control character in string";
                return false;
            }
            if (c == '\\') {
                if (pos_ >= src_.size()) {
                    err = "Unterminated escape";
                    return false;
                }
                char e = src_[pos_++];
                switch (e) {
                    case '"':  out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/':  out.push_back('/'); break;
                    case 'b':  out.push_back('\b'); break;
                    case 'f':  out.push_back('\f'); break;
                    case 'n':  out.push_back('\n'); break;
                    case 'r':  out.push_back('\r'); break;
                    case 't':  out.push_back('\t'); break;
                    case 'u': {
                        uint16_t u1 = 0;
                        if (!parse_hex4(u1)) { err = "Invalid \\u escape"; return false; }
                        uint32_t cp = u1;
                        if (u1 >= 0xD800u && u1 <= 0xDBFFu && pos_ + 2u <= src_.size() &&
                            src_[pos_] == '\\' && src_[pos_ + 1u] == 'u') {
                            pos_ += 2u;
                            uint16_t u2 = 0;
                            if (!parse_hex4(u2) || u2 < 0xDC00u || u2 > 0xDFFFu) {
                                err = "Invalid UTF-16 surrogate pair";
                                return false;
                            }
                            cp = 0x10000u + (((static_cast<uint32_t>(u1) - 0xD800u) << 10u) |
                                             (static_cast<uint32_t>(u2) - 0xDC00u));
                        }
                        append_utf8(out, cp);
                        break;
                    }
                    default:
                        err = "Invalid escape sequence";
                        return false;
                }
            } else {
                out.push_back(static_cast<char>(c));
            }
        }
        err = "Unterminated string";
        return false;
    }

    bool parse_num(Json &out, std::string &err) {
        const size_t start = pos_;
        bool neg = false;
        bool is_float = false;
        if (pos_ < src_.size() && src_[pos_] == '-') { neg = true; ++pos_; }
        if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
            err = "Invalid number";
            return false;
        }
        if (src_[pos_] == '0') {
            ++pos_;
        } else {
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) ++pos_;
        }
        if (pos_ < src_.size() && src_[pos_] == '.') {
            is_float = true;
            ++pos_;
            if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                err = "Invalid fraction in number";
                return false;
            }
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) ++pos_;
        }
        if (pos_ < src_.size() && (src_[pos_] == 'e' || src_[pos_] == 'E')) {
            is_float = true;
            ++pos_;
            if (pos_ < src_.size() && (src_[pos_] == '+' || src_[pos_] == '-')) ++pos_;
            if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                err = "Invalid exponent in number";
                return false;
            }
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) ++pos_;
        }
        const std::string tok = src_.substr(start, pos_ - start);
        if (!is_float) {
            errno = 0;
            char *endp = nullptr;
            if (neg) {
                long long v = std::strtoll(tok.c_str(), &endp, 10);
                if (errno == 0 && endp && *endp == '\0') {
                    out = Json::integer(static_cast<int64_t>(v));
                    return true;
                }
            } else {
                unsigned long long v = std::strtoull(tok.c_str(), &endp, 10);
                if (errno == 0 && endp && *endp == '\0') {
                    if (v <= static_cast<unsigned long long>(std::numeric_limits<int64_t>::max())) {
                        out = Json::integer(static_cast<int64_t>(v));
                    } else {
                        out = Json::uinteger(static_cast<uint64_t>(v));
                    }
                    return true;
                }
            }
        }
        std::istringstream iss(tok);
        iss.imbue(std::locale::classic());
        double dv = 0.0;
        iss >> dv;
        if (iss.fail() || !iss.eof() || !std::isfinite(dv)) {
            err = "Number out of range";
            return false;
        }
        out = Json::number(dv);
        return true;
    }

    bool parse_val(Json &out, std::string &err) {
        skip_ws();
        if (pos_ >= src_.size()) { err = "Unexpected end of JSON"; return false; }
        char c = src_[pos_];
        if (c == '"') {
            out = Json::string({});
            return parse_str(out.s, err);
        }
        if (c == '{') {
            if (++depth_ > kMaxDepth) { err = "Maximum JSON depth exceeded"; return false; }
            ++pos_;
            out = Json::object();
            skip_ws();
            if (pos_ < src_.size() && src_[pos_] == '}') { ++pos_; --depth_; return true; }
            while (true) {
                skip_ws();
                std::string k;
                if (!parse_str(k, err)) { --depth_; return false; }
                skip_ws();
                if (pos_ >= src_.size() || src_[pos_] != ':') { err = "Expected ':'"; --depth_; return false; }
                ++pos_;
                Json v;
                if (!parse_val(v, err)) { --depth_; return false; }
                out.set(k, std::move(v));
                skip_ws();
                if (pos_ < src_.size() && src_[pos_] == ',') { ++pos_; continue; }
                if (pos_ < src_.size() && src_[pos_] == '}') { ++pos_; --depth_; return true; }
                err = "Expected ',' or '}'";
                --depth_;
                return false;
            }
        }
        if (c == '[') {
            if (++depth_ > kMaxDepth) { err = "Maximum JSON depth exceeded"; return false; }
            ++pos_;
            out = Json::array();
            skip_ws();
            if (pos_ < src_.size() && src_[pos_] == ']') { ++pos_; --depth_; return true; }
            while (true) {
                Json v;
                if (!parse_val(v, err)) { --depth_; return false; }
                out.push(std::move(v));
                skip_ws();
                if (pos_ < src_.size() && src_[pos_] == ',') { ++pos_; continue; }
                if (pos_ < src_.size() && src_[pos_] == ']') { ++pos_; --depth_; return true; }
                err = "Expected ',' or ']'";
                --depth_;
                return false;
            }
        }
        if (c == 't' && src_.compare(pos_, 4, "true") == 0) { out = Json::boolean(true); pos_ += 4; return true; }
        if (c == 'f' && src_.compare(pos_, 5, "false") == 0) { out = Json::boolean(false); pos_ += 5; return true; }
        if (c == 'n' && src_.compare(pos_, 4, "null") == 0) { out = Json::null(); pos_ += 4; return true; }
        if (c == '-' || std::isdigit(static_cast<unsigned char>(c))) return parse_num(out, err);
        err = std::string("Unexpected character '") + c + "'";
        return false;
    }
};

} // namespace

std::string Json::get_str(const std::string &k, const std::string &def) const {
    const Json *v = get(k);
    return (v && v->type == Type::String) ? v->s : def;
}

bool Json::get_bool(const std::string &k, bool def) const {
    const Json *v = get(k);
    return (v && v->type == Type::Bool) ? v->b : def;
}

int64_t Json::get_i64(const std::string &k, int64_t def) const {
    const Json *v = get(k);
    if (!v) return def;
    if (v->type == Type::Int) return v->i;
    if (v->type == Type::UInt) {
        return (v->u <= static_cast<uint64_t>(std::numeric_limits<int64_t>::max()))
                   ? static_cast<int64_t>(v->u)
                   : std::numeric_limits<int64_t>::max();
    }
    if (v->type == Type::Double && std::isfinite(v->d)) {
        if (v->d < -9.2e18) return std::numeric_limits<int64_t>::min();
        if (v->d > 9.2e18) return std::numeric_limits<int64_t>::max();
        return static_cast<int64_t>(v->d);
    }
    return def;
}

int Json::get_int(const std::string &k, int def) const {
    int64_t v = get_i64(k, def);
    if (v < std::numeric_limits<int>::min()) return std::numeric_limits<int>::min();
    if (v > std::numeric_limits<int>::max()) return std::numeric_limits<int>::max();
    return static_cast<int>(v);
}

double Json::get_double(const std::string &k, double def) const {
    const Json *v = get(k);
    if (!v) return def;
    if (v->type == Type::Double && std::isfinite(v->d)) return v->d;
    if (v->type == Type::Int) return static_cast<double>(v->i);
    if (v->type == Type::UInt) return static_cast<double>(v->u);
    return def;
}

std::string Json::dump() const {
    std::string out;
    dump_into(*this, out);
    return out;
}

bool Json::parse(const std::string &src, Json &out, std::string &err) {
    Parser p(src);
    return p.run(out, err);
}

std::string base64_encode(const uint8_t *data, size_t len) {
    static const char kTbl[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    out.reserve(((len + 2u) / 3u) * 4u);
    size_t i = 0;
    while (i + 3u <= len) {
        uint32_t n = (static_cast<uint32_t>(data[i]) << 16u) |
                     (static_cast<uint32_t>(data[i + 1u]) << 8u) |
                     static_cast<uint32_t>(data[i + 2u]);
        out.push_back(kTbl[(n >> 18u) & 0x3Fu]);
        out.push_back(kTbl[(n >> 12u) & 0x3Fu]);
        out.push_back(kTbl[(n >> 6u) & 0x3Fu]);
        out.push_back(kTbl[n & 0x3Fu]);
        i += 3u;
    }
    if (i < len) {
        uint32_t n = static_cast<uint32_t>(data[i]) << 16u;
        bool two = (i + 1u < len);
        if (two) n |= static_cast<uint32_t>(data[i + 1u]) << 8u;
        out.push_back(kTbl[(n >> 18u) & 0x3Fu]);
        out.push_back(kTbl[(n >> 12u) & 0x3Fu]);
        out.push_back(two ? kTbl[(n >> 6u) & 0x3Fu] : '=');
        out.push_back('=');
    }
    return out;
}

bool base64_decode(const std::string &in, std::vector<uint8_t> &out) {
    out.clear();
    auto dec = [](unsigned char c) -> int {
        if (c >= 'A' && c <= 'Z') return c - 'A';
        if (c >= 'a' && c <= 'z') return c - 'a' + 26;
        if (c >= '0' && c <= '9') return c - '0' + 52;
        if (c == '+') return 62;
        if (c == '/') return 63;
        return -1;
    };
    uint32_t buf = 0;
    int bits = 0;
    for (unsigned char c : in) {
        if (std::isspace(c)) continue;
        if (c == '=') break;
        int v = dec(c);
        if (v < 0) return false;
        buf = (buf << 6u) | static_cast<uint32_t>(v);
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            out.push_back(static_cast<uint8_t>((buf >> bits) & 0xFFu));
        }
    }
    return true;
}

std::string hex_encode(const uint8_t *data, size_t len, bool uppercase) {
    const char *tbl = uppercase ? "0123456789ABCDEF" : "0123456789abcdef";
    std::string out;
    out.reserve(len * 2u);
    for (size_t i = 0; i < len; ++i) {
        out.push_back(tbl[(data[i] >> 4u) & 0x0Fu]);
        out.push_back(tbl[data[i] & 0x0Fu]);
    }
    return out;
}

bool hex_decode(const std::string &in, std::vector<uint8_t> &out) {
    out.clear();
    int hi = -1;
    for (size_t i = 0; i < in.size(); ++i) {
        char c = in[i];
        if (std::isspace(static_cast<unsigned char>(c)) || c == ',' || c == ':') continue;
        if (c == '0' && hi < 0 && i + 1u < in.size() && (in[i + 1u] == 'x' || in[i + 1u] == 'X')) {
            ++i;
            continue;
        }
        int v = hex_val(c);
        if (v < 0) return false;
        if (hi < 0) {
            hi = v;
        } else {
            out.push_back(static_cast<uint8_t>((hi << 4) | v));
            hi = -1;
        }
    }
    return hi < 0;
}

} // namespace atmegavm
