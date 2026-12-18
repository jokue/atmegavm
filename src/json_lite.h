#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace atmegavm {

// Minimal zero-dependency RFC 8259 JSON value, parser, and serializer (locale-independent).
// Preserves object key insertion order and keeps 64-bit integer precision.
struct Json {
    enum class Type : uint8_t { Null, Bool, Int, UInt, Double, String, Array, Object };

    Type type = Type::Null;
    bool b = false;
    int64_t i = 0;
    uint64_t u = 0;
    double d = 0.0;
    std::string s;
    std::vector<Json> arr;
    std::vector<std::pair<std::string, Json>> obj;

    static Json null() { return Json{}; }
    static Json boolean(bool v) { Json j; j.type = Type::Bool; j.b = v; return j; }
    static Json integer(int64_t v) { Json j; j.type = Type::Int; j.i = v; return j; }
    static Json uinteger(uint64_t v) { Json j; j.type = Type::UInt; j.u = v; return j; }
    static Json number(double v) { Json j; j.type = Type::Double; j.d = v; return j; }
    static Json string(std::string v) { Json j; j.type = Type::String; j.s = std::move(v); return j; }
    static Json array() { Json j; j.type = Type::Array; return j; }
    static Json object() { Json j; j.type = Type::Object; return j; }

    bool is_null() const { return type == Type::Null; }
    bool is_bool() const { return type == Type::Bool; }
    bool is_number() const { return type == Type::Int || type == Type::UInt || type == Type::Double; }
    bool is_string() const { return type == Type::String; }
    bool is_array() const { return type == Type::Array; }
    bool is_object() const { return type == Type::Object; }

    Json &push(Json v) {
        if (type != Type::Array) type = Type::Array;
        arr.push_back(std::move(v));
        return *this;
    }

    Json &set(const std::string &k, Json v) {
        if (type != Type::Object) type = Type::Object;
        for (auto &kv : obj) {
            if (kv.first == k) {
                kv.second = std::move(v);
                return *this;
            }
        }
        obj.emplace_back(k, std::move(v));
        return *this;
    }

    Json &set(const std::string &k, const char *v) { return set(k, string(v ? v : "")); }
    Json &set(const std::string &k, const std::string &v) { return set(k, string(v)); }

    const Json *get(const std::string &k) const {
        if (type != Type::Object) return nullptr;
        for (const auto &kv : obj) {
            if (kv.first == k) return &kv.second;
        }
        return nullptr;
    }

    std::string get_str(const std::string &k, const std::string &def = {}) const;
    bool get_bool(const std::string &k, bool def = false) const;
    int64_t get_i64(const std::string &k, int64_t def = 0) const;
    int get_int(const std::string &k, int def = 0) const;
    double get_double(const std::string &k, double def = 0.0) const;

    std::string dump() const;
    static bool parse(const std::string &src, Json &out, std::string &err);
};

std::string base64_encode(const uint8_t *data, size_t len);
bool base64_decode(const std::string &in, std::vector<uint8_t> &out);
std::string hex_encode(const uint8_t *data, size_t len, bool uppercase = false);
bool hex_decode(const std::string &in, std::vector<uint8_t> &out);

} // namespace atmegavm
