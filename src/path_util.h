#pragma once

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <system_error>
#include <vector>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace atmegavm {

// Converts UTF-8 (from native Unicode dialogs / POSIX) or legacy Windows ACP (argv)
// into a std::filesystem::path without mangling non-ASCII filenames.
inline std::filesystem::path path_from_string(const std::string &s) {
    if (s.empty()) return {};
#ifdef _WIN32
    if (s.size() <= static_cast<size_t>(std::numeric_limits<int>::max())) {
        const int len = static_cast<int>(s.size());
        auto convert = [&](UINT cp, DWORD flags, std::wstring &out) -> bool {
            int wlen = MultiByteToWideChar(cp, flags, s.data(), len, nullptr, 0);
            if (wlen <= 0) return false;
            out.resize(static_cast<size_t>(wlen));
            return MultiByteToWideChar(cp, flags, s.data(), len, out.data(), wlen) == wlen;
        };
        std::wstring wide;
        if (convert(CP_UTF8, MB_ERR_INVALID_CHARS, wide) || convert(CP_ACP, 0, wide)) {
            return std::filesystem::path(wide);
        }
    }
#endif
    return std::filesystem::path(s);
}

#ifdef _WIN32
inline std::string utf8_from_wide(const wchar_t *ws) {
    if (!ws || !*ws) return {};
    int len = WideCharToMultiByte(CP_UTF8, 0, ws, -1, nullptr, 0, nullptr, nullptr);
    if (len <= 1) return {};
    std::string out(static_cast<size_t>(len - 1), '\0');
    WideCharToMultiByte(CP_UTF8, 0, ws, -1, out.data(), len, nullptr, nullptr);
    return out;
}
#endif

inline bool is_regular_file_path(const std::string &path) {
    std::error_code ec;
    return std::filesystem::is_regular_file(path_from_string(path), ec) && !ec;
}

inline bool read_file_bounded(const std::string &path, size_t max_bytes,
                              std::vector<uint8_t> &out, std::string &err) {
    out.clear();
    const std::filesystem::path fspath = path_from_string(path);
    std::error_code ec;
    if (!std::filesystem::exists(fspath, ec) || ec) {
        err = "Could not open file: " + path;
        return false;
    }
    if (!std::filesystem::is_regular_file(fspath, ec) || ec) {
        err = "Not a regular file: " + path;
        return false;
    }
    std::ifstream file(fspath, std::ios::binary);
    if (!file.good()) {
        err = "Could not open file: " + path;
        return false;
    }
    constexpr size_t kChunk = 64u * 1024u;
    uint8_t chunk[kChunk];
    while (file.good()) {
        file.read(reinterpret_cast<char *>(chunk), static_cast<std::streamsize>(kChunk));
        const std::streamsize got = file.gcount();
        if (got <= 0) break;
        const size_t n = static_cast<size_t>(got);
        if (n > max_bytes - out.size()) {
            out.clear();
            err = "File exceeds maximum allowed size (" + std::to_string(max_bytes) + " bytes): " + path;
            return false;
        }
        out.insert(out.end(), chunk, chunk + n);
    }
    if (file.bad()) {
        out.clear();
        err = "I/O error while reading file: " + path;
        return false;
    }
    return true;
}

} // namespace atmegavm
