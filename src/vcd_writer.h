#pragma once

#include <cstdint>
#include <fstream>
#include <string>

// IEEE 1364 Value Change Dump (.vcd) recorder for GTKWave / PulseView inspection.
class VcdWriter {
public:
    static constexpr uint64_t kDefaultMaxBytes = 256ull * 1024ull * 1024ull; // 256 MiB cap

    ~VcdWriter();

    bool open(const std::string &path, uint32_t clock_hz, bool is_328pb,
              uint64_t max_bytes = kDefaultMaxBytes);
    void close();
    bool is_open() const { return file_.is_open(); }
    bool truncated() const { return truncated_; }
    uint64_t bytes_written() const { return bytes_written_; }
    const std::string &path() const { return path_; }

    // port_index: 0=A, 1=B, 2=C, 3=D, 4=E
    void record_port(uint64_t cycle, int port_index, uint8_t value);
    void record_irq(uint64_t cycle, int vector);
    void record_shift(uint64_t cycle, uint8_t value);

private:
    bool write_bytes(const char *data, size_t len);
    bool write_str(const std::string &s);
    bool advance_time(uint64_t cycle);

    std::ofstream file_;
    std::string path_;
    uint32_t clock_hz_ = 1000000u;
    uint64_t max_bytes_ = kDefaultMaxBytes;
    uint64_t bytes_written_ = 0;
    bool truncated_ = false;
    uint64_t last_ns_ = 0;
    bool has_time_ = false;
    uint8_t last_port_[5]{0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu};
    bool port_init_[5]{};
    uint8_t last_shift_ = 0xFFu;
    bool shift_init_ = false;
};
