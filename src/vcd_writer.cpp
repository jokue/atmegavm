#include "vcd_writer.h"
#include "path_util.h"

namespace {
std::string to_bin8(uint8_t v) {
    std::string s(8, '0');
    for (int i = 0; i < 8; ++i) {
        if (v & (1u << (7 - i))) s[static_cast<size_t>(i)] = '1';
    }
    return s;
}
} // namespace

VcdWriter::~VcdWriter() {
    close();
}

bool VcdWriter::write_bytes(const char *data, size_t len) {
    if (!file_.is_open()) return false;
    if (len > max_bytes_ - bytes_written_) {
        truncated_ = true;
        close();
        return false;
    }
    file_.write(data, static_cast<std::streamsize>(len));
    if (!file_.good()) {
        truncated_ = true;
        close();
        return false;
    }
    bytes_written_ += len;
    return true;
}

bool VcdWriter::write_str(const std::string &s) {
    return write_bytes(s.data(), s.size());
}

bool VcdWriter::open(const std::string &path, uint32_t clock_hz, bool is_328pb, uint64_t max_bytes) {
    close();
    truncated_ = false;
    bytes_written_ = 0;
    max_bytes_ = max_bytes;
    file_.open(atmegavm::path_from_string(path), std::ios::binary | std::ios::trunc);
    if (!file_.good()) {
        return false;
    }
    path_ = path;
    clock_hz_ = (clock_hz > 0u) ? clock_hz : 1000000u;
    last_ns_ = 0;
    has_time_ = false;
    for (int i = 0; i < 5; ++i) {
        last_port_[i] = 0;
        port_init_[i] = false;
    }
    last_shift_ = 0;
    shift_init_ = false;

    std::string hdr;
    hdr.reserve(512);
    hdr += "$version atmegavm VCD trace $end\n";
    hdr += "$timescale 1ns $end\n";
    hdr += std::string("$scope module ") + (is_328pb ? "atmega328pb" : "atmega32") + " $end\n";
    if (!is_328pb) hdr += "$var wire 8 A PORTA $end\n";
    hdr += "$var wire 8 B PORTB $end\n";
    hdr += "$var wire 8 C PORTC $end\n";
    hdr += "$var wire 8 D PORTD $end\n";
    if (is_328pb) {
        hdr += "$var wire 8 E PORTE $end\n";
        hdr += "$var wire 8 S SHIFT595 $end\n";
    }
    hdr += "$var wire 8 I IRQ_VEC $end\n";
    hdr += "$upscope $end\n";
    hdr += "$enddefinitions $end\n";
    hdr += "$dumpvars\n";
    if (!is_328pb) hdr += "b00000000 A\n";
    hdr += "b00000000 B\nb00000000 C\nb00000000 D\n";
    if (is_328pb) hdr += "b00000000 E\nb00000000 S\n";
    hdr += "b00000000 I\n";
    hdr += "$end\n";
    return write_str(hdr);
}

void VcdWriter::close() {
    if (file_.is_open()) {
        file_.flush();
        file_.close();
    }
    path_.clear();
}

bool VcdWriter::advance_time(uint64_t cycle) {
    uint64_t sec = cycle / clock_hz_;
    uint64_t rem = cycle % clock_hz_;
    uint64_t ns = sec * 1000000000ull + (rem * 1000000000ull) / clock_hz_;
    if (!has_time_ || ns > last_ns_) {
        last_ns_ = ns;
        has_time_ = true;
        return write_str("#" + std::to_string(ns) + "\n");
    }
    return true;
}

void VcdWriter::record_port(uint64_t cycle, int port_index, uint8_t value) {
    if (!file_.is_open() || port_index < 0 || port_index >= 5) return;
    if (port_init_[port_index] && last_port_[port_index] == value) return;
    port_init_[port_index] = true;
    last_port_[port_index] = value;
    if (!advance_time(cycle)) return;
    static const char kIds[5] = {'A', 'B', 'C', 'D', 'E'};
    write_str("b" + to_bin8(value) + " " + kIds[port_index] + "\n");
}

void VcdWriter::record_irq(uint64_t cycle, int vector) {
    if (!file_.is_open() || vector < 0 || vector > 255) return;
    if (!advance_time(cycle)) return;
    write_str("b" + to_bin8(static_cast<uint8_t>(vector)) + " I\n");
}

void VcdWriter::record_shift(uint64_t cycle, uint8_t value) {
    if (!file_.is_open()) return;
    if (shift_init_ && last_shift_ == value) return;
    shift_init_ = true;
    last_shift_ = value;
    if (!advance_time(cycle)) return;
    write_str("b" + to_bin8(value) + " S\n");
}
