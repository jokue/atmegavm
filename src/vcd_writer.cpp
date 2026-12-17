#include "vcd_writer.h"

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

bool VcdWriter::open(const std::string &path, uint32_t clock_hz, bool is_328pb) {
    close();
    file_.open(path, std::ios::binary | std::ios::trunc);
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

    file_ << "$version atmegavm VCD trace $end\n";
    file_ << "$timescale 1ns $end\n";
    file_ << "$scope module " << (is_328pb ? "atmega328pb" : "atmega32") << " $end\n";
    if (!is_328pb) file_ << "$var wire 8 A PORTA $end\n";
    file_ << "$var wire 8 B PORTB $end\n";
    file_ << "$var wire 8 C PORTC $end\n";
    file_ << "$var wire 8 D PORTD $end\n";
    if (is_328pb) {
        file_ << "$var wire 8 E PORTE $end\n";
        file_ << "$var wire 8 S SHIFT595 $end\n";
    }
    file_ << "$var wire 8 I IRQ_VEC $end\n";
    file_ << "$upscope $end\n";
    file_ << "$enddefinitions $end\n";
    file_ << "$dumpvars\n";
    if (!is_328pb) file_ << "b00000000 A\n";
    file_ << "b00000000 B\nb00000000 C\nb00000000 D\n";
    if (is_328pb) file_ << "b00000000 E\nb00000000 S\n";
    file_ << "b00000000 I\n";
    file_ << "$end\n";
    return true;
}

void VcdWriter::close() {
    if (file_.is_open()) {
        file_.flush();
        file_.close();
    }
    path_.clear();
}

void VcdWriter::advance_time(uint64_t cycle) {
    uint64_t sec = cycle / clock_hz_;
    uint64_t rem = cycle % clock_hz_;
    uint64_t ns = sec * 1000000000ull + (rem * 1000000000ull) / clock_hz_;
    if (!has_time_ || ns > last_ns_) {
        last_ns_ = ns;
        has_time_ = true;
        file_ << '#' << ns << '\n';
    }
}

void VcdWriter::record_port(uint64_t cycle, int port_index, uint8_t value) {
    if (!file_.is_open() || port_index < 0 || port_index >= 5) return;
    if (port_init_[port_index] && last_port_[port_index] == value) return;
    port_init_[port_index] = true;
    last_port_[port_index] = value;
    advance_time(cycle);
    static const char kIds[5] = {'A', 'B', 'C', 'D', 'E'};
    file_ << 'b' << to_bin8(value) << ' ' << kIds[port_index] << '\n';
}

void VcdWriter::record_irq(uint64_t cycle, int vector) {
    if (!file_.is_open() || vector < 0 || vector > 255) return;
    advance_time(cycle);
    file_ << 'b' << to_bin8(static_cast<uint8_t>(vector)) << " I\n";
}

void VcdWriter::record_shift(uint64_t cycle, uint8_t value) {
    if (!file_.is_open()) return;
    if (shift_init_ && last_shift_ == value) return;
    shift_init_ = true;
    last_shift_ = value;
    advance_time(cycle);
    file_ << 'b' << to_bin8(value) << " S\n";
}
