#include "veeprom.h"

#include <algorithm>

namespace {
constexpr uint8_t kEeRe  = 0x01u; // Bit 0: Read Enable
constexpr uint8_t kEePe  = 0x02u; // Bit 1: Programming / Write Enable
constexpr uint8_t kEeMpe = 0x04u; // Bit 2: Master Programming Enable
} // namespace

veeprom::veeprom(const Config &cfg, vbus *vbus)
    : comp(-1, vbus, 0x00, 0x00), cfg_(cfg), mem_(std::max<size_t>(1u, cfg.size), 0xFFu) {
    out_fun = [this](int p, uint16_t v) { this->out(p, v); };
    in_fun  = [this](int p, uint16_t *v) { this->in(p, v); };
    register_ports({cfg_.eecr, cfg_.eedr, cfg_.eearl, cfg_.eearh});
}

void veeprom::reset_registers() {
    eecr_ = 0;
    eedr_ = 0;
    eear_ = 0;
    master_write_enable_ = false;
}

void veeprom::clear() {
    std::fill(mem_.begin(), mem_.end(), 0xFFu);
    reset_registers();
}

void veeprom::out(int port, uint16_t val) {
    const uint8_t v = static_cast<uint8_t>(val & 0xFFu);
    if (port == cfg_.eedr) {
        eedr_ = v;
        return;
    }
    if (port == cfg_.eearl) {
        eear_ = static_cast<uint16_t>((eear_ & 0xFF00u) | v);
        return;
    }
    if (port == cfg_.eearh) {
        eear_ = static_cast<uint16_t>((static_cast<uint16_t>(v & 0x03u) << 8u) | (eear_ & 0x00FFu));
        return;
    }
    if (port != cfg_.eecr) return;

    const bool had_mpe = master_write_enable_;
    // Retain mode/IE bits; EERE/EEPE/EEMPE auto-clear once the instant operation finishes.
    eecr_ = static_cast<uint8_t>(v & 0x38u);
    master_write_enable_ = ((v & kEeMpe) != 0u) && ((v & kEePe) == 0u);

    const size_t addr = static_cast<size_t>(eear_) % mem_.size();
    if ((v & kEePe) != 0u && had_mpe) {
        const uint8_t eepm = static_cast<uint8_t>((v >> 4u) & 0x03u);
        if (eepm == 1u) {
            mem_[addr] = 0xFFu; // Erase only
        } else if (eepm == 2u) {
            mem_[addr] &= eedr_; // Write only (AVR EEPROM clears 1->0 bits)
        } else {
            mem_[addr] = eedr_; // Atomic erase + write (default)
        }
        master_write_enable_ = false;
    }
    if ((v & kEeRe) != 0u) {
        eedr_ = mem_[addr];
    }
}

void veeprom::in(int port, uint16_t *val) {
    if (!val) return;
    if (port == cfg_.eecr) *val = static_cast<uint8_t>(eecr_ | (master_write_enable_ ? kEeMpe : 0u));
    else if (port == cfg_.eedr) *val = eedr_;
    else if (port == cfg_.eearl) *val = static_cast<uint8_t>(eear_ & 0xFFu);
    else if (port == cfg_.eearh) *val = static_cast<uint8_t>((eear_ >> 8u) & 0x03u);
}

void veeprom::load(int, uint16_t *) {}
void veeprom::store(int, uint16_t) {}
void veeprom::load_info(int, uint16_t **) {}
void veeprom::store_info(int, uint16_t **) {}
