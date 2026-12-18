#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "comp.h"

// Internal AVR EEPROM peripheral (EECR, EEDR, EEARL, EEARH) for <avr/eeprom.h> / Arduino EEPROM.h.
// Default size: 1024 bytes (ATmega32 and ATmega328P/PB).
class veeprom : public comp {
public:
    struct Config {
        int eecr  = 0x1F; // ATmega328P/PB: 0x1F (data 0x3F), ATmega32: 0x1C (data 0x3C)
        int eedr  = 0x20; // ATmega328P/PB: 0x20 (data 0x40), ATmega32: 0x1D (data 0x3D)
        int eearl = 0x21; // ATmega328P/PB: 0x21 (data 0x41), ATmega32: 0x1E (data 0x3E)
        int eearh = 0x22; // ATmega328P/PB: 0x22 (data 0x42), ATmega32: 0x1F (data 0x3F)
        size_t size = 1024u;
    };

    veeprom(const Config &cfg, vbus *vbus);

    void reset_registers(); // Preserves stored EEPROM bytes across MCU reset
    void clear();           // Erases all bytes to 0xFF

    size_t size() const { return mem_.size(); }
    uint8_t read_byte(size_t addr) const { return (addr < mem_.size()) ? mem_[addr] : 0xFFu; }
    void write_byte(size_t addr, uint8_t val) { if (addr < mem_.size()) mem_[addr] = val; }

    void out(int port, uint16_t val) override;
    void in(int port, uint16_t *val) override;
    void load(int addr, uint16_t *val) override;
    void store(int addr, uint16_t val) override;
    void load_info(int addr, uint16_t **memp) override;
    void store_info(int addr, uint16_t **memp) override;

private:
    Config cfg_;
    std::vector<uint8_t> mem_;
    uint8_t eecr_ = 0;
    uint8_t eedr_ = 0;
    uint16_t eear_ = 0;
    bool master_write_enable_ = false;
};
