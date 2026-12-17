#pragma once

#include <cstdint>
#include <functional>

#include "comp.h"

// 74HC595 8-bit serial-in, parallel-out shift register (used for SPiCboard v3 2x 7-seg).
class ShiftReg595 {
public:
    void reset() {
        shift_ = 0x7Fu;
        latch_ = 0x7Fu;
        oe_active_ = false;
        last_sck_ = false;
        last_rck_ = true;
    }

    // Receive a full 8-bit SPI byte (QA = bit 0 .. QH = bit 7).
    void shift_byte(uint8_t byte) { shift_ = byte; }

    // Bit-bang fallback on MOSI (SER) + SCK (SRCLK) rising edge.
    void on_clock_edge(bool sck_high, bool ser_high) {
        if (!last_sck_ && sck_high) {
            shift_ = static_cast<uint8_t>((shift_ << 1u) | (ser_high ? 1u : 0u));
        }
        last_sck_ = sck_high;
    }

    // Update RCK (latch on rising edge) and active-low /OE (G).
    // On SPiCboard v3, both RCK and /OE are tied to PB2 (SS).
    void on_latch_oe(bool rck_high, bool oe_n_high) {
        if (!last_rck_ && rck_high) {
            latch_ = shift_;
        }
        last_rck_ = rck_high;
        oe_active_ = !oe_n_high;
    }

    uint8_t shift_value() const { return shift_; }
    uint8_t latched_value() const { return latch_; }
    bool outputs_enabled() const { return oe_active_; }

private:
    uint8_t shift_ = 0;
    uint8_t latch_ = 0;
    bool oe_active_ = false;
    bool last_sck_ = false;
    bool last_rck_ = true;
};

// AVR SPI0 master peripheral (SPCR0, SPSR0, SPDR0).
class vspi : public comp {
public:
    struct Config {
        int spcr = -1; // ATmega328PB: 0x2C (data 0x4C)
        int spsr = -1; // ATmega328PB: 0x2D (data 0x4D)
        int spdr = -1; // ATmega328PB: 0x2E (data 0x4E)
        int vec_stc = 17;
    };

    vspi(const Config &cfg, vbus *vbus, std::function<void()> on_irq_change = nullptr);

    void reset();
    void set_transfer_callback(std::function<uint8_t(uint8_t tx)> cb);

    bool is_enabled() const { return (spcr_ & 0x40u) != 0u; } // SPE bit 6
    int pending_vector() const;
    void acknowledge_vector(int vec);

    void out(int port, uint16_t val) override;
    void in(int port, uint16_t *val) override;
    void load(int addr, uint16_t *val) override;
    void store(int addr, uint16_t val) override;
    void load_info(int addr, uint16_t **memp) override;
    void store_info(int addr, uint16_t **memp) override;

private:
    Config cfg_;
    std::function<void()> on_irq_change_;
    std::function<uint8_t(uint8_t)> transfer_cb_;

    uint8_t spcr_ = 0;
    uint8_t spsr_ = 0;
    uint8_t spdr_ = 0;
    bool spsr_read_with_spif_ = false;
};
