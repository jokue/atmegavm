#pragma once

#include <cstdint>
#include <functional>

#include "comp.h"

// AVR External Interrupt (INT0/INT1) & Pin-Change Interrupt (PCINT0..3) controller.
// Supports both ATmega32 (MCUCR/GICR/GIFR) and ATmega328PB (EICRA/EIMSK/EIFR/PCICR/PCIFR/PCMSK0..3).
class vextint : public comp {
public:
    struct Config {
        bool is_328pb = false;
        // I/O port offsets (data_addr - 0x20), -1 if unused
        int eicra = -1; // MCUCR on ATmega32
        int eimsk = -1; // GICR on ATmega32
        int eifr = -1;  // GIFR on ATmega32
        int pcicr = -1;
        int pcifr = -1;
        int pcmsk[4] = {-1, -1, -1, -1};
        int smcr = -1;  // SMCR on ATmega328PB (0x33 = data 0x53)
        int mcusr = -1; // MCUSR on ATmega328PB (0x34 = data 0x54)

        uint8_t int0_bit = 0; // bit 6 on m32, bit 0 on 328PB
        uint8_t int1_bit = 1; // bit 7 on m32, bit 1 on 328PB

        int vec_int0 = 1;
        int vec_int1 = 2;
        int vec_pcint[4] = {-1, -1, -1, -1};
    };

    vextint(const Config &cfg, vbus *vbus, std::function<void()> on_irq_change = nullptr);

    void reset();

    // Notify pin transitions on PORTD (for INT0=PD2, INT1=PD3) and PCINT banks (0=PB,1=PC,2=PD,3=PE)
    void on_int0_pin(bool old_high, bool new_high);
    void on_int1_pin(bool old_high, bool new_high);
    void on_pcint_port(int bank, uint8_t old_pin, uint8_t new_pin);

    bool sleep_enabled() const;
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

    uint8_t eicra_ = 0;
    uint8_t eimsk_ = 0;
    uint8_t eifr_ = 0;
    uint8_t pcicr_ = 0;
    uint8_t pcifr_ = 0;
    uint8_t pcmsk_[4]{};
    uint8_t smcr_ = 0;
    uint8_t mcusr_ = 0;
    bool int0_level_ = true;
    bool int1_level_ = true;

    void eval_edge(uint8_t isc, bool old_high, bool new_high, uint8_t flag_bit);
};
