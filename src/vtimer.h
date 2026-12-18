#pragma once

#include <array>
#include <cstdint>
#include <functional>

#include "comp.h"

// Generic AVR 8-bit / 16-bit hardware timer peripheral supporting ATmega32
// (Timer0/1/2) and ATmega328PB (Timer0/1/2/3/4) Normal, CTC, and PWM modes.
class vtimer : public comp {
public:
    struct Config {
        bool is_16bit = false;
        bool is_legacy_m32_8bit = false; // Single TCCR0 + OCR0 + shared TIMSK/TIFR bit positions

        // I/O port offsets (data_addr - 0x20), or -1 if unused
        int tccra = -1;
        int tccrb = -1;
        int tcnt_l = -1;
        int tcnt_h = -1;
        int ocra_l = -1;
        int ocra_h = -1;
        int ocrb_l = -1;
        int ocrb_h = -1;
        int icr_l = -1;
        int icr_h = -1;
        int timsk = -1;
        int tifr = -1;

        uint8_t toie_bit = 0;
        uint8_t ociea_bit = 1;
        uint8_t ocieb_bit = 2;
        uint8_t tov_bit = 0;
        uint8_t ocfa_bit = 1;
        uint8_t ocfb_bit = 2;

        std::array<uint16_t, 8> prescalers = {0, 1, 8, 64, 256, 1024, 0, 0};

        // AVR 0-based interrupt vector indices (word address = vec * 2)
        int vec_ovf = -1;
        int vec_compa = -1;
        int vec_compb = -1;

        // Optional hardware Output Compare pins (port 0..4 = A..E, bit 0..7)
        int oc_a_port = -1;
        int oc_a_bit = -1;
        int oc_b_port = -1;
        int oc_b_bit = -1;
    };

    struct OcOutput {
        bool active = false;
        bool level = false;
        bool is_pwm = false;
        float duty = 0.0f;
    };

    vtimer(const Config &cfg, vbus *vbus, std::function<void()> on_config_change = nullptr);

    void reset();
    void advance(uint64_t cycles);

    bool is_running() const { return active_prescaler() > 0u; }
    bool has_enabled_irq() const { return (timsk_ & irq_enable_mask()) != 0u; }
    const Config &config() const { return cfg_; }
    OcOutput oc_a_output() const { return compute_oc(false); }
    OcOutput oc_b_output() const { return compute_oc(true); }

    // Cycles until the next enabled interrupt flag asserts (UINT64_MAX if none).
    uint64_t cycles_until_next_irq() const;

    // Returns highest-priority pending enabled vector index, or -1 if none.
    // Does not clear the flag until acknowledge_vector() is called.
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
    std::function<void()> on_config_change_;

    uint8_t tccra_ = 0;
    uint8_t tccrb_ = 0;
    uint16_t tcnt_ = 0;
    uint16_t ocra_ = 0;
    uint16_t ocrb_ = 0;
    uint16_t icr_ = 0;
    uint8_t temp_ = 0;
    uint8_t timsk_ = 0;
    uint8_t tifr_ = 0;
    uint64_t prescale_accum_ = 0;
    bool oc_a_toggle_ = false;
    bool oc_b_toggle_ = false;

    uint16_t active_prescaler() const;
    uint8_t irq_enable_mask() const;
    uint8_t wgm_mode() const;
    uint8_t com_mode(bool is_b) const;
    OcOutput compute_oc(bool is_b) const;
    uint32_t current_top() const;
    uint32_t max_count() const { return cfg_.is_16bit ? 0xFFFFu : 0xFFu; }
    uint64_t ticks_until_match(uint32_t cur, uint32_t target, uint32_t top) const;
};
