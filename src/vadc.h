#pragma once

#include <cstdint>
#include <functional>
#include "comp.h"
#include "signal_bus.h"

// Bit 4 = ADIF (0x10, conversion complete interrupt flag), clear Bit 6 = ADSC (0xBF)
#define SET_DONE do { adcsra_reg |= 0x10u; adcsra_reg &= 0xBFu; } while (false)

class vadc : public comp {
public:
    struct Config {
        int adcl = 0x04;
        int adch = 0x05;
        int adcsra = 0x06;
        int admux = 0x07;
        int adcsrb = -1;
        bool is_328pb = false; // 1.1V internal ref, MUX[3:0], bandgap=14, GND=15
        int vec_adc = 16;      // m32: 16, 328PB: 21
    };

    vadc(int *ports, vbus *vbus, const void *signal_owner = nullptr, atmegavm::SignalNet * const *adc_nets = nullptr);
    vadc(const Config &cfg, vbus *vbus, std::function<void()> on_irq_change = nullptr);

    void bind_pins(const void *signal_owner, atmegavm::SignalNet * const *adc_nets);
    void reset();

    void out(int port, uint16_t val) override;
    void in(int port, uint16_t *val) override;
    void load(int addr, uint16_t *val) override;
    void store(int addr, uint16_t val) override;
    void load_info(int addr, uint16_t **memp) override;
    void store_info(int addr, uint16_t **memp) override;

    // Set analog channel input voltage directly in millivolts (0..5000 mV)
    void set_millivolts(int channel, int16_t mv);
    void set_pin_level(int channel, atmegavm::PinLevel level);
    void set_noise_lsb(uint8_t lsb) { noise_lsb_ = lsb; }
    uint8_t noise_lsb() const { return noise_lsb_; }
    bool is_enabled() const { return (adcsra_reg & 0x80u) != 0u; }

    int pending_vector() const;
    void acknowledge_vector(int vec);

    typedef enum {
        ADCL = 0x04u,
        ADCH = 0x05u,
        ADCSRA = 0x06u,
        ADMUX = 0x07u
    } ADC_PORTS;

private:
    Config cfg_{};
    std::function<void()> on_irq_change_;
    uint8_t admux_reg{};
    uint8_t adcsra_reg{};
    uint8_t adcsrb_reg{};
    uint16_t adcw_reg{};
    uint8_t noise_lsb_ = 0;
    uint32_t rng_state_ = 0x13579BDFu;

    double analog_values[8]{};
    uint16_t digital_values[8]{};

    void calc();
};
