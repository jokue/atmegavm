#pragma once

#include <cstdint>
#include "comp.h"
#include "signal_bus.h"

#define PORTX_SET_BIT(A, i, val) \
        do { (A) &= static_cast<uint8_t>(~(1u << (i))); (A) |= static_cast<uint8_t>((val) << (i)); } while (false)
#define DDRx  (mPort - 1)
#define PINx  (mPort - 2)
#define PORTx (mPort)

class portx : public comp {
public:
    portx(int *ports, vbus *vbus, const void *signal_owner = nullptr, atmegavm::SignalNet * const *pin_nets = nullptr);

    void bind_pins(const void *signal_owner, atmegavm::SignalNet * const *pin_nets);
    void reset();
    void set_pin_write_toggles(bool enabled) { pin_write_toggles_ = enabled; }
    void set_on_pin_change(std::function<void(uint8_t old_pin, uint8_t new_pin)> cb) {
        on_pin_change_ = std::move(cb);
        last_pin_val_ = pin_value();
        last_ddr_val_ = ddrx_val;
        last_port_val_ = effective_port();
    }

    void in(int port, uint16_t *val) override;
    void out(int port, uint16_t val) override;
    void load(int addr, uint16_t *val) override;
    void store(int addr, uint16_t val) override;
    void load_info(int addr, uint16_t **memp) override;
    void store_info(int addr, uint16_t **memp) override;

    void set_bit(int bit_num, uint8_t value);
    void set_ext_signal(int bit_num, atmegavm::PinLevel level);
    // Hardware peripheral alternate-function output override (e.g. Timer OCnA/OCnB PWM).
    // Overrides pin output when DDR bit is 1 without modifying the PORTx register latch.
    void set_alt_output(int bit_num, bool enable, bool level);

    uint8_t ddr_value() const { return ddrx_val; }
    uint8_t port_value() const { return port_val; }
    uint8_t effective_port() const {
        return static_cast<uint8_t>((port_val & static_cast<uint8_t>(~alt_out_mask_)) |
                                    (alt_out_val_ & alt_out_mask_));
    }
    uint8_t driven_high_mask() const {
        uint8_t eff = effective_port();
        uint8_t in_m = static_cast<uint8_t>(~ddrx_val);
        return static_cast<uint8_t>((ddrx_val & eff) | (in_m & ext_strong_mask_ & ext_pin_val));
    }
    uint8_t driven_low_mask() const {
        uint8_t eff = effective_port();
        uint8_t in_m = static_cast<uint8_t>(~ddrx_val);
        return static_cast<uint8_t>((ddrx_val & static_cast<uint8_t>(~eff)) |
                                    (in_m & ext_strong_mask_ & static_cast<uint8_t>(~ext_pin_val)));
    }
    uint8_t pin_value() const {
        uint8_t eff = effective_port();
        uint8_t input_mask  = static_cast<uint8_t>(~ddrx_val);
        uint8_t ext_bits    = ext_pin_val & ext_driven_mask;
        uint8_t pullup_bits = port_val & static_cast<uint8_t>(~ext_driven_mask);
        return static_cast<uint8_t>((eff & ddrx_val) | ((ext_bits | pullup_bits) & input_mask));
    }

    enum PORT_ADDRS {
        PIND = 0x10u,
        DDRD,
        PORTD,
        PINC,
        DDRC,
        PORTC,
        PINB,
        DDRB,
        PORTB,
        PINA,
        DDRA,
        PORTA,
        // ATmega328PB I/O port offsets (data_addr - 0x20)
        PINB_328  = 0x03u,
        DDRB_328  = 0x04u,
        PORTB_328 = 0x05u,
        PINC_328  = 0x06u,
        DDRC_328  = 0x07u,
        PORTC_328 = 0x08u,
        PIND_328  = 0x09u,
        DDRD_328  = 0x0Au,
        PORTD_328 = 0x0Bu,
        PINE_328  = 0x0Cu,
        DDRE_328  = 0x0Du,
        PORTE_328 = 0x0Eu
    };

private:
    uint8_t port_val = 0x00;
    uint8_t ddrx_val = 0x00;
    uint8_t alt_out_mask_ = 0x00;
    uint8_t alt_out_val_ = 0x00;
    uint8_t ext_pin_val = 0x00;
    uint8_t ext_driven_mask = 0x00;
    uint8_t ext_strong_mask_ = 0x00;
    uint8_t last_pin_val_ = 0x00;
    uint8_t last_ddr_val_ = 0x00;
    uint8_t last_port_val_ = 0x00;
    bool pin_write_toggles_ = false;
    bool suppress_notify_ = false;

    const void *signal_owner_ = nullptr;
    atmegavm::SignalNet *pins_[8]{};
    std::function<void(uint8_t, uint8_t)> on_pin_change_;

    void drive_pins();
    void notify_if_changed();
};
