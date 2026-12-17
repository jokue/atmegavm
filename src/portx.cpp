#include "portx.h"

portx::portx(int *ports, vbus *vbus, const void *signal_owner, atmegavm::SignalNet * const *pin_nets)
    : comp(ports, vbus, 0x00, 0x00) {
    out_fun = [this](int port, uint16_t val) { this->out(port, val); };
    in_fun  = [this](int port, uint16_t *val) { this->in(port, val); };

    for (int i = 0; i < 3; ++i) {
        _ports[i] = ports[i];
    }

    if (pin_nets != nullptr) {
        bind_pins(signal_owner, pin_nets);
    }
}

void portx::bind_pins(const void *signal_owner, atmegavm::SignalNet * const *pin_nets) {
    signal_owner_ = signal_owner ? signal_owner : this;
    ext_pin_val = 0x00;
    ext_driven_mask = 0x00;
    ext_strong_mask_ = 0x00;
    for (int i = 0; i < 8; ++i) {
        pins_[i] = pin_nets ? pin_nets[i] : nullptr;
        if (pins_[i] != nullptr) {
            pins_[i]->drive(signal_owner_, atmegavm::PinLevel::hi_z());
            pins_[i]->add_listener(
                signal_owner_,
                [this, i](atmegavm::PinLevel lvl) { this->set_ext_signal(i, lvl); },
                /*external_only=*/true);
        }
    }
    drive_pins();
}

void portx::reset() {
    suppress_notify_ = true;
    ddrx_val = 0x00;
    port_val = 0x00;
    drive_pins();
    last_pin_val_ = pin_value();
    last_ddr_val_ = ddrx_val;
    last_port_val_ = port_val;
    suppress_notify_ = false;
}

void portx::notify_if_changed() {
    uint8_t cur = pin_value();
    if (cur != last_pin_val_ || ddrx_val != last_ddr_val_ || port_val != last_port_val_) {
        uint8_t prev = last_pin_val_;
        last_pin_val_ = cur;
        last_ddr_val_ = ddrx_val;
        last_port_val_ = port_val;
        if (!suppress_notify_ && on_pin_change_) {
            on_pin_change_(prev, cur);
        }
    }
}

void portx::out(int port, uint16_t val) {
    uint8_t v = static_cast<uint8_t>(val & 0xFFu);
    if (port == DDRx) {
        ddrx_val = v;
        drive_pins();
        notify_if_changed();
    } else if (port == PORTx) {
        port_val = v;
        drive_pins();
        notify_if_changed();
    } else if (port == PINx && pin_write_toggles_) {
        // ATmega328PB: writing 1 to a PINx bit toggles the corresponding PORTx bit
        port_val ^= v;
        drive_pins();
        notify_if_changed();
    }
}

void portx::in(int port, uint16_t *val) {
    /*
     * {DDxn, PORTxn, PUD}
     * {0,0,X} = Input, Pullup-OFF, Tristate Hi-Z
     * {0,1,0} = Input, Pullup-ON, Pxn will source current if ext. pulled low.
     * {1,0,X} = Output, Pullup-OFF, Output Low (Sink)
     * {1,1,X} = Output, Pullup-OFF, Output High (Source)
     */
    if (port == DDRx) {
        *val = ddrx_val;
    } else if (port == PINx) {
        uint8_t input_mask  = static_cast<uint8_t>(~ddrx_val);
        uint8_t ext_bits    = ext_pin_val & ext_driven_mask;
        uint8_t pullup_bits = port_val & static_cast<uint8_t>(~ext_driven_mask);
        *val = static_cast<uint16_t>((port_val & ddrx_val) | ((ext_bits | pullup_bits) & input_mask));
    } else if (port == PORTx) {
        *val = port_val;
    }
}

void portx::load(int, uint16_t *) {}
void portx::store(int, uint16_t) {}
void portx::load_info(int, uint16_t **) {}
void portx::store_info(int, uint16_t **) {}

void portx::drive_pins() {
    for (int i = 0; i < 8; ++i) {
        if (pins_[i] == nullptr) {
            continue;
        }
        bool ddxn   = (ddrx_val & (1u << i)) != 0u;
        bool portxn = (port_val & (1u << i)) != 0u;

        if (ddxn) {
            pins_[i]->drive(signal_owner_,
                            portxn ? atmegavm::PinLevel::strong_high() : atmegavm::PinLevel::strong_low());
        } else if (portxn) {
            pins_[i]->drive(signal_owner_, atmegavm::PinLevel::weak_high());
        } else {
            pins_[i]->drive(signal_owner_, atmegavm::PinLevel::hi_z());
        }
    }
}

void portx::set_bit(int bit_num, uint8_t value) {
    if (bit_num < 0 || bit_num >= 8) {
        return;
    }
    uint8_t b = value ? 1u : 0u;
    PORTX_SET_BIT(ext_pin_val, bit_num, b);
    PORTX_SET_BIT(ext_driven_mask, bit_num, 1u);
    PORTX_SET_BIT(ext_strong_mask_, bit_num, 1u);
    notify_if_changed();
}

void portx::set_ext_signal(int bit_num, atmegavm::PinLevel level) {
    if (bit_num < 0 || bit_num >= 8) {
        return;
    }
    if (!level.is_driven()) {
        PORTX_SET_BIT(ext_driven_mask, bit_num, 0u);
        PORTX_SET_BIT(ext_strong_mask_, bit_num, 0u);
    } else {
        uint8_t logic_level = level.is_logic_high() ? 1u : 0u;
        uint8_t is_strong = (level.strength > atmegavm::PinLevel::kStrengthWeak) ? 1u : 0u;
        PORTX_SET_BIT(ext_pin_val, bit_num, logic_level);
        PORTX_SET_BIT(ext_driven_mask, bit_num, 1u);
        PORTX_SET_BIT(ext_strong_mask_, bit_num, is_strong);
    }
    notify_if_changed();
}
