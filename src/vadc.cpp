#include "vadc.h"

#include <algorithm>
#include <cmath>

vadc::vadc(int *ports, vbus *vbus, const void *signal_owner, atmegavm::SignalNet * const *adc_nets)
    : comp(-1, vbus, 0x00, 0x00) {
    if (ports) {
        cfg_.adcl = ports[0];
        cfg_.adch = ports[1];
        cfg_.adcsra = ports[2];
        cfg_.admux = ports[3];
    }
    out_fun = [this](int port, uint16_t val) { this->out(port, val); };
    in_fun  = [this](int port, uint16_t *val) { this->in(port, val); };
    register_ports({cfg_.adcl, cfg_.adch, cfg_.adcsra, cfg_.admux, cfg_.adcsrb});

    if (adc_nets != nullptr) {
        bind_pins(signal_owner, adc_nets);
    }
}

vadc::vadc(const Config &cfg, vbus *vbus, std::function<void()> on_irq_change)
    : comp(-1, vbus, 0x00, 0x00), cfg_(cfg), on_irq_change_(std::move(on_irq_change)) {
    out_fun = [this](int port, uint16_t val) { this->out(port, val); };
    in_fun  = [this](int port, uint16_t *val) { this->in(port, val); };
    register_ports({cfg_.adcl, cfg_.adch, cfg_.adcsra, cfg_.admux, cfg_.adcsrb});
}

void vadc::bind_pins(const void *signal_owner, atmegavm::SignalNet * const *adc_nets) {
    if (adc_nets == nullptr) {
        return;
    }
    const void *owner = signal_owner ? signal_owner : this;
    for (int i = 0; i < 8; ++i) {
        if (adc_nets[i] != nullptr) {
            adc_nets[i]->add_listener(
                owner,
                [this, i](atmegavm::PinLevel lvl) { this->set_pin_level(i, lvl); },
                /*external_only=*/true);
        }
    }
}

void vadc::reset() {
    admux_reg = 0;
    adcsra_reg = 0;
    adcsrb_reg = 0;
    adcw_reg = 0;
}

int vadc::pending_vector() const {
    if (cfg_.vec_adc >= 0 && (adcsra_reg & 0x08u) && (adcsra_reg & 0x10u)) {
        return cfg_.vec_adc;
    }
    return -1;
}

void vadc::acknowledge_vector(int vec) {
    if (vec == cfg_.vec_adc) {
        adcsra_reg &= static_cast<uint8_t>(~0x10u);
    }
}

void vadc::out(int port, uint16_t val) {
    uint8_t v = static_cast<uint8_t>(val & 0xFFu);
    if (port == cfg_.adcl || port == cfg_.adch) {
        // ADCL and ADCH are read-only conversion result registers
        return;
    }
    if (port == cfg_.admux) {
        admux_reg = v;
    } else if (port == cfg_.adcsrb) {
        adcsrb_reg = v;
    } else if (port == cfg_.adcsra) {
        // Writing 1 to ADIF (bit 4) clears ADIF on AVR; otherwise preserve existing ADIF
        uint8_t prev_adif = adcsra_reg & 0x10u;
        adcsra_reg = static_cast<uint8_t>((v & static_cast<uint8_t>(~0x10u)) | ((v & 0x10u) ? 0x00u : prev_adif));
        // Start conversion only when both ADEN (bit 7) and ADSC (bit 6) are set
        if ((adcsra_reg & 0xC0u) == 0xC0u) {
            calc();
            if ((adcsra_reg & 0x08u) && on_irq_change_) {
                on_irq_change_();
            }
        }
    }
}

void vadc::in(int port, uint16_t *val) {
    if (!val) return;
    bool adlar = (admux_reg & 0x20u) != 0u;
    if (port == cfg_.adcl) {
        *val = adlar ? static_cast<uint16_t>((adcw_reg << 6u) & 0xC0u)
                     : static_cast<uint16_t>(adcw_reg & 0xFFu);
    } else if (port == cfg_.adch) {
        *val = adlar ? static_cast<uint16_t>((adcw_reg >> 2u) & 0xFFu)
                     : static_cast<uint16_t>((adcw_reg >> 8u) & 0x03u);
    } else if (port == cfg_.admux) {
        *val = admux_reg;
    } else if (port == cfg_.adcsra) {
        *val = adcsra_reg;
    } else if (port == cfg_.adcsrb) {
        *val = adcsrb_reg;
    }
}

void vadc::load(int, uint16_t *) {}
void vadc::store(int, uint16_t) {}
void vadc::load_info(int, uint16_t **) {}
void vadc::store_info(int, uint16_t **) {}

void vadc::set_millivolts(int channel, int16_t mv) {
    if (channel < 0 || channel >= 8) {
        return;
    }
    analog_values[channel] = (mv > 0) ? static_cast<double>(mv) : 0.0;
}

void vadc::set_pin_level(int channel, atmegavm::PinLevel level) {
    if (channel < 0 || channel >= 8) {
        return;
    }
    double mv = (level.is_driven() && level.millivolts > 0)
                    ? static_cast<double>(level.millivolts)
                    : 0.0;
    analog_values[channel] = mv;
}

void vadc::calc() {
    uint8_t adc_num = admux_reg & (cfg_.is_328pb ? 0x0Fu : 0x1Fu);
    uint8_t refs = (admux_reg >> 6u) & 0x03u;
    const double int_ref = cfg_.is_328pb ? 1100.0 : 2560.0;
    double vref_mv = (refs == 0x03u) ? int_ref : 5000.0;
    double vin_mv = 0.0;

    if (adc_num < 8u) {
        // Virtual potentiometers drive 0..5000 mV (0..100%). When the internal
        // reference (REFS=11) is selected, scale ratiometrically so 50% maps to ~512
        // (matching SPiCboard's AREF-referenced divider).
        vin_mv = (refs == 0x03u) ? (analog_values[adc_num] * (int_ref / 5000.0))
                                 : analog_values[adc_num];
    } else if (!cfg_.is_328pb && adc_num == 30u) {
        vin_mv = 1220.0; // Internal 1.22V bandgap reference (ATmega32)
    } else if (cfg_.is_328pb && adc_num == 14u) {
        vin_mv = 1100.0; // Internal 1.1V bandgap reference (ATmega328PB)
    } else {
        vin_mv = 0.0; // GND / reserved
    }

    double normalized = std::clamp(vin_mv / vref_mv, 0.0, 1.0);
    int raw = static_cast<int>(std::lround(normalized * 1023.0));
    if (noise_lsb_ > 0u) {
        uint32_t x = rng_state_;
        x ^= x << 13u;
        x ^= x >> 17u;
        x ^= x << 5u;
        rng_state_ = x;
        int span = static_cast<int>(noise_lsb_) * 2 + 1;
        int delta = static_cast<int>(x % static_cast<uint32_t>(span)) - static_cast<int>(noise_lsb_);
        raw = std::clamp(raw + delta, 0, 1023);
    }
    uint16_t result = static_cast<uint16_t>(raw);
    if (adc_num < 8u) {
        digital_values[adc_num] = result;
    }
    adcw_reg = result;
    SET_DONE;
}
