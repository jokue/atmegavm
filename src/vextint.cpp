#include "vextint.h"

vextint::vextint(const Config &cfg, vbus *vbus, std::function<void()> on_irq_change)
    : comp(-1, vbus, 0x00, 0x00), cfg_(cfg), on_irq_change_(std::move(on_irq_change)) {
    out_fun = [this](int p, uint16_t v) { this->out(p, v); };
    in_fun  = [this](int p, uint16_t *v) { this->in(p, v); };
    register_ports({
        cfg_.eicra, cfg_.eimsk, cfg_.eifr,
        cfg_.pcicr, cfg_.pcifr,
        cfg_.pcmsk[0], cfg_.pcmsk[1], cfg_.pcmsk[2], cfg_.pcmsk[3],
        cfg_.smcr, cfg_.mcusr
    });
}

void vextint::reset() {
    eicra_ = 0;
    eimsk_ = 0;
    eifr_ = 0;
    pcicr_ = 0;
    pcifr_ = 0;
    for (int i = 0; i < 4; ++i) pcmsk_[i] = 0;
    smcr_ = 0;
    mcusr_ = 0;
    int0_level_ = true;
    int1_level_ = true;
}

void vextint::eval_edge(uint8_t isc, bool old_high, bool new_high, uint8_t flag_bit) {
    bool trigger = false;
    switch (isc & 0x03u) {
        case 0x00u: break; // Low-level triggered (checked dynamically in pending_vector)
        case 0x01u: trigger = (old_high != new_high); break; // Any logical change
        case 0x02u: trigger = (old_high && !new_high); break; // Falling edge
        case 0x03u: trigger = (!old_high && new_high); break; // Rising edge
    }
    if (trigger) {
        eifr_ |= static_cast<uint8_t>(1u << flag_bit);
        if ((eimsk_ & (1u << flag_bit)) && on_irq_change_) {
            on_irq_change_();
        }
    }
}

void vextint::on_int0_pin(bool old_high, bool new_high) {
    int0_level_ = new_high;
    eval_edge(eicra_ & 0x03u, old_high, new_high, cfg_.int0_bit);
    if ((eicra_ & 0x03u) == 0u && !new_high && (eimsk_ & (1u << cfg_.int0_bit)) && on_irq_change_) {
        on_irq_change_();
    }
}

void vextint::on_int1_pin(bool old_high, bool new_high) {
    int1_level_ = new_high;
    eval_edge((eicra_ >> 2u) & 0x03u, old_high, new_high, cfg_.int1_bit);
    if (((eicra_ >> 2u) & 0x03u) == 0u && !new_high && (eimsk_ & (1u << cfg_.int1_bit)) && on_irq_change_) {
        on_irq_change_();
    }
}

void vextint::on_pcint_port(int bank, uint8_t old_pin, uint8_t new_pin) {
    if (bank < 0 || bank >= 4 || cfg_.vec_pcint[bank] < 0) return;
    uint8_t changed = static_cast<uint8_t>((old_pin ^ new_pin) & pcmsk_[bank]);
    if (changed != 0u) {
        pcifr_ |= static_cast<uint8_t>(1u << bank);
        if ((pcicr_ & (1u << bank)) && on_irq_change_) {
            on_irq_change_();
        }
    }
}

bool vextint::sleep_enabled() const {
    if (cfg_.is_328pb) {
        return (smcr_ & 0x01u) != 0u; // SE bit in SMCR
    }
    return (eicra_ & 0x20u) != 0u; // SE bit (bit 5) in ATmega32 MCUCR
}

int vextint::pending_vector() const {
    uint8_t isc0 = eicra_ & 0x03u;
    if (cfg_.vec_int0 >= 0 && (eimsk_ & (1u << cfg_.int0_bit))) {
        if ((isc0 == 0u && !int0_level_) || (isc0 != 0u && (eifr_ & (1u << cfg_.int0_bit)))) {
            return cfg_.vec_int0;
        }
    }
    uint8_t isc1 = (eicra_ >> 2u) & 0x03u;
    if (cfg_.vec_int1 >= 0 && (eimsk_ & (1u << cfg_.int1_bit))) {
        if ((isc1 == 0u && !int1_level_) || (isc1 != 0u && (eifr_ & (1u << cfg_.int1_bit)))) {
            return cfg_.vec_int1;
        }
    }
    for (int i = 0; i < 4; ++i) {
        if (cfg_.vec_pcint[i] >= 0 && (pcicr_ & (1u << i)) && (pcifr_ & (1u << i))) {
            return cfg_.vec_pcint[i];
        }
    }
    return -1;
}

void vextint::acknowledge_vector(int vec) {
    if (vec == cfg_.vec_int0 && (eicra_ & 0x03u) != 0u) {
        eifr_ &= static_cast<uint8_t>(~(1u << cfg_.int0_bit));
    } else if (vec == cfg_.vec_int1 && ((eicra_ >> 2u) & 0x03u) != 0u) {
        eifr_ &= static_cast<uint8_t>(~(1u << cfg_.int1_bit));
    } else {
        for (int i = 0; i < 4; ++i) {
            if (vec == cfg_.vec_pcint[i]) {
                pcifr_ &= static_cast<uint8_t>(~(1u << i));
            }
        }
    }
}

void vextint::out(int port, uint16_t val) {
    uint8_t v = static_cast<uint8_t>(val & 0xFFu);
    bool changed = false;
    if (port == cfg_.eicra) { eicra_ = v; changed = true; }
    else if (port == cfg_.eimsk) { eimsk_ = v; changed = true; }
    else if (port == cfg_.eifr) { eifr_ &= static_cast<uint8_t>(~v); changed = true; }
    else if (port == cfg_.pcicr) { pcicr_ = v; changed = true; }
    else if (port == cfg_.pcifr) { pcifr_ &= static_cast<uint8_t>(~v); changed = true; }
    else if (port == cfg_.smcr) { smcr_ = v; }
    else if (port == cfg_.mcusr) { mcusr_ &= static_cast<uint8_t>(~v); }
    else {
        for (int i = 0; i < 4; ++i) {
            if (port == cfg_.pcmsk[i]) { pcmsk_[i] = v; changed = true; break; }
        }
    }
    if (changed && on_irq_change_) {
        on_irq_change_();
    }
}

void vextint::in(int port, uint16_t *val) {
    if (!val) return;
    if (port == cfg_.eicra) *val = eicra_;
    else if (port == cfg_.eimsk) *val = eimsk_;
    else if (port == cfg_.eifr) *val = eifr_;
    else if (port == cfg_.pcicr) *val = pcicr_;
    else if (port == cfg_.pcifr) *val = pcifr_;
    else if (port == cfg_.smcr) *val = smcr_;
    else if (port == cfg_.mcusr) *val = mcusr_;
    else {
        for (int i = 0; i < 4; ++i) {
            if (port == cfg_.pcmsk[i]) { *val = pcmsk_[i]; break; }
        }
    }
}

void vextint::load(int, uint16_t *) {}
void vextint::store(int, uint16_t) {}
void vextint::load_info(int, uint16_t **) {}
void vextint::store_info(int, uint16_t **) {}
