#include "vtimer.h"

#include <algorithm>
#include <limits>

vtimer::vtimer(const Config &cfg, vbus *vbus, std::function<void()> on_config_change)
    : comp(-1, vbus, 0x00, 0x00), cfg_(cfg), on_config_change_(std::move(on_config_change)) {
    out_fun = [this](int p, uint16_t v) { this->out(p, v); };
    in_fun  = [this](int p, uint16_t *v) { this->in(p, v); };
    register_ports({
        cfg_.tccra, cfg_.tccrb,
        cfg_.tcnt_l, cfg_.tcnt_h,
        cfg_.ocra_l, cfg_.ocra_h,
        cfg_.ocrb_l, cfg_.ocrb_h,
        cfg_.icr_l, cfg_.icr_h,
        cfg_.timsk, cfg_.tifr
    });
}

void vtimer::reset() {
    tccra_ = 0;
    tccrb_ = 0;
    tcnt_ = 0;
    ocra_ = 0;
    ocrb_ = 0;
    icr_ = 0;
    temp_ = 0;
    timsk_ = 0;
    tifr_ = 0;
    prescale_accum_ = 0;
    oc_a_toggle_ = false;
    oc_b_toggle_ = false;
}

uint16_t vtimer::active_prescaler() const {
    uint8_t cs = cfg_.is_legacy_m32_8bit ? (tccra_ & 0x07u) : (tccrb_ & 0x07u);
    return cfg_.prescalers[cs];
}

uint8_t vtimer::irq_enable_mask() const {
    return static_cast<uint8_t>((1u << cfg_.toie_bit) |
                                (1u << cfg_.ociea_bit) |
                                ((cfg_.vec_compb >= 0) ? (1u << cfg_.ocieb_bit) : 0u));
}

uint8_t vtimer::wgm_mode() const {
    if (cfg_.is_legacy_m32_8bit) {
        return static_cast<uint8_t>(((tccra_ >> 6u) & 0x01u) | ((tccra_ >> 2u) & 0x02u));
    }
    if (cfg_.is_16bit) {
        return static_cast<uint8_t>((tccra_ & 0x03u) | ((tccrb_ >> 1u) & 0x0Cu));
    }
    return static_cast<uint8_t>((tccra_ & 0x03u) | ((tccrb_ >> 1u) & 0x04u));
}

uint8_t vtimer::com_mode(bool is_b) const {
    if (cfg_.is_legacy_m32_8bit) {
        return is_b ? 0u : static_cast<uint8_t>((tccra_ >> 4u) & 0x03u);
    }
    return is_b ? static_cast<uint8_t>((tccra_ >> 4u) & 0x03u)
                : static_cast<uint8_t>((tccra_ >> 6u) & 0x03u);
}

vtimer::OcOutput vtimer::compute_oc(bool is_b) const {
    const uint8_t com = com_mode(is_b);
    if (com == 0u) {
        return OcOutput{};
    }
    const uint8_t m = wgm_mode();
    bool is_fast_pwm = false;
    bool is_phase_pwm = false;
    if (cfg_.is_legacy_m32_8bit) {
        is_phase_pwm = (m == 1u);
        is_fast_pwm = (m == 3u);
    } else if (!cfg_.is_16bit) {
        is_phase_pwm = (m == 1u || m == 5u);
        is_fast_pwm = (m == 3u || m == 7u);
    } else {
        is_phase_pwm = (m == 1u || m == 2u || m == 3u || m == 8u || m == 9u || m == 10u || m == 11u);
        is_fast_pwm = (m == 5u || m == 6u || m == 7u || m == 14u || m == 15u);
    }

    const uint32_t top = current_top();
    const uint32_t ocr = is_b ? ocrb_ : ocra_;
    if ((is_fast_pwm || is_phase_pwm) && (com == 2u || com == 3u)) {
        float duty = 0.0f;
        if (is_fast_pwm) {
            duty = (top == 0u) ? 1.0f
                               : static_cast<float>(std::min<uint32_t>(ocr + 1u, top + 1u)) /
                                     static_cast<float>(top + 1u);
        } else {
            duty = (top == 0u) ? 0.0f
                               : static_cast<float>(std::min<uint32_t>(ocr, top)) /
                                     static_cast<float>(top);
        }
        if (com == 3u) duty = 1.0f - duty;
        const bool non_inv_hi = is_fast_pwm ? (tcnt_ <= ocr) : (tcnt_ < ocr);
        const bool level = (com == 3u) ? !non_inv_hi : non_inv_hi;
        return OcOutput{true, level, true, std::clamp(duty, 0.0f, 1.0f)};
    }
    if (com == 1u) {
        const bool level = is_b ? oc_b_toggle_ : oc_a_toggle_;
        const bool running = is_running();
        return OcOutput{true, level, running, running ? 0.5f : (level ? 1.0f : 0.0f)};
    }
    const bool level = (com == 3u);
    return OcOutput{true, level, false, level ? 1.0f : 0.0f};
}

uint32_t vtimer::current_top() const {
    uint8_t m = wgm_mode();
    if (!cfg_.is_16bit) {
        switch (m) {
            case 2u: // CTC (OCRA)
            case 5u: // Phase-correct PWM (OCRA)
            case 7u: // Fast PWM (OCRA)
                return ocra_;
            default:
                return 0xFFu;
        }
    }
    switch (m) {
        case 4u:  // CTC (OCRA)
        case 9u:
        case 11u:
        case 15u:
            return ocra_;
        case 12u: // CTC (ICR)
        case 8u:
        case 10u:
        case 14u:
            return icr_;
        case 1u:
        case 5u:
            return 0x00FFu;
        case 2u:
        case 6u:
            return 0x01FFu;
        case 3u:
        case 7u:
            return 0x03FFu;
        default:
            return 0xFFFFu;
    }
}

uint64_t vtimer::ticks_until_match(uint32_t cur, uint32_t target, uint32_t top) const {
    if (target > top) {
        return std::numeric_limits<uint64_t>::max();
    }
    if (cur < target) {
        return static_cast<uint64_t>(target - cur);
    }
    uint32_t period = top + 1u;
    return static_cast<uint64_t>(period - cur + target);
}

void vtimer::advance(uint64_t cycles) {
    uint16_t ps = active_prescaler();
    if (ps == 0u || cycles == 0u) {
        return;
    }
    prescale_accum_ += cycles;
    uint64_t ticks = prescale_accum_ / ps;
    prescale_accum_ %= ps;
    if (ticks == 0u) {
        return;
    }

    uint32_t top = current_top();
    uint32_t maxc = max_count();
    uint32_t cur = tcnt_;
    uint8_t mode = wgm_mode();
    bool is_ctc = cfg_.is_16bit ? (mode == 4u || mode == 12u) : (mode == 2u);

    auto check_cross = [&](uint32_t target, uint8_t flag_bit, bool is_b) {
        if (target > top) return;
        if (cur <= top) {
            uint64_t dist = ticks_until_match(cur, target, top);
            if (ticks >= dist) {
                tifr_ |= static_cast<uint8_t>(1u << flag_bit);
                if (com_mode(is_b) == 1u) {
                    if (is_b) oc_b_toggle_ = !oc_b_toggle_;
                    else oc_a_toggle_ = !oc_a_toggle_;
                }
            }
        }
    };

    if (cur > top) {
        // AVR quirk: if TCNT was written above TOP in CTC/PWM, it counts up to MAX,
        // wraps to 0 (setting TOV), and then continues normally inside [0..TOP].
        uint64_t to_wrap = static_cast<uint64_t>(maxc - cur) + 1u;
        if (ocra_ > cur && ocra_ <= maxc && ticks >= static_cast<uint64_t>(ocra_ - cur)) {
            tifr_ |= static_cast<uint8_t>(1u << cfg_.ocfa_bit);
        }
        if (cfg_.vec_compb >= 0 && ocrb_ > cur && ocrb_ <= maxc && ticks >= static_cast<uint64_t>(ocrb_ - cur)) {
            tifr_ |= static_cast<uint8_t>(1u << cfg_.ocfb_bit);
        }
        if (ticks < to_wrap) {
            tcnt_ = static_cast<uint16_t>(cur + ticks);
            return;
        }
        tifr_ |= static_cast<uint8_t>(1u << cfg_.tov_bit);
        ticks -= to_wrap;
        cur = 0;
        if (ocra_ == 0u) tifr_ |= static_cast<uint8_t>(1u << cfg_.ocfa_bit);
        if (cfg_.vec_compb >= 0 && ocrb_ == 0u) tifr_ |= static_cast<uint8_t>(1u << cfg_.ocfb_bit);
        if (ticks == 0u) {
            tcnt_ = 0;
            return;
        }
    }

    // Compare A & B matches occur when counter reaches OCRnA / OCRnB
    check_cross(ocra_, cfg_.ocfa_bit, false);
    if (cfg_.vec_compb >= 0) {
        check_cross(ocrb_, cfg_.ocfb_bit, true);
    }

    uint32_t period = top + 1u;
    uint64_t to_wrap = static_cast<uint64_t>(period - cur);
    if (ticks >= to_wrap) {
        // In CTC mode with TOP < MAX, TOV is only set when TOP == MAX on AVR;
        // in Normal / PWM modes, TOV is set on every wrap at TOP.
        if (!is_ctc || top == maxc) {
            tifr_ |= static_cast<uint8_t>(1u << cfg_.tov_bit);
        }
        // In CTC mode with TOP == 0, OCFA fires every tick
        if (is_ctc && top == 0u && ocra_ == 0u) {
            tifr_ |= static_cast<uint8_t>(1u << cfg_.ocfa_bit);
        }
        uint64_t rem = (ticks - to_wrap) % period;
        tcnt_ = static_cast<uint16_t>(rem);
    } else {
        tcnt_ = static_cast<uint16_t>(cur + ticks);
    }
}

uint64_t vtimer::cycles_until_next_irq() const {
    uint16_t ps = active_prescaler();
    if (ps == 0u || !has_enabled_irq()) {
        return std::numeric_limits<uint64_t>::max();
    }
    if (pending_vector() >= 0) {
        return 0u;
    }

    uint32_t top = current_top();
    uint32_t maxc = max_count();
    uint32_t cur = tcnt_;
    uint8_t mode = wgm_mode();
    bool is_ctc = cfg_.is_16bit ? (mode == 4u || mode == 12u) : (mode == 2u);

    uint64_t min_ticks = std::numeric_limits<uint64_t>::max();
    if (cur > top) {
        min_ticks = static_cast<uint64_t>(maxc - cur) + 1u;
        if ((timsk_ & (1u << cfg_.ociea_bit)) && ocra_ > cur) {
            min_ticks = std::min<uint64_t>(min_ticks, ocra_ - cur);
        }
    } else {
        if ((timsk_ & (1u << cfg_.ociea_bit)) && ocra_ <= top) {
            min_ticks = std::min(min_ticks, ticks_until_match(cur, ocra_, top));
        }
        if (cfg_.vec_compb >= 0 && (timsk_ & (1u << cfg_.ocieb_bit)) && ocrb_ <= top) {
            min_ticks = std::min(min_ticks, ticks_until_match(cur, ocrb_, top));
        }
        if ((timsk_ & (1u << cfg_.toie_bit)) && (!is_ctc || top == maxc)) {
            uint64_t to_wrap = static_cast<uint64_t>(top + 1u - cur);
            min_ticks = std::min(min_ticks, to_wrap);
        }
    }

    if (min_ticks == std::numeric_limits<uint64_t>::max()) {
        return min_ticks;
    }
    uint64_t total = min_ticks * ps;
    return (total > prescale_accum_) ? (total - prescale_accum_) : 1u;
}

int vtimer::pending_vector() const {
    if (cfg_.vec_compa >= 0 && (timsk_ & (1u << cfg_.ociea_bit)) && (tifr_ & (1u << cfg_.ocfa_bit))) {
        return cfg_.vec_compa;
    }
    if (cfg_.vec_compb >= 0 && (timsk_ & (1u << cfg_.ocieb_bit)) && (tifr_ & (1u << cfg_.ocfb_bit))) {
        return cfg_.vec_compb;
    }
    if (cfg_.vec_ovf >= 0 && (timsk_ & (1u << cfg_.toie_bit)) && (tifr_ & (1u << cfg_.tov_bit))) {
        return cfg_.vec_ovf;
    }
    return -1;
}

void vtimer::acknowledge_vector(int vec) {
    if (vec == cfg_.vec_compa) {
        tifr_ &= static_cast<uint8_t>(~(1u << cfg_.ocfa_bit));
    } else if (vec == cfg_.vec_compb) {
        tifr_ &= static_cast<uint8_t>(~(1u << cfg_.ocfb_bit));
    } else if (vec == cfg_.vec_ovf) {
        tifr_ &= static_cast<uint8_t>(~(1u << cfg_.tov_bit));
    }
}

void vtimer::out(int port, uint16_t val) {
    uint8_t v = static_cast<uint8_t>(val & 0xFFu);
    bool changed = false;
    if (port == cfg_.tccra) {
        uint8_t old = tccra_;
        tccra_ = v;
        if (cfg_.is_legacy_m32_8bit || (v & 0xF3u) != (old & 0xF3u)) changed = true;
    } else if (port == cfg_.tccrb) {
        uint16_t old_ps = active_prescaler();
        tccrb_ = v;
        if (active_prescaler() != old_ps) prescale_accum_ = 0;
        changed = true;
    } else if (port == cfg_.tcnt_h && cfg_.is_16bit) {
        temp_ = v;
    } else if (port == cfg_.tcnt_l) {
        tcnt_ = cfg_.is_16bit ? static_cast<uint16_t>((static_cast<uint16_t>(temp_) << 8u) | v) : v;
        changed = true;
    } else if (port == cfg_.ocra_h && cfg_.is_16bit) {
        temp_ = v;
    } else if (port == cfg_.ocra_l) {
        ocra_ = cfg_.is_16bit ? static_cast<uint16_t>((static_cast<uint16_t>(temp_) << 8u) | v) : v;
        changed = true;
    } else if (port == cfg_.ocrb_h && cfg_.is_16bit) {
        temp_ = v;
    } else if (port == cfg_.ocrb_l) {
        ocrb_ = cfg_.is_16bit ? static_cast<uint16_t>((static_cast<uint16_t>(temp_) << 8u) | v) : v;
        changed = true;
    } else if (port == cfg_.icr_h && cfg_.is_16bit) {
        temp_ = v;
    } else if (port == cfg_.icr_l) {
        icr_ = cfg_.is_16bit ? static_cast<uint16_t>((static_cast<uint16_t>(temp_) << 8u) | v) : v;
        changed = true;
    } else if (port == cfg_.timsk) {
        timsk_ = v;
        changed = true;
    } else if (port == cfg_.tifr) {
        // Writing 1 clears the corresponding interrupt flag on AVR
        tifr_ &= static_cast<uint8_t>(~v);
        changed = true;
    }
    if (changed && on_config_change_) {
        on_config_change_();
    }
}

void vtimer::in(int port, uint16_t *val) {
    if (!val) return;
    if (port == cfg_.tccra) {
        *val = tccra_;
    } else if (port == cfg_.tccrb) {
        *val = tccrb_;
    } else if (port == cfg_.tcnt_l) {
        if (cfg_.is_16bit) temp_ = static_cast<uint8_t>(tcnt_ >> 8u);
        *val = static_cast<uint8_t>(tcnt_ & 0xFFu);
        if (on_config_change_ && is_running()) on_config_change_();
    } else if (port == cfg_.tcnt_h && cfg_.is_16bit) {
        *val = temp_;
    } else if (port == cfg_.ocra_l) {
        *val = static_cast<uint8_t>(ocra_ & 0xFFu);
    } else if (port == cfg_.ocra_h && cfg_.is_16bit) {
        *val = static_cast<uint8_t>(ocra_ >> 8u);
    } else if (port == cfg_.ocrb_l) {
        *val = static_cast<uint8_t>(ocrb_ & 0xFFu);
    } else if (port == cfg_.ocrb_h && cfg_.is_16bit) {
        *val = static_cast<uint8_t>(ocrb_ >> 8u);
    } else if (port == cfg_.icr_l) {
        if (cfg_.is_16bit) temp_ = static_cast<uint8_t>(icr_ >> 8u);
        *val = static_cast<uint8_t>(icr_ & 0xFFu);
    } else if (port == cfg_.icr_h && cfg_.is_16bit) {
        *val = temp_;
    } else if (port == cfg_.timsk) {
        *val = timsk_;
    } else if (port == cfg_.tifr) {
        *val = tifr_;
        if (on_config_change_ && is_running()) on_config_change_();
    }
}

void vtimer::load(int, uint16_t *) {}
void vtimer::store(int, uint16_t) {}
void vtimer::load_info(int, uint16_t **) {}
void vtimer::store_info(int, uint16_t **) {}
