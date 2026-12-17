#include "vspi.h"

namespace {
uint8_t reverse_bits8(uint8_t b) {
    uint8_t r = 0;
    for (int i = 0; i < 8; ++i) {
        r = static_cast<uint8_t>((r << 1u) | (b & 1u));
        b >>= 1u;
    }
    return r;
}
} // namespace

vspi::vspi(const Config &cfg, vbus *vbus, std::function<void()> on_irq_change)
    : comp(-1, vbus, 0x00, 0x00), cfg_(cfg), on_irq_change_(std::move(on_irq_change)) {
    out_fun = [this](int p, uint16_t v) { this->out(p, v); };
    in_fun  = [this](int p, uint16_t *v) { this->in(p, v); };
    register_ports({cfg_.spcr, cfg_.spsr, cfg_.spdr});
}

void vspi::reset() {
    spcr_ = 0;
    spsr_ = 0;
    spdr_ = 0;
    spsr_read_with_spif_ = false;
}

void vspi::set_transfer_callback(std::function<uint8_t(uint8_t)> cb) {
    transfer_cb_ = std::move(cb);
}

int vspi::pending_vector() const {
    if (cfg_.vec_stc >= 0 && (spcr_ & 0x80u) && (spsr_ & 0x80u)) {
        return cfg_.vec_stc;
    }
    return -1;
}

void vspi::acknowledge_vector(int vec) {
    if (vec == cfg_.vec_stc) {
        spsr_ &= static_cast<uint8_t>(~0x80u);
        spsr_read_with_spif_ = false;
    }
}

void vspi::out(int port, uint16_t val) {
    uint8_t v = static_cast<uint8_t>(val & 0xFFu);
    if (port == cfg_.spcr) {
        spcr_ = v;
        if (on_irq_change_ && (spcr_ & 0x80u)) on_irq_change_();
    } else if (port == cfg_.spsr) {
        // Only SPI2X (bit 0) is writable
        spsr_ = static_cast<uint8_t>((spsr_ & 0xC0u) | (v & 0x01u));
    } else if (port == cfg_.spdr) {
        if (spsr_read_with_spif_) {
            spsr_ &= static_cast<uint8_t>(~0xC0u);
            spsr_read_with_spif_ = false;
        }
        if ((spcr_ & 0x50u) == 0x50u) { // SPE | MSTR
            uint8_t wire = (spcr_ & 0x20u) ? reverse_bits8(v) : v; // DORD: 1 = LSB first
            uint8_t rx = transfer_cb_ ? transfer_cb_(wire) : 0xFFu;
            spdr_ = (spcr_ & 0x20u) ? reverse_bits8(rx) : rx;
            spsr_ |= 0x80u; // SPIF
            if (on_irq_change_ && (spcr_ & 0x80u)) on_irq_change_();
        } else {
            spdr_ = v;
        }
    }
}

void vspi::in(int port, uint16_t *val) {
    if (!val) return;
    if (port == cfg_.spcr) {
        *val = spcr_;
    } else if (port == cfg_.spsr) {
        *val = spsr_;
        if (spsr_ & 0x80u) {
            spsr_read_with_spif_ = true;
        }
    } else if (port == cfg_.spdr) {
        *val = spdr_;
        if (spsr_read_with_spif_) {
            spsr_ &= static_cast<uint8_t>(~0xC0u);
            spsr_read_with_spif_ = false;
        }
    }
}

void vspi::load(int, uint16_t *) {}
void vspi::store(int, uint16_t) {}
void vspi::load_info(int, uint16_t **) {}
void vspi::store_info(int, uint16_t **) {}
