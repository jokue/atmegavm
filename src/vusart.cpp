#include <cstdio>
#include "vusart.h"

vusart::vusart(int port, vbus *vbus) : comp(-1, vbus, 0x00, 0x00) {
    cfg_.udr = port;
    out_fun = [this](int p, uint16_t val) { this->out(p, val); };
    in_fun  = [this](int p, uint16_t *val) { this->in(p, val); };
    register_ports({cfg_.udr});
}

vusart::vusart(const Config &cfg, vbus *vbus, std::function<void()> on_irq_change)
    : comp(-1, vbus, 0x00, 0x00), cfg_(cfg), on_irq_change_(std::move(on_irq_change)) {
    out_fun = [this](int p, uint16_t val) { this->out(p, val); };
    in_fun  = [this](int p, uint16_t *val) { this->in(p, val); };
    register_ports({cfg_.ucsra, cfg_.ucsrb, cfg_.ucsrc, cfg_.ubrrl, cfg_.ubrrh, cfg_.udr});
}

void vusart::reset() {
    rx_queue_.clear();
    ucsra_ = 0x20u; // UDRE set
    ucsrb_ = 0x00u;
    ucsrc_ = 0x06u;
    ubrrl_ = 0x00u;
    ubrrh_ = 0x00u;
    tx_cycles_left_ = 0u;
}

void vusart::set_tx_callback(std::function<void(uint8_t)> cb) {
    tx_callback = std::move(cb);
}

void vusart::push_rx_byte(uint8_t byte) {
    if (rx_queue_.size() < 256u) {
        rx_queue_.push_back(byte);
        ucsra_ |= 0x80u; // RXC
        if ((ucsrb_ & 0x80u) && on_irq_change_) {
            on_irq_change_();
        }
    }
}

void vusart::advance(uint64_t cycles) {
    if (tx_cycles_left_ == 0u || cycles == 0u) return;
    if (cycles >= tx_cycles_left_) {
        tx_cycles_left_ = 0u;
        ucsra_ |= 0x40u; // TXC set once the simulated shift-out finishes
        if ((ucsrb_ & 0x40u) && on_irq_change_) {
            on_irq_change_();
        }
    } else {
        tx_cycles_left_ -= static_cast<uint32_t>(cycles);
    }
}

int vusart::pending_vector() const {
    if (cfg_.vec_rxc >= 0 && (ucsrb_ & 0x80u) && !rx_queue_.empty()) return cfg_.vec_rxc;
    if (cfg_.vec_udre >= 0 && (ucsrb_ & 0x20u) && (ucsra_ & 0x20u)) return cfg_.vec_udre;
    if (cfg_.vec_txc >= 0 && (ucsrb_ & 0x40u) && (ucsra_ & 0x40u)) return cfg_.vec_txc;
    return -1;
}

void vusart::acknowledge_vector(int vec) {
    if (vec == cfg_.vec_txc) {
        ucsra_ &= static_cast<uint8_t>(~0x40u);
    }
}

void vusart::out(int port, uint16_t val) {
    uint8_t v = static_cast<uint8_t>(val & 0xFFu);
    if (port == cfg_.udr) {
        // Keep UDRE high for instant buffering, but defer TXC by a few cycles so Arduino's
        // HardwareSerial sequence (`*_udr = c; *_ucsra = (*_ucsra & 3) | (1 << TXC0);`)
        // only clears any stale TXC flag without hanging Serial.flush() forever.
        ucsra_ |= 0x20u;
        tx_cycles_left_ = 32u;
        if (tx_callback) {
            tx_callback(v);
        } else {
            // Strip terminal control/escape bytes in headless stdout mode
            int out_ch = ((v >= 0x20u && v <= 0x7Eu) || v == '\n' || v == '\r' || v == '\t')
                             ? static_cast<int>(v) : '?';
            putchar(out_ch);
            fflush(stdout);
        }
        if (on_irq_change_) on_irq_change_();
    } else if (port == cfg_.ucsra) {
        // TXC (bit 6) is W1C; U2X (bit 1) and MPCM (bit 0) are writable; UDRE/RXC read-only
        uint8_t prev_txc = ucsra_ & 0x40u;
        uint8_t ro = static_cast<uint8_t>((rx_queue_.empty() ? 0x00u : 0x80u) | 0x20u);
        ucsra_ = static_cast<uint8_t>(ro | ((v & 0x40u) ? 0x00u : prev_txc) | (v & 0x03u));
    } else if (port == cfg_.ucsrb) {
        ucsrb_ = v;
        if (on_irq_change_ && (v & 0xE0u)) on_irq_change_();
    } else if (port == cfg_.ucsrc) {
        ucsrc_ = v;
    } else if (port == cfg_.ubrrl) {
        ubrrl_ = v;
    } else if (port == cfg_.ubrrh) {
        ubrrh_ = v;
    }
}

void vusart::in(int port, uint16_t *val) {
    if (!val) return;
    if (port == cfg_.udr) {
        if (!rx_queue_.empty()) {
            *val = rx_queue_.front();
            rx_queue_.pop_front();
            if (rx_queue_.empty()) {
                ucsra_ &= static_cast<uint8_t>(~0x80u);
            }
        } else {
            *val = 0x00u;
        }
    } else if (port == cfg_.ucsra) {
        uint8_t rxc = rx_queue_.empty() ? 0x00u : 0x80u;
        *val = static_cast<uint8_t>((ucsra_ & 0x5Fu) | rxc | 0x20u);
    } else if (port == cfg_.ucsrb) {
        *val = ucsrb_;
    } else if (port == cfg_.ucsrc) {
        *val = ucsrc_;
    } else if (port == cfg_.ubrrl) {
        *val = ubrrl_;
    } else if (port == cfg_.ubrrh) {
        *val = ubrrh_;
    }
}

void vusart::load(int, uint16_t *) {}
void vusart::store(int, uint16_t) {}
void vusart::load_info(int, uint16_t **) {}
void vusart::store_info(int, uint16_t **) {}
