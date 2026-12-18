#include "vtwi.h"

#include <cstdio>

namespace {
constexpr uint8_t kTwInt = 0x80u;
constexpr uint8_t kTwEa  = 0x40u;
constexpr uint8_t kTwSta = 0x20u;
constexpr uint8_t kTwSto = 0x10u;
constexpr uint8_t kTwEn  = 0x04u;
constexpr uint8_t kTwIe  = 0x01u;
constexpr size_t kMaxTraceBytesPerTxn = 48u;
} // namespace

vtwi::vtwi(const Config &cfg, vbus *vbus, std::function<void()> on_irq_change)
    : comp(-1, vbus, 0x00, 0x00), cfg_(cfg), on_irq_change_(std::move(on_irq_change)) {
    out_fun = [this](int p, uint16_t v) { this->out(p, v); };
    in_fun  = [this](int p, uint16_t *v) { this->in(p, v); };
    register_ports({cfg_.twbr, cfg_.twsr, cfg_.twar, cfg_.twdr, cfg_.twcr, cfg_.twamr});
}

void vtwi::set_trace_callback(std::function<void(const std::string &)> cb) {
    trace_cb_ = std::move(cb);
    trace_line_.clear();
    trace_bytes_ = 0;
}

void vtwi::trace_append(const char *s) {
    if (!trace_cb_ || !s || trace_line_.size() >= 256u) return;
    if (!trace_line_.empty() && trace_line_.back() != ' ') trace_line_.push_back(' ');
    trace_line_ += s;
}

void vtwi::trace_hex(uint8_t v, const char *suffix) {
    if (!trace_cb_) return;
    char buf[16];
    snprintf(buf, sizeof(buf), "%02X%s", static_cast<unsigned>(v), suffix ? suffix : "");
    trace_append(buf);
}

void vtwi::trace_flush() {
    if (trace_cb_ && !trace_line_.empty()) {
        trace_cb_(trace_line_);
    }
    trace_line_.clear();
    trace_bytes_ = 0;
}

void vtwi::reset() {
    if (active_dev_) {
        active_dev_->i2c_stop();
        active_dev_ = nullptr;
    }
    twbr_ = 0;
    twsr_ps_ = 0;
    status_ = 0xF8u;
    twar_ = 0xFEu;
    twdr_ = 0xFFu;
    twcr_ = 0;
    twamr_ = 0;
    bus_busy_ = false;
    expect_sla_ = false;
    is_read_ = false;
    trace_line_.clear();
    trace_bytes_ = 0;
}

void vtwi::attach_device(I2cDevice *dev) {
    if (!dev) return;
    for (I2cDevice *d : devices_) {
        if (d == dev) return;
    }
    devices_.push_back(dev);
}

void vtwi::detach_device(I2cDevice *dev) {
    if (!dev) return;
    if (active_dev_ == dev) {
        active_dev_->i2c_stop();
        active_dev_ = nullptr;
    }
    for (auto it = devices_.begin(); it != devices_.end(); ) {
        if (*it == dev) it = devices_.erase(it);
        else ++it;
    }
}

void vtwi::clear_devices() {
    if (active_dev_) {
        active_dev_->i2c_stop();
        active_dev_ = nullptr;
    }
    devices_.clear();
}

int vtwi::pending_vector() const {
    if (cfg_.vec_twi >= 0 && (twcr_ & kTwEn) && (twcr_ & kTwIe) && (twcr_ & kTwInt)) {
        return cfg_.vec_twi;
    }
    return -1;
}

void vtwi::acknowledge_vector(int vec) {
    // On AVR TWI, TWINT is NOT cleared automatically by hardware when the ISR executes;
    // software clears it by writing 1 to TWINT. Keep status/TWINT intact.
    (void) vec;
}

void vtwi::out(int port, uint16_t val) {
    uint8_t v = static_cast<uint8_t>(val & 0xFFu);
    if (port == cfg_.twbr) { twbr_ = v; return; }
    if (port == cfg_.twsr) { twsr_ps_ = v & 0x03u; return; }
    if (port == cfg_.twar) { twar_ = v; return; }
    if (port == cfg_.twamr) { twamr_ = v & 0xFEu; return; }
    if (port == cfg_.twdr) { twdr_ = v; return; }
    if (port != cfg_.twcr) return;

    bool write_twint = (v & kTwInt) != 0u;
    twcr_ = static_cast<uint8_t>((v & static_cast<uint8_t>(~kTwInt)) | (write_twint ? 0u : (twcr_ & kTwInt)));
    if (!(twcr_ & kTwEn) || !write_twint) {
        return;
    }

    if (v & kTwSto) {
        if (active_dev_) {
            active_dev_->i2c_stop();
            active_dev_ = nullptr;
        }
        if (bus_busy_) {
            trace_append("P");
            trace_flush();
        }
        bus_busy_ = false;
        expect_sla_ = false;
        is_read_ = false;
        status_ = 0xF8u;
        twcr_ &= static_cast<uint8_t>(~(kTwSto | kTwInt));
        if (!(v & kTwSta)) {
            return;
        }
    }

    if (v & kTwSta) {
        // On REPEATED START (bus_busy_ == true), do NOT call i2c_stop() on the current
        // device yet so sensors/EEPROMs keep their register pointer across SLA+W -> Sr -> SLA+R.
        // If SLA addresses a different device (or NACKs), the previous device is stopped then.
        const bool repeated = bus_busy_;
        status_ = repeated ? 0x10u : 0x08u; // REPEATED START vs START
        trace_append(repeated ? "Sr" : "S");
        if (!repeated) trace_bytes_ = 0;
        bus_busy_ = true;
        expect_sla_ = true;
        is_read_ = false;
        twcr_ |= kTwInt;
    } else if (bus_busy_) {
        if (expect_sla_) {
            uint8_t addr = static_cast<uint8_t>(twdr_ >> 1u);
            is_read_ = (twdr_ & 0x01u) != 0u;
            expect_sla_ = false;
            I2cDevice *prev_dev = active_dev_;
            I2cDevice *next_dev = nullptr;
            for (I2cDevice *d : devices_) {
                if (d->address_7bit() == addr) {
                    next_dev = d;
                    break;
                }
            }
            if (prev_dev && prev_dev != next_dev) {
                prev_dev->i2c_stop();
            }
            active_dev_ = next_dev;
            bool ack = active_dev_ ? active_dev_->i2c_begin(is_read_) : false;
            if (!ack) active_dev_ = nullptr;
            trace_hex(addr, is_read_ ? (ack ? "+R" : "+R!") : (ack ? "+W" : "+W!"));
            if (is_read_) {
                status_ = ack ? 0x40u : 0x48u;
            } else {
                status_ = ack ? 0x18u : 0x20u;
            }
            twcr_ |= kTwInt;
        } else if (!is_read_) {
            bool ack = active_dev_ ? active_dev_->i2c_write(twdr_) : false;
            if (trace_cb_) {
                if (trace_bytes_ < kMaxTraceBytesPerTxn) {
                    trace_hex(twdr_, ack ? "" : "!");
                } else if (trace_bytes_ == kMaxTraceBytesPerTxn) {
                    trace_append("...");
                }
                ++trace_bytes_;
            }
            status_ = ack ? 0x28u : 0x30u;
            twcr_ |= kTwInt;
        } else {
            bool ack = (twcr_ & kTwEa) != 0u;
            twdr_ = active_dev_ ? active_dev_->i2c_read(ack) : 0xFFu;
            if (trace_cb_) {
                if (trace_bytes_ < kMaxTraceBytesPerTxn) {
                    trace_hex(twdr_, ack ? "" : "!");
                } else if (trace_bytes_ == kMaxTraceBytesPerTxn) {
                    trace_append("...");
                }
                ++trace_bytes_;
            }
            status_ = ack ? 0x50u : 0x58u;
            twcr_ |= kTwInt;
        }
    }

    if ((twcr_ & kTwIe) && (twcr_ & kTwInt) && on_irq_change_) {
        on_irq_change_();
    }
}

void vtwi::in(int port, uint16_t *val) {
    if (!val) return;
    if (port == cfg_.twbr) *val = twbr_;
    else if (port == cfg_.twsr) *val = static_cast<uint8_t>((status_ & 0xF8u) | (twsr_ps_ & 0x03u));
    else if (port == cfg_.twar) *val = twar_;
    else if (port == cfg_.twdr) *val = twdr_;
    else if (port == cfg_.twcr) *val = twcr_;
    else if (port == cfg_.twamr) *val = twamr_;
}

void vtwi::load(int, uint16_t *) {}
void vtwi::store(int, uint16_t) {}
void vtwi::load_info(int, uint16_t **) {}
void vtwi::store_info(int, uint16_t **) {}
