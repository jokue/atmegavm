#include "vtwi.h"

namespace {
constexpr uint8_t kTwInt = 0x80u;
constexpr uint8_t kTwEa  = 0x40u;
constexpr uint8_t kTwSta = 0x20u;
constexpr uint8_t kTwSto = 0x10u;
constexpr uint8_t kTwEn  = 0x04u;
constexpr uint8_t kTwIe  = 0x01u;
} // namespace

vtwi::vtwi(const Config &cfg, vbus *vbus, std::function<void()> on_irq_change)
    : comp(-1, vbus, 0x00, 0x00), cfg_(cfg), on_irq_change_(std::move(on_irq_change)) {
    out_fun = [this](int p, uint16_t v) { this->out(p, v); };
    in_fun  = [this](int p, uint16_t *v) { this->in(p, v); };
    register_ports({cfg_.twbr, cfg_.twsr, cfg_.twar, cfg_.twdr, cfg_.twcr, cfg_.twamr});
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
}

void vtwi::attach_device(I2cDevice *dev) {
    if (!dev) return;
    for (I2cDevice *d : devices_) {
        if (d == dev) return;
    }
    devices_.push_back(dev);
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
        if (active_dev_) {
            active_dev_->i2c_stop();
            active_dev_ = nullptr;
        }
        status_ = bus_busy_ ? 0x10u : 0x08u; // REPEATED START vs START
        bus_busy_ = true;
        expect_sla_ = true;
        is_read_ = false;
        twcr_ |= kTwInt;
    } else if (bus_busy_) {
        if (expect_sla_) {
            uint8_t addr = static_cast<uint8_t>(twdr_ >> 1u);
            is_read_ = (twdr_ & 0x01u) != 0u;
            expect_sla_ = false;
            active_dev_ = nullptr;
            bool ack = false;
            for (I2cDevice *d : devices_) {
                if (d->address_7bit() == addr) {
                    active_dev_ = d;
                    ack = d->i2c_begin(is_read_);
                    break;
                }
            }
            if (is_read_) {
                status_ = ack ? 0x40u : 0x48u;
            } else {
                status_ = ack ? 0x18u : 0x20u;
            }
            twcr_ |= kTwInt;
        } else if (!is_read_) {
            bool ack = active_dev_ ? active_dev_->i2c_write(twdr_) : false;
            status_ = ack ? 0x28u : 0x30u;
            twcr_ |= kTwInt;
        } else {
            bool ack = (twcr_ & kTwEa) != 0u;
            twdr_ = active_dev_ ? active_dev_->i2c_read(ack) : 0xFFu;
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
