#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "comp.h"

class I2cDevice {
public:
    virtual ~I2cDevice() = default;
    virtual uint8_t address_7bit() const = 0;
    virtual bool i2c_begin(bool is_read) = 0;
    virtual bool i2c_write(uint8_t byte) = 0;
    virtual uint8_t i2c_read(bool ack) = 0;
    virtual void i2c_stop() = 0;
};

// AVR TWI0 (I2C) master controller (TWBR0, TWSR0, TWAR0, TWDR0, TWCR0, TWAMR0).
class vtwi : public comp {
public:
    struct Config {
        int twbr = -1;  // ATmega328PB: 0x98 (data 0xB8)
        int twsr = -1;  // 0x99 (data 0xB9)
        int twar = -1;  // 0x9A (data 0xBA)
        int twdr = -1;  // 0x9B (data 0xBB)
        int twcr = -1;  // 0x9C (data 0xBC)
        int twamr = -1; // 0x9D (data 0xBD)
        int vec_twi = 24;
    };

    vtwi(const Config &cfg, vbus *vbus, std::function<void()> on_irq_change = nullptr);

    void reset();
    void attach_device(I2cDevice *dev);
    void detach_device(I2cDevice *dev);
    void clear_devices();
    void set_trace_callback(std::function<void(const std::string &)> cb);

    int pending_vector() const;
    void acknowledge_vector(int vec);

    void out(int port, uint16_t val) override;
    void in(int port, uint16_t *val) override;
    void load(int addr, uint16_t *val) override;
    void store(int addr, uint16_t val) override;
    void load_info(int addr, uint16_t **memp) override;
    void store_info(int addr, uint16_t **memp) override;

private:
    Config cfg_;
    std::function<void()> on_irq_change_;
    std::vector<I2cDevice *> devices_;
    I2cDevice *active_dev_ = nullptr;

    uint8_t twbr_ = 0;
    uint8_t twsr_ps_ = 0;
    uint8_t status_ = 0xF8u;
    uint8_t twar_ = 0xFEu;
    uint8_t twdr_ = 0xFFu;
    uint8_t twcr_ = 0;
    uint8_t twamr_ = 0;

    bool bus_busy_ = false;
    bool expect_sla_ = false;
    bool is_read_ = false;

    std::function<void(const std::string &)> trace_cb_;
    std::string trace_line_;
    size_t trace_bytes_ = 0;

    void trace_append(const char *s);
    void trace_hex(uint8_t v, const char *suffix = "");
    void trace_flush();
};
