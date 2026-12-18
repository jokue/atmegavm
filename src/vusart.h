#pragma once

#include <deque>
#include <functional>
#include "comp.h"

class vusart : public comp {

public:
    struct Config {
        int ucsra = -1;
        int ucsrb = -1;
        int ucsrc = -1;
        int ubrrl = -1;
        int ubrrh = -1;
        int udr = 0x0C;
        int vec_rxc = -1;
        int vec_udre = -1;
        int vec_txc = -1;
    };

    vusart(int port, vbus *vbus);
    vusart(const Config &cfg, vbus *vbus, std::function<void()> on_irq_change = nullptr);

    void reset();
    void set_tx_callback(std::function<void(uint8_t)> cb);
    void push_rx_byte(uint8_t byte);
    void advance(uint64_t cycles);
    bool has_pending_tx() const { return tx_cycles_left_ != 0u; }

    int pending_vector() const;
    void acknowledge_vector(int vec);

    void in(int port, uint16_t *val) override;
    void out(int port, uint16_t val) override;

    void load(int addr, uint16_t *val) override;
    void store(int addr, uint16_t val) override;

    void load_info(int addr, uint16_t **memp) override;
    void store_info(int addr, uint16_t **memp) override;

private:
    Config cfg_{};
    std::function<void()> on_irq_change_;
    std::function<void(uint8_t)> tx_callback;
    std::deque<uint8_t> rx_queue_;
    uint8_t ucsra_ = 0x20u; // UDRE (bit 5) ready
    uint8_t ucsrb_ = 0x00u;
    uint8_t ucsrc_ = 0x06u; // 8N1
    uint8_t ubrrl_ = 0x00u;
    uint8_t ubrrh_ = 0x00u;
    uint32_t tx_cycles_left_ = 0u;
};
