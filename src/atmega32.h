#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "soc.h"
#include "signal_bus.h"
#include "comp.h"
#include "vbus.h"
#include "vflash.h"
#include "vcpu.h"
#include "vjit.h"
#include "vsram.h"
#include "vusart.h"
#include "vadc.h"
#include "portx.h"
#include "vtimer.h"
#include "vextint.h"
#include "vspi.h"
#include "vtwi.h"
#include "veeprom.h"
#include "ssd1306.h"
#include "vcd_writer.h"
#include "firmware_loader.h"

class atmega32 : public soc {
public:
    explicit atmega32(McuModel model = McuModel::ATmega32);
    ~atmega32() override;

    atmega32(const atmega32 &) = delete;
    atmega32 &operator=(const atmega32 &) = delete;
    atmega32(atmega32 &&) = delete;
    atmega32 &operator=(atmega32 &&) = delete;

    void connect_pins(const atmegavm::Atmega32Pins &pins);
    void disconnect_pins();

    void init();
    void set_model(McuModel model);
    McuModel model() const { return model_; }
    bool is_328pb() const { return model_ == McuModel::ATmega328PB; }
    uint32_t default_clock_hz() const { return is_328pb() ? 16000000u : 1000000u; }

    void reset();

    void flash(const char *path) override;
    bool load_firmware(const char *path, std::string *err_out = nullptr, bool auto_switch_mcu = true);
    void flash_bytes(const uint8_t *data, size_t size);

    void step() override;
    uint64_t step_jit(int32_t budget);

    // Cycle-exact execution (runs until `cycles` AVR clock cycles elapse; returns instructions executed).
    uint64_t run_cycles(uint64_t cycles, bool use_jit);

    void set_tx_callback(std::function<void(uint8_t)> cb);
    void set_adc_noise_lsb(uint8_t lsb);
    uint8_t adc_noise_lsb() const { return adc_noise_lsb_; }

    bool start_vcd(const std::string &path, uint32_t clock_hz = 0);
    void stop_vcd();
    bool is_vcd_recording() const { return vcd_.is_open(); }

    // Cycle-weighted PWM duty cycle integration for LEDs (ports 0..4 = A..E, bits 0..7)
    // and SPiCboard v3 74HC595 multiplexed 2x 7-segment display (digit 0=DIG1, 1=DIG2, seg 0..6=A..G).
    void begin_duty_window();
    float port_pin_duty(int port_index, int bit) const;
    float port_pin_low_duty(int port_index, int bit) const;
    float v3_seg7_duty(int digit, int seg) const;
    void snapshot_duty_window();

    uint64_t irq_count() const { return irq_count_; }
    uint64_t total_cycles() const { return mvcpu ? mvcpu->total_cycles() : 0; }
    bool is_sleeping() const { return mvcpu ? mvcpu->is_sleeping() : false; }

    vcpu *cpu() { return mvcpu; }
    vjit *jit() { return mvjit; }
    vusart *usart() { return mvusart; }
    portx *port_a() { return mporta; }
    portx *port_b() { return mportb; }
    portx *port_c() { return mportc; }
    portx *port_d() { return mportd; }
    portx *port_e() { return mporte; }
    vadc *adc() { return mvadc; }
    vsram *sram() { return mvsram; }
    vflash *rom() { return mvflash; }
    vextint *extint() { return mextint; }
    vspi *spi() { return mvspi; }
    vtwi *twi() { return mvtwi; }
    veeprom *eeprom() { return mveeprom; }
    void attach_i2c_device(I2cDevice *dev);
    void detach_i2c_device(I2cDevice *dev);
    void set_i2c_trace_callback(std::function<void(const std::string &)> cb);
    ShiftReg595 &shift595() { return mshift595_; }
    const ShiftReg595 &shift595() const { return mshift595_; }
    Ssd1306Display &oled() { return moled_; }
    const Ssd1306Display &oled() const { return moled_; }

private:
    void teardown();
    void bind_connected_pins();
    void setup_port_callbacks();
    void advance_timers(uint64_t cycles);
    void sync_timer_outputs();
    bool has_running_timers() const;
    uint64_t cycles_until_next_timer_irq() const;
    bool dispatch_pending_interrupt();
    void update_port_accum(int port_index, uint8_t hi_mask, uint8_t lo_mask);
    void update_shift_accum();
    void reset_duty_accum();

    McuModel model_ = McuModel::ATmega32;
    atmegavm::Atmega32Pins pins_{};
    bool pins_connected_ = false;
    bool initialized_ = false;
    std::function<void(uint8_t)> tx_callback_;
    std::function<void(const std::string &)> i2c_trace_cb_;
    uint8_t adc_noise_lsb_ = 0;

    vbus *mvbus = nullptr;
    vcpu *mvcpu = nullptr;
    vjit *mvjit = nullptr;
    vflash *mvflash = nullptr;
    vsram *mvsram = nullptr;
    vusart *mvusart = nullptr;

    portx *mporta = nullptr;
    portx *mportb = nullptr;
    portx *mportc = nullptr;
    portx *mportd = nullptr;
    portx *mporte = nullptr;

    vadc *mvadc = nullptr;
    vextint *mextint = nullptr;
    vspi *mvspi = nullptr;
    vtwi *mvtwi = nullptr;
    veeprom *mveeprom = nullptr;
    std::vector<std::unique_ptr<vtimer>> mtimers_;

    ShiftReg595 mshift595_{};
    Ssd1306Display moled_{0x3Cu};
    VcdWriter vcd_{};

    uint64_t irq_count_ = 0;
    uint64_t duty_window_start_ = 0;
    uint64_t port_accum_cycle_[5]{};
    uint8_t  port_accum_hi_[5]{};
    uint8_t  port_accum_lo_[5]{};
    uint64_t port_high_cycles_[5][8]{};
    uint64_t port_low_cycles_[5][8]{};
    float    port_duty_hi_snap_[5][8]{};
    float    port_duty_lo_snap_[5][8]{};

    uint64_t shift_accum_cycle_ = 0;
    uint64_t v3_seg7_lit_cycles_[2][7]{};
    float    v3_seg7_duty_snap_[2][7]{};

    bool in_reset = false;
};
