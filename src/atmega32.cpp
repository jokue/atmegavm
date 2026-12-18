#include "atmega32.h"

#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <limits>
#include <vector>

atmega32::atmega32(McuModel model) : model_(model) {}

atmega32::~atmega32() {
    vcd_.close();
    disconnect_pins();
    teardown();
}

void atmega32::teardown() {
    // Do not early-return on !initialized_: if an allocation throws partway through init(),
    // teardown() must still free every already-allocated member (delete nullptr is a no-op).
    delete mvjit;   mvjit = nullptr;
    delete mvcpu;   mvcpu = nullptr;
    delete mveeprom; mveeprom = nullptr;
    delete mvtwi;    mvtwi = nullptr;
    delete mvspi;    mvspi = nullptr;
    mtimers_.clear();
    delete mextint; mextint = nullptr;
    delete mvadc;   mvadc = nullptr;
    delete mporte;  mporte = nullptr;
    delete mportd;  mportd = nullptr;
    delete mportc;  mportc = nullptr;
    delete mportb;  mportb = nullptr;
    delete mporta;  mporta = nullptr;
    delete mvusart; mvusart = nullptr;
    delete mvsram;  mvsram = nullptr;
    delete mvflash; mvflash = nullptr;
    delete mvbus;   mvbus = nullptr;
    initialized_ = false;
}

void atmega32::connect_pins(const atmegavm::Atmega32Pins &pins) {
    disconnect_pins();
    pins_ = pins;
    pins_connected_ = true;
    if (initialized_) {
        bind_connected_pins();
    }
}

void atmega32::disconnect_pins() {
    if (!pins_connected_) {
        return;
    }
    for (int i = 0; i < 8; ++i) {
        if (pins_.port_a[i]) pins_.port_a[i]->disconnect(this);
        if (pins_.port_b[i]) pins_.port_b[i]->disconnect(this);
        if (pins_.port_c[i]) pins_.port_c[i]->disconnect(this);
        if (pins_.port_d[i]) pins_.port_d[i]->disconnect(this);
        if (pins_.port_e[i]) pins_.port_e[i]->disconnect(this);
    }
    if (pins_.nreset) pins_.nreset->disconnect(this);
    if (pins_.vcc)    pins_.vcc->disconnect(this);
    if (pins_.avcc)   pins_.avcc->disconnect(this);
    if (pins_.gnd)    pins_.gnd->disconnect(this);
    if (mporta) mporta->bind_pins(this, nullptr);
    if (mportb) mportb->bind_pins(this, nullptr);
    if (mportc) mportc->bind_pins(this, nullptr);
    if (mportd) mportd->bind_pins(this, nullptr);
    if (mporte) mporte->bind_pins(this, nullptr);
    pins_ = atmegavm::Atmega32Pins{};
    pins_connected_ = false;
}

void atmega32::bind_connected_pins() {
    if (!pins_connected_) {
        return;
    }
    if (mporta) mporta->bind_pins(this, pins_.port_a);
    if (mportb) mportb->bind_pins(this, pins_.port_b);
    if (mportc) mportc->bind_pins(this, pins_.port_c);
    if (mportd) mportd->bind_pins(this, pins_.port_d);
    if (mporte) mporte->bind_pins(this, pins_.port_e);
    if (mvadc)  mvadc->bind_pins(this, is_328pb() ? pins_.port_c : pins_.port_a);

    if (pins_.nreset) {
        pins_.nreset->add_listener(this, [this](atmegavm::PinLevel lvl) {
            // Active-low reset: logic low asserts reset, logic high releases it
            if (!lvl.is_logic_high()) {
                in_reset = true;
                reset();
            } else {
                in_reset = false;
            }
        });
    }
}

void atmega32::setup_port_callbacks() {
    auto hook = [this](portx *p, int idx) {
        if (!p) return;
        p->set_on_pin_change([this, p, idx](uint8_t old_v, uint8_t new_v) {
            uint64_t cyc = total_cycles();
            update_port_accum(idx, p->driven_high_mask(), p->driven_low_mask());
            if (vcd_.is_open() && old_v != new_v) {
                vcd_.record_port(cyc, idx, new_v);
            }
            if (idx == 3 && mextint) { // PORTD: INT0=PD2, INT1=PD3, PCINT2
                mextint->on_int0_pin((old_v & 0x04u) != 0u, (new_v & 0x04u) != 0u);
                mextint->on_int1_pin((old_v & 0x08u) != 0u, (new_v & 0x08u) != 0u);
                if (is_328pb()) mextint->on_pcint_port(2, old_v, new_v);
            } else if (is_328pb() && mextint) {
                if (idx == 1) mextint->on_pcint_port(0, old_v, new_v);      // PORTB -> PCINT0
                else if (idx == 2) mextint->on_pcint_port(1, old_v, new_v); // PORTC -> PCINT1
                else if (idx == 4) mextint->on_pcint_port(3, old_v, new_v); // PORTE -> PCINT3
            }
            if (is_328pb() && idx == 1) {
                // SPiCboard v3 74HC595: PB2 = RCK & /OE, PB3 = MOSI (SER), PB5 = SCK
                update_shift_accum();
                if (!mvspi || !mvspi->is_enabled()) {
                    mshift595_.on_clock_edge((new_v & 0x20u) != 0u, (new_v & 0x08u) != 0u);
                }
                uint8_t ddrb = mportb ? mportb->ddr_value() : 0u;
                bool pb2 = (ddrb & 0x04u) ? ((new_v & 0x04u) != 0u) : true; // external pull-up keeps /OE HIGH when Hi-Z
                mshift595_.on_latch_oe(pb2, pb2);
                if (vcd_.is_open()) {
                    vcd_.record_shift(cyc, mshift595_.outputs_enabled() ? mshift595_.latched_value() : 0xFFu);
                }
            }
        });
    };
    hook(mporta, 0);
    hook(mportb, 1);
    hook(mportc, 2);
    hook(mportd, 3);
    hook(mporte, 4);
}

void atmega32::set_model(McuModel model) {
    if (model == model_ && initialized_) {
        return;
    }
    atmegavm::Atmega32Pins saved_pins = pins_;
    bool was_connected = pins_connected_;
    if (was_connected) {
        disconnect_pins();
    }
    teardown();
    model_ = model;
    init();
    if (was_connected) {
        connect_pins(saved_pins);
    }
}

void atmega32::init() {
    if (initialized_) {
        return;
    }
    auto irq_notify = [this]() {
        if (mvcpu) mvcpu->request_jit_break();
    };
    auto timer_notify = [this]() {
        sync_timer_outputs();
        if (mvcpu) mvcpu->request_jit_break();
    };

    mvbus   = new vbus();
    mvflash = new vflash(-1, mvbus, 0x0000, 0x3FFF);

    if (!is_328pb()) {
        mvsram = new vsram(-1, mvbus, 0x4000, 0x485F);

        vusart::Config ucfg{};
        ucfg.ucsra = 0x0B;
        ucfg.ucsrb = 0x0A;
        ucfg.ucsrc = -1;
        ucfg.ubrrl = 0x09;
        ucfg.ubrrh = -1;
        ucfg.udr = UDR;
        ucfg.vec_rxc = 13;
        ucfg.vec_udre = 14;
        ucfg.vec_txc = 15;
        mvusart = new vusart(ucfg, mvbus, irq_notify);

        int ports_a[] = {portx::PORTA, portx::DDRA, portx::PINA};
        int ports_b[] = {portx::PORTB, portx::DDRB, portx::PINB};
        int ports_c[] = {portx::PORTC, portx::DDRC, portx::PINC};
        int ports_d[] = {portx::PORTD, portx::DDRD, portx::PIND};
        mporta = new portx(ports_a, mvbus);
        mportb = new portx(ports_b, mvbus);
        mportc = new portx(ports_c, mvbus);
        mportd = new portx(ports_d, mvbus);

        vadc::Config acfg{};
        acfg.adcl = vadc::ADCL;
        acfg.adch = vadc::ADCH;
        acfg.adcsra = vadc::ADCSRA;
        acfg.admux = vadc::ADMUX;
        acfg.is_328pb = false;
        acfg.vec_adc = 16;
        mvadc = new vadc(acfg, mvbus, irq_notify);

        vtimer::Config t0{};
        t0.is_16bit = false;
        t0.is_legacy_m32_8bit = true;
        t0.tccra = 0x33; // TCCR0
        t0.tcnt_l = 0x32; // TCNT0
        t0.ocra_l = 0x3C; // OCR0
        t0.timsk = 0x39; // TIMSK
        t0.tifr = 0x38;  // TIFR
        t0.toie_bit = 0; t0.ociea_bit = 1;
        t0.tov_bit = 0;  t0.ocfa_bit = 1;
        t0.vec_compa = 10;
        t0.vec_ovf = 11;
        t0.oc_a_port = 1; t0.oc_a_bit = 3; // OC0 = PB3
        mtimers_.push_back(std::make_unique<vtimer>(t0, mvbus, timer_notify));

        vextint::Config ecfg{};
        ecfg.is_328pb = false;
        ecfg.eicra = 0x35; // MCUCR
        ecfg.eimsk = 0x3B; // GICR
        ecfg.eifr = 0x3A;  // GIFR
        ecfg.int0_bit = 6;
        ecfg.int1_bit = 7;
        ecfg.vec_int0 = 1;
        ecfg.vec_int1 = 2;
        mextint = new vextint(ecfg, mvbus, irq_notify);

        // Internal EEPROM (1024 B, I/O 0x1C..0x1F)
        veeprom::Config eecfg{};
        eecfg.eecr = 0x1C; eecfg.eedr = 0x1D; eecfg.eearl = 0x1E; eecfg.eearh = 0x1F;
        eecfg.size = 1024u;
        mveeprom = new veeprom(eecfg, mvbus);

        // TWI (I/O 0x00..0x03, TWCR=0x36, vector 19)
        vtwi::Config wcfg{};
        wcfg.twbr = 0x00; wcfg.twsr = 0x01; wcfg.twar = 0x02;
        wcfg.twdr = 0x03; wcfg.twcr = 0x36; wcfg.twamr = -1;
        wcfg.vec_twi = 19;
        mvtwi = new vtwi(wcfg, mvbus, irq_notify);
        mvtwi->attach_device(&moled_);
    } else {
        mvsram = new vsram(-1, mvbus, 0x4000, 0x48FF);

        // USART0: data 0xC0..0xC6 (I/O offsets 0xA0..0xA6)
        vusart::Config ucfg{};
        ucfg.ucsra = 0xA0;
        ucfg.ucsrb = 0xA1;
        ucfg.ucsrc = 0xA2;
        ucfg.ubrrl = 0xA4;
        ucfg.ubrrh = 0xA5;
        ucfg.udr = 0xA6;
        ucfg.vec_rxc = 18;
        ucfg.vec_udre = 19;
        ucfg.vec_txc = 20;
        mvusart = new vusart(ucfg, mvbus, irq_notify);

        int ports_b[] = {portx::PORTB_328, portx::DDRB_328, portx::PINB_328};
        int ports_c[] = {portx::PORTC_328, portx::DDRC_328, portx::PINC_328};
        int ports_d[] = {portx::PORTD_328, portx::DDRD_328, portx::PIND_328};
        int ports_e[] = {portx::PORTE_328, portx::DDRE_328, portx::PINE_328};
        mportb = new portx(ports_b, mvbus); mportb->set_pin_write_toggles(true);
        mportc = new portx(ports_c, mvbus); mportc->set_pin_write_toggles(true);
        mportd = new portx(ports_d, mvbus); mportd->set_pin_write_toggles(true);
        mporte = new portx(ports_e, mvbus); mporte->set_pin_write_toggles(true);

        // ADC: data 0x78..0x7C (I/O offsets 0x58..0x5C)
        vadc::Config acfg{};
        acfg.adcl = 0x58;
        acfg.adch = 0x59;
        acfg.adcsra = 0x5A;
        acfg.adcsrb = 0x5B;
        acfg.admux = 0x5C;
        acfg.is_328pb = true;
        acfg.vec_adc = 21;
        mvadc = new vadc(acfg, mvbus, irq_notify);

        // Timer0 (8-bit, data 0x44..0x48, TIMSK0=0x6E, TIFR0=0x35)
        vtimer::Config t0{};
        t0.is_16bit = false;
        t0.tccra = 0x24; t0.tccrb = 0x25; t0.tcnt_l = 0x26; t0.ocra_l = 0x27; t0.ocrb_l = 0x28;
        t0.timsk = 0x4E; t0.tifr = 0x15;
        t0.vec_compa = 14; t0.vec_compb = 15; t0.vec_ovf = 16;
        t0.oc_a_port = 3; t0.oc_a_bit = 6; // OC0A = PD6 (Arduino D6~)
        t0.oc_b_port = 3; t0.oc_b_bit = 5; // OC0B = PD5 (Arduino D5~)
        mtimers_.push_back(std::make_unique<vtimer>(t0, mvbus, timer_notify));

        // Timer2 (8-bit async prescalers, data 0xB0..0xB4, TIMSK2=0x70, TIFR2=0x37)
        vtimer::Config t2{};
        t2.is_16bit = false;
        t2.tccra = 0x90; t2.tccrb = 0x91; t2.tcnt_l = 0x92; t2.ocra_l = 0x93; t2.ocrb_l = 0x94;
        t2.timsk = 0x50; t2.tifr = 0x17;
        t2.prescalers = {0, 1, 8, 32, 64, 128, 256, 1024};
        t2.vec_compa = 7; t2.vec_compb = 8; t2.vec_ovf = 9;
        t2.oc_a_port = 1; t2.oc_a_bit = 3; // OC2A = PB3 (Arduino D11~)
        t2.oc_b_port = 3; t2.oc_b_bit = 3; // OC2B = PD3 (Arduino D3~)
        mtimers_.push_back(std::make_unique<vtimer>(t2, mvbus, timer_notify));

        // Helper for 16-bit timers 1, 3, 4
        auto make_t16 = [&](int base_data, int timsk_data, int tifr_data, int vca, int vcb, int vovf,
                            int oca_p = -1, int oca_b = -1, int ocb_p = -1, int ocb_b = -1) {
            vtimer::Config tc{};
            int b = base_data - 0x20;
            tc.is_16bit = true;
            tc.tccra = b + 0; tc.tccrb = b + 1;
            tc.tcnt_l = b + 4; tc.tcnt_h = b + 5;
            tc.icr_l = b + 6; tc.icr_h = b + 7;
            tc.ocra_l = b + 8; tc.ocra_h = b + 9;
            tc.ocrb_l = b + 10; tc.ocrb_h = b + 11;
            tc.timsk = timsk_data - 0x20;
            tc.tifr = tifr_data - 0x20;
            tc.vec_compa = vca; tc.vec_compb = vcb; tc.vec_ovf = vovf;
            tc.oc_a_port = oca_p; tc.oc_a_bit = oca_b;
            tc.oc_b_port = ocb_p; tc.oc_b_bit = ocb_b;
            mtimers_.push_back(std::make_unique<vtimer>(tc, mvbus, timer_notify));
        };
        make_t16(0x80, 0x6F, 0x36, 11, 12, 13, 1, 1, 1, 2); // Timer1: OC1A=PB1 (D9~), OC1B=PB2 (D10~)
        make_t16(0x90, 0x71, 0x38, 33, 34, 35); // Timer3
        make_t16(0xA0, 0x72, 0x39, 42, 43, 44); // Timer4

        // External & Pin-Change interrupts + SMCR/MCUSR
        vextint::Config ecfg{};
        ecfg.is_328pb = true;
        ecfg.eicra = 0x49; // 0x69
        ecfg.eimsk = 0x1D; // 0x3D
        ecfg.eifr  = 0x1C; // 0x3C
        ecfg.pcicr = 0x48; // 0x68
        ecfg.pcifr = 0x1B; // 0x3B
        ecfg.pcmsk[0] = 0x4B; // 0x6B
        ecfg.pcmsk[1] = 0x4C; // 0x6C
        ecfg.pcmsk[2] = 0x4D; // 0x6D
        ecfg.pcmsk[3] = 0x53; // 0x73
        ecfg.smcr = 0x33;     // 0x53
        ecfg.mcusr = 0x34;    // 0x54
        ecfg.int0_bit = 0;
        ecfg.int1_bit = 1;
        ecfg.vec_int0 = 1;
        ecfg.vec_int1 = 2;
        ecfg.vec_pcint[0] = 3;
        ecfg.vec_pcint[1] = 4;
        ecfg.vec_pcint[2] = 5;
        ecfg.vec_pcint[3] = 27;
        mextint = new vextint(ecfg, mvbus, irq_notify);

        // SPI0 (data 0x4C..0x4E) wired to 74HC595 shift register
        vspi::Config scfg{};
        scfg.spcr = 0x2C; scfg.spsr = 0x2D; scfg.spdr = 0x2E; scfg.vec_stc = 17;
        mvspi = new vspi(scfg, mvbus, irq_notify);
        mvspi->set_transfer_callback([this](uint8_t tx) -> uint8_t {
            mshift595_.shift_byte(tx);
            return 0xFFu;
        });

        // TWI0 (data 0xB8..0xBD) wired to SSD1306 128x64 OLED (0x3C)
        vtwi::Config wcfg{};
        wcfg.twbr = 0x98; wcfg.twsr = 0x99; wcfg.twar = 0x9A;
        wcfg.twdr = 0x9B; wcfg.twcr = 0x9C; wcfg.twamr = 0x9D;
        wcfg.vec_twi = 24;
        mvtwi = new vtwi(wcfg, mvbus, irq_notify);
        mvtwi->attach_device(&moled_);

        // Internal EEPROM (1024 B, I/O 0x1F..0x22)
        veeprom::Config eecfg{};
        eecfg.eecr = 0x1F; eecfg.eedr = 0x20; eecfg.eearl = 0x21; eecfg.eearh = 0x22;
        eecfg.size = 1024u;
        mveeprom = new veeprom(eecfg, mvbus);
    }

    mvadc->set_noise_lsb(adc_noise_lsb_);
    if (tx_callback_) {
        mvusart->set_tx_callback(tx_callback_);
    }
    if (mvtwi && i2c_trace_cb_) {
        mvtwi->set_trace_callback(i2c_trace_cb_);
    }

    mvcpu = new vcpu(mvbus);
    if (is_328pb()) {
        mvcpu->set_memory_map(0x0100u, 0x0900u, 0x08FFu);
    } else {
        mvcpu->set_memory_map(0x0060u, 0x0860u, 0x0000u);
    }
    mvcpu->set_sleep_enable_callback([this]() -> bool {
        return mextint ? mextint->sleep_enabled() : true;
    });
    mvjit = new vjit(mvcpu);
    mshift595_.reset();
    moled_.reset();
    irq_count_ = 0;
    initialized_ = true;

    if (pins_connected_) {
        bind_connected_pins();
    }
    setup_port_callbacks();
    reset_duty_accum();
}

void atmega32::reset() {
    if (!initialized_) return;
    if (mvjit) mvjit->invalidate();
    if (mvsram) mvsram->clear();
    if (mvcpu) mvcpu->reset();
    if (mporta) mporta->reset();
    if (mportb) mportb->reset();
    if (mportc) mportc->reset();
    if (mportd) mportd->reset();
    if (mporte) mporte->reset();
    if (mvadc) mvadc->reset();
    if (mvusart) mvusart->reset();
    if (mextint) mextint->reset();
    for (auto &t : mtimers_) t->reset();
    sync_timer_outputs();
    if (mvspi) mvspi->reset();
    if (mvtwi) mvtwi->reset();
    if (mveeprom) mveeprom->reset_registers(); // Preserves stored EEPROM bytes across MCU reset
    mshift595_.reset();
    moled_.reset();
    irq_count_ = 0;
    reset_duty_accum();
}

void atmega32::set_tx_callback(std::function<void(uint8_t)> cb) {
    tx_callback_ = std::move(cb);
    if (mvusart) {
        mvusart->set_tx_callback(tx_callback_);
    }
}

void atmega32::set_adc_noise_lsb(uint8_t lsb) {
    adc_noise_lsb_ = lsb;
    if (mvadc) mvadc->set_noise_lsb(lsb);
}

void atmega32::attach_i2c_device(I2cDevice *dev) {
    if (mvtwi && dev) mvtwi->attach_device(dev);
}

void atmega32::detach_i2c_device(I2cDevice *dev) {
    if (mvtwi && dev) mvtwi->detach_device(dev);
}

void atmega32::set_i2c_trace_callback(std::function<void(const std::string &)> cb) {
    i2c_trace_cb_ = std::move(cb);
    if (mvtwi) mvtwi->set_trace_callback(i2c_trace_cb_);
}

bool atmega32::start_vcd(const std::string &path, uint32_t clock_hz) {
    return vcd_.open(path, (clock_hz > 0u) ? clock_hz : default_clock_hz(), is_328pb());
}

void atmega32::stop_vcd() {
    vcd_.close();
}

void atmega32::reset_duty_accum() {
    uint64_t now = total_cycles();
    duty_window_start_ = now;
    shift_accum_cycle_ = now;
    std::memset(port_high_cycles_, 0, sizeof(port_high_cycles_));
    std::memset(port_low_cycles_, 0, sizeof(port_low_cycles_));
    std::memset(port_duty_hi_snap_, 0, sizeof(port_duty_hi_snap_));
    std::memset(port_duty_lo_snap_, 0, sizeof(port_duty_lo_snap_));
    std::memset(v3_seg7_lit_cycles_, 0, sizeof(v3_seg7_lit_cycles_));
    std::memset(v3_seg7_duty_snap_, 0, sizeof(v3_seg7_duty_snap_));
    portx *ps[5] = {mporta, mportb, mportc, mportd, mporte};
    for (int i = 0; i < 5; ++i) {
        port_accum_cycle_[i] = now;
        port_accum_hi_[i] = ps[i] ? ps[i]->driven_high_mask() : 0u;
        port_accum_lo_[i] = ps[i] ? ps[i]->driven_low_mask() : 0u;
    }
}

void atmega32::update_port_accum(int port_index, uint8_t hi_mask, uint8_t lo_mask) {
    if (port_index < 0 || port_index >= 5) return;
    uint64_t now = total_cycles();
    if (now > port_accum_cycle_[port_index]) {
        uint64_t dt = now - port_accum_cycle_[port_index];
        uint8_t vh = port_accum_hi_[port_index];
        uint8_t vl = port_accum_lo_[port_index];
        for (int b = 0; b < 8; ++b) {
            uint8_t m = static_cast<uint8_t>(1u << b);
            if (vh & m) port_high_cycles_[port_index][b] += dt;
            if (vl & m) port_low_cycles_[port_index][b] += dt;
        }
        port_accum_cycle_[port_index] = now;
    }
    port_accum_hi_[port_index] = hi_mask;
    port_accum_lo_[port_index] = lo_mask;
}

void atmega32::update_shift_accum() {
    uint64_t now = total_cycles();
    if (now <= shift_accum_cycle_) return;
    uint64_t dt = now - shift_accum_cycle_;
    shift_accum_cycle_ = now;
    if (!mshift595_.outputs_enabled()) return;
    uint8_t latch = mshift595_.latched_value();
    // SPiCboard v3: QA..QG (bits 0..6) = active-low segments A..G; QH (bit 7) = SEL (0=DIG1, 1=DIG2)
    int digit = (latch & 0x80u) ? 1 : 0;
    for (int s = 0; s < 7; ++s) {
        if ((latch & (1u << s)) == 0u) {
            v3_seg7_lit_cycles_[digit][s] += dt;
        }
    }
}

void atmega32::begin_duty_window() {
    uint64_t now = total_cycles();
    duty_window_start_ = now;
    shift_accum_cycle_ = now;
    std::memset(port_high_cycles_, 0, sizeof(port_high_cycles_));
    std::memset(port_low_cycles_, 0, sizeof(port_low_cycles_));
    std::memset(v3_seg7_lit_cycles_, 0, sizeof(v3_seg7_lit_cycles_));
    portx *ps[5] = {mporta, mportb, mportc, mportd, mporte};
    for (int i = 0; i < 5; ++i) {
        port_accum_cycle_[i] = now;
        port_accum_hi_[i] = ps[i] ? ps[i]->driven_high_mask() : 0u;
        port_accum_lo_[i] = ps[i] ? ps[i]->driven_low_mask() : 0u;
    }
}

void atmega32::snapshot_duty_window() {
    portx *ps[5] = {mporta, mportb, mportc, mportd, mporte};
    for (int i = 0; i < 5; ++i) {
        if (ps[i]) update_port_accum(i, ps[i]->driven_high_mask(), ps[i]->driven_low_mask());
    }
    update_shift_accum();
    uint64_t now = total_cycles();
    uint64_t span = (now > duty_window_start_) ? (now - duty_window_start_) : 0u;
    if (span > 0u) {
        double inv = 1.0 / static_cast<double>(span);
        for (int i = 0; i < 5; ++i) {
            for (int b = 0; b < 8; ++b) {
                port_duty_hi_snap_[i][b] = static_cast<float>(std::clamp(port_high_cycles_[i][b] * inv, 0.0, 1.0));
                port_duty_lo_snap_[i][b] = static_cast<float>(std::clamp(port_low_cycles_[i][b] * inv, 0.0, 1.0));
            }
        }
        for (int d = 0; d < 2; ++d) {
            for (int s = 0; s < 7; ++s) {
                v3_seg7_duty_snap_[d][s] = static_cast<float>(std::clamp(v3_seg7_lit_cycles_[d][s] * inv, 0.0, 1.0));
            }
        }
    } else {
        for (int i = 0; i < 5; ++i) {
            uint8_t vh = ps[i] ? ps[i]->driven_high_mask() : 0u;
            uint8_t vl = ps[i] ? ps[i]->driven_low_mask() : 0u;
            for (int b = 0; b < 8; ++b) {
                port_duty_hi_snap_[i][b] = (vh & (1u << b)) ? 1.0f : 0.0f;
                port_duty_lo_snap_[i][b] = (vl & (1u << b)) ? 1.0f : 0.0f;
            }
        }
        // Keep previous multiplexed v3_seg7_duty_snap_ when 0 cycles elapsed (e.g. force_render on UI event)
    }

    // Apply exact analytical duty cycles for active hardware PWM (OCnA/OCnB) outputs
    // so analogWrite() never aliases against large JIT execution slices.
    for (const auto &t : mtimers_) {
        if (!t->is_running()) continue;
        const auto &c = t->config();
        auto apply_oc = [&](int p, int b, const vtimer::OcOutput &oc) {
            if (oc.active && oc.is_pwm && p >= 0 && p < 5 && b >= 0 && b < 8 && ps[p] &&
                (ps[p]->ddr_value() & (1u << b)) != 0u) {
                port_duty_hi_snap_[p][b] = oc.duty;
                port_duty_lo_snap_[p][b] = 1.0f - oc.duty;
            }
        };
        apply_oc(c.oc_a_port, c.oc_a_bit, t->oc_a_output());
        apply_oc(c.oc_b_port, c.oc_b_bit, t->oc_b_output());
    }
    begin_duty_window();
}

float atmega32::port_pin_duty(int port_index, int bit) const {
    if (port_index < 0 || port_index >= 5 || bit < 0 || bit >= 8) return 0.0f;
    return port_duty_hi_snap_[port_index][bit];
}

float atmega32::port_pin_low_duty(int port_index, int bit) const {
    if (port_index < 0 || port_index >= 5 || bit < 0 || bit >= 8) return 0.0f;
    return port_duty_lo_snap_[port_index][bit];
}

float atmega32::v3_seg7_duty(int digit, int seg) const {
    if (digit < 0 || digit >= 2 || seg < 0 || seg >= 7) return 0.0f;
    return v3_seg7_duty_snap_[digit][seg];
}

void atmega32::advance_timers(uint64_t cycles) {
    if (cycles == 0u) return;
    if (mvusart && mvusart->has_pending_tx()) {
        mvusart->advance(cycles);
    }
    bool any = false;
    for (auto &t : mtimers_) {
        if (t->is_running()) {
            t->advance(cycles);
            any = true;
        }
    }
    if (any) {
        sync_timer_outputs();
    }
}

void atmega32::sync_timer_outputs() {
    portx *ps[5] = {mporta, mportb, mportc, mportd, mporte};
    for (const auto &t : mtimers_) {
        const auto &c = t->config();
        if (c.oc_a_port >= 0 && c.oc_a_port < 5 && ps[c.oc_a_port]) {
            auto oc = t->oc_a_output();
            ps[c.oc_a_port]->set_alt_output(c.oc_a_bit, oc.active, oc.level);
        }
        if (c.oc_b_port >= 0 && c.oc_b_port < 5 && ps[c.oc_b_port]) {
            auto oc = t->oc_b_output();
            ps[c.oc_b_port]->set_alt_output(c.oc_b_bit, oc.active, oc.level);
        }
    }
}

bool atmega32::has_running_timers() const {
    for (const auto &t : mtimers_) {
        if (t->is_running() && t->has_enabled_irq()) {
            return true;
        }
    }
    return false;
}

uint64_t atmega32::cycles_until_next_timer_irq() const {
    uint64_t best = std::numeric_limits<uint64_t>::max();
    for (const auto &t : mtimers_) {
        if (t->is_running() && t->has_enabled_irq()) {
            uint64_t c = t->cycles_until_next_irq();
            if (c < best) best = c;
            if (best == 0u) break;
        }
    }
    return best;
}

bool atmega32::dispatch_pending_interrupt() {
    if (!mvcpu || !mvcpu->interrupts_enabled() || mvcpu->has_irq_delay()) {
        return false;
    }
    int best = std::numeric_limits<int>::max();
    auto consider = [&](int v) {
        if (v > 0 && v < best) best = v;
    };
    if (mextint) consider(mextint->pending_vector());
    for (const auto &t : mtimers_) consider(t->pending_vector());
    if (mvspi) consider(mvspi->pending_vector());
    if (mvusart) consider(mvusart->pending_vector());
    if (mvadc) consider(mvadc->pending_vector());
    if (mvtwi) consider(mvtwi->pending_vector());

    if (best == std::numeric_limits<int>::max()) {
        return false;
    }
    if (mextint) mextint->acknowledge_vector(best);
    for (auto &t : mtimers_) t->acknowledge_vector(best);
    if (mvspi) mvspi->acknowledge_vector(best);
    if (mvusart) mvusart->acknowledge_vector(best);
    if (mvadc) mvadc->acknowledge_vector(best);
    if (mvtwi) mvtwi->acknowledge_vector(best);

    mvcpu->enter_interrupt(static_cast<uint16_t>(best * 2));
    irq_count_++;
    if (vcd_.is_open()) {
        vcd_.record_irq(mvcpu->total_cycles(), best);
    }
    advance_timers(4u);
    return true;
}

void atmega32::step() {
    if (in_reset || !mvcpu) {
        return;
    }
    if (dispatch_pending_interrupt()) {
        return;
    }
    uint64_t c0 = mvcpu->total_cycles();
    mvcpu->step();
    uint64_t dc = mvcpu->total_cycles() - c0;
    advance_timers(dc);
}

uint64_t atmega32::step_jit(int32_t budget) {
    if (in_reset || !mvjit || !mvcpu || budget <= 0) {
        return 0;
    }
    bool any_timer = false;
    for (const auto &t : mtimers_) {
        if (t->is_running()) { any_timer = true; break; }
    }
    const bool tx_pending = (mvusart && mvusart->has_pending_tx());
    // Fast path when no interrupts/timers/pending TXC are active and CPU is awake (keeps full ~1.5 BIPS speed!)
    if (!any_timer && !tx_pending && !mvcpu->is_sleeping() && !mvcpu->interrupts_enabled()) {
        uint64_t c0 = mvcpu->total_cycles();
        uint64_t ran = mvjit->run(budget);
        uint64_t dc = mvcpu->total_cycles() - c0;
        advance_timers(dc);
        if (ran >= static_cast<uint64_t>(budget) ||
            (!has_running_timers() && !(mvusart && mvusart->has_pending_tx()) &&
             !mvcpu->is_sleeping() && !mvcpu->interrupts_enabled())) {
            return ran;
        }
        budget -= static_cast<int32_t>(ran);
        if (budget <= 0) return ran;
        return ran + step_jit(budget);
    }

    uint64_t total_done = 0;
    int32_t remaining = budget;
    while (remaining > 0) {
        if (dispatch_pending_interrupt()) {
            ++total_done;
            --remaining;
            continue;
        }
        if (mvcpu->is_sleeping()) {
            uint64_t next_ev = cycles_until_next_timer_irq();
            if (next_ev == std::numeric_limits<uint64_t>::max() || !mvcpu->interrupts_enabled()) {
                // Waiting on an external interrupt (or sleeping with IRQs disabled): skip idle cycles
                mvcpu->add_cycles(static_cast<uint64_t>(remaining));
                advance_timers(static_cast<uint64_t>(remaining));
                total_done += static_cast<uint64_t>(remaining);
                break;
            }
            uint64_t jump = std::min<uint64_t>(static_cast<uint64_t>(remaining), std::max<uint64_t>(1u, next_ev));
            mvcpu->add_cycles(jump);
            advance_timers(jump);
            total_done += jump;
            remaining -= static_cast<int32_t>(jump);
            continue;
        }

        if (mvcpu->has_irq_delay()) {
            uint64_t c0 = mvcpu->total_cycles();
            mvcpu->step();
            advance_timers(mvcpu->total_cycles() - c0);
            ++total_done;
            --remaining;
            continue;
        }

        int32_t slice = remaining;
        if (mvusart && mvusart->has_pending_tx() && slice > 16) {
            slice = 16;
        }
        if (has_running_timers() && mvcpu->interrupts_enabled()) {
            uint64_t next_ev = cycles_until_next_timer_irq();
            if (next_ev <= 4u) {
                uint64_t c0 = mvcpu->total_cycles();
                mvcpu->step();
                advance_timers(mvcpu->total_cycles() - c0);
                ++total_done;
                --remaining;
                continue;
            }
            uint64_t safe_steps = next_ev / 4u;
            if (safe_steps < static_cast<uint64_t>(slice)) {
                slice = static_cast<int32_t>(std::max<uint64_t>(1u, safe_steps));
            }
        } else if (any_timer && slice > 256) {
            // Keep polled TCNT/TIFR reads fresh when a timer runs without IRQs enabled
            slice = 256;
        }

        uint64_t c0 = mvcpu->total_cycles();
        uint64_t ran = mvjit->run(slice);
        uint64_t dc = mvcpu->total_cycles() - c0;
        advance_timers(dc);
        if (ran == 0u) break;
        total_done += ran;
        remaining -= static_cast<int32_t>(std::min<uint64_t>(ran, static_cast<uint64_t>(remaining)));
    }
    return total_done;
}

uint64_t atmega32::run_cycles(uint64_t cycles, bool use_jit) {
    if (in_reset || !mvcpu || cycles == 0u) return 0;
    uint64_t target = mvcpu->total_cycles() + cycles;
    uint64_t steps = 0;
    while (mvcpu->total_cycles() < target) {
        if (mvcpu->is_sleeping()) {
            if (dispatch_pending_interrupt()) {
                ++steps;
                continue;
            }
            uint64_t rem = target - mvcpu->total_cycles();
            uint64_t next_ev = mvcpu->interrupts_enabled() ? cycles_until_next_timer_irq()
                                                           : std::numeric_limits<uint64_t>::max();
            uint64_t jump = std::min(rem, std::max<uint64_t>(1u, next_ev));
            mvcpu->add_cycles(jump);
            advance_timers(jump);
            steps += jump;
            continue;
        }
        if (use_jit && mvjit) {
            uint64_t rem = target - mvcpu->total_cycles();
            int32_t budget = static_cast<int32_t>(std::min<uint64_t>(std::max<uint64_t>(1u, rem / 2u), 1000000u));
            uint64_t ran = step_jit(budget);
            steps += ran;
            if (ran == 0u) break;
        } else {
            step();
            ++steps;
        }
    }
    return steps;
}

void atmega32::flash_bytes(const uint8_t *data, size_t size) {
    assert(mvflash != nullptr);
    if (mvjit) {
        mvjit->invalidate();
    }
    mvflash->clear();
    const size_t max_bytes = static_cast<size_t>(FLASH_SIZE) * 2u;
    if (size > max_bytes) {
        fprintf(stderr, "atmega32: binary too large (%zu bytes, max %zu bytes) -- truncating.\n",
                size, max_bytes);
        size = max_bytes;
    }
    uint32_t addr = 0x0000u;
    for (size_t j = 0; j < size; j += 2) {
        uint16_t dat_1 = data[j];
        uint8_t  dat_2 = (j + 1 < size) ? data[j + 1] : 0x00u;
        uint16_t datum = static_cast<uint16_t>((dat_1 << 8u) | dat_2);
        mvflash->prog(addr++, datum);
    }
}

bool atmega32::load_firmware(const char *path, std::string *err_out, bool auto_switch_mcu) {
    if (!path) return false;
    atmegavm::LoadedFirmware fw;
    std::string err;
    if (!atmegavm::load_firmware_file(path, fw, err)) {
        if (err_out) *err_out = err;
        else fprintf(stderr, "atmegavm: %s\n", err.c_str());
        return false;
    }
    if (auto_switch_mcu && fw.has_detected_mcu && fw.detected_mcu != model_) {
        set_model(fw.detected_mcu);
    } else if (!initialized_) {
        init();
    }
    reset();
    flash_bytes(fw.flash.data(), fw.flash.size());
    return true;
}

void atmega32::flash(const char *path) {
    std::string err;
    if (!load_firmware(path, &err, /*auto_switch_mcu=*/false)) {
        fprintf(stderr, "could not find/load: %s (%s) -- aborting.\n", path ? path : "(null)", err.c_str());
        std::exit(EXIT_FAILURE);
    }
}
