#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <cassert>
#include <chrono>
#include <clocale>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

#include "app_settings.h"
#include "arduino_link.h"
#include "atmega32.h"
#include "board_config.h"
#include "firmware_loader.h"
#include "i2c_devices.h"
#include "json_lite.h"
#include "mcp_server.h"
#include "png_encode.h"
#include "signal_bus.h"
#include "vcpu.h"
#include "vjit.h"
#include "vsram.h"
#include "gui/spicboard_ui.h"

namespace {

int g_failed = 0;
int g_passed = 0;

#define CHECK(cond)                                                                         \
    do {                                                                                    \
        if (!(cond)) {                                                                      \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond);               \
            g_failed++;                                                                     \
        } else {                                                                            \
            g_passed++;                                                                     \
        }                                                                                   \
    } while (false)

#define CHECK_EQ(a, b)                                                                      \
    do {                                                                                    \
        auto _va = static_cast<unsigned long long>(a);                                      \
        auto _vb = static_cast<unsigned long long>(b);                                      \
        if (_va != _vb) {                                                                   \
            fprintf(stderr, "FAIL [%s:%d]: %s (0x%llx) != %s (0x%llx)\n",                   \
                    __FILE__, __LINE__, #a, _va, #b, _vb);                                  \
            g_failed++;                                                                     \
        } else {                                                                            \
            g_passed++;                                                                     \
        }                                                                                   \
    } while (false)

// Helper: emit AVR 16-bit instruction in standard little-endian binary format (as avr-objcopy produces)
void emit16(std::vector<uint8_t> &bin, uint16_t op) {
    bin.push_back(static_cast<uint8_t>(op & 0xFFu));
    bin.push_back(static_cast<uint8_t>((op >> 8u) & 0xFFu));
}

// AVR instruction encoders
uint16_t op_nop() { return 0x0000u; }
uint16_t op_ldi(uint8_t d, uint8_t k) {
    assert(d >= 16 && d <= 31);
    return static_cast<uint16_t>(0xE000u | ((k & 0xF0u) << 4u) | ((d - 16u) << 4u) | (k & 0x0Fu));
}
uint16_t op_andi(uint8_t d, uint8_t k) {
    assert(d >= 16 && d <= 31);
    return static_cast<uint16_t>(0x7000u | ((k & 0xF0u) << 4u) | ((d - 16u) << 4u) | (k & 0x0Fu));
}
uint16_t op_subi(uint8_t d, uint8_t k) {
    assert(d >= 16 && d <= 31);
    return static_cast<uint16_t>(0x5000u | ((k & 0xF0u) << 4u) | ((d - 16u) << 4u) | (k & 0x0Fu));
}
uint16_t op_sbci(uint8_t d, uint8_t k) {
    assert(d >= 16 && d <= 31);
    return static_cast<uint16_t>(0x4000u | ((k & 0xF0u) << 4u) | ((d - 16u) << 4u) | (k & 0x0Fu));
}
uint16_t op_cpi(uint8_t d, uint8_t k) {
    assert(d >= 16 && d <= 31);
    return static_cast<uint16_t>(0x3000u | ((k & 0xF0u) << 4u) | ((d - 16u) << 4u) | (k & 0x0Fu));
}
uint16_t op_rd_rr(uint16_t base, uint8_t d, uint8_t r) {
    return static_cast<uint16_t>(base | ((r & 0x10u) << 5u) | ((d & 0x1Fu) << 4u) | (r & 0x0Fu));
}
uint16_t op_add(uint8_t d, uint8_t r) { return op_rd_rr(0x0C00u, d, r); }
uint16_t op_adc(uint8_t d, uint8_t r) { return op_rd_rr(0x1C00u, d, r); }
uint16_t op_sub(uint8_t d, uint8_t r) { return op_rd_rr(0x1800u, d, r); }
uint16_t op_sbc(uint8_t d, uint8_t r) { return op_rd_rr(0x0800u, d, r); }
uint16_t op_and(uint8_t d, uint8_t r) { return op_rd_rr(0x2000u, d, r); }
uint16_t op_or(uint8_t d, uint8_t r)  { return op_rd_rr(0x2800u, d, r); }
uint16_t op_eor(uint8_t d, uint8_t r) { return op_rd_rr(0x2400u, d, r); }
uint16_t op_mov(uint8_t d, uint8_t r) { return op_rd_rr(0x2C00u, d, r); }
uint16_t op_movw(uint8_t d_even, uint8_t r_even) {
    return static_cast<uint16_t>(0x0100u | (((d_even >> 1u) & 0x0Fu) << 4u) | ((r_even >> 1u) & 0x0Fu));
}
uint16_t op_ori(uint8_t d, uint8_t k) {
    assert(d >= 16 && d <= 31);
    return static_cast<uint16_t>(0x6000u | ((k & 0xF0u) << 4u) | ((d - 16u) << 4u) | (k & 0x0Fu));
}
uint16_t op_adiw(uint8_t d_pair, uint8_t k) {
    uint8_t dd = static_cast<uint8_t>((d_pair - 24u) >> 1u);
    return static_cast<uint16_t>(0x9600u | ((k & 0x30u) << 2u) | ((dd & 3u) << 4u) | (k & 0x0Fu));
}
uint16_t op_sbiw(uint8_t d_pair, uint8_t k) {
    uint8_t dd = static_cast<uint8_t>((d_pair - 24u) >> 1u);
    return static_cast<uint16_t>(0x9700u | ((k & 0x30u) << 2u) | ((dd & 3u) << 4u) | (k & 0x0Fu));
}
uint16_t op_cp(uint8_t d, uint8_t r)  { return op_rd_rr(0x1400u, d, r); }
uint16_t op_cpc(uint8_t d, uint8_t r) { return op_rd_rr(0x0400u, d, r); }
uint16_t op_cpse(uint8_t d, uint8_t r) { return op_rd_rr(0x1000u, d, r); }
uint16_t op_mul(uint8_t d, uint8_t r) { return op_rd_rr(0x9C00u, d, r); }
uint16_t op_com(uint8_t d) { return static_cast<uint16_t>(0x9400u | ((d & 0x1Fu) << 4u)); }
uint16_t op_neg(uint8_t d) { return static_cast<uint16_t>(0x9401u | ((d & 0x1Fu) << 4u)); }
uint16_t op_inc(uint8_t d) { return static_cast<uint16_t>(0x9403u | ((d & 0x1Fu) << 4u)); }
uint16_t op_dec(uint8_t d) { return static_cast<uint16_t>(0x940Au | ((d & 0x1Fu) << 4u)); }
uint16_t op_asr(uint8_t d) { return static_cast<uint16_t>(0x9405u | ((d & 0x1Fu) << 4u)); }
uint16_t op_lsr(uint8_t d) { return static_cast<uint16_t>(0x9406u | ((d & 0x1Fu) << 4u)); }
uint16_t op_ror(uint8_t d) { return static_cast<uint16_t>(0x9407u | ((d & 0x1Fu) << 4u)); }
uint16_t op_ldd_y(uint8_t d, uint8_t q) {
    return static_cast<uint16_t>(0x8008u | ((q & 0x20u) << 8u) | ((q & 0x18u) << 7u) | ((d & 0x1Fu) << 4u) | (q & 0x07u));
}
uint16_t op_std_y(uint8_t q, uint8_t r) {
    return static_cast<uint16_t>(0x8208u | ((q & 0x20u) << 8u) | ((q & 0x18u) << 7u) | ((r & 0x1Fu) << 4u) | (q & 0x07u));
}
uint16_t op_breq(int8_t k) { return static_cast<uint16_t>(0xF001u | ((k & 0x7Fu) << 3u)); }
uint16_t op_brcs(int8_t k) { return static_cast<uint16_t>(0xF000u | ((k & 0x7Fu) << 3u)); }
uint16_t op_brcc(int8_t k) { return static_cast<uint16_t>(0xF400u | ((k & 0x7Fu) << 3u)); }
uint16_t op_brpl(int8_t k) { return static_cast<uint16_t>(0xF402u | ((k & 0x7Fu) << 3u)); }
uint16_t op_brlt(int8_t k) { return static_cast<uint16_t>(0xF004u | ((k & 0x7Fu) << 3u)); }
uint16_t op_brge(int8_t k) { return static_cast<uint16_t>(0xF404u | ((k & 0x7Fu) << 3u)); }
uint16_t op_brmi(int8_t k) { return static_cast<uint16_t>(0xF002u | ((k & 0x7Fu) << 3u)); }
uint16_t op_brvs(int8_t k) { return static_cast<uint16_t>(0xF003u | ((k & 0x7Fu) << 3u)); }
uint16_t op_brvc(int8_t k) { return static_cast<uint16_t>(0xF403u | ((k & 0x7Fu) << 3u)); }
uint16_t op_brts(int8_t k) { return static_cast<uint16_t>(0xF006u | ((k & 0x7Fu) << 3u)); }
uint16_t op_brtc(int8_t k) { return static_cast<uint16_t>(0xF406u | ((k & 0x7Fu) << 3u)); }
uint16_t op_swap(uint8_t d) { return static_cast<uint16_t>(0x9402u | ((d & 0x1Fu) << 4u)); }
uint16_t op_bset(uint8_t s) { return static_cast<uint16_t>(0x9408u | ((s & 7u) << 4u)); }
uint16_t op_bclr(uint8_t s) { return static_cast<uint16_t>(0x9488u | ((s & 7u) << 4u)); }
uint16_t op_bst(uint8_t r, uint8_t b) { return static_cast<uint16_t>(0xFA00u | ((r & 0x1Fu) << 4u) | (b & 7u)); }
uint16_t op_bld(uint8_t d, uint8_t b) { return static_cast<uint16_t>(0xF800u | ((d & 0x1Fu) << 4u) | (b & 7u)); }
uint16_t op_muls(uint8_t d, uint8_t r) {
    assert(d >= 16 && d <= 31 && r >= 16 && r <= 31);
    return static_cast<uint16_t>(0x0200u | (((d - 16u) & 0xFu) << 4u) | ((r - 16u) & 0xFu));
}
uint16_t op_ijmp()  { return 0x9409u; }
uint16_t op_icall() { return 0x9509u; }
uint16_t op_reti()  { return 0x9518u; }
uint16_t op_sleep() { return 0x9588u; }
uint16_t op_wdr()   { return 0x95A8u; }
uint16_t op_out(uint8_t io, uint8_t r) {
    return static_cast<uint16_t>(0xB800u | ((io & 0x30u) << 5u) | ((r & 0x1Fu) << 4u) | (io & 0x0Fu));
}
uint16_t op_in(uint8_t d, uint8_t io) {
    return static_cast<uint16_t>(0xB000u | ((io & 0x30u) << 5u) | ((d & 0x1Fu) << 4u) | (io & 0x0Fu));
}
uint16_t op_push(uint8_t r) { return static_cast<uint16_t>(0x920Fu | ((r & 0x1Fu) << 4u)); }
uint16_t op_pop(uint8_t d) { return static_cast<uint16_t>(0x900Fu | ((d & 0x1Fu) << 4u)); }
uint16_t op_ret() { return 0x9508u; }
uint16_t op_rjmp(int16_t k) { return static_cast<uint16_t>(0xC000u | (k & 0x0FFFu)); }
uint16_t op_brne(int8_t k) { return static_cast<uint16_t>(0xF401u | ((k & 0x7Fu) << 3u)); }
uint16_t op_sbrs(uint8_t r, uint8_t b) { return static_cast<uint16_t>(0xFE00u | ((r & 0x1Fu) << 4u) | (b & 7u)); }
uint16_t op_sbrc(uint8_t r, uint8_t b) { return static_cast<uint16_t>(0xFC00u | ((r & 0x1Fu) << 4u) | (b & 7u)); }
uint16_t op_sbic(uint8_t a, uint8_t b) { return static_cast<uint16_t>(0x9900u | ((a & 0x1Fu) << 3u) | (b & 7u)); }
uint16_t op_sbis(uint8_t a, uint8_t b) { return static_cast<uint16_t>(0x9B00u | ((a & 0x1Fu) << 3u) | (b & 7u)); }
uint16_t op_ld_x(uint8_t d) { return static_cast<uint16_t>(0x900Cu | ((d & 0x1Fu) << 4u)); }
uint16_t op_ld_x_post(uint8_t d) { return static_cast<uint16_t>(0x900Du | ((d & 0x1Fu) << 4u)); }
uint16_t op_ld_x_pre(uint8_t d) { return static_cast<uint16_t>(0x900Eu | ((d & 0x1Fu) << 4u)); }
uint16_t op_ld_z_pre(uint8_t d) { return static_cast<uint16_t>(0x9002u | ((d & 0x1Fu) << 4u)); }
uint16_t op_st_y_pre(uint8_t r) { return static_cast<uint16_t>(0x920Au | ((r & 0x1Fu) << 4u)); }
uint16_t op_st_z_pre(uint8_t r) { return static_cast<uint16_t>(0x9202u | ((r & 0x1Fu) << 4u)); }
uint16_t op_lpm_z_post(uint8_t d) { return static_cast<uint16_t>(0x9005u | ((d & 0x1Fu) << 4u)); }
void emit_jmp(std::vector<uint8_t> &bin, uint16_t word_addr) {
    emit16(bin, 0x940Cu);
    emit16(bin, word_addr);
}
void emit_call(std::vector<uint8_t> &bin, uint16_t word_addr) {
    emit16(bin, 0x940Eu);
    emit16(bin, word_addr);
}
void emit_sts(std::vector<uint8_t> &bin, uint16_t addr, uint8_t r) {
    emit16(bin, static_cast<uint16_t>(0x9200u | ((r & 0x1Fu) << 4u)));
    emit16(bin, addr);
}
void emit_lds(std::vector<uint8_t> &bin, uint8_t d, uint16_t addr) {
    emit16(bin, static_cast<uint16_t>(0x9000u | ((d & 0x1Fu) << 4u)));
    emit16(bin, addr);
}

constexpr uint8_t F_C = 1u << 0u;
constexpr uint8_t F_Z = 1u << 1u;
constexpr uint8_t F_N = 1u << 2u;
constexpr uint8_t F_V = 1u << 3u;
constexpr uint8_t F_S = 1u << 4u;
constexpr uint8_t F_H = 1u << 5u;

void test_alu_and_flags() {
    atmega32 mcu;
    mcu.init();

    std::vector<uint8_t> bin;
    // 1. ASR (was colliding with ALU_CP=7 -> computed Rd-1!)
    emit16(bin, op_ldi(16, 0x81u)); // r16 = -127
    emit16(bin, op_asr(16));        // r16 = 0xC0, C=1, N=1, Z=0, V=N^C=0, S=N^V=1
    // 2. MUL Z flag (was comparing against 0x0000f!)
    emit16(bin, op_ldi(17, 0x03u));
    emit16(bin, op_ldi(18, 0x05u));
    emit16(bin, op_mul(17, 18));    // 3 * 5 = 15 (0x000F) -> Z must be 0!
    emit16(bin, op_ldi(19, 0x00u));
    emit16(bin, op_mul(17, 19));    // 3 * 0 = 0 -> Z must be 1!
    // 3. ADD 8-bit wrap to zero + Half-Carry (0x0F + 0x01 = 0x10 -> H=1; 0xFF + 0x01 = 0x00 -> Z=1, C=1, H=1)
    emit16(bin, op_ldi(20, 0x0Fu));
    emit16(bin, op_ldi(21, 0x01u));
    emit16(bin, op_add(20, 21));    // r20 = 0x10, H=1, Z=0, C=0
    emit16(bin, op_ldi(20, 0xFFu));
    emit16(bin, op_add(20, 21));    // r20 = 0x00, Z=1, C=1, H=1
    // 4. SBCI sticky Z flag
    emit16(bin, op_ldi(22, 0x01u)); // 16-bit value 0x0001 != 0
    emit16(bin, op_ldi(23, 0x00u));
    emit16(bin, op_subi(22, 0x00u)); // r22 = 1 -> Z=0
    emit16(bin, op_sbci(23, 0x00u)); // r23 = 0 -> Z MUST stay 0 (sticky)!
    // Now 0x0000 - 0x0000:
    emit16(bin, op_ldi(22, 0x00u));
    emit16(bin, op_ldi(23, 0x00u));
    emit16(bin, op_subi(22, 0x00u)); // Z=1
    emit16(bin, op_sbci(23, 0x00u)); // Z stays 1
    // 5. ANDI immediate decode (was mixing register d into K!)
    emit16(bin, op_ldi(21, 0xFFu)); // d = 21 (low nibble 5)
    emit16(bin, op_andi(21, 0x10u)); // K = 0x10 (was wrongly 0x15!)
    // 6. COM & NEG SREG updates
    emit16(bin, op_ldi(24, 0xFFu));
    emit16(bin, op_com(24));        // r24 = 0x00, Z=1, C=1, N=0, V=0, S=0
    emit16(bin, op_ldi(25, 0x80u));
    emit16(bin, op_neg(25));        // r25 = 0x80, V=1, N=1, S=0, C=1, Z=0, H=0
    // 7. LSR & ROR flags (N, V, S)
    emit16(bin, op_ldi(16, 0x01u));
    emit16(bin, op_lsr(16));        // r16 = 0x00, C=1, Z=1, N=0, V=1, S=1
    emit16(bin, op_ldi(16, 0x00u)); // C is still 1!
    emit16(bin, op_ror(16));        // r16 = 0x80, N=1, C=0, Z=0, V=1, S=0
    // 8. INC (0x7F -> 0x80 sets V=1, N=1, S=0; 0xFF -> 0x00 sets Z=1)
    emit16(bin, op_ldi(16, 0x7Fu));
    emit16(bin, op_inc(16));        // r16 = 0x80, V=1, N=1, S=0, Z=0
    emit16(bin, op_ldi(16, 0xFFu));
    emit16(bin, op_inc(16));        // r16 = 0x00, Z=1, V=0, N=0, S=0

    mcu.flash_bytes(bin.data(), bin.size());

    // Step 1: ASR
    mcu.step(); mcu.step();
    CHECK_EQ(mcu.cpu()->get_reg(16), 0xC0u);
    CHECK_EQ(static_cast<unsigned>(mcu.cpu()->get_sreg() & (F_S | F_V | F_N | F_Z | F_C)),
             static_cast<unsigned>(F_S | F_N | F_C));

    // Step 2: MUL 3*5=15 -> Z=0
    mcu.step(); mcu.step(); mcu.step();
    CHECK_EQ(mcu.cpu()->get_reg(0), 15u);
    CHECK_EQ(mcu.cpu()->get_reg(1), 0u);
    CHECK_EQ(mcu.cpu()->get_sreg() & F_Z, 0u);

    // MUL 3*0=0 -> Z=1
    mcu.step(); mcu.step();
    CHECK_EQ(mcu.cpu()->get_reg(0), 0u);
    CHECK_EQ(mcu.cpu()->get_sreg() & F_Z, F_Z);

    // Step 3: ADD Half-Carry and 8-bit wraparound Z=1
    mcu.step(); mcu.step(); mcu.step();
    CHECK_EQ(mcu.cpu()->get_reg(20), 0x10u);
    CHECK_EQ(mcu.cpu()->get_sreg() & (F_H | F_Z | F_C), F_H);
    mcu.step(); mcu.step();
    CHECK_EQ(mcu.cpu()->get_reg(20), 0x00u);
    CHECK_EQ(static_cast<unsigned>(mcu.cpu()->get_sreg() & (F_H | F_Z | F_C)),
             static_cast<unsigned>(F_H | F_Z | F_C));

    // Step 4: SBCI sticky Z
    mcu.step(); mcu.step(); mcu.step(); mcu.step();
    CHECK_EQ(mcu.cpu()->get_sreg() & F_Z, 0u);
    mcu.step(); mcu.step(); mcu.step(); mcu.step();
    CHECK_EQ(mcu.cpu()->get_sreg() & F_Z, F_Z);

    // Step 5: ANDI r21, 0x10
    mcu.step(); mcu.step();
    CHECK_EQ(mcu.cpu()->get_reg(21), 0x10u);

    // Step 6: COM & NEG SREG
    mcu.step(); mcu.step();
    CHECK_EQ(mcu.cpu()->get_reg(24), 0x00u);
    CHECK_EQ(mcu.cpu()->get_sreg() & (F_S | F_V | F_N | F_Z | F_C), (F_Z | F_C));
    mcu.step(); mcu.step();
    CHECK_EQ(mcu.cpu()->get_reg(25), 0x80u);
    CHECK_EQ(mcu.cpu()->get_sreg() & (F_H | F_S | F_V | F_N | F_Z | F_C), (F_V | F_N | F_C));

    // Step 7: LSR & ROR
    mcu.step(); mcu.step();
    CHECK_EQ(mcu.cpu()->get_reg(16), 0x00u);
    CHECK_EQ(mcu.cpu()->get_sreg() & (F_S | F_V | F_N | F_Z | F_C), (F_S | F_V | F_Z | F_C));
    mcu.step(); mcu.step();
    CHECK_EQ(mcu.cpu()->get_reg(16), 0x80u);
    CHECK_EQ(mcu.cpu()->get_sreg() & (F_S | F_V | F_N | F_Z | F_C), (F_V | F_N));

    // Step 8: INC
    mcu.step(); mcu.step();
    CHECK_EQ(mcu.cpu()->get_reg(16), 0x80u);
    CHECK_EQ(mcu.cpu()->get_sreg() & (F_S | F_V | F_N | F_Z), (F_V | F_N));
    mcu.step(); mcu.step();
    CHECK_EQ(mcu.cpu()->get_reg(16), 0x00u);
    CHECK_EQ(mcu.cpu()->get_sreg() & (F_S | F_V | F_N | F_Z), F_Z);
    CHECK_EQ(mcu.cpu()->get_unknown_opcode_count(), 0u);
}

void test_indirect_loads_stores_and_skips() {
    atmega32 mcu;
    mcu.init();

    std::vector<uint8_t> bin;
    // Test LD X+ / -X across 8-bit boundary (0x00FF -> 0x0100 -> 0x00FF)
    emit16(bin, op_ldi(16, 0xAAu));
    emit16(bin, op_ldi(17, 0xBBu));
    emit_sts(bin, 0x00FFu, 16);
    emit_sts(bin, 0x0100u, 17);
    emit16(bin, op_ldi(26, 0xFFu)); // XL = 0xFF
    emit16(bin, op_ldi(27, 0x00u)); // XH = 0x00
    emit16(bin, op_ld_x_post(18));  // r18 = (0x00FF)=0xAA, X becomes 0x0100!
    emit16(bin, op_ld_x(19));       // r19 = (0x0100)=0xBB
    emit16(bin, op_ld_x_pre(20));   // X becomes 0x00FF, r20 = (0x00FF)=0xAA!

    // Test ST -Y and ST -Z (were doing post-increment!) + LD -Z (had swapped d & addr_Z!)
    emit16(bin, op_ldi(28, 0x02u)); // YL = 0x02
    emit16(bin, op_ldi(29, 0x01u)); // YH = 0x01 (Y = 0x0102)
    emit16(bin, op_ldi(21, 0x42u));
    emit16(bin, op_st_y_pre(21));   // Y -> 0x0101, (0x0101) = 0x42
    emit16(bin, op_ldi(30, 0x02u)); // ZL = 0x02
    emit16(bin, op_ldi(31, 0x01u)); // ZH = 0x01 (Z = 0x0102)
    emit16(bin, op_ld_z_pre(22));   // Z -> 0x0101, r22 = (0x0101) = 0x42!

    // Test SBRS (was shifting left << 9 instead of >> 9) skipping a 2-word JMP instruction!
    emit16(bin, op_ldi(23, 0x04u)); // bit 2 = 1
    emit16(bin, op_sbrs(23, 2));    // MUST skip next 2-word JMP!
    emit_jmp(bin, 0x0000u);         // should be skipped completely
    emit16(bin, op_ldi(24, 0x77u)); // MUST execute!

    // Test SBRC NOT skipping when bit is 1, then skipping a 2-word STS when bit is 0
    emit16(bin, op_sbrc(23, 2));    // bit 2 is 1 -> do NOT skip
    emit16(bin, op_ldi(25, 0x55u)); // MUST execute
    emit16(bin, op_sbrc(23, 0));    // bit 0 is 0 -> MUST skip 2-word STS
    emit_sts(bin, 0x0101u, 25);     // skipped, so (0x0101) stays 0x42
    emit_lds(bin, 16, 0x0101u);     // r16 = (0x0101) == 0x42

    // Test CPSE, SBIC, SBIS skipping 2-word JMP & ST -Z
    emit16(bin, op_cpse(24, 24));   // equal -> skip 2-word JMP
    emit_jmp(bin, 0x0000u);
    emit16(bin, op_ldi(17, 0x99u)); // MUST execute!
    emit16(bin, op_st_z_pre(17));   // Z -> 0x0100, (0x0100) = 0x99
    emit16(bin, op_ldi(16, 0x02u));
    emit16(bin, op_out(portx::DDRB, 16));
    emit16(bin, op_sbic(portx::DDRB, 0)); // bit 0 is 0 -> skip 2-word JMP
    emit_jmp(bin, 0x0000u);
    emit16(bin, op_sbis(portx::DDRB, 1)); // bit 1 is 1 -> skip 2-word JMP
    emit_jmp(bin, 0x0000u);
    emit_lds(bin, 18, 0x0100u);     // r18 = 0x99 (verifies ST -Z + SBIC + SBIS!)

    mcu.flash_bytes(bin.data(), bin.size());
    for (int i = 0; i < 31; ++i) {
        mcu.step();
    }

    CHECK_EQ(mcu.cpu()->get_reg(18), 0x99u); // ST -Z + SBIC + SBIS 2-word skips!
    CHECK_EQ(mcu.cpu()->get_reg(19), 0xBBu);
    CHECK_EQ(mcu.cpu()->get_reg(20), 0xAAu);
    CHECK_EQ(mcu.cpu()->get_reg(26), 0xFFu); // XL == 0xFF
    CHECK_EQ(mcu.cpu()->get_reg(27), 0x00u); // XH == 0x00

    CHECK_EQ(mcu.cpu()->get_reg(28), 0x01u); // YL == 0x01
    CHECK_EQ(mcu.cpu()->get_reg(29), 0x01u); // YH == 0x01
    CHECK_EQ(mcu.cpu()->get_reg(30), 0x00u); // ZL == 0x00 (after ST -Z)
    CHECK_EQ(mcu.cpu()->get_reg(31), 0x01u); // ZH == 0x01
    CHECK_EQ(mcu.cpu()->get_reg(22), 0x42u); // LD r22, -Z

    CHECK_EQ(mcu.cpu()->get_reg(24), 0x77u); // SBRS skipped 2-word JMP
    CHECK_EQ(mcu.cpu()->get_reg(25), 0x55u); // SBRC did not skip
    CHECK_EQ(mcu.cpu()->get_reg(16), 0x02u); // DDRB value loaded after SBRC test
    CHECK_EQ(mcu.cpu()->get_reg(17), 0x99u); // CPSE skipped 2-word JMP
    CHECK_EQ(mcu.cpu()->get_unknown_opcode_count(), 0u);
}

void test_stack_call_ret_and_safety() {
    atmega32 mcu;
    mcu.init();

    std::vector<uint8_t> bin;
    // Init SP = 0x085F (RAMEND on ATmega32)
    emit16(bin, op_ldi(16, 0x5Fu));
    emit16(bin, op_out(SPL, 16));
    emit16(bin, op_ldi(16, 0x08u));
    emit16(bin, op_out(SPH, 16));
    // CALL subroutine at word 8
    emit_call(bin, 8u);             // words 4,5 -> pushes ret_addr = 6
    emit16(bin, op_ldi(18, 0x33u)); // word 6
    emit16(bin, op_rjmp(-1));       // word 7 (halt loop)
    // Subroutine at word 8:
    emit16(bin, op_ldi(17, 0x11u)); // word 8
    emit16(bin, op_push(17));       // word 9
    emit16(bin, op_ldi(17, 0x00u)); // word 10
    emit16(bin, op_pop(19));        // word 11 -> r19 = 0x11
    emit16(bin, op_ret());          // word 12 -> returns to word 6

    mcu.flash_bytes(bin.data(), bin.size());
    for (int i = 0; i < 12; ++i) {
        mcu.step();
    }

    CHECK_EQ(mcu.cpu()->get_sp(), 0x085Fu);
    CHECK_EQ(mcu.cpu()->get_reg(18), 0x33u);
    CHECK_EQ(mcu.cpu()->get_reg(19), 0x11u);
    CHECK_EQ(mcu.cpu()->get_pc(), 7u);

    // Safety: reading/writing unmapped I/O port (e.g., 0x00 TWBR or 0x39 TIMSK) and reading UDR must NOT crash!
    std::vector<uint8_t> bin2;
    emit16(bin2, op_ldi(16, 0xA5u));
    emit16(bin2, op_out(0x00u, 16)); // Port 0x00 (was wrongly matched by _ports[4]{}!)
    emit16(bin2, op_in(17, 0x00u));
    emit16(bin2, op_in(18, UDR));    // Reading UDR (was crashing with bad_function_call!)
    emit16(bin2, op_out(0x39u, 16)); // Unmapped TIMSK
    emit16(bin2, op_in(19, 0x39u));
    // Data write to 0xC000 must NOT wrap around and overwrite Flash!
    emit_sts(bin2, 0xC000u, 16);
    emit16(bin2, op_nop());

    atmega32 mcu2;
    mcu2.init();
    mcu2.flash_bytes(bin2.data(), bin2.size());
    for (int i = 0; i < 8; ++i) {
        mcu2.step();
    }
    CHECK_EQ(mcu2.cpu()->get_reg(17), 0xA5u);
    CHECK_EQ(mcu2.cpu()->get_reg(18), 0x00u);
    CHECK_EQ(mcu2.cpu()->get_reg(19), 0xA5u);
    CHECK_EQ(mcu2.cpu()->get_unknown_opcode_count(), 0u);
}

void test_peripherals_usart_ports_adc_reset() {
    atmega32 mcu;

    // Wire clean C++17 SignalNets (zero GTK required!)
    atmegavm::SignalNet nreset("nRESET");
    atmegavm::SignalNet vcc("VCC");
    atmegavm::SignalNet gnd("GND");
    atmegavm::SignalNet pa[8], pb[8], pc[8], pd[8];
    atmegavm::Atmega32Pins pins{};
    for (int i = 0; i < 8; ++i) {
        pa[i] = atmegavm::SignalNet("PA" + std::to_string(i));
        pb[i] = atmegavm::SignalNet("PB" + std::to_string(i));
        pc[i] = atmegavm::SignalNet("PC" + std::to_string(i));
        pd[i] = atmegavm::SignalNet("PD" + std::to_string(i));
        pins.port_a[i] = &pa[i];
        pins.port_b[i] = &pb[i];
        pins.port_c[i] = &pc[i];
        pins.port_d[i] = &pd[i];
    }
    pins.nreset = &nreset;
    pins.vcc    = &vcc;
    pins.avcc   = &vcc;
    pins.gnd    = &gnd;

    int dummy_driver = 1;
    nreset.drive(&dummy_driver, atmegavm::PinLevel::strong_high());
    vcc.drive(&dummy_driver, atmegavm::PinLevel::strong_high());
    gnd.drive(&dummy_driver, atmegavm::PinLevel::strong_low());
    // Simulate button0 on PD3 (external driver) and poti on PA1
    pd[3].drive(&dummy_driver, atmegavm::PinLevel::hi_z());
    pa[1].drive(&dummy_driver, atmegavm::PinLevel::analog_mv(2500)); // 2.5V = ~512

    mcu.connect_pins(pins);
    mcu.init();

    // Capture USART output
    std::string usart_out;
    mcu.usart()->set_tx_callback([&](uint8_t ch) { usart_out.push_back(static_cast<char>(ch)); });

    // Program:
    // 1) Print "Hallo VM!\n" from Flash using LPM Z+ and OUT UDR
    // 2) Enable pull-up on PD3 (DDRD=0, PORTD=0x08), read PIND -> bit 3 must be 1; then press button (PD3=0), read PIND -> bit 3 must be 0, while PORTD stays 0x08!
    // 3) Run ADC on channel 1 (ADMUX=0xC1 -> 2.56V ref, ch 1; ADCSRA=0xC0 -> ADEN|ADSC), verify ADCSRA has ADIF (bit 4=0x10) set and ADSC (bit 6) cleared, read ADCL/ADCH (~512), and test MUX=31 (GND) without OOB!
    std::vector<uint8_t> bin;
    // Word 0: LDI ZL, low(str_byte_addr); Word 1: LDI ZH, 0
    // Place string after instructions; let's compute exact byte offset after building code.
    emit16(bin, op_ldi(30, 0x00u)); // patched below
    emit16(bin, op_ldi(31, 0x00u));
    // loop (word 2):
    emit16(bin, op_lpm_z_post(16)); // word 2
    emit16(bin, op_cpi(16, 0x00u)); // word 3
    emit16(bin, op_brne(1));        // word 4 -> if != 0 jump to word 6
    emit16(bin, op_rjmp(2));        // word 5 -> break to word 8
    emit16(bin, op_out(UDR, 16));   // word 6
    emit16(bin, op_rjmp(-6));       // word 7 -> back to word 2
    // word 8: PORTD pull-up + PIND read
    emit16(bin, op_ldi(16, 0x00u));
    emit16(bin, op_out(portx::DDRD, 16));
    emit16(bin, op_ldi(16, 0x08u));
    emit16(bin, op_out(portx::PORTD, 16));
    emit16(bin, op_in(17, portx::PIND));  // r17: released (pull-up -> bit 3 = 1)
    emit16(bin, op_nop());                // pause point to press button
    emit16(bin, op_in(18, portx::PIND));  // r18: pressed (-> bit 3 = 0)
    emit16(bin, op_in(19, portx::PORTD)); // r19: PORTD must still be 0x08!
    // word 16: ADC channel 1 (right-adjusted)
    emit16(bin, op_ldi(16, 0xC1u));       // REFS=11, ADLAR=0, MUX=1
    emit16(bin, op_out(vadc::ADMUX, 16));
    emit16(bin, op_ldi(16, 0xC0u));       // ADEN=1, ADSC=1
    emit16(bin, op_out(vadc::ADCSRA, 16));
    emit16(bin, op_in(20, vadc::ADCSRA)); // ADIF (0x10) set, ADSC (0x40) clear, ADIE (0x08) clear!
    emit16(bin, op_in(21, vadc::ADCL));
    emit16(bin, op_in(22, vadc::ADCH));
    // ADC MUX=31 (GND, tests OOB fix) + ADLAR=1
    emit16(bin, op_ldi(16, 0xFFu));       // REFS=11, ADLAR=1, MUX=31 (GND)
    emit16(bin, op_out(vadc::ADMUX, 16));
    emit16(bin, op_ldi(16, 0xD0u));       // ADEN=1, ADSC=1, clear previous ADIF
    emit16(bin, op_out(vadc::ADCSRA, 16));
    emit16(bin, op_in(23, vadc::ADCL));
    emit16(bin, op_in(24, vadc::ADCH));
    emit16(bin, op_rjmp(-1));             // halt

    uint8_t str_byte_offset = static_cast<uint8_t>(bin.size());
    // Patch LDI r30, str_byte_offset at word 0
    uint16_t patched_ldi = op_ldi(30, str_byte_offset);
    bin[0] = static_cast<uint8_t>(patched_ldi & 0xFFu);
    bin[1] = static_cast<uint8_t>((patched_ldi >> 8u) & 0xFFu);

    const char *msg = "Hallo VM!\n";
    for (size_t i = 0; i <= std::strlen(msg); ++i) {
        bin.push_back(static_cast<uint8_t>(msg[i]));
    }
    // Intentionally leave odd byte size if any, to also verify flash_bytes odd-length safety!

    mcu.flash_bytes(bin.data(), bin.size());

    // Verify active-low nreset holds PC at 0
    nreset.drive(&dummy_driver, atmegavm::PinLevel::strong_low());
    for (int i = 0; i < 10; ++i) mcu.step();
    CHECK_EQ(mcu.cpu()->get_pc(), 0u);
    nreset.drive(&dummy_driver, atmegavm::PinLevel::strong_high());

    // Run until NOP at word 13 (after reading released PIND)
    while (mcu.cpu()->get_pc() != 13u) {
        mcu.step();
    }
    CHECK(usart_out == "Hallo VM!\n");
    CHECK_EQ(mcu.cpu()->get_reg(17), 0x08u);

    // Press button0 on PD3 -> drives strong low
    pd[3].drive(&dummy_driver, atmegavm::PinLevel::strong_low());
    for (int i = 0; i < 20; ++i) {
        mcu.step();
    }

    CHECK_EQ(mcu.cpu()->get_reg(18), 0x00u); // PIND sees button pressed!
    CHECK_EQ(mcu.cpu()->get_reg(19), 0x08u); // PORTD was NOT corrupted!
    CHECK_EQ(mcu.cpu()->get_reg(20) & 0x58u, 0x10u); // ADIF=1, ADSC=0, ADIE=0!
    uint16_t adc_val = static_cast<uint16_t>(mcu.cpu()->get_reg(21)) |
                       (static_cast<uint16_t>(mcu.cpu()->get_reg(22)) << 8u);
    CHECK(adc_val >= 510u && adc_val <= 513u);
    CHECK_EQ(mcu.cpu()->get_reg(23), 0x00u); // GND -> 0
    CHECK_EQ(mcu.cpu()->get_reg(24), 0x00u);
    CHECK_EQ(mcu.cpu()->get_unknown_opcode_count(), 0u);

    mcu.disconnect_pins();
}

void test_signal_bus_resolution() {
    atmegavm::SignalNet net("test_net");
    int drv_weak = 1, drv_strong = 2, listener = 3;
    atmegavm::PinLevel observed = atmegavm::PinLevel::undef();
    atmegavm::PinLevel ext_for_weak = atmegavm::PinLevel::undef();

    net.add_listener(&listener, [&](atmegavm::PinLevel l) { observed = l; }, false);
    net.add_listener(&drv_weak, [&](atmegavm::PinLevel l) { ext_for_weak = l; }, true);

    // Initially floating Hi-Z
    CHECK(!observed.is_driven());
    CHECK(!observed.is_logic_high());

    // Negative / indeterminate millivolts must NEVER read as logic high
    net.drive(&drv_weak, atmegavm::PinLevel{-50, 1, false});
    CHECK(!observed.is_logic_high());

    // Weak pull-up vs strong low -> strong low wins
    net.drive(&drv_weak, atmegavm::PinLevel::weak_high());
    CHECK(observed.is_logic_high());
    CHECK(!ext_for_weak.is_driven()); // External view excludes drv_weak itself!

    net.drive(&drv_strong, atmegavm::PinLevel::strong_low());
    CHECK(!observed.is_logic_high());
    CHECK(ext_for_weak.is_driven());
    CHECK(!ext_for_weak.is_logic_high());

    // Releasing strong driver returns net to weak pull-up
    net.drive(&drv_strong, atmegavm::PinLevel::hi_z());
    CHECK(observed.is_logic_high());
    CHECK(!ext_for_weak.is_driven());
}

void compare_mcu_state(atmega32 &interp, atmega32 &jit_mcu, const char *label) {
    CHECK_EQ(jit_mcu.cpu()->get_pc(), interp.cpu()->get_pc());
    CHECK_EQ(jit_mcu.cpu()->get_sp(), interp.cpu()->get_sp());
    CHECK_EQ(jit_mcu.cpu()->get_sreg(), interp.cpu()->get_sreg());
    for (uint8_t r = 0; r < 32; ++r) {
        if (jit_mcu.cpu()->get_reg(r) != interp.cpu()->get_reg(r)) {
            fprintf(stderr, "DIFF [%s] r%u: jit=0x%02x interp=0x%02x\n",
                    label, r, jit_mcu.cpu()->get_reg(r), interp.cpu()->get_reg(r));
            g_failed++;
            return;
        }
    }
    int mem_diff = std::memcmp(jit_mcu.cpu()->ram_base(), interp.cpu()->ram_base(), DATA_SPACE_SIZE);
    if (mem_diff != 0) {
        fprintf(stderr, "DIFF [%s]: SRAM differs between JIT and Interpreter!\n", label);
        g_failed++;
        return;
    }
    g_passed++;
}

void test_jit_differential_all_ops() {
    if (!vjit::is_supported()) {
        printf("Skipping x86-64 JIT differential tests on non-x64 host.\n");
        return;
    }

    // Helper: run a tiny snippet on both Interpreter and JIT and verify 100% identical state (incl. all SREG bits)
    auto run_diff = [&](const std::vector<uint8_t> &bin, int32_t jit_budget, const char *label) {
        atmega32 interp, jit_mcu;
        interp.init();
        jit_mcu.init();

        std::string out_interp, out_jit;
        interp.usart()->set_tx_callback([&](uint8_t c) { out_interp.push_back(static_cast<char>(c)); });
        jit_mcu.usart()->set_tx_callback([&](uint8_t c) { out_jit.push_back(static_cast<char>(c)); });

        interp.flash_bytes(bin.data(), bin.size());
        jit_mcu.flash_bytes(bin.data(), bin.size());

        uint64_t ran = jit_mcu.step_jit(jit_budget);
        for (uint64_t i = 0; i < ran; ++i) {
            interp.step();
        }
        compare_mcu_state(interp, jit_mcu, label);
        CHECK(out_interp == out_jit);
    };

    // 1. Exhaustive SREG flag check across critical 8-bit boundary values
    const uint8_t vals[] = {0x00u, 0x01u, 0x0Fu, 0x10u, 0x7Fu, 0x80u, 0x81u, 0xFEu, 0xFFu};
    for (uint8_t a : vals) {
        for (uint8_t b : vals) {
            for (uint8_t init_sreg : {uint8_t(0x00u), uint8_t(0xC3u)}) { // test with C=0,Z=0 and I=1,T=1,Z=1,C=1
                std::vector<uint8_t> bin;
                // Set initial SREG via OUT SREG, r18 (fallback, syncs SREG)
                emit16(bin, op_ldi(18, init_sreg));
                emit16(bin, op_out(SREG, 18));
                emit16(bin, op_ldi(16, a));
                emit16(bin, op_ldi(17, b));
                emit16(bin, op_add(16, 17));     // ADD
                emit16(bin, op_in(2, SREG));     // capture flags after ADD into r2
                emit16(bin, op_ldi(16, a));
                emit16(bin, op_adc(16, 17));     // ADC (uses C from ADD!)
                emit16(bin, op_in(3, SREG));     // capture flags after ADC into r3
                emit16(bin, op_ldi(16, a));
                emit16(bin, op_sub(16, 17));     // SUB
                emit16(bin, op_in(4, SREG));     // capture flags after SUB into r4
                emit16(bin, op_ldi(16, a));
                emit16(bin, op_sbc(16, 17));     // SBC (sticky Z + borrow!)
                emit16(bin, op_in(5, SREG));     // capture flags after SBC into r5
                emit16(bin, op_ldi(16, a));
                emit16(bin, op_cp(16, 17));      // CP
                emit16(bin, op_in(6, SREG));     // capture CP flags into r6
                emit16(bin, op_cpc(16, 17));     // CPC (sticky Z)
                emit16(bin, op_in(7, SREG));     // capture CPC flags into r7
                emit16(bin, op_ldi(16, a));
                emit16(bin, op_and(16, 17));     // AND
                emit16(bin, op_in(8, SREG));
                emit16(bin, op_ldi(16, a));
                emit16(bin, op_or(16, 17));      // OR
                emit16(bin, op_in(9, SREG));
                emit16(bin, op_ldi(16, a));
                emit16(bin, op_eor(16, 17));     // EOR
                emit16(bin, op_in(10, SREG));
                emit16(bin, op_ldi(16, a));
                emit16(bin, op_inc(16));         // INC
                emit16(bin, op_in(11, SREG));
                emit16(bin, op_ldi(16, a));
                emit16(bin, op_dec(16));         // DEC
                emit16(bin, op_in(12, SREG));
                emit16(bin, op_ldi(16, a));
                emit16(bin, op_com(16));         // COM
                emit16(bin, op_in(13, SREG));
                emit16(bin, op_ldi(16, a));
                emit16(bin, op_neg(16));         // NEG
                emit16(bin, op_in(14, SREG));
                emit16(bin, op_ldi(16, a));
                emit16(bin, op_lsr(16));         // LSR
                emit16(bin, op_in(15, SREG));
                emit16(bin, op_ldi(16, a));
                emit16(bin, op_asr(16));         // ASR
                emit16(bin, op_in(20, SREG));
                emit16(bin, op_ldi(16, a));
                emit16(bin, op_ror(16));         // ROR (uses C from ASR!)
                emit16(bin, op_in(21, SREG));
                emit16(bin, op_rjmp(-1));
                run_diff(bin, 50, "alu_flags_matrix");
            }
        }
    }

    // 2. Test ADIW, SBIW, MOV, MOVW, SUBI, SBCI, ANDI, ORI, CPI, LDD/STD Y+q, PUSH/POP, CALL/RET, all branches & dead-flag elision
    {
        std::vector<uint8_t> bin;
        // Setup SP = 0x085F, Y = 0x0100
        emit16(bin, op_ldi(16, 0x5Fu));
        emit16(bin, op_out(SPL, 16));
        emit16(bin, op_ldi(16, 0x08u));
        emit16(bin, op_out(SPH, 16));
        emit16(bin, op_ldi(28, 0x00u)); // YL = 0x00
        emit16(bin, op_ldi(29, 0x01u)); // YH = 0x01
        // ADIW/SBIW across 16-bit signed & unsigned boundaries
        emit16(bin, op_ldi(24, 0xF0u));
        emit16(bin, op_ldi(25, 0x7Fu)); // 0x7FF0
        emit16(bin, op_adiw(24, 32u));  // -> 0x8010 (V=1, N=1, S=0, C=0)
        emit16(bin, op_in(2, SREG));
        emit16(bin, op_sbiw(24, 32u));  // -> 0x7FF0 (V=1, N=0, S=1, C=0)
        emit16(bin, op_in(3, SREG));
        emit16(bin, op_ldi(24, 0x05u));
        emit16(bin, op_ldi(25, 0x00u));
        emit16(bin, op_sbiw(24, 10u));  // -> 0xFFFB (C=1, N=1, V=0, S=1)
        emit16(bin, op_in(4, SREG));
        // Dead-flag elision sequence: ADD -> SUB -> EOR -> ANDI -> ORI -> SUBI -> SBCI
        emit16(bin, op_ldi(16, 0x3Au));
        emit16(bin, op_ldi(17, 0x15u));
        emit16(bin, op_add(16, 17));    // dead flags!
        emit16(bin, op_sub(16, 17));    // dead flags!
        emit16(bin, op_mov(18, 16));
        emit16(bin, op_movw(20, 16));   // r21:r20 = r17:r16
        emit16(bin, op_andi(20, 0x0Fu));
        emit16(bin, op_ori(20, 0xA0u));
        emit16(bin, op_subi(20, 0x05u));
        emit16(bin, op_sbci(21, 0x01u));
        // STD Y+q / LDD Y+q / PUSH / POP
        emit16(bin, op_std_y(7u, 20));
        emit16(bin, op_std_y(8u, 21));
        emit16(bin, op_ldd_y(22, 7u));
        emit16(bin, op_ldd_y(23, 8u));
        emit16(bin, op_push(22));
        emit16(bin, op_push(23));
        emit16(bin, op_pop(6));
        emit16(bin, op_pop(7));
        // Branch tests: BREQ, BRNE, BRCS, BRCC, BRPL, BRLT, BRGE
        emit16(bin, op_ldi(16, 0x80u)); // -128 signed, 128 unsigned
        emit16(bin, op_cpi(16, 0x01u)); // -128 - 1 -> signed < 0 (BRLT true!), unsigned > (BRCC true!)
        emit16(bin, op_brlt(1));        // taken -> skips next
        emit16(bin, op_ldi(19, 0xEEu)); // skipped
        emit16(bin, op_brcc(1));        // taken -> skips next
        emit16(bin, op_ldi(19, 0xDDu)); // skipped
        emit16(bin, op_brcs(1));        // NOT taken (C=0)
        emit16(bin, op_brge(1));        // NOT taken
        emit16(bin, op_ldi(19, 0x42u)); // executed!
        emit16(bin, op_ldi(16, 0x05u));
        emit16(bin, op_cpi(16, 0x05u));
        emit16(bin, op_breq(1));        // taken
        emit16(bin, op_ldi(19, 0x00u)); // skipped
        emit16(bin, op_brpl(1));        // taken (N=0)
        emit16(bin, op_ldi(19, 0x00u)); // skipped
        emit16(bin, op_out(UDR, 19));   // prints 'B' (0x42)
        emit16(bin, op_rjmp(-1));

        run_diff(bin, 100, "mixed_ops_and_branches");
    }

    // 3. Register-caching & slow-path aliasing test:
    //    Y points directly into R0..R31 (addr 0x10 = r16!), testing LDD/STD aliasing cached regs!
    {
        std::vector<uint8_t> bin;
        emit16(bin, op_ldi(28, 0x10u)); // YL = 0x10 (points at r16!)
        emit16(bin, op_ldi(29, 0x00u)); // YH = 0x00
        emit16(bin, op_ldi(16, 0x11u)); // r16 (hot cached!)
        emit16(bin, op_ldi(17, 0x22u)); // r17 (hot cached!)
        emit16(bin, op_ldi(24, 0x08u)); // loop count = 8
        emit16(bin, op_ldi(25, 0x00u));
        // Self-loop at word 6: modifies cached r16 & r17, aliases r16/r17 via LDD Y+0 / STD Y+1!
        emit16(bin, op_add(16, 17));    // r16 += r17
        emit16(bin, op_ldd_y(18, 0u));  // slow-path load from ram[16] == r16!
        emit16(bin, op_inc(18));        // r18++
        emit16(bin, op_std_y(1u, 18));  // slow-path store to ram[17] == r17 (mutates cached r17!)
        emit16(bin, op_add(16, 17));    // must see NEW r17!
        emit16(bin, op_sbiw(24, 1u));   // fused self-loop latch
        emit16(bin, op_brne(-7));       // back to word 6
        emit16(bin, op_rjmp(-1));       // halt
        // Test BOTH mid-loop budget exit (budget=25) and full completion (budget=200)!
        run_diff(bin, 25, "regcache_slowpath_aliasing_midloop");
        run_diff(bin, 200, "regcache_slowpath_aliasing_complete");
    }

    // 4. High-byte & low-byte writes into a cached 16-bit word pair (r25:r24) + carry pass-through
    {
        std::vector<uint8_t> bin;
        emit16(bin, op_ldi(24, 0xFEu));
        emit16(bin, op_ldi(25, 0x01u));
        emit16(bin, op_ldi(16, 0x05u));
        emit16(bin, op_ldi(17, 0x03u));
        // Loop (word 4): mixes word op (SBIW r24) with byte ops on r24 AND r25 + ADD->ADC & SUB->ROR!
        emit16(bin, op_add(16, 24));    // ADD -> CF pass-through to ADC
        emit16(bin, op_adc(17, 25));    // reads high byte r25 of cached pair R25:R24!
        emit16(bin, op_inc(25));        // writes high byte r25 of cached pair!
        emit16(bin, op_sub(17, 16));    // SUB -> CF pass-through to ROR
        emit16(bin, op_ror(24));        // writes low byte r24 using CF!
        emit16(bin, op_sbiw(24, 1u));
        emit16(bin, op_adiw(24, 1u));
        emit16(bin, op_dec(25));
        emit16(bin, op_dec(25));
        emit16(bin, op_brne(-10));      // back to word 4
        emit16(bin, op_rjmp(-1));
        run_diff(bin, 37, "word_pair_byte_coherency_mid");
        run_diff(bin, 400, "word_pair_byte_coherency_done");
    }

    // 5. Loop-carried flag dependency: ADC at top reads C produced by SBIW at bottom of self-loop!
    //    Verifies JIT does NOT wrongly elide SREG on back-edge when loop body reads a flag before writing it.
    {
        std::vector<uint8_t> bin;
        emit16(bin, op_ldi(16, 0x00u));
        emit16(bin, op_ldi(17, 0x01u));
        emit16(bin, op_ldi(24, 0x04u));
        emit16(bin, op_ldi(25, 0x00u));
        // word 4:
        emit16(bin, op_adc(16, 17));    // reads C from previous iteration's SBIW!
        emit16(bin, op_sbiw(24, 3u));   // wraps below 0 -> sets C=1 on wrap, Z=0!
        emit16(bin, op_brne(-3));       // loops until r25:r24 == 0
        emit16(bin, op_rjmp(-1));
        run_diff(bin, 45, "loop_carried_carry_flag");
    }
}

void test_board_config_and_dynamic_ui() {
    // 1. Parse JSON board config with comments, led_bar, active-high/low, PU/PD buttons & switches, CC 7-seg
    const char *sample_json = R"({
        // Dynamic custom board test
        "name": "Test Custom",
        "description": "Unit test layout",
        "components": [
            { "type": "led_bar", "label": "C", "active": "high", "color": "#22c55e",
              "pins": ["PC0", "PC1", "PC2", "PC3"] },
            { "type": "led", "label": "AL", "pin": "PD7", "active": "low", "color": "red" },
            { "type": "button", "label": "PU", "pin": "PD2", "pull": "up", "mode": "momentary", "key": "1" },
            { "type": "button", "label": "PD", "pin": "PD3", "pull": "down", "mode": "momentary", "key": "2" },
            { "type": "switch", "label": "SW", "pin": "PD4", "pull": "down", "mode": "toggle", "key": "3" },
            { "type": "seg7", "label": "CC0", "common": "cathode", "enable": "VCC", "enable_active": "high",
              "segments": ["PB0","PB1","PB2","PB3","PB4","PB5","PB6","NC"] },
            { "type": "poti", "label": "P0", "pin": "PA0", "initial": 75 }
        ]
    })";
    atmegavm::BoardConfig cfg;
    std::string err;
    CHECK(atmegavm::load_board_config_from_string(sample_json, cfg, err));
    CHECK(err.empty());
    CHECK_EQ(cfg.leds.size(), 5u);
    CHECK_EQ(cfg.buttons.size(), 3u);
    CHECK_EQ(cfg.seg7s.size(), 1u);
    CHECK_EQ(cfg.analogs.size(), 1u);
    CHECK(!cfg.leds[0].active_low);
    CHECK(cfg.leds[4].active_low);
    CHECK(cfg.buttons[0].pull == atmegavm::PullMode::Up && !cfg.buttons[0].press_high);
    CHECK(cfg.buttons[1].pull == atmegavm::PullMode::Down && cfg.buttons[1].press_high);
    CHECK(cfg.buttons[2].toggle);
    CHECK(!cfg.seg7s[0].common_anode);

    // 2. Verify external Pull-Up (PD2) vs Pull-Down (PD3) & Toggle Switch (PD4) physics on SignalNet!
    SpicboardUi ui;
    ui.apply_board_config(cfg);
    // DDRD = 0, PORTD = 0 (no internal pull-ups!) -> external PU/PD resistors alone define idle PIND!
    CHECK_EQ(ui.mcu()->port_d()->pin_value() & 0x1Cu, 0x04u); // PD2=1 (ext PU), PD3=0 (ext PD), PD4=0 (ext PD)

    // Press PU button ('1') -> PD2 drops to 0; press PD button ('2') -> PD3 rises to 1!
    ui.handle_event({UiEvent::Type::KeyDown, 0, 0, '1'});
    ui.handle_event({UiEvent::Type::KeyDown, 0, 0, '2'});
    CHECK_EQ(ui.mcu()->port_d()->pin_value() & 0x0Cu, 0x08u); // PD2=0, PD3=1!
    ui.handle_event({UiEvent::Type::KeyUp, 0, 0, '1'});
    ui.handle_event({UiEvent::Type::KeyUp, 0, 0, '2'});
    CHECK_EQ(ui.mcu()->port_d()->pin_value() & 0x0Cu, 0x04u); // Back to idle PD2=1, PD3=0!

    // Toggle switch ('3' on PD4 with ext PD): latches HIGH on first press, stays HIGH on KeyUp, clears on second press!
    ui.handle_event({UiEvent::Type::KeyDown, 0, 0, '3'});
    ui.handle_event({UiEvent::Type::KeyUp, 0, 0, '3'});
    CHECK_EQ(ui.mcu()->port_d()->pin_value() & 0x10u, 0x10u);
    ui.handle_event({UiEvent::Type::KeyDown, 0, 0, '3'});
    CHECK_EQ(ui.mcu()->port_d()->pin_value() & 0x10u, 0x00u);

    // 3. Verify all 4 built-in demos (incl. Demo 2: Breadboard XL with 16 LEDs + 4x CC 7-Seg + PU/PD inputs!)
    // Demo 0 (SPiCboard): Interpreter + BTN0 press
    ui.load_builtin_demo(0);
    ui.set_use_jit(false);
    ui.set_turbo(false);
    for (int f = 0; f < 15; ++f) ui.tick_frame();
    CHECK_EQ(ui.led_count(), 8u);
    CHECK_EQ(ui.seg7_count(), 2u);
    CHECK(ui.usart_log().find("SPiCboard Demo ready!") != std::string::npos);
    CHECK(ui.total_steps() > 10000u);
    CHECK_EQ(ui.mcu()->cpu()->get_unknown_opcode_count(), 0u);

    ui.handle_event({UiEvent::Type::KeyDown, 0, 0, '1'});
    for (int f = 0; f < 4; ++f) ui.tick_frame();
    ui.handle_event({UiEvent::Type::KeyUp, 0, 0, '1'});
    CHECK_EQ(ui.mcu()->cpu()->get_unknown_opcode_count(), 0u);

    // Demo 1 (Breadboard XL): 16 LEDs + 4x Common-Cathode 7-Seg + PU/PD buttons & switches in JIT mode!
    ui.load_builtin_demo(1);
    ui.set_use_jit(true);
    ui.set_turbo(false);
    for (int f = 0; f < 15; ++f) ui.tick_frame();
    CHECK_EQ(ui.led_count(), 16u);
    CHECK_EQ(ui.seg7_count(), 4u);
    CHECK(ui.usart_log().find("Breadboard XL ready!") != std::string::npos);
    CHECK_EQ(ui.mcu()->cpu()->get_unknown_opcode_count(), 0u);
    // Verify at least one Common-Cathode 7-seg segment is visibly lit!
    float max_seg = 0.0f;
    for (size_t d = 0; d < ui.seg7_count(); ++d) {
        for (int s = 0; s < 7; ++s) {
            max_seg = std::max(max_seg, ui.seg7_segment_brightness(d, s));
        }
    }
    CHECK(max_seg > 0.25f);
    // Trigger PU-BTN ('1'), PD-BTN ('2'), PU-SW ('3'), PD-SW ('4')
    ui.handle_event({UiEvent::Type::KeyDown, 0, 0, '1'});
    ui.tick_frame();
    ui.handle_event({UiEvent::Type::KeyUp, 0, 0, '1'});
    ui.handle_event({UiEvent::Type::KeyDown, 0, 0, '2'});
    ui.tick_frame();
    ui.handle_event({UiEvent::Type::KeyUp, 0, 0, '2'});
    ui.handle_event({UiEvent::Type::KeyDown, 0, 0, '3'});
    ui.tick_frame();
    CHECK_EQ(ui.mcu()->cpu()->get_unknown_opcode_count(), 0u);

    // Demo 2 (Hallo VM) in JIT mode
    ui.load_builtin_demo(2);
    ui.set_use_jit(true);
    ui.set_turbo(true);
    for (int f = 0; f < 5; ++f) ui.tick_frame();
    CHECK(ui.usart_log().find("Hallo VM!") != std::string::npos);
    CHECK_EQ(ui.mcu()->cpu()->get_unknown_opcode_count(), 0u);

    // Demo 3 (JIT Bench) + GPIO Auto preset rendering check
    ui.load_builtin_demo(3);
    ui.set_use_jit(true);
    ui.set_turbo(true);
    for (int f = 0; f < 5; ++f) ui.tick_frame();
    CHECK(ui.total_steps() > 500000u);
    CHECK_EQ(ui.mcu()->cpu()->get_unknown_opcode_count(), 0u);

    // Switch to GPIO Auto preset & verify clicking a Hi-Z pin (PD0 cell) injects HIGH -> LOW -> Floating
    ui.select_board_preset(2);
    CHECK_EQ(ui.led_count(), 0u);
    ui.tick_frame();
    // PD0 cell center: col = 7 - 0 = 7 -> x = 78 + 7*72 + 10 = 592, row = 3 -> y = 434 + 3*26 + 10 = 522
    ui.handle_event({UiEvent::Type::MouseDown, 592, 522, 0});
    ui.handle_event({UiEvent::Type::MouseUp,   592, 522, 0});
    CHECK_EQ(ui.mcu()->port_d()->pin_value() & 0x01u, 0x01u); // Injected HIGH!
    ui.handle_event({UiEvent::Type::MouseDown, 592, 522, 0});
    ui.handle_event({UiEvent::Type::MouseUp,   592, 522, 0});
    CHECK_EQ(ui.mcu()->port_d()->pin_value() & 0x01u, 0x00u); // Injected LOW!

    // Verify shipped .board files in boards/ parse cleanly (when run from repo root)
    for (const char *bf : {"boards/spicboard.board", "boards/breadboard_xl.board", "boards/custom_starter.board"}) {
        std::ifstream probe(bf);
        if (probe.good()) {
            atmegavm::BoardConfig bcfg;
            std::string berr;
            CHECK(atmegavm::load_board_config_from_file(bf, bcfg, berr));
            CHECK(berr.empty());
        }
    }

    const uint32_t *px = ui.pixels();
    bool has_variation = false;
    for (int i = 1; i < ui.width() * ui.height(); i += 97) {
        if (px[i] != px[0]) { has_variation = true; break; }
    }
    CHECK(has_variation);
}

void test_jit_loop_and_benchmark() {
    if (!vjit::is_supported()) {
        return;
    }

    // Build a realistic AVR compute kernel (~20M instructions):
    // Nested 24-bit loop + SRAM stack-frame LDD/STD + 16-bit checksum accumulation.
    std::vector<uint8_t> bin;
    emit16(bin, op_ldi(28, 0x00u));  // 0: YL = 0x00
    emit16(bin, op_ldi(29, 0x01u));  // 1: YH = 0x01 (Y = 0x0100 in SRAM)
    emit16(bin, op_ldi(16, 0x00u));  // 2: acc_lo = 0
    emit16(bin, op_ldi(17, 0x00u));  // 3: acc_hi = 0
    emit16(bin, op_std_y(1u, 16));   // 4: (Y+1) = 0
    emit16(bin, op_ldi(18, 80u));    // 5: outer = 80
    // outer_loop (word 6):
    emit16(bin, op_ldi(24, 0x00u));  // 6: r25:r24 = 25000 (0x61A8) -> 80 * 25000 = 2,000,000 inner iters!
    emit16(bin, op_ldi(25, 0x61u));  // 7: r25 = 0x61 (0x6100 = 24832 -> ~2M inner iters, ~16M AVR insns)
    // inner_loop (word 8):
    emit16(bin, op_ldd_y(19, 1u));   // 8: load scratch from SRAM
    emit16(bin, op_add(16, 24));     // 9: acc_lo += r24 (dead flags before adc? no, adc reads C!)
    emit16(bin, op_adc(17, 25));     // 10: acc_hi += r25 + C
    emit16(bin, op_eor(19, 16));     // 11: scratch ^= acc_lo
    emit16(bin, op_std_y(1u, 19));   // 12: store scratch back to SRAM
    emit16(bin, op_sbiw(24, 1u));    // 13: r25:r24--
    emit16(bin, op_brne(-7));        // 14: if != 0 goto word 8 (inner_loop)
    emit16(bin, op_dec(18));         // 15: outer--
    emit16(bin, op_brne(-11));       // 16: if != 0 goto word 6 (outer_loop)
    emit16(bin, op_rjmp(-1));        // 17: halt (PC = 17)

    atmega32 interp, jit_mcu;
    interp.init();
    jit_mcu.init();
    interp.flash_bytes(bin.data(), bin.size());
    jit_mcu.flash_bytes(bin.data(), bin.size());

    // Run JIT until halt PC=17
    auto t0_jit = std::chrono::steady_clock::now();
    uint64_t jit_steps = 0;
    while (jit_mcu.cpu()->get_pc() != 17u) {
        jit_steps += jit_mcu.step_jit(100000);
    }
    auto t1_jit = std::chrono::steady_clock::now();

    // Run Interpreter for exact same number of steps (or until PC=17)
    auto t0_int = std::chrono::steady_clock::now();
    uint64_t int_steps = 0;
    while (interp.cpu()->get_pc() != 17u) {
        interp.step();
        int_steps++;
    }
    auto t1_int = std::chrono::steady_clock::now();

    // Verify 100% identical final state between JIT and Interpreter!
    compare_mcu_state(interp, jit_mcu, "20M_compute_benchmark");

    double jit_ms = std::chrono::duration<double, std::milli>(t1_jit - t0_jit).count();
    double int_ms = std::chrono::duration<double, std::milli>(t1_int - t0_int).count();
    double jit_mips = (static_cast<double>(int_steps) / (jit_ms / 1000.0)) / 1e6;
    double int_mips = (static_cast<double>(int_steps) / (int_ms / 1000.0)) / 1e6;
    double speedup = int_ms / (jit_ms > 0.001 ? jit_ms : 0.001);

    const JitStats &st = jit_mcu.jit()->stats();
    printf("[BENCH] %llu AVR instructions:\n", static_cast<unsigned long long>(int_steps));
    printf("        Interpreter: %7.2f ms (%6.2f MIPS)\n", int_ms, int_mips);
    printf("        x86-64 JIT : %7.2f ms (%6.2f MIPS) -> %.1fx speedup!\n", jit_ms, jit_mips, speedup);
    printf("        JIT stats  : blocks=%llu, code=%llu B, native=%llu, fallback=%llu, dfe=%llu, fused=%llu, reg_cache=%llu, loops=%llu, chained=%llu\n",
           static_cast<unsigned long long>(st.compiled_blocks),
           static_cast<unsigned long long>(st.code_bytes_used),
           static_cast<unsigned long long>(st.native_insns_compiled),
           static_cast<unsigned long long>(st.fallback_insns_compiled),
           static_cast<unsigned long long>(st.dead_flags_elided),
           static_cast<unsigned long long>(st.fused_branches),
           static_cast<unsigned long long>(st.cached_regs_allocated),
           static_cast<unsigned long long>(st.self_loops_optimized),
           static_cast<unsigned long long>(st.patched_jumps));
    (void) jit_steps;
}

void test_bug_hunt_regressions() {
    // 1. BRGE / BRLT must test SREG.S directly (not recompute N^V), matching real ATmega32 & JIT!
    {
        std::vector<uint8_t> bin;
        // Case A: S=1, N=0, V=0 (S != N^V) -> BRLT MUST branch, BRGE must NOT branch!
        emit16(bin, op_ldi(16, F_S));
        emit16(bin, op_out(SREG, 16));
        emit16(bin, op_brlt(1));        // taken -> skips r17=0xEE
        emit16(bin, op_ldi(17, 0xEEu)); // skipped
        emit16(bin, op_brge(1));        // NOT taken
        emit16(bin, op_ldi(18, 0x11u)); // executed
        // Case B: S=0, N=1, V=0 (S != N^V) -> BRGE MUST branch, BRLT must NOT branch!
        emit16(bin, op_ldi(16, F_N));
        emit16(bin, op_out(SREG, 16));
        emit16(bin, op_brge(1));        // taken -> skips r19=0xDD
        emit16(bin, op_ldi(19, 0xDDu)); // skipped
        emit16(bin, op_brlt(1));        // NOT taken
        emit16(bin, op_ldi(20, 0x22u)); // executed
        emit16(bin, op_rjmp(-1));       // halt

        atmega32 interp, jit_mcu;
        interp.init();
        jit_mcu.init();
        interp.flash_bytes(bin.data(), bin.size());
        jit_mcu.flash_bytes(bin.data(), bin.size());

        uint64_t ran = jit_mcu.step_jit(40);
        for (uint64_t i = 0; i < ran; ++i) interp.step();

        CHECK_EQ(interp.cpu()->get_reg(17), 0x00u);
        CHECK_EQ(interp.cpu()->get_reg(18), 0x11u);
        CHECK_EQ(interp.cpu()->get_reg(19), 0x00u);
        CHECK_EQ(interp.cpu()->get_reg(20), 0x22u);
        if (vjit::is_supported()) {
            compare_mcu_state(interp, jit_mcu, "brge_brlt_s_flag_direct");
        }
    }

    // 2. Unassigned opcodes in 0x90xx / 0x92xx space must be reported as unknown (not execute LD/ST!)
    {
        atmega32 mcu;
        mcu.init();
        std::vector<uint8_t> bin;
        emit16(bin, op_ldi(28, 0x40u)); // YL = 0x40
        emit16(bin, op_ldi(29, 0x01u)); // YH = 0x01
        emit16(bin, op_ldi(30, 0x50u)); // ZL = 0x50
        emit16(bin, op_ldi(31, 0x01u)); // ZH = 0x01
        // 6 unassigned AVR opcodes that previously over-matched LDY/LDZ/STD masks:
        emit16(bin, 0x9203u);
        emit16(bin, 0x9208u);
        emit16(bin, 0x920Bu);
        emit16(bin, 0x9003u);
        emit16(bin, 0x9008u);
        emit16(bin, 0x900Bu);
        mcu.flash_bytes(bin.data(), bin.size());
        for (int i = 0; i < 10; ++i) mcu.step();
        CHECK_EQ(mcu.cpu()->get_unknown_opcode_count(), 6u);
        CHECK_EQ(mcu.cpu()->get_reg(28), 0x40u); // Y untouched
        CHECK_EQ(mcu.cpu()->get_reg(30), 0x50u); // Z untouched
    }

    // 3. PUSH with SP == 0x005D (SPL aliasing slow path): must store to 0x5D and leave SP = 0x005C!
    if (vjit::is_supported()) {
        std::vector<uint8_t> bin;
        emit16(bin, op_ldi(16, 0x5Du));
        emit16(bin, op_out(SPL, 16));
        emit16(bin, op_ldi(16, 0x00u));
        emit16(bin, op_out(SPH, 16));
        emit16(bin, op_ldi(17, 0xAAu));
        emit16(bin, op_push(17));       // writes 0xAA to SPL (0x5D), then sets SP = 0x005D - 1 = 0x005C!
        emit16(bin, op_rjmp(-1));

        atmega32 interp, jit_mcu;
        interp.init();
        jit_mcu.init();
        interp.flash_bytes(bin.data(), bin.size());
        jit_mcu.flash_bytes(bin.data(), bin.size());

        uint64_t ran = jit_mcu.step_jit(20);
        for (uint64_t i = 0; i < ran; ++i) interp.step();

        CHECK_EQ(interp.cpu()->get_sp(), 0x005Cu);
        compare_mcu_state(interp, jit_mcu, "push_sp_0x5d_aliasing");
    }

    // 4. Re-flashing a smaller binary must clear stale Flash words
    {
        atmega32 mcu;
        mcu.init();
        std::vector<uint8_t> big(64, 0xFFu);
        mcu.flash_bytes(big.data(), big.size());
        CHECK_EQ(mcu.cpu()->fetch_flash_word(15), 0xFFFFu);

        std::vector<uint8_t> small;
        emit16(small, op_ldi(16, 0x42u));
        mcu.flash_bytes(small.data(), small.size());
        CHECK_EQ(mcu.cpu()->fetch_flash_word(0), op_ldi(16, 0x42u));
        CHECK_EQ(mcu.cpu()->fetch_flash_word(1), 0x0000u);
        CHECK_EQ(mcu.cpu()->fetch_flash_word(15), 0x0000u);
    }

    // 5. atmega32::init() idempotency & disconnect_pins() safety (zero UAF after SignalNets destroyed)
    {
        atmega32 mcu;
        mcu.init();
        mcu.init(); // Must be a safe no-op without leaking!
        {
            atmegavm::SignalNet nets[8];
            atmegavm::Atmega32Pins pins{};
            for (int i = 0; i < 8; ++i) pins.port_d[i] = &nets[i];
            mcu.connect_pins(pins);
            mcu.disconnect_pins();
        } // `nets` destroyed here!
        std::vector<uint8_t> bin;
        emit16(bin, op_ldi(16, 0xFFu));
        emit16(bin, op_out(portx::DDRD, 16));
        emit16(bin, op_out(portx::PORTD, 16));
        mcu.flash_bytes(bin.data(), bin.size());
        mcu.step(); mcu.step(); mcu.step();
        CHECK_EQ(mcu.port_d()->port_value(), 0xFFu);
    }

    // 6. Malformed & deeply nested JSON board configs must fail gracefully without stack overflow
    {
        atmegavm::BoardConfig cfg;
        std::string err;
        std::string deep_arr(256, '[');
        deep_arr.append(256, ']');
        CHECK(!atmegavm::load_board_config_from_string(deep_arr, cfg, err));
        CHECK(!err.empty());

        std::string deep_obj;
        for (int i = 0; i < 128; ++i) deep_obj += "{\"a\":";
        deep_obj += "0";
        for (int i = 0; i < 128; ++i) deep_obj += "}";
        err.clear();
        CHECK(!atmegavm::load_board_config_from_string(deep_obj, cfg, err));
        CHECK(!err.empty());

        for (const char *bad : {
                 "", "   ", "null", "[]", "{}", "{\"components\":123}",
                 "{\"components\":[{\"type\":\"unknown\"}]}",
                 "{\"components\":[{\"type\":\"led\",\"pin\":\"PZ9\"}]}",
                 "{\"components\":[{\"type\":\"poti\",\"pin\":\"PB0\"}]}",
                 "{\"name\":\"unterminated", "{\"a\":1, \"b\": /* unclosed",
                 "{\"components\":[]} /* ", "{\"components\":[]}/*",
                 "{\"components\":[{\"type\":\"poti\",\"pin\":\"PA0\",\"initial\":1e999}]}"}) {
            err.clear();
            CHECK(!atmegavm::load_board_config_from_string(bad, cfg, err));
            CHECK(!err.empty());
        }

        // Huge finite JSON number must clamp safely without float-cast-overflow UB!
        err.clear();
        CHECK(atmegavm::load_board_config_from_string(
            "{\"components\":[{\"type\":\"poti\",\"pin\":\"PA0\",\"initial\":1e30}]}", cfg, err));
        CHECK_EQ(cfg.analogs.size(), 1u);
        CHECK_EQ(cfg.analogs[0].initial_pct, 100);
    }

    // 8. LDD Y+0 aliasing SREG (0x005F) in DFE block & hot self-loop (Interpreter vs JIT!)
    if (vjit::is_supported()) {
        std::vector<uint8_t> bin;
        emit16(bin, op_ldi(28, 0x5Fu)); // YL = 0x5F (SREG!)
        emit16(bin, op_ldi(29, 0x00u)); // YH = 0x00
        emit16(bin, op_ldi(16, 0xFFu));
        emit16(bin, op_ldi(17, 0x01u));
        emit16(bin, op_add(16, 17));    // sets Z=1, C=1, H=1 (must NOT be elided before LDD!)
        emit16(bin, op_ldd_y(18, 0u));  // reads SREG via Y+0!
        emit16(bin, op_sub(16, 17));    // overwrites flags after LDD
        // Self-loop reading SREG via Y+0 across back-edge of SBIW:
        emit16(bin, op_ldi(24, 0x05u));
        emit16(bin, op_ldi(25, 0x00u));
        emit16(bin, op_ldi(19, 0x00u));
        // word 10:
        emit16(bin, op_ldd_y(20, 0u));  // reads live SREG from previous iteration's SBIW!
        emit16(bin, op_add(19, 20));
        emit16(bin, op_sbiw(24, 1u));
        emit16(bin, op_brne(-4));       // back to word 10
        emit16(bin, op_rjmp(-1));       // halt

        atmega32 interp, jit_mcu;
        interp.init();
        jit_mcu.init();
        interp.flash_bytes(bin.data(), bin.size());
        jit_mcu.flash_bytes(bin.data(), bin.size());

        uint64_t ran = jit_mcu.step_jit(60);
        for (uint64_t i = 0; i < ran; ++i) interp.step();
        compare_mcu_state(interp, jit_mcu, "ldd_sreg_0x5f_aliasing_self_loop");
    }

    // 9. New AVR opcodes (SWAP, BSET/BCLR, BST/BLD, MULS, BRMI/BRVS/BRVC/BRTS/BRTC, IJMP/ICALL/RETI, SLEEP/WDR)
    {
        std::vector<uint8_t> bin;
        emit16(bin, op_ldi(16, 0x5Fu)); emit16(bin, op_out(SPL, 16)); // word 0,1
        emit16(bin, op_ldi(16, 0x08u)); emit16(bin, op_out(SPH, 16)); // word 2,3
        // SWAP + MULS
        emit16(bin, op_ldi(16, 0xA5u)); // word 4
        emit16(bin, op_swap(16));       // word 5 -> 0x5A
        emit16(bin, op_ldi(17, 0xFBu)); // word 6 (-5)
        emit16(bin, op_ldi(18, 0x07u)); // word 7 (+7)
        emit16(bin, op_muls(17, 18));   // word 8 -> -35 = 0xFFDD in R1:R0, C=1, Z=0
        // BST / BLD + BRTS / BRTC + BSET / BCLR
        emit16(bin, op_bclr(7));        // word 9: CLI
        emit16(bin, op_bst(16, 6));     // word 10: bit 6 of 0x5A is 1 -> T=1
        emit16(bin, op_ldi(19, 0x00u)); // word 11
        emit16(bin, op_bld(19, 2));     // word 12 -> r19 = 0x04
        emit16(bin, op_brts(1));        // word 13 -> taken (T=1), skips word 14
        emit16(bin, op_ldi(19, 0xEEu)); // word 14 (skipped)
        emit16(bin, op_bclr(6));        // word 15: CLT (T=0)
        emit16(bin, op_brtc(1));        // word 16 -> taken (T=0), skips word 17
        emit16(bin, op_ldi(19, 0xDDu)); // word 17 (skipped)
        // Fused ADD + BRVS and SUBI + BRMI
        emit16(bin, op_ldi(20, 0x7Fu)); // word 18
        emit16(bin, op_ldi(21, 0x01u)); // word 19
        emit16(bin, op_add(20, 21));    // word 20 -> 0x80 (V=1, N=1)
        emit16(bin, op_brvs(1));        // word 21 -> taken!
        emit16(bin, op_ldi(19, 0xCCu)); // word 22 (skipped)
        emit16(bin, op_subi(21, 0x05u));// word 23 -> -4 (N=1)
        emit16(bin, op_brmi(1));        // word 24 -> taken!
        emit16(bin, op_ldi(19, 0xBBu)); // word 25 (skipped)
        // SLEEP + WDR + ICALL -> RETI (sets I=1!) + IJMP
        emit16(bin, op_sleep());        // word 26
        emit16(bin, op_wdr());          // word 27
        emit16(bin, op_ldi(30, 34u));   // word 28: Z = 34 (subroutine)
        emit16(bin, op_ldi(31, 0u));    // word 29
        emit16(bin, op_icall());        // word 30 -> calls word 34, returns to word 31 with I=1
        emit16(bin, op_ldi(30, 36u));   // word 31: Z = 36 (halt)
        emit16(bin, op_ijmp());         // word 32 -> jumps to word 36
        emit16(bin, op_ldi(19, 0xAAu)); // word 33 (skipped)
        // word 34: subroutine
        emit16(bin, op_ldi(22, 0x77u)); // word 34
        emit16(bin, op_reti());         // word 35 -> returns to word 31 and sets SREG.I=1!
        // word 36: halt
        emit16(bin, op_rjmp(-1));       // word 36

        atmega32 interp, jit_mcu;
        interp.init();
        jit_mcu.init();
        interp.flash_bytes(bin.data(), bin.size());
        jit_mcu.flash_bytes(bin.data(), bin.size());

        uint64_t ran = jit_mcu.step_jit(60);
        for (uint64_t i = 0; i < ran; ++i) interp.step();

        CHECK_EQ(interp.cpu()->get_reg(16), 0x5Au);
        CHECK_EQ(interp.cpu()->get_reg(0), 0xDDu);
        CHECK_EQ(interp.cpu()->get_reg(1), 0xFFu);
        CHECK_EQ(interp.cpu()->get_reg(19), 0x04u);
        CHECK_EQ(interp.cpu()->get_reg(22), 0x77u);
        CHECK_EQ(interp.cpu()->get_sreg() & 0x80u, 0x80u); // RETI set SREG.I!
        CHECK_EQ(interp.cpu()->get_pc(), 36u);
        CHECK_EQ(interp.cpu()->get_unknown_opcode_count(), 0u);
        if (vjit::is_supported()) {
            compare_mcu_state(interp, jit_mcu, "new_avr_opcodes_parity");
        }
    }

    // 7. Large dynamic custom board (>64 LEDs, 6x 7-Seg, 6 Buttons, 5 Analogs): zero token collision / OOB render
    {
        atmegavm::BoardConfig big;
        big.name = "Stress Board";
        big.description = "80 LEDs + 6x7-Seg + 6 Buttons + 5 ADC";
        for (int i = 0; i < 80; ++i) {
            big.leds.push_back({"L" + std::to_string(i),
                                atmegavm::PinRef::gpio(atmegavm::PinRef::Kind::PC, static_cast<uint8_t>(i & 7)),
                                /*active_low=*/false, 0x22, 0xC5, 0x5E});
        }
        for (int i = 0; i < 6; ++i) {
            atmegavm::Seg7Spec s;
            s.label = "D" + std::to_string(i);
            s.common_anode = false;
            s.enable_pin = atmegavm::PinRef::vcc();
            for (uint8_t b = 0; b < 8; ++b) s.segments[b] = atmegavm::PinRef::gpio(atmegavm::PinRef::Kind::PB, b);
            big.seg7s.push_back(s);
        }
        for (int i = 0; i < 6; ++i) {
            big.buttons.push_back({"B" + std::to_string(i),
                                   atmegavm::PinRef::gpio(atmegavm::PinRef::Kind::PD, static_cast<uint8_t>(i)),
                                   (i & 1) ? atmegavm::PullMode::Down : atmegavm::PullMode::Up,
                                   (i >= 3), (i & 1) != 0, static_cast<char>('1' + i)});
        }
        for (int i = 0; i < 5; ++i) {
            big.analogs.push_back({"A" + std::to_string(i),
                                   atmegavm::PinRef::gpio(atmegavm::PinRef::Kind::PA, static_cast<uint8_t>(i)),
                                   i * 20});
        }

        SpicboardUi ui;
        ui.apply_board_config(big, /*mark_explicit=*/true);
        CHECK_EQ(ui.led_count(), 80u);
        CHECK_EQ(ui.seg7_count(), 6u);
        ui.tick_frame();
        // Switch back to SPiCboard to verify clean teardown of all 90+ SignalNet tokens
        ui.load_board_spec("spicboard");
        CHECK_EQ(ui.led_count(), 8u);
        CHECK_EQ(ui.seg7_count(), 2u);
    }
}

void test_jit_differential_fuzzer() {
    if (!vjit::is_supported()) {
        return;
    }

    uint64_t rng_state = 0x1337C0DE20260401ULL;
    auto next_u32 = [&]() -> uint32_t {
        rng_state ^= rng_state << 13u;
        rng_state ^= rng_state >> 7u;
        rng_state ^= rng_state << 17u;
        return static_cast<uint32_t>(rng_state);
    };

    auto encode_ldd_z = [](uint8_t d, uint8_t q) -> uint16_t {
        return static_cast<uint16_t>(0x8000u | ((q & 0x20u) << 8u) | ((q & 0x18u) << 7u) | ((d & 0x1Fu) << 4u) | (q & 0x07u));
    };
    auto encode_std_z = [](uint8_t q, uint8_t r) -> uint16_t {
        return static_cast<uint16_t>(0x8200u | ((q & 0x20u) << 8u) | ((q & 0x18u) << 7u) | ((r & 0x1Fu) << 4u) | (q & 0x07u));
    };

    int fuzz_ok = 0;
    constexpr int kNumPrograms = 250;

    for (int prog = 0; prog < kNumPrograms; ++prog) {
        std::vector<uint8_t> bin;
        const bool is_loop_prog = (prog % 3 == 0);

        // Random initial SP: 80% normal SRAM stack (0x07C0..0x085F), 20% low/aliasing SP (0x005C..0x0064)
        uint16_t init_sp = (next_u32() % 5u == 0u)
                               ? static_cast<uint16_t>(0x005Cu + (next_u32() % 9u))
                               : static_cast<uint16_t>(0x07C0u + (next_u32() % 160u));
        // Random Y & Z pointers: SRAM, register-file aliasing (0x00..0x17), AND SP/SREG aliasing (0x5C..0x60)!
        uint32_t y_mode = next_u32() % 5u;
        uint16_t init_y = (y_mode == 0u) ? static_cast<uint16_t>(next_u32() % 0x18u)
                        : (y_mode == 1u) ? static_cast<uint16_t>(0x005Cu + (next_u32() % 5u))
                                         : static_cast<uint16_t>(0x0100u + (next_u32() % 0x140u));
        uint32_t z_mode = next_u32() % 5u;
        uint16_t init_z = (z_mode == 0u) ? static_cast<uint16_t>(next_u32() % 0x18u)
                        : (z_mode == 1u) ? static_cast<uint16_t>(0x005Cu + (next_u32() % 5u))
                                         : static_cast<uint16_t>(0x0100u + (next_u32() % 0x140u));

        // Emit randomized instruction sequence (keeping loop counter r25:r24 clean if self-loop mode)
        const int body_len = is_loop_prog ? (3 + static_cast<int>(next_u32() % 10u))
                                          : (18 + static_cast<int>(next_u32() % 28u));

        auto pick_reg = [&](bool hi_only, bool avoid_loop_ctr) -> uint8_t {
            for (int tries = 0; tries < 16; ++tries) {
                uint8_t r = hi_only ? static_cast<uint8_t>(16u + (next_u32() % 16u))
                                    : static_cast<uint8_t>(next_u32() % 32u);
                if (avoid_loop_ctr && (r == 24u || r == 25u || r == 28u || r == 29u || r == 30u || r == 31u)) {
                    continue;
                }
                return r;
            }
            return 16u;
        };

        auto emit_random_alu_or_mem = [&](bool avoid_ctr, bool allow_fallback) {
            uint32_t kind = next_u32() % (allow_fallback ? 40u : 28u);
            uint8_t d = pick_reg(false, avoid_ctr);
            uint8_t r = pick_reg(false, false);
            uint8_t dh = pick_reg(true, avoid_ctr);
            uint8_t k = static_cast<uint8_t>(next_u32() & 0xFFu);
            static constexpr uint8_t kWordPairs[4] = {24u, 26u, 28u, 30u};
            uint8_t wp = avoid_ctr ? 26u : kWordPairs[next_u32() % 4u];
            uint8_t wk = static_cast<uint8_t>(next_u32() & 0x3Fu);

            switch (kind) {
                case 0:  emit16(bin, op_nop()); break;
                case 1:  emit16(bin, op_ldi(dh, k)); break;
                case 2:  emit16(bin, op_mov(d, r)); break;
                case 3:  emit16(bin, op_movw(static_cast<uint8_t>(d & 0x1Eu), static_cast<uint8_t>(r & 0x1Eu))); break;
                case 4:  emit16(bin, op_add(d, r)); break;
                case 5:  emit16(bin, op_adc(d, r)); break;
                case 6:  emit16(bin, op_sub(d, r)); break;
                case 7:  emit16(bin, op_subi(dh, k)); break;
                case 8:  emit16(bin, op_sbc(d, r)); break;
                case 9:  emit16(bin, op_sbci(dh, k)); break;
                case 10: emit16(bin, op_adiw(wp, wk)); break;
                case 11: emit16(bin, op_sbiw(wp, wk)); break;
                case 12: emit16(bin, op_inc(d)); break;
                case 13: emit16(bin, op_dec(d)); break;
                case 14: emit16(bin, op_and(d, r)); break;
                case 15: emit16(bin, op_andi(dh, k)); break;
                case 16: emit16(bin, op_or(d, r)); break;
                case 17: emit16(bin, op_ori(dh, k)); break;
                case 18: emit16(bin, op_eor(d, r)); break;
                case 19: emit16(bin, op_cp(d, r)); break;
                case 20: emit16(bin, op_cpi(dh, k)); break;
                case 21: emit16(bin, op_cpc(d, r)); break;
                case 22: emit16(bin, op_com(d)); break;
                case 23: emit16(bin, op_neg(d)); break;
                case 24: emit16(bin, op_lsr(d)); break;
                case 25: emit16(bin, op_asr(d)); break;
                case 26: emit16(bin, op_ror(d)); break;
                case 27: {
                    uint8_t q = static_cast<uint8_t>(next_u32() % 8u);
                    uint32_t m = next_u32() % 6u;
                    if (m == 0u) emit16(bin, op_ldd_y(d, q));
                    else if (m == 1u) emit16(bin, op_std_y(q, r));
                    else if (m == 2u) emit16(bin, encode_ldd_z(d, q));
                    else if (m == 3u) emit16(bin, encode_std_z(q, r));
                    else if (m == 4u) emit16(bin, op_push(r));
                    else              emit16(bin, op_pop(d));
                    break;
                }
                case 28: emit16(bin, op_mul(d, r)); break;
                case 29: emit16(bin, op_in(d, SREG)); break;
                case 30: emit16(bin, op_out(SREG, r)); break;
                case 31: emit16(bin, op_cpse(d, r)); emit16(bin, op_inc(dh)); break;
                case 32: emit16(bin, op_sbrs(r, static_cast<uint8_t>(next_u32() & 7u))); emit16(bin, op_dec(dh)); break;
                case 33: emit16(bin, op_sbrc(r, static_cast<uint8_t>(next_u32() & 7u))); emit16(bin, op_inc(dh)); break;
                case 34: emit16(bin, op_swap(d)); break;
                case 35: emit16(bin, op_bset(static_cast<uint8_t>(next_u32() & 7u))); break;
                case 36: emit16(bin, op_bclr(static_cast<uint8_t>(next_u32() & 7u))); break;
                case 37: emit16(bin, op_bst(r, static_cast<uint8_t>(next_u32() & 7u))); break;
                case 38: emit16(bin, op_bld(d, static_cast<uint8_t>(next_u32() & 7u))); break;
                case 39: emit16(bin, op_muls(dh, pick_reg(true, false))); break;
                default: emit16(bin, op_nop()); break;
            }
        };

        if (is_loop_prog) {
            // Setup loop counter r25:r24 = 2..14, then hot self-loop body + fused tail branch!
            emit16(bin, op_ldi(24, static_cast<uint8_t>(2u + (next_u32() % 13u))));
            emit16(bin, op_ldi(25, 0u));
            uint16_t loop_start = static_cast<uint16_t>(bin.size() / 2u);
            for (int i = 0; i < body_len; ++i) {
                emit_random_alu_or_mem(/*avoid_ctr=*/true, /*allow_fallback=*/false);
            }
            emit16(bin, op_sbiw(24, 1u));
            int8_t back_off = static_cast<int8_t>(static_cast<int16_t>(loop_start) - static_cast<int16_t>(bin.size() / 2u) - 1);
            emit16(bin, op_brne(back_off));
            emit16(bin, op_rjmp(-1));
        } else {
            for (int i = 0; i < body_len; ++i) {
                // Sprinkle forward conditional branches & carry-chain pairs
                uint32_t roll = next_u32() % 12u;
                if (roll == 0u && i + 3 < body_len) {
                    int8_t fwd = static_cast<int8_t>(1 + (next_u32() % 3u));
                    switch (next_u32() % 12u) {
                        case 0:  emit16(bin, op_breq(fwd)); break;
                        case 1:  emit16(bin, op_brne(fwd)); break;
                        case 2:  emit16(bin, op_brcs(fwd)); break;
                        case 3:  emit16(bin, op_brcc(fwd)); break;
                        case 4:  emit16(bin, op_brpl(fwd)); break;
                        case 5:  emit16(bin, op_brlt(fwd)); break;
                        case 6:  emit16(bin, op_brge(fwd)); break;
                        case 7:  emit16(bin, op_brmi(fwd)); break;
                        case 8:  emit16(bin, op_brvs(fwd)); break;
                        case 9:  emit16(bin, op_brvc(fwd)); break;
                        case 10: emit16(bin, op_brts(fwd)); break;
                        default: emit16(bin, op_brtc(fwd)); break;
                    }
                } else {
                    emit_random_alu_or_mem(/*avoid_ctr=*/false, /*allow_fallback=*/true);
                }
            }
            emit16(bin, op_rjmp(-1)); // Halt loop at end
        }

        // Seed IDENTICAL random initial state (R0..R31, SREG, SP, SRAM) into Interpreter and JIT!
        uint8_t init_regs[32];
        for (int r = 0; r < 32; ++r) init_regs[r] = static_cast<uint8_t>(next_u32() & 0xFFu);
        init_regs[28] = static_cast<uint8_t>(init_y & 0xFFu);
        init_regs[29] = static_cast<uint8_t>((init_y >> 8u) & 0xFFu);
        init_regs[30] = static_cast<uint8_t>(init_z & 0xFFu);
        init_regs[31] = static_cast<uint8_t>((init_z >> 8u) & 0xFFu);
        uint8_t init_sreg = static_cast<uint8_t>(next_u32() & 0xFFu);

        int32_t budgets[2] = {
            static_cast<int32_t>(5 + (next_u32() % 23u)),
            static_cast<int32_t>(80 + (next_u32() % 180u))
        };

        for (int32_t budget : budgets) {
            atmega32 interp, jit_mcu;
            interp.init();
            jit_mcu.init();

            // Pre-fill SRAM [0x0100..0x0260] with deterministic pattern
            for (uint16_t a = 0x0100u; a < 0x0260u; ++a) {
                uint8_t v = static_cast<uint8_t>((a * 37u + static_cast<uint16_t>(prog)) & 0xFFu);
                interp.cpu()->write_data_byte(a, v);
                jit_mcu.cpu()->write_data_byte(a, v);
            }
            for (uint8_t r = 0; r < 32u; ++r) {
                interp.cpu()->set_reg(r, init_regs[r]);
                jit_mcu.cpu()->set_reg(r, init_regs[r]);
            }
            interp.cpu()->set_sreg(init_sreg);
            jit_mcu.cpu()->set_sreg(init_sreg);
            interp.cpu()->set_sp(init_sp);
            jit_mcu.cpu()->set_sp(init_sp);

            interp.flash_bytes(bin.data(), bin.size());
            jit_mcu.flash_bytes(bin.data(), bin.size());

            uint64_t ran = jit_mcu.step_jit(budget);
            for (uint64_t s = 0; s < ran; ++s) {
                interp.step();
            }

            bool ok = (jit_mcu.cpu()->get_pc() == interp.cpu()->get_pc()) &&
                      (jit_mcu.cpu()->get_sp() == interp.cpu()->get_sp()) &&
                      (jit_mcu.cpu()->get_sreg() == interp.cpu()->get_sreg()) &&
                      (std::memcmp(jit_mcu.cpu()->ram_base(), interp.cpu()->ram_base(), DATA_SPACE_SIZE) == 0);
            if (!ok) {
                fprintf(stderr, "FUZZ FAIL prog=%d (loop=%d) budget=%d ran=%llu: "
                                "PC jit=0x%04x int=0x%04x, SP jit=0x%04x int=0x%04x, SREG jit=0x%02x int=0x%02x\n",
                        prog, is_loop_prog ? 1 : 0, budget, static_cast<unsigned long long>(ran),
                        jit_mcu.cpu()->get_pc(), interp.cpu()->get_pc(),
                        jit_mcu.cpu()->get_sp(), interp.cpu()->get_sp(),
                        jit_mcu.cpu()->get_sreg(), interp.cpu()->get_sreg());
                for (uint16_t a = 0; a < DATA_SPACE_SIZE; ++a) {
                    if (jit_mcu.cpu()->ram_base()[a] != interp.cpu()->ram_base()[a]) {
                        fprintf(stderr, "  first ram diff at 0x%04x: jit=0x%02x int=0x%02x\n",
                                a, jit_mcu.cpu()->ram_base()[a], interp.cpu()->ram_base()[a]);
                        break;
                    }
                }
                g_failed++;
                return;
            }
            fuzz_ok++;
        }
    }
    CHECK_EQ(fuzz_ok, kNumPrograms * 2);
}

void test_firmware_loader_elf_and_hex() {
    auto wr16 = [](std::vector<uint8_t> &b, size_t off, uint16_t v) {
        b[off] = static_cast<uint8_t>(v & 0xFFu);
        b[off + 1] = static_cast<uint8_t>((v >> 8u) & 0xFFu);
    };
    auto wr32 = [](std::vector<uint8_t> &b, size_t off, uint32_t v) {
        for (int i = 0; i < 4; ++i) b[off + i] = static_cast<uint8_t>((v >> (i * 8)) & 0xFFu);
    };
    auto make_elf = [&](uint16_t e_machine, uint32_t data_vaddr) {
        // ELF32 header (52 B) + 2 PT_LOAD program headers (64 B) + 4 B .text + 2 B .data
        std::vector<uint8_t> e(128u, 0u);
        e[0] = 0x7Fu; e[1] = 'E'; e[2] = 'L'; e[3] = 'F';
        e[4] = 1u; e[5] = 1u; e[6] = 1u; // ELF32 LE
        wr16(e, 16, 2u);                 // ET_EXEC
        wr16(e, 18, e_machine);
        wr32(e, 20, 1u);
        wr32(e, 28, 52u);                // e_phoff
        wr16(e, 40, 52u);                // e_ehsize
        wr16(e, 42, 32u);                // e_phentsize
        wr16(e, 44, 2u);                 // e_phnum
        // PH0: .text at offset 116, paddr 0x0000, size 4
        wr32(e, 52 + 0, 1u); wr32(e, 52 + 4, 116u); wr32(e, 52 + 8, 0u);
        wr32(e, 52 + 12, 0u); wr32(e, 52 + 16, 4u); wr32(e, 52 + 20, 4u);
        // PH1: .data at offset 120, vaddr data_vaddr, paddr (LMA) 0x0004, size 2
        wr32(e, 84 + 0, 1u); wr32(e, 84 + 4, 120u); wr32(e, 84 + 8, data_vaddr);
        wr32(e, 84 + 12, 4u); wr32(e, 84 + 16, 2u); wr32(e, 84 + 20, 2u);
        e[116] = 0x12u; e[117] = 0x34u; e[118] = 0x56u; e[119] = 0x78u;
        e[120] = 0xAAu; e[121] = 0x55u;
        return e;
    };

    atmegavm::LoadedFirmware fw;
    std::string err;
    auto e328 = make_elf(83u, 0x00800100u);
    CHECK(atmegavm::load_firmware_bytes(e328.data(), e328.size(), "a.elf", fw, err));
    CHECK(fw.format == "elf");
    CHECK(fw.has_detected_mcu && fw.detected_mcu == McuModel::ATmega328PB);
    CHECK_EQ(fw.flash.size(), 6u);
    if (fw.flash.size() == 6u) {
        CHECK_EQ(fw.flash[0], 0x12u);
        CHECK_EQ(fw.flash[4], 0xAAu);
        CHECK_EQ(fw.flash[5], 0x55u);
    }

    auto e32 = make_elf(83u, 0x00800060u);
    CHECK(atmegavm::load_firmware_bytes(e32.data(), e32.size(), "b.elf", fw, err));
    CHECK(fw.has_detected_mcu && fw.detected_mcu == McuModel::ATmega32);

    auto ex64 = make_elf(62u, 0x00800100u);
    CHECK(!atmegavm::load_firmware_bytes(ex64.data(), ex64.size(), "bad.elf", fw, err));

    // Intel HEX valid & bad checksum (04+00+00+00+DE+AD+BE+EF = 0x33C -> -0x3C = 0xC4)
    const std::string hex_ok = ":04000000DEADBEEFC4\n:00000001FF\n";
    CHECK(atmegavm::load_firmware_bytes(reinterpret_cast<const uint8_t *>(hex_ok.data()),
                                        hex_ok.size(), "ok.hex", fw, err));
    CHECK(fw.format == "hex");
    CHECK_EQ(fw.flash.size(), 4u);
    if (fw.flash.size() == 4u) {
        CHECK_EQ(fw.flash[0], 0xDEu);
        CHECK_EQ(fw.flash[3], 0xEFu);
    }

    const std::string hex_bad = ":04000000DEADBEEF00\n:00000001FF\n";
    CHECK(!atmegavm::load_firmware_bytes(reinterpret_cast<const uint8_t *>(hex_bad.data()),
                                         hex_bad.size(), "bad.hex", fw, err));
}

void test_atmega328pb_io_ports_and_mulsu() {
    atmega32 mcu(McuModel::ATmega328PB);
    mcu.init();
    CHECK(mcu.is_328pb());
    CHECK_EQ(mcu.default_clock_hz(), 16000000u);
    CHECK_EQ(mcu.cpu()->get_sp(), 0x08FFu);
    CHECK_EQ(mcu.cpu()->sram_start(), 0x0100u);
    CHECK_EQ(mcu.cpu()->data_space_size(), 0x0900u);

    // Hi-Z pin (DDR=0, PORT=0) and weak pull-up (DDR=0, PORT=1) must not report strong drive
    CHECK_EQ(mcu.port_d()->driven_high_mask(), 0x00u);
    CHECK_EQ(mcu.port_d()->driven_low_mask(), 0x00u);

    std::vector<uint8_t> bin;
    // Weak pull-up on PD4 (DDRD=0, PORTD=0x10) -> still not strongly driven
    emit16(bin, op_ldi(16, 0x10u));
    emit16(bin, op_out(portx::PORTD_328, 16));
    // Strong LOW on PD6, strong HIGH on PD5 (DDRD=0x60, PORTD=0x20)
    emit16(bin, op_ldi(16, 0x60u));
    emit16(bin, op_out(portx::DDRD_328, 16));
    emit16(bin, op_ldi(16, 0x20u));
    emit16(bin, op_out(portx::PORTD_328, 16));
    // PINB write-to-toggle: DDRB=0x03, PORTB=0x01, write PINB=0x03 -> PORTB becomes 0x02
    emit16(bin, op_ldi(16, 0x03u));
    emit16(bin, op_out(portx::DDRB_328, 16));
    emit16(bin, op_ldi(17, 0x01u));
    emit16(bin, op_out(portx::PORTB_328, 17));
    emit16(bin, op_out(portx::PINB_328, 16));
    // PORTE write/read
    emit16(bin, op_ldi(16, 0x0Fu));
    emit16(bin, op_out(portx::DDRE_328, 16));
    emit16(bin, op_ldi(16, 0x0Au));
    emit16(bin, op_out(portx::PORTE_328, 16));
    // MULSU r16, r17: (-2) * 3 = -6 = 0xFFFA, C=1, Z=0 (opcode 0x0301)
    emit16(bin, op_ldi(16, 0xFEu));
    emit16(bin, op_ldi(17, 0x03u));
    emit16(bin, 0x0301u);
    emit16(bin, op_movw(18, 0));
    emit16(bin, op_in(20, SREG));
    // FMUL r16, r17: 0x80 * 0x02 = 0x0100 << 1 = 0x0200, C=0, Z=0 (opcode 0x0309)
    emit16(bin, op_ldi(16, 0x80u));
    emit16(bin, op_ldi(17, 0x02u));
    emit16(bin, 0x0309u);
    emit16(bin, op_movw(22, 0));
    // FMULS r16, r17: (-64) * 2 = -128 << 1 = -256 = 0xFF00 (opcode 0x0381)
    emit16(bin, op_ldi(16, 0xC0u));
    emit16(bin, op_ldi(17, 0x02u));
    emit16(bin, 0x0381u);
    emit16(bin, op_movw(24, 0));
    // FMULSU r16, r17: (-2) * 3 = -6 << 1 = -12 = 0xFFF4 (opcode 0x0389)
    emit16(bin, op_ldi(16, 0xFEu));
    emit16(bin, op_ldi(17, 0x03u));
    emit16(bin, 0x0389u);
    emit16(bin, op_rjmp(-1));

    mcu.flash_bytes(bin.data(), bin.size());
    mcu.step(); mcu.step(); // PORTD=0x10 weak pull-up
    CHECK_EQ(mcu.port_d()->driven_high_mask(), 0x00u);
    CHECK_EQ(mcu.port_d()->driven_low_mask(), 0x00u);
    for (int i = 0; i < 40; ++i) mcu.step();
    CHECK_EQ(mcu.cpu()->get_unknown_opcode_count(), 0u);
    CHECK_EQ(mcu.port_d()->driven_high_mask(), 0x20u);
    CHECK_EQ(mcu.port_d()->driven_low_mask(), 0x40u);
    CHECK_EQ(mcu.port_b()->port_value(), 0x02u);
    CHECK_EQ(mcu.port_e()->port_value(), 0x0Au);
    CHECK_EQ(static_cast<uint16_t>(mcu.cpu()->get_reg(18) | (mcu.cpu()->get_reg(19) << 8u)), 0xFFFAu);
    CHECK((mcu.cpu()->get_reg(20) & (F_C | F_Z)) == F_C);
    CHECK_EQ(static_cast<uint16_t>(mcu.cpu()->get_reg(22) | (mcu.cpu()->get_reg(23) << 8u)), 0x0200u);
    CHECK_EQ(static_cast<uint16_t>(mcu.cpu()->get_reg(24) | (mcu.cpu()->get_reg(25) << 8u)), 0xFF00u);
    CHECK_EQ(static_cast<uint16_t>(mcu.cpu()->get_reg(0) | (mcu.cpu()->get_reg(1) << 8u)), 0xFFF4u);

    // ATmega328PB SRAM [0x0100..0x08FF] & extended I/O [0x60..0xFF] parity: JIT vs Interpreter
    std::vector<uint8_t> pbin;
    emit16(pbin, op_ldi(16, 0x5Au));
    emit_sts(pbin, 0x006Eu, 16);     // TIMSK0 (extended I/O, NOT SRAM!)
    emit_sts(pbin, 0x0100u, 16);     // First SRAM byte on 328PB
    emit16(pbin, op_ldi(17, 0xA5u));
    emit_sts(pbin, 0x08F0u, 17);     // High SRAM byte (above ATmega32's 0x085F!)
    emit_lds(pbin, 18, 0x0100u);
    emit_lds(pbin, 19, 0x08F0u);
    emit_lds(pbin, 20, 0x006Eu);
    emit16(pbin, op_rjmp(-1));

    atmega32 mi(McuModel::ATmega328PB), mj(McuModel::ATmega328PB);
    mi.init(); mj.init();
    mi.flash_bytes(pbin.data(), pbin.size());
    mj.flash_bytes(pbin.data(), pbin.size());
    uint64_t ran = 0;
    uint16_t halt_pc = static_cast<uint16_t>(pbin.size() / 2u - 1u);
    while (mj.cpu()->get_pc() < halt_pc && ran < 30u) {
        ran += mj.step_jit(20);
    }
    for (uint64_t i = 0; i < ran; ++i) mi.step();
    CHECK_EQ(mj.cpu()->get_reg(18), 0x5Au);
    CHECK_EQ(mj.cpu()->get_reg(19), 0xA5u);
    CHECK_EQ(mj.cpu()->get_reg(18), mi.cpu()->get_reg(18));
    CHECK_EQ(mj.cpu()->get_reg(19), mi.cpu()->get_reg(19));
    CHECK_EQ(mj.cpu()->get_reg(20), mi.cpu()->get_reg(20));
}

void test_timers_irqs_sleep_and_sei_delay() {
    auto place_vec = [](std::vector<uint8_t> &bin, uint16_t vec_idx, uint16_t target_word) {
        size_t off = static_cast<size_t>(vec_idx) * 4u; // 2 words per vector
        uint16_t w0 = 0x940Cu;
        bin[off + 0] = static_cast<uint8_t>(w0 & 0xFFu);
        bin[off + 1] = static_cast<uint8_t>((w0 >> 8u) & 0xFFu);
        bin[off + 2] = static_cast<uint8_t>(target_word & 0xFFu);
        bin[off + 3] = static_cast<uint8_t>((target_word >> 8u) & 0xFFu);
    };
    auto append_at = [](std::vector<uint8_t> &bin, uint16_t word_addr, const std::vector<uint8_t> &code) {
        size_t off = static_cast<size_t>(word_addr) * 2u;
        if (bin.size() < off + code.size()) bin.resize(off + code.size(), 0u);
        std::memcpy(bin.data() + off, code.data(), code.size());
    };

    // 1. Timer0 OVF (prescaler 1024, vec 16), Timer2 OVF (prescaler 32, vec 9),
    //    Timer4 COMPA (16-bit CTC, OCR4A=0x00FF, vec 42), INT0 falling (vec 1), INT1 any edge (vec 2), SLEEP
    std::vector<uint8_t> bin(1024u, 0u);
    place_vec(bin, 0,  0x0080u); // RESET
    place_vec(bin, 1,  0x00C0u); // INT0 -> inc r20
    place_vec(bin, 2,  0x00C4u); // INT1 -> inc r21
    place_vec(bin, 9,  0x00C8u); // TIMER2_OVF -> inc r22
    place_vec(bin, 16, 0x00CCu); // TIMER0_OVF -> inc r23
    place_vec(bin, 42, 0x00D0u); // TIMER4_COMPA -> inc r24

    std::vector<uint8_t> isr;
    auto make_inc_isr = [&](uint8_t reg, uint16_t addr) {
        isr.clear();
        emit16(isr, op_inc(reg));
        emit16(isr, op_reti());
        append_at(bin, addr, isr);
    };
    make_inc_isr(20, 0x00C0u);
    make_inc_isr(21, 0x00C4u);
    make_inc_isr(22, 0x00C8u);
    make_inc_isr(23, 0x00CCu);
    make_inc_isr(24, 0x00D0u);

    std::vector<uint8_t> main_code;
    // INT0 falling (ISC01=1 -> 0x02), INT1 any edge (ISC10=1 -> 0x04) => EICRA=0x06, EIMSK=0x03
    emit16(main_code, op_ldi(16, 0x06u));
    emit_sts(main_code, 0x0069u, 16);
    emit16(main_code, op_ldi(16, 0x03u));
    emit16(main_code, op_out(0x1Du, 16));
    // Timer0 Normal, prescaler 1024 (TCCR0B=0x05), TIMSK0=0x01
    emit16(main_code, op_ldi(16, 0x01u));
    emit_sts(main_code, 0x006Eu, 16);
    emit16(main_code, op_ldi(16, 0x05u));
    emit16(main_code, op_out(0x25u, 16));
    // Timer2 Normal, prescaler 32 (TCCR2B=0x03), TIMSK2=0x01
    emit16(main_code, op_ldi(16, 0x01u));
    emit_sts(main_code, 0x0070u, 16);
    emit16(main_code, op_ldi(16, 0x03u));
    emit_sts(main_code, 0x00B1u, 16);
    // Timer4 CTC, OCR4A=0x01FF (512 cycles/IRQ), TCCR4B=WGM42|CS40=0x09, TIMSK4=OCIE4A=0x02
    emit16(main_code, op_ldi(16, 0x01u));
    emit_sts(main_code, 0x00A9u, 16); // OCR4AH
    emit16(main_code, op_ldi(16, 0xFFu));
    emit_sts(main_code, 0x00A8u, 16); // OCR4AL
    emit16(main_code, op_ldi(16, 0x02u));
    emit_sts(main_code, 0x0072u, 16); // TIMSK4
    emit16(main_code, op_ldi(16, 0x09u));
    emit_sts(main_code, 0x00A1u, 16); // TCCR4B
    // Enable SLEEP (SMCR=0x01), SEI, loop SLEEP forever
    emit16(main_code, op_ldi(16, 0x01u));
    emit16(main_code, op_out(0x33u, 16));
    emit16(main_code, op_bset(7)); // sei
    emit16(main_code, op_sleep());
    emit16(main_code, op_rjmp(-2));
    append_at(bin, 0x0080u, main_code);

    for (bool use_jit : {false, true}) {
        atmega32 mcu(McuModel::ATmega328PB);
        mcu.init();
        mcu.flash_bytes(bin.data(), bin.size());
        mcu.port_d()->set_bit(2, 1); // PD2 idle HIGH
        mcu.port_d()->set_bit(3, 1); // PD3 idle HIGH
        // Wait 300,000 cycles (~18.75 ms @ 16 MHz): T0 OVF every 262,144 cycles -> >=1
        mcu.run_cycles(300000u, use_jit);
        CHECK_EQ(mcu.cpu()->get_reg(23), 1u);
        CHECK(mcu.cpu()->get_reg(22) >= 35u && mcu.cpu()->get_reg(22) <= 37u); // 300000 / 8192 = 36.6
        CHECK(mcu.cpu()->get_reg(24) > 0u); // Timer4 COMPA fired repeatedly (wraps mod 256)
        // INT0 falling edge: HIGH->LOW fires once, LOW->HIGH does NOT fire
        mcu.port_d()->set_bit(2, 0);
        mcu.run_cycles(50u, use_jit);
        CHECK_EQ(mcu.cpu()->get_reg(20), 1u);
        mcu.port_d()->set_bit(2, 1);
        mcu.run_cycles(50u, use_jit);
        CHECK_EQ(mcu.cpu()->get_reg(20), 1u);
        // INT1 any edge: HIGH->LOW AND LOW->HIGH BOTH fire (a5 solaranlage short/long press!)
        mcu.port_d()->set_bit(3, 0);
        mcu.run_cycles(50u, use_jit);
        CHECK_EQ(mcu.cpu()->get_reg(21), 1u);
        mcu.port_d()->set_bit(3, 1);
        mcu.run_cycles(50u, use_jit);
        CHECK_EQ(mcu.cpu()->get_reg(21), 2u);
        CHECK(mcu.irq_count() > 600u);
    }

    // 2. SEI 1-instruction delay: `sei; sleep` MUST execute `sleep` before entering pending ISR
    std::vector<uint8_t> dbin(256u, 0u);
    place_vec(dbin, 0, 0x0020u);
    place_vec(dbin, 1, 0x0030u);
    std::vector<uint8_t> dmain;
    emit16(dmain, op_ldi(16, 0x02u)); emit_sts(dmain, 0x0069u, 16); // INT0 falling
    emit16(dmain, op_ldi(16, 0x01u)); emit16(dmain, op_out(0x1Du, 16)); // EIMSK=INT0
    emit16(dmain, op_out(0x33u, 16)); // SMCR.SE=1
    emit16(dmain, op_nop());          // trigger PD2 falling edge right here
    emit16(dmain, op_bset(7));        // sei (1-insn delay!)
    emit16(dmain, op_ldi(17, 0x42u)); // MUST execute before ISR!
    emit16(dmain, op_rjmp(-1));
    append_at(dbin, 0x0020u, dmain);
    isr.clear(); emit16(isr, op_inc(18)); emit16(isr, op_reti());
    append_at(dbin, 0x0030u, isr);

    atmega32 dm(McuModel::ATmega328PB);
    dm.init();
    dm.flash_bytes(dbin.data(), dbin.size());
    dm.port_d()->set_bit(2, 1);
    for (int i = 0; i < 7; ++i) dm.step(); // jmp 0x20 + 5 setup insns + nop
    dm.port_d()->set_bit(2, 0);            // latch INTF0 while I=0
    dm.step();                             // sei -> sets I=1 + irq_delay_=true
    CHECK(dm.cpu()->has_irq_delay());
    CHECK_EQ(dm.cpu()->get_reg(18), 0u);
    dm.step();                             // ldi r17, 0x42 executes BEFORE ISR!
    CHECK_EQ(dm.cpu()->get_reg(17), 0x42u);
    CHECK_EQ(dm.cpu()->get_reg(18), 0u);
    dm.step();                             // dispatch ISR -> PC = vec 1 (0x0002)
    dm.step();                             // jmp 0x0030
    dm.step();                             // inc r18
    CHECK_EQ(dm.cpu()->get_reg(18), 1u);
}

void test_spi_twi_oled_usart_adc_vcd_and_v3_ui() {
    atmega32 mcu(McuModel::ATmega328PB);
    atmegavm::SignalNet pc0("PC0");
    atmegavm::Atmega32Pins pins{};
    pins.port_c[0] = &pc0;
    mcu.connect_pins(pins);
    mcu.init();

    // ShiftReg595 starts disabled with all active-low segments off
    CHECK(!mcu.shift595().outputs_enabled());
    CHECK_EQ(mcu.shift595().latched_value(), 0x7Fu);

    std::string tx_str;
    mcu.set_tx_callback([&](uint8_t b) { tx_str.push_back(static_cast<char>(b)); });

    std::vector<uint8_t> bin;
    // Configure SPI0 master (SPCR0=0x50), PB2/PB3/PB5 outputs (DDRB=0x2C)
    emit16(bin, op_ldi(16, 0x2Cu)); emit16(bin, op_out(portx::DDRB_328, 16));
    emit16(bin, op_ldi(16, 0x50u)); emit16(bin, op_out(0x2Cu, 16));
    // Shift 0x40 (DIG1, segments A..F LOW = '0', G HIGH), pulse PB2 LOW->HIGH->LOW to latch & enable /OE
    emit16(bin, op_ldi(16, 0x40u)); emit16(bin, op_out(0x2Eu, 16));
    emit16(bin, op_ldi(16, 0x04u)); emit16(bin, op_out(portx::PORTB_328, 16));
    emit16(bin, op_ldi(16, 0x00u)); emit16(bin, op_out(portx::PORTB_328, 16));
    // USART0 TX 'O', 'K' (UDR0 = 0xC6)
    emit16(bin, op_ldi(16, 'O')); emit_sts(bin, 0x00C6u, 16);
    emit16(bin, op_ldi(16, 'K')); emit_sts(bin, 0x00C6u, 16);
    // USART0 RX read from UDR0 (after we push 'Z')
    emit_lds(bin, 19, 0x00C0u); // UCSR0A (RXC0 = bit 7)
    emit_lds(bin, 20, 0x00C6u); // UDR0
    // ADC0 on 328PB: ADMUX=0x40 (AVCC, ch0), ADCSRA=0xC7 (ADEN|ADSC|presc128)
    emit16(bin, op_ldi(16, 0x40u)); emit_sts(bin, 0x007Cu, 16);
    emit16(bin, op_ldi(16, 0xC7u)); emit_sts(bin, 0x007Au, 16);
    emit_lds(bin, 21, 0x0078u); // ADCL
    emit_lds(bin, 22, 0x0079u); // ADCH
    // TWI0 -> SSD1306 (0x3C -> SLA+W 0x78): send 0x00, 0xA1, 0xC8, 0x20, 0x00, 0xAF
    auto emit_twi_byte = [&](uint8_t val) {
        emit16(bin, op_ldi(16, val));
        emit_sts(bin, 0x00BBu, 16); // TWDR0
        emit16(bin, op_ldi(16, 0x84u));
        emit_sts(bin, 0x00BCu, 16); // TWCR0 = TWINT|TWEN
    };
    auto emit_twi_start = [&]() {
        emit16(bin, op_ldi(16, 0xA4u)); emit_sts(bin, 0x00BCu, 16); // TWINT|TWSTA|TWEN
    };
    auto emit_twi_stop = [&]() {
        emit16(bin, op_ldi(16, 0x94u)); emit_sts(bin, 0x00BCu, 16); // TWINT|TWSTO|TWEN
    };
    emit_twi_start();
    emit_twi_byte(0x78u);
    emit_twi_byte(0x00u);
    emit_twi_byte(0xA1u);
    emit_twi_byte(0xC8u);
    emit_twi_byte(0x20u);
    emit_twi_byte(0x00u);
    emit_twi_byte(0xAFu);
    emit_twi_stop();
    // Data: pixel (0,0) and (0,2) -> 0x05 at col 0, page 0
    emit_twi_start();
    emit_twi_byte(0x78u);
    emit_twi_byte(0x40u);
    emit_twi_byte(0x05u);
    emit_twi_stop();
    emit16(bin, op_rjmp(-1));

    pc0.drive(&pins, atmegavm::PinLevel::analog_mv(2500));
    mcu.usart()->push_rx_byte('Z');
    mcu.flash_bytes(bin.data(), bin.size());
    mcu.begin_duty_window();
    mcu.run_cycles(2000u, false);
    mcu.snapshot_duty_window();

    CHECK(mcu.shift595().outputs_enabled());
    CHECK_EQ(mcu.shift595().latched_value(), 0x40u);
    CHECK(mcu.v3_seg7_duty(0, 0) > 0.9f);
    CHECK(mcu.v3_seg7_duty(0, 6) < 0.01f);
    // 0-cycle second snapshot must preserve multiplexed v3_seg7_duty_snap_
    float saved = mcu.v3_seg7_duty(0, 0);
    mcu.snapshot_duty_window();
    CHECK(mcu.v3_seg7_duty(0, 0) == saved);

    CHECK(tx_str == "OK");
    CHECK((mcu.cpu()->get_reg(19) & 0x80u) != 0u);
    CHECK_EQ(mcu.cpu()->get_reg(20), static_cast<uint8_t>('Z'));
    uint16_t adc_val = static_cast<uint16_t>(mcu.cpu()->get_reg(21) | (mcu.cpu()->get_reg(22) << 8u));
    CHECK(adc_val >= 510u && adc_val <= 513u);

    // OLED upright with 0xA1 + 0xC8
    CHECK(mcu.oled().is_on());
    CHECK(mcu.oled().pixel(0, 0));
    CHECK(!mcu.oled().pixel(0, 1));
    CHECK(mcu.oled().pixel(0, 2));
    CHECK(!mcu.oled().pixel(127, 63));
    // Inverse (0xA7) & normal (0xA6) & flip (0xA0/0xC0)
    mcu.oled().i2c_begin(false); mcu.oled().i2c_write(0x00u); mcu.oled().i2c_write(0xA7u); mcu.oled().i2c_stop();
    CHECK(mcu.oled().pixel(1, 0));
    mcu.oled().i2c_begin(false); mcu.oled().i2c_write(0x00u); mcu.oled().i2c_write(0xA6u);
    mcu.oled().i2c_write(0xA0u); mcu.oled().i2c_write(0xC0u); mcu.oled().i2c_stop();
    CHECK(mcu.oled().pixel(127, 63));

    // VCD writer round-trip to temp file
    const std::string vcd_path = "atmegavm_test_trace.tmp.vcd";
    {
        VcdWriter vcd;
        CHECK(vcd.open(vcd_path, 16000000u, true));
        vcd.record_port(0u, 1, 0x05u);
        vcd.record_shift(160u, 0x40u);
        vcd.record_irq(320u, 9);
        vcd.close();
    }
    {
        std::ifstream ifs(vcd_path);
        std::string content((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
        CHECK(content.find("$timescale") != std::string::npos);
        CHECK(content.find("$dumpvars") != std::string::npos);
        CHECK(content.find("#10000") != std::string::npos); // 160 / 16MHz = 10,000 ns
    }
    std::remove(vcd_path.c_str());

    // Board presets (v3, Ampel, Coffee) + oled_rotate_180 JSON + UI [O] toggle
    atmegavm::BoardConfig cfg;
    std::string err;
    const std::string j = R"({"name":"Rot","mcu":"atmega328pb","oled":true,"oled_rotate_180":true,"shift_seg7":true,"components":[]})";
    CHECK(atmegavm::load_board_config_from_string(j, cfg, err));
    CHECK(cfg.has_mcu && cfg.mcu == McuModel::ATmega328PB);
    CHECK(cfg.has_oled && cfg.oled_rotate_180 && cfg.has_shift_seg7);

    SpicboardUi ui;
    ui.select_board_preset(3); // SPiCboard v3
    CHECK(ui.mcu()->is_328pb());
    CHECK_EQ(ui.led_count(), 8u);
    CHECK_EQ(ui.seg7_count(), 2u);
    CHECK(!ui.oled_rotate_180());
    ui.handle_event(UiEvent{UiEvent::Type::KeyDown, 0, 0, 'O'});
    CHECK(ui.oled_rotate_180());
    ui.select_board_preset(4); // Ampel
    CHECK(ui.board_config().skin == "ampel");
    ui.select_board_preset(5); // Coffee
    CHECK(ui.board_config().skin == "coffee");
}

void test_security_and_hardening() {
    // 1. Non-copyable / non-movable ownership guards
    static_assert(!std::is_copy_constructible_v<atmega32>, "atmega32 must not be copy-constructible");
    static_assert(!std::is_copy_assignable_v<atmega32>, "atmega32 must not be copy-assignable");
    static_assert(!std::is_move_constructible_v<atmega32>, "atmega32 must not be move-constructible");
    static_assert(!std::is_copy_constructible_v<vcpu>, "vcpu must not be copy-constructible");
    static_assert(!std::is_copy_assignable_v<vcpu>, "vcpu must not be copy-assignable");
    static_assert(!std::is_copy_constructible_v<comp>, "comp must not be copy-constructible");

    // 2. Bounded file loading & regular-file rejection
    {
        atmegavm::LoadedFirmware fw;
        atmegavm::BoardConfig cfg;
        std::string err;
        CHECK(!atmegavm::load_firmware_file(".", fw, err));
        CHECK(!atmegavm::load_board_config_from_file(".", cfg, err));

        const std::string big_board = "atmegavm_test_oversized.tmp.board";
        {
            std::ofstream ofs(big_board, std::ios::binary | std::ios::trunc);
            std::string pad(1024u * 1024u + 16u, ' ');
            ofs.write(pad.data(), static_cast<std::streamsize>(pad.size()));
        }
        CHECK(!atmegavm::load_board_config_from_file(big_board, cfg, err));
        std::remove(big_board.c_str());
    }

    // 3. Board config component cap (array & led_bar) + locale-independent decimal parsing
    {
        atmegavm::BoardConfig cfg;
        std::string err;
        std::string too_many = R"({"name":"Big","components":[)";
        for (int i = 0; i < 257; ++i) {
            if (i > 0) too_many += ",";
            too_many += R"({"type":"led","pin":"PA0"})";
        }
        too_many += "]}";
        CHECK(!atmegavm::load_board_config_from_string(too_many, cfg, err));

        std::string big_bar = R"({"name":"Bar","components":[{"type":"led_bar","pins":[)";
        for (int i = 0; i < 257; ++i) {
            if (i > 0) big_bar += ",";
            big_bar += R"("PA0")";
        }
        big_bar += "]}]}";
        CHECK(!atmegavm::load_board_config_from_string(big_bar, cfg, err));

        // Decimal dot must parse even if LC_NUMERIC uses a comma (tested directly if installed)
        std::string saved_loc;
        if (const char *cur = std::setlocale(LC_NUMERIC, nullptr)) saved_loc = cur;
        std::setlocale(LC_NUMERIC, "de_DE.UTF-8");
        const std::string dec_json =
            R"({"name":"Dec","components":[{"type":"poti","pin":"PA0","initial":50.5}]})";
        CHECK(atmegavm::load_board_config_from_string(dec_json, cfg, err));
        CHECK_EQ(cfg.analogs.size(), 1u);
        CHECK_EQ(cfg.analogs[0].initial_pct, 50);
        const std::string bad_num =
            R"({"name":"Bad","components":[{"type":"poti","pin":"PA0","initial":1.2.3}]})";
        CHECK(!atmegavm::load_board_config_from_string(bad_num, cfg, err));
        if (!saved_loc.empty()) std::setlocale(LC_NUMERIC, saved_loc.c_str());
    }

    // 4. IHEX 32-bit address wraparound must NOT overwrite flash[0]
    {
        const std::string ihex =
            ":0100000055AA\n"
            ":02000004FFFFFC\n"
            ":02FFFF00AABB9B\n"
            ":00000001FF\n";
        atmegavm::LoadedFirmware fw;
        std::string err;
        CHECK(atmegavm::load_firmware_bytes(
            reinterpret_cast<const uint8_t *>(ihex.data()), ihex.size(), "wrap.hex", fw, err));
        CHECK_EQ(fw.flash.size(), 2u);
        CHECK_EQ(fw.flash[0], 0x55u);
    }

    // 5. ELF note 32-bit unsigned wraparound must NOT mis-detect MCU
    {
        auto wr16 = [](std::vector<uint8_t> &b, size_t o, uint16_t v) {
            b[o] = static_cast<uint8_t>(v & 0xFFu);
            b[o + 1] = static_cast<uint8_t>(v >> 8u);
        };
        auto wr32 = [](std::vector<uint8_t> &b, size_t o, uint32_t v) {
            b[o] = static_cast<uint8_t>(v & 0xFFu);
            b[o + 1] = static_cast<uint8_t>((v >> 8u) & 0xFFu);
            b[o + 2] = static_cast<uint8_t>((v >> 16u) & 0xFFu);
            b[o + 3] = static_cast<uint8_t>((v >> 24u) & 0xFFu);
        };
        std::vector<uint8_t> elf(512u, 0u);
        elf[0] = 0x7Fu; elf[1] = 'E'; elf[2] = 'L'; elf[3] = 'F';
        elf[4] = 1u; elf[5] = 1u; elf[6] = 1u; // ELF32 LE
        wr16(elf, 16u, 2u);   // ET_EXEC
        wr16(elf, 18u, 83u);  // EM_AVR
        wr32(elf, 20u, 1u);   // EV_CURRENT
        wr32(elf, 28u, 52u);  // e_phoff
        wr16(elf, 42u, 32u);  // e_phentsize
        wr16(elf, 44u, 1u);   // e_phnum
        wr32(elf, 32u, 96u);  // e_shoff (3 section headers: null, .shstrtab, .note.gnu.avr.deviceinfo)
        wr16(elf, 46u, 40u);  // e_shentsize
        wr16(elf, 48u, 3u);   // e_shnum
        wr16(elf, 50u, 1u);   // e_shstrndx
        // PT_LOAD: 2 bytes at offset 320 -> paddr 0
        wr32(elf, 52u, 1u); wr32(elf, 56u, 320u); wr32(elf, 64u, 0u); wr32(elf, 68u, 2u); wr32(elf, 72u, 2u);
        // .shstrtab at offset 224
        const std::string shstr = std::string("\0.shstrtab\0.note.gnu.avr.deviceinfo\0", 35u);
        std::memcpy(elf.data() + 224u, shstr.data(), shstr.size());
        wr32(elf, 96u + 40u + 0u, 1u); wr32(elf, 96u + 40u + 4u, 3u);
        wr32(elf, 96u + 40u + 16u, 224u); wr32(elf, 96u + 40u + 20u, static_cast<uint32_t>(shstr.size()));
        // SHT_NOTE (7) at offset 272, size 0x30 with wrapping namesz=0xFFFFFFF0 (desc_off=0xFFFFFFFC) & descsz=0x34
        wr32(elf, 96u + 80u + 0u, 11u); wr32(elf, 96u + 80u + 4u, 7u);
        wr32(elf, 96u + 80u + 16u, 272u); wr32(elf, 96u + 80u + 20u, 0x30u);
        wr32(elf, 272u + 0u, 0xFFFFFFF0u);
        wr32(elf, 272u + 4u, 0x34u);
        const char *fake_dev = "atmega328pb";
        std::memcpy(elf.data() + 272u + 0x1Cu, fake_dev, std::strlen(fake_dev) + 1u);

        atmegavm::LoadedFirmware fw;
        std::string err;
        CHECK(atmegavm::load_firmware_bytes(elf.data(), elf.size(), "note.elf", fw, err));
        CHECK(!fw.has_detected_mcu);
    }

    // 6. VcdWriter byte cap and clean truncation
    {
        const std::string vcd_path = "atmegavm_test_cap.tmp.vcd";
        VcdWriter vcd;
        constexpr uint64_t kCap = 512u;
        CHECK(vcd.open(vcd_path, 1000000u, false, kCap));
        for (uint64_t i = 0; i < 200u; ++i) {
            vcd.record_port(i * 10u, 0, static_cast<uint8_t>(i & 1u));
        }
        CHECK(vcd.truncated());
        CHECK(!vcd.is_open());
        CHECK(vcd.bytes_written() <= kCap);
        std::remove(vcd_path.c_str());
    }

    // 7. vcpu::set_memory_map clamping
    {
        vbus bus;
        vsram ram(-1, &bus, 0x4000u, 0x48FFu);
        vcpu cpu(&bus);
        cpu.set_memory_map(0xFFFFu, 0xFFFFu, 0x08FFu);
        CHECK(cpu.data_space_size() <= MAX_DATA_SPACE_SIZE);
        CHECK(cpu.sram_start() <= OFFSET_TO_IOREG + IO_CACHE_SIZE);
        CHECK(cpu.sram_start() <= cpu.data_space_size());
    }

    // 8. SignalNet re-entrant listener safety
    {
        atmegavm::SignalNet net("REENT");
        int token_a = 0, token_b = 0, token_c = 0;
        int calls = 0;
        net.add_listener(&token_a, [&](atmegavm::PinLevel lvl) {
            if (lvl.is_high_voltage()) {
                ++calls;
                for (int i = 0; i < 32; ++i) {
                    net.add_listener(&token_b, [](atmegavm::PinLevel) {});
                }
                net.disconnect(&token_a);
            }
        });
        net.add_listener(&token_c, [](atmegavm::PinLevel) {});
        net.drive(&token_c, atmegavm::PinLevel::strong_high());
        CHECK_EQ(calls, 1);
    }

    // 9. SpicboardUi::set_mcu_model preserves loaded firmware
    {
        SpicboardUi ui;
        ui.load_builtin_demo(0);
        CHECK(!ui.mcu()->is_328pb());
        uint16_t word0_before = ui.mcu()->cpu()->fetch_flash_word(0u);
        ui.set_mcu_model(McuModel::ATmega328PB);
        CHECK(ui.mcu()->is_328pb());
        CHECK_EQ(ui.mcu()->cpu()->fetch_flash_word(0u), word0_before);
    }

    // 10. JIT W^X round-trip, noexcept helper boundary, and StdYZ self-loop request_jit_break
    if (vjit::is_supported()) {
        // 10a. Throwing callback inside JIT slow store & fallback step must not unwind/crash
        for (int mode = 0; mode < 2; ++mode) {
            atmega32 mcu(McuModel::ATmega32);
            mcu.init();
            std::vector<uint8_t> bin;
            emit16(bin, op_ldi(16, 'X'));
            emit16(bin, op_ldi(28, 0x2Cu)); // UDR data address on ATmega32
            emit16(bin, op_ldi(29, 0x00u));
            emit16(bin, mode == 0 ? op_std_y(0u, 16) : op_out(0x0Cu, 16));
            emit16(bin, op_rjmp(-1));
            mcu.flash_bytes(bin.data(), bin.size());
            bool callback_fired = false;
            mcu.set_tx_callback([&](uint8_t) {
                callback_fired = true;
                throw std::runtime_error("simulated callback exception");
            });
            uint64_t ran = mcu.jit()->run(10000);
            CHECK(callback_fired);
            CHECK(ran >= 4u && ran <= 10u);
            // Invalidate & re-run safely under W^X
            mcu.set_tx_callback([](uint8_t) {});
            mcu.jit()->invalidate();
            CHECK(mcu.jit()->run(5) >= 1u);
        }

        // 10b. Hot self-loop with StdYZ writing SREG.I=1 breaks immediately after 1 iteration with exact steps
        {
            atmega32 mcu(McuModel::ATmega32);
            mcu.init();
            std::vector<uint8_t> bin;
            emit16(bin, op_ldi(16, 0x80u)); // SREG.I = 1
            emit16(bin, op_ldi(17, 10u));   // 10 iterations
            emit16(bin, op_ldi(28, 0x5Fu)); // YL = SREG
            emit16(bin, op_ldi(29, 0x00u)); // YH = 0
            // Loop at word PC = 4 (3 insns):
            emit16(bin, op_std_y(0u, 16));  // slow store -> store_to_data(0x5F, 0x80) -> request_jit_break()
            emit16(bin, op_dec(17));
            emit16(bin, op_brne(-3));       // back to PC = 4
            emit16(bin, op_rjmp(-1));
            mcu.flash_bytes(bin.data(), bin.size());
            for (int i = 0; i < 4; ++i) mcu.step();
            uint64_t ran = mcu.jit()->run(1000000);
            CHECK_EQ(mcu.jit()->stats().self_loops_optimized, 1u);
            CHECK_EQ(ran, 3u);
            CHECK_EQ(mcu.cpu()->get_reg(17), 9u);
            CHECK_EQ(mcu.cpu()->get_pc(), 4u);
        }
    }
}

void test_arduino_uno_pwm_autoreload_and_stk500() {
    // 1. Hardware PWM output compare (COMnA/B) for Arduino analogWrite()
    {
        atmega32 mcu(McuModel::ATmega328PB);
        mcu.init();
        std::vector<uint8_t> bin;
        // PD6 (OC0A) & PB1 (OC1A) as outputs; set PORTD bit 6 = 1 to verify alt override doesn't clobber PORTD latch
        emit16(bin, op_ldi(16, 0x40u));
        emit16(bin, op_out(portx::DDRD_328, 16));
        emit16(bin, op_out(portx::PORTD_328, 16));
        emit16(bin, op_ldi(16, 0x02u));
        emit16(bin, op_out(portx::DDRB_328, 16));
        // Timer0: Fast PWM (WGM01|WGM00=3), COM0A1=1 (non-inverting -> 0x83), OCR0A=127 (duty 128/256=0.5), CS0=3 (/64)
        emit16(bin, op_ldi(16, 127u)); emit16(bin, op_out(0x27u, 16));
        emit16(bin, op_ldi(16, 0x83u)); emit16(bin, op_out(0x24u, 16));
        emit16(bin, op_ldi(16, 0x03u)); emit16(bin, op_out(0x25u, 16));
        // Timer1: Phase-correct PWM 8-bit (WGM10=1), COM1A1=1 (0x81), OCR1AL=64 (duty 64/255), CS1=3 (/64)
        emit16(bin, op_ldi(16, 0x00u)); emit_sts(bin, 0x0089u, 16);
        emit16(bin, op_ldi(16, 64u));   emit_sts(bin, 0x0088u, 16);
        emit16(bin, op_ldi(16, 0x81u)); emit_sts(bin, 0x0080u, 16);
        emit16(bin, op_ldi(16, 0x03u)); emit_sts(bin, 0x0081u, 16);
        emit16(bin, op_rjmp(-1));
        mcu.flash_bytes(bin.data(), bin.size());

        mcu.begin_duty_window();
        mcu.run_cycles(50000u, vjit::is_supported());
        mcu.snapshot_duty_window();

        float d_pd6 = mcu.port_pin_duty(3, 6);
        float d_pb1 = mcu.port_pin_duty(1, 1);
        CHECK(std::fabs(d_pd6 - 0.5f) < 0.01f);
        CHECK(std::fabs(d_pb1 - (64.0f / 255.0f)) < 0.01f);
        CHECK_EQ(mcu.port_d()->port_value(), 0x40u); // Raw PORTD latch untouched by timer override
        // Pin with DDR=0 (PD5 / OC0B) stays at 0 duty even if COM0B were enabled
        CHECK(mcu.port_pin_duty(3, 5) < 0.001f);
    }

    // 2. Arduino Uno preset & .board file
    {
        atmegavm::BoardConfig cfg;
        std::string err;
        CHECK(atmegavm::load_board_preset_or_file("uno", cfg, err));
        CHECK(cfg.name == "Arduino Uno");
        CHECK(cfg.has_mcu && cfg.mcu == McuModel::ATmega328PB);
        CHECK(cfg.skin == "arduino");
        CHECK_EQ(cfg.leds.size(), 7u);
        CHECK(cfg.leds[0].pin.kind == atmegavm::PinRef::Kind::PB && cfg.leds[0].pin.bit == 5u && !cfg.leds[0].active_low);

        SpicboardUi ui;
        ui.select_board_preset(6);
        CHECK(ui.mcu()->is_328pb());
        CHECK_EQ(ui.led_count(), 7u);

        atmegavm::BoardConfig file_cfg;
        CHECK(atmegavm::load_board_config_from_file("boards/arduino_uno.board", file_cfg, err));
        CHECK_EQ(file_cfg.leds.size(), 7u);
    }

    // 3. Auto-reload watcher (valid update reloads, invalid partial write is ignored, toggle works)
    {
        const std::string fw_path = "atmegavm_test_watch.tmp.hex";
        auto write_hex = [&](uint8_t b0, uint8_t b1) {
            uint8_t sum = static_cast<uint8_t>(2u + b0 + b1);
            uint8_t cks = static_cast<uint8_t>(-sum);
            char line[32];
            snprintf(line, sizeof(line), ":02000000%02X%02X%02X\n:00000001FF\n", b0, b1, cks);
            std::ofstream ofs(fw_path, std::ios::binary | std::ios::trunc);
            ofs << line;
        };
        write_hex(0x01u, 0x20u);
        SpicboardUi ui;
        CHECK(ui.load_binary_file(fw_path));
        CHECK_EQ(ui.mcu()->cpu()->fetch_flash_word(0u), 0x2001u);

        // Write broken HEX -> must keep 0x2001
        {
            std::ofstream ofs(fw_path, std::ios::binary | std::ios::trunc);
            ofs << ":02000000DEAD00\n"; // bad checksum
        }
        CHECK(!ui.check_auto_reload(1000000000LL, true));
        CHECK_EQ(ui.mcu()->cpu()->fetch_flash_word(0u), 0x2001u);

        // Write valid updated HEX + bump mtime
        write_hex(0x34u, 0x12u);
        std::error_code ec;
        auto ft = std::filesystem::last_write_time(fw_path, ec);
        std::filesystem::last_write_time(fw_path, ft + std::chrono::seconds(2), ec);
        CHECK(ui.check_auto_reload(2000000000LL, true));
        CHECK_EQ(ui.mcu()->cpu()->fetch_flash_word(0u), 0x1234u);

        // Disabled auto-reload does not reload
        ui.set_auto_reload(false);
        write_hex(0x78u, 0x56u);
        std::filesystem::last_write_time(fw_path, ft + std::chrono::seconds(4), ec);
        CHECK(!ui.check_auto_reload(3000000000LL, true));
        CHECK_EQ(ui.mcu()->cpu()->fetch_flash_word(0u), 0x1234u);
        std::remove(fw_path.c_str());
    }

    // 4. Stk500Bootloader state machine (transparency, upload + verify, bounds, timeout)
    {
        atmegavm::Stk500Bootloader bl;
        std::vector<uint8_t> tx, uart_rx, committed;
        int resets = 0;
        bl.set_serial_tx([&](const uint8_t *d, size_t n) { tx.insert(tx.end(), d, d + n); });
        bl.set_uart_rx([&](uint8_t b) { uart_rx.push_back(b); });
        bl.set_flash_commit([&](const std::vector<uint8_t> &img) { committed = img; });
        bl.set_reset_callback([&]() { ++resets; });
        auto feed = [&](std::initializer_list<uint8_t> bytes, int64_t t) {
            for (uint8_t b : bytes) bl.on_host_byte(b, t);
        };

        // In Idle mode, ASCII "0 " (0x30 0x20) must pass straight through to UART!
        feed({0x30u, 0x20u}, 0);
        CHECK_EQ(bl.mode(), atmegavm::Stk500Bootloader::Mode::Idle);
        CHECK_EQ(uart_rx.size(), 2u);
        CHECK(tx.empty());
        uart_rx.clear();

        // While Armed, non-sync bytes ("0x") pass through and return to Idle
        bl.arm(100, 1000, true);
        CHECK_EQ(resets, 1);
        feed({'0', 'x'}, 150);
        CHECK_EQ(bl.mode(), atmegavm::Stk500Bootloader::Mode::Idle);
        CHECK(uart_rx.size() == 2u && uart_rx[0] == '0' && uart_rx[1] == 'x');
        uart_rx.clear();

        // Full avrdude-style sync -> sign -> load_addr -> prog_page -> read_page -> leave_progmode
        bl.arm(200, 1000, true);
        feed({0x30u, 0x20u}, 210); // STK_GET_SYNC
        CHECK(bl.is_programming());
        CHECK(tx == std::vector<uint8_t>({0x14u, 0x10u}));
        tx.clear();

        // MCU TX is suppressed during Programming
        bl.on_mcu_tx_byte('Z');
        CHECK(tx.empty());

        feed({0x75u, 0x20u}, 220); // STK_READ_SIGN
        CHECK(tx == std::vector<uint8_t>({0x14u, 0x1Eu, 0x95u, 0x0Fu, 0x10u}));
        tx.clear();

        feed({0x41u, 0x81u, 0x20u}, 225); // STK_GET_PARAMETER(SW_MAJOR)
        CHECK(tx == std::vector<uint8_t>({0x14u, 0x08u, 0x10u}));
        tx.clear();

        feed({0x50u, 0x20u}, 230); // STK_ENTER_PROGMODE
        CHECK(tx == std::vector<uint8_t>({0x14u, 0x10u}));
        tx.clear();

        feed({0x55u, 0x00u, 0x00u, 0x20u}, 235); // STK_LOAD_ADDRESS(0)
        tx.clear();

        // STK_PROG_PAGE 4 bytes Flash: FF CF 00 00
        feed({0x64u, 0x00u, 0x04u, 'F', 0xFFu, 0xCFu, 0x00u, 0x00u, 0x20u}, 240);
        CHECK(tx == std::vector<uint8_t>({0x14u, 0x10u}));
        tx.clear();

        // Verify readback
        feed({0x55u, 0x00u, 0x00u, 0x20u}, 245);
        tx.clear();
        feed({0x74u, 0x00u, 0x04u, 'F', 0x20u}, 250);
        CHECK(tx == std::vector<uint8_t>({0x14u, 0xFFu, 0xCFu, 0x00u, 0x00u, 0x10u}));
        tx.clear();

        // Oversized page (> 256) must return STK_NOSYNC (0x15)
        feed({0x64u, 0x02u, 0x00u}, 255);
        CHECK(tx == std::vector<uint8_t>({0x15u}));
        tx.clear();

        // Leave progmode commits flash atomically
        feed({0x51u, 0x20u}, 260);
        CHECK(!bl.is_programming());
        CHECK(committed == std::vector<uint8_t>({0xFFu, 0xCFu, 0x00u, 0x00u}));
        tx.clear();

        // After leaving, MCU TX passes through again
        bl.on_mcu_tx_byte('A');
        CHECK(tx == std::vector<uint8_t>({'A'}));

        // Aborted session (timeout before STK_LEAVE_PROGMODE) must NOT overwrite committed flash
        committed.clear();
        bl.arm(1000, 1000, false);
        feed({0x30u, 0x20u, 0x64u, 0x00u, 0x02u, 'F', 0xAAu, 0x55u, 0x20u}, 1010);
        bl.poll(20000);
        CHECK_EQ(bl.mode(), atmegavm::Stk500Bootloader::Mode::Idle);
        CHECK(committed.empty());
    }

    // 5. ArduinoLink loopback TCP handshake on ephemeral port 0
    {
        atmegavm::ArduinoLink link;
        std::string err;
        CHECK(link.open_tcp(0u, err));
        CHECK(link.bound_port() > 0u);
#ifdef _WIN32
        SOCKET cs = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        CHECK(cs != INVALID_SOCKET);
#else
        int cs = ::socket(AF_INET, SOCK_STREAM, 0);
        CHECK(cs >= 0);
#endif
        sockaddr_in dst{};
        dst.sin_family = AF_INET;
        dst.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        dst.sin_port = htons(link.bound_port());
        CHECK(::connect(cs, reinterpret_cast<const sockaddr *>(&dst), sizeof(dst)) == 0);

        const uint8_t req[4] = {0x30u, 0x20u, 0x75u, 0x20u}; // SYNC + READ_SIGN
        CHECK(::send(cs, reinterpret_cast<const char *>(req), sizeof(req), 0) == 4);
        for (int i = 0; i < 40; ++i) {
            link.poll(i * 5);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        uint8_t resp[16]{};
        size_t total = 0;
        for (int i = 0; i < 40 && total < 7u; ++i) {
            link.poll(500 + i * 5);
            int r = static_cast<int>(::recv(cs, reinterpret_cast<char *>(resp + total),
                                            static_cast<int>(sizeof(resp) - total), 0));
            if (r > 0) total += static_cast<size_t>(r);
            else break;
        }
        CHECK_EQ(total, 7u);
        CHECK(resp[0] == 0x14u && resp[1] == 0x10u);
        CHECK(resp[2] == 0x14u && resp[3] == 0x1Eu && resp[4] == 0x95u && resp[5] == 0x0Fu && resp[6] == 0x10u);
#ifdef _WIN32
        closesocket(cs);
#else
        ::close(cs);
#endif
    }
}

void test_i2c_peripherals_and_eeprom() {
    auto i2c_in = [](vtwi *twi, int reg) -> uint8_t {
        uint16_t v = 0;
        twi->in(reg, &v);
        return static_cast<uint8_t>(v & 0xFFu);
    };
    auto i2c_start = [&](vtwi *twi, int twcr, int twsr) -> uint8_t {
        twi->out(twcr, 0xA4u); // TWINT | TWSTA | TWEN
        return static_cast<uint8_t>(i2c_in(twi, twsr) & 0xF8u);
    };
    auto i2c_tx = [&](vtwi *twi, int twcr, int twsr, int twdr, uint8_t b) -> uint8_t {
        twi->out(twdr, b);
        twi->out(twcr, 0x84u); // TWINT | TWEN
        return static_cast<uint8_t>(i2c_in(twi, twsr) & 0xF8u);
    };
    auto i2c_rx = [&](vtwi *twi, int twcr, int twdr, bool ack) -> uint8_t {
        twi->out(twcr, ack ? 0xC4u : 0x84u);
        return i2c_in(twi, twdr);
    };
    auto i2c_stop = [&](vtwi *twi, int twcr) {
        twi->out(twcr, 0x94u); // TWINT | TWSTO | TWEN
    };

    // 1. Repeated START semantics, device switching stop count, and bounded trace callback
    {
        struct ProbeDev : I2cDevice {
            uint8_t addr;
            int begins = 0, stops = 0;
            uint8_t last_w = 0;
            explicit ProbeDev(uint8_t a) : addr(a) {}
            uint8_t address_7bit() const override { return addr; }
            bool i2c_begin(bool) override { ++begins; return true; }
            bool i2c_write(uint8_t b) override { last_w = b; return true; }
            uint8_t i2c_read(bool) override { return static_cast<uint8_t>(last_w ^ 0x5Au); }
            void i2c_stop() override { ++stops; }
        };
        atmega32 mcu(McuModel::ATmega328PB);
        mcu.init();
        ProbeDev p1(0x41u), p2(0x42u);
        atmegavm::Bme280Device bme(0x76u, false);
        mcu.attach_i2c_device(&p1);
        mcu.attach_i2c_device(&p2);
        mcu.attach_i2c_device(&bme);

        std::vector<std::string> traces;
        mcu.set_i2c_trace_callback([&](const std::string &l) { traces.push_back(l); });

        vtwi *t = mcu.twi();
        constexpr int kTwsr = 0x99, kTwdr = 0x9B, kTwcr = 0x9C;
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x08u);
        CHECK_EQ(i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>(0x41u << 1u)), 0x18u);
        CHECK_EQ(i2c_tx(t, kTwcr, kTwsr, kTwdr, 0x33u), 0x28u);
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x10u); // Repeated START
        CHECK_EQ(i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>((0x41u << 1u) | 1u)), 0x40u);
        CHECK_EQ(p1.stops, 0); // Same device must NOT be stopped across Sr
        CHECK_EQ(i2c_rx(t, kTwcr, kTwdr, false), 0x69u);
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x10u); // Switch device across Sr -> stops p1
        CHECK_EQ(i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>((0x42u << 1u) | 1u)), 0x40u);
        CHECK_EQ(p1.stops, 1);
        CHECK_EQ(p2.stops, 0);
        (void) i2c_rx(t, kTwcr, kTwdr, false);
        i2c_stop(t, kTwcr);
        CHECK_EQ(p2.stops, 1);

        // BME280 chip ID trace
        traces.clear();
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x08u);
        CHECK_EQ(i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>(0x76u << 1u)), 0x18u);
        CHECK_EQ(i2c_tx(t, kTwcr, kTwsr, kTwdr, 0xD0u), 0x28u);
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x10u);
        CHECK_EQ(i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>((0x76u << 1u) | 1u)), 0x40u);
        CHECK_EQ(i2c_rx(t, kTwcr, kTwdr, false), 0x60u);
        i2c_stop(t, kTwcr);
        CHECK_EQ(traces.size(), 1u);
        CHECK(traces[0] == "S 76+W D0 Sr 76+R 60! P");

        // Long transaction is bounded with ellipsis
        traces.clear();
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x08u);
        CHECK_EQ(i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>(0x41u << 1u)), 0x18u);
        for (int i = 0; i < 64; ++i) (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>(i));
        i2c_stop(t, kTwcr);
        CHECK_EQ(traces.size(), 1u);
        CHECK(traces[0].find("...") != std::string::npos);
        CHECK(traces[0].size() <= 270u);

        // Detach removes device cleanly
        mcu.detach_i2c_device(&p1);
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x08u);
        CHECK_EQ(i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>(0x41u << 1u)), 0x20u); // SLA+W NACK
        i2c_stop(t, kTwcr);

        mcu.detach_i2c_device(&p2);
        mcu.detach_i2c_device(&bme);
        mcu.set_i2c_trace_callback(nullptr);
    }

    // 2. BME280 verbatim Bosch datasheet int32/int64 compensation formulas + BMP280 ID
    {
        atmega32 mcu(McuModel::ATmega328PB);
        mcu.init();
        atmegavm::Bme280Device bme(0x76u, false);
        atmegavm::Bme280Device bmp(0x77u, true);
        mcu.attach_i2c_device(&bme);
        mcu.attach_i2c_device(&bmp);
        vtwi *t = mcu.twi();
        constexpr int kTwsr = 0x99, kTwdr = 0x9B, kTwcr = 0x9C;

        auto read_regs = [&](uint8_t addr, uint8_t reg, uint8_t *buf, size_t n) {
            CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x08u);
            CHECK_EQ(i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>(addr << 1u)), 0x18u);
            CHECK_EQ(i2c_tx(t, kTwcr, kTwsr, kTwdr, reg), 0x28u);
            CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x10u);
            CHECK_EQ(i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>((addr << 1u) | 1u)), 0x40u);
            for (size_t i = 0; i < n; ++i) buf[i] = i2c_rx(t, kTwcr, kTwdr, i + 1u < n);
            i2c_stop(t, kTwcr);
        };

        uint8_t id_bmp = 0, st_bme = 0xFFu;
        read_regs(0x77u, 0xD0u, &id_bmp, 1u);
        read_regs(0x76u, 0xF3u, &st_bme, 1u);
        CHECK_EQ(id_bmp, 0x58u);
        CHECK_EQ(st_bme, 0x00u);

        uint8_t c1[26]{}, c2[7]{};
        read_regs(0x76u, 0x88u, c1, sizeof(c1));
        read_regs(0x76u, 0xE1u, c2, sizeof(c2));
        auto u16le = [](const uint8_t *p) -> uint16_t { return static_cast<uint16_t>(p[0] | (p[1] << 8u)); };
        auto s16le = [&](const uint8_t *p) -> int16_t { return static_cast<int16_t>(u16le(p)); };
        const uint16_t dig_T1 = u16le(c1 + 0);
        const int16_t  dig_T2 = s16le(c1 + 2), dig_T3 = s16le(c1 + 4);
        const uint16_t dig_P1 = u16le(c1 + 6);
        const int16_t  dig_P2 = s16le(c1 + 8),  dig_P3 = s16le(c1 + 10), dig_P4 = s16le(c1 + 12);
        const int16_t  dig_P5 = s16le(c1 + 14), dig_P6 = s16le(c1 + 16), dig_P7 = s16le(c1 + 18);
        const int16_t  dig_P8 = s16le(c1 + 20), dig_P9 = s16le(c1 + 22);
        const uint8_t  dig_H1 = c1[25];
        const int16_t  dig_H2 = s16le(c2 + 0);
        const uint8_t  dig_H3 = c2[2];
        const int16_t  dig_H4 = static_cast<int16_t>((c2[3] << 4) | (c2[4] & 0x0F));
        const int16_t  dig_H5 = static_cast<int16_t>((c2[5] << 4) | (c2[4] >> 4));
        const int8_t   dig_H6 = static_cast<int8_t>(c2[6]);

        const float pts[2][3] = {{-15.0f, 950.5f, 12.25f}, {24.75f, 1013.25f, 62.5f}};
        for (const auto &pt : pts) {
            bme.set_temperature_c(pt[0]);
            bme.set_pressure_hpa(pt[1]);
            bme.set_humidity_pct(pt[2]);
            uint8_t raw[8]{};
            read_regs(0x76u, 0xF7u, raw, 8u);
            const int32_t adc_P = (static_cast<int32_t>(raw[0]) << 12) | (static_cast<int32_t>(raw[1]) << 4) | (raw[2] >> 4);
            const int32_t adc_T = (static_cast<int32_t>(raw[3]) << 12) | (static_cast<int32_t>(raw[4]) << 4) | (raw[5] >> 4);
            const int32_t adc_H = (static_cast<int32_t>(raw[6]) << 8) | raw[7];

            int32_t tv1 = ((((adc_T >> 3) - (static_cast<int32_t>(dig_T1) << 1))) * static_cast<int32_t>(dig_T2)) >> 11;
            int32_t tv2 = (((((adc_T >> 4) - static_cast<int32_t>(dig_T1)) * ((adc_T >> 4) - static_cast<int32_t>(dig_T1))) >> 12) *
                           static_cast<int32_t>(dig_T3)) >> 14;
            int32_t t_fine = tv1 + tv2;
            double temp_c = static_cast<double>((t_fine * 5 + 128) >> 8) / 100.0;

            int64_t pv1 = static_cast<int64_t>(t_fine) - 128000;
            int64_t pv2 = pv1 * pv1 * static_cast<int64_t>(dig_P6);
            pv2 = pv2 + ((pv1 * static_cast<int64_t>(dig_P5)) << 17);
            pv2 = pv2 + (static_cast<int64_t>(dig_P4) << 35);
            pv1 = ((pv1 * pv1 * static_cast<int64_t>(dig_P3)) >> 8) + ((pv1 * static_cast<int64_t>(dig_P2)) << 12);
            pv1 = ((((static_cast<int64_t>(1) << 47) + pv1)) * static_cast<int64_t>(dig_P1)) >> 33;
            int64_t p = 1048576 - adc_P;
            p = (((p << 31) - pv2) * 3125) / pv1;
            pv1 = (static_cast<int64_t>(dig_P9) * (p >> 13) * (p >> 13)) >> 25;
            pv2 = (static_cast<int64_t>(dig_P8) * p) >> 19;
            p = ((p + pv1 + pv2) >> 8) + (static_cast<int64_t>(dig_P7) << 4);
            double press_hpa = static_cast<double>(p) / 25600.0;

            int32_t hx = t_fine - 76800;
            hx = (((((adc_H << 14) - (static_cast<int32_t>(dig_H4) << 20) - (static_cast<int32_t>(dig_H5) * hx)) + 16384) >> 15) *
                  (((((((hx * static_cast<int32_t>(dig_H6)) >> 10) * (((hx * static_cast<int32_t>(dig_H3)) >> 11) + 32768)) >> 10) +
                     2097152) * static_cast<int32_t>(dig_H2) + 8192) >> 14));
            hx = hx - (((((hx >> 15) * (hx >> 15)) >> 7) * static_cast<int32_t>(dig_H1)) >> 4);
            double hum_pct = static_cast<double>(hx >> 12) / 1024.0;

            CHECK(std::fabs(temp_c - pt[0]) < 0.02);
            CHECK(std::fabs(press_hpa - pt[1]) < 0.02);
            CHECK(std::fabs(hum_pct - pt[2]) < 0.05);
        }

        // Write ctrl_meas (0xF4), verify readback, then soft-reset (0xE0 = 0xB6)
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x08u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>(0x76u << 1u));
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, 0xF4u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, 0x27u);
        i2c_stop(t, kTwcr);
        uint8_t cm = 0;
        read_regs(0x76u, 0xF4u, &cm, 1u);
        CHECK_EQ(cm, 0x27u);
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x08u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>(0x76u << 1u));
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, 0xE0u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, 0xB6u);
        i2c_stop(t, kTwcr);
        read_regs(0x76u, 0xF4u, &cm, 1u);
        CHECK_EQ(cm, 0x00u);

        mcu.detach_i2c_device(&bme);
        mcu.detach_i2c_device(&bmp);
    }

    // 3. DS3231, PCF8574 LCD, AT24C32, BH1750
    {
        atmega32 mcu(McuModel::ATmega328PB);
        mcu.init();
        atmegavm::Ds3231Device rtc(0x68u);
        atmegavm::Pcf8574LcdDevice lcd(0x27u, 16, 2);
        atmegavm::At24cEepromDevice eep(0x50u, 4096u);
        atmegavm::Bh1750Device bh(0x23u);
        mcu.attach_i2c_device(&rtc);
        mcu.attach_i2c_device(&lcd);
        mcu.attach_i2c_device(&eep);
        mcu.attach_i2c_device(&bh);
        vtwi *t = mcu.twi();
        constexpr int kTwsr = 0x99, kTwdr = 0x9B, kTwcr = 0x9C;

        // DS3231 fixed BCD + write adjust + temperature
        rtc.set_fixed_datetime(2026, 12, 17, 4, 19, 35, 42);
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x08u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>(0x68u << 1u));
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, 0x00u);
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x10u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>((0x68u << 1u) | 1u));
        const uint8_t exp_bcd[7] = {0x42u, 0x35u, 0x19u, 0x04u, 0x17u, 0x12u, 0x26u};
        for (int i = 0; i < 7; ++i) CHECK_EQ(i2c_rx(t, kTwcr, kTwdr, i < 6), exp_bcd[i]);
        i2c_stop(t, kTwcr);

        rtc.set_temperature_c(23.75f);
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x08u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>(0x68u << 1u));
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, 0x11u);
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x10u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>((0x68u << 1u) | 1u));
        CHECK_EQ(i2c_rx(t, kTwcr, kTwdr, true), 0x17u);
        CHECK_EQ(i2c_rx(t, kTwcr, kTwdr, false), 0xC0u);
        i2c_stop(t, kTwcr);

        rtc.set_temperature_c(-1.25f);
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x08u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>(0x68u << 1u));
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, 0x11u);
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x10u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>((0x68u << 1u) | 1u));
        CHECK_EQ(i2c_rx(t, kTwcr, kTwdr, true), 0xFEu);
        CHECK_EQ(i2c_rx(t, kTwcr, kTwdr, false), 0xC0u);
        i2c_stop(t, kTwcr);

        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x08u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>(0x68u << 1u));
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, 0x00u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, 0x11u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, 0x22u);
        i2c_stop(t, kTwcr);
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x08u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>(0x68u << 1u));
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, 0x00u);
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x10u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>((0x68u << 1u) | 1u));
        CHECK_EQ(i2c_rx(t, kTwcr, kTwdr, true), 0x11u);
        CHECK_EQ(i2c_rx(t, kTwcr, kTwdr, false), 0x22u);
        i2c_stop(t, kTwcr);

        // PCF8574 LCD 4-bit init, write text, drop RS with EN, clear, backlight
        auto pcf_write = [&](uint8_t b) {
            CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x08u);
            CHECK_EQ(i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>(0x27u << 1u)), 0x18u);
            CHECK_EQ(i2c_tx(t, kTwcr, kTwsr, kTwdr, b), 0x28u);
            i2c_stop(t, kTwcr);
        };
        auto lcd_nib = [&](uint8_t n, uint8_t rs, bool bl = true) {
            uint8_t hi = static_cast<uint8_t>(((n & 0x0Fu) << 4u) | (bl ? 0x08u : 0x00u) | 0x04u | rs);
            uint8_t lo = static_cast<uint8_t>(bl ? 0x08u : 0x00u); // intentionally drop RS alongside EN
            pcf_write(hi);
            pcf_write(lo);
        };
        auto lcd_byte = [&](uint8_t b, uint8_t rs) {
            lcd_nib(static_cast<uint8_t>(b >> 4u), rs);
            lcd_nib(static_cast<uint8_t>(b & 0x0Fu), rs);
        };
        lcd_nib(0x03u, 0u); lcd_nib(0x03u, 0u); lcd_nib(0x03u, 0u); lcd_nib(0x02u, 0u);
        lcd_byte(0x28u, 0u); lcd_byte(0x0Cu, 0u); lcd_byte(0x01u, 0u); lcd_byte(0x06u, 0u);
        for (char c : std::string("Hello I2C!")) lcd_byte(static_cast<uint8_t>(c), 1u);
        lcd_byte(0xC0u, 0u);
        for (char c : std::string("Line 2")) lcd_byte(static_cast<uint8_t>(c), 1u);
        CHECK(lcd.line(0) == "Hello I2C!      ");
        CHECK(lcd.line(1) == "Line 2          ");
        CHECK(lcd.backlight());
        lcd_byte(0x01u, 0u);
        CHECK(lcd.line(0) == std::string(16, ' '));
        pcf_write(0x00u);
        CHECK(!lcd.backlight());

        // AT24C32 16-bit write + Sr readback
        CHECK_EQ(eep.read_byte(0x0123u), 0xFFu);
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x08u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>(0x50u << 1u));
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, 0x01u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, 0x23u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, 0xABu);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, 0xCDu);
        i2c_stop(t, kTwcr);
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x08u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>(0x50u << 1u));
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, 0x01u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, 0x23u);
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x10u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>((0x50u << 1u) | 1u));
        CHECK_EQ(i2c_rx(t, kTwcr, kTwdr, true), 0xABu);
        CHECK_EQ(i2c_rx(t, kTwcr, kTwdr, false), 0xCDu);
        i2c_stop(t, kTwcr);

        // BH1750 lux * 1.2 big-endian
        bh.set_lux(1000.0f);
        CHECK_EQ(i2c_start(t, kTwcr, kTwsr), 0x08u);
        (void) i2c_tx(t, kTwcr, kTwsr, kTwdr, static_cast<uint8_t>((0x23u << 1u) | 1u));
        CHECK_EQ(i2c_rx(t, kTwcr, kTwdr, true), 0x04u);
        CHECK_EQ(i2c_rx(t, kTwcr, kTwdr, false), 0xB0u); // 1200
        i2c_stop(t, kTwcr);

        mcu.detach_i2c_device(&rtc);
        mcu.detach_i2c_device(&lcd);
        mcu.detach_i2c_device(&eep);
        mcu.detach_i2c_device(&bh);
    }

    // 4. Internal veeprom via AVR CPU instructions (ATmega328PB & ATmega32) + ATmega32 TWI
    {
        atmega32 mcu(McuModel::ATmega328PB);
        mcu.init();
        std::vector<uint8_t> bin;
        // Addr 0x0105, write 0x5A with EEMPE then EEPE
        emit16(bin, op_ldi(16, 0x01u)); emit16(bin, op_out(0x22u, 16));
        emit16(bin, op_ldi(16, 0x05u)); emit16(bin, op_out(0x21u, 16));
        emit16(bin, op_ldi(16, 0x5Au)); emit16(bin, op_out(0x20u, 16));
        emit16(bin, op_ldi(16, 0x04u)); emit16(bin, op_out(0x1Fu, 16)); // EEMPE
        emit16(bin, op_ldi(16, 0x02u)); emit16(bin, op_out(0x1Fu, 16)); // EEPE
        // Attempt write 0x99 without EEMPE -> ignored
        emit16(bin, op_ldi(16, 0x99u)); emit16(bin, op_out(0x20u, 16));
        emit16(bin, op_ldi(16, 0x02u)); emit16(bin, op_out(0x1Fu, 16));
        // Attempt write 0x99 with EEMPE|EEPE simultaneously -> ignored
        emit16(bin, op_ldi(16, 0x06u)); emit16(bin, op_out(0x1Fu, 16));
        // Read into r20
        emit16(bin, op_ldi(16, 0x01u)); emit16(bin, op_out(0x1Fu, 16)); // EERE
        emit16(bin, op_in(20, 0x20u));
        // Write-only (EEPM=2 -> 0x20) with 0x0F -> 0x5A & 0x0F = 0x0A into r21
        emit16(bin, op_ldi(16, 0x0Fu)); emit16(bin, op_out(0x20u, 16));
        emit16(bin, op_ldi(16, 0x24u)); emit16(bin, op_out(0x1Fu, 16));
        emit16(bin, op_ldi(16, 0x22u)); emit16(bin, op_out(0x1Fu, 16));
        emit16(bin, op_ldi(16, 0x01u)); emit16(bin, op_out(0x1Fu, 16));
        emit16(bin, op_in(21, 0x20u));
        // Erase-only (EEPM=1 -> 0x10) -> 0xFF into r22
        emit16(bin, op_ldi(16, 0x14u)); emit16(bin, op_out(0x1Fu, 16));
        emit16(bin, op_ldi(16, 0x12u)); emit16(bin, op_out(0x1Fu, 16));
        emit16(bin, op_ldi(16, 0x01u)); emit16(bin, op_out(0x1Fu, 16));
        emit16(bin, op_in(22, 0x20u));
        emit16(bin, op_rjmp(-1));
        mcu.flash_bytes(bin.data(), bin.size());
        for (int i = 0; i < 64; ++i) mcu.step();
        CHECK_EQ(mcu.cpu()->get_reg(20), 0x5Au);
        CHECK_EQ(mcu.cpu()->get_reg(21), 0x0Au);
        CHECK_EQ(mcu.cpu()->get_reg(22), 0xFFu);

        // Persistence across MCU reset
        mcu.eeprom()->write_byte(0x0042u, 0xC3u);
        mcu.reset();
        CHECK_EQ(mcu.eeprom()->read_byte(0x0042u), 0xC3u);

        // ATmega32 EEPROM (0x1C..0x1F) + TWI (0x01/0x03/0x36)
        atmega32 m32(McuModel::ATmega32);
        m32.init();
        CHECK(m32.eeprom() != nullptr);
        CHECK(m32.twi() != nullptr);
        std::vector<uint8_t> b32;
        emit16(b32, op_ldi(16, 0x00u)); emit16(b32, op_out(0x1Fu, 16));
        emit16(b32, op_ldi(16, 0x10u)); emit16(b32, op_out(0x1Eu, 16));
        emit16(b32, op_ldi(16, 0x7Eu)); emit16(b32, op_out(0x1Du, 16));
        emit16(b32, op_ldi(16, 0x04u)); emit16(b32, op_out(0x1Cu, 16));
        emit16(b32, op_ldi(16, 0x02u)); emit16(b32, op_out(0x1Cu, 16));
        emit16(b32, op_rjmp(-1));
        m32.flash_bytes(b32.data(), b32.size());
        for (int i = 0; i < 16; ++i) m32.step();
        CHECK_EQ(m32.eeprom()->read_byte(0x10u), 0x7Eu);
        m32.reset();
        CHECK_EQ(m32.eeprom()->read_byte(0x10u), 0x7Eu);

        atmegavm::Bh1750Device bh32(0x23u);
        m32.attach_i2c_device(&bh32);
        CHECK_EQ(i2c_start(m32.twi(), 0x36, 0x01), 0x08u);
        CHECK_EQ(i2c_tx(m32.twi(), 0x36, 0x01, 0x03, static_cast<uint8_t>((0x23u << 1u) | 1u)), 0x40u);
        CHECK_EQ(i2c_rx(m32.twi(), 0x36, 0x03, true), 0x02u);
        CHECK_EQ(i2c_rx(m32.twi(), 0x36, 0x03, false), 0x1Cu); // 450 * 1.2 = 540
        i2c_stop(m32.twi(), 0x36);
        m32.detach_i2c_device(&bh32);
    }

    // 5. .board JSON parsing, preset 7, SpicboardUi slider propagation & set_mcu_model survival
    {
        const std::string json = R"({
            "name": "I2C Custom",
            "mcu": "atmega328p",
            "components": [
                { "type": "oled", "addr": "0x3D", "rotate_180": true },
                { "type": "lcd2004", "addr": "0x3F", "blue": true },
                { "type": "bme280", "addr": "0x76", "temp_c": 30.5, "pressure_hpa": 1005.0, "humidity_pct": 55.0 },
                { "type": "bmp280", "addr": "0x77" },
                { "type": "bh1750", "addr": "0x01", "lux": 800 },
                { "type": "ds3231", "addr": 104 },
                { "type": "at24c", "addr": "0x51", "size": 8192 }
            ]
        })";
        atmegavm::BoardConfig cfg;
        std::string err;
        CHECK(atmegavm::load_board_config_from_string(json, cfg, err));
        CHECK(cfg.has_oled && cfg.oled_addr == 0x3Du && cfg.oled_rotate_180);
        CHECK_EQ(cfg.lcds.size(), 1u);
        CHECK(cfg.lcds[0].addr == 0x3Fu && cfg.lcds[0].cols == 20 && cfg.lcds[0].rows == 4 && cfg.lcds[0].blue);
        CHECK_EQ(cfg.i2c_devices.size(), 5u);
        CHECK(cfg.i2c_devices[2].addr == 0x23u); // reserved 0x01 falls back to default 0x23
        CHECK(cfg.i2c_devices[3].addr == 0x68u);
        CHECK_EQ(cfg.i2c_devices[4].size_bytes, 8192u);

        atmegavm::BoardConfig lab_file, lab_preset;
        CHECK(atmegavm::load_board_config_from_file("boards/arduino_uno_i2c.board", lab_file, err));
        CHECK(atmegavm::load_board_preset_or_file("uno_i2c", lab_preset, err));
        CHECK_EQ(lab_file.leds.size(), 5u);
        CHECK_EQ(lab_file.lcds.size(), 1u);
        CHECK_EQ(lab_file.i2c_devices.size(), 4u);
        CHECK(lab_file.has_oled && lab_preset.name == "Arduino I2C Lab");

        SpicboardUi ui;
        CHECK(ui.load_board_spec("uno_i2c"));
        CHECK_EQ(ui.lcd_count(), 1u);
        CHECK_EQ(ui.i2c_device_count(), 6u); // 23, 27, 3C, 50, 68, 76
        CHECK_EQ(ui.analog_count(), 3u);     // TEMP, HUM, LUX
        ui.set_i2c_trace(true);
        ui.set_analog_pct(0, 100); // TEMP -> 50.0 C (adc_T = 320000 + 256000 = 576000)
        ui.set_analog_pct(2, 50);  // LUX  -> 5000 lx (raw = 6000 = 0x1770)

        vtwi *t = ui.mcu()->twi();
        CHECK_EQ(i2c_start(t, 0x9C, 0x99), 0x08u);
        CHECK_EQ(i2c_tx(t, 0x9C, 0x99, 0x9B, static_cast<uint8_t>((0x23u << 1u) | 1u)), 0x40u);
        uint16_t bh_raw = static_cast<uint16_t>((i2c_rx(t, 0x9C, 0x9B, true) << 8u) | i2c_rx(t, 0x9C, 0x9B, false));
        i2c_stop(t, 0x9C);
        CHECK_EQ(bh_raw, 6000u);
        CHECK(ui.usart_log().find("[I2C]") != std::string::npos);

        // Verify BME280 temp updated and survives set_mcu_model -> ATmega32 re-attach (at default/attached)
        ui.force_render();
        ui.set_mcu_model(McuModel::ATmega32);
        CHECK_EQ(ui.lcd_count(), 1u);
        CHECK_EQ(ui.i2c_device_count(), 6u);
        CHECK_EQ(i2c_start(ui.mcu()->twi(), 0x36, 0x01), 0x08u);
        CHECK_EQ(i2c_tx(ui.mcu()->twi(), 0x36, 0x01, 0x03, static_cast<uint8_t>(0x76u << 1u)), 0x18u);
        CHECK_EQ(i2c_tx(ui.mcu()->twi(), 0x36, 0x01, 0x03, 0xD0u), 0x28u);
        CHECK_EQ(i2c_start(ui.mcu()->twi(), 0x36, 0x01), 0x10u);
        CHECK_EQ(i2c_tx(ui.mcu()->twi(), 0x36, 0x01, 0x03, static_cast<uint8_t>((0x76u << 1u) | 1u)), 0x40u);
        CHECK_EQ(i2c_rx(ui.mcu()->twi(), 0x36, 0x03, false), 0x60u);
        i2c_stop(ui.mcu()->twi(), 0x36);

        ui.select_board_preset(0);
        CHECK_EQ(ui.i2c_device_count(), 0u);
        CHECK_EQ(ui.lcd_count(), 0u);
    }
}

void test_mcp_and_settings() {
    using atmegavm::Json;
    using atmegavm::McpServer;

    // 1. JSON round-trip, \uXXXX escapes, base64, hex
    {
        std::string err;
        Json j;
        CHECK(Json::parse("{\"a\":-42,\"b\":true,\"c\":null,\"d\":\"hi\\n\\u0041\",\"e\":[1,2.5,{}]}", j, err));
        CHECK_EQ(j.get_i64("a"), -42);
        CHECK(j.get_bool("b"));
        CHECK(j.get("c") && j.get("c")->is_null());
        CHECK(j.get_str("d") == "hi\nA");
        Json j2;
        CHECK(Json::parse(j.dump(), j2, err));
        CHECK(j2.get_str("d") == "hi\nA");
        CHECK(!Json::parse("{bad", j2, err));

        const std::vector<uint8_t> raw = {0x00u, 0x01u, 0x7Fu, 0x80u, 0xFFu};
        std::vector<uint8_t> dec;
        CHECK(atmegavm::base64_decode(atmegavm::base64_encode(raw.data(), raw.size()), dec));
        CHECK(dec == raw);
        CHECK(atmegavm::hex_decode("0x00 01:7f,80ff", dec));
        CHECK(dec == raw);
        CHECK(!atmegavm::hex_decode("abc", dec));
    }

    // 2. PNG encoder structure & 7-segment decoder
    {
        std::vector<uint32_t> fb(64u * 32u, 0x00112233u);
        for (int x = 10; x < 30; ++x) fb[5u * 64u + static_cast<size_t>(x)] = 0x00FF8800u;
        std::vector<uint8_t> png;
        CHECK(atmegavm::encode_png_rgb24(fb.data(), 64, 32, 0, 0, 64, 32, 1, png));
        CHECK(png.size() > 33u);
        CHECK(png[0] == 137u && png[1] == 'P' && png[2] == 'N' && png[3] == 'G');
        CHECK(png[12] == 'I' && png[13] == 'H' && png[14] == 'D' && png[15] == 'R');
        CHECK_EQ(png[19], 64u);
        CHECK_EQ(png[23], 32u);
        CHECK(png[png.size() - 8u] == 'I' && png[png.size() - 7u] == 'E' &&
              png[png.size() - 6u] == 'N' && png[png.size() - 5u] == 'D');

        CHECK_EQ(McpServer::decode_seg7_mask(0x3Fu), '0');
        CHECK_EQ(McpServer::decode_seg7_mask(0x66u), '4');
        CHECK_EQ(McpServer::decode_seg7_mask(0x5Bu), '2');
        CHECK_EQ(McpServer::decode_seg7_mask(0x79u), 'E');
        CHECK_EQ(McpServer::decode_seg7_mask(0x40u), '-');
        CHECK_EQ(McpServer::decode_seg7_mask(0x00u), ' ');
    }

    // 3. DNS-rebinding Host/Origin validators
    {
        CHECK(McpServer::is_allowed_host("127.0.0.1:7742", 7742u));
        CHECK(McpServer::is_allowed_host("localhost:7742", 7742u));
        CHECK(McpServer::is_allowed_host("127.0.0.1", 7742u));
        CHECK(!McpServer::is_allowed_host("127.0.0.1:9999", 7742u));
        CHECK(!McpServer::is_allowed_host("evil.com", 7742u));
        CHECK(!McpServer::is_allowed_host("localhost.evil.com:7742", 7742u));

        CHECK(McpServer::is_allowed_origin(""));
        CHECK(McpServer::is_allowed_origin("http://127.0.0.1:3000"));
        CHECK(McpServer::is_allowed_origin("http://localhost:8080/app"));
        CHECK(!McpServer::is_allowed_origin("http://localhost.evil.com"));
        CHECK(!McpServer::is_allowed_origin("https://evil.com"));
        CHECK(!McpServer::is_allowed_origin("null"));
    }

    // 4. AppSettings save/load round-trip
    {
        const std::string spath = "atmegavm_test_settings.tmp.cfg";
        atmegavm::AppSettings ws, rs;
        ws.mcp_enabled = true;
        ws.mcp_port = 8123u;
        ws.arduino_tcp_enabled = true;
        ws.arduino_tcp_port = 4123u;
        ws.adc_noise_lsb = 4u;
        ws.auto_reload = false;
        ws.i2c_trace = true;
        ws.oled_rotate_180 = true;
        std::string err;
        CHECK(atmegavm::save_app_settings(spath, ws, err));
        CHECK(atmegavm::load_app_settings(spath, rs, err));
        CHECK(rs.mcp_enabled && rs.mcp_port == 8123u);
        CHECK(rs.arduino_tcp_enabled && rs.arduino_tcp_port == 4123u);
        CHECK_EQ(rs.adc_noise_lsb, 4u);
        CHECK(!rs.auto_reload && rs.i2c_trace && rs.oled_rotate_180);
        std::remove(spath.c_str());
    }

    // 5. MCP JSON-RPC dispatch (initialize, tools/list, load_firmware, step, regs, memory, seg7, sensor, screenshot, i2c)
    {
        SpicboardUi ui;
        McpServer mcp(&ui);
        auto call_rpc = [&](const Json &req) -> Json {
            std::string rep;
            bool notif = false;
            CHECK(mcp.handle_jsonrpc(req.dump(), rep, notif));
            CHECK(!notif);
            Json out;
            std::string err;
            CHECK(Json::parse(rep, out, err));
            return out;
        };
        auto call_tool = [&](const char *name, Json args) -> Json {
            Json req = Json::object()
                .set("jsonrpc", "2.0")
                .set("id", Json::integer(1))
                .set("method", "tools/call")
                .set("params", Json::object().set("name", name).set("arguments", std::move(args)));
            Json r = call_rpc(req);
            CHECK(r.get("result") != nullptr);
            return *r.get("result");
        };

        Json init = call_rpc(Json::object().set("jsonrpc", "2.0").set("id", Json::integer(1))
                                 .set("method", "initialize")
                                 .set("params", Json::object().set("protocolVersion", "2025-03-26")));
        CHECK(init.get("result")->get_str("protocolVersion") == "2025-03-26");

        std::string nrep;
        bool notif = false;
        CHECK(mcp.handle_jsonrpc("{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}", nrep, notif));
        CHECK(notif && nrep.empty());

        Json tl = call_rpc(Json::object().set("jsonrpc", "2.0").set("id", Json::integer(2)).set("method", "tools/list"));
        const Json *tools = tl.get("result")->get("tools");
        CHECK(tools && tools->is_array());
        CHECK_EQ(tools->arr.size(), 24u);
        auto check_schema = [](auto &self, const Json &node) -> void {
            CHECK(node.is_object());
            const std::string t = node.get_str("type");
            if (t == "array") {
                const Json *items = node.get("items");
                CHECK(items && items->is_object());
                if (items && items->is_object()) self(self, *items);
            } else if (t == "object") {
                const Json *props = node.get("properties");
                CHECK(props && props->is_object());
                if (props && props->is_object()) {
                    for (const auto &kv : props->obj) {
                        self(self, kv.second);
                    }
                }
            }
        };
        bool checked_write_memory = false;
        bool checked_screenshot = false;
        for (const Json &tool : tools->arr) {
            const Json *schema = tool.get("inputSchema");
            CHECK(schema && schema->is_object() && schema->get_str("type") == "object");
            if (schema && schema->is_object()) check_schema(check_schema, *schema);
            const std::string tname = tool.get_str("name");
            if (tname == "write_memory") {
                const Json *bytes = schema->get("properties")->get("bytes");
                CHECK(bytes && bytes->get_str("type") == "array");
                CHECK(bytes && bytes->get("items") && bytes->get("items")->get_str("type") == "integer");
                CHECK(bytes && bytes->get("items") && bytes->get("items")->get_str("description") == "Byte 0..255");
                checked_write_memory = true;
            } else if (tname == "screenshot") {
                const Json *rect = schema->get("properties")->get("rect");
                CHECK(rect && rect->get_str("type") == "object");
                const Json *rprops = rect ? rect->get("properties") : nullptr;
                CHECK(rprops && rprops->is_object());
                if (rprops && rprops->is_object()) {
                    for (const char *k : {"x", "y", "w", "h"}) {
                        CHECK(rprops->get(k) && rprops->get(k)->get_str("type") == "integer");
                    }
                }
                checked_screenshot = true;
            }
        }
        CHECK(checked_write_memory && checked_screenshot);

        // Load Breadboard XL + display '4' on static CC 7-seg D3 (PA7 enable, PB=0x66) and light C0 LED (PC0)
        CHECK(!call_tool("set_board", Json::object().set("spec", "breadboard")).get_bool("isError"));
        std::vector<uint8_t> bin;
        emit16(bin, op_ldi(16, 0xFFu)); emit16(bin, op_out(portx::DDRB, 16));
        emit16(bin, op_ldi(16, 0x66u)); emit16(bin, op_out(portx::PORTB, 16)); // '4'
        emit16(bin, op_ldi(16, 0x80u)); emit16(bin, op_out(portx::DDRA, 16));
        emit16(bin, op_ldi(16, 0x80u)); emit16(bin, op_out(portx::PORTA, 16)); // D3 enable
        emit16(bin, op_ldi(16, 0x01u)); emit16(bin, op_out(portx::DDRC, 16));
        emit16(bin, op_ldi(16, 0x01u)); emit16(bin, op_out(portx::PORTC, 16)); // LED C0
        emit16(bin, op_ldi(17, 0x42u));
        emit16(bin, op_rjmp(-1));
        CHECK(!call_tool("load_firmware", Json::object()
                             .set("base64", atmegavm::base64_encode(bin.data(), bin.size()))
                             .set("format", "bin")
                             .set("pause", Json::boolean(true))).get_bool("isError"));
        CHECK(!call_tool("step", Json::object().set("count", Json::integer(128)).set("jit", Json::boolean(false))).get_bool("isError"));

        Json regs = *call_tool("get_registers", Json::object()).get("structuredContent");
        CHECK_EQ(regs.get("regs")->arr[17].i, 0x42);

        CHECK(!call_tool("set_register", Json::object().set("name", "r18").set("value", Json::integer(0x99))).get_bool("isError"));
        regs = *call_tool("get_registers", Json::object()).get("structuredContent");
        CHECK_EQ(regs.get("regs")->arr[18].i, 0x99);

        CHECK(!call_tool("write_memory", Json::object().set("space", "eeprom").set("address", Json::integer(10)).set("hex", "cafe")).get_bool("isError"));
        Json mem = *call_tool("read_memory", Json::object().set("space", "eeprom").set("address", Json::integer(10)).set("length", Json::integer(2))).get("structuredContent");
        CHECK(mem.get_str("hex") == "cafe");

        Json seg = *call_tool("get_seg7", Json::object()).get("structuredContent");
        CHECK(seg.get_str("text") == "4   ");
        Json leds = *call_tool("get_leds", Json::object()).get("structuredContent");
        CHECK(leds.get("leds")->arr[0].get_bool("lit"));
        CHECK(!leds.get("leds")->arr[1].get_bool("lit"));

        // Cropped seg7 screenshot returns valid PNG image content
        Json shot = call_tool("screenshot", Json::object().set("region", "seg7"));
        CHECK(!shot.get_bool("isError"));
        CHECK_EQ(shot.get("content")->arr.size(), 2u);
        CHECK(shot.get("content")->arr[1].get_str("type") == "image");
        CHECK(shot.get("content")->arr[1].get_str("mimeType") == "image/png");
        std::vector<uint8_t> spng;
        CHECK(atmegavm::base64_decode(shot.get("content")->arr[1].get_str("data"), spng));
        CHECK(spng.size() > 64u && spng[0] == 137u && spng[1] == 'P');

        // Switch to Arduino I2C Lab, set BME280 sensor, probe chip ID via i2c_transfer
        CHECK(!call_tool("set_board", Json::object().set("spec", "uno_i2c")).get_bool("isError"));
        CHECK(!call_tool("set_sensor", Json::object().set("type", "bme280").set("temp_c", Json::number(31.5)).set("humidity_pct", Json::number(72.0))).get_bool("isError"));
        Json xfer = *call_tool("i2c_transfer", Json::object().set("addr", Json::integer(0x76)).set("write_hex", "d0").set("read_len", Json::integer(1))).get("structuredContent");
        CHECK(xfer.get_bool("ack") && xfer.get_str("read_hex") == "60");

        // Button & GPIO & resource read
        CHECK(!call_tool("set_board", Json::object().set("spec", "uno")).get_bool("isError"));
        Json bt = *call_tool("set_button", Json::object().set("label", "BTN D2").set("pressed", Json::boolean(true))).get("structuredContent");
        CHECK(bt.get_bool("pressed"));
        Json res_r = call_rpc(Json::object().set("jsonrpc", "2.0").set("id", Json::integer(9))
                                  .set("method", "resources/read")
                                  .set("params", Json::object().set("uri", "atmegavm://state")));
        CHECK(res_r.get("result")->get("contents")->arr[0].get_str("mimeType") == "application/json");
    }

    // 6. Real loopback TCP HTTP test (200 OK on /health & /mcp, 403 on evil Host & Origin)
    {
        SpicboardUi ui;
        McpServer mcp(&ui);
        std::string err;
        CHECK(mcp.start(0u, err));
        CHECK(mcp.is_listening() && mcp.bound_port() > 0u);

        auto http_raw = [&](const std::string &req) -> std::string {
#ifdef _WIN32
            SOCKET cs = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
            if (cs == INVALID_SOCKET) return {};
#else
            int cs = ::socket(AF_INET, SOCK_STREAM, 0);
            if (cs < 0) return {};
#endif
            sockaddr_in dst{};
            dst.sin_family = AF_INET;
            dst.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            dst.sin_port = htons(mcp.bound_port());
            if (::connect(cs, reinterpret_cast<const sockaddr *>(&dst), sizeof(dst)) != 0) {
#ifdef _WIN32
                closesocket(cs);
#else
                ::close(cs);
#endif
                return {};
            }
            ::send(cs, req.data(), static_cast<int>(req.size()), 0);
            std::string resp;
            char buf[2048];
            for (int i = 0; i < 60; ++i) {
                mcp.poll(i * 5);
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                mcp.poll(i * 5 + 1);
                fd_set rfds; FD_ZERO(&rfds); FD_SET(cs, &rfds);
                timeval tv{0, 2000};
                if (::select(static_cast<int>(cs) + 1, &rfds, nullptr, nullptr, &tv) > 0) {
                    int n = static_cast<int>(::recv(cs, buf, sizeof(buf), 0));
                    if (n > 0) resp.append(buf, static_cast<size_t>(n));
                    else break;
                }
            }
#ifdef _WIN32
            closesocket(cs);
#else
            ::close(cs);
#endif
            return resp;
        };

        const std::string hp = "127.0.0.1:" + std::to_string(mcp.bound_port());
        std::string r_health = http_raw("GET /health HTTP/1.1\r\nHost: " + hp + "\r\n\r\n");
        CHECK(r_health.find("HTTP/1.1 200 OK") == 0u);
        CHECK(r_health.find("\"loopback_only\":true") != std::string::npos);

        std::string r_evil_host = http_raw("GET /health HTTP/1.1\r\nHost: evil.example\r\n\r\n");
        CHECK(r_evil_host.find("HTTP/1.1 403 Forbidden") == 0u);

        std::string r_evil_orig = http_raw("POST /mcp HTTP/1.1\r\nHost: " + hp + "\r\nOrigin: https://evil.example\r\nContent-Length: 2\r\n\r\n{}");
        CHECK(r_evil_orig.find("HTTP/1.1 403 Forbidden") == 0u);

        std::string ping_body = "{\"jsonrpc\":\"2.0\",\"id\":7,\"method\":\"ping\"}";
        std::string r_ping = http_raw("POST /mcp HTTP/1.1\r\nHost: " + hp + "\r\nContent-Type: application/json\r\nContent-Length: " +
                                      std::to_string(ping_body.size()) + "\r\n\r\n" + ping_body);
        CHECK(r_ping.find("HTTP/1.1 200 OK") == 0u);
        CHECK(r_ping.find("\"id\":7") != std::string::npos);
        CHECK_EQ(mcp.request_count(), 1u);

        // Settings panel UI interaction (open, edit MCP port, apply, Escape closes)
        bool got_en = false; uint16_t got_port = 0;
        ui.set_on_apply_mcp([&](bool en, uint16_t p) {
            got_en = en; got_port = p;
            SpicboardUi::McpUiStatus st; st.enabled = en; st.listening = en; st.port = p;
            ui.set_mcp_status(st);
        });
        ui.set_settings_open(true);
        CHECK(ui.settings_open());
        ui.handle_event({UiEvent::Type::MouseDown, 480, 194, 0}); // focus MCP port field
        for (int i = 0; i < 4; ++i) ui.handle_event({UiEvent::Type::KeyDown, 0, 0, UiEvent::kKeyBackspace});
        for (char c : std::string("9001")) ui.handle_event({UiEvent::Type::KeyDown, 0, 0, c});
        ui.handle_event({UiEvent::Type::KeyDown, 0, 0, UiEvent::kKeyEnter});
        CHECK_EQ(got_port, 9001u);
        ui.handle_event({UiEvent::Type::MouseDown, 470, 160, 0}); // toggle MCP: ON
        CHECK(got_en && got_port == 9001u);
        ui.force_render();
        CHECK(ui.handle_escape());
        CHECK(!ui.settings_open());
        CHECK(!ui.handle_escape());
        mcp.stop();
    }

    // 7. Regression: Arduino HardwareSerial::write() + flush() clears stale TXC0 right after UDR0 write
    {
        atmega32 mcu(McuModel::ATmega328PB);
        mcu.init();
        std::string out;
        mcu.set_tx_callback([&](uint8_t c) { out.push_back(static_cast<char>(c)); });
        std::vector<uint8_t> bin;
        emit16(bin, op_ldi(16, 'A'));  emit_sts(bin, 0x00C6u, 16); // UDR0 = 'A'
        emit_lds(bin, 16, 0x00C0u);                                 // r16 = UCSR0A
        emit16(bin, op_andi(16, 0x03u));
        emit16(bin, op_ori(16, 0x40u)); emit_sts(bin, 0x00C0u, 16); // W1C TXC0 immediately after write
        emit16(bin, op_rjmp(-1));
        mcu.flash_bytes(bin.data(), bin.size());
        mcu.run_cycles(200u, vjit::is_supported());
        uint16_t ucsra = 0;
        mcu.usart()->in(0xA0, &ucsra);
        CHECK(out == "A");
        CHECK((ucsra & 0x40u) != 0u); // Deferred TXC0 must assert after shift-out completes
        mcu.usart()->out(0xA0, 0x40u); // Subsequent W1C clears it permanently when idle
        mcu.usart()->in(0xA0, &ucsra);
        CHECK((ucsra & 0x40u) == 0u);
    }
}

} // namespace

int main() {
    test_alu_and_flags();
    test_indirect_loads_stores_and_skips();
    test_stack_call_ret_and_safety();
    test_peripherals_usart_ports_adc_reset();
    test_signal_bus_resolution();
    test_jit_differential_all_ops();
    test_bug_hunt_regressions();
    test_jit_differential_fuzzer();
    test_jit_loop_and_benchmark();
    test_board_config_and_dynamic_ui();
    test_firmware_loader_elf_and_hex();
    test_atmega328pb_io_ports_and_mulsu();
    test_timers_irqs_sleep_and_sei_delay();
    test_spi_twi_oled_usart_adc_vcd_and_v3_ui();
    test_security_and_hardening();
    test_arduino_uno_pwm_autoreload_and_stk500();
    test_i2c_peripherals_and_eeprom();
    test_mcp_and_settings();

    printf("atmegavm_tests: %d passed, %d failed\n", g_passed, g_failed);
    return (g_failed == 0) ? EXIT_SUCCESS : EXIT_FAILURE;
}
