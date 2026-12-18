#include "spicboard_ui.h"
#include "arduino_link.h"
#include "firmware_loader.h"
#include "path_util.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>

namespace {

// Compact 5x7 ASCII font for printable characters 0x20..0x7E (5 columns, LSB = top pixel)
static const uint8_t kFont5x7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00}, // ' '
    {0x00,0x00,0x5F,0x00,0x00}, // '!'
    {0x00,0x07,0x00,0x07,0x00}, // '"'
    {0x14,0x7F,0x14,0x7F,0x14}, // '#'
    {0x24,0x2A,0x7F,0x2A,0x12}, // '$'
    {0x23,0x13,0x08,0x64,0x62}, // '%'
    {0x36,0x49,0x55,0x22,0x50}, // '&'
    {0x00,0x05,0x03,0x00,0x00}, // '''
    {0x00,0x1C,0x22,0x41,0x00}, // '('
    {0x00,0x41,0x22,0x1C,0x00}, // ')'
    {0x14,0x08,0x3E,0x08,0x14}, // '*'
    {0x08,0x08,0x3E,0x08,0x08}, // '+'
    {0x00,0x50,0x30,0x00,0x00}, // ','
    {0x08,0x08,0x08,0x08,0x08}, // '-'
    {0x00,0x60,0x60,0x00,0x00}, // '.'
    {0x20,0x10,0x08,0x04,0x02}, // '/'
    {0x3E,0x51,0x49,0x45,0x3E}, // '0'
    {0x00,0x42,0x7F,0x40,0x00}, // '1'
    {0x42,0x61,0x51,0x49,0x46}, // '2'
    {0x21,0x41,0x45,0x4B,0x31}, // '3'
    {0x18,0x14,0x12,0x7F,0x10}, // '4'
    {0x27,0x45,0x45,0x45,0x39}, // '5'
    {0x3C,0x4A,0x49,0x49,0x30}, // '6'
    {0x01,0x71,0x09,0x05,0x03}, // '7'
    {0x36,0x49,0x49,0x49,0x36}, // '8'
    {0x06,0x49,0x49,0x29,0x1E}, // '9'
    {0x00,0x36,0x36,0x00,0x00}, // ':'
    {0x00,0x56,0x36,0x00,0x00}, // ';'
    {0x08,0x14,0x22,0x41,0x00}, // '<'
    {0x14,0x14,0x14,0x14,0x14}, // '='
    {0x00,0x41,0x22,0x14,0x08}, // '>'
    {0x02,0x01,0x51,0x09,0x06}, // '?'
    {0x32,0x49,0x79,0x41,0x3E}, // '@'
    {0x7E,0x11,0x11,0x11,0x7E}, // 'A'
    {0x7F,0x49,0x49,0x49,0x36}, // 'B'
    {0x3E,0x41,0x41,0x41,0x22}, // 'C'
    {0x7F,0x41,0x41,0x22,0x1C}, // 'D'
    {0x7F,0x49,0x49,0x49,0x41}, // 'E'
    {0x7F,0x09,0x09,0x09,0x01}, // 'F'
    {0x3E,0x41,0x49,0x49,0x7A}, // 'G'
    {0x7F,0x08,0x08,0x08,0x7F}, // 'H'
    {0x00,0x41,0x7F,0x41,0x00}, // 'I'
    {0x20,0x40,0x41,0x3F,0x01}, // 'J'
    {0x7F,0x08,0x14,0x22,0x41}, // 'K'
    {0x7F,0x40,0x40,0x40,0x40}, // 'L'
    {0x7F,0x02,0x0C,0x02,0x7F}, // 'M'
    {0x7F,0x04,0x08,0x10,0x7F}, // 'N'
    {0x3E,0x41,0x41,0x41,0x3E}, // 'O'
    {0x7F,0x09,0x09,0x09,0x06}, // 'P'
    {0x3E,0x41,0x51,0x21,0x5E}, // 'Q'
    {0x7F,0x09,0x19,0x29,0x46}, // 'R'
    {0x46,0x49,0x49,0x49,0x31}, // 'S'
    {0x01,0x01,0x7F,0x01,0x01}, // 'T'
    {0x3F,0x40,0x40,0x40,0x3F}, // 'U'
    {0x1F,0x20,0x40,0x20,0x1F}, // 'V'
    {0x3F,0x40,0x38,0x40,0x3F}, // 'W'
    {0x63,0x14,0x08,0x14,0x63}, // 'X'
    {0x07,0x08,0x70,0x08,0x07}, // 'Y'
    {0x61,0x51,0x49,0x45,0x43}, // 'Z'
    {0x00,0x7F,0x41,0x41,0x00}, // '['
    {0x02,0x04,0x08,0x10,0x20}, // '\'
    {0x00,0x41,0x41,0x7F,0x00}, // ']'
    {0x04,0x02,0x01,0x02,0x04}, // '^'
    {0x40,0x40,0x40,0x40,0x40}, // '_'
    {0x00,0x01,0x02,0x04,0x00}, // '`'
    {0x20,0x54,0x54,0x54,0x78}, // 'a'
    {0x7F,0x48,0x44,0x44,0x38}, // 'b'
    {0x38,0x44,0x44,0x44,0x20}, // 'c'
    {0x38,0x44,0x44,0x48,0x7F}, // 'd'
    {0x38,0x54,0x54,0x54,0x18}, // 'e'
    {0x08,0x7E,0x09,0x01,0x02}, // 'f'
    {0x0C,0x52,0x52,0x52,0x3E}, // 'g'
    {0x7F,0x08,0x04,0x04,0x78}, // 'h'
    {0x00,0x44,0x7D,0x40,0x00}, // 'i'
    {0x20,0x40,0x44,0x3D,0x00}, // 'j'
    {0x7F,0x10,0x28,0x44,0x00}, // 'k'
    {0x00,0x41,0x7F,0x40,0x00}, // 'l'
    {0x7C,0x04,0x18,0x04,0x78}, // 'm'
    {0x7C,0x08,0x04,0x04,0x78}, // 'n'
    {0x38,0x44,0x44,0x44,0x38}, // 'o'
    {0x7C,0x14,0x14,0x14,0x08}, // 'p'
    {0x08,0x14,0x14,0x18,0x7C}, // 'q'
    {0x7C,0x08,0x04,0x04,0x08}, // 'r'
    {0x48,0x54,0x54,0x54,0x20}, // 's'
    {0x04,0x3F,0x44,0x40,0x20}, // 't'
    {0x3C,0x40,0x40,0x20,0x7C}, // 'u'
    {0x1C,0x20,0x40,0x20,0x1C}, // 'v'
    {0x3C,0x40,0x30,0x40,0x3C}, // 'w'
    {0x44,0x28,0x10,0x28,0x44}, // 'x'
    {0x0C,0x50,0x50,0x50,0x3C}, // 'y'
    {0x44,0x64,0x54,0x4C,0x44}, // 'z'
    {0x00,0x08,0x36,0x41,0x00}, // '{'
    {0x00,0x00,0x7F,0x00,0x00}, // '|'
    {0x00,0x41,0x36,0x08,0x00}, // '}'
    {0x08,0x04,0x08,0x10,0x08}, // '~'
};

// Palette (dark hardware workbench theme)
constexpr uint32_t kBgColor      = 0x0F131Au;
constexpr uint32_t kPanelColor   = 0x171D28u;
constexpr uint32_t kPcbColor     = 0x133024u; // Classic PCB green
constexpr uint32_t kPcbBorder    = 0x245640u;
constexpr uint32_t kBorderColor  = 0x2A3446u;
constexpr uint32_t kTextPrimary  = 0xE6EDF3u;
constexpr uint32_t kTextMuted    = 0x8B98A9u;
constexpr uint32_t kAccentBlue   = 0x3B82F6u;
constexpr uint32_t kAccentGreen  = 0x22C55Eu;
constexpr uint32_t kAccentAmber  = 0xF59E0Bu;
constexpr uint32_t kBtnBg        = 0x222A39u;
constexpr uint32_t kBtnHover     = 0x2D384Cu;
constexpr uint32_t kBtnActive    = 0x2563EBu;
constexpr uint32_t kTermBg       = 0x0B0F16u;

uint32_t rgb(uint8_t r, uint8_t g, uint8_t b) {
    return (static_cast<uint32_t>(r) << 16u) | (static_cast<uint32_t>(g) << 8u) | b;
}

// Compact AVR assembler for genuine built-in ATmega32 firmware demos
struct AvrAsm {
    std::vector<uint16_t> words;

    uint16_t here() const { return static_cast<uint16_t>(words.size()); }
    void emit(uint16_t op) { words.push_back(op); }

    void ldi(uint8_t d, uint8_t k) {
        emit(static_cast<uint16_t>(0xE000u | ((k & 0xF0u) << 4u) | ((d - 16u) << 4u) | (k & 0x0Fu)));
    }
    void out(uint8_t io, uint8_t r) {
        emit(static_cast<uint16_t>(0xB800u | ((io & 0x30u) << 5u) | ((r & 0x1Fu) << 4u) | (io & 0x0Fu)));
    }
    void in(uint8_t d, uint8_t io) {
        emit(static_cast<uint16_t>(0xB000u | ((io & 0x30u) << 5u) | ((d & 0x1Fu) << 4u) | (io & 0x0Fu)));
    }
    void add(uint8_t d, uint8_t r) {
        emit(static_cast<uint16_t>(0x0C00u | ((r & 0x10u) << 5u) | ((d & 0x1Fu) << 4u) | (r & 0x0Fu)));
    }
    void adc(uint8_t d, uint8_t r) {
        emit(static_cast<uint16_t>(0x1C00u | ((r & 0x10u) << 5u) | ((d & 0x1Fu) << 4u) | (r & 0x0Fu)));
    }
    void subi(uint8_t d, uint8_t k) {
        emit(static_cast<uint16_t>(0x5000u | ((k & 0xF0u) << 4u) | ((d - 16u) << 4u) | (k & 0x0Fu)));
    }
    void sbci(uint8_t d, uint8_t k) {
        emit(static_cast<uint16_t>(0x4000u | ((k & 0xF0u) << 4u) | ((d - 16u) << 4u) | (k & 0x0Fu)));
    }
    void andi(uint8_t d, uint8_t k) {
        emit(static_cast<uint16_t>(0x7000u | ((k & 0xF0u) << 4u) | ((d - 16u) << 4u) | (k & 0x0Fu)));
    }
    void ori(uint8_t d, uint8_t k) {
        emit(static_cast<uint16_t>(0x6000u | ((k & 0xF0u) << 4u) | ((d - 16u) << 4u) | (k & 0x0Fu)));
    }
    void eor(uint8_t d, uint8_t r) {
        emit(static_cast<uint16_t>(0x2400u | ((r & 0x10u) << 5u) | ((d & 0x1Fu) << 4u) | (r & 0x0Fu)));
    }
    void mov(uint8_t d, uint8_t r) {
        emit(static_cast<uint16_t>(0x2C00u | ((r & 0x10u) << 5u) | ((d & 0x1Fu) << 4u) | (r & 0x0Fu)));
    }
    void cpi(uint8_t d, uint8_t k) {
        emit(static_cast<uint16_t>(0x3000u | ((k & 0xF0u) << 4u) | ((d - 16u) << 4u) | (k & 0x0Fu)));
    }
    void inc(uint8_t d) { emit(static_cast<uint16_t>(0x9403u | ((d & 0x1Fu) << 4u))); }
    void dec(uint8_t d) { emit(static_cast<uint16_t>(0x940Au | ((d & 0x1Fu) << 4u))); }
    void com(uint8_t d) { emit(static_cast<uint16_t>(0x9400u | ((d & 0x1Fu) << 4u))); }
    void lsr(uint8_t d) { emit(static_cast<uint16_t>(0x9406u | ((d & 0x1Fu) << 4u))); }
    void adiw(uint8_t dp, uint8_t k) {
        uint8_t dd = static_cast<uint8_t>((dp - 24u) >> 1u);
        emit(static_cast<uint16_t>(0x9600u | ((k & 0x30u) << 2u) | ((dd & 3u) << 4u) | (k & 0x0Fu)));
    }
    void sbiw(uint8_t dp, uint8_t k) {
        uint8_t dd = static_cast<uint8_t>((dp - 24u) >> 1u);
        emit(static_cast<uint16_t>(0x9700u | ((k & 0x30u) << 2u) | ((dd & 3u) << 4u) | (k & 0x0Fu)));
    }
    void lpm_z_post(uint8_t d) { emit(static_cast<uint16_t>(0x9005u | ((d & 0x1Fu) << 4u))); }
    void lpm_z(uint8_t d) { emit(static_cast<uint16_t>(0x9004u | ((d & 0x1Fu) << 4u))); }
    void sbic(uint8_t io, uint8_t b) { emit(static_cast<uint16_t>(0x9900u | ((io & 0x1Fu) << 3u) | (b & 7u))); }
    void sbis(uint8_t io, uint8_t b) { emit(static_cast<uint16_t>(0x9B00u | ((io & 0x1Fu) << 3u) | (b & 7u))); }
    void sbrs(uint8_t r, uint8_t b) { emit(static_cast<uint16_t>(0xFE00u | ((r & 0x1Fu) << 4u) | (b & 7u))); }
    void ldd_y(uint8_t d, uint8_t q) {
        emit(static_cast<uint16_t>(0x8008u | ((q & 0x20u) << 8u) | ((q & 0x18u) << 7u) | ((d & 0x1Fu) << 4u) | (q & 0x07u)));
    }
    void std_y(uint8_t q, uint8_t r) {
        emit(static_cast<uint16_t>(0x8208u | ((q & 0x20u) << 8u) | ((q & 0x18u) << 7u) | ((r & 0x1Fu) << 4u) | (q & 0x07u)));
    }
    void rjmp_to(uint16_t target) {
        int16_t k = static_cast<int16_t>(target) - static_cast<int16_t>(here()) - 1;
        emit(static_cast<uint16_t>(0xC000u | (k & 0x0FFFu)));
    }
    uint16_t emit_placeholder() {
        uint16_t idx = here();
        emit(0x0000u);
        return idx;
    }
    void patch_ldi(uint16_t at, uint8_t d, uint8_t k) {
        words[at] = static_cast<uint16_t>(0xE000u | ((k & 0xF0u) << 4u) | ((d - 16u) << 4u) | (k & 0x0Fu));
    }
    void patch_rjmp(uint16_t at, uint16_t target) {
        int16_t k = static_cast<int16_t>(target) - static_cast<int16_t>(at) - 1;
        words[at] = static_cast<uint16_t>(0xC000u | (k & 0x0FFFu));
    }
    void patch_brne(uint16_t at, uint16_t target) {
        int8_t k = static_cast<int8_t>(static_cast<int16_t>(target) - static_cast<int16_t>(at) - 1);
        words[at] = static_cast<uint16_t>(0xF401u | ((k & 0x7Fu) << 3u));
    }
    void patch_breq(uint16_t at, uint16_t target) {
        int8_t k = static_cast<int8_t>(static_cast<int16_t>(target) - static_cast<int16_t>(at) - 1);
        words[at] = static_cast<uint16_t>(0xF001u | ((k & 0x7Fu) << 3u));
    }
    void patch_brcs(uint16_t at, uint16_t target) {
        int8_t k = static_cast<int8_t>(static_cast<int16_t>(target) - static_cast<int16_t>(at) - 1);
        words[at] = static_cast<uint16_t>(0xF000u | ((k & 0x7Fu) << 3u));
    }
    void brne_to(uint16_t target) {
        int8_t k = static_cast<int8_t>(static_cast<int16_t>(target) - static_cast<int16_t>(here()) - 1);
        emit(static_cast<uint16_t>(0xF401u | ((k & 0x7Fu) << 3u)));
    }
    void jmp(uint16_t target) {
        emit(0x940Cu);
        emit(target);
    }

    std::vector<uint8_t> to_bytes(const std::vector<uint8_t> &rodata = {}) const {
        std::vector<uint8_t> out;
        out.reserve(words.size() * 2 + rodata.size());
        for (uint16_t w : words) {
            out.push_back(static_cast<uint8_t>(w & 0xFFu));
            out.push_back(static_cast<uint8_t>((w >> 8u) & 0xFFu));
        }
        out.insert(out.end(), rodata.begin(), rodata.end());
        return out;
    }
};

// Demo 0: Interactive SPiCboard showcase (8 active-low LEDs, 2x CA 7-seg 00..99, BTN0=POTI, BTN1=PHOTO, USART)
std::vector<uint8_t> build_demo_spicboard() {
    AvrAsm a;
    a.ldi(16, 0x5Fu); a.out(SPL, 16);
    a.ldi(16, 0x08u); a.out(SPH, 16);

    a.ldi(16, 0xE0u); a.out(portx::DDRA, 16);
    a.ldi(16, 0x7Fu); a.out(portx::DDRB, 16);
    a.ldi(16, 0xC3u); a.out(portx::DDRC, 16);
    a.ldi(16, 0x83u); a.out(portx::DDRD, 16);
    a.ldi(16, 0x8Cu); a.out(portx::PORTD, 16);
    a.ldi(16, 0xE0u); a.out(portx::PORTA, 16);
    a.ldi(16, 0xC3u); a.out(portx::PORTC, 16);

    uint16_t patch_str_lo = a.emit_placeholder();
    uint16_t patch_str_hi = a.emit_placeholder();
    uint16_t banner_loop = a.here();
    a.lpm_z_post(16);
    a.cpi(16, 0u);
    uint16_t banner_done_br = a.emit_placeholder();
    a.out(UDR, 16);
    a.rjmp_to(banner_loop);
    a.patch_breq(banner_done_br, a.here());

    a.ldi(20, 0u); // counter 0..99
    a.ldi(21, 0u); // led_pos 0..7
    a.ldi(22, 0u); // mux phase

    uint16_t main_loop = a.here();
    a.mov(23, 20);

    a.sbis(portx::PIND, 3);
    uint16_t j_btn0 = a.emit_placeholder();
    a.sbis(portx::PIND, 2);
    uint16_t j_btn1 = a.emit_placeholder();
    uint16_t j_after_btns = a.emit_placeholder();

    // BTN0: POTI (ADC1)
    a.patch_rjmp(j_btn0, a.here());
    a.ldi(16, 0xE1u); a.out(vadc::ADMUX, 16);
    a.ldi(16, 0xC0u); a.out(vadc::ADCSRA, 16);
    a.in(23, vadc::ADCH);
    a.lsr(23);
    a.cpi(23, 100u);
    uint16_t br_clamp0 = a.emit_placeholder();
    a.ldi(23, 99u);
    a.patch_brcs(br_clamp0, a.here());
    uint16_t j_done0 = a.emit_placeholder();

    // BTN1: PHOTO (ADC0)
    a.patch_rjmp(j_btn1, a.here());
    a.ldi(16, 0xE0u); a.out(vadc::ADMUX, 16);
    a.ldi(16, 0xC0u); a.out(vadc::ADCSRA, 16);
    a.in(23, vadc::ADCH);
    a.lsr(23);
    a.cpi(23, 100u);
    uint16_t br_clamp1 = a.emit_placeholder();
    a.ldi(23, 99u);
    a.patch_brcs(br_clamp1, a.here());

    uint16_t after_btns = a.here();
    a.patch_rjmp(j_after_btns, after_btns);
    a.patch_rjmp(j_done0, after_btns);

    // Divide r23 by 10 -> r18=tens, r19=ones
    a.ldi(18, 0u);
    a.mov(19, 23);
    uint16_t div_loop = a.here();
    a.cpi(19, 10u);
    uint16_t br_div_done = a.emit_placeholder();
    a.subi(19, 10u);
    a.inc(18);
    a.rjmp_to(div_loop);
    a.patch_brcs(br_div_done, a.here());

    // Lookup active-low 7-seg glyphs -> r4 (tens), r5 (ones)
    a.ldi(16, 0u);
    uint16_t patch_seg_lo1 = a.emit_placeholder();
    uint16_t patch_seg_hi1 = a.emit_placeholder();
    a.add(30, 18); a.adc(31, 16);
    a.lpm_z(4);
    uint16_t patch_seg_lo2 = a.emit_placeholder();
    uint16_t patch_seg_hi2 = a.emit_placeholder();
    a.add(30, 19); a.adc(31, 16);
    a.lpm_z(5);

    // Chaser LED bitmask 1 << r21 in r17
    a.ldi(17, 1u);
    a.mov(16, 21);
    uint16_t shl_loop = a.here();
    a.cpi(16, 0u);
    uint16_t br_shl_done = a.emit_placeholder();
    a.add(17, 17);
    a.dec(16);
    a.rjmp_to(shl_loop);
    a.patch_breq(br_shl_done, a.here());

    // If BTN0 or BTN1 held, show LED bar graph proportional to r23
    a.in(16, portx::PIND);
    a.andi(16, 0x0Cu);
    a.cpi(16, 0x0Cu);
    uint16_t br_no_bar = a.emit_placeholder();
    a.ldi(17, 0u);
    a.mov(16, 23);
    uint16_t bar_loop = a.here();
    a.cpi(16, 12u);
    uint16_t br_bar_done = a.emit_placeholder();
    a.add(17, 17);
    a.ori(17, 1u);
    a.subi(16, 12u);
    a.rjmp_to(bar_loop);
    uint16_t bar_done = a.here();
    a.patch_brcs(br_bar_done, bar_done);
    a.patch_breq(br_no_bar, bar_done);

    // Write active-low LEDs across PORTA, PORTC, PORTD
    a.ldi(16, 0xE0u);
    a.sbrs(17, 5); a.rjmp_to(a.here() + 2); a.andi(16, 0x7Fu);
    a.sbrs(17, 6); a.rjmp_to(a.here() + 2); a.andi(16, 0xBFu);
    a.sbrs(17, 7); a.rjmp_to(a.here() + 2); a.andi(16, 0xDFu);
    a.out(portx::PORTA, 16);

    a.ldi(16, 0xC3u);
    a.sbrs(17, 1); a.rjmp_to(a.here() + 2); a.andi(16, 0xFEu);
    a.sbrs(17, 2); a.rjmp_to(a.here() + 2); a.andi(16, 0xFDu);
    a.sbrs(17, 3); a.rjmp_to(a.here() + 2); a.andi(16, 0xBFu);
    a.sbrs(17, 4); a.rjmp_to(a.here() + 2); a.andi(16, 0x7Fu);
    a.out(portx::PORTC, 16);

    a.ldi(16, 0x8Cu);
    a.sbrs(17, 0); a.rjmp_to(a.here() + 2); a.andi(16, 0x7Fu);
    a.mov(6, 16);

    // Multiplex DIS2 (PD1 = left/tens) and DIS1 (PD0 = right/ones)
    a.ldi(24, 0x60u);
    a.ldi(25, 0x09u);
    uint16_t mux_loop = a.here();
    a.ldi(16, 1u);
    a.eor(22, 16);
    a.cpi(22, 0u);
    uint16_t br_phase1 = a.emit_placeholder();
    // Blank both digit-enable lines before switching PORTB segments to prevent ghosting
    a.out(portx::PORTD, 6); a.out(portx::PORTB, 4); a.mov(16, 6); a.ori(16, 0x02u); a.out(portx::PORTD, 16);
    uint16_t j_phase_done = a.emit_placeholder();
    a.patch_brne(br_phase1, a.here());
    a.out(portx::PORTD, 6); a.out(portx::PORTB, 5); a.mov(16, 6); a.ori(16, 0x01u); a.out(portx::PORTD, 16);
    a.patch_rjmp(j_phase_done, a.here());
    a.ldi(16, 10u);
    uint16_t inner_wait = a.here();
    a.dec(16);
    a.brne_to(inner_wait);
    a.sbiw(24, 1u);
    a.brne_to(mux_loop);

    a.inc(21); a.andi(21, 0x07u);
    a.inc(20); a.cpi(20, 100u);
    uint16_t br_no_wrap = a.emit_placeholder();
    a.ldi(20, 0u);
    a.patch_brne(br_no_wrap, a.here());

    a.cpi(19, 0u);
    uint16_t br_skip_tx = a.emit_placeholder();
    a.ldi(16, 'V'); a.out(UDR, 16);
    a.ldi(16, '='); a.out(UDR, 16);
    a.mov(16, 18); a.subi(16, static_cast<uint8_t>(-'0')); a.out(UDR, 16);
    a.mov(16, 19); a.subi(16, static_cast<uint8_t>(-'0')); a.out(UDR, 16);
    a.ldi(16, '\n'); a.out(UDR, 16);
    a.patch_brne(br_skip_tx, a.here());

    a.jmp(main_loop);

    uint16_t seg_table_addr = static_cast<uint16_t>(a.words.size() * 2u);
    std::vector<uint8_t> rodata = {0x84, 0x9F, 0xC8, 0x8A, 0x93, 0xA2, 0xA0, 0x8F, 0x80, 0x82};
    uint16_t str_addr = static_cast<uint16_t>(seg_table_addr + rodata.size());
    const char *banner = "SPiCboard Demo ready! Hold BTN0 [1]=POTI, BTN1 [2]=PHOTO.\n";
    for (size_t i = 0; i <= std::strlen(banner); ++i) rodata.push_back(static_cast<uint8_t>(banner[i]));

    a.patch_ldi(patch_str_lo,  30, static_cast<uint8_t>(str_addr & 0xFFu));
    a.patch_ldi(patch_str_hi,  31, static_cast<uint8_t>((str_addr >> 8u) & 0xFFu));
    a.patch_ldi(patch_seg_lo1, 30, static_cast<uint8_t>(seg_table_addr & 0xFFu));
    a.patch_ldi(patch_seg_hi1, 31, static_cast<uint8_t>((seg_table_addr >> 8u) & 0xFFu));
    a.patch_ldi(patch_seg_lo2, 30, static_cast<uint8_t>(seg_table_addr & 0xFFu));
    a.patch_ldi(patch_seg_hi2, 31, static_cast<uint8_t>((seg_table_addr >> 8u) & 0xFFu));
    return a.to_bytes(rodata);
}

// Demo 1: Dynamic Breadboard XL showcase:
//   - 16 active-high LEDs (PORTC = Knight-Rider/Binary, PORTB = live 7-seg bus)
//   - 4x Common-Cathode 7-Segment Displays (A..G on PB0..PB6, enables PA7..PA4)
//   - External Pull-Up BTN (PD2 [1] -> ADC0), External Pull-Down BTN (PD3 [2] -> ADC1)
//   - External Pull-Up Toggle SW (PD4 [3] -> Binary LED mode), External Pull-Down Toggle SW (PD5 [4] -> ADC2)
std::vector<uint8_t> build_demo_breadboard() {
    AvrAsm a;
    a.ldi(16, 0x5Fu); a.out(SPL, 16);
    a.ldi(16, 0x08u); a.out(SPH, 16);

    // PA4..PA7 = 4-digit CC enables (out), PA0..PA2 = ADC0..2 (in)
    a.ldi(16, 0xF0u); a.out(portx::DDRA, 16);
    a.ldi(16, 0x00u); a.out(portx::PORTA, 16);
    // PB0..PB7 = CC 7-seg segments + cyan bus LEDs (out)
    a.ldi(16, 0xFFu); a.out(portx::DDRB, 16);
    // PC0..PC7 = 8-LED bar (out)
    a.ldi(16, 0xFFu); a.out(portx::DDRC, 16);
    // PD2..PD5 = external PU/PD buttons & switches (pure Hi-Z inputs; no internal pull-up needed!)
    a.ldi(16, 0x00u); a.out(portx::DDRD, 16);
    a.ldi(16, 0x00u); a.out(portx::PORTD, 16);

    // Print welcome banner over USART
    uint16_t patch_str_lo = a.emit_placeholder();
    uint16_t patch_str_hi = a.emit_placeholder();
    uint16_t tx_loop = a.here();
    a.lpm_z_post(16);
    a.cpi(16, 0u);
    uint16_t br_tx_done = a.emit_placeholder();
    a.out(UDR, 16);
    a.rjmp_to(tx_loop);
    a.patch_breq(br_tx_done, a.here());

    // State: r21:r20 = 16-bit counter (0..9999), r22 = chaser pos (0..7), r23 = dir (0/1), r2 = binary counter, r1 = 0
    a.ldi(16, 0u); a.mov(1, 16); a.mov(2, 16);
    a.ldi(20, 0u); a.ldi(21, 0u);
    a.ldi(22, 0u); a.ldi(23, 0u);

    uint16_t main_loop = a.here();

    // Default 16-bit display value in r25:r24 = counter r21:r20
    a.mov(24, 20);
    a.mov(25, 21);

    // Check PD2 (PU-BTN, active-LOW) -> read ADC0 (10-bit right-adjusted 0..1023)
    a.sbis(portx::PIND, 2);
    uint16_t j_adc0 = a.emit_placeholder();
    // Check PD3 (PD-BTN, active-HIGH!) -> read ADC1
    a.sbic(portx::PIND, 3);
    uint16_t j_adc1 = a.emit_placeholder();
    // Check PD5 (PD-SW, active-HIGH!) -> read ADC2
    a.sbic(portx::PIND, 5);
    uint16_t j_adc2 = a.emit_placeholder();
    uint16_t j_after_in = a.emit_placeholder();

    // ADC0 (PA0)
    a.patch_rjmp(j_adc0, a.here());
    a.ldi(16, 0x40u); a.out(vadc::ADMUX, 16);  // AVCC ref, ADLAR=0, MUX=0
    a.ldi(16, 0xC0u); a.out(vadc::ADCSRA, 16); // ADEN|ADSC
    a.in(24, vadc::ADCL); a.in(25, vadc::ADCH);
    uint16_t j_done0 = a.emit_placeholder();

    // ADC1 (PA1)
    a.patch_rjmp(j_adc1, a.here());
    a.ldi(16, 0x41u); a.out(vadc::ADMUX, 16);  // MUX=1
    a.ldi(16, 0xC0u); a.out(vadc::ADCSRA, 16);
    a.in(24, vadc::ADCL); a.in(25, vadc::ADCH);
    uint16_t j_done1 = a.emit_placeholder();

    // ADC2 (PA2)
    a.patch_rjmp(j_adc2, a.here());
    a.ldi(16, 0x42u); a.out(vadc::ADMUX, 16);  // MUX=2
    a.ldi(16, 0xC0u); a.out(vadc::ADCSRA, 16);
    a.in(24, vadc::ADCL); a.in(25, vadc::ADCH);

    uint16_t after_in = a.here();
    a.patch_rjmp(j_after_in, after_in);
    a.patch_rjmp(j_done0, after_in);
    a.patch_rjmp(j_done1, after_in);

    // Split 16-bit r25:r24 (0..9999) into 4 digits: r18 (thousands), r19 (hundreds), r17 (tens), r24 (ones)
    a.ldi(18, 0u);
    uint16_t th_loop = a.here();
    a.subi(24, 0xE8u); // -1000 (0x03E8)
    a.sbci(25, 0x03u);
    uint16_t br_th_done = a.emit_placeholder();
    a.inc(18);
    a.rjmp_to(th_loop);
    a.patch_brcs(br_th_done, a.here());
    a.ldi(16, 0xE8u); a.add(24, 16);
    a.ldi(16, 0x03u); a.adc(25, 16);

    a.ldi(19, 0u);
    uint16_t hu_loop = a.here();
    a.subi(24, 100u);
    a.sbci(25, 0u);
    uint16_t br_hu_done = a.emit_placeholder();
    a.inc(19);
    a.rjmp_to(hu_loop);
    a.patch_brcs(br_hu_done, a.here());
    a.ldi(16, 100u); a.add(24, 16);
    a.adc(25, 1);

    a.ldi(17, 0u);
    uint16_t te_loop = a.here();
    a.cpi(24, 10u);
    uint16_t br_te_done = a.emit_placeholder();
    a.subi(24, 10u);
    a.inc(17);
    a.rjmp_to(te_loop);
    a.patch_brcs(br_te_done, a.here());

    // Lookup Common-Cathode active-high glyphs into r4 (D3), r5 (D2), r6 (D1), r7 (D0)
    uint16_t p_lo[4], p_hi[4];
    uint8_t src_digit[4] = {18, 19, 17, 24};
    uint8_t dst_glyph[4] = {4, 5, 6, 7};
    for (int d = 0; d < 4; ++d) {
        p_lo[d] = a.emit_placeholder();
        p_hi[d] = a.emit_placeholder();
        a.add(30, src_digit[d]);
        a.adc(31, 1);
        a.lpm_z(dst_glyph[d]);
    }

    // Update PORTC 8 active-high LEDs:
    // If PD4 (PU-SW, active-LOW) is ON (bit 4 == 0) -> show 8-bit binary counter r2; else Knight-Rider chaser!
    a.sbic(portx::PIND, 4);
    uint16_t j_chaser = a.emit_placeholder();
    a.out(portx::PORTC, 2);
    uint16_t j_led_done = a.emit_placeholder();

    a.patch_rjmp(j_chaser, a.here());
    a.ldi(16, 1u);
    a.mov(17, 22);
    uint16_t kr_shl = a.here();
    a.cpi(17, 0u);
    uint16_t br_kr_done = a.emit_placeholder();
    a.add(16, 16);
    a.dec(17);
    a.rjmp_to(kr_shl);
    a.patch_breq(br_kr_done, a.here());
    a.out(portx::PORTC, 16);
    a.patch_rjmp(j_led_done, a.here());

    // Multiplex 4x Common-Cathode digits (PA7=D3, PA6=D2, PA5=D1, PA4=D0) for ~0.12s at 1 MHz
    a.ldi(24, 0xA0u);
    a.ldi(25, 0x05u); // ~1440 cycles * 4 digits
    uint16_t mux_loop = a.here();
    static const uint8_t kDigitMask[4] = {0x80u, 0x40u, 0x20u, 0x10u};
    for (int d = 0; d < 4; ++d) {
        a.ldi(16, 0x00u); a.out(portx::PORTA, 16); // blank to prevent ghosting
        a.out(portx::PORTB, dst_glyph[d]);
        a.ldi(16, kDigitMask[d]); a.out(portx::PORTA, 16);
        a.ldi(16, 6u);
        uint16_t dw = a.here();
        a.dec(16);
        a.brne_to(dw);
    }
    a.sbiw(24, 1u);
    a.brne_to(mux_loop);

    // Advance binary counter r2, Knight-Rider position r22 (0..7 bounce), and 16-bit counter r21:r20 (0..9999)
    a.inc(2);
    a.cpi(23, 0u);
    uint16_t br_dir_down = a.emit_placeholder();
    a.inc(22);
    a.cpi(22, 7u);
    uint16_t br_keep_up = a.emit_placeholder();
    a.ldi(23, 1u);
    uint16_t j_dir_done = a.emit_placeholder();
    a.patch_brne(br_dir_down, a.here());
    a.dec(22);
    a.cpi(22, 0u);
    uint16_t br_keep_dn = a.emit_placeholder();
    a.ldi(23, 0u);
    uint16_t dir_done = a.here();
    a.patch_brne(br_keep_up, dir_done);
    a.patch_brne(br_keep_dn, dir_done);
    a.patch_rjmp(j_dir_done, dir_done);

    // Increment r21:r20 and wrap at 10000 (0x2710)
    a.ldi(16, 1u);
    a.add(20, 16);
    a.adc(21, 1);
    a.cpi(20, 0x10u);
    uint16_t br_no_wrap1 = a.emit_placeholder();
    a.cpi(21, 0x27u);
    uint16_t br_no_wrap2 = a.emit_placeholder();
    a.ldi(20, 0u);
    a.ldi(21, 0u);
    uint16_t wrap_done = a.here();
    a.patch_brne(br_no_wrap1, wrap_done);
    a.patch_brne(br_no_wrap2, wrap_done);

    a.jmp(main_loop);

    // Rodata: Common-Cathode active-high 7-seg table (A=bit0..G=bit6) + banner
    uint16_t seg_table_addr = static_cast<uint16_t>(a.words.size() * 2u);
    std::vector<uint8_t> rodata = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};
    uint16_t str_addr = static_cast<uint16_t>(seg_table_addr + rodata.size());
    const char *banner = "Breadboard XL ready! [1] PU-BTN=ADC0, [2] PD-BTN=ADC1, [3] PU-SW=BinLED, [4] PD-SW=ADC2.\n";
    for (size_t i = 0; i <= std::strlen(banner); ++i) rodata.push_back(static_cast<uint8_t>(banner[i]));

    a.patch_ldi(patch_str_lo, 30, static_cast<uint8_t>(str_addr & 0xFFu));
    a.patch_ldi(patch_str_hi, 31, static_cast<uint8_t>((str_addr >> 8u) & 0xFFu));
    for (int d = 0; d < 4; ++d) {
        a.patch_ldi(p_lo[d], 30, static_cast<uint8_t>(seg_table_addr & 0xFFu));
        a.patch_ldi(p_hi[d], 31, static_cast<uint8_t>((seg_table_addr >> 8u) & 0xFFu));
    }
    return a.to_bytes(rodata);
}

// Demo 2: USART "Hallo VM!\n" over UDR + blinking LEDs
std::vector<uint8_t> build_demo_hello() {
    AvrAsm a;
    a.ldi(16, 0x80u); a.out(portx::DDRD, 16);
    a.ldi(16, 0x01u); a.out(portx::DDRC, 16);
    a.ldi(18, 0x00u);

    uint16_t main_loop = a.here();
    uint16_t patch_lo = a.emit_placeholder();
    uint16_t patch_hi = a.emit_placeholder();
    uint16_t tx_loop = a.here();
    a.lpm_z_post(16);
    a.cpi(16, 0u);
    uint16_t br_done = a.emit_placeholder();
    a.out(UDR, 16);
    a.rjmp_to(tx_loop);
    a.patch_breq(br_done, a.here());

    a.ldi(16, 0xFFu);
    a.eor(18, 16);
    a.out(portx::PORTD, 18);
    a.mov(16, 18);
    a.com(16);
    a.out(portx::PORTC, 16);

    a.ldi(20, 4u);
    uint16_t w_outer = a.here();
    a.ldi(24, 0xFFu);
    a.ldi(25, 0x50u);
    uint16_t w_inner = a.here();
    a.sbiw(24, 1u);
    a.brne_to(w_inner);
    a.dec(20);
    a.brne_to(w_outer);
    a.rjmp_to(main_loop);

    uint16_t str_addr = static_cast<uint16_t>(a.words.size() * 2u);
    const char *msg = "Hallo VM!\n";
    std::vector<uint8_t> rodata(msg, msg + std::strlen(msg) + 1);
    a.patch_ldi(patch_lo, 30, static_cast<uint8_t>(str_addr & 0xFFu));
    a.patch_ldi(patch_hi, 31, static_cast<uint8_t>((str_addr >> 8u) & 0xFFu));
    return a.to_bytes(rodata);
}

// Demo 3: Heavy SRAM + ALU JIT Compute Benchmark (toggle JIT + MAX to watch MIPS jump!)
std::vector<uint8_t> build_demo_bench() {
    AvrAsm a;
    a.ldi(16, 0xC0u); a.out(portx::DDRC, 16);
    a.ldi(28, 0x00u); a.ldi(29, 0x01u);
    a.ldi(16, 0x00u); a.ldi(17, 0x00u);
    a.std_y(1u, 16);
    a.ldi(20, 0x40u);

    uint16_t outer = a.here();
    a.ldi(18, 25u);
    uint16_t mid = a.here();
    a.ldi(24, 0x00u);
    a.ldi(25, 0x60u);
    uint16_t inner = a.here();
    a.ldd_y(19, 1u);
    a.add(16, 24);
    a.adc(17, 25);
    a.eor(19, 16);
    a.std_y(1u, 19);
    a.sbiw(24, 1u);
    a.brne_to(inner);
    a.dec(18);
    a.brne_to(mid);

    a.ldi(21, 0xC0u);
    a.eor(20, 21);
    a.out(portx::PORTC, 20);
    a.ldi(21, '*');
    a.out(UDR, 21);
    a.rjmp_to(outer);
    return a.to_bytes();
}

int64_t now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool file_exists(const std::string &path) {
    return atmegavm::is_regular_file_path(path);
}

std::string to_lower_ascii(std::string s) {
    for (char &c : s) {
        if (c >= 'A' && c <= 'Z') {
            c = static_cast<char>(c - 'A' + 'a');
        }
    }
    return s;
}

} // namespace

const void *SpicboardUi::alloc_board_token() {
    board_token_pool_.push_back(0u);
    return &board_token_pool_.back();
}

const void *SpicboardUi::gpio_inject_token(int port, int bit) const {
    return &gpio_inject_tokens_[port % 5][bit & 7];
}

SpicboardUi::SpicboardUi() : fb_(static_cast<size_t>(kWidth) * kHeight, kBgColor) {
    // Row 1 toolbar (y = 10, h = 28)
    rc_btn_run_        = {16,  10, 72,  28};
    rc_btn_step_       = {94,  10, 56,  28};
    rc_btn_reset_      = {156, 10, 62,  28};
    rc_btn_jit_        = {226, 10, 96,  28};
    rc_btn_speed_      = {328, 10, 118, 28};
    rc_btn_board_      = {454, 10, 216, 28};
    rc_btn_load_board_ = {678, 10, 194, 28};
    rc_btn_load_bin_   = {880, 10, 224, 28};

    // Row 2 demo selector bar + quick toggles (y = 44, h = 24)
    rc_btn_demo_[0] = {16,  44, 152, 24};
    rc_btn_demo_[1] = {174, 44, 176, 24};
    rc_btn_demo_[2] = {356, 44, 148, 24};
    rc_btn_demo_[3] = {510, 44, 160, 24};
    rc_btn_noise_    = {684, 44, 84,  24};
    rc_btn_vcd_      = {774, 44, 72,  24};
    rc_btn_settings_ = {852, 44, 86,  24};

    // USART Clear button
    rc_btn_clear_ = {608, 562, 52, 20};

    // Live-GPIO Auto-Panel cell grid (y = 404..544, 4 rows x 8 pins, bit 7..bit 0 left-to-right)
    for (int p = 0; p < 4; ++p) {
        for (int b = 0; b < 8; ++b) {
            int col = 7 - b; // MSB (bit 7) on left, LSB (bit 0) on right
            rc_gpio_cell_[p][b] = {78 + col * 72, 434 + p * 26, 66, 21};
        }
    }

    create_mcu_and_nets();
    select_board_preset(0); // Default: SPiCboard
    load_builtin_demo(0);
    last_tick_ns_ = now_ns();
}

SpicboardUi::~SpicboardUi() {
    set_arduino_link(nullptr);
    if (mcu_) mcu_->set_i2c_trace_callback(nullptr);
    detach_board_components();
    clear_all_gpio_injects();
    mcu_.reset();
}

void SpicboardUi::create_mcu_and_nets() {
    for (int i = 0; i < 8; ++i) {
        pa_[i] = atmegavm::SignalNet("PA" + std::to_string(i));
        pb_[i] = atmegavm::SignalNet("PB" + std::to_string(i));
        pc_[i] = atmegavm::SignalNet("PC" + std::to_string(i));
        pd_[i] = atmegavm::SignalNet("PD" + std::to_string(i));
        pe_[i] = atmegavm::SignalNet("PE" + std::to_string(i));
    }

    gnd_.drive(this, atmegavm::PinLevel::strong_low());
    vcc_.drive(this, atmegavm::PinLevel::strong_high());
    nreset_.drive(this, atmegavm::PinLevel::strong_high());

    atmegavm::Atmega32Pins pins{};
    for (int i = 0; i < 8; ++i) {
        pins.port_a[i] = &pa_[i];
        pins.port_b[i] = &pb_[i];
        pins.port_c[i] = &pc_[i];
        pins.port_d[i] = &pd_[i];
        pins.port_e[i] = &pe_[i];
    }
    pins.nreset = &nreset_;
    pins.vcc    = &vcc_;
    pins.avcc   = &vcc_;
    pins.gnd    = &gnd_;

    mcu_ = std::make_unique<atmega32>();
    mcu_->connect_pins(pins);
    mcu_->init();

    mcu_->set_tx_callback([this](uint8_t ch) {
        if (arduino_link_) arduino_link_->send_mcu_tx(ch);
        if (ch == '\r') return;
        usart_log_.push_back(static_cast<char>(ch));
        if (usart_log_.size() > 8192u) {
            const size_t drop = usart_log_.size() - 4096u;
            usart_log_.erase(0, drop);
            usart_log_base_offset_ += drop;
        }
    });
}

atmegavm::SignalNet *SpicboardUi::resolve_net(const atmegavm::PinRef &ref) {
    switch (ref.kind) {
        case atmegavm::PinRef::Kind::VCC: return &vcc_;
        case atmegavm::PinRef::Kind::GND: return &gnd_;
        case atmegavm::PinRef::Kind::PA:  return &pa_[ref.bit & 7u];
        case atmegavm::PinRef::Kind::PB:  return &pb_[ref.bit & 7u];
        case atmegavm::PinRef::Kind::PC:  return &pc_[ref.bit & 7u];
        case atmegavm::PinRef::Kind::PD:  return &pd_[ref.bit & 7u];
        case atmegavm::PinRef::Kind::PE:  return &pe_[ref.bit & 7u];
        case atmegavm::PinRef::Kind::NC:
        default:                       return nullptr;
    }
}

void SpicboardUi::detach_board_components() {
    auto disconnect_all = [&](const void *tok) {
        vcc_.disconnect(tok);
        gnd_.disconnect(tok);
        for (int i = 0; i < 8; ++i) {
            pa_[i].disconnect(tok);
            pb_[i].disconnect(tok);
            pc_[i].disconnect(tok);
            pd_[i].disconnect(tok);
            pe_[i].disconnect(tok);
        }
    };
    for (const uint8_t &tok : board_token_pool_) {
        disconnect_all(&tok);
    }
    if (mcu_) {
        for (const auto &dev : owned_i2c_) {
            mcu_->detach_i2c_device(dev.get());
        }
    }
    board_token_pool_.clear();
    leds_.clear();
    buttons_.clear();
    seg7s_.clear();
    analogs_.clear();
    lcds_.clear();
    i2c_addrs_.clear();
    i2c_strip_rc_ = {0, 0, 0, 0};
    owned_i2c_.clear();
    dragging_analog_ = -1;
    held_button_idx_ = -1;
}

void SpicboardUi::attach_board_components() {
    detach_board_components();

    // 1. LEDs (active-low or active-high)
    leds_.resize(board_cfg_.leds.size());
    for (size_t i = 0; i < board_cfg_.leds.size(); ++i) {
        leds_[i].spec = board_cfg_.leds[i];
        const void *tok = alloc_board_token();
        leds_[i].owner_token = tok;

        atmegavm::SignalNet *anode   = leds_[i].spec.active_low ? &vcc_ : resolve_net(leds_[i].spec.pin);
        atmegavm::SignalNet *cathode = leds_[i].spec.active_low ? resolve_net(leds_[i].spec.pin) : &gnd_;
        if (anode) {
            anode->add_listener(tok, [this, i](atmegavm::PinLevel lvl) {
                leds_[i].state_a = (lvl.is_driven() && lvl.strength > atmegavm::PinLevel::kStrengthWeak && lvl.is_logic_high()) ? 1 : 0;
            });
        }
        if (cathode) {
            cathode->add_listener(tok, [this, i](atmegavm::PinLevel lvl) {
                leds_[i].state_c = (lvl.is_driven() && lvl.strength > atmegavm::PinLevel::kStrengthWeak && !lvl.is_logic_high()) ? 0 : 1;
            });
        }
    }

    // 2. 7-Segment Displays (Common-Anode or Common-Cathode, or 74HC595 on SPiCboard v3)
    seg7s_.resize(board_cfg_.seg7s.size());
    for (size_t i = 0; i < board_cfg_.seg7s.size(); ++i) {
        seg7s_[i].spec = board_cfg_.seg7s[i];
        seg7s_[i].is_shift_v3 = board_cfg_.has_shift_seg7 && i < 2u;
        seg7s_[i].shift_digit = static_cast<int>(i);
        if (seg7s_[i].is_shift_v3) {
            continue;
        }
        const void *tok = alloc_board_token();
        seg7s_[i].owner_token = tok;

        if (atmegavm::SignalNet *en = resolve_net(seg7s_[i].spec.enable_pin)) {
            en->add_listener(tok, [this, i](atmegavm::PinLevel lvl) {
                seg7s_[i].state_enable = lvl.is_high_voltage() ? 1 : 0;
            });
        }
        for (int s = 0; s < 8; ++s) {
            if (atmegavm::SignalNet *sn = resolve_net(seg7s_[i].spec.segments[s])) {
                sn->add_listener(tok, [this, i, s](atmegavm::PinLevel lvl) {
                    seg7s_[i].state_seg[s] = lvl.is_high_voltage() ? 1 : 0;
                });
            }
        }
    }

    // 3. Buttons & Toggle Switches (with optional external Pull-Up / Pull-Down resistor!)
    buttons_.resize(board_cfg_.buttons.size());
    for (size_t i = 0; i < board_cfg_.buttons.size(); ++i) {
        buttons_[i].spec = board_cfg_.buttons[i];
        buttons_[i].pressed = false;
        const void *pull_tok    = alloc_board_token();
        const void *contact_tok = alloc_board_token();
        buttons_[i].pull_token = pull_tok;
        buttons_[i].contact_token = contact_tok;

        if (atmegavm::SignalNet *net = resolve_net(buttons_[i].spec.pin)) {
            if (buttons_[i].spec.pull == atmegavm::PullMode::Up) {
                net->drive(pull_tok, atmegavm::PinLevel::weak_high());
            } else if (buttons_[i].spec.pull == atmegavm::PullMode::Down) {
                net->drive(pull_tok, atmegavm::PinLevel::weak_low());
            } else {
                net->drive(pull_tok, atmegavm::PinLevel::hi_z());
            }
            net->drive(contact_tok, atmegavm::PinLevel::hi_z());
        }
    }

    // 4. Analog Potentiometers / Sensors (PA0..PA7 / PC0..PC5)
    analogs_.resize(board_cfg_.analogs.size());
    for (size_t i = 0; i < board_cfg_.analogs.size(); ++i) {
        analogs_[i].kind = AnalogRuntime::Kind::AnalogPin;
        analogs_[i].spec = board_cfg_.analogs[i];
        analogs_[i].value_pct = std::clamp(analogs_[i].spec.initial_pct, 0, 100);
        analogs_[i].owner_token = alloc_board_token();
        drive_analog(i);
    }

    // 5. I2C Peripherals (OLED address, PCF8574 character LCDs, BME280/BMP280, BH1750, DS3231, AT24C)
    if (mcu_) {
        mcu_->oled().set_address(board_cfg_.oled_addr);
    }
    auto pct_from_range = [](float v, float lo, float hi) -> int {
        if (hi <= lo) return 0;
        return std::clamp(static_cast<int>(std::lround((v - lo) * 100.0f / (hi - lo))), 0, 100);
    };
    for (const auto &ls : board_cfg_.lcds) {
        auto dev = std::make_unique<atmegavm::Pcf8574LcdDevice>(ls.addr, ls.cols, ls.rows);
        atmegavm::Pcf8574LcdDevice *raw = dev.get();
        if (mcu_) mcu_->attach_i2c_device(raw);
        owned_i2c_.push_back(std::move(dev));
        LcdRuntime rt;
        rt.spec = ls;
        rt.dev = raw;
        lcds_.push_back(rt);
        i2c_addrs_.push_back(raw->address_7bit());
    }
    for (const auto &ds : board_cfg_.i2c_devices) {
        switch (ds.kind) {
            case atmegavm::I2cDeviceSpec::Kind::Bme280:
            case atmegavm::I2cDeviceSpec::Kind::Bmp280: {
                const bool is_bmp = (ds.kind == atmegavm::I2cDeviceSpec::Kind::Bmp280);
                auto dev = std::make_unique<atmegavm::Bme280Device>(ds.addr, is_bmp);
                dev->set_temperature_c(ds.temp_c);
                dev->set_pressure_hpa(ds.pressure_hpa);
                dev->set_humidity_pct(ds.humidity_pct);
                atmegavm::Bme280Device *raw = dev.get();
                if (mcu_) mcu_->attach_i2c_device(raw);
                owned_i2c_.push_back(std::move(dev));
                i2c_addrs_.push_back(raw->address_7bit());

                AnalogRuntime ts;
                ts.kind = AnalogRuntime::Kind::BmeTemp;
                ts.spec.label = "TEMP";
                ts.min_val = -10.0f;
                ts.max_val = 50.0f;
                ts.bme = raw;
                ts.value_pct = pct_from_range(raw->temperature_c(), ts.min_val, ts.max_val);
                analogs_.push_back(ts);
                if (!is_bmp) {
                    AnalogRuntime hs;
                    hs.kind = AnalogRuntime::Kind::BmeHum;
                    hs.spec.label = "HUM";
                    hs.min_val = 0.0f;
                    hs.max_val = 100.0f;
                    hs.bme = raw;
                    hs.value_pct = pct_from_range(raw->humidity_pct(), hs.min_val, hs.max_val);
                    analogs_.push_back(hs);
                }
                break;
            }
            case atmegavm::I2cDeviceSpec::Kind::Bh1750: {
                auto dev = std::make_unique<atmegavm::Bh1750Device>(ds.addr);
                dev->set_lux(ds.lux);
                atmegavm::Bh1750Device *raw = dev.get();
                if (mcu_) mcu_->attach_i2c_device(raw);
                owned_i2c_.push_back(std::move(dev));
                i2c_addrs_.push_back(raw->address_7bit());

                AnalogRuntime ls_an;
                ls_an.kind = AnalogRuntime::Kind::BhLux;
                ls_an.spec.label = "LUX";
                ls_an.min_val = 0.0f;
                ls_an.max_val = 10000.0f;
                ls_an.bh = raw;
                ls_an.value_pct = pct_from_range(raw->lux(), ls_an.min_val, ls_an.max_val);
                analogs_.push_back(ls_an);
                break;
            }
            case atmegavm::I2cDeviceSpec::Kind::Ds3231: {
                auto dev = std::make_unique<atmegavm::Ds3231Device>(ds.addr);
                if (mcu_) mcu_->attach_i2c_device(dev.get());
                i2c_addrs_.push_back(dev->address_7bit());
                owned_i2c_.push_back(std::move(dev));
                break;
            }
            case atmegavm::I2cDeviceSpec::Kind::At24c: {
                auto dev = std::make_unique<atmegavm::At24cEepromDevice>(ds.addr, ds.size_bytes);
                if (mcu_) mcu_->attach_i2c_device(dev.get());
                i2c_addrs_.push_back(dev->address_7bit());
                owned_i2c_.push_back(std::move(dev));
                break;
            }
        }
    }
    if (!owned_i2c_.empty() && board_cfg_.has_oled && mcu_) {
        i2c_addrs_.push_back(mcu_->oled().address_7bit());
    }
    std::sort(i2c_addrs_.begin(), i2c_addrs_.end());
    i2c_addrs_.erase(std::unique(i2c_addrs_.begin(), i2c_addrs_.end()), i2c_addrs_.end());

    compute_board_layout();
}

void SpicboardUi::compute_board_layout() {
    // PCB region: x=16..670 (w=654), y=78..396 (h=318), inner area x=28..658 (w=630), y=120..388
    constexpr int kInnerX = 28;
    constexpr int kInnerW = 630;

    // 1. LEDs auto-grid at top of PCB (adapts columns cleanly even for 16..32+ LEDs)
    int cur_y = 126;
    if (!leds_.empty()) {
        size_t per_row = (leds_.size() <= 8u) ? leds_.size()
                       : (leds_.size() <= 16u) ? 8u
                       : std::min<size_t>(16u, (leds_.size() + 1u) / 2u);
        size_t rows = (leds_.size() + per_row - 1u) / per_row;
        int row_h = (rows > 2u) ? std::max(28, 100 / static_cast<int>(rows))
                  : (rows > 1u) ? 46 : 62;
        int rad   = (per_row > 10u || rows > 2u) ? 7 : ((rows > 1u) ? 10 : 13);
        for (size_t i = 0; i < leds_.size(); ++i) {
            size_t r = i / per_row;
            size_t c = i % per_row;
            size_t cols_in_row = std::min(per_row, leds_.size() - r * per_row);
            int step_x = kInnerW / static_cast<int>(std::max<size_t>(1u, cols_in_row));
            leds_[i].cx = kInnerX + static_cast<int>(c) * step_x + step_x / 2;
            leds_[i].cy = cur_y + static_cast<int>(r) * row_h + rad + 4;
            leds_[i].radius = rad;
        }
        cur_y = std::min(256, cur_y + static_cast<int>(rows) * row_h + 12);
    }

    // 2. Lower PCB zone (cur_y .. 388) split into 3 smart horizontal bands:
    //    Left: Analog sliders | Center: 7-Segment Displays | Right: Buttons & Switches
    int zone_h = std::max(80, 386 - cur_y);
    bool has_an   = !analogs_.empty();
    bool has_seg  = !seg7s_.empty();
    bool has_btn  = !buttons_.empty();
    bool has_oled = board_cfg_.has_oled;
    bool has_lcd  = !lcds_.empty();
    bool has_i2c  = !i2c_addrs_.empty();
    oled_rc_ = {0, 0, 0, 0};
    rc_btn_oled_rot_ = {0, 0, 0, 0};
    i2c_strip_rc_ = {0, 0, 0, 0};

    int an_x = kInnerX;
    int an_w = has_an ? (has_oled ? 138 : 196) : 0;
    int btn_w = has_btn ? (buttons_.size() > 2u ? 204 : (has_oled ? 98 : 114)) : 0;
    int btn_x = kInnerX + kInnerW - btn_w;
    int mid_x = an_x + (has_an ? an_w + 8 : 0);
    int mid_w = std::max(60, (has_btn ? btn_x - 8 : kInnerX + kInnerW) - mid_x);
    int seg_x = mid_x;
    int seg_w = mid_w;

    if (has_oled) {
        constexpr int kOledBoxW = 264; // 2x 128 + 8px bezel
        constexpr int kOledBoxH = 148; // 2x 64 + 20px bezel/caption
        int ox = mid_x + mid_w - kOledBoxW;
        int oy = cur_y + std::max(0, (zone_h - kOledBoxH) / 2);
        oled_rc_ = {ox, oy, kOledBoxW, kOledBoxH};
        rc_btn_oled_rot_ = {ox + kOledBoxW - 60, oy + kOledBoxH - 14, 56, 12};
        seg_w = std::max(48, ox - mid_x - 8);
    }

    // Analog sliders (stacked vertically on left)
    if (has_an) {
        int count = static_cast<int>(analogs_.size());
        int slot_h = std::min(58, std::max(28, zone_h / count));
        int start_y = cur_y + std::max(0, (zone_h - count * slot_h) / 2);
        for (int i = 0; i < count; ++i) {
            analogs_[i].track_rc = {an_x + 4, start_y + i * slot_h + 18, an_w - 12, 16};
        }
    }

    // 7-Segment displays (centered horizontally in middle column, auto-sized for 1..8 digits!)
    if (has_seg) {
        int count = static_cast<int>(seg7s_.size());
        int gap = (count <= 2) ? 14 : ((count <= 4) ? 6 : 4);
        int seg_zone_h = (has_i2c && !has_lcd) ? std::max(60, zone_h - 40) : zone_h;
        int dw = std::min(68, std::max(24, (seg_w - (count - 1) * gap) / count));
        int dh = std::min(126, std::max(60, std::min(seg_zone_h - 4, static_cast<int>(dw * 1.85f))));
        int total_w = count * dw + (count - 1) * gap;
        int start_x = seg_x + std::max(0, (seg_w - total_w) / 2);
        int start_y = cur_y + std::max(0, (seg_zone_h - dh) / 2);
        for (int i = 0; i < count; ++i) {
            seg7s_[i].rc = {start_x + i * (dw + gap), start_y, dw, dh};
        }
    }

    // I2C Character LCDs & I2C bus address strip (middle column)
    if (has_lcd || has_i2c) {
        int lcd_top = cur_y;
        int lcd_avail_h = zone_h;
        if (has_seg && !seg7s_.empty()) {
            lcd_top = seg7s_[0].rc.y + seg7s_[0].rc.h + 6;
            lcd_avail_h = std::max(34, 386 - lcd_top);
        }
        int strip_h = has_i2c ? ((i2c_addrs_.size() > 6u) ? 46 : 34) : 0;
        int strip_gap = (has_i2c && has_lcd) ? 12 : 0;
        int total_h = strip_h + strip_gap;
        std::vector<int> lws(lcds_.size(), 0);
        std::vector<int> lhs(lcds_.size(), 0);
        if (has_lcd) {
            int count = static_cast<int>(lcds_.size());
            int per_h = std::max(36, (lcd_avail_h - strip_h - strip_gap - (count - 1) * 6) / count);
            total_h += (count - 1) * 6;
            for (size_t i = 0; i < lcds_.size(); ++i) {
                int cols = std::clamp(lcds_[i].spec.cols, 8, 20);
                int rows = (lcds_[i].spec.rows >= 4) ? 4 : 2;
                int sc = (cols * 12 + 14 <= seg_w && rows * 16 + 28 <= per_h) ? 2 : 1;
                lws[i] = std::min(seg_w, cols * 6 * sc + 14);
                lhs[i] = rows * 8 * sc + 28;
                total_h += lhs[i];
            }
        }
        int ly = lcd_top + std::max(0, (lcd_avail_h - total_h) / 2);
        for (size_t i = 0; i < lcds_.size(); ++i) {
            int lx = seg_x + std::max(0, (seg_w - lws[i]) / 2);
            lcds_[i].rc = {lx, ly, lws[i], lhs[i]};
            ly += lhs[i] + 6;
        }
        if (has_i2c) {
            int sw = std::min(seg_w, 206);
            int sx = seg_x + std::max(0, (seg_w - sw) / 2);
            int sy = has_lcd ? (ly - 6 + strip_gap) : ly;
            if (sy + strip_h > 388) sy = 388 - strip_h;
            i2c_strip_rc_ = {sx, sy, sw, strip_h};
        }
    }

    // Buttons & Switches (1 or 2 columns on right)
    if (has_btn) {
        int count = static_cast<int>(buttons_.size());
        int cols = (count > 2) ? 2 : 1;
        int rows = (count + cols - 1) / cols;
        int gap_x = 8;
        int gap_y = 8;
        int bw = (btn_w - (cols - 1) * gap_x) / cols;
        int bh = std::min(58, std::max(28, (zone_h - (rows - 1) * gap_y) / rows));
        int total_h = rows * bh + (rows - 1) * gap_y;
        int start_y = cur_y + std::max(0, (zone_h - total_h) / 2);
        for (int i = 0; i < count; ++i) {
            int r = i / cols;
            int c = i % cols;
            buttons_[i].rc = {btn_x + c * (bw + gap_x), start_y + r * (bh + gap_y), bw, bh};
        }
    }
}

void SpicboardUi::apply_board_config(const atmegavm::BoardConfig &cfg, bool mark_explicit) {
    if (mark_explicit) {
        active_preset_ = -1;
        board_explicitly_set_ = true;
    }
    detach_board_components();
    board_cfg_ = cfg;
    oled_rotate_180_ = cfg.oled_rotate_180;
    if (board_cfg_.has_mcu && mcu_ && mcu_->model() != board_cfg_.mcu) {
        mcu_->set_model(board_cfg_.mcu);
        if (!loaded_image_.empty()) {
            mcu_->flash_bytes(loaded_image_.data(), loaded_image_.size());
        }
    }
    sync_arduino_signature();
    attach_board_components();
}

bool SpicboardUi::load_board_file(const std::string &path) {
    atmegavm::BoardConfig cfg;
    std::string err;
    if (!atmegavm::load_board_config_from_file(path, cfg, err)) {
        usart_log_ += "[BOARD ERR] " + err + "\n";
        return false;
    }
    apply_board_config(cfg, /*mark_explicit=*/true);
    usart_log_ += "[BOARD] Loaded '" + board_cfg_.name + "' (" +
                  std::to_string(leds_.size()) + " LEDs, " +
                  std::to_string(seg7s_.size()) + "x7-Seg, " +
                  std::to_string(buttons_.size()) + " Btns, " +
                  std::to_string(analogs_.size()) + " ADC)\n";
    return true;
}

bool SpicboardUi::load_board_spec(const std::string &spec) {
    std::string low = to_lower_ascii(spec);
    if (low == "spicboard" || low == "spic" || low == "spicboard2" || low == "v2" || low == "default") {
        board_explicitly_set_ = true;
        select_board_preset(0);
        return true;
    }
    if (low == "breadboard" || low == "xl" || low == "breadboard_xl") {
        board_explicitly_set_ = true;
        select_board_preset(1);
        return true;
    }
    if (low == "gpio" || low == "gpio_auto" || low == "auto" || low == "bare") {
        board_explicitly_set_ = true;
        select_board_preset(2);
        return true;
    }
    if (low == "spicboard3" || low == "spicboard_v3" || low == "spic3" || low == "v3" || low == "328pb") {
        board_explicitly_set_ = true;
        select_board_preset(3);
        return true;
    }
    if (low == "ampel" || low == "traffic") {
        board_explicitly_set_ = true;
        select_board_preset(4);
        return true;
    }
    if (low == "coffee" || low == "kaffee" || low == "kaffeemaschine") {
        board_explicitly_set_ = true;
        select_board_preset(5);
        return true;
    }
    if (low == "uno" || low == "arduino" || low == "arduino_uno" || low == "arduino-uno") {
        board_explicitly_set_ = true;
        select_board_preset(6);
        return true;
    }
    if (low == "uno_i2c" || low == "uno-i2c" || low == "arduino_i2c" || low == "i2c" || low == "i2c_lab") {
        board_explicitly_set_ = true;
        select_board_preset(7);
        return true;
    }
    return load_board_file(spec);
}

void SpicboardUi::select_board_preset(int preset_index) {
    constexpr int kNumPresets = 8;
    active_preset_ = ((preset_index % kNumPresets) + kNumPresets) % kNumPresets;
    switch (active_preset_) {
        case 0: apply_board_config(atmegavm::make_preset_spicboard()); break;
        case 1: apply_board_config(atmegavm::make_preset_breadboard()); break;
        case 2: apply_board_config(atmegavm::make_preset_gpio_auto()); break;
        case 3: apply_board_config(atmegavm::make_preset_spicboard_v3()); break;
        case 4: apply_board_config(atmegavm::make_preset_ampel()); break;
        case 5: apply_board_config(atmegavm::make_preset_coffee()); break;
        case 6: apply_board_config(atmegavm::make_preset_arduino_uno()); break;
        case 7: apply_board_config(atmegavm::make_preset_arduino_i2c_lab()); break;
    }
}

void SpicboardUi::cycle_board_preset() {
    constexpr int kNumPresets = 8;
    int next = (active_preset_ < 0) ? 0 : ((active_preset_ + 1) % kNumPresets);
    board_explicitly_set_ = true;
    select_board_preset(next);
}

void SpicboardUi::reset_mcu() {
    nreset_.drive(this, atmegavm::PinLevel::strong_low());
    mcu_->reset();
    if (!loaded_image_.empty()) {
        mcu_->flash_bytes(loaded_image_.data(), loaded_image_.size());
    }
    nreset_.drive(this, atmegavm::PinLevel::strong_high());

    for (const auto &dev : owned_i2c_) {
        if (auto *lcd = dynamic_cast<atmegavm::Pcf8574LcdDevice *>(dev.get())) lcd->reset();
        else if (auto *bme = dynamic_cast<atmegavm::Bme280Device *>(dev.get())) bme->reset();
        else if (auto *bh = dynamic_cast<atmegavm::Bh1750Device *>(dev.get())) bh->reset();
        else if (auto *rtc = dynamic_cast<atmegavm::Ds3231Device *>(dev.get())) rtc->reset();
        // At24cEepromDevice preserves stored bytes across MCU reset.
    }

    // Re-apply external board inputs after reset
    for (size_t i = 0; i < analogs_.size(); ++i) {
        if (analogs_[i].kind == AnalogRuntime::Kind::AnalogPin) drive_analog(i);
    }
    for (size_t i = 0; i < buttons_.size(); ++i) drive_button(i, buttons_[i].pressed);
    for (int p = 0; p < 5; ++p) {
        for (int b = 0; b < 8; ++b) {
            if (gpio_inject_[p][b] != GpioInject::Floating) {
                drive_gpio_inject(p, b, gpio_inject_[p][b]);
            }
        }
    }
    for (auto &led : leds_) led.brightness = 0.0f;
    for (auto &seg : seg7s_) {
        for (float &br : seg.brightness) br = 0.0f;
        for (uint32_t &s : seg.on_samples) s = 0;
        seg.total_samples = 0;
    }
    mcu_->begin_duty_window();

    total_steps_ = 0;
    steps_in_window_ = 0;
    measured_mips_ = 0.0;
    stats_window_start_ns_ = 0;
    last_render_ns_ = 0;
    last_tick_ns_ = 0;
}

void SpicboardUi::set_analog_pct(size_t idx, int pct) {
    if (idx >= analogs_.size()) return;
    analogs_[idx].value_pct = std::clamp(pct, 0, 100);
    drive_analog(idx);
    last_render_ns_ = 0;
}

void SpicboardUi::drive_analog(size_t idx) {
    if (idx >= analogs_.size()) return;
    AnalogRuntime &an = analogs_[idx];
    const float t = static_cast<float>(an.value_pct) / 100.0f;
    const float val = an.min_val + t * (an.max_val - an.min_val);
    if (an.kind == AnalogRuntime::Kind::BmeTemp) {
        if (an.bme) an.bme->set_temperature_c(val);
        return;
    }
    if (an.kind == AnalogRuntime::Kind::BmeHum) {
        if (an.bme) an.bme->set_humidity_pct(val);
        return;
    }
    if (an.kind == AnalogRuntime::Kind::BhLux) {
        if (an.bh) an.bh->set_lux(val);
        return;
    }
    int16_t mv = static_cast<int16_t>((an.value_pct * 5000) / 100);
    if (atmegavm::SignalNet *net = resolve_net(an.spec.pin)) {
        net->drive(an.owner_token, atmegavm::PinLevel::analog_mv(mv));
    }
}

void SpicboardUi::drive_button(size_t idx, bool pressed) {
    if (idx >= buttons_.size()) return;
    buttons_[idx].pressed = pressed;
    if (atmegavm::SignalNet *net = resolve_net(buttons_[idx].spec.pin)) {
        if (pressed) {
            net->drive(buttons_[idx].contact_token,
                       buttons_[idx].spec.press_high ? atmegavm::PinLevel::strong_high()
                                                     : atmegavm::PinLevel::strong_low());
        } else {
            net->drive(buttons_[idx].contact_token, atmegavm::PinLevel::hi_z());
        }
    }
}

void SpicboardUi::drive_gpio_inject(int port, int bit, GpioInject mode) {
    if (port < 0 || port >= 5 || bit < 0 || bit >= 8) return;
    gpio_inject_[port][bit] = mode;
    atmegavm::SignalNet *nets[5] = {pa_, pb_, pc_, pd_, pe_};
    const void *tok = gpio_inject_token(port, bit);
    if (mode == GpioInject::ForceLow) {
        nets[port][bit].drive(tok, atmegavm::PinLevel::strong_low());
    } else if (mode == GpioInject::ForceHigh) {
        nets[port][bit].drive(tok, atmegavm::PinLevel::strong_high());
    } else {
        nets[port][bit].drive(tok, atmegavm::PinLevel::hi_z());
    }
}

void SpicboardUi::clear_all_gpio_injects() {
    atmegavm::SignalNet *nets[5] = {pa_, pb_, pc_, pd_, pe_};
    for (int p = 0; p < 5; ++p) {
        for (int b = 0; b < 8; ++b) {
            nets[p][b].disconnect(gpio_inject_token(p, b));
            gpio_inject_[p][b] = GpioInject::Floating;
        }
    }
}

bool SpicboardUi::load_binary_file(const std::string &path) {
    atmegavm::LoadedFirmware fw;
    std::string err;
    if (!atmegavm::load_firmware_file(path, fw, err)) {
        usart_log_ += "[ERR] " + err + "\n";
        return false;
    }
    loaded_image_ = std::move(fw.flash);
    loaded_file_path_ = path;
    capture_watched_stamp();
    active_demo_ = -1;
    size_t slash = path.find_last_of("/\\");
    loaded_label_ = (slash == std::string::npos) ? path : path.substr(slash + 1);
    clear_usart_log();
    usart_log_ += "[INFO] Loaded " + loaded_label_ + " (" + fw.format + ", " +
                  std::to_string(loaded_image_.size()) + " B";
    if (fw.has_detected_mcu) {
        usart_log_ += ", " + fw.device_name;
    }
    usart_log_ += ")\n";

    // Auto-discover companion <firmware>.board file next to firmware, else auto-select SPiCboard v3 for ATmega328PB ELF
    bool loaded_sidecar = false;
    if (!board_explicitly_set_) {
        size_t dot = path.find_last_of('.');
        std::string stem = (dot != std::string::npos && (slash == std::string::npos || dot > slash))
                               ? path.substr(0, dot) : path;
        std::string sidecar = stem + ".board";
        if (file_exists(sidecar)) {
            loaded_sidecar = load_board_file(sidecar);
            board_explicitly_set_ = false;
        }
    }
    if (!loaded_sidecar && !board_explicitly_set_ && fw.has_detected_mcu &&
        fw.detected_mcu == McuModel::ATmega328PB) {
        if (to_lower_ascii(fw.device_name) == "atmega328p") {
            select_board_preset(6); // Arduino Uno (ATmega328P @ 16 MHz)
        } else {
            select_board_preset(3); // SPiCboard v3 (16 MHz + OLED + 74HC595)
        }
    } else if (!loaded_sidecar && !board_explicitly_set_ && fw.has_detected_mcu &&
               fw.detected_mcu == McuModel::ATmega32 && mcu_->is_328pb()) {
        select_board_preset(0); // SPiCboard v2 (ATmega32)
    } else if (fw.has_detected_mcu && mcu_->model() != fw.detected_mcu && !board_cfg_.has_mcu) {
        detach_board_components();
        mcu_->set_model(fw.detected_mcu);
        attach_board_components();
        sync_arduino_signature();
    }

    if (mcu_->is_328pb() && vjit::is_supported()) {
        use_jit_ = true; // Keep 16 MHz real-time effortless
    }
    turbo_mode_ = false;
    reset_mcu();
    return true;
}

void SpicboardUi::load_builtin_demo(int demo_index) {
    active_demo_ = demo_index;
    loaded_file_path_.clear();
    has_watched_stamp_ = false;
    clear_usart_log();
    if (demo_index == 0) {
        select_board_preset(0); // SPiCboard
        loaded_image_ = build_demo_spicboard();
        loaded_label_ = "Demo 1: SPiCboard";
        turbo_mode_ = false;
    } else if (demo_index == 1) {
        select_board_preset(1); // Breadboard XL (16 LEDs, 4x CC 7-Seg, PU/PD Btns & Switches)
        loaded_image_ = build_demo_breadboard();
        loaded_label_ = "Demo 2: Breadboard XL";
        turbo_mode_ = false;
    } else if (demo_index == 2) {
        if (mcu_->is_328pb()) select_board_preset(0);
        loaded_image_ = build_demo_hello();
        loaded_label_ = "Demo 3: Hallo VM";
        turbo_mode_ = false;
    } else {
        if (mcu_->is_328pb()) select_board_preset(0);
        loaded_image_ = build_demo_bench();
        loaded_label_ = "Demo 4: JIT Bench";
        turbo_mode_ = true;
    }
    reset_mcu();
}

void SpicboardUi::set_adc_noise(uint8_t lsb) {
    if (mcu_) mcu_->set_adc_noise_lsb(lsb);
    last_render_ns_ = 0;
}

void SpicboardUi::set_i2c_trace(bool enabled) {
    i2c_trace_ = enabled;
    if (!mcu_) return;
    if (enabled) {
        mcu_->set_i2c_trace_callback([this](const std::string &line) {
            i2c_history_.push_back(line);
            if (i2c_history_.size() > 128u) i2c_history_.pop_front();
            append_log("[I2C] " + line + "\n");
        });
    } else {
        mcu_->set_i2c_trace_callback(nullptr);
    }
    last_render_ns_ = 0;
}

void SpicboardUi::set_mcu_model(McuModel model) {
    if (!mcu_ || mcu_->model() == model) return;
    detach_board_components();
    mcu_->set_model(model);
    attach_board_components();
    if (!loaded_image_.empty()) {
        mcu_->flash_bytes(loaded_image_.data(), loaded_image_.size());
    }
    sync_arduino_signature();
    reset_mcu();
    last_render_ns_ = 0;
}

void SpicboardUi::append_log(const std::string &msg) {
    usart_log_ += msg;
    if (usart_log_.size() > 8192u) {
        const size_t drop = usart_log_.size() - 4096u;
        usart_log_.erase(0, drop);
        usart_log_base_offset_ += drop;
    }
}

void SpicboardUi::clear_usart_log() {
    usart_log_base_offset_ += usart_log_.size();
    usart_log_.clear();
}

std::string SpicboardUi::usart_log_since(uint64_t since, uint64_t &next_offset, bool &truncated) const {
    const uint64_t total = usart_log_base_offset_ + usart_log_.size();
    next_offset = total;
    truncated = since < usart_log_base_offset_;
    if (since >= total) return {};
    const size_t start = truncated ? 0u : static_cast<size_t>(since - usart_log_base_offset_);
    return usart_log_.substr(start);
}

void SpicboardUi::set_running(bool running) {
    running_ = running;
    last_render_ns_ = 0;
    last_tick_ns_ = 0;
}

uint64_t SpicboardUi::step_instructions(uint64_t count, int jit_override) {
    running_ = false;
    if (!mcu_ || count == 0u) {
        finalize_seg7_frame(false);
        return 0u;
    }
    const bool eff_jit = (jit_override < 0) ? use_jit_ : (jit_override > 0 && vjit::is_supported());
    mcu_->begin_duty_window();
    uint64_t done = 0u;
    const uint64_t sample_stride = (count > 200000u) ? 4096u : 64u;
    while (done < count) {
        const uint64_t chunk = std::min(count - done, sample_stride);
        uint64_t ran = 0u;
        if (eff_jit && chunk > 1u) {
            ran = mcu_->step_jit(static_cast<int32_t>(chunk));
        } else {
            for (uint64_t i = 0; i < chunk; ++i) mcu_->step();
            ran = chunk;
        }
        if (ran == 0u) break;
        done += ran;
        total_steps_ += ran;
        sample_seg7();
    }
    finalize_seg7_frame(true);
    last_render_ns_ = 0;
    return done;
}

uint64_t SpicboardUi::step_cycles(uint64_t cycles, int jit_override) {
    running_ = false;
    if (!mcu_ || cycles == 0u) {
        finalize_seg7_frame(false);
        return 0u;
    }
    const bool eff_jit = (jit_override < 0) ? use_jit_ : (jit_override > 0 && vjit::is_supported());
    mcu_->begin_duty_window();
    uint64_t rem = cycles;
    uint64_t total_ran = 0u;
    const uint64_t stride = (cycles > 500000u) ? 16384u : 256u;
    while (rem > 0u) {
        const uint64_t chunk = std::min(rem, stride);
        const uint64_t ran = mcu_->run_cycles(chunk, eff_jit);
        total_ran += ran;
        total_steps_ += ran;
        sample_seg7();
        if (chunk >= rem) break;
        rem -= chunk;
    }
    finalize_seg7_frame(true);
    last_render_ns_ = 0;
    return total_ran;
}

bool SpicboardUi::load_firmware_from_bytes(const uint8_t *data, size_t size, const std::string &hint,
                                           const std::string &label, std::string &err) {
    atmegavm::LoadedFirmware fw;
    if (!atmegavm::load_firmware_bytes(data, size, hint, fw, err)) {
        return false;
    }
    loaded_image_ = std::move(fw.flash);
    loaded_file_path_.clear();
    has_watched_stamp_ = false;
    active_demo_ = -1;
    loaded_label_ = label.empty() ? ("MCP (" + fw.format + ")") : label;
    if (fw.has_detected_mcu && mcu_ && mcu_->model() != fw.detected_mcu && !board_cfg_.has_mcu) {
        detach_board_components();
        mcu_->set_model(fw.detected_mcu);
        attach_board_components();
        sync_arduino_signature();
    }
    if (mcu_ && mcu_->is_328pb() && vjit::is_supported()) {
        use_jit_ = true;
    }
    turbo_mode_ = false;
    append_log("[MCP] Loaded " + loaded_label_ + " (" + std::to_string(loaded_image_.size()) + " B)\n");
    reset_mcu();
    return true;
}

void SpicboardUi::set_button_state(size_t idx, bool pressed) {
    drive_button(idx, pressed);
    last_render_ns_ = 0;
}

bool SpicboardUi::set_gpio_mode(int port, int bit, int mode) {
    if (port < 0 || port >= 5 || bit < 0 || bit >= 8) return false;
    GpioInject m = (mode == 1) ? GpioInject::ForceLow
                 : (mode == 2) ? GpioInject::ForceHigh
                               : GpioInject::Floating;
    drive_gpio_inject(port, bit, m);
    last_render_ns_ = 0;
    return true;
}

void SpicboardUi::clear_gpio_modes() {
    clear_all_gpio_injects();
    last_render_ns_ = 0;
}

bool SpicboardUi::region_rect(const std::string &name, int &x, int &y, int &w, int &h) const {
    const std::string low = to_lower_ascii(name);
    auto set_clamped = [&](int rx, int ry, int rw, int rh) -> bool {
        int x0 = std::clamp(rx, 0, kWidth);
        int y0 = std::clamp(ry, 0, kHeight);
        int x1 = std::clamp(rx + rw, x0, kWidth);
        int y1 = std::clamp(ry + rh, y0, kHeight);
        if (x1 <= x0 || y1 <= y0) return false;
        x = x0; y = y0; w = x1 - x0; h = y1 - y0;
        return true;
    };
    if (low.empty() || low == "full") return set_clamped(0, 0, kWidth, kHeight);
    if (low == "pcb" || low == "board") return set_clamped(16, 78, 654, 318);
    if (low == "gpio") return set_clamped(16, 404, 654, 140);
    if (low == "console" || low == "usart" || low == "serial") return set_clamped(16, 554, 654, 132);
    if (low == "cpu" || low == "telemetry") return set_clamped(684, 78, 420, 466);
    if (low == "settings") return settings_open_ ? set_clamped(240, 76, 640, 548) : false;
    if (low == "oled") return (board_cfg_.has_oled && oled_rc_.w > 0)
                                  ? set_clamped(oled_rc_.x - 2, oled_rc_.y - 2, oled_rc_.w + 4, oled_rc_.h + 4)
                                  : false;
    if (low == "i2c") return (i2c_strip_rc_.w > 0)
                                 ? set_clamped(i2c_strip_rc_.x - 2, i2c_strip_rc_.y - 2, i2c_strip_rc_.w + 4, i2c_strip_rc_.h + 4)
                                 : false;
    if (low == "leds" && !leds_.empty()) {
        int x0 = kWidth, y0 = kHeight, x1 = 0, y1 = 0;
        for (const auto &l : leds_) {
            x0 = std::min(x0, l.cx - l.radius - 22);
            y0 = std::min(y0, l.cy - l.radius - 12);
            x1 = std::max(x1, l.cx + l.radius + 22);
            y1 = std::max(y1, l.cy + l.radius + 26);
        }
        return set_clamped(x0, y0, x1 - x0, y1 - y0);
    }
    if (low == "seg7" && !seg7s_.empty()) {
        int x0 = kWidth, y0 = kHeight, x1 = 0, y1 = 0;
        for (const auto &s : seg7s_) {
            x0 = std::min(x0, s.rc.x); y0 = std::min(y0, s.rc.y);
            x1 = std::max(x1, s.rc.x + s.rc.w); y1 = std::max(y1, s.rc.y + s.rc.h);
        }
        return set_clamped(x0 - 8, y0 - 8, (x1 - x0) + 16, (y1 - y0) + 16);
    }
    if (low.rfind("seg7:", 0) == 0) {
        int idx = std::atoi(low.c_str() + 5);
        if (idx >= 0 && static_cast<size_t>(idx) < seg7s_.size()) {
            const Rect &r = seg7s_[idx].rc;
            return set_clamped(r.x - 4, r.y - 4, r.w + 8, r.h + 8);
        }
        return false;
    }
    if (low == "lcd" && !lcds_.empty()) {
        int x0 = kWidth, y0 = kHeight, x1 = 0, y1 = 0;
        for (const auto &l : lcds_) {
            x0 = std::min(x0, l.rc.x); y0 = std::min(y0, l.rc.y);
            x1 = std::max(x1, l.rc.x + l.rc.w); y1 = std::max(y1, l.rc.y + l.rc.h);
        }
        return set_clamped(x0 - 6, y0 - 6, (x1 - x0) + 12, (y1 - y0) + 12);
    }
    if (low.rfind("lcd:", 0) == 0) {
        int idx = std::atoi(low.c_str() + 4);
        if (idx >= 0 && static_cast<size_t>(idx) < lcds_.size()) {
            const Rect &r = lcds_[idx].rc;
            return set_clamped(r.x - 4, r.y - 4, r.w + 8, r.h + 8);
        }
        return false;
    }
    return false;
}

void SpicboardUi::set_settings_open(bool open) {
    settings_open_ = open;
    focused_field_ = 0;
    if (open) {
        mcp_port_edit_ = std::to_string(mcp_status_.port);
        arduino_port_edit_ = std::to_string(arduino_status_.port);
        settings_msg_.clear();
        settings_msg_err_ = false;
    }
    last_render_ns_ = 0;
}

bool SpicboardUi::handle_escape() {
    if (settings_open_) {
        set_settings_open(false);
        return true;
    }
    return false;
}

void SpicboardUi::set_mcp_status(const McpUiStatus &st) {
    const bool changed = (mcp_status_.enabled != st.enabled || mcp_status_.listening != st.listening ||
                          mcp_status_.port != st.port || mcp_status_.requests != st.requests ||
                          mcp_status_.error != st.error);
    mcp_status_ = st;
    if (focused_field_ != 1) mcp_port_edit_ = std::to_string(st.port);
    if (changed) last_render_ns_ = 0;
}

void SpicboardUi::set_arduino_status(const ArduinoUiStatus &st) {
    const bool changed = (arduino_status_.enabled != st.enabled || arduino_status_.port != st.port ||
                          arduino_status_.endpoint != st.endpoint || arduino_status_.error != st.error ||
                          arduino_status_.external_transport != st.external_transport);
    arduino_status_ = st;
    if (focused_field_ != 2) arduino_port_edit_ = std::to_string(st.port);
    if (changed && settings_open_) last_render_ns_ = 0;
}

void SpicboardUi::set_on_apply_mcp(std::function<void(bool, uint16_t)> fn) { on_apply_mcp_ = std::move(fn); }
void SpicboardUi::set_on_apply_arduino_tcp(std::function<void(bool, uint16_t)> fn) { on_apply_arduino_tcp_ = std::move(fn); }
void SpicboardUi::set_on_save_settings(std::function<bool(std::string &)> fn) { on_save_settings_ = std::move(fn); }

atmegavm::AppSettings SpicboardUi::export_settings() const {
    atmegavm::AppSettings s;
    s.mcp_enabled = mcp_status_.enabled;
    s.mcp_port = mcp_status_.port;
    s.arduino_tcp_enabled = arduino_status_.enabled && !arduino_status_.external_transport;
    s.arduino_tcp_port = arduino_status_.port;
    s.adc_noise_lsb = mcu_ ? mcu_->adc_noise_lsb() : 0u;
    s.auto_reload = auto_reload_;
    s.i2c_trace = i2c_trace_;
    s.oled_rotate_180 = oled_rotate_180_;
    return s;
}

void SpicboardUi::set_auto_reload(bool enabled) {
    auto_reload_ = enabled;
    if (enabled && !loaded_file_path_.empty()) {
        capture_watched_stamp();
    }
    last_render_ns_ = 0;
}

void SpicboardUi::capture_watched_stamp() {
    has_watched_stamp_ = false;
    if (loaded_file_path_.empty()) return;
    std::error_code ec;
    const std::filesystem::path p = atmegavm::path_from_string(loaded_file_path_);
    if (!std::filesystem::is_regular_file(p, ec) || ec) return;
    auto ft = std::filesystem::last_write_time(p, ec);
    if (ec) return;
    uint64_t sz = std::filesystem::file_size(p, ec);
    if (ec) return;
    watched_mtime_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(ft.time_since_epoch()).count();
    watched_size_ = sz;
    has_watched_stamp_ = true;
}

bool SpicboardUi::check_auto_reload(int64_t now_ns_val, bool force) {
    if (!auto_reload_ || loaded_file_path_.empty()) return false;
    constexpr int64_t kPollIntervalNs = 300000000LL; // 300 ms
    if (!force && last_watch_check_ns_ != 0 && (now_ns_val - last_watch_check_ns_) < kPollIntervalNs) {
        return false;
    }
    last_watch_check_ns_ = now_ns_val;

    std::error_code ec;
    const std::filesystem::path p = atmegavm::path_from_string(loaded_file_path_);
    if (!std::filesystem::is_regular_file(p, ec) || ec) return false;
    auto ft = std::filesystem::last_write_time(p, ec);
    if (ec) return false;
    uint64_t sz = std::filesystem::file_size(p, ec);
    if (ec || sz == 0u) return false;
    int64_t mtime_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(ft.time_since_epoch()).count();
    if (has_watched_stamp_ && mtime_ns == watched_mtime_ns_ && sz == watched_size_) {
        return false;
    }

    atmegavm::LoadedFirmware fw;
    std::string err;
    if (!atmegavm::load_firmware_file(loaded_file_path_, fw, err)) {
        // Likely mid-write by compiler/Arduino IDE; retry on next poll without touching running flash.
        return false;
    }
    watched_mtime_ns_ = mtime_ns;
    watched_size_ = sz;
    has_watched_stamp_ = true;
    loaded_image_ = std::move(fw.flash);
    append_log("[RELOAD] " + loaded_label_ + " (" + std::to_string(loaded_image_.size()) + " B)\n");
    reset_mcu();
    return true;
}

void SpicboardUi::sync_arduino_signature() {
    if (!arduino_link_ || !mcu_) return;
    if (mcu_->is_328pb()) {
        // Report ATmega328P signature so standard `avrdude -c arduino -p atmega328p` accepts uploads.
        arduino_link_->bootloader().set_signature(0x1Eu, 0x95u, 0x0Fu);
    } else {
        arduino_link_->bootloader().set_signature(0x1Eu, 0x95u, 0x02u);
    }
}

void SpicboardUi::set_arduino_link(atmegavm::ArduinoLink *link) {
    if (arduino_link_) {
        auto &bl = arduino_link_->bootloader();
        bl.set_flash_reader(nullptr);
        bl.set_flash_commit(nullptr);
        bl.set_reset_callback(nullptr);
        bl.set_uart_rx(nullptr);
    }
    arduino_link_ = link;
    if (!arduino_link_) return;
    sync_arduino_signature();
    auto &bl = arduino_link_->bootloader();
    bl.set_flash_reader([this](size_t byte_addr) -> uint8_t {
        if (!mcu_ || !mcu_->cpu()) return 0xFFu;
        uint16_t word = mcu_->cpu()->fetch_flash_word(static_cast<uint16_t>((byte_addr >> 1u) & 0x3FFFu));
        return (byte_addr & 1u) ? static_cast<uint8_t>(word >> 8u) : static_cast<uint8_t>(word & 0xFFu);
    });
    bl.set_flash_commit([this](const std::vector<uint8_t> &img) {
        apply_uploaded_flash(img, "STK500 upload");
    });
    bl.set_reset_callback([this]() {
        reset_mcu();
    });
    bl.set_uart_rx([this](uint8_t b) {
        if (mcu_ && mcu_->usart()) mcu_->usart()->push_rx_byte(b);
    });
}

void SpicboardUi::apply_uploaded_flash(const std::vector<uint8_t> &image, const std::string &label) {
    loaded_image_ = image;
    loaded_file_path_.clear();
    has_watched_stamp_ = false;
    active_demo_ = -1;
    loaded_label_ = label;
    if (mcu_ && mcu_->is_328pb() && vjit::is_supported()) {
        use_jit_ = true;
    }
    turbo_mode_ = false;
    running_ = true;
    append_log("[STK500] Flashed " + std::to_string(loaded_image_.size()) + " B via " +
               (arduino_link_ ? arduino_link_->endpoint() : label) + "\n");
    reset_mcu();
}

void SpicboardUi::set_oled_rotate_180(bool rotated) {
    oled_rotate_180_ = rotated;
    last_render_ns_ = 0;
}

void SpicboardUi::set_use_jit(bool enabled) {
    use_jit_ = enabled && vjit::is_supported();
    last_render_ns_ = 0;
}

void SpicboardUi::set_turbo(bool enabled) {
    turbo_mode_ = enabled;
    steps_in_window_ = 0;
    stats_window_start_ns_ = 0;
    last_render_ns_ = 0;
    last_tick_ns_ = 0;
}

void SpicboardUi::set_open_file_handler(std::function<std::string()> fn) {
    open_file_fn_ = std::move(fn);
}

void SpicboardUi::set_open_board_handler(std::function<std::string()> fn) {
    open_board_fn_ = std::move(fn);
}

void SpicboardUi::set_save_vcd_handler(std::function<std::string()> fn) {
    save_vcd_fn_ = std::move(fn);
}

void SpicboardUi::sample_seg7() {
    for (auto &seg : seg7s_) {
        bool en_active = seg.spec.enable_active_high ? (seg.state_enable != 0) : (seg.state_enable == 0);
        for (int i = 0; i < 8; ++i) {
            if (seg.spec.segments[i].kind == atmegavm::PinRef::Kind::NC) continue;
            bool lit = false;
            if (en_active) {
                lit = seg.spec.common_anode ? (seg.state_seg[i] == 0) : (seg.state_seg[i] != 0);
            }
            if (lit) seg.on_samples[i]++;
        }
        seg.total_samples++;
    }
}

void SpicboardUi::finalize_seg7_frame(bool use_duty_window) {
    mcu_->snapshot_duty_window();
    for (auto &led : leds_) {
        float target = led.lit() ? 1.0f : 0.0f;
        if (use_duty_window && led.spec.pin.is_gpio()) {
            float on_duty = led.spec.active_low
                ? mcu_->port_pin_low_duty(led.spec.pin.port_index(), led.spec.pin.bit)
                : mcu_->port_pin_duty(led.spec.pin.port_index(), led.spec.pin.bit);
            // Perceptual gamma curve so PWM LED waves look smooth to the human eye
            target = (on_duty <= 0.001f) ? 0.0f : std::pow(std::clamp(on_duty, 0.0f, 1.0f), 0.55f);
        }
        led.brightness = use_duty_window ? (led.brightness * 0.25f + target * 0.75f) : target;
        if (led.brightness < 0.01f) led.brightness = 0.0f;
    }
    for (auto &seg : seg7s_) {
        if (seg.is_shift_v3) {
            for (int i = 0; i < 7; ++i) {
                float duty = mcu_->v3_seg7_duty(seg.shift_digit, i);
                float target = std::min(1.0f, duty * 2.4f); // 1/2 multiplex boost
                seg.brightness[i] = use_duty_window ? (seg.brightness[i] * 0.35f + target * 0.65f) : target;
                if (seg.brightness[i] < 0.02f) seg.brightness[i] = 0.0f;
            }
            seg.brightness[7] = 0.0f;
            continue;
        }
        if (seg.total_samples == 0) continue;
        float inv = 1.0f / static_cast<float>(seg.total_samples);
        for (int i = 0; i < 8; ++i) {
            float duty = static_cast<float>(seg.on_samples[i]) * inv;
            float target = std::min(1.0f, duty * 4.5f); // Boost multiplexed duty cycle (1/2 .. 1/4)
            seg.brightness[i] = seg.brightness[i] * 0.45f + target * 0.55f;
            if (seg.brightness[i] < 0.02f) seg.brightness[i] = 0.0f;
            seg.on_samples[i] = 0;
        }
        seg.total_samples = 0;
    }
}

void SpicboardUi::handle_event(const UiEvent &ev) {
    if (ev.type != UiEvent::Type::MouseMove) {
        last_render_ns_ = 0;
    }
    if (settings_open_) {
        if (ev.type == UiEvent::Type::MouseMove) {
            hover_x_ = ev.x;
            hover_y_ = ev.y;
        }
        handle_settings_event(ev);
        return;
    }
    if (ev.type == UiEvent::Type::MouseMove) {
        hover_x_ = ev.x;
        hover_y_ = ev.y;
        if (dragging_analog_ >= 0 && static_cast<size_t>(dragging_analog_) < analogs_.size()) {
            const Rect &rc = analogs_[dragging_analog_].track_rc;
            int pct = ((ev.x - rc.x) * 100) / std::max(1, rc.w);
            analogs_[dragging_analog_].value_pct = std::clamp(pct, 0, 100);
            drive_analog(static_cast<size_t>(dragging_analog_));
        }
        return;
    }

    if (ev.type == UiEvent::Type::MouseUp) {
        dragging_analog_ = -1;
        if (held_button_idx_ >= 0 && static_cast<size_t>(held_button_idx_) < buttons_.size()) {
            if (!buttons_[held_button_idx_].spec.toggle) {
                drive_button(static_cast<size_t>(held_button_idx_), false);
            }
        }
        held_button_idx_ = -1;
        if (held_gpio_port_ >= 0 && held_gpio_bit_ >= 0) {
            drive_gpio_inject(held_gpio_port_, held_gpio_bit_, GpioInject::Floating);
            held_gpio_port_ = -1;
            held_gpio_bit_  = -1;
        }
        return;
    }

    if (ev.type == UiEvent::Type::MouseDown) {
        hover_x_ = ev.x;
        hover_y_ = ev.y;

        if (rc_btn_run_.contains(ev.x, ev.y)) {
            running_ = !running_;
        } else if (rc_btn_step_.contains(ev.x, ev.y)) {
            running_ = false;
            mcu_->step();
            sample_seg7();
            total_steps_++;
        } else if (rc_btn_reset_.contains(ev.x, ev.y)) {
            reset_mcu();
            if (arduino_link_) arduino_link_->arm_bootloader(now_ns() / 1000000LL, 2000, false);
        } else if (rc_btn_jit_.contains(ev.x, ev.y)) {
            set_use_jit(!use_jit_);
        } else if (rc_btn_speed_.contains(ev.x, ev.y)) {
            turbo_mode_ = !turbo_mode_;
        } else if (rc_btn_board_.contains(ev.x, ev.y)) {
            cycle_board_preset();
        } else if (rc_btn_load_board_.contains(ev.x, ev.y)) {
            if (open_board_fn_) {
                std::string path = open_board_fn_();
                if (!path.empty()) load_board_file(path);
            }
        } else if (rc_btn_load_bin_.contains(ev.x, ev.y)) {
            if (open_file_fn_) {
                std::string path = open_file_fn_();
                if (!path.empty()) load_binary_file(path);
            }
        } else if (rc_btn_noise_.contains(ev.x, ev.y)) {
            uint8_t cur = mcu_->adc_noise_lsb();
            set_adc_noise(cur == 0u ? 2u : 0u);
        } else if (rc_btn_vcd_.contains(ev.x, ev.y)) {
            if (mcu_->is_vcd_recording()) {
                mcu_->stop_vcd();
                usart_log_ += "[VCD] Stopped recording.\n";
            } else {
                std::string target = save_vcd_fn_ ? save_vcd_fn_() : std::string("atmegavm_trace.vcd");
                if (!target.empty()) {
                    if (mcu_->start_vcd(target)) {
                        usart_log_ += "[VCD] Recording to " + target + " (GTKWave).\n";
                    } else {
                        usart_log_ += "[VCD ERR] Could not open " + target + "\n";
                    }
                }
            }
        } else if (rc_btn_settings_.contains(ev.x, ev.y)) {
            set_settings_open(true);
        } else if (rc_btn_clear_.contains(ev.x, ev.y)) {
            clear_usart_log();
        } else if (board_cfg_.has_oled && rc_btn_oled_rot_.contains(ev.x, ev.y)) {
            oled_rotate_180_ = !oled_rotate_180_;
        } else {
            // Demo buttons
            for (int i = 0; i < 4; ++i) {
                if (rc_btn_demo_[i].contains(ev.x, ev.y)) {
                    load_builtin_demo(i);
                    return;
                }
            }
            // Dynamic board buttons & toggle switches
            for (size_t i = 0; i < buttons_.size(); ++i) {
                if (buttons_[i].rc.contains(ev.x, ev.y)) {
                    if (buttons_[i].spec.toggle) {
                        drive_button(i, !buttons_[i].pressed);
                    } else {
                        held_button_idx_ = static_cast<int>(i);
                        drive_button(i, true);
                    }
                    return;
                }
            }
            // Dynamic analog sliders
            for (size_t i = 0; i < analogs_.size(); ++i) {
                const Rect &rc = analogs_[i].track_rc;
                Rect hit = {rc.x - 8, rc.y - 8, rc.w + 16, rc.h + 16};
                if (hit.contains(ev.x, ev.y)) {
                    dragging_analog_ = static_cast<int>(i);
                    int pct = ((ev.x - rc.x) * 100) / std::max(1, rc.w);
                    analogs_[i].value_pct = std::clamp(pct, 0, 100);
                    drive_analog(i);
                    return;
                }
            }
            // Live-GPIO Auto-Panel cells (32 pins: PA..PD on m32, PB..PE on 328PB)
            bool is_328 = mcu_->is_328pb();
            portx *ports[4]{};
            if (is_328) {
                ports[0] = mcu_->port_b(); ports[1] = mcu_->port_c();
                ports[2] = mcu_->port_d(); ports[3] = mcu_->port_e();
            } else {
                ports[0] = mcu_->port_a(); ports[1] = mcu_->port_b();
                ports[2] = mcu_->port_c(); ports[3] = mcu_->port_d();
            }
            for (int p = 0; p < 4; ++p) {
                int ap = is_328 ? (p + 1) : p;
                for (int b = 0; b < 8; ++b) {
                    if (rc_gpio_cell_[p][b].contains(ev.x, ev.y)) {
                        uint8_t ddr  = ports[p] ? ports[p]->ddr_value() : 0;
                        uint8_t port = ports[p] ? ports[p]->port_value() : 0;
                        bool is_out  = ((ddr >> b) & 1u) != 0u;
                        bool is_pu   = !is_out && (((port >> b) & 1u) != 0u);
                        if (is_out) {
                            return; // MCU-driven output: read-only indicator
                        }
                        if (is_pu) {
                            // Input with internal pull-up: momentary GND push button!
                            held_gpio_port_ = ap;
                            held_gpio_bit_  = b;
                            drive_gpio_inject(ap, b, GpioInject::ForceLow);
                        } else {
                            // Floating Hi-Z input: cycle Floating -> HIGH -> LOW -> Floating
                            GpioInject cur = gpio_inject_[ap][b];
                            GpioInject nxt = (cur == GpioInject::Floating)  ? GpioInject::ForceHigh
                                           : (cur == GpioInject::ForceHigh) ? GpioInject::ForceLow
                                                                            : GpioInject::Floating;
                            drive_gpio_inject(ap, b, nxt);
                        }
                        return;
                    }
                }
            }
        }
        return;
    }

    if (ev.type == UiEvent::Type::KeyDown) {
        if (ev.key == ' ') running_ = !running_;
        else if (ev.key == 'S') { running_ = false; mcu_->step(); sample_seg7(); total_steps_++; }
        else if (ev.key == 'R') {
            reset_mcu();
            if (arduino_link_) arduino_link_->arm_bootloader(now_ns() / 1000000LL, 2000, false);
        }
        else if (ev.key == 'J') set_use_jit(!use_jit_);
        else if (ev.key == 'T') turbo_mode_ = !turbo_mode_;
        else if (ev.key == 'B') cycle_board_preset();
        else if (ev.key == 'W') {
            set_auto_reload(!auto_reload_);
            append_log(auto_reload_ ? "[WATCH] Auto-reload ON\n" : "[WATCH] Auto-reload OFF\n");
        }
        else if (ev.key == 'O' && board_cfg_.has_oled) { oled_rotate_180_ = !oled_rotate_180_; }
        else if (ev.key == ',') { set_settings_open(true); }
        else {
            for (size_t i = 0; i < buttons_.size(); ++i) {
                if (buttons_[i].spec.hotkey != 0 && ev.key == buttons_[i].spec.hotkey) {
                    if (buttons_[i].spec.toggle) {
                        drive_button(i, !buttons_[i].pressed);
                    } else {
                        drive_button(i, true);
                    }
                }
            }
        }
    } else if (ev.type == UiEvent::Type::KeyUp) {
        for (size_t i = 0; i < buttons_.size(); ++i) {
            if (buttons_[i].spec.hotkey != 0 && ev.key == buttons_[i].spec.hotkey && !buttons_[i].spec.toggle) {
                drive_button(i, false);
            }
        }
    }
}

void SpicboardUi::force_render() {
    finalize_seg7_frame();
    render();
    last_render_ns_ = now_ns();
    fb_dirty_ = true;
}

void SpicboardUi::tick_frame() {
    int64_t t_start = now_ns();
    double dt_sec = (last_tick_ns_ > 0) ? (static_cast<double>(t_start - last_tick_ns_) / 1e9) : (1.0 / 60.0);
    if (dt_sec <= 0.0 || dt_sec > 0.25) dt_sec = 1.0 / 60.0;
    last_tick_ns_ = t_start;
    if (stats_window_start_ns_ == 0) {
        stats_window_start_ns_ = t_start;
    }

    if (arduino_link_) {
        arduino_link_->poll(t_start / 1000000LL);
    }
    check_auto_reload(t_start);

    if (running_ && !(arduino_link_ && arduino_link_->is_programming())) {
        if (!turbo_mode_) {
            if (mcu_->is_328pb()) {
                // Real-time 16 MHz cycle-accurate slice (duty-cycle accumulation happens inside atmega32)
                uint64_t target_cycles = std::clamp<uint64_t>(
                    static_cast<uint64_t>(dt_sec * static_cast<double>(mcu_->default_clock_hz())),
                    10000u, 450000u);
                uint64_t ran = mcu_->run_cycles(target_cycles, use_jit_);
                total_steps_ += ran;
                steps_in_window_ += ran;
            } else {
                int target_steps = std::clamp(static_cast<int>(dt_sec * 1000000.0), 1000, 40000);
                int done = 0;
                uint32_t sample_prng = static_cast<uint32_t>(t_start) ^ 0x9E3779B9u;
                while (done < target_steps) {
                    // Randomized slice in [17..32] eliminates stroboscopic aliasing against any mux period
                    sample_prng = sample_prng * 1664525u + 1013904223u;
                    int slice = 17 + static_cast<int>((sample_prng >> 16u) & 15u);
                    int chunk = std::min(slice, target_steps - done);
                    uint64_t ran = use_jit_ ? mcu_->step_jit(chunk) : 0;
                    if (!use_jit_) {
                        for (int i = 0; i < chunk; ++i) mcu_->step();
                        ran = static_cast<uint64_t>(chunk);
                    }
                    if (ran == 0u) break;
                    done += static_cast<int>(ran);
                    total_steps_ += ran;
                    steps_in_window_ += ran;
                    sample_seg7();
                }
            }
        } else {
            // Uncapped MAX mode: run large JIT slices continuously for 12 ms so the
            // platform event loop stays responsive (~80 Hz) without sleeping on timers.
            int64_t deadline = t_start + 12000000LL;
            do {
                uint64_t ran = 0;
                if (use_jit_) {
                    ran = mcu_->step_jit(4000000);
                } else {
                    for (int i = 0; i < 16000; ++i) mcu_->step();
                    ran = 16000;
                }
                if (ran == 0u) break;
                total_steps_ += ran;
                steps_in_window_ += ran;
                sample_seg7();
            } while (now_ns() < deadline);
        }
    } else {
        sample_seg7();
    }

    int64_t t_now = now_ns();
    double elapsed = static_cast<double>(t_now - stats_window_start_ns_) / 1e9;
    if (elapsed >= 0.25) {
        measured_mips_ = (static_cast<double>(steps_in_window_) / elapsed) / 1e6;
        steps_in_window_ = 0;
        stats_window_start_ns_ = t_now;
    }

    // In MAX turbo mode, throttle software 2D redraws to ~30 Hz so >90% of CPU goes to emulation
    constexpr int64_t kTurboRenderIntervalNs = 33000000LL;
    bool due = !turbo_mode_ || !running_ || last_render_ns_ == 0 ||
               (t_now - last_render_ns_) >= kTurboRenderIntervalNs;
    if (due) {
        finalize_seg7_frame();
        render();
        last_render_ns_ = t_now;
        fb_dirty_ = true;
    }
}

// --- Software 2D Renderer ---

void SpicboardUi::clear(uint32_t col) {
    std::fill(fb_.begin(), fb_.end(), col);
}

void SpicboardUi::put_pixel(int x, int y, uint32_t col) {
    if (x >= 0 && x < kWidth && y >= 0 && y < kHeight) {
        fb_[static_cast<size_t>(y) * kWidth + x] = col;
    }
}

void SpicboardUi::blend_pixel(int x, int y, uint32_t col, float alpha) {
    if (x < 0 || x >= kWidth || y < 0 || y >= kHeight || alpha <= 0.0f) return;
    if (alpha >= 1.0f) { put_pixel(x, y, col); return; }
    uint32_t dst = fb_[static_cast<size_t>(y) * kWidth + x];
    int dr = (dst >> 16u) & 0xFF, dg = (dst >> 8u) & 0xFF, db = dst & 0xFF;
    int sr = (col >> 16u) & 0xFF, sg = (col >> 8u) & 0xFF, sb = col & 0xFF;
    uint8_t r = static_cast<uint8_t>(dr + static_cast<int>((sr - dr) * alpha));
    uint8_t g = static_cast<uint8_t>(dg + static_cast<int>((sg - dg) * alpha));
    uint8_t b = static_cast<uint8_t>(db + static_cast<int>((sb - db) * alpha));
    fb_[static_cast<size_t>(y) * kWidth + x] = rgb(r, g, b);
}

void SpicboardUi::fill_rect(int x, int y, int w, int h, uint32_t col) {
    int x0 = std::max(0, x), y0 = std::max(0, y);
    int x1 = std::min(kWidth, x + w), y1 = std::min(kHeight, y + h);
    for (int py = y0; py < y1; ++py) {
        uint32_t *row = fb_.data() + static_cast<size_t>(py) * kWidth;
        for (int px = x0; px < x1; ++px) row[px] = col;
    }
}

void SpicboardUi::fill_round_rect(int x, int y, int w, int h, int r, uint32_t col) {
    if (r <= 1) { fill_rect(x, y, w, h, col); return; }
    r = std::min(r, std::min(w / 2, h / 2));
    for (int py = 0; py < h; ++py) {
        int dy = 0;
        if (py < r) dy = r - py - 1;
        else if (py >= h - r) dy = py - (h - r);
        int dx = (dy > 0) ? (r - static_cast<int>(std::sqrt(static_cast<double>(r * r - dy * dy)) + 0.5)) : 0;
        fill_rect(x + dx, y + py, w - 2 * dx, 1, col);
    }
}

void SpicboardUi::stroke_rect(int x, int y, int w, int h, uint32_t col) {
    fill_rect(x, y, w, 1, col);
    fill_rect(x, y + h - 1, w, 1, col);
    fill_rect(x, y, 1, h, col);
    fill_rect(x + w - 1, y, 1, h, col);
}

void SpicboardUi::fill_circle(int cx, int cy, int r, uint32_t col) {
    int r2 = r * r;
    for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
            if (dx * dx + dy * dy <= r2) put_pixel(cx + dx, cy + dy, col);
        }
    }
}

void SpicboardUi::draw_glow_circle(int cx, int cy, int r, int glow_r, uint8_t cr, uint8_t cg, uint8_t cb, float brightness) {
    float br = std::clamp(brightness, 0.0f, 1.0f);
    if (br > 0.02f) {
        uint32_t c = rgb(cr, cg, cb);
        for (int dy = -glow_r; dy <= glow_r; ++dy) {
            for (int dx = -glow_r; dx <= glow_r; ++dx) {
                float d = std::sqrt(static_cast<float>(dx * dx + dy * dy));
                if (d > r && d <= glow_r) {
                    float a = (1.0f - (d - r) / static_cast<float>(glow_r - r));
                    blend_pixel(cx + dx, cy + dy, c, a * a * 0.52f * br);
                }
            }
        }
    }
    uint8_t off_r = static_cast<uint8_t>(cr / 5 + 12);
    uint8_t off_g = static_cast<uint8_t>(cg / 5 + 12);
    uint8_t off_b = static_cast<uint8_t>(cb / 5 + 12);
    uint8_t mr = static_cast<uint8_t>(off_r + br * (cr - off_r));
    uint8_t mg = static_cast<uint8_t>(off_g + br * (cg - off_g));
    uint8_t mb = static_cast<uint8_t>(off_b + br * (cb - off_b));
    fill_circle(cx, cy, r + 2, 0x0B1510u);
    fill_circle(cx, cy, r, rgb(mr, mg, mb));
    uint8_t hr = static_cast<uint8_t>(std::min(255.0f, mr + 22.0f + 68.0f * br));
    uint8_t hg = static_cast<uint8_t>(std::min(255.0f, mg + 22.0f + 68.0f * br));
    uint8_t hb = static_cast<uint8_t>(std::min(255.0f, mb + 22.0f + 68.0f * br));
    fill_circle(cx - r / 3, cy - r / 3, std::max(2, r / 3), rgb(hr, hg, hb));
}

void SpicboardUi::draw_oled_widget() {
    if (oled_rc_.w <= 0 || oled_rc_.h <= 0) return;
    fill_round_rect(oled_rc_.x, oled_rc_.y, oled_rc_.w, oled_rc_.h, 6, 0x060911u);
    stroke_rect(oled_rc_.x, oled_rc_.y, oled_rc_.w, oled_rc_.h, 0x334155u);
    const int sx = oled_rc_.x + 4;
    const int sy = oled_rc_.y + 4;
    fill_rect(sx, sy, 256, 128, 0x020408u);
    const Ssd1306Display &oled = mcu_->oled();
    if (oled.is_on()) {
        for (int y = 0; y < Ssd1306Display::kHeight; ++y) {
            int py = oled_rotate_180_ ? (Ssd1306Display::kHeight - 1 - y) : y;
            for (int x = 0; x < Ssd1306Display::kWidth; ++x) {
                int px = oled_rotate_180_ ? (Ssd1306Display::kWidth - 1 - x) : x;
                if (oled.pixel(px, py)) {
                    uint32_t col = 0xE0F2FEu;
                    put_pixel(sx + x * 2,     sy + y * 2,     col);
                    put_pixel(sx + x * 2 + 1, sy + y * 2,     col);
                    put_pixel(sx + x * 2,     sy + y * 2 + 1, col);
                    put_pixel(sx + x * 2 + 1, sy + y * 2 + 1, col);
                }
            }
        }
    } else {
        draw_text(sx + 68, sy + 56, "OLED 128x64 (OFF)", 0x334155u, 1);
    }
    char oled_cap[32];
    snprintf(oled_cap, sizeof(oled_cap), "SSD1306 I2C 0x%02X", static_cast<unsigned>(oled.address_7bit()));
    draw_text(oled_rc_.x + 8, oled_rc_.y + oled_rc_.h - 11, oled_cap, 0x64748Bu, 1);
    bool rot_hov = rc_btn_oled_rot_.contains(hover_x_, hover_y_);
    fill_round_rect(rc_btn_oled_rot_.x, rc_btn_oled_rot_.y, rc_btn_oled_rot_.w, rc_btn_oled_rot_.h,
                    3, oled_rotate_180_ ? kBtnActive : (rot_hov ? kBtnHover : 0x111827u));
    stroke_rect(rc_btn_oled_rot_.x, rc_btn_oled_rot_.y, rc_btn_oled_rot_.w, rc_btn_oled_rot_.h,
                oled_rotate_180_ ? 0x93C5FDu : 0x334155u);
    const char *rot_lbl = oled_rotate_180_ ? "ROT:180" : "ROT:  0";
    int rtw = static_cast<int>(std::strlen(rot_lbl)) * 6;
    draw_text(rc_btn_oled_rot_.x + (rc_btn_oled_rot_.w - rtw) / 2,
              rc_btn_oled_rot_.y + 3, rot_lbl,
              oled_rotate_180_ ? 0xFFFFFFu : 0x94A3B8u, 1);
}

void SpicboardUi::draw_lcd_widget(const LcdRuntime &lcd) {
    const Rect &rc = lcd.rc;
    if (rc.w <= 16 || rc.h <= 24 || !lcd.dev) return;
    const int cols = lcd.dev->cols();
    const int rows = lcd.dev->rows();
    const bool bl = lcd.dev->backlight();
    const bool blue = lcd.spec.blue;

    fill_round_rect(rc.x, rc.y, rc.w, rc.h, 6, 0x0B0F17u);
    stroke_rect(rc.x, rc.y, rc.w, rc.h, 0x334155u);

    const int gx = rc.x + 4;
    const int gy = rc.y + 4;
    const int gw = rc.w - 8;
    const int gh = rc.h - 20;
    const uint32_t glass_bg = blue ? (bl ? 0x1448A8u : 0x0A1D42u) : (bl ? 0x6B9E23u : 0x223310u);
    const uint32_t cell_bg  = blue ? (bl ? 0x113E92u : 0x081838u) : (bl ? 0x5D8B1Eu : 0x1D2C0Du);
    const uint32_t ink_col  = blue ? (bl ? 0xE0F2FEu : 0x3B5998u) : (bl ? 0x0E1F05u : 0x3B5420u);
    fill_rect(gx, gy, gw, gh, glass_bg);

    const int sc = (cols * 12 + 12 <= rc.w && rows * 16 + 26 <= rc.h) ? 2 : 1;
    const int tx = gx + std::max(1, (gw - (cols * 6 * sc - sc)) / 2);
    const int ty = gy + std::max(1, (gh - (rows * 8 * sc - sc)) / 2);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            const int cx = tx + c * 6 * sc;
            const int cy = ty + r * 8 * sc;
            fill_rect(cx, cy, 5 * sc, 7 * sc, cell_bg);
            char ch = lcd.dev->char_at(r, c);
            if (ch != ' ') {
                draw_char(cx, cy, ch, ink_col, sc);
            }
        }
    }

    char cap[48];
    snprintf(cap, sizeof(cap), "%s %dx%d I2C 0x%02X",
             lcd.spec.label.c_str(), cols, rows, static_cast<unsigned>(lcd.dev->address_7bit()));
    std::string cap_s(cap);
    if (static_cast<int>(cap_s.size()) * 6 > rc.w - 8) {
        snprintf(cap, sizeof(cap), "%dx%d 0x%02X", cols, rows, static_cast<unsigned>(lcd.dev->address_7bit()));
        cap_s = cap;
    }
    int tw = static_cast<int>(cap_s.size()) * 6;
    draw_text(rc.x + (rc.w - tw) / 2, rc.y + rc.h - 11, cap_s, 0x94A3B8u, 1);
}

void SpicboardUi::draw_i2c_strip() {
    const Rect &rc = i2c_strip_rc_;
    if (rc.w <= 0 || rc.h <= 0 || i2c_addrs_.empty()) return;
    fill_round_rect(rc.x, rc.y, rc.w, rc.h, 5, 0x0B121Eu);
    stroke_rect(rc.x, rc.y, rc.w, rc.h, 0x334155u);
    const char *title = (mcu_ && mcu_->is_328pb()) ? "I2C BUS (A4/A5)" : "I2C BUS (PC1/PC0)";
    int ttw = static_cast<int>(std::strlen(title)) * 6;
    draw_text(rc.x + (rc.w - ttw) / 2, rc.y + 6, title, 0x94A3B8u, 1);

    auto fmt_row = [&](size_t start, size_t end) {
        std::string s;
        char buf[8];
        for (size_t i = start; i < end && i < i2c_addrs_.size(); ++i) {
            if (!s.empty()) s.push_back(' ');
            snprintf(buf, sizeof(buf), "0x%02X", static_cast<unsigned>(i2c_addrs_[i]));
            s += buf;
        }
        return s;
    };
    const size_t per_row = std::max<size_t>(1u, static_cast<size_t>((rc.w - 8) / 30));
    std::string r0 = fmt_row(0, per_row);
    draw_text(rc.x + (rc.w - static_cast<int>(r0.size()) * 6) / 2, rc.y + 19, r0, 0x38BDF8u, 1);
    if (i2c_addrs_.size() > per_row && rc.h >= 44) {
        std::string r1 = fmt_row(per_row, per_row * 2u);
        if (i2c_addrs_.size() > per_row * 2u) r1 += "..";
        draw_text(rc.x + (rc.w - static_cast<int>(r1.size()) * 6) / 2, rc.y + 31, r1, 0x38BDF8u, 1);
    }
}

void SpicboardUi::draw_char(int x, int y, char c, uint32_t col, int scale) {
    if (c < 0x20 || c > 0x7E) c = '?';
    const uint8_t *glyph = kFont5x7[c - 0x20];
    for (int cx = 0; cx < 5; ++cx) {
        uint8_t bits = glyph[cx];
        for (int cy = 0; cy < 7; ++cy) {
            if (bits & (1u << cy)) {
                fill_rect(x + cx * scale, y + cy * scale, scale, scale, col);
            }
        }
    }
}

void SpicboardUi::draw_text(int x, int y, const std::string &s, uint32_t col, int scale) {
    int cur_x = x;
    for (char c : s) {
        draw_char(cur_x, y, c, col, scale);
        cur_x += 6 * scale;
    }
}

void SpicboardUi::draw_button(const Rect &rc, const char *label, bool active, bool accent) {
    bool hovered = rc.contains(hover_x_, hover_y_);
    uint32_t bg = active ? (accent ? kAccentGreen : kBtnActive) : (hovered ? kBtnHover : kBtnBg);
    fill_round_rect(rc.x, rc.y, rc.w, rc.h, 5, bg);
    stroke_rect(rc.x, rc.y, rc.w, rc.h, active ? 0x93C5FDu : kBorderColor);
    int tw = static_cast<int>(std::strlen(label)) * 6;
    draw_text(rc.x + (rc.w - tw) / 2, rc.y + (rc.h - 7) / 2, label,
              (active && accent) ? 0x09130Cu : kTextPrimary, 1);
}

void SpicboardUi::draw_seg7_widget(const Seg7Runtime &seg) {
    const Rect &rc = seg.rc;
    fill_round_rect(rc.x, rc.y, rc.w, rc.h, 6, 0x0B0E14u);
    stroke_rect(rc.x, rc.y, rc.w, rc.h, kBorderColor);

    auto seg_col = [&](float b) -> uint32_t {
        uint8_t r = static_cast<uint8_t>(22 + static_cast<int>(b * (seg.spec.r - 22)));
        uint8_t g = static_cast<uint8_t>(22 + static_cast<int>(b * (seg.spec.g - 22)));
        uint8_t bl = static_cast<uint8_t>(28 + static_cast<int>(b * (seg.spec.b - 28)));
        return rgb(r, g, bl);
    };

    int pad_x = std::max(4, rc.w / 6);
    int ox = rc.x + pad_x;
    int oy = rc.y + 8;
    int sw = std::max(10, rc.w - pad_x * 2 - 4);
    int sh = std::max(10, (rc.h - 38) / 2);
    int th = std::max(2, std::min(sw / 4, std::min(sh / 2, std::max(3, sw / 6))));

    // Horizontal segments: A (0), G (6), D (3)
    fill_round_rect(ox + th, oy,              sw - 2 * th, th, 2, seg_col(seg.brightness[0]));
    fill_round_rect(ox + th, oy + sh,         sw - 2 * th, th, 2, seg_col(seg.brightness[6]));
    fill_round_rect(ox + th, oy + 2 * sh,     sw - 2 * th, th, 2, seg_col(seg.brightness[3]));
    // Vertical segments: F (5), B (1), E (4), C (2)
    fill_round_rect(ox,           oy + th,      th, sh - th, 2, seg_col(seg.brightness[5]));
    fill_round_rect(ox + sw - th, oy + th,      th, sh - th, 2, seg_col(seg.brightness[1]));
    fill_round_rect(ox,           oy + sh + th, th, sh - th, 2, seg_col(seg.brightness[4]));
    fill_round_rect(ox + sw - th, oy + sh + th, th, sh - th, 2, seg_col(seg.brightness[2]));
    // Decimal point DP (7)
    if (seg.spec.segments[7].kind != atmegavm::PinRef::Kind::NC &&
        seg.spec.segments[7].kind != atmegavm::PinRef::Kind::VCC &&
        seg.spec.segments[7].kind != atmegavm::PinRef::Kind::GND) {
        fill_circle(ox + sw + 2, oy + 2 * sh + th / 2, 2, seg_col(seg.brightness[7]));
    }

    // Footer: label + CA/CC badge
    std::string cap = seg.spec.label;
    int tw = static_cast<int>(cap.size()) * 6;
    draw_text(rc.x + (rc.w - tw) / 2, rc.y + rc.h - 19, cap, kTextPrimary, 1);
    std::string sub = seg.is_shift_v3
        ? std::string("CA 595")
        : (std::string(seg.spec.common_anode ? "CA " : "CC ") + seg.spec.enable_pin.to_string());
    if (static_cast<int>(sub.size()) * 6 > rc.w - 4) {
        sub = seg.spec.common_anode ? "CA" : "CC";
    }
    int sw2 = static_cast<int>(sub.size()) * 6;
    draw_text(rc.x + (rc.w - sw2) / 2, rc.y + rc.h - 10, sub, kTextMuted, 1);
}

void SpicboardUi::draw_analog_widget(size_t idx) {
    const AnalogRuntime &an = analogs_[idx];
    const Rect &rc = an.track_rc;
    char hdr[64];
    uint32_t accent = kAccentBlue;

    if (an.kind == AnalogRuntime::Kind::BmeTemp) {
        const float v = an.bme ? an.bme->temperature_c() : 0.0f;
        snprintf(hdr, sizeof(hdr), "%s: %.1fC", an.spec.label.c_str(), static_cast<double>(v));
        accent = 0xF97316u;
    } else if (an.kind == AnalogRuntime::Kind::BmeHum) {
        const float v = an.bme ? an.bme->humidity_pct() : 0.0f;
        snprintf(hdr, sizeof(hdr), "%s: %d%%", an.spec.label.c_str(), static_cast<int>(std::lround(v)));
        accent = 0x06B6D4u;
    } else if (an.kind == AnalogRuntime::Kind::BhLux) {
        const float v = an.bh ? an.bh->lux() : 0.0f;
        snprintf(hdr, sizeof(hdr), "%s: %dlx", an.spec.label.c_str(), static_cast<int>(std::lround(v)));
        accent = 0xEAB308u;
    } else {
        int mv = (an.value_pct * 5000) / 100;
        int adc10 = (an.value_pct * 1023) / 100;
        if (rc.w < 155) {
            snprintf(hdr, sizeof(hdr), "%s: %4dmV", an.spec.label.c_str(), mv);
        } else {
            snprintf(hdr, sizeof(hdr), "%s %s: %4dmV (%d)",
                     an.spec.label.c_str(), an.spec.pin.to_string().c_str(), mv, adc10);
        }
    }
    draw_text(rc.x, rc.y - 13, hdr, kTextPrimary, 1);

    fill_round_rect(rc.x, rc.y + 4, rc.w, 8, 4, 0x0B1510u);
    int fill_w = (rc.w * an.value_pct) / 100;
    fill_round_rect(rc.x, rc.y + 4, fill_w, 8, 4, accent);

    int knob_x = rc.x + fill_w;
    fill_circle(knob_x, rc.y + 8, 7, 0xE2E8F0u);
    fill_circle(knob_x, rc.y + 8, 3, accent);
}

void SpicboardUi::draw_board_button_widget(size_t idx) {
    const ButtonRuntime &btn = buttons_[idx];
    const Rect &rc = btn.rc;
    bool p = btn.pressed;

    fill_round_rect(rc.x, rc.y, rc.w, rc.h, 7, p ? 0x1D4ED8u : 0x1C2536u);
    stroke_rect(rc.x, rc.y, rc.w, rc.h, p ? 0x93C5FDu : 0x475569u);

    if (btn.spec.toggle) {
        // Sliding toggle switch indicator
        int sx = rc.x + 8, sy = rc.y + rc.h / 2 - 7;
        fill_round_rect(sx, sy, 24, 14, 7, p ? kAccentGreen : 0x334155u);
        fill_circle(p ? sx + 17 : sx + 7, sy + 7, 5, 0xF8FAFCu);
    } else {
        // Round tactile button cap
        fill_circle(rc.x + 18, rc.y + rc.h / 2, 9, p ? 0xEF4444u : 0x475569u);
    }

    int tx = rc.x + 36;
    draw_text(tx, rc.y + 8, btn.spec.label, 0xFFFFFFu, 1);

    const char *pull_tag = (btn.spec.pull == atmegavm::PullMode::Up)   ? "PU"
                         : (btn.spec.pull == atmegavm::PullMode::Down) ? "PD" : "IN";
    std::string sub = btn.spec.pin.to_string() + " " + pull_tag;
    draw_text(tx, rc.y + 20, sub, kTextMuted, 1);

    if (btn.spec.hotkey != 0) {
        char hk[16];
        snprintf(hk, sizeof(hk), "[%c] %s", btn.spec.hotkey, btn.spec.toggle ? "SW" : "BTN");
        draw_text(tx, rc.y + 32, hk, p ? 0xBFDBFEu : 0x64748Bu, 1);
    }
}

void SpicboardUi::draw_live_gpio_panel() {
    fill_round_rect(16, 404, 654, 140, 10, kPanelColor);
    stroke_rect(16, 404, 654, 140, kBorderColor);
    draw_text(28, 414, "LIVE GPIO AUTO-PANEL (DDR/PORT/PIN)  -  CLICK INPUTS TO DRIVE", kTextPrimary, 1);
    draw_text(448, 414, "OUT:LED  PU:GND-BTN  IN:H/L", kTextMuted, 1);

    bool is_328 = mcu_->is_328pb();
    portx *ports[4]{};
    const char *port_names[4]{};
    char port_letters[4]{};
    if (is_328) {
        ports[0] = mcu_->port_b(); ports[1] = mcu_->port_c();
        ports[2] = mcu_->port_d(); ports[3] = mcu_->port_e();
        port_names[0] = "PORTB"; port_names[1] = "PORTC"; port_names[2] = "PORTD"; port_names[3] = "PORTE";
        port_letters[0] = 'B'; port_letters[1] = 'C'; port_letters[2] = 'D'; port_letters[3] = 'E';
    } else {
        ports[0] = mcu_->port_a(); ports[1] = mcu_->port_b();
        ports[2] = mcu_->port_c(); ports[3] = mcu_->port_d();
        port_names[0] = "PORTA"; port_names[1] = "PORTB"; port_names[2] = "PORTC"; port_names[3] = "PORTD";
        port_letters[0] = 'A'; port_letters[1] = 'B'; port_letters[2] = 'C'; port_letters[3] = 'D';
    }
    bool adc_en = mcu_->adc() ? mcu_->adc()->is_enabled() : false;

    for (int p = 0; p < 4; ++p) {
        int ap = is_328 ? (p + 1) : p;
        draw_text(26, 441 + p * 26, port_names[p], kTextMuted, 1);
        uint8_t ddr  = ports[p] ? ports[p]->ddr_value()  : 0;
        uint8_t port = ports[p] ? ports[p]->port_value() : 0;
        uint8_t pin  = ports[p] ? ports[p]->pin_value()  : 0;

        for (int b = 0; b < 8; ++b) {
            const Rect &rc = rc_gpio_cell_[p][b];
            bool is_out = ((ddr >> b) & 1u) != 0u;
            bool is_pu  = !is_out && (((port >> b) & 1u) != 0u);
            bool hi     = ((pin >> b) & 1u) != 0u;
            bool hov    = rc.contains(hover_x_, hover_y_);

            uint32_t bg = 0x111722u;
            uint32_t bd = kBorderColor;
            uint32_t fg = kTextMuted;
            const char *tag = "IN";

            if (is_out) {
                tag = "OUT";
                bg = hi ? 0x14532Du : 0x161F2Cu;
                bd = hi ? kAccentGreen : 0x334155u;
                fg = hi ? 0xBBF7D0u : 0x64748Bu;
            } else if (is_pu) {
                tag = "PU";
                bg = hi ? 0x172554u : 0x7F1D1Du;
                bd = hov ? 0x93C5FDu : (hi ? 0x3B82F6u : 0xEF4444u);
                fg = hi ? 0xBFDBFEu : 0xFECACAu;
            } else {
                bool is_adc_pin = is_328 ? (ap == 2 && b <= 5) : (ap == 0);
                tag = (is_adc_pin && adc_en) ? "ADC" : "IN";
                if (gpio_inject_[ap][b] == GpioInject::ForceHigh) {
                    bg = 0x78350Fu; bd = kAccentAmber; fg = 0xFEF3C7u;
                } else if (gpio_inject_[ap][b] == GpioInject::ForceLow) {
                    bg = 0x3F1D2Bu; bd = 0xF43F5Eu; fg = 0xFECDD3u;
                } else {
                    bg = hi ? 0x1E293Bu : 0x101622u;
                    bd = hov ? 0x94A3B8u : (hi ? 0x64748Bu : 0x263144u);
                    fg = hi ? 0xE2E8F0u : 0x64748Bu;
                }
            }

            fill_round_rect(rc.x, rc.y, rc.w, rc.h, 4, bg);
            stroke_rect(rc.x, rc.y, rc.w, rc.h, bd);

            char lbl[16];
            snprintf(lbl, sizeof(lbl), "%c%d %s", port_letters[p], b, tag);
            draw_text(rc.x + 4, rc.y + 7, lbl, fg, 1);

            // Live logic level dot on right edge of cell
            fill_circle(rc.x + rc.w - 7, rc.y + rc.h / 2, 3,
                        hi ? (is_out ? kAccentGreen : 0x38BDF8u) : 0x334155u);
        }
    }
}

void SpicboardUi::render() {
    clear(kBgColor);

    // --- Top Control Bar (Row 1) ---
    draw_button(rc_btn_run_,   running_ ? "PAUSE" : "RUN", running_, true);
    draw_button(rc_btn_step_,  "STEP",  false);
    draw_button(rc_btn_reset_, "RESET", false);
    draw_button(rc_btn_jit_,   use_jit_ ? "JIT: ON" : "JIT: OFF", use_jit_);
    const char *clk_lbl = turbo_mode_ ? "CLK: MAX" : (mcu_->is_328pb() ? "CLK: 16 MHz" : "CLK: 1 MHz");
    draw_button(rc_btn_speed_, clk_lbl, turbo_mode_);

    std::string board_lbl = "BOARD: " + board_cfg_.name + " >";
    if (board_lbl.size() > 32) board_lbl = board_lbl.substr(0, 31) + ">";
    draw_button(rc_btn_board_, board_lbl.c_str(), active_preset_ != 0);
    draw_button(rc_btn_load_board_, "LOAD .BOARD...", active_preset_ < 0);
    draw_button(rc_btn_load_bin_,   "LOAD .ELF/.BIN...", false);

    // --- Row 2: Built-in Demo Selector + Quick Toggles ---
    draw_button(rc_btn_demo_[0], "DEMO 1: SPiCboard",  active_demo_ == 0);
    draw_button(rc_btn_demo_[1], "DEMO 2: Breadboard XL", active_demo_ == 1);
    draw_button(rc_btn_demo_[2], "DEMO 3: Hallo VM",   active_demo_ == 2);
    draw_button(rc_btn_demo_[3], "DEMO 4: JIT Bench",  active_demo_ == 3);
    draw_button(rc_btn_noise_, mcu_->adc_noise_lsb() > 0u ? "NOISE: ON" : "NOISE: OFF", mcu_->adc_noise_lsb() > 0u);
    draw_button(rc_btn_vcd_, mcu_->is_vcd_recording() ? "VCD: REC" : "VCD: OFF", mcu_->is_vcd_recording(), mcu_->is_vcd_recording());
    draw_button(rc_btn_settings_, "SETTINGS", settings_open_ || mcp_status_.listening);
    if (mcp_status_.listening) {
        fill_circle(rc_btn_settings_.x + 10, rc_btn_settings_.y + rc_btn_settings_.h / 2, 3, kAccentGreen);
    }
    std::string act = "Active: " + loaded_label_;
    if (!loaded_file_path_.empty() && auto_reload_) act += " [W]";
    if (act.size() > 26) act = act.substr(0, 23) + "...";
    draw_text(946, 52, act, kTextMuted, 1);

    // --- Left Top: Dynamic Virtual Board PCB ---
    uint32_t pcb_bg = (board_cfg_.skin == "ampel") ? 0x1B222Cu
                    : (board_cfg_.skin == "coffee") ? 0x261B16u
                    : (board_cfg_.skin == "arduino") ? 0x0B3B49u
                    : kPcbColor;
    uint32_t pcb_bd = (board_cfg_.skin == "ampel") ? 0x475569u
                    : (board_cfg_.skin == "coffee") ? 0x6B442Au
                    : (board_cfg_.skin == "arduino") ? 0x0E7490u
                    : kPcbBorder;
    fill_round_rect(16, 78, 654, 318, 10, pcb_bg);
    stroke_rect(16, 78, 654, 318, pcb_bd);
    draw_text(28, 88, "ATMEGAVM // " + board_cfg_.name, 0x9BE5BEu, 2);
    if (!board_cfg_.description.empty()) {
        std::string desc = board_cfg_.description;
        if (desc.size() > 102) desc = desc.substr(0, 99) + "...";
        draw_text(28, 108, desc, 0x89C4A7u, 1);
    }

    if (leds_.empty() && seg7s_.empty() && buttons_.empty() && analogs_.empty() &&
        lcds_.empty() && !board_cfg_.has_oled && i2c_addrs_.empty()) {
        // Bare ATmega32 DIP-40 diagram for GPIO Auto preset
        fill_round_rect(160, 148, 360, 198, 8, 0x111722u);
        stroke_rect(160, 148, 360, 198, 0x475569u);
        draw_text(232, 174, mcu_->is_328pb() ? "ATMEGA328PB (GPIO)" : "ATMEGA32 (32 GPIO)", 0xE2E8F0u, 2);
        draw_text(206, 212, "Bare-chip mode: no fixed external board.", kTextMuted, 1);
        draw_text(184, 234, "Load any .elf/.hex/.bin and watch pins live", 0x93C5FDu, 1);
        draw_text(184, 250, "in the GPIO Auto-Panel below, or click", 0x93C5FDu, 1);
        draw_text(196, 266, "[BOARD: ...] / [LOAD .BOARD...] above.", 0x93C5FDu, 1);
        draw_text(220, 304, mcu_->is_328pb() ? "PB0..PB7 | PC0..PC7 | PD0..PD7 | PE0..PE3"
                                             : "PA0..PA7 | PB0..PB7 | PC0..PC7 | PD0..PD7", 0x64748Bu, 1);
    } else {
        // Optional skin housings behind LEDs
        if (board_cfg_.skin == "ampel" && leds_.size() >= 7u) {
            fill_round_rect(leds_[0].cx - 26, leds_[0].cy - 22, (leds_[2].cx - leds_[0].cx) + 52, 66, 10, 0x0B0F17u);
            stroke_rect(leds_[0].cx - 26, leds_[0].cy - 22, (leds_[2].cx - leds_[0].cx) + 52, 66, 0x64748Bu);
            fill_round_rect(leds_[4].cx - 26, leds_[4].cy - 22, (leds_[6].cx - leds_[4].cx) + 52, 66, 10, 0x0B0F17u);
            stroke_rect(leds_[4].cx - 26, leds_[4].cy - 22, (leds_[6].cx - leds_[4].cx) + 52, 66, 0x64748Bu);
        }
        // Render LEDs (with smooth PWM duty-cycle brightness)
        for (const auto &led : leds_) {
            draw_glow_circle(led.cx, led.cy, led.radius, led.radius + 10,
                             led.spec.r, led.spec.g, led.spec.b, led.brightness);
            int lw = static_cast<int>(led.spec.label.size()) * 6;
            draw_text(led.cx - lw / 2, led.cy + led.radius + 4, led.spec.label, 0xD1E9DCu, 1);
            std::string ptag = led.spec.pin.to_string() + (led.spec.active_low ? "-" : "+");
            int pw = static_cast<int>(ptag.size()) * 6;
            draw_text(led.cx - pw / 2, led.cy + led.radius + 13, ptag, 0x7AB596u, 1);
        }
        // Render Analog sliders
        for (size_t i = 0; i < analogs_.size(); ++i) {
            draw_analog_widget(i);
        }
        // Render 7-Segment displays
        for (const auto &seg : seg7s_) {
            draw_seg7_widget(seg);
        }
        // Render I2C character LCDs & I2C bus strip
        for (const auto &lcd : lcds_) {
            draw_lcd_widget(lcd);
        }
        draw_i2c_strip();
        // Render SSD1306 128x64 OLED (if board has OLED)
        if (board_cfg_.has_oled) {
            draw_oled_widget();
        }
        // Render Buttons & Switches
        for (size_t i = 0; i < buttons_.size(); ++i) {
            draw_board_button_widget(i);
        }
    }

    // --- Left Middle: Always-Live 32-Pin GPIO Auto-Panel ---
    draw_live_gpio_panel();

    // --- Left Bottom: USART Console ---
    fill_round_rect(16, 554, 654, 132, 10, kPanelColor);
    stroke_rect(16, 554, 654, 132, kBorderColor);
    draw_text(28, 566, mcu_->is_328pb() ? "USART0 CONSOLE (UDR0 0xC6)" : "USART CONSOLE (UDR 0x0C)", kTextPrimary, 1);
    draw_button(rc_btn_clear_, "CLEAR", false);

    fill_round_rect(26, 586, 634, 90, 6, kTermBg);
    stroke_rect(26, 586, 634, 90, kBorderColor);

    std::vector<std::string> lines;
    std::string cur;
    for (char c : usart_log_) {
        if (c == '\n') {
            lines.push_back(cur);
            cur.clear();
        } else {
            cur.push_back(c);
            if (cur.size() >= 100u) {
                lines.push_back(cur);
                cur.clear();
            }
        }
    }
    if (!cur.empty()) lines.push_back(cur);
    constexpr int kMaxLines = 7;
    int start_line = (static_cast<int>(lines.size()) > kMaxLines)
                         ? (static_cast<int>(lines.size()) - kMaxLines) : 0;
    for (int i = start_line; i < static_cast<int>(lines.size()); ++i) {
        draw_text(34, 594 + (i - start_line) * 11, lines[i], 0x86EFACu, 1);
    }

    // --- Right Top: CPU / SREG / R0..R31 / Ports / JIT Telemetry ---
    fill_round_rect(684, 78, 420, 466, 10, kPanelColor);
    stroke_rect(684, 78, 420, 466, kBorderColor);
    draw_text(698, 90, "CPU & TELEMETRY", kTextPrimary, 1);

    char line[128];
    const uint16_t pc = mcu_->cpu()->get_pc();
    const uint16_t sp = mcu_->cpu()->get_sp();
    const uint8_t sreg = mcu_->cpu()->get_sreg();
    double eff_mhz = measured_mips_ * 1.57;

    if (eff_mhz >= 1000.0) {
        snprintf(line, sizeof(line), "MODE: %-11s SPEED: %7.2f MIPS (~%.2f GHz)",
                 use_jit_ ? "x86-64 JIT" : "Interpreter", measured_mips_, eff_mhz / 1000.0);
    } else {
        snprintf(line, sizeof(line), "MODE: %-11s SPEED: %7.2f MIPS (~%.0f MHz)",
                 use_jit_ ? "x86-64 JIT" : "Interpreter", measured_mips_, eff_mhz);
    }
    draw_text(698, 108, line, use_jit_ ? kAccentGreen : kAccentAmber, 1);

    snprintf(line, sizeof(line), "PC: 0x%04X (byte 0x%04X)   SP: 0x%04X   [%s%s]",
             pc, static_cast<unsigned>(pc) << 1u, sp,
             mcu_->is_328pb() ? "328PB" : "m32",
             mcu_->is_sleeping() ? " SLP" : "");
    draw_text(698, 124, line, kTextPrimary, 1);

    // SREG flags pill bar
    draw_text(698, 144, "SREG:", kTextMuted, 1);
    const char *flag_names = "ITHSVNZC";
    for (int bit = 7; bit >= 0; --bit) {
        int idx = 7 - bit;
        bool set = ((sreg >> bit) & 1u) != 0u;
        int fx = 736 + idx * 42;
        fill_round_rect(fx, 140, 36, 17, 3, set ? 0x1E40AFu : 0x0F172Au);
        stroke_rect(fx, 140, 36, 17, set ? 0x60A5FAu : kBorderColor);
        char fn[2] = {flag_names[idx], '\0'};
        draw_text(fx + 15, 145, fn, set ? 0xFFFFFFu : 0x475569u, 1);
    }

    // 32 GP Registers (4 rows x 8 columns)
    draw_text(698, 170, "REGISTERS R0..R31", kTextMuted, 1);
    for (int r = 0; r < 32; ++r) {
        int col = r % 8;
        int row = r / 8;
        uint8_t val = mcu_->cpu()->get_reg(static_cast<uint8_t>(r));
        snprintf(line, sizeof(line), "%02X", val);
        int rx = 698 + col * 49;
        int ry = 186 + row * 28;
        char rn[6];
        snprintf(rn, sizeof(rn), "r%d", r);
        draw_text(rx, ry, rn, 0x64748Bu, 1);
        draw_text(rx, ry + 11, line, (val != 0) ? 0xE2E8F0u : 0x475569u, 1);
    }

    // Live DDR / PORT / PIN register table
    draw_text(698, 308, "GPIO REGISTERS (DDR / PORT / PIN)", kTextMuted, 1);
    bool is_328_reg = mcu_->is_328pb();
    portx *rports[4]{};
    char rletters[4]{};
    if (is_328_reg) {
        rports[0] = mcu_->port_b(); rports[1] = mcu_->port_c();
        rports[2] = mcu_->port_d(); rports[3] = mcu_->port_e();
        rletters[0] = 'B'; rletters[1] = 'C'; rletters[2] = 'D'; rletters[3] = 'E';
    } else {
        rports[0] = mcu_->port_a(); rports[1] = mcu_->port_b();
        rports[2] = mcu_->port_c(); rports[3] = mcu_->port_d();
        rletters[0] = 'A'; rletters[1] = 'B'; rletters[2] = 'C'; rletters[3] = 'D';
    }
    for (int p = 0; p < 4; ++p) {
        uint8_t ddr  = rports[p] ? rports[p]->ddr_value()  : 0;
        uint8_t port = rports[p] ? rports[p]->port_value() : 0;
        uint8_t pin  = rports[p] ? rports[p]->pin_value()  : 0;
        snprintf(line, sizeof(line), "PORT%c: DDR=%02X  PORT=%02X  PIN=%02X",
                 rletters[p], ddr, port, pin);
        draw_text(698, 324 + p * 16, line, kTextPrimary, 1);
    }

    snprintf(line, sizeof(line), "STEPS: %llu   IRQs: %llu",
             static_cast<unsigned long long>(total_steps_),
             static_cast<unsigned long long>(mcu_->irq_count()));
    draw_text(698, 398, line, kTextPrimary, 1);

    if (mcu_->jit()) {
        const JitStats &st = mcu_->jit()->stats();
        draw_text(698, 422, "X86-64 JIT COMPILER STATS", kTextMuted, 1);
        snprintf(line, sizeof(line), "Blocks: %llu   Code: %llu B   Chained: %llu",
                 static_cast<unsigned long long>(st.compiled_blocks),
                 static_cast<unsigned long long>(st.code_bytes_used),
                 static_cast<unsigned long long>(st.patched_jumps));
        draw_text(698, 438, line, kTextPrimary, 1);
        snprintf(line, sizeof(line), "Native: %llu   C-Fallback: %llu   DFE: %llu",
                 static_cast<unsigned long long>(st.native_insns_compiled),
                 static_cast<unsigned long long>(st.fallback_insns_compiled),
                 static_cast<unsigned long long>(st.dead_flags_elided));
        draw_text(698, 454, line, kTextPrimary, 1);
        snprintf(line, sizeof(line), "Fused BRcc: %llu   RegCache: %llu   Loops: %llu",
                 static_cast<unsigned long long>(st.fused_branches),
                 static_cast<unsigned long long>(st.cached_regs_allocated),
                 static_cast<unsigned long long>(st.self_loops_optimized));
        draw_text(698, 470, line, kAccentGreen, 1);
    }

    if (!i2c_addrs_.empty()) {
        snprintf(line, sizeof(line), "BOARD: %zu LEDs | %zu LCD | %zu I2C | %zu Sliders",
                 leds_.size(), lcds_.size(), i2c_addrs_.size(), analogs_.size());
    } else {
        snprintf(line, sizeof(line), "BOARD: %zu LEDs | %zu 7-Seg | %zu Btns | %zu ADC",
                 leds_.size(), seg7s_.size(), buttons_.size(), analogs_.size());
    }
    draw_text(698, 504, line, 0x93C5FDu, 1);
    draw_text(698, 520, "Tip: loads .elf (auto-MCU), .hex, .bin + .board", kTextMuted, 1);

    // --- Right Bottom: Shortcuts & Legend ---
    fill_round_rect(684, 554, 420, 132, 10, kPanelColor);
    stroke_rect(684, 554, 420, 132, kBorderColor);
    draw_text(698, 566, "CONTROLS & LEGEND", kTextPrimary, 1);
    draw_text(698, 586, "[Space] Run / Pause       [S] Single-Step", kTextMuted, 1);
    draw_text(698, 602, "[R] Reset MCU             [J] Toggle x86-64 JIT", kTextMuted, 1);
    draw_text(698, 618,
              mcu_->is_328pb() ? "[T] 16 MHz / MAX Speed    [B] Cycle Board Preset"
                               : "[T] 1 MHz / MAX Speed     [B] Cycle Board Preset",
              kTextMuted, 1);
    draw_text(698, 634,
              board_cfg_.has_oled ? "[1..4] Buttons / Switches [O] Rotate OLED 180"
                                  : "[1..4] Trigger Board Buttons / Toggle Switches",
              kTextMuted, 1);
    draw_text(698, 654, "LED '-'=Active-Low  '+'=Active-High  [,] Settings", 0x7AB596u, 1);
    draw_text(698, 668, "PU=Ext Pull-Up  PD=Ext Pull-Down  SW=Toggle", 0x7AB596u, 1);

    if (settings_open_) {
        draw_settings_panel();
    }
}

namespace {
bool parse_port_str(const std::string &s, uint16_t &out) {
    if (s.empty() || s.size() > 5u) return false;
    int v = 0;
    for (char c : s) {
        if (c < '0' || c > '9') return false;
        v = v * 10 + (c - '0');
    }
    if (v < 1 || v > 65535) return false;
    out = static_cast<uint16_t>(v);
    return true;
}
} // namespace

bool SpicboardUi::handle_settings_event(const UiEvent &ev) {
    const Rect panel{240, 76, 640, 548};
    const Rect btn_x{844, 88, 24, 24};
    const Rect mcp_toggle{420, 148, 108, 24};
    const Rect mcp_dec{420, 182, 24, 24};
    const Rect mcp_field{448, 182, 88, 24};
    const Rect mcp_inc{540, 182, 24, 24};
    const Rect mcp_apply{574, 182, 76, 24};
    const Rect ard_toggle{420, 302, 108, 24};
    const Rect ard_dec{420, 336, 24, 24};
    const Rect ard_field{448, 336, 88, 24};
    const Rect ard_inc{540, 336, 24, 24};
    const Rect ard_apply{574, 336, 76, 24};
    const Rect emu_btn[8] = {
        {272, 434, 278, 26}, {570, 434, 278, 26},
        {272, 468, 278, 26}, {570, 468, 278, 26},
        {272, 502, 278, 26}, {570, 502, 278, 26},
        {272, 536, 278, 26}, {570, 536, 278, 26},
    };
    const Rect btn_save{260, 580, 140, 28};
    const Rect btn_close{740, 580, 120, 28};

    auto apply_mcp = [&](bool enable) {
        uint16_t p = mcp_status_.port;
        if (!parse_port_str(mcp_port_edit_, p)) {
            settings_msg_ = "Invalid MCP port (1..65535)";
            settings_msg_err_ = true;
            return;
        }
        settings_msg_.clear();
        if (on_apply_mcp_) {
            on_apply_mcp_(enable, p);
        } else {
            mcp_status_.enabled = enable;
            mcp_status_.port = p;
        }
    };
    auto apply_ard = [&](bool enable) {
        if (arduino_status_.external_transport) return;
        uint16_t p = arduino_status_.port;
        if (!parse_port_str(arduino_port_edit_, p)) {
            settings_msg_ = "Invalid Arduino port (1..65535)";
            settings_msg_err_ = true;
            return;
        }
        settings_msg_.clear();
        if (on_apply_arduino_tcp_) {
            on_apply_arduino_tcp_(enable, p);
        } else {
            arduino_status_.enabled = enable;
            arduino_status_.port = p;
        }
    };

    if (ev.type == UiEvent::Type::KeyDown) {
        if (ev.key == UiEvent::kKeyEscape) {
            set_settings_open(false);
            return true;
        }
        if (focused_field_ == 1 || focused_field_ == 2) {
            std::string &buf = (focused_field_ == 1) ? mcp_port_edit_ : arduino_port_edit_;
            if (ev.key >= '0' && ev.key <= '9') {
                if (buf.size() < 5u) buf.push_back(static_cast<char>(ev.key));
            } else if (ev.key == UiEvent::kKeyBackspace) {
                if (!buf.empty()) buf.pop_back();
            } else if (ev.key == UiEvent::kKeyEnter) {
                if (focused_field_ == 1) apply_mcp(mcp_status_.enabled);
                else apply_ard(arduino_status_.enabled);
                focused_field_ = 0;
            }
            return true;
        }
        if (ev.key == ',') {
            set_settings_open(false);
            return true;
        }
        return true;
    }
    if (ev.type != UiEvent::Type::MouseDown) return true;

    if (!panel.contains(ev.x, ev.y) || btn_x.contains(ev.x, ev.y) || btn_close.contains(ev.x, ev.y)) {
        set_settings_open(false);
        return true;
    }
    focused_field_ = 0;
    if (mcp_field.contains(ev.x, ev.y)) { focused_field_ = 1; return true; }
    if (ard_field.contains(ev.x, ev.y) && !arduino_status_.external_transport) { focused_field_ = 2; return true; }
    if (mcp_toggle.contains(ev.x, ev.y)) { apply_mcp(!mcp_status_.enabled); return true; }
    if (mcp_dec.contains(ev.x, ev.y)) {
        uint16_t p = mcp_status_.port; (void) parse_port_str(mcp_port_edit_, p);
        if (p > 1u) --p;
        mcp_port_edit_ = std::to_string(p);
        if (mcp_status_.enabled) apply_mcp(true); else mcp_status_.port = p;
        return true;
    }
    if (mcp_inc.contains(ev.x, ev.y)) {
        uint16_t p = mcp_status_.port; (void) parse_port_str(mcp_port_edit_, p);
        if (p < 65535u) ++p;
        mcp_port_edit_ = std::to_string(p);
        if (mcp_status_.enabled) apply_mcp(true); else mcp_status_.port = p;
        return true;
    }
    if (mcp_apply.contains(ev.x, ev.y)) { apply_mcp(mcp_status_.enabled); return true; }

    if (!arduino_status_.external_transport) {
        if (ard_toggle.contains(ev.x, ev.y)) { apply_ard(!arduino_status_.enabled); return true; }
        if (ard_dec.contains(ev.x, ev.y)) {
            uint16_t p = arduino_status_.port; (void) parse_port_str(arduino_port_edit_, p);
            if (p > 1u) --p;
            arduino_port_edit_ = std::to_string(p);
            if (arduino_status_.enabled) apply_ard(true); else arduino_status_.port = p;
            return true;
        }
        if (ard_inc.contains(ev.x, ev.y)) {
            uint16_t p = arduino_status_.port; (void) parse_port_str(arduino_port_edit_, p);
            if (p < 65535u) ++p;
            arduino_port_edit_ = std::to_string(p);
            if (arduino_status_.enabled) apply_ard(true); else arduino_status_.port = p;
            return true;
        }
        if (ard_apply.contains(ev.x, ev.y)) { apply_ard(arduino_status_.enabled); return true; }
    }

    if (emu_btn[0].contains(ev.x, ev.y) && mcu_) {
        set_mcu_model(mcu_->is_328pb() ? McuModel::ATmega32 : McuModel::ATmega328PB);
    } else if (emu_btn[1].contains(ev.x, ev.y)) {
        set_use_jit(!use_jit_);
    } else if (emu_btn[2].contains(ev.x, ev.y)) {
        set_turbo(!turbo_mode_);
    } else if (emu_btn[3].contains(ev.x, ev.y) && mcu_) {
        uint8_t cur = mcu_->adc_noise_lsb();
        uint8_t nxt = (cur == 0u) ? 1u : (cur == 1u) ? 2u : (cur == 2u) ? 4u : (cur == 4u) ? 8u : 0u;
        set_adc_noise(nxt);
    } else if (emu_btn[4].contains(ev.x, ev.y)) {
        set_auto_reload(!auto_reload_);
    } else if (emu_btn[5].contains(ev.x, ev.y)) {
        set_i2c_trace(!i2c_trace_);
    } else if (emu_btn[6].contains(ev.x, ev.y)) {
        set_oled_rotate_180(!oled_rotate_180_);
    } else if (emu_btn[7].contains(ev.x, ev.y)) {
        cycle_board_preset();
    } else if (btn_save.contains(ev.x, ev.y)) {
        std::string msg;
        if (on_save_settings_) {
            settings_msg_err_ = !on_save_settings_(msg);
            settings_msg_ = msg;
        } else {
            settings_msg_ = "Save handler unavailable";
            settings_msg_err_ = true;
        }
    }
    return true;
}

void SpicboardUi::draw_settings_panel() {
    for (uint32_t &px : fb_) {
        px = (px >> 2u) & 0x003F3F3Fu;
    }
    const Rect panel{240, 76, 640, 548};
    fill_round_rect(panel.x, panel.y, panel.w, panel.h, 10, 0x111827u);
    stroke_rect(panel.x, panel.y, panel.w, panel.h, 0x475569u);

    draw_text(260, 88, "SETTINGS & LOCAL SERVICES", 0xE2E8F0u, 2);
    draw_text(260, 109, "Network endpoints bind strictly to 127.0.0.1 (loopback only)", 0x94A3B8u, 1);
    draw_button({844, 88, 24, 24}, "X", false);

    // Section 1: MCP Server
    fill_round_rect(260, 128, 600, 134, 7, 0x0B1220u);
    stroke_rect(260, 128, 600, 134, mcp_status_.listening ? 0x22C55Eu : 0x2A3446u);
    draw_text(274, 135, "MCP SERVER (AI AGENT BRIDGE)", 0x93C5FDu, 1);
    draw_text(274, 156, "Server Status", kTextPrimary, 1);
    draw_button({420, 148, 108, 24}, mcp_status_.enabled ? "MCP: ON" : "MCP: OFF", mcp_status_.enabled, mcp_status_.listening);
    fill_round_rect(538, 150, 132, 20, 4, 0x102234u);
    stroke_rect(538, 150, 132, 20, 0x1E3A5Fu);
    draw_text(548, 157, "BIND: 127.0.0.1", 0x38BDF8u, 1);

    draw_text(274, 190, "TCP Port (1..65535)", kTextPrimary, 1);
    draw_button({420, 182, 24, 24}, "-", false);
    fill_round_rect(448, 182, 88, 24, 4, 0x070B14u);
    stroke_rect(448, 182, 88, 24, (focused_field_ == 1) ? 0x60A5FAu : 0x334155u);
    std::string mp_txt = mcp_port_edit_ + ((focused_field_ == 1) ? "_" : "");
    draw_text(458, 191, mp_txt, 0xF8FAFCu, 1);
    draw_button({540, 182, 24, 24}, "+", false);
    draw_button({574, 182, 76, 24}, "APPLY", false);

    char st_buf[160];
    if (mcp_status_.listening) {
        snprintf(st_buf, sizeof(st_buf), "LISTENING  http://127.0.0.1:%u/mcp  (%llu req)",
                 static_cast<unsigned>(mcp_status_.port),
                 static_cast<unsigned long long>(mcp_status_.requests));
        draw_text(274, 220, st_buf, 0x4ADE80u, 1);
    } else if (!mcp_status_.error.empty()) {
        std::string em = "ERROR: " + mcp_status_.error;
        if (em.size() > 92u) em = em.substr(0, 89u) + "...";
        draw_text(274, 220, em, 0xF87171u, 1);
    } else {
        draw_text(274, 220, "STOPPED  (click MCP: ON or pass --mcp-port 7742)", kTextMuted, 1);
    }
    draw_text(274, 240, "Streamable HTTP JSON-RPC 2.0 (POST /mcp) | Host/Origin protected", 0x64748Bu, 1);

    // Section 2: Arduino STK500v1 Bridge
    fill_round_rect(260, 276, 600, 114, 7, 0x0B1220u);
    stroke_rect(260, 276, 600, 114, arduino_status_.enabled ? 0x06B6D4u : 0x2A3446u);
    draw_text(274, 284, "ARDUINO STK500V1 / SERIAL BRIDGE", 0x67E8F9u, 1);
    draw_text(274, 310, "TCP Bridge (avrdude)", kTextPrimary, 1);
    draw_button({420, 302, 108, 24},
                arduino_status_.external_transport ? "CLI LINK" : (arduino_status_.enabled ? "TCP: ON" : "TCP: OFF"),
                arduino_status_.enabled);
    fill_round_rect(538, 304, 132, 20, 4, 0x102234u);
    stroke_rect(538, 304, 132, 20, 0x1E3A5Fu);
    draw_text(548, 311, arduino_status_.external_transport ? "MODE: EXTERNAL" : "BIND: 127.0.0.1", 0x38BDF8u, 1);

    draw_text(274, 344, "TCP Port (1..65535)", kTextPrimary, 1);
    draw_button({420, 336, 24, 24}, "-", false);
    fill_round_rect(448, 336, 88, 24, 4, 0x070B14u);
    stroke_rect(448, 336, 88, 24, (focused_field_ == 2) ? 0x60A5FAu : 0x334155u);
    std::string ap_txt = arduino_status_.external_transport ? "(CLI)" : (arduino_port_edit_ + ((focused_field_ == 2) ? "_" : ""));
    draw_text(458, 345, ap_txt, arduino_status_.external_transport ? kTextMuted : 0xF8FAFCu, 1);
    draw_button({540, 336, 24, 24}, "+", false);
    draw_button({574, 336, 76, 24}, "APPLY", false);

    if (arduino_status_.enabled && !arduino_status_.endpoint.empty()) {
        std::string ae = (arduino_status_.external_transport ? "ACTIVE  " : "LISTENING  ") + arduino_status_.endpoint;
        if (ae.size() > 92u) ae = ae.substr(0, 89u) + "...";
        draw_text(274, 370, ae, 0x4ADE80u, 1);
    } else if (!arduino_status_.error.empty()) {
        std::string em = "ERROR: " + arduino_status_.error;
        if (em.size() > 92u) em = em.substr(0, 89u) + "...";
        draw_text(274, 370, em, 0xF87171u, 1);
    } else {
        draw_text(274, 370, "STOPPED  (avrdude -c arduino -p atmega328p -P net:127.0.0.1:4000)", kTextMuted, 1);
    }

    // Section 3: Emulation & Board
    fill_round_rect(260, 404, 600, 166, 7, 0x0B1220u);
    stroke_rect(260, 404, 600, 166, 0x2A3446u);
    draw_text(274, 413, "EMULATION & BOARD", 0x9BE5BEu, 1);
    const bool is_328 = mcu_ && mcu_->is_328pb();
    const uint8_t noise = mcu_ ? mcu_->adc_noise_lsb() : 0u;
    char nbuf[32];
    snprintf(nbuf, sizeof(nbuf), "ADC NOISE: +/-%u LSB", static_cast<unsigned>(noise));
    std::string bname = "BOARD: " + board_cfg_.name;
    if (bname.size() > 40u) bname = bname.substr(0, 37u) + "...";

    draw_button({272, 434, 278, 26}, is_328 ? "MCU: ATmega328PB (16 MHz)" : "MCU: ATmega32 (1 MHz)", is_328);
    draw_button({570, 434, 278, 26}, use_jit_ ? "X86-64 JIT: ON" : "X86-64 JIT: OFF", use_jit_);
    draw_button({272, 468, 278, 26}, turbo_mode_ ? "CLOCK: MAX (TURBO)" : "CLOCK: REAL-TIME", turbo_mode_);
    draw_button({570, 468, 278, 26}, nbuf, noise > 0u);
    draw_button({272, 502, 278, 26}, auto_reload_ ? "AUTO-RELOAD FIRMWARE: ON" : "AUTO-RELOAD FIRMWARE: OFF", auto_reload_);
    draw_button({570, 502, 278, 26}, i2c_trace_ ? "I2C BUS TRACE: ON" : "I2C BUS TRACE: OFF", i2c_trace_);
    draw_button({272, 536, 278, 26}, oled_rotate_180_ ? "OLED ROTATE: 180 DEG" : "OLED ROTATE: 0 DEG", oled_rotate_180_);
    draw_button({570, 536, 278, 26}, bname.c_str(), active_preset_ != 0);

    // Footer
    draw_button({260, 580, 140, 28}, "SAVE DEFAULTS", false);
    if (!settings_msg_.empty()) {
        std::string sm = settings_msg_;
        if (sm.size() > 50u) sm = sm.substr(0, 47u) + "...";
        draw_text(412, 590, sm, settings_msg_err_ ? 0xF87171u : 0x4ADE80u, 1);
    } else {
        draw_text(412, 590, "Click a port field to type; Enter applies.", 0x64748Bu, 1);
    }
    draw_button({740, 580, 120, 28}, "CLOSE (Esc)", true);
}
