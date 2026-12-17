#include "board_seg7.h"

#include <avr/io.h>

/* Active-low segment patterns for PB0..PB6 (bit 0=D, 1=E, 2=G, 3=F, 4=A, 5=B, 6=C) */
static const uint8_t k_hex_glyphs[16] = {
    0x84u, /* 0 */
    0x9Fu, /* 1 */
    0xC8u, /* 2 */
    0x8Au, /* 3 */
    0x93u, /* 4 */
    0xA2u, /* 5 */
    0xA0u, /* 6 */
    0x8Fu, /* 7 */
    0x80u, /* 8 */
    0x82u, /* 9 */
    0x81u, /* A */
    0xB0u, /* b */
    0xE4u, /* C */
    0x98u, /* d */
    0xE0u, /* E */
    0xE1u  /* F */
};

static const uint8_t k_glyph_blank = 0xFFu;
static const uint8_t k_glyph_minus = 0xFBu; /* Only segment G (PB2) active-low */

static uint8_t g_left_pat  = 0xFFu;
static uint8_t g_right_pat = 0xFFu;
static uint8_t g_enabled   = 0u;
static uint8_t g_phase     = 0u;

void board_seg7_init(void) {
    DDRB  |= 0x7Fu;
    PORTB |= 0x7Fu;
    DDRD  |= (uint8_t)((1u << PD0) | (1u << PD1));
    PORTD &= (uint8_t)~((1u << PD0) | (1u << PD1));
    g_enabled = 1u;
}

int8_t board_seg7_set_number(int8_t value) {
    if (value < -9) return -1;
    if (value > 99) return -2;
    g_enabled = 1u;
    if (value < 0) {
        g_left_pat  = k_glyph_minus;
        g_right_pat = k_hex_glyphs[(uint8_t)(-value)];
    } else {
        uint8_t tens = (uint8_t)(value / 10);
        uint8_t ones = (uint8_t)(value % 10);
        g_left_pat  = (tens > 0u) ? k_hex_glyphs[tens] : k_glyph_blank;
        g_right_pat = k_hex_glyphs[ones];
    }
    return 0;
}

void board_seg7_set_hex(uint8_t value) {
    g_enabled   = 1u;
    g_left_pat  = k_hex_glyphs[(value >> 4u) & 0x0Fu];
    g_right_pat = k_hex_glyphs[value & 0x0Fu];
}

void board_seg7_set_raw(uint8_t left_pattern, uint8_t right_pattern) {
    g_enabled   = 1u;
    g_left_pat  = left_pattern;
    g_right_pat = right_pattern;
}

void board_seg7_off(void) {
    g_enabled = 0u;
    PORTD &= (uint8_t)~((1u << PD0) | (1u << PD1));
    PORTB |= 0x7Fu;
}

void board_seg7_poll(void) {
    if (!g_enabled) {
        return;
    }
    g_phase ^= 1u;
    if (g_phase == 0u) {
        PORTD &= (uint8_t)~(1u << PD0);
        PORTB  = g_left_pat;
        PORTD |= (uint8_t)(1u << PD1);
    } else {
        PORTD &= (uint8_t)~(1u << PD1);
        PORTB  = g_right_pat;
        PORTD |= (uint8_t)(1u << PD0);
    }
}
