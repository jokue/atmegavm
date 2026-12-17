#include "board_led.h"

#include <avr/io.h>

typedef struct {
    volatile uint8_t *ddr;
    volatile uint8_t *port;
    uint8_t mask;
} led_pin_t;

static const led_pin_t k_led_pins[8] = {
    { &DDRD, &PORTD, (uint8_t)(1u << PD7) }, /* RED0    */
    { &DDRC, &PORTC, (uint8_t)(1u << PC0) }, /* GREEN0  */
    { &DDRC, &PORTC, (uint8_t)(1u << PC1) }, /* YELLOW0 */
    { &DDRC, &PORTC, (uint8_t)(1u << PC6) }, /* BLUE0   */
    { &DDRC, &PORTC, (uint8_t)(1u << PC7) }, /* RED1    */
    { &DDRA, &PORTA, (uint8_t)(1u << PA7) }, /* GREEN1  */
    { &DDRA, &PORTA, (uint8_t)(1u << PA6) }, /* YELLOW1 */
    { &DDRA, &PORTA, (uint8_t)(1u << PA5) }  /* BLUE1   */
};

void board_led_init(void) {
    /* Active-low LEDs: configure pins as output and drive HIGH (off) */
    for (uint8_t i = 0; i < 8; ++i) {
        *(k_led_pins[i].ddr)  |= k_led_pins[i].mask;
        *(k_led_pins[i].port) |= k_led_pins[i].mask;
    }
}

int8_t board_led_on(board_led_t led) {
    if ((uint8_t)led >= 8u) return -1;
    *(k_led_pins[led].ddr)  |= k_led_pins[led].mask;
    *(k_led_pins[led].port) &= (uint8_t)~k_led_pins[led].mask;
    return 0;
}

int8_t board_led_off(board_led_t led) {
    if ((uint8_t)led >= 8u) return -1;
    *(k_led_pins[led].ddr)  |= k_led_pins[led].mask;
    *(k_led_pins[led].port) |= k_led_pins[led].mask;
    return 0;
}

int8_t board_led_toggle(board_led_t led) {
    if ((uint8_t)led >= 8u) return -1;
    *(k_led_pins[led].ddr)  |= k_led_pins[led].mask;
    *(k_led_pins[led].port) ^= k_led_pins[led].mask;
    return 0;
}

void board_led_set_mask(uint8_t mask) {
    for (uint8_t i = 0; i < 8; ++i) {
        if (mask & (uint8_t)(1u << i)) {
            board_led_on((board_led_t)i);
        } else {
            board_led_off((board_led_t)i);
        }
    }
}

int8_t board_led_show_level(uint8_t value, uint8_t max_value) {
    if (max_value == 0u) return -2;
    if (value > max_value) return -1;
    uint8_t count = (uint8_t)(((uint16_t)value * 8u) / max_value);
    uint8_t mask = (count == 0u) ? 0u : (count >= 8u ? 0xFFu : (uint8_t)((1u << count) - 1u));
    board_led_set_mask(mask);
    return (int8_t)count;
}
