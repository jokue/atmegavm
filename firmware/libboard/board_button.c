#include "board_button.h"

#include <avr/io.h>

void board_button_init(void) {
    /* Configure PD2 and PD3 as inputs with internal pull-ups enabled */
    DDRD  &= (uint8_t)~((1u << PD2) | (1u << PD3));
    PORTD |= (uint8_t)((1u << PD2) | (1u << PD3));
}

uint8_t board_button_is_pressed(board_button_t btn) {
    if (btn == BOARD_BTN0) {
        return (PIND & (uint8_t)(1u << PD3)) == 0u ? 1u : 0u;
    }
    if (btn == BOARD_BTN1) {
        return (PIND & (uint8_t)(1u << PD2)) == 0u ? 1u : 0u;
    }
    return 0u;
}
