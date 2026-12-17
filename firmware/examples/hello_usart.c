#include "board.h"

static void delay_loops(uint16_t outer) {
    for (volatile uint16_t i = 0; i < outer; ++i) {
        for (volatile uint8_t j = 0; j < 200; ++j) {
        }
    }
}

int main(void) {
    board_led_init();
    uint16_t count = 0;

    for (;;) {
        board_usart_puts("Hello from atmegavm ATmega32! tick=");
        board_usart_put_u16(count++);
        board_usart_putc('\n');
        board_led_toggle(BOARD_LED_RED0);
        board_led_toggle(BOARD_LED_GREEN0);
        delay_loops(200);
    }
}
