#include "board.h"

int main(void) {
    board_led_init();
    board_button_init();
    board_seg7_init();
    board_usart_puts("atmegavm board_demo started!\n");

    uint8_t step = 0;
    for (;;) {
        int16_t val = 0;
        if (board_button_is_pressed(BOARD_BTN0)) {
            val = board_adc_read(BOARD_ADC_POTI);
            if (val < 0) val = 0;
            uint8_t pct = (uint8_t)(((uint32_t)val * 99u) / 1023u);
            board_seg7_set_number((int8_t)pct);
            board_led_show_level(pct, 99u);
        } else if (board_button_is_pressed(BOARD_BTN1)) {
            val = board_adc_read(BOARD_ADC_PHOTO);
            if (val < 0) val = 0;
            uint8_t pct = (uint8_t)(((uint32_t)val * 99u) / 1023u);
            board_seg7_set_number((int8_t)pct);
            board_led_show_level(pct, 99u);
        } else {
            board_seg7_set_number((int8_t)(step % 100u));
            board_led_set_mask((uint8_t)(1u << (step & 7u)));
        }

        for (uint16_t mux = 0; mux < 400; ++mux) {
            board_seg7_poll();
            for (volatile uint8_t w = 0; w < 20; ++w) {
            }
        }
        step++;
    }
}
