#ifndef ATMEGAVM_BOARD_LED_H
#define ATMEGAVM_BOARD_LED_H

#include <stdint.h>

typedef enum {
    BOARD_LED_RED0    = 0, /* PD7 */
    BOARD_LED_GREEN0  = 1, /* PC0 */
    BOARD_LED_YELLOW0 = 2, /* PC1 */
    BOARD_LED_BLUE0   = 3, /* PC6 */
    BOARD_LED_RED1    = 4, /* PC7 */
    BOARD_LED_GREEN1  = 5, /* PA7 */
    BOARD_LED_YELLOW1 = 6, /* PA6 */
    BOARD_LED_BLUE1   = 7  /* PA5 */
} board_led_t;

void    board_led_init(void);
int8_t  board_led_on(board_led_t led);
int8_t  board_led_off(board_led_t led);
int8_t  board_led_toggle(board_led_t led);
void    board_led_set_mask(uint8_t mask);
int8_t  board_led_show_level(uint8_t value, uint8_t max_value);

#endif /* ATMEGAVM_BOARD_LED_H */
