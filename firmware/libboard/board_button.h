#ifndef ATMEGAVM_BOARD_BUTTON_H
#define ATMEGAVM_BOARD_BUTTON_H

#include <stdint.h>

typedef enum {
    BOARD_BTN0 = 0, /* PD3 (active-low with internal pull-up) */
    BOARD_BTN1 = 1  /* PD2 (active-low with internal pull-up) */
} board_button_t;

void    board_button_init(void);
uint8_t board_button_is_pressed(board_button_t btn);

#endif /* ATMEGAVM_BOARD_BUTTON_H */
