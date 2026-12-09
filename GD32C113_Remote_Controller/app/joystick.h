#ifndef JOYSTICK_H
#define JOYSTICK_H

#include <stdint.h>

typedef struct {
    uint16_t adc_x;
    uint16_t adc_y;
    uint8_t btn_pressed;
    uint8_t btn_a_pressed;
    uint8_t btn_b_pressed;
} joystick_sample_t;

extern volatile joystick_sample_t g_joystick;

void joystick_init(void);
void joystick_sample(uint32_t now_ms);

#endif
