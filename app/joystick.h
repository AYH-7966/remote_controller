#ifndef JOYSTICK_H
#define JOYSTICK_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t minimum;
    uint16_t center;
    uint16_t maximum;
} joystick_calibration_axis_t;

typedef struct {
    uint32_t flash_page;
    uint32_t generation;
    joystick_calibration_axis_t x;
    joystick_calibration_axis_t y;
} joystick_calibration_info_t;

typedef struct {
    uint16_t adc_x;
    uint16_t adc_y;
    uint16_t raw_x;
    uint16_t raw_y;
    uint8_t btn_pressed;
    uint8_t btn_a_pressed;
    uint8_t btn_b_pressed;
    bool adc_valid;
    /* 当前生效的校准参数，供 Keil Watch 查看。 */
    joystick_calibration_info_t calibration;
} joystick_sample_t;

extern volatile joystick_sample_t g_joystick;

void joystick_init(void);
void joystick_sample(uint32_t now_ms);
void joystick_service(uint32_t now_ms);

#endif
