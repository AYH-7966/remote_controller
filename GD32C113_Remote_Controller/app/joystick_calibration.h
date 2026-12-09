#ifndef JOYSTICK_CALIBRATION_H
#define JOYSTICK_CALIBRATION_H

#include <stdint.h>

void joystick_calibration_init(void);
void joystick_calibration_command(uint8_t command, uint32_t now_ms);
void joystick_calibration_update(uint32_t now_ms, uint16_t *x, uint16_t *y);
uint8_t joystick_calibration_pending_status(void);
void joystick_calibration_status_acked(uint8_t status);

#endif
