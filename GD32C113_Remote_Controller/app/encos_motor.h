#ifndef ENCOS_MOTOR_H
#define ENCOS_MOTOR_H

#include <stdbool.h>
#include "gd32c11x.h"

typedef struct {
    float position_deg;
    float speed_rpm;
    float phase_current_a;
    uint32_t replies;
    uint32_t reply_timeouts;
    uint32_t current_replies;
    uint32_t tx_acked;
    uint8_t fresh_mask;
    uint8_t motor_error;
    uint8_t can_last_error;
} encos_motor_feedback_t;

extern volatile encos_motor_feedback_t g_encos_motor;

void encos_motor_filter_init(void);
bool encos_motor_receive(uint32_t now_ms, can_receive_message_struct *reply);
/* Returns true once the supplied host command has been consumed. */
bool encos_motor_service(uint32_t now_ms, const uint8_t *command, uint8_t length);

#endif
