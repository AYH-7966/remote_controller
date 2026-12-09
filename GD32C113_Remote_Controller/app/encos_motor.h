#ifndef ENCOS_MOTOR_H
#define ENCOS_MOTOR_H

#include <stdbool.h>
#include "gd32c11x.h"

typedef struct {
    uint32_t rx_frames;
    uint32_t tx_acked;
    uint8_t can_last_error;
} encos_motor_stats_t;

extern volatile encos_motor_stats_t g_encos_motor;

void encos_motor_filter_init(void);
bool encos_motor_receive(can_receive_message_struct *reply);
/* 主控帧写入 CAN0 发送邮箱后返回 true。 */
bool encos_motor_service(uint32_t now_ms, const uint8_t *command, uint8_t length);

#endif
