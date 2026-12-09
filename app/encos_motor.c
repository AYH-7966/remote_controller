#include "encos_motor.h"

#include <string.h>

#define ENCOS_MOTOR_ID      0x003U
#define MOTOR_TX_TIMEOUT_MS   10U

volatile encos_motor_stats_t g_encos_motor;

static uint32_t tx_started_ms;

void encos_motor_filter_init(void)
{
    can_filter_mask_mode_init(ENCOS_MOTOR_ID, 0x7FFU, CAN_STANDARD_FIFO0, 0U);
}

bool encos_motor_receive(can_receive_message_struct *reply)
{
    if (can_receive_message_length_get(CAN0, CAN_FIFO0) == 0U) {
        return false;
    }
    can_message_receive(CAN0, CAN_FIFO0, reply);
    if (reply->rx_ff != CAN_FF_STANDARD || reply->rx_ft != CAN_FT_DATA ||
        reply->rx_sfid != ENCOS_MOTOR_ID || reply->fd_flag != CAN_FDF_CLASSIC ||
        reply->rx_dlen > 8U) {
        return false;
    }

    g_encos_motor.rx_frames++;
    return true;
}

bool encos_motor_service(uint32_t now_ms, const uint8_t *command, uint8_t length)
{
    const uint32_t tx_status = CAN_TSTAT(CAN0);
    g_encos_motor.can_last_error = (uint8_t)can_error_get(CAN0);
    if ((tx_status & CAN_TSTAT_MTF0) != 0U) {
        if ((tx_status & CAN_TSTAT_MTFNERR0) != 0U) {
            g_encos_motor.tx_acked++;
        }
        CAN_TSTAT(CAN0) = CAN_TSTAT_MTF0;
    }

    /* 总线阻塞时限时取消邮箱中的待发帧，避免积压。 */
    if ((tx_status & CAN_TSTAT_TME0) == 0U) {
        if ((now_ms - tx_started_ms) >= MOTOR_TX_TIMEOUT_MS) {
            CAN_TSTAT(CAN0) = CAN_TSTAT_MST0;
        }
        return false;
    }
    if (command == NULL || can_flag_get(CAN0, CAN_FLAG_BOERR) == SET) {
        return false;
    }

    /* 主控负责电机协议。发送邮箱空闲即可原样转发下一帧，
       无须等待上一条命令的电机应答。 */
    can_transmit_message_struct frame = {
        .tx_sfid = ENCOS_MOTOR_ID,
        .tx_ff = CAN_FF_STANDARD,
        .tx_ft = CAN_FT_DATA,
        .tx_dlen = length,
        .fd_flag = CAN_FDF_CLASSIC
    };
    memcpy(frame.tx_data, command, length);
    if (can_message_transmit(CAN0, &frame) != CAN_MAILBOX0) {
        return false;
    }

    tx_started_ms = now_ms;
    return true;
}
