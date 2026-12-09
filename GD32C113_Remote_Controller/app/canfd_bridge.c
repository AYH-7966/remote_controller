#include "canfd_bridge.h"

#include <string.h>

#include "encos_motor.h"
#include "joystick.h"
#include "joystick_calibration.h"

#define INPUT_REPORT_ID       0x300U
#define CALIBRATION_COMMAND_ID 0x301U
#define MOTOR_COMMAND_ID      0x302U
#define MOTOR_FEEDBACK_ID     0x303U
#define CALIBRATION_STATUS_ID  0x304U
#define INPUT_REPORT_MS        10U
#define CANFD_TX_TIMEOUT_MS    10U
#define QUEUE_MAX_AGE_MS       20U
#define QUEUE_CAPACITY          4U

typedef struct {
    uint32_t received_ms;
    uint8_t length;
    uint8_t data[8];
} bridge_frame_t;

typedef struct {
    bridge_frame_t frames[QUEUE_CAPACITY];
    uint8_t head;
    uint8_t count;
    volatile uint32_t drops;
} bridge_queue_t;

static bridge_queue_t commands;
static bridge_queue_t feedback;
static uint32_t last_report_ms;
static uint32_t fd_tx_started_ms;
static uint8_t status_in_flight;

void canfd_bridge_filter_init(void)
{
    can1_filter_start_bank(14U);
    can_filter_mask_mode_init(MOTOR_COMMAND_ID, 0x7FFU, CAN_STANDARD_FIFO0, 14U);
    can_filter_mask_mode_init(CALIBRATION_COMMAND_ID, 0x7FFU, CAN_STANDARD_FIFO0, 15U);
}

static void queue_push(bridge_queue_t *queue, const can_receive_message_struct *message,
                       uint32_t now_ms)
{
    if (queue->count == QUEUE_CAPACITY) {
        queue->drops++;
        return;
    }
    const uint8_t index = (queue->head + queue->count) % QUEUE_CAPACITY;
    bridge_frame_t *frame = &queue->frames[index];
    frame->received_ms = now_ms;
    frame->length = message->rx_dlen;
    memcpy(frame->data, message->rx_data, frame->length);
    queue->count++;
}

static void queue_pop(bridge_queue_t *queue)
{
    queue->head = (queue->head + 1U) % QUEUE_CAPACITY;
    queue->count--;
}

static const bridge_frame_t *queue_front(bridge_queue_t *queue, uint32_t now_ms)
{
    while (queue->count != 0U) {
        const bridge_frame_t *frame = &queue->frames[queue->head];
        if ((now_ms - frame->received_ms) < QUEUE_MAX_AGE_MS) {
            return frame;
        }
        queue_pop(queue);
        queue->drops++;
    }
    return NULL;
}

static void send_host_frame(uint32_t now_ms)
{
    const uint32_t tx_status = CAN_TSTAT(CAN1);
    if ((tx_status & CAN_TSTAT_MTF0) != 0U) {
        if (status_in_flight != 0U && (tx_status & CAN_TSTAT_MTFNERR0) != 0U) {
            joystick_calibration_status_acked(status_in_flight);
        }
        status_in_flight = 0U;
        CAN_TSTAT(CAN1) = CAN_TSTAT_MTF0;
    }
    if ((tx_status & CAN_TSTAT_TME0) == 0U) {
        if ((now_ms - fd_tx_started_ms) >= CANFD_TX_TIMEOUT_MS) {
            CAN_TSTAT(CAN1) = CAN_TSTAT_MST0;
        }
        return;
    }
    if (can_flag_get(CAN1, CAN_FLAG_BOERR) == SET) {
        return;
    }

    const bool report_due = (now_ms - last_report_ms) >= INPUT_REPORT_MS;
    const uint8_t cal_status = report_due ? 0U : joystick_calibration_pending_status();
    const bridge_frame_t *motor_reply = queue_front(&feedback, now_ms);
    if (!report_due && cal_status == 0U && motor_reply == NULL) {
        return;
    }

    can_transmit_message_struct frame = {
        .tx_ff = CAN_FF_STANDARD,
        .tx_ft = CAN_FT_DATA,
        .fd_flag = CAN_FDF_FDFRAME,
        .fd_brs = ENABLE
    };
    if (report_due) {
        const uint16_t x = g_joystick.adc_x;
        const uint16_t y = g_joystick.adc_y;
        frame.tx_sfid = INPUT_REPORT_ID;
        frame.tx_dlen = 5U;
        frame.tx_data[0] = (uint8_t)x;
        frame.tx_data[1] = (uint8_t)(x >> 8U);
        frame.tx_data[2] = (uint8_t)y;
        frame.tx_data[3] = (uint8_t)(y >> 8U);
        frame.tx_data[4] = g_joystick.btn_pressed |
                          (uint8_t)(g_joystick.btn_a_pressed << 1U) |
                          (uint8_t)(g_joystick.btn_b_pressed << 2U);
    } else if (cal_status != 0U) {
        frame.tx_sfid = CALIBRATION_STATUS_ID;
        frame.tx_dlen = 1U;
        frame.tx_data[0] = cal_status;
    } else {
        frame.tx_sfid = MOTOR_FEEDBACK_ID;
        frame.tx_dlen = motor_reply->length;
        memcpy(frame.tx_data, motor_reply->data, frame.tx_dlen);
    }
    if (can_message_transmit(CAN1, &frame) == CAN_MAILBOX0) {
        fd_tx_started_ms = now_ms;
        status_in_flight = cal_status;
        if (report_due) {
            last_report_ms = now_ms;
        } else if (cal_status == 0U) {
            queue_pop(&feedback);
        }
    }
}

void canfd_bridge_service(uint32_t now_ms, bool motor_ready, bool host_ready)
{
    /* CAN0 透传只接收长度能装入经典 CAN 数据帧的主控报文。 */
    can_receive_message_struct message;

    if (host_ready && can_receive_message_length_get(CAN1, CAN_FIFO0) != 0U) {
        can_message_receive(CAN1, CAN_FIFO0, &message);
        if (message.rx_ff == CAN_FF_STANDARD && message.rx_ft == CAN_FT_DATA &&
            message.fd_flag == CAN_FDF_FDFRAME && message.fd_brs == ENABLE) {
            if (message.rx_sfid == CALIBRATION_COMMAND_ID && message.rx_dlen == 1U) {
                joystick_calibration_command(message.rx_data[0], now_ms);
            } else if (motor_ready && message.rx_sfid == MOTOR_COMMAND_ID &&
                       message.rx_dlen <= 8U) {
                queue_push(&commands, &message, now_ms);
            }
        }
    }

    if (motor_ready) {
        if (encos_motor_receive(&message) && host_ready) {
            queue_push(&feedback, &message, now_ms);
        }
        const bridge_frame_t *command = queue_front(&commands, now_ms);
        if (encos_motor_service(now_ms, command != NULL ? command->data : NULL,
                                command != NULL ? command->length : 0U)) {
            queue_pop(&commands);
        }
    }
    if (host_ready) {
        send_host_frame(now_ms);
    }
}
