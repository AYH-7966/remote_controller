#include "encos_motor.h"

#include <string.h>

#define ENCOS_MOTOR_ID          0x003U
#define ENCOS_QUERY_PERIOD_MS   20U
#define ENCOS_REQUEST_TIMEOUT_MS 10U
#define ENCOS_DATA_MAX_AGE_MS  150U

enum {
    QUERY_POSITION = 1,
    QUERY_SPEED = 2,
    QUERY_CURRENT = 3,
    QUERY_MCU_UUID = 29
};

enum {
    REPLY_NONE = 0,
    REPLY_QUERY = 5,
    REPLY_BRAKE = 6,
    REQUEST_INVALID = 0xFF
};

volatile encos_motor_feedback_t g_encos_motor;

static uint32_t last_query_ms;
static uint32_t request_started_ms;
static uint32_t last_reply_ms[QUERY_CURRENT];
static uint8_t query_code;
static uint8_t expected_type;
static uint8_t expected_query_code;

void encos_motor_filter_init(void)
{
    can_filter_mask_mode_init(ENCOS_MOTOR_ID, 0x7FFU, CAN_STANDARD_FIFO0, 0U);
}

static bool read_be_float(const uint8_t *data, float *value)
{
    const uint32_t bits = ((uint32_t)data[0] << 24U) |
                          ((uint32_t)data[1] << 16U) |
                          ((uint32_t)data[2] << 8U) |
                          (uint32_t)data[3];
    if ((bits & 0x7F800000U) == 0x7F800000U) {
        return false;
    }
    memcpy(value, &bits, sizeof(*value));
    return true;
}

static void mark_feedback_fresh(uint8_t code, uint32_t now_ms)
{
    last_reply_ms[code - 1U] = now_ms;
    g_encos_motor.fresh_mask |= (uint8_t)(1U << (code - 1U));
}

bool encos_motor_receive(uint32_t now_ms, can_receive_message_struct *reply)
{
    if (can_receive_message_length_get(CAN0, CAN_FIFO0) == 0U) {
        return false;
    }
    can_message_receive(CAN0, CAN_FIFO0, reply);
    if (reply->rx_ff != CAN_FF_STANDARD || reply->rx_ft != CAN_FT_DATA ||
        reply->rx_sfid != ENCOS_MOTOR_ID || reply->fd_flag != CAN_FDF_CLASSIC ||
        reply->rx_dlen < 2U || reply->rx_dlen > 8U) {
        return false;
    }

    const uint8_t header = reply->rx_data[0];
    const uint8_t type = header >> 5U;
    const uint8_t code = reply->rx_data[1];
    const uint8_t length = reply->rx_dlen;
    const bool brake_reply = expected_type == REPLY_BRAKE && length == 2U &&
                             (type == REPLY_BRAKE || header == 0xB2U);
    /* The UUID query completes with fragment 3. Forward all fragments as received. */
    const bool final_uuid_fragment = code != QUERY_MCU_UUID ||
                                     (length == 7U && reply->rx_data[2] == 3U);
    const bool query_reply = type == REPLY_QUERY && code == expected_query_code &&
                             (code > QUERY_CURRENT || length == 6U) && final_uuid_fragment;
    const bool control_reply = type >= 1U && type <= 3U && length == 8U;
    if (brake_reply || (type == expected_type && (query_reply || control_reply))) {
        expected_type = REPLY_NONE;
    }

    /* Diagnostics decode selected fields. The bridge forwards the original buffer. */
    float value;
    if (control_reply || (type == REPLY_QUERY && length > 2U) || type == REPLY_BRAKE) {
        g_encos_motor.motor_error = header & 0x1FU;
    }
    if (control_reply && (type == 2U || type == 3U) &&
        read_be_float(&reply->rx_data[1], &value)) {
        if (type == 2U) {
            g_encos_motor.position_deg = value;
            mark_feedback_fresh(QUERY_POSITION, now_ms);
        } else {
            g_encos_motor.speed_rpm = value;
            mark_feedback_fresh(QUERY_SPEED, now_ms);
        }
        int32_t current_cA = ((int32_t)reply->rx_data[5] << 8U) | reply->rx_data[6];
        if (current_cA >= 0x8000) {
            current_cA -= 0x10000;
        }
        g_encos_motor.phase_current_a = (float)current_cA / 100.0f;
        mark_feedback_fresh(QUERY_CURRENT, now_ms);
        g_encos_motor.current_replies++;
    } else if (type == REPLY_QUERY && length == 6U &&
               code >= QUERY_POSITION && code <= QUERY_CURRENT &&
               read_be_float(&reply->rx_data[2], &value)) {
        switch (code) {
        case QUERY_POSITION:
            g_encos_motor.position_deg = value;
            break;
        case QUERY_SPEED:
            g_encos_motor.speed_rpm = value;
            break;
        case QUERY_CURRENT:
            g_encos_motor.phase_current_a = value;
            break;
        }
        mark_feedback_fresh(code, now_ms);
        g_encos_motor.replies++;
    }
    return true;
}

static uint8_t request_reply_type(const uint8_t *data, uint8_t length)
{
    if (length < 2U || length > 8U) {
        return REQUEST_INVALID;
    }
    /* Frame lengths and response selection follow ENCOS V1.14 sections 9.1 and 9.3. */
    const uint8_t ack = data[0] & 3U;
    const uint8_t submode = (data[0] >> 2U) & 7U;
    switch (data[0] >> 5U) {
    case 0U:
        return length == 8U ? 1U : REQUEST_INVALID;
    case 1U:
        return length == 8U ? data[7] & 3U : REQUEST_INVALID;
    case 2U:
        if (length == 7U) {
            return submode == 0U ? ack : REPLY_NONE;
        }
        break;
    case 3U:
        if (length == 3U && submode <= 5U) {
            return submode == 5U ? REPLY_BRAKE : ack;
        }
        break;
    case 4U:
        return length == 2U ? REPLY_BRAKE : REQUEST_INVALID;
    case 7U:
        return REPLY_QUERY;
    }
    return REQUEST_INVALID;
}

bool encos_motor_service(uint32_t now_ms, const uint8_t *command, uint8_t length)
{
    for (uint8_t index = 0U; index < QUERY_CURRENT; index++) {
        if ((now_ms - last_reply_ms[index]) >= ENCOS_DATA_MAX_AGE_MS) {
            g_encos_motor.fresh_mask &= (uint8_t)~(1U << index);
        }
    }

    const uint32_t tx_status = CAN_TSTAT(CAN0);
    g_encos_motor.can_last_error = (uint8_t)can_error_get(CAN0);
    if ((tx_status & CAN_TSTAT_MTF0) != 0U) {
        if ((tx_status & CAN_TSTAT_MTFNERR0) != 0U) {
            g_encos_motor.tx_acked++;
            request_started_ms = now_ms;
        } else {
            expected_type = REPLY_NONE;
        }
        CAN_TSTAT(CAN0) = CAN_TSTAT_MTF0;
    }

    /* Keep one frame in flight. Abort a queued frame without blocking ADC. */
    if ((tx_status & CAN_TSTAT_TME0) == 0U) {
        if ((now_ms - request_started_ms) >= ENCOS_REQUEST_TIMEOUT_MS) {
            CAN_TSTAT(CAN0) = CAN_TSTAT_MST0;
        }
        return false;
    }
    if (expected_type != REPLY_NONE) {
        if ((now_ms - request_started_ms) < ENCOS_REQUEST_TIMEOUT_MS) {
            return false;
        }
        g_encos_motor.reply_timeouts++;
        expected_type = REPLY_NONE;
    }
    if (can_flag_get(CAN0, CAN_FLAG_BOERR) == SET) {
        return false;
    }

    const bool external = command != NULL;
    uint8_t query[2];
    if (!external) {
        if ((now_ms - last_query_ms) < ENCOS_QUERY_PERIOD_MS) {
            return false;
        }
        query[0] = 0xE1U;
        query[1] = (query_code == QUERY_CURRENT) ? QUERY_POSITION : query_code + 1U;
        command = query;
        length = sizeof(query);
    }
    const uint8_t type = request_reply_type(command, length);
    if (type == REQUEST_INVALID) {
        return external;
    }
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
    request_started_ms = now_ms;
    expected_type = type;
    expected_query_code = command[1];
    if (!external) {
        last_query_ms = now_ms;
        query_code = query[1];
    }
    return external;
}
