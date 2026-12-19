#include "joystick.h"
#include "gd32c11x.h"
#include "joystick_calibration.h"

#define BUTTON_DEBOUNCE_MS      10U
#define ADC_STABILIZE_MS         1U
#define ADC_STEP_TIMEOUT_MS      5U
#define JOYSTICK_NEUTRAL_VALUE 2048U

typedef struct {
    uint32_t changed_ms;
    uint8_t last_pressed;
    uint8_t pressed;
} button_debounce_t;

typedef enum {
    JOYSTICK_ADC_IDLE,
    JOYSTICK_ADC_WAIT_STABLE,
    JOYSTICK_ADC_WAIT_RESET_CAL,
    JOYSTICK_ADC_WAIT_CAL,
    JOYSTICK_ADC_WAIT_X,
    JOYSTICK_ADC_WAIT_Y
} joystick_adc_state_t;

volatile joystick_sample_t g_joystick;

static button_debounce_t stick_button;
static button_debounce_t button_a;
static button_debounce_t button_b;
static joystick_adc_state_t adc_state;
static uint32_t adc_state_started_ms;
static uint16_t adc_x;

static void joystick_adc_reset(uint32_t now_ms)
{
    adc_deinit(ADC0);
    adc_mode_config(ADC_MODE_FREE);
    adc_resolution_config(ADC0, ADC_RESOLUTION_12B);
    adc_data_alignment_config(ADC0, ADC_DATAALIGN_RIGHT);
    adc_channel_length_config(ADC0, ADC_REGULAR_CHANNEL, 1U);
    adc_external_trigger_source_config(ADC0, ADC_REGULAR_CHANNEL,
                                       ADC0_1_EXTTRIG_REGULAR_NONE);
    adc_external_trigger_config(ADC0, ADC_REGULAR_CHANNEL, ENABLE);
    adc_enable(ADC0);
    adc_state = JOYSTICK_ADC_WAIT_STABLE;
    adc_state_started_ms = now_ms;
}

static void joystick_adc_set_neutral(void)
{
    g_joystick.adc_x = JOYSTICK_NEUTRAL_VALUE;
    g_joystick.adc_y = JOYSTICK_NEUTRAL_VALUE;
    g_joystick.adc_valid = false;
}

void joystick_init(void)
{
    joystick_calibration_init();
    joystick_adc_set_neutral();
    rcu_periph_clock_enable(RCU_ADC0);
    rcu_adc_clock_config(RCU_CKADC_CKAPB2_DIV8);

    SysTick->LOAD = (SystemCoreClock / 1000U) - 1U;
    SysTick->VAL = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
    joystick_adc_reset(0U);
}

static void joystick_start_adc(uint8_t channel)
{
    adc_flag_clear(ADC0, ADC_FLAG_EOC);
    adc_regular_channel_config(ADC0, 0U, channel, ADC_SAMPLETIME_239POINT5);
    adc_software_trigger_enable(ADC0, ADC_REGULAR_CHANNEL);
}

static uint8_t joystick_debounce_button(button_debounce_t *button, uint8_t pressed,
                                        uint32_t now_ms)
{
    if (pressed != button->last_pressed) {
        button->last_pressed = pressed;
        button->changed_ms = now_ms;
    } else if ((now_ms - button->changed_ms) >= BUTTON_DEBOUNCE_MS) {
        button->pressed = pressed;
    }

    return button->pressed;
}

void joystick_sample(uint32_t now_ms)
{
    g_joystick.btn_pressed = joystick_debounce_button(&stick_button,
        gpio_input_bit_get(GPIOA, GPIO_PIN_2) == RESET, now_ms);
    g_joystick.btn_a_pressed = joystick_debounce_button(&button_a,
        gpio_input_bit_get(GPIOB, GPIO_PIN_0) == RESET, now_ms);
    g_joystick.btn_b_pressed = joystick_debounce_button(&button_b,
        gpio_input_bit_get(GPIOB, GPIO_PIN_1) == RESET, now_ms);

    if (adc_state == JOYSTICK_ADC_IDLE) {
        joystick_start_adc(ADC_CHANNEL_0);
        adc_state = JOYSTICK_ADC_WAIT_X;
        adc_state_started_ms = now_ms;
    }
}

void joystick_service(uint32_t now_ms)
{
    if (adc_state == JOYSTICK_ADC_IDLE) {
        return;
    }

    const uint32_t elapsed_ms = now_ms - adc_state_started_ms;
    if (adc_state == JOYSTICK_ADC_WAIT_STABLE) {
        if (elapsed_ms >= ADC_STABILIZE_MS) {
            ADC_CTL1(ADC0) |= ADC_CTL1_RSTCLB;
            adc_state = JOYSTICK_ADC_WAIT_RESET_CAL;
            adc_state_started_ms = now_ms;
        }
        return;
    }
    if (elapsed_ms >= ADC_STEP_TIMEOUT_MS) {
        joystick_adc_set_neutral();
        joystick_calibration_adc_failed();
        joystick_adc_reset(now_ms);
        return;
    }

    /* 轮询 ADC 硬件校准状态，等待期间主循环继续处理 CAN。 */
    if (adc_state == JOYSTICK_ADC_WAIT_RESET_CAL) {
        if ((ADC_CTL1(ADC0) & ADC_CTL1_RSTCLB) == 0U) {
            ADC_CTL1(ADC0) |= ADC_CTL1_CLB;
            adc_state = JOYSTICK_ADC_WAIT_CAL;
            adc_state_started_ms = now_ms;
        }
        return;
    }
    if (adc_state == JOYSTICK_ADC_WAIT_CAL) {
        if ((ADC_CTL1(ADC0) & ADC_CTL1_CLB) == 0U) {
            adc_state = JOYSTICK_ADC_IDLE;
        }
        return;
    }
    if (adc_flag_get(ADC0, ADC_FLAG_EOC) == RESET) {
        return;
    }

    adc_flag_clear(ADC0, ADC_FLAG_EOC);
    const uint16_t value = adc_regular_data_read(ADC0);
    if (adc_state == JOYSTICK_ADC_WAIT_X) {
        adc_x = value;
        joystick_start_adc(ADC_CHANNEL_1);
        adc_state = JOYSTICK_ADC_WAIT_Y;
        adc_state_started_ms = now_ms;
        return;
    }

    uint16_t x = adc_x;
    uint16_t y = value;
    g_joystick.raw_x = x;
    g_joystick.raw_y = y;
    joystick_calibration_update(now_ms, &x, &y);
    g_joystick.adc_x = x;
    g_joystick.adc_y = y;
    g_joystick.adc_valid = true;
    adc_state = JOYSTICK_ADC_IDLE;
}
