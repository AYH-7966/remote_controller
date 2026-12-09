#include "joystick.h"
#include "gd32c11x.h"
#include "joystick_calibration.h"

#define BUTTON_DEBOUNCE_MS 10U

typedef struct {
    uint32_t changed_ms;
    uint8_t last_pressed;
    uint8_t pressed;
} button_debounce_t;

typedef enum {
    JOYSTICK_ADC_IDLE,
    JOYSTICK_ADC_WAIT_X,
    JOYSTICK_ADC_WAIT_Y
} joystick_adc_state_t;

volatile joystick_sample_t g_joystick;

static button_debounce_t stick_button;
static button_debounce_t button_a;
static button_debounce_t button_b;
static joystick_adc_state_t adc_state;
static uint16_t adc_x;

void joystick_init(void)
{
    joystick_calibration_init();
    rcu_periph_clock_enable(RCU_ADC0);
    rcu_adc_clock_config(RCU_CKADC_CKAPB2_DIV8);
    adc_deinit(ADC0);
    adc_mode_config(ADC_MODE_FREE);
    adc_resolution_config(ADC0, ADC_RESOLUTION_12B);
    adc_data_alignment_config(ADC0, ADC_DATAALIGN_RIGHT);
    adc_channel_length_config(ADC0, ADC_REGULAR_CHANNEL, 1U);
    adc_external_trigger_source_config(ADC0, ADC_REGULAR_CHANNEL,
                                       ADC0_1_EXTTRIG_REGULAR_NONE);
    adc_external_trigger_config(ADC0, ADC_REGULAR_CHANNEL, ENABLE);
    adc_enable(ADC0);

    /* 用 1 ms SysTick 等待 ADC 启动稳定，并为后续采样计时。 */
    SysTick->LOAD = (SystemCoreClock / 1000U) - 1U;
    SysTick->VAL = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
    while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0U) {
    }
    adc_calibration_enable(ADC0);
}

static void joystick_start_adc(uint8_t channel)
{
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
    }
}

void joystick_service(uint32_t now_ms)
{
    if (adc_state == JOYSTICK_ADC_IDLE || adc_flag_get(ADC0, ADC_FLAG_EOC) == RESET) {
        return;
    }

    adc_flag_clear(ADC0, ADC_FLAG_EOC);
    const uint16_t value = adc_regular_data_read(ADC0);
    if (adc_state == JOYSTICK_ADC_WAIT_X) {
        adc_x = value;
        joystick_start_adc(ADC_CHANNEL_1);
        adc_state = JOYSTICK_ADC_WAIT_Y;
        return;
    }

    uint16_t x = adc_x;
    uint16_t y = value;
    joystick_calibration_update(now_ms, &x, &y);
    g_joystick.adc_x = x;
    g_joystick.adc_y = y;
    adc_state = JOYSTICK_ADC_IDLE;
}
