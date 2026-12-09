#include "joystick.h"
#include "gd32c11x.h"
#include "joystick_calibration.h"

volatile joystick_sample_t g_joystick;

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

    /* Poll a 1 ms SysTick for ADC startup and subsequent sampling. */
    SysTick->LOAD = (SystemCoreClock / 1000U) - 1U;
    SysTick->VAL = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
    while ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) == 0U) {
    }
    adc_calibration_enable(ADC0);
}

static uint16_t joystick_read_adc(uint8_t channel)
{
    adc_regular_channel_config(ADC0, 0U, channel, ADC_SAMPLETIME_239POINT5);
    adc_software_trigger_enable(ADC0, ADC_REGULAR_CHANNEL);
    while (adc_flag_get(ADC0, ADC_FLAG_EOC) == RESET) {
    }
    adc_flag_clear(ADC0, ADC_FLAG_EOC);
    return adc_regular_data_read(ADC0);
}

void joystick_sample(uint32_t now_ms)
{
    uint16_t x = joystick_read_adc(ADC_CHANNEL_0);
    uint16_t y = joystick_read_adc(ADC_CHANNEL_1);
    joystick_calibration_update(now_ms, &x, &y);
    g_joystick.adc_x = x;
    g_joystick.adc_y = y;
    g_joystick.btn_pressed = (gpio_input_bit_get(GPIOA, GPIO_PIN_2) == RESET);
    g_joystick.btn_a_pressed = (gpio_input_bit_get(GPIOB, GPIO_PIN_0) == SET);
    g_joystick.btn_b_pressed = (gpio_input_bit_get(GPIOB, GPIO_PIN_1) == SET);
}
