#include "gd32c11x.h"
#include "canfd_bridge.h"
#include "encos_motor.h"
#include "joystick.h"

volatile ErrStatus g_can0_init_status;
volatile ErrStatus g_can1_init_status;

static void board_gpio_init(void)
{
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_AF);

    gpio_pin_remap_config(GPIO_SWJ_SWDPENABLE_REMAP, ENABLE);
    gpio_init(GPIOA, GPIO_MODE_AIN, GPIO_OSPEED_2MHZ, GPIO_PIN_0 | GPIO_PIN_1);
    /* FPC1 BTN closes to ground and R1 already pulls it up. */
    gpio_init(GPIOA, GPIO_MODE_IN_FLOATING, GPIO_OSPEED_2MHZ, GPIO_PIN_2);
    gpio_init(GPIOB, GPIO_MODE_IPD, GPIO_OSPEED_2MHZ, GPIO_PIN_0 | GPIO_PIN_1);

    /* CAN0 on PA11/PA12 and CAN1 on PB12/PB13 use the default AF mappings. */
    gpio_init(GPIOA, GPIO_MODE_IPU, GPIO_OSPEED_50MHZ, GPIO_PIN_11);
    gpio_init(GPIOA, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_12);
    gpio_init(GPIOB, GPIO_MODE_IPU, GPIO_OSPEED_50MHZ, GPIO_PIN_12);
    gpio_init(GPIOB, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_13);
}

static void board_can_init(void)
{
    can_parameter_struct timing;
    can_fdframe_struct fd;
    can_fd_tdc_struct tdc;

    rcu_periph_clock_enable(RCU_CAN0);
    rcu_periph_clock_enable(RCU_CAN1);
    can_deinit(CAN0);
    can_deinit(CAN1);

    can_struct_para_init(CAN_INIT_STRUCT, &timing);
    timing.resync_jump_width = CAN_BT_SJW_1TQ;
    timing.auto_bus_off_recovery = ENABLE;

    /* CAN0 (U7), 60 MHz / 3 / (1 + 14 + 5) = 1 Mbit/s, SP 75%. */
    timing.working_mode = CAN_NORMAL_MODE;
    timing.prescaler = 3U;
    timing.time_segment_1 = CAN_BT_BS1_14TQ;
    timing.time_segment_2 = CAN_BT_BS2_5TQ;
    g_can0_init_status = can_init(CAN0, &timing);
    if (g_can0_init_status == SUCCESS) {
        encos_motor_filter_init();
    }

    /* CAN1 (U5), 60 MHz / 1 / (1 + 52 + 7) = 1 Mbit/s, SP 88.33%. */
    timing.working_mode = CAN_SILENT_MODE;
    timing.auto_retrans = ENABLE;
    timing.prescaler = 1U;
    timing.time_segment_1 = CAN_BT_BS1_52TQ;
    timing.time_segment_2 = CAN_BT_BS2_7TQ;
    g_can1_init_status = can_init(CAN1, &timing);
    if (g_can1_init_status == SUCCESS) {
        can_struct_para_init(CAN_FD_FRAME_STRUCT, &fd);
        fd.fd_frame = ENABLE;
        fd.excp_event_detect = ENABLE;
        fd.iso_bosch = CAN_FDMOD_ISO;
        fd.esi_mode = CAN_ESIMOD_HARDWARE;

        /* BRS data phase: 60 MHz / 1 / (1 + 10 + 1) = 5 Mbit/s, SP 91.67%. */
        fd.data_prescaler = 1U;
        fd.data_resync_jump_width = CAN_BT_SJW_1TQ;
        fd.data_time_segment_1 = CAN_BT_BS1_10TQ;
        fd.data_time_segment_2 = CAN_BT_BS2_1TQ;
        tdc.tdc_mode = CAN_TDCMOD_CALC_AND_OFFSET;
        tdc.tdc_offset = 11U;
        tdc.tdc_filter = 0U;
        fd.delay_compensation = ENABLE;
        fd.p_delay_compensation = &tdc;
        g_can1_init_status = can_fd_init(CAN1, &fd);
        if (g_can1_init_status == SUCCESS) {
            canfd_bridge_filter_init();
            g_can1_init_status = can_monitor_mode_set(CAN1, CAN_NORMAL_MODE);
        }
    }
}

int main(void)
{
    uint32_t now_ms = 0U;

    board_gpio_init();
    board_can_init();
    joystick_init();

    for (;;) {
        if ((SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) != 0U) {
            now_ms++;
            joystick_sample(now_ms);
        }
        canfd_bridge_service(now_ms, g_can0_init_status == SUCCESS,
                            g_can1_init_status == SUCCESS);
    }
}
