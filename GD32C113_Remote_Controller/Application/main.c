#include "gd32c11x.h"
#include "canfd_bridge.h"
#include "encos_motor.h"
#include "joystick.h"

typedef enum {
    CAN1_INIT_WAIT_CONFIG = 1,
    CAN1_INIT_WAIT_BUS,
    CAN1_INIT_READY
} can1_init_stage_t;

volatile ErrStatus g_can0_init_status;
volatile ErrStatus g_can1_init_status;
volatile can1_init_stage_t g_can1_init_stage;

static void board_gpio_init(void)
{
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_AF);

    gpio_pin_remap_config(GPIO_SWJ_SWDPENABLE_REMAP, ENABLE);
    gpio_init(GPIOA, GPIO_MODE_AIN, GPIO_OSPEED_2MHZ, GPIO_PIN_0 | GPIO_PIN_1);
    /* FPC1 的摇杆按键按下时接地，R1 提供上拉。 */
    gpio_init(GPIOA, GPIO_MODE_IN_FLOATING, GPIO_OSPEED_2MHZ, GPIO_PIN_2);
    gpio_init(GPIOB, GPIO_MODE_IN_FLOATING, GPIO_OSPEED_2MHZ, GPIO_PIN_0 | GPIO_PIN_1);

    /* CAN0 用 PA11/PA12，CAN1 用 PB12/PB13，均采用默认复用映射。 */
    gpio_init(GPIOA, GPIO_MODE_IPU, GPIO_OSPEED_50MHZ, GPIO_PIN_11);
    gpio_init(GPIOA, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_12);
    gpio_init(GPIOB, GPIO_MODE_IPU, GPIO_OSPEED_50MHZ, GPIO_PIN_12);
    gpio_init(GPIOB, GPIO_MODE_AF_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_13);
}

static void board_can_init(void)
{
    can_parameter_struct timing;

    rcu_periph_clock_enable(RCU_CAN0);
    rcu_periph_clock_enable(RCU_CAN1);
    can_deinit(CAN0);
    can_deinit(CAN1);

    can_struct_para_init(CAN_INIT_STRUCT, &timing);
    timing.resync_jump_width = CAN_BT_SJW_1TQ;
    timing.auto_bus_off_recovery = ENABLE;

    /* CAN0（U7）：60 MHz / 3 / (1 + 14 + 5) = 1 Mbit/s，采样点 75%。 */
    timing.working_mode = CAN_NORMAL_MODE;
    timing.prescaler = 3U;
    timing.time_segment_1 = CAN_BT_BS1_14TQ;
    timing.time_segment_2 = CAN_BT_BS2_5TQ;
    g_can0_init_status = can_init(CAN0, &timing);
    if (g_can0_init_status == SUCCESS) {
        encos_motor_filter_init();
    }

    CAN_CTL(CAN1) = (CAN_CTL(CAN1) & ~CAN_CTL_SLPWMOD) | CAN_CTL_IWMOD;
    g_can1_init_stage = CAN1_INIT_WAIT_CONFIG;
}

static void board_can1_service(void)
{
    if (g_can1_init_stage == CAN1_INIT_WAIT_CONFIG) {
        if ((CAN_STAT(CAN1) & CAN_STAT_IWS) == 0U) {
            return;
        }

        /* 使能 FDEN 后，仲裁段位时序寄存器的高位才生效。 */
        CAN_FDCTL(CAN1) = CAN_FDCTL_FDEN | CAN_FDCTL_TDCEN;
        /* 仲裁段和数据段的预分频均为 1，仲裁段 SJW 为 1 TQ。 */
        /* CAN1（U5）仲裁段：60 MHz / (1 + 52 + 7) = 1 Mbit/s，采样点 88.33%。 */
        CAN_BT(CAN1) = BT_BS1(CAN_BT_BS1_52TQ) | BT_BS2(CAN_BT_BS2_7TQ);
        /* BRS 数据段：60 MHz / (1 + 9 + 2) = 5 Mbit/s，采样点 83.33%。 */
        CAN_DBT(CAN1) = BT_DSJW(CAN_BT_SJW_2TQ) | BT_DBS1(CAN_DBT_DBS1_9TQ) |
                       BT_DBS2(CAN_DBT_DBS2_2TQ);
        CAN_FDTDC(CAN1) = FDTDC_TDCO(10U);
        CAN_CTL(CAN1) |= CAN_CTL_ABOR | CAN_CTL_RFOD;
        canfd_bridge_filter_init();
        CAN_CTL(CAN1) &= ~CAN_CTL_IWMOD;
        g_can1_init_stage = CAN1_INIT_WAIT_BUS;
    }

    /* 在主循环中检查 CAN1 是否已完成总线同步。 */
    if (g_can1_init_stage == CAN1_INIT_WAIT_BUS &&
        (CAN_STAT(CAN1) & (CAN_STAT_IWS | CAN_STAT_SLPWS)) == 0U) {
        g_can1_init_status = SUCCESS;
        g_can1_init_stage = CAN1_INIT_READY;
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
            board_can1_service();
        }
        joystick_service(now_ms);
        canfd_bridge_service(now_ms, g_can0_init_status == SUCCESS,
                            g_can1_init_status == SUCCESS);
    }
}
