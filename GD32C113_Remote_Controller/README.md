# GD32C113 手柄控制器 Keil 工程

打开 [remote_controller.uvprojx](Project/remote_controller.uvprojx)，选择目标 `GD32C113CB`。工程使用 Keil MDK 和 Arm Compiler 6，所需源码来自工作区的 GD32C11x 固件库 V1.7.0。设备包为 `GigaDevice.GD32C11x_DFP.1.6.0`，本机已安装，换机时可从工作区的 AddOn 文件夹导入同一版本的 `.pack`。

[main.c](Application/main.c) 负责板级初始化和主循环，直接调用 [app](app) 中的摇杆采集和 CAN FD 网关应用。CAN FD 的地址和报文格式见 [对接协议](CANFD_PROTOCOL.md)。

## 摇杆采集

| 信号 | MCU 引脚 | 配置 | Keil Watch 表达式 |
| --- | --- | --- | --- |
| ADC_X | PA0（10 脚） | ADC0_IN0，模拟输入 | `g_joystick.adc_x` |
| ADC_Y | PA1（11 脚） | ADC0_IN1，模拟输入 | `g_joystick.adc_y` |
| BTN | PA2（12 脚） | 数字输入，由板上 R1（10 kΩ）上拉 | `g_joystick.btn_pressed` |
| BTN_A / BTN_B | PB0 / PB1（18 / 19 脚） | U12 数字输入，内部下拉，高电平为按下 | `g_joystick.btn_a_pressed` / `g_joystick.btn_b_pressed` |

ADC0 启动校准后约每 1 ms 采一组。X、Y 的范围为 0–4095，有有效摇杆校准时为映射后的值，否则为原始 ADC 值。三个按键均为按下 1、松开 0。可在 Keil Watch 中查看 `g_joystick`，或通过 U5 接收周期 10 ms 的 `0x300`。

主控通过 `0x301` 开始、提交摇杆校准，并从 `0x304` 读取结果。Flash 最后两个 1 KiB 页（`0x0801F800`、`0x0801FC00`）交替保存参数，Keil IROM 链接区域为 126 KiB。重启加载最近一次有效记录。全片擦除会清空校准记录。[对接协议](CANFD_PROTOCOL.md)

## CAN 配置

| 接口与通路 | 控制器和引脚（RX / TX） | 阶段 | 波特率 | 预分频 / BS1 / BS2 / SJW | 实际采样点 |
| --- | --- | --- | --- | --- | --- |
| U7，经 U8 | CAN0，PA11 / PA12 | 经典 CAN | 1 Mbps | 3 / 14 / 5 / 1 | 75.00% |
| U5，经 U9 | CAN1，PB12 / PB13 | ISO CAN FD 仲裁段 | 1 Mbps | 1 / 52 / 7 / 1 | 88.33% |
| U5，经 U9 | CAN1，PB12 / PB13 | ISO CAN FD 数据段 | 5 Mbps | 1 / 10 / 1 / 1 | 91.67% |

ENCOS V1.14 手册 §7.1 的经典 CAN 参数为 1 Mbps、76.5% 采样点。在 60 MHz 的 CAN 时钟与经典 CAN 位段范围下，CAN0 使用 75.00% 采样点。CAN1 的 5 Mbps 数据段每位有 12 个时间量子，91.67% 是最接近手册所给 88.2% 的可实现采样点。CAN1 配置好 FD 和发送延迟补偿后切换到正常模式，和 CAN0 各用一个接收过滤器。Keil Watch 中的 `g_can0_init_status` 和 `g_can1_init_status` 可查看初始化结果。

## ENCOS 电机反馈

U7 连接使用经典 CAN 1 Mbps 问答模式的 ENCOS 电机。总线接 U7 的第 3 脚 CAN_H、第 4 脚 CAN_L，并接共地。U7 第 2 脚为 +12 V，电机按其额定规格独立供电。板上 R35 已接入 120 Ω 终端电阻。

CAN0 的发送地址和接收过滤器固定为标准 ID `0x003`。板内每 20 ms 轮询一项只读数据，依次发送 `E1 01`、`E1 02`、`E1 03`。主控下发的 `0x302` 帧优先进入 CAN0。电流指令由主控下发，电机应答通过 `0x303` 逐帧转发。连续约 150 ms 未收到某项的有效应答时，Keil Watch 中该项的有效位清零，保留最后的读数。

| Keil Watch 表达式 | 含义 |
| --- | --- |
| `g_encos_motor.position_deg` | 输出端位置，度 |
| `g_encos_motor.speed_rpm` | 输出端转速，rpm |
| `g_encos_motor.phase_current_a` | 电机相电流，A |
| `g_encos_motor.fresh_mask` | bit 0 位置、bit 1 转速、bit 2 相电流，三项均有效时为 `0x07` |
| `g_encos_motor.motor_error` | 最近一次有效应答的电机错误码，0 表示无错误 |
| `g_encos_motor.replies` / `g_encos_motor.current_replies` | 查询应答计数 / 含相电流的控制应答计数 |
| `g_encos_motor.reply_timeouts` | 电流指令和数据查询的应答超时计数 |
| `g_encos_motor.tx_acked` | 获得总线 ACK 的发送帧数 |
| `g_encos_motor.can_last_error` | CAN0 最近一次采样到的错误号，3 表示 ACK 错误 |

## 时钟和下载

- X1 是 8 MHz 无源晶振，接 PD0/PD1。沿用官方 `SystemInit` 的 HXTAL 方案，8 MHz ÷ 2 × 10 ÷ 10 × 30 得到 120 MHz。SYSCLK、AHB、APB2 为 120 MHz，APB1 和 CAN 为 60 MHz，ADC0 为 APB2 ÷ 8，即 15 MHz。
- H1 的 1–4 脚依次为 SWDIO（PA13）、SWCLK（PA14）、3.3 V 目标电压参考和 GND。工程默认选用 J-Link SWD，速率设为 1 MHz。使用其他探针时在 Keil 的 Debug 中选择对应驱动和 SW 接口。
- BOOT0 由 R3 下拉，使用片内 Flash 启动。Keil 下载算法为 `GD32C11x.FLM`，Flash 为 `0x08000000` 起 128 KiB，SRAM 为 `0x20000000` 起 32 KiB。选择 **Flash → Download** 烧录。

## 验证

Keil MDK 5.43、Arm Compiler 6.24 完整重建通过，0 错误、0 警告。工程生成 [HEX](Project/Objects/remote_controller.hex)、[AXF](Project/Objects/remote_controller.axf)、[MAP](Project/Listings/remote_controller.map) 和[构建日志](Project/build.log)。模拟 CAN 和 Flash 验证了校准收发、映射、重启重新加载、写入中断后回退及无效校准处理。CAN FD 和 Flash 实板联调待验证。

配置依据为工作区原理图第 2 页、ENCOS V1.14 手册 §7.1、§9.1.4、§9.3、§10.2、§10.5、[GD32C113 数据手册](https://www.gd32mcu.com/data/documents/datasheet/GD32C113xx_Datasheet_Rev1.3.pdf)和 [GD32C11x 用户手册](https://www.gd32mcu.com/data/documents/userManual/GD32C11x_User_Manual_Rev1.4.pdf)。
