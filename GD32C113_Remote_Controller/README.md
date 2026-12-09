# GD32C113 手柄控制器 Keil 工程

打开 [remote_controller.uvprojx](Project/remote_controller.uvprojx)，选择目标 `GD32C113CB`。工程使用 Keil MDK 和 Arm Compiler 6，所需源码来自工作区的 GD32C11x 固件库 V1.7.0。设备包为 `GigaDevice.GD32C11x_DFP.1.6.0`，本机已安装，换机时可从工作区的 AddOn 文件夹导入同一版本的 `.pack`。

[main.c](Application/main.c) 负责板级初始化和主循环，直接调用 [app](app) 中的摇杆采集和 CAN FD 网关应用。CAN FD 的地址和报文格式见 [对接协议](CANFD_PROTOCOL.md)。

## 摇杆采集

| 信号 | MCU 引脚 | 配置 | Keil Watch 表达式 |
| --- | --- | --- | --- |
| ADC_X | PA0（10 脚） | ADC0_IN0，模拟输入 | `g_joystick.adc_x` |
| ADC_Y | PA1（11 脚） | ADC0_IN1，模拟输入 | `g_joystick.adc_y` |
| BTN | PA2（12 脚） | 数字输入，由板上 R1（10 kΩ）上拉 | `g_joystick.btn_pressed` |
| BTN_A / BTN_B | PB0 / PB1（18 / 19 脚） | U12 数字输入，板上电阻上拉，低电平为按下 | `g_joystick.btn_a_pressed` / `g_joystick.btn_b_pressed` |

ADC0 启动校准后约每 1 ms 启动一组 X/Y 采样。主循环在两路 ADC 转换期间继续处理 CAN。X、Y 的范围为 0–4095，有有效摇杆校准时为映射后的值，否则为原始 ADC 值。三个按键独立消抖，按下或松开的电平稳定 10 ms 后才更新，按下为 1、松开为 0。可在 Keil Watch 中查看 `g_joystick`，或通过 U5 接收周期 10 ms 的 `0x300`。

主控通过 `0x301` 开始、提交摇杆校准，并从 `0x304` 读取结果。Flash 最后两个 1 KiB 页（`0x0801F800`、`0x0801FC00`）交替保存参数，Keil IROM 链接区域为 126 KiB。重启加载最近一次有效记录。全片擦除会清空校准记录。[对接协议](CANFD_PROTOCOL.md)

在 Keil Watch 中展开 `g_joystick.calibration`。`flash_page` 为当前 Flash 页，`0` 表示无有效校准。`generation` 为记录序号，`x` 和 `y` 的 `minimum`、`center`、`maximum` 是有效记录中的原始 ADC 值。收到 `0x304` 的 `03` 后记录这些值，断电重启后应读到同一组值。

## CAN 配置

| 接口与通路 | 控制器和引脚（RX / TX） | 阶段 | 波特率 | 预分频 / BS1 / BS2 / SJW | 实际采样点 |
| --- | --- | --- | --- | --- | --- |
| U7，经 U8 | CAN0，PA11 / PA12 | 经典 CAN | 1 Mbps | 3 / 14 / 5 / 1 | 75.00% |
| U5，经 U9 | CAN1，PB12 / PB13 | ISO CAN FD 仲裁段 | 1 Mbps | 1 / 52 / 7 / 1 | 88.33% |
| U5，经 U9 | CAN1，PB12 / PB13 | ISO CAN FD 数据段 | 5 Mbps | 1 / 9 / 2 / 2 | 83.33% |

ENCOS V1.14 手册 §7.1 给经典 CAN 的采样点为 76.5%，给 CAN FD + BRS 列出的采样点为 88.2%。两路 CAN 使用 60 MHz 的 APB1 时钟。CAN1 的 5 Mbps 数据段每位有 12 个时间量子，采样后的位段和 SJW 均为 2 TQ（约 33.3 ns），发送延迟补偿偏移为 10 个 CAN 时钟周期。CAN1 在初始化模式下启用 FD，配置两段位时序、发送延迟补偿和过滤器，随后等待硬件进入正常模式。Keil Watch 中的 `g_can1_init_stage` 为 `1` 表示等待进入初始化模式，为 `2` 表示等待总线同步，为 `3` 表示已进入正常模式，此时 `g_can1_init_status` 为 `1`。CAN0 初始化结果可查看 `g_can0_init_status`。

## ENCOS 电机反馈

U7 连接使用经典 CAN 1 Mbps 问答模式的 ENCOS 电机。总线接 U7 的第 3 脚 CAN_H、第 4 脚 CAN_L，并接共地。U7 第 2 脚为 +12 V，电机按其额定规格独立供电。板上 R35 已接入 120 Ω 终端电阻。

CAN0 的发送地址和接收过滤器固定为标准 ID `0x003`。电机命令和查询均由主控经 `0x302` 下发，电机反馈经 `0x303` 上报，两路按原长度复制数据区。验收时，可从主控单发 `0x302`、DLC `2`、Data `E1 04`，电机无错误时，`0x303` 应返回 6 字节、以 `A0 04` 开头的功率查询应答。

| Keil Watch 表达式 | 含义 |
| --- | --- |
| `g_encos_motor.rx_frames` | CAN0 收到的 `0x003` 标准数据帧数 |
| `g_encos_motor.tx_acked` | 获得总线 ACK 的发送帧数 |
| `g_encos_motor.can_last_error` | CAN0 最近一次采样到的错误号，3 表示 ACK 错误 |

## 时钟和下载

- X1 是 8 MHz 无源晶振，接 PD0/PD1。沿用 `SystemInit` 的 HXTAL 路径，8 MHz ÷ 2 × 10 ÷ 10 × 30 得到 120 MHz。SYSCLK、AHB、APB2 为 120 MHz，APB1 和 CAN 为 60 MHz，ADC0 为 APB2 ÷ 8，即 15 MHz。SysTick 每 1 ms 计时。
- H1 的 1–4 脚依次为 SWDIO（PA13）、SWCLK（PA14）、3.3 V 目标电压参考和 GND。当前工作区的 Keil 配置使用 CMSIS-DAP 和 SWD，下载时选择扇区擦除、编程、校验和 Reset and Run。烧录后的硬件复位需要接通探针 RESET 与板上 NRST。
- BOOT0 由 R3 下拉，使用片内 Flash 启动。Keil 下载算法为 `GD32C11x.FLM`，Flash 为 `0x08000000` 起 128 KiB，SRAM 为 `0x20000000` 起 32 KiB。选择 **Flash → Download** 烧录。

## 验证

Keil MDK 5.43、Arm Compiler 6.24 完整重建通过，0 错误、0 警告。输出包括 [HEX](Project/Objects/remote_controller.hex)、[AXF](Project/Objects/remote_controller.axf)、[MAP](Project/Listings/remote_controller.map) 和[构建日志](Project/build.log)。

本版通过模拟 CAN 和 Flash 测试，覆盖主控空闲时 CAN0 无应用帧、连续下发、0–8 字节双向透传，以及校准成功、失败保留原记录和重启加载后 `g_joystick` 的显示值。

正式版的下行控制、校准后断电保存，以及接入目标总线后的持续收发仍需实板验证。

配置依据为工作区原理图第 2 页、ENCOS V1.14 手册 §7.1、§9.1.4、§9.3、§10.2、§10.5、[GD32C113 数据手册](https://www.gd32mcu.com/data/documents/datasheet/GD32C113xx_Datasheet_Rev1.3.pdf)和 [GD32C11x 用户手册](https://www.gd32mcu.com/data/documents/userManual/GD32C11x_User_Manual_Rev1.4.pdf)。
