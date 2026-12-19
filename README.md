# GD32C113 手柄控制器

Windows Keil 和 Linux CMake 共用应用源码、CMSIS 和 GD32C11x 固件库 V1.7.0。两套构建都为应用保留 `0x08000000` 至 `0x0801EFFF`，最后 4 KiB 用于存放基准 ID 和摇杆校准记录。烧录时选择扇区擦除，全片擦除会清空这些记录。

[main.c](Application/main.c) 负责板级初始化和主循环，直接调用 [app](app) 中的摇杆采集和 CAN FD 网关应用。CAN FD 的地址和报文格式见 [对接协议](CANFD_PROTOCOL.md)。

## Windows 下使用 Keil 构建和调试

1. 在 Keil MDK 中安装 Arm Compiler 6.24 和器件包 `GigaDevice.GD32C11x_DFP.1.6.0`。
2. 打开 [remote_controller.uvprojx](Project/remote_controller.uvprojx)，选择目标 `GD32C113CB`，执行 **Rebuild**。调试文件为 `Project/Objects/remote_controller.axf`，链接映射位于 `Project/Listings`。
3. 按下文的[时钟和下载](#时钟和下载)配置 CMSIS-DAP 和 SWD。执行 **Flash → Download** 烧录，用 **Debug → Start/Stop Debug Session** 进入调试。

## Linux 下使用 ARM GCC 构建和调试

GCC 的启动文件和链接脚本位于 [Project/GCC](Project/GCC)。

在 Ubuntu 上安装构建和调试工具，使用 CMake 3.20 或更高版本。

```bash
sudo apt install cmake make gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi libnewlib-dev gdb-multiarch openocd
```

在仓库根目录执行以下命令，默认构建带调试信息的 Debug 固件。

```bash
cmake -S . -B build
cmake --build build --parallel
```

`build/` 中的 `remote_controller.elf` 包含调试符号，`.hex` 和 `.bin` 为固件镜像，`.map` 列出链接布局。裸 BIN 的起始地址为 `0x08000000`。

使用 pyOCD 烧录时，先确认已停止电机控制和其他调试会话，且只连接目标板的 CMSIS-DAP 探针。以下命令假定已安装 pyOCD 并将器件包放在用户主目录，HEX 文件自带写入地址。

```bash
pyocd load --pack ~/GigaDevice.GD32C11x_DFP.1.6.0.pack -t gd32c113cb -e sector build/remote_controller.hex
```

使用 VS Code 打开仓库根目录，安装 Cortex-Debug。按 `Ctrl+Shift+B` 编译。连接 H1 的 CMSIS-DAP 探针后，按板上实际运行的固件选择调试配置，再按 `F5`。

| 板上固件 | 调试配置 | 对应的符号文件 |
| --- | --- | --- |
| ARM GCC | Attach GCC ELF | `build/remote_controller.elf` |
| Keil | Attach Keil AXF | `Project/Objects/remote_controller.axf` |

两个配置均使用 1 MHz SWD 和硬件断点。附加时会暂停处理器，上报和透传随之暂停，再按 `F5` 继续。附加不会重新编译、复位或烧录。请保留与板上固件同一次构建的符号文件，使用其他构建的文件可能导致断点和变量地址错误。

## 摇杆采集

| 信号 | MCU 引脚 | 配置 | Keil Watch 表达式 |
| --- | --- | --- | --- |
| ADC_X | PA0（10 脚） | ADC0_IN0，模拟输入 | `g_joystick.adc_x` |
| ADC_Y | PA1（11 脚） | ADC0_IN1，模拟输入 | `g_joystick.adc_y` |
| BTN | PA2（12 脚） | 数字输入，由板上 R1（10 kΩ）上拉 | `g_joystick.btn_pressed` |
| BTN_A / BTN_B | PB0 / PB1（18 / 19 脚） | U12 数字输入，板上电阻上拉，低电平为按下 | `g_joystick.btn_a_pressed` / `g_joystick.btn_b_pressed` |

ADC0 启动校准后约每 1 ms 启动一组 X/Y 采样。主循环在两路 ADC 转换期间继续处理 CAN。X、Y 的范围为 0–4095，有有效摇杆校准时为映射后的值，否则为原始 ADC 值。三个按键独立消抖，按下或松开的电平稳定 10 ms 后才更新，按下为 1、松开为 0。可在 Keil Watch 中查看 `g_joystick`。主控发送 `01` 后，手柄以 10 ms 周期正常上报 `A1`。中位和行程采样期间，手柄按相同周期上报 `g_joystick.raw_x` 和 `raw_y` 的原始 ADC 值，无需预先启动。提交校准、校准失败或改址时暂停 `A1`，最终回执发送成功 2 秒后按本次上电的启动状态恢复。

上电和 ADC 超时恢复期间，`g_joystick.adc_valid` 为 `false`，X、Y 使用中位值 `2048`。任一通道转换或硬件校准等待达到 5 ms 时，ADC 会自动复位并重新初始化。取得一组完整的新采样后，`adc_valid` 恢复为 `true`。

主控在基准 ID 发送 `02 01` 开始校准、发送 `02 02` 提交，并读取 `A2` 帧的状态。Flash 最后两个 1 KiB 页（`0x0801F800`、`0x0801FC00`）交替保存参数。重启加载最近一次有效记录。全片擦除会清空校准记录。 [对接协议](CANFD_PROTOCOL.md)

| 校准时收到的回执 | 含义与操作 |
| --- | --- |
| `A2 02` | 中位采样完成。将摇杆推到各方向极限，在行程采样开始后 30 秒内提交 |
| `A2 03` | 校准已保存并校验通过 |
| `A2 83` | 手柄在行程采样的 30 秒内没有收到提交命令，需重新开始校准 |
| 主机显示 `timeout` | 主机未按时收到预期回执。按提示区分开始无应答、就绪后缺少最终回执或提交后缺少保存回执。先前的 `02` 只表示就绪，不能据此判断保存结果 |

在 Keil Watch 中展开 `g_joystick.calibration`。`flash_page` 为当前 Flash 页，`0` 表示无有效校准。`generation` 为记录序号，`x` 和 `y` 的 `minimum`、`center`、`maximum` 是有效记录中的原始 ADC 值。收到 `A2 03` 后记录这些值，断电重启后应读到同一组值。

## CAN 配置

| 接口与通路 | 控制器和引脚（RX / TX） | 阶段 | 波特率 | 预分频 / BS1 / BS2 / SJW | 实际采样点 |
| --- | --- | --- | --- | --- | --- |
| U7，经 U8 | CAN0，PA11 / PA12 | 经典 CAN | 1 Mbps | 3 / 14 / 5 / 1 | 75.00% |
| U5，经 U9 | CAN1，PB12 / PB13 | ISO CAN FD 仲裁段 | 1 Mbps | 1 / 44 / 15 / 1 | 75.00% |
| U5，经 U9 | CAN1，PB12 / PB13 | ISO CAN FD 数据段 | 5 Mbps | 1 / 9 / 2 / 2 | 83.33% |

U5 的仲裁段采样点设为 75%，与 EtherCAT 8CAN 网关的默认配置一致。更换主机时请核对两端的仲裁段采样点，确保在 BRS 位同步切换速率。

ENCOS V1.14 手册 §7.1 给经典 CAN 的采样点为 76.5%，给 CAN FD + BRS 列出的采样点为 88.2%。两路 CAN 使用 60 MHz 的 APB1 时钟。CAN1 的 5 Mbps 数据段每位有 12 个时间量子，采样后的位段和 SJW 均为 2 TQ（约 33.3 ns），发送延迟补偿偏移为 10 个 CAN 时钟周期。CAN1 在初始化模式下启用 FD，配置两段位时序、发送延迟补偿和过滤器，随后等待硬件进入正常模式。Keil Watch 中的 `g_can1_init_stage` 为 `1` 表示等待进入初始化模式，为 `2` 表示等待总线同步，为 `3` 表示已进入正常模式，此时 `g_can1_init_status` 为 `1`。CAN0 初始化结果可查看 `g_can0_init_status`。

## ENCOS 电机反馈

U7 连接使用经典 CAN 1 Mbps 问答模式的 ENCOS 电机。总线接 U7 的第 3 脚 CAN_H、第 4 脚 CAN_L，并接共地。U7 第 2 脚为 +12 V，电机按其额定规格独立供电。板上 R35 已接入 120 Ω 终端电阻。

CAN0 的发送地址和接收过滤器固定为标准 ID `0x003`。U5 电机透传在 `基准 + 1` 双向原样转发 DLC 和数据区。默认基准下，向 `0x301` 单发 `E1 01`，电机正常时同一 ID 应返回以 `A0 01` 开头的 6 字节位置应答。可在 Keil Watch 查看 `g_canfd_base_id` 确认当前基准。

透传地址不能单独设置。U5 只接收基准 ID 和基准 ID 加一的帧，不转发发往 `0x7FF` 的电机改址广播。需要调整主机侧地址时，请修改手柄基准 ID。例如基准从 `0x300` 改为 `0x320`，透传地址随之从 `0x301` 变为 `0x321`，U7 电机仍须使用 `0x003`。

| Keil Watch 表达式 | 含义 |
| --- | --- |
| `g_encos_motor.rx_frames` | CAN0 收到的 `0x003` 标准数据帧数 |
| `g_encos_motor.tx_acked` | 获得总线 ACK 的发送帧数 |
| `g_encos_motor.can_last_error` | CAN0 最近一次采样到的错误号，3 表示 ACK 错误 |

## 时钟和下载

- X1 是 8 MHz 无源晶振，接 PD0/PD1。沿用 `SystemInit` 的 HXTAL 路径，8 MHz ÷ 2 × 10 ÷ 10 × 30 得到 120 MHz。SYSCLK、AHB、APB2 为 120 MHz，APB1 和 CAN 为 60 MHz，ADC0 为 APB2 ÷ 8，即 15 MHz。SysTick 每 1 ms 计时。
- H1 的 1–4 脚依次为 SWDIO（PA13）、SWCLK（PA14）、3.3 V 目标电压参考和 GND。当前工作区的 Keil 配置使用 CMSIS-DAP 和 SWD，下载时选择扇区擦除、编程、校验和 Reset and Run。烧录后的硬件复位需要接通探针 RESET 与板上 NRST。
- BOOT0 由 R3 下拉，使用片内 Flash 启动。Keil 下载算法为 `GD32C11x.FLM`，Flash 为 `0x08000000` 起 128 KiB，SRAM 为 `0x20000000` 起 32 KiB。选择 **Flash → Download** 烧录。
- Keil IROM 链接区域为 124 KiB。`0x0801F000`、`0x0801F400` 两个 1 KiB 页交替保存 CAN FD 基准 ID。Flash 无有效地址记录时使用 `0x300`。主控在当前基准 ID 发送 `03` 改址，手柄用旧 ID 发送 `A3` 保存成功回执后立即启用新地址。 [对接协议](CANFD_PROTOCOL.md)

校准和基准 ID 各有一页当前有效页和一页备用页。摇杆上报关闭或暂停期间，两路 CAN 连续空闲 50 ms 且收发队列为空时，固件每次只检查一页备用页，有旧数据时提前擦除。正式提交前再次检查整页，未擦空时先擦除一次，再写入和校验新记录。

## 联调检查

上电后在当前基准 ID 发送 `01`，通过连续收到的 `A1` 帧确认上报已启动。校准时观察原始 X、Y，提交后保持最后一次读数。收到 `A2 03` 后等待 2 秒，以恢复上报的首帧正常坐标替换原始值。若上电后尚未开启上报，需先发送 `01` 才能看到正常坐标。

配置依据为工作区原理图第 2 页、ENCOS V1.14 手册 §7.1、§9.1.4、§9.3、§10.2、§10.5、[GD32C113 数据手册](https://www.gd32mcu.com/data/documents/datasheet/GD32C113xx_Datasheet_Rev1.3.pdf)和 [GD32C11x 用户手册](https://www.gd32mcu.com/data/documents/userManual/GD32C11x_User_Manual_Rev1.4.pdf)。
