# 3D打印小螃蟹换热端扩展板
嘉立创开源广场开源 [https://oshwhub.com/cxg01/project_cjhtauiq](https://oshwhub.com/cxg01/project_cjhtauiq)

# spi_stc_io 使用说明

`spi_stc_io` 是一个基于 **STC32G8K64** 的 SPI 非实时 IO 扩展模块。Klipper MCU 通过 SPI 与板载 STC32G8K64 通信，STC32G 作为**纯数据转发器**，用 4 个硬件串口 + 引脚复用实现 10 路单线串口通道，每通道挂一个分立 STC8H 小板负责 12 路 IO（8 真 IO + LED/WS2812 虚拟槽）。STC32G 只暂存收发数据，IO / 上拉 / PWM / ADC 的实际执行都在 STC8H 小板上。

> 适用场景：风扇、LED、舵机、断料检测、按钮、门开关、腔体温度等慢变量 ADC；`digital_out` 也可用于 bang-bang 加热器（带主机侧看门狗，见后文）。  
> 禁止场景：`endstop`、急停等需要 MCU 实时响应的功能；走 `pwm` 类型的 PID 加热器（`pwm` 类型不接受 `maximum_mcu_duration`）。

**安装**：全部功能（含 `[spi_stc_io_led]` / `[spi_stc_io_button]` / `[spi_stc_io_filament_sensor]` 卫星节）合并为单文件 `spi_stc_io.py`，复制到 `klippy/extras/` 即可。卫星节无独立模块文件（Klipper 对无对应文件的配置节静默跳过，由本模块经 `get_prefix_sections` 统一扫描创建，与 `display.py` 读 `[display_data]` 同机制），**须放在对应 `[spi_stc_io <名称>]` 节之后**（按钮/断料传感器在配置期解析引脚）。

## 硬件拓扑

```text
Klipper 上位机 ──USB──> Klipper MCU ──SPI──> 板载 STC32G8K64 (纯转发)
                                              ├── 本地 P0 (P2.0-P2.7, 板载自检/LED)
                                              ├──单线串口 P1──> STC8H 小板 (串口1通道4, 12 IO)
                                              ├──单线串口 P2──> STC8H 小板 (串口1通道2, 12 IO)
                                              ├── ...
                                              └──单线串口 P10──> STC8H 小板 (串口1通道1, 12 IO)
```

STC32G 用 4 个硬件串口的引脚复用实现 10 路单线通道：UART1 有 4 路复用、其余 3 个 UART 各 2 路复用（4+2+2+2=10）。P0 为 STC32G 本机本地节点（不经 UART，直接操作 P2）。串口采用 DMA 发送，主循环轮询，单总线请求/应答模式与 STC8H 小板通信。

## 引脚命名

11 组 × 12 = **132 个 IO**，通道号 = P 号 = SPI CH 字节：

| 引脚组 | 范围 | 通道 | 物理来源 |
| --- | --- | --- | --- |
| `P0` | `P0.0` ~ `P0.7` | CH0 | STC32G 本机 (P2.0-P2.7, 本地软件 PWM, 无 ADC) |
| `P1` | `P1.0` ~ `P1.11` | CH1 | 串口1通道4 |
| `P2` | `P2.0` ~ `P2.11` | CH2 | 串口1通道2 |
| `P3` | `P3.0` ~ `P3.11` | CH3 | 串口3通道1 |
| `P4` | `P4.0` ~ `P4.11` | CH4 | 串口4通道1 |
| `P5` | `P5.0` ~ `P5.11` | CH5 | 串口2通道1 |
| `P6` | `P6.0` ~ `P6.11` | CH6 | 串口1通道3 |
| `P7` | `P7.0` ~ `P7.11` | CH7 | 串口2通道2 |
| `P8` | `P8.0` ~ `P8.11` | CH8 | 串口4通道2 |
| `P9` | `P9.0` ~ `P9.11` | CH9 | 串口3通道2 |
| `P10` | `P10.0` ~ `P10.11` | CH10 | 串口1通道1 |

引脚名格式 `P<通道>.<引脚号>`：通道号 0..10 直接作为 SPI CH 字节（P0=本机本地，不经 UART；P1..P10 经 UART 转发到 STC8H 小板）。引脚号 0..11。

在 Klipper 配置中引用引脚时，使用芯片名前缀：

```ini
spi_stc_io_<配置名>:<引脚名>
```

例如：

```ini
spi_stc_io_exp:P3.7
spi_stc_io_exp:P1.2
spi_stc_io_exp:P10.5
```

## 配置方式

### 基本配置

```ini
[spi_stc_io exp]
cs_pin: PA4
#spi_bus:
#spi_software_sclk_pin:
#spi_software_mosi_pin:
#spi_software_miso_pin:
#spi_speed: 1000000
#spi_mode: 3
#poll_period: 0.05
#adc_poll_period: 0.1
#adc_max: 4095
#pwm_period_unit: 0.000001
```

参数说明：

- `cs_pin`：SPI 片选引脚，写法遵循 Klipper SPI 设备配置方式。
- `spi_bus` / `spi_software_*`：按实际硬件选择硬件 SPI 或软件 SPI。
- `spi_speed`：SPI 时钟，默认 `1000000`（1 MHz）。STC32G 固件在 SPI 中断里解析 2 字节地址并回填 SPDAT，确认稳定后可通过该参数逐步提高。
- `spi_mode`：SPI 模式，默认 `3`（与 STC32G 从机固件 SPCTL=0x4F 的 Mode 3 一致，MSB first）。Mode 3 (CPHA=1) 下从机在前沿换 MISO、主机在后沿采样，时序干净无 1-bit 漂移；旧 Mode 0 (CPHA=0) 的 `spi_miso_shift` 位移补偿已随 Mode 3 弃用。
- `poll_period`：数字输入轮询周期，默认 `0.05` 秒，范围 `0.005` ~ `1.0`。
- `adc_poll_period`：ADC 轮询周期，默认 `0.1` 秒，范围 `0.05` ~ `2.0`。
- `adc_max`：ADC 满量程，默认 `4095`（STC8H 12-bit ADC）。
- `pwm_period_unit`：F0[n] (PWM_PERIOD) 寄存器的单位（秒），默认 `0.0001`（100 µs，与 STC8H 小板 Timer1 时基及 STC32G 本机软件 PWM 的 100 µs tick 一致）。16 位 → 覆盖约 0.15 Hz ~ 10 kHz，满足风扇/LED/舵机；**不支持**加热器那种 <0.15 Hz 的低频。每引脚独立，同一通道各引脚可设不同周期。

### 使用示例

```ini
# 普通数字输出
[output_pin led]
pin: spi_stc_io_exp:P10.3

# 风扇 (硬件 PWM, STC8H 小板执行)
[fan]
pin: spi_stc_io_exp:P2.5

# 断料检测 (轮询数字输入, 须用本模块节名, 原生 [filament_switch_sensor] 不支持扩展板引脚)
[spi_stc_io_filament_sensor fsensor]
switch_pin: ^spi_stc_io_exp:P6.2
# pause_on_runout / runout_gcode / insert_gcode / event_delay / pause_delay /
# debounce_delay 可选, 语义与 [filament_switch_sensor] 一致

# 按钮 (触发 gcode, 语义与 [gcode_button] 一致)
[spi_stc_io_button my_btn]
pin: ^spi_stc_io_exp:P1.2
press_gcode: ...
# release_gcode / debounce_delay 可选

# ADC (主机轮询, 所有引脚支持; 可用于加热器温度传感器)
[extruder]
sensor_pin: spi_stc_io_exp:P10.1
sensor_type: ATC Semitec 104GT-2
# ...

# 或腔体温度等慢变量
[temperature_sensor chamber]
sensor_pin: spi_stc_io_exp:P2.2
sensor_type: ...
```

### WS2812（`[spi_stc_io_led]` + 通用 `SET_LED`）

每个远端 STC8H 小板通道一条 WS2812。颜色集中 `PIN_9`：`F0[9]`=pwm_period[9]（高字节 R、低字节 G），`F1[9]`=pwm_duty[9]（=B）；`PIN_9` 为虚拟槽（`PIN_VALID_MASK` 外），不能当标准 `pwm` 引脚配，须经 `[spi_stc_io_led]` 配置节（复用 Klipper 通用 `LEDHelper`，接口与 `[neopixel]` 一致）：

```ini
[spi_stc_io_led my_led]
expander: exp            # 对应 [spi_stc_io exp] 的配置名
channel: P10             # WS2812 所在小板通道 (P1..P10; P0 本地节点无 WS2812)
#initial_RED: 0.         # 启动初始色 (0.~1. 浮点, 默认全 0 = 熄灭)
#initial_GREEN: 0.
#initial_BLUE: 0.
```

之后用 Klipper 标准 `SET_LED` 控制（颜色值为 `0.`~`1.` 浮点，与 `[neopixel]` 一致）：

```
SET_LED LED=my_led RED=0.047 GREEN=0.161 BLUE=0.8
```

也支持 `INDEX`/`TRANSMIT`/`SYNC` 参数与 `SET_LED_TEMPLATE`（均由 `LEDHelper` 提供；`WHITE` 本硬件无对应，忽略）。主机把浮点色转 0..255 字节，经 `SPIStcIO.set_ws2812_rgb` 下发：`set_bits` 安全置 `PWM_EN bit9`（`REG 0x05 bit9`），不清加热棒 `bit0` / 风扇 `bit4` 的 PWM 位，仅首次置位才发 `FT_PWM_CFG`（幂等）；一次 32-bit 写 `F0[9]`(R/G)+`F1[9]`(B)，从机侧各触发一次 `ws2812_update()` bit-bang，GRB 重排序由从机处理。

**启动自动熄灭**：WS2812 自锁存，klippy 重启后小板仍显示上次颜色（小板/STC32G 不随 klippy 重启）。`[spi_stc_io_led]` 在 connect 时经 `enable_ws2812` 把 `PWM_EN bit9 + F0[9]=F1[9]=0` 预置进该通道（并标记通道已使用），随全量下发触发一次黑帧 `rgb_write` 把 LED 复位为灭，再推 `initial_*` 初始色（默认黑，与 Klipper `[neopixel]` 启动默认灭一致）。只有配了 `[spi_stc_io_led]` 的通道才预置（无条件预置会让空通道被使能轮询，见下）。
## 端口操作策略

本模块按寄存器类型区分操作粒度:

- **普通 IO(DIR / DATA / PULLUP / INPUT)= 整端口操作**。这些是 12 位整端口寄存器(bits 0-11),一个通道的 12 个引脚共享一个寄存器。
- **PWM(F0[n]=PWM_PERIOD / F1[n]=PWM_DUTY)与 ADC(F0[n]=ADC_VAL)= 单引脚操作**。每引脚 2 个 16 位字段(`0x07+n`=F0、`0x13+n`=F1),按单引脚读写,不做整端口合并。

### 普通 IO 的整端口优化

- **配置阶段(DIR/PULLUP 设置)**:各引脚的 `__init__` 只改缓存位,`handle_connect` 统一把每个端口的 DIR/PULLUP/PWM_EN/ADC_EN 各发**一次**整端口写,同端口多引脚自动合并。
- **运行期 DATA 写**:`set_digital` 仅在缓存值**真的变化**时才发整端口 SPI,值未变则跳过。
- **轮询读(INPUT)**:`_input_poll_event` 按通道循环,每通道每周期只读**一次** 12 位 INPUT,同端口所有输入引脚共享这次读;本周期内不重复读。

### 普通 IO 整端口 API

自定义模块可通过 expander 对象直接整端口操作(绕过单引脚 RMW,用于需原子地同时翻转多个引脚的场景):

```python
exp = printer.lookup_object("spi_stc_io exp")
exp.set_port_dir(3, 0x00FF, print_time)     # CH3: bits 0-7 输入, bits 8-11 输出
exp.set_port_data(3, 0x00FF, print_time)    # CH3: 一次置 bits 0-7 为高
exp.set_port_pullup(3, 0x0F00, print_time)  # CH3: bits 8-11 上拉
value, status = exp.read_port(3)            # CH3: 读 12 位 INPUT, 返回 (value, status)
# print_time 为 None 时立即下发 (connect 之后用)
```

### PWM / ADC

- **PWM**:`set_pwm` 每次调用都发送该引脚的 `F1[n]`(=PWM_DUTY, 以 period tick 为单位 0..period, 与固件 counter 同单位; 单引脚, 不做值变化去重);`cycle_time` 变更时另发该引脚的 `F0[n]`(=PWM_PERIOD, 单引脚, 每引脚独立周期)。
- **ADC**:`_adc_poll_event` 按 `adc_poll_period` 轮询,逐引脚读 `F0[n]`(=ADC_VAL,单引脚)。



| 类型 | 支持引脚 | 说明 |
| --- | --- | --- |
| `digital_out` | 8 真 IO (PIN_0,2..8) | DIR=0 输出，写 DATA 寄存器位。**允许 `maximum_mcu_duration`**（可用于加热器等），由主机侧看门狗提供超时关断 |
| `digital_in` | 8 真 IO (PIN_0,2..8) | DIR=1 输入，主机轮询 INPUT 寄存器，可配内部上拉。**不可用于 endstop** |
| `pwm` | 8 真 IO (PIN_0,2..8) | 软件 PWM（STC8H Timer1，取消分区，任一真 IO 可用），须 `hardware_pwm: true`。占空比 0..period（tick，与 PWM_PERIOD 同单位），周期写 `F0[n]`（n=0..11，每引脚独立周期）。**不允许 `maximum_mcu_duration`**（Klipper 加热器走 pwm 类型，故本类型不可用于加热器）。本地 P0 节点豁免，可用 PIN_0..7（P2.0-7，本地软件 PWM） |
| `adc` | 8 真 IO (PIN_0,2..8) | 12-bit，主机轮询 ADC_VAL（取消分区，任一真 IO 可用）。引脚到 STC8H ADC 通道的映射由小板固件负责。**可用于加热器温度传感器**（extruder / heater_bed 的 sensor_pin），由主机侧范围检查提供越界停机保护（见下文）。本地 P0 节点无 ADC |

## digital_out 加热器与主机侧看门狗

`digital_out` 允许配置 `maximum_mcu_duration`（即 Klipper 的 `max_duration`），可用于 bang-bang 加热器或带最大开闸时长的输出引脚。由于本扩展器链路没有 MCU 固件级的看门狗（真实 MCU 引脚的 `max_duration` 由 MCU 固件定时器在主机停发时关断，而本扩展器的 `set_digital` 只是 SPI 即发即忘，MCU 固件不跟踪扩展器状态），模块在主机侧实现了一个看门狗：

- 每次 `set_digital` / `set_pwm(0/1)` 调用都把看门狗重置到 `print_time + max_duration`。
- 若超过 `max_duration` 未收到新的 `set_digital`，看门狗触发：强制将该引脚关断到 OFF（尊重 invert 配置），并记一条 WARNING 日志（每次失联只记一次，主机恢复发命令后允许下次再记）。
- 主机恢复发命令时看门狗自动重新计时。

> **注意**：该看门狗是**主机侧**的，只能保护主机卡死（Klipper 进程挂起/调度阻塞）。它**不能**保护 MCU↔STC32G 的 SPI 链路掉线——那由 STC32G 固件侧的 `spi_watchdog_check` 兜底（2s 无 SPI 事务则把所有通道 `DATA` 寄存器清零并标脏转发给小板，加热器关断）。即便如此仍建议加热器配独立硬件过温/熔断保护做最终防线。

## ADC 用于加热器温度传感器

`adc` 引脚**可用于** extruder / heater_bed 的 `sensor_pin`（热敏/PT100 等通过 `adc_temperature` 读取）。由于本扩展器没有 MCU 固件级的 ADC 范围检查（真实 MCU 的 `range_check_count` 由 MCU 固件在 ADC 越界时 `force_local_shutdown`），模块在主机侧复刻了该行为：

- 加热器温度传感器会调用 `setup_adc_sample(..., range_check_count=N)`（`adc_temperature.py` 默认 `N=4`）。
- 主机轮询 ADC 时，若采样值越界（超出 `minval..maxval` 对应的 ADC 范围），连续累计 `range_check_count` 次，主机 `invoke_async_shutdown` 关停整个打印机（含加热器）。
- SPI 读 ADC 失败（链路异常）也计入故障计数，同样可触发停机。
- 采样值回到范围内时故障计数复位。

### 安全边界

- 主机侧范围检查**只能**保护"主机仍在运行"的情况（采样到了越界值或读失败）。
- 它**不能**保护"采样值看似正常但实际传感器已失效"的隐蔽故障，也不能替代独立硬件过温保护。
- 若 MCU↔STC32G 链路掉线：ADC 读失败会按 `range_check_count` 次后停机，但停机生效前加热器仍可能继续加热；建议加热器 `digital_out` 引脚同时配 `maximum_mcu_duration` 看门狗兜底。
- ADC 轮询周期 `adc_poll_period`（默认 0.1s）即温度刷新粒度，影响 PID 调参；过短会增加 SPI 总线负载，过长会降低温度异常响应速度。



## G-code 调试命令

连接后自动注册（所有 `spi_stc_io` 实例共用）：

### `STC_IO_READ`

读取某通道方向/输出/输入寄存器状态。

```
STC_IO_READ EXPANDER=exp CHANNEL=P1 [REG=INPUT|DATA|DIR|...] [PIN=7|ALL]
```

- `CHANNEL`：`P0`..`P10` 或 `0`..`10`。
- `REG`：选择打印哪些 16 位寄存器，默认 `INPUT`，可用 `|` 组合多个。可取：
  - `INPUT`：输入寄存器 `0x04`（只读，输出脚被固件跳过故恒 0）。
  - `DATA`：输出数据寄存器 `0x02`（即 `SET_PIN` 写入的主控影子缓存）。
  - `DIR`：方向寄存器 `0x01`（`bit=1` 输入，`bit=0` 输出）。
  - 组合如 `DIR|DATA|INPUT` 一条命令看全：方向 + 输出缓存 + 输入状态，避免把输出脚误当输入读而困惑。
- `PIN`：`0`~`15` 或 `ALL`（默认）。

单寄存器模式每脚一行无前缀（`P1.7: HIGH`；`DIR` 用 `IN`/`OUT`）；多寄存器模式并排带前缀，例如 `REG=DIR|DATA|INPUT` 时 `P1.7: DIR=OUT DATA=HIGH INPUT=LOW`：输出脚的 DATA 反映你写入的值，INPUT 因输出脚被跳过恒为 LOW（属正常，非故障）。

### `STC_IO_READ_RAW`

读取原始 SPI 返回字节，用于排查时序。

```
STC_IO_READ_RAW EXPANDER=exp CHANNEL=P1 REG=0x04 COUNT=6
```

- `REG`：寄存器类型（hex，如 `0x04`=INPUT）。
- `COUNT`：事务字节数，默认 `6`，范围 `3`~`8`。

### `STC_IO_REG_TEST`

写一个寄存器并读回，验证链路。

```
STC_IO_REG_TEST EXPANDER=exp CHANNEL=P1 REG=0x02 VALUE=0x00FF
```

### `STC_IO_SPI_TEST`

检测 Klipper MCU 与 STC32G 的 SPI 通信是否正常。使用 STC32G 本地端口 P0（CH0 / P2.0–P2.7）做写后读回，**不依赖 STC8H 小板**，是验证 SPI 主链路的第一步。

```
STC_IO_SPI_TEST [EXPANDER=<名称>] [PIN=<0..7>] [TOGGLE=0|1]
```

- `EXPANDER`：扩展器名称；仅一个实例时可省略。
- `PIN`：`0`~`7`，默认 `1`。选择 P0 哪一位做翻转，便于观察板载 LED。
- `TOGGLE`：默认 `1`。`1` = 把该位拉低 0.25s 再拉高 0.25s；`0` = 只做寄存器读写，不翻转电平。

流程：读 P0 原值 → 写入 DIR / PULLUP / 两组 DATA 测试花样并立即读回比对 →（`TOGGLE=1` 时）翻转 `PIN` → 恢复原值。任一读写不符或 STATUS 非零即判 `FAIL` 并报错；全部通过回显 `SPI TEST PASS`。


### `STC_IO_PERF`

读取 STC32G 主循环性能指标：`maxLoopTime`（单次最大循环间隔，us，越小主循环越没被卡住）与 `loopCount`（累计循环次数），并据两次调用差值算主循环频率。

```
STC_IO_PERF [EXPANDER=<名称>]
```

经 SPI 诊断 reg `0x20`(MAXLOOP_LO) / `0x22`(LOOPCNT_LO) 各一次 **32-bit 读**（固件全局变量，不占各通道 regs 表，通道无关），LO+HI 原子取值（消除分读间计数被更新的竞态）。**读 `0x20` 触发固件清零 `maxLoopTime`**（max-reset：下次报的是清零后重新累积的峰值）；`loopCount` 累计不清零。用本地节点 `P0`(CH0) 作通道，不触发远端小板通信。首次调用无频率（需上次记录），第二次起报 Hz / us-per-loop。

### `STC_IO_ADC_EN`

使能/停用某通道某引脚的 ADC，**无需在 Klipper 配置里定义 `adc` 引脚**。

```
STC_IO_ADC_EN [EXPANDER=<名称>] CHANNEL=P10 PIN=1 [ENABLE=0|1]
```

- `PIN`：`0`~`11`。
- `ENABLE`：`1`=使能（默认），`0`=停用。

置位/清零 `ADC_EN` 对应位，经 `FT_ADC_CFG` 下发小板。写 `ADC_EN` 即标记该通道 `enabled`，主控默认 `FT_POLL` 会把从机 `adc_val` 拉回影子，之后 `STC_IO_ADC` 可读。绕过 Klipper `adc` 引脚能力检查（如喷头板 `PIN_1`=NTC 不在 `ADC_CAPABLE_PINS`）。非 ADC 硬件脚使能后读值为 0（从机跳过采样），无害。

### `STC_IO_ADC`

读取某通道某引脚的 ADC 值（12-bit，0..4095）。

```
STC_IO_ADC [EXPANDER=<名称>] CHANNEL=P10 PIN=1
```

读 `F0[pin]`=pwm_period[pin]（ADC 模式脚即 `ADC_VAL`），取低 12 位。前提是该脚已用 `STC_IO_ADC_EN` 使能，否则读到 0。ADC 是轮询的（非实时），不可做 endstop。

### `STC_IO_STATS`

读取每通道链路可靠性统计：**发包总量 / 发送错误 / 接受错误 / 丢包率**，用于判断数据传输可靠性。

```
STC_IO_STATS [EXPANDER=<名称>] [CHANNEL=<P0..P10|0..10>]
```

经**两次 32-bit SPI 读** `0x25` + `0x26` 取 STC32G 每通道三项计数（存于 STC32G 独立数组，**不占各通道引脚槽位**）：

| reg | 类型 | 含义 |
| --- | --- | --- |
| `0x25` TX_TOTAL_LO | 32-bit 读 | 发包总量（`ch_tx_total`）：主控向该通道小板累计发送的请求帧数。**bit31 = 断链镜像**（与 `STATUS_LINK_LOST` 同源）；16-bit 读返 0。 |
| `0x26` LOSS | 32-bit 读 | **发送/接受错误计数打包**：v0 = 发送错误（`ch_tx_loss`，主机->小板丢包 = 小板 `tx_err_count`，`FT_POLL` 末尾 2B 回传）；v1 = 接受错误（`ch_rx_loss`，小板->主机丢包 = 应答超时 + CRC 错）。16-bit 读返 0。 |

- 指定 `CHANNEL` 读单通道；省略则列出远端小板（P1..P10，跳过本地 P0 无小板；也跳过从未使用的空通道）。
- **只有已使用的通道会被使能轮询**（配置了引脚 / `[spi_stc_io_led]` / 运行期写过寄存器的通道）。固件侧"写寄存器即 enabled"，若主机把所有通道的默认寄存器都推下去，没插小板的空通道也会被轮询、每轮 2ms 超时记断链 + rx_loss 100%（纯噪声计数）。主机 `_push_all_registers` 按"已使用通道"过滤，空通道不发包、不出现在本命令默认列表。
- 丢包率 = 丢包数 / 发包总量 ×100%（发包总量为 0 时显示 `-`）。
- 断链期间（`bit31=1`）：发送错误为末次成功 POLL 的快照（陈旧），接受错误随每笔失败应答持续累积。
- 计数在 STC32G 重启（`channels_init`）时清零，运行期不可经命令清零。
- 本地 P0 不经 UART、无小板，三项恒 0（命令跳过 P0）。

## SPI 寄存器协议

STC32G 为 SPI 从机（Mode 0，MSB first）。采用 **2 字节寄存器地址** `[CH, REG_TYPE]`。`REG_TYPE` 字节编码：`bit7`=读（`0x80`）、`bit6`=32-bit 事务（`0x40`，见下）、`bits0-5`=reg_type（`0x3F`）。

```
16-bit 写 (4 字节): [CH, REG_TYPE & 0x3F,           DATA_H, DATA_L]
16-bit 读 (6 字节): [CH, REG_TYPE | 0x80,           0,0,0,0]
   返回:             [dummy, dummy, STATUS, DATA_H, DATA_L, filler]
   解码:             STATUS = resp[2]; value = (resp[3]<<8)|resp[4]

32-bit 写 (6 字节): [CH, 0x40 | REG_TYPE & 0x3F,     D0H, D0L, D1H, D1L]
32-bit 读 (8 字节): [CH, 0xC0 | REG_TYPE,           0,0,0,0,0,0]
   返回:             [dummy, dummy, STATUS, D0H, D0L, D1H, D1L, filler]
   解码:             STATUS = resp[2]; v0 = (resp[3]<<8)|resp[4]; v1 = (resp[5]<<8)|resp[6]
```

**32-bit 写**仅对 `REG_PIN_F0_BASE+n`（`0x07+n`，n=0..11）有效：`D0`→`F0[n]`（PWM_PERIOD / R·G）、`D1`→`F1[n]`（PWM_DUTY / B）。一次写完 PWM 引脚的 period+duty，或 RGB 的 R/G+B（pin 9）。`F1[n]` 寄存器索引 = `reg_type + 12`（`F1_BASE - F0_BASE = 12`）。**32-bit 读**还支持诊断 LO 寄存器一次取 32-bit 计数：`MAXLOOP_LO`(0x20) 返回 `maxLoopTime` 低/高 16 位并清零（max-reset）；`LOOPCNT_LO`(0x22) 返回 `loopCount` 低/高 16 位（不清零）。原子读消除 LO/HI 分读间计数被更新的竞态。其它 reg_type：32-bit 写忽略，32-bit 读返回 0。

> **版本同步**：32-bit 事务（`bit6`）需 Klipper 主机驱动与 STC32G 固件**同时更新**。旧固件 `REG_TYPE` mask 为 `0x7F`，会把 `bit6` 当成 reg_type 高位，且按 4 字节写解析，导致后续字节被当作下一事务的 CH/REG → 全链路字节错位。烧录时务必两侧一起更新。

`STATUS` 位：`bit0` = 本通道 STC8H 小板失联（单总线无响应）；`bit1` = STC32G 刚重启（`boot_sync_flag!=0`，全局位，每帧 STATUS 捎带，见下文「STC32G 重启自动恢复」）；`bit7` = STC32G SPI 写队列溢出。

| REG_TYPE | 名称 | 读写 | 含义 |
| --- | --- | --- | --- |
| `0x01` | DIR | RW | bits 0-11，1=输入，0=输出 |
| `0x02` | DATA | RW | bits 0-11，数字输出电平 |
| `0x03` | PULLUP | RW | bits 0-11，上拉使能 |
| `0x04` | INPUT | RO | bits 0-11，输入引脚实时电平（轮询读回） |
| `0x05` | PWM_EN | RW | bits 0-11（取消分区，任一真 IO 可 PWM；bit9=WS2812 触发） |
| `0x06` | ADC_EN | RW | bits 0-11（取消分区，任一真 IO 可 ADC） |
| `0x07+n` | F0[n] | RW/RO | n=0..11：PWM_PERIOD(PWM模式,可写) / ADC_VAL(ADC模式,只读,0..adc_max)。单线帧固定发全 12 个（无 mask）。**F0[9] 复用为 WS2812 颜色 R/G（高/低字节）** |
| `0x13+n` | F1[n] | RW/RO | n=0..11：PWM_DUTY(PWM模式,可写,0..period) / 调试(ADC模式,只读)。单线帧固定发全 12 个。**F1[9] 复用为 WS2812 颜色 B**；F1[11]（PIN_11 未用虚拟槽）不承载诊断计数（丢包数存独立数组 `ch_tx_loss[]`，经 `0x26` 读取） |
| `0x20` | DIAG_MAXLOOP_LO | RO | 固件全局：`maxLoopTime` 峰值。**32-bit 读**返回低/高16位并清零（max-reset）；16-bit 读已废返 0 |
| `0x22` | DIAG_LOOPCNT_LO | RO | 固件全局：`loopCount` 累计。**32-bit 读**返回低/高16位（不清零）；16-bit 读已废返 0 |
| `0x24` | DIAG_BOOT_FLAG | RW | 固件全局：重启握手标志。固件启动置 `0xA5A5`，**主机通过每帧 STATUS `bit1` 捎带检测**（不专读此寄存器），检测后写 `0` 清零并重推全量配置；寄存器本身保留供 `STC_IO_READ_RAW` 调试直读（见下文「STC32G 重启自动恢复」） |
| `0x25` | DIAG_TX_TOTAL_LO | RO | 每通道：发包总量（`ch_tx_total`）。**32-bit 读**返回低/高16位（高16的 bit15=断链镜像）；16-bit 读返 0。见 `STC_IO_STATS` |
| `0x26` | DIAG_LOSS | RO | 每通道：发送/接受错误计数打包。**32-bit 读** v0=发送错误（`ch_tx_loss`=小板 `tx_err_count`，POLL 回传）、v1=接受错误（`ch_rx_loss`=应答超时+CRC错）；16-bit 读返 0 |
| `0x27` | — | — | 未分配 |

`0x20`/`0x22` 为固件全局性能诊断寄存器（`>= REG_TABLE_SIZE`，不占各通道 regs 表，通道无关），`STC_IO_PERF` 经 32-bit 读访问（`0x20` 读后清零 `maxLoopTime`）；`0x21`/`0x23`/`0x27` 未分配（`0x21`/`0x23` 原 HI 高半位并入对应 LO 的 32-bit 读，`0x27` 原拆分丢包数已并入 `0x26` 的 v1）；`0x24` 为重启握手标志（见下文）；`0x25`/`0x26` 为每通道链路可靠性统计（`ch_tx_total`/`ch_tx_loss`/`ch_rx_loss` 独立数组，不经各通道 regs 表/pin 槽位，经 CH 字节寻址），`STC_IO_STATS` 经两次 32-bit 读访问。其余 16 位寄存器大端传输（H 字节在前），标量寄存器仅低 12 位有效。

## SPI 请求合并流程

本节描述**主机侧如何把多个寄存器访问请求合并进单次 SPI 事务**，以省掉每事务的固定开销（Klipper 命令调度 + MCU 往返 + CS 翻转）。合并 = 拼帧 + 切片 + 串行化，配合固件逐帧重入的 SPI ISR，主机侧零改动适配。

### 合并的固件前提：逐帧重入 ISR

STC32G 固件 SPI ISR（`src/stc32g/spi_stc32_io_master.c` 的 `SPI_ISR`）是**线性/逐帧重入**版：

- 每帧 byte0=CH 触发一次 SPI 中断；ISR 内用 `WAIT_BYTE()` 轮询同步收/发完该帧的全部字节（16-bit 写 4B / 16-bit 读 6B / 32-bit 写 6B / 32-bit 读 8B），处理完到 `spi_done` 返回；
- 帧结束 phase 回 0，**下一帧 byte0 重新触发中断**，按 byte1 的 REG（`bit7`=READ、`bit6`=SIZE32）自适应本帧类型。

因此主机把 N 个完整帧拼接进一次长 CS 脉冲（一次 `spi_transfer`/`spi_send`），从机逐帧循环处理，响应也按帧长切片。**零固件改动**即可合并。

> 注：固件早年用 `spi_xact_phase` 状态机版，后演进为线性轮询版（注释"线性版不再用 spi_xact_phase 状态机"）。对外行为一致（每帧 phase 复位），故主机侧注释里"phase 状态机按帧循环"的说法仍成立。

### 切片约束（为什么必须分批）

Klipper 单命令报文上限 `MESSAGE_MAX=64B`（`klippy/msgproto.py`），扣头尾开销后**单条 `spi_send`/`spi_transfer` 的 data ≤ 56B**。拼超长（如全量 11 通道×5 寄存器=220B）会被 `check_packet` 判 `msglen>64` 拒收：连接期致失步（klipper 起不来）；运行期致读超时退化。故批量必须按帧数切片成多条命令：

| 帧类型 | 帧长 | 每批帧数 | 常量 |
| --- | --- | --- | --- |
| 16-bit 写 | 4B | 6 帧 = 24B | `SPI_WRITE_BATCH_REGS = 6` |
| 16-bit 读 | 6B | 4 帧 = 24B | `SPI_READ_BATCH_REGS = 4` |

每批 24B（写 6 帧×4B / 读 4 帧×6B），远低于 56B 上限，是主动缩短下包长度的保守取值（缩短单次 CS 脉冲与单事务字节数，代价是事务数增多）；`spi_stc_io.py:95-101` 的注释有完整推导。

### 四套合并机制

#### 1. 批量写 `_push_all_registers()`

用途：`handle_connect` 初次连接 + STC32G 重启后状态重推（见后文「STC32G 重启自动恢复」）。

做法：遍历 `reg_dict` 缓存，把所有可写标量 16-bit 帧拼成字节流 `[ch, reg&0x7F, DH, DL]`，按 `SPI_WRITE_BATCH_REGS*4=24B` 步长切片，逐片 `spi_send`。只含标量寄存器（DIR/DATA/PULLUP/PWM_EN/ADC_EN）；F0/F1 不进 `reg_dict`（按需走 32-bit 写）。只读寄存器（`_is_readonly`，如 ADC 模式脚的 F0/F1）跳过。

替代了逐个 `send_register` 的 N 次事务，且强制写（不经值变化去重），保证重启后状态完整重推。

#### 2. 批量读 `_read_batch_16()`

用途：`_input_poll_event`（一次读所有有回调通道的 INPUT）、`_adc_poll_event`（一次读所有 ADC 通道的 `F0[n]`）。

做法：把多个 16-bit 读帧 `[ch, reg|READ, 0,0,0,0]` 拼进一次 `spi_transfer`，按 `SPI_READ_BATCH_REGS=4` 切片；响应按 6 字节切片，每帧独立 `_decode_read_response` + `_spi_misaligned` 检测。N 个寄存器 → `ceil(N/4)` 次事务，替代 N 次 `read_register_with_status`。

**错位退化**：某帧 `misaligned=True` 不拖累整批，交回调用方对该帧单帧重读（`read_register_with_status`，内含 `SPI_READ_RETRIES=8` 次重试）。保持 `_read_batch_16` 纯粹，且退化只针对真正错位的帧。

#### 3. 32-bit 配对写 `send_register_32()`

用途：PWM period+duty 同变、RGB R/G+B 一次写。

做法：`F0[n]`+`F1[n]` 配对，6 字节 `[ch, 0x40|reg&0x3F, D0H, D0L, D1H, D1L]` 一次事务（`bit6`=SIZE32 标志），原子且省一次 SPI 事务。ADC 模式脚只读不下发。

调用点：`SPIStcIO_pwm.set_pwm` 在 period+duty 同时变化时走 32-bit 写 `F0[n]+F1[n]`；仅 duty 变化时走 16-bit 写 `F1[n]`。

#### 4. 延迟合并（运行期写）`_defer_write()` / `_flush_deferred_writes()`

用途：运行期单引脚热路径写（`set_digital` / `set_pwm`）合并。改造前每次 `_apply_digital` / `set_pwm` 立即发一帧 `send_register`，短时间内翻转多个引脚 = 多次独立 SPI 事务；现用「第 1 个即时、2~N 合并」策略：单引脚稀疏写零延迟，批量写仅多 1 个事务（第 1 个），N 大时合并率近满。

做法：`_defer_write(key, print_time)` 在无待 flush 项（IDLE）时，**第一个写立即走 `send_register` 即时发**（单引脚零延迟），同时 arm 一个 `WRITE_COALESCE_DELAY=0.001`（1ms）reactor 定时器收集同伴；窗口内后续写只登记进 `_pending_writes`（同 key 取最新 `print_time`）。到点 `_defer_flush_event` -> `_flush_deferred_writes`：取出所有 pending key，按 `reg_dict` **当前最新值**组帧 `[ch, reg&0x7F, DH, DL]`，复用 `SPI_WRITE_BATCH_REGS=6`（24B/批）切片 `spi_send`。即第 1 个引脚即时翻转，2~N 引脚 1ms 内合并下发（同时性由 MCU `reqclock` 保证，不依赖主机下发时机）。

合并语义：
- **单引脚稀疏写** -> 恒为 IDLE 第一个，立即发，零延迟（优化点：消除纯延迟方案对单 fan / 单加热器 / 单 output_pin 的 1ms 延迟代价）。
- **同 key 多次写** -> `reg_dict` 已存最新值，flush 时该 key 只发一帧（取最新值），中间值丢弃。第 1 次若已即时发旧值，flush 发最新值（罕见，多发一次旧值不算错）。
- **不同 key 同窗口** -> 拼帧省事务（N 个引脚 1 次写 -> 1~`ceil(N/6)` 次事务，而非 N 次）。
- **无陈旧值风险**：flush 读 flush 时刻的 `reg_dict`，即便窗口内有即时写（如 32-bit / 整端口）插队改了值，flush 发的是最新值（可能重发同值，但绝不发陈旧值）。

仅 16-bit 路径（DATA / F1 duty）走延迟合并；32-bit 配对写（period+duty / RGB，见机制 3）与整端口原子写（`set_port_*` -> `_send_key` -> `send_register`/`send_register_now`，需原子同时翻转多引脚）仍即时下发。

调用点（3 处热路径，`send_register` -> `_defer_write`）：
- `SPIStcIO_digital_out._apply_digital`：写 `DATA`（bang-bang 加热器 / LED）。
- `SPIStcIO_pwm._apply_digital`：PWM 软开关写 `DATA`。
- `SPIStcIO_pwm.set_pwm`：仅 duty 变化时写 `F1[n]`（period+duty 同变仍走 32-bit 即时）。

`reqclock = max(pending print_time)`：IO 引脚软调度取最大保证不早于任一请求；lookahead 投入的未来 `print_time` 由 MCU `reqclock` 原样尊重，过去的视作 ASAP。`minclock=self._last_clock` 维持与既有写路径一致的串行化锚点。

取消与关停：
- `_push_all_registers()`（连接 / 重启重推）开头调 `_cancel_deferred()`：全量即时下发已覆盖 pending，作废待 flush 项，避免重推后再 flush 重发旧值。
- `klippy:shutdown` 注册 `_flush_deferred_now()`：关停时同步 flush 一次，保留「最后命令值已下发」语义（与改造前即时发等价）；之后 reactor 停调度，加热器关断仍由固件 `spi_watchdog`（2s 无 SPI 清 DATA）兜底。

加热器安全：单引脚（bang-bang 加热器典型）走 IDLE 即时发，零延迟；批量场景后续写 ≤1ms 延迟相对 bang-bang 周期（≥100ms）可忽略。主机侧看门狗（`maximum_mcu_duration`）按 `set_digital` 调用计时而非下发时机，不受影响；shutdown 同步 flush + 固件 2s 兜底，关停语义不退化。

### 串行化：`_ReactorMutex`

所有 `spi_transfer`（读）共用同一 MCU oid 的 `('spi_transfer_response', oid)` 回调槽。若两个读并发（一个在 `spi_transfer` 的 `completion.wait()` 让出 reactor 时，另一定时器/命令的读也启动），后者会覆盖前者的回调槽：前者的响应落到后者手里（错读），且先结束者删除该槽，后结束者 cleanup 时 `del` 抛 `KeyError` → gcode except → `invoke_shutdown` 关停打印。

`spi_xfer()` 是所有 SPI 读的**唯一入口**：先 `acquire()` 互斥锁，再调底层 `_spi.spi_transfer`。锁被占用时通过 `completion.wait()` 让出 reactor（其他定时器/IO 照常调度），被唤醒后重新检查 `_busy`（可能输给另一被唤醒者则重新排队等待）。非重入：持锁者不得再次 `acquire`（死锁）——仅 `spi_xfer` 单一入口持锁，其下只调底层 `_spi.spi_transfer` 不会再回 `acquire`，故无嵌套。

这样心跳 / 输入轮询 / ADC 轮询 / 手动 `STC_IO_*` 命令的批量读全部串行化，杜绝并发踩回调槽。

### 错位检测与重读

SPI 读可能因 SS 毛刺/相位错位导致字节流整体移位。检测与恢复：

- **`_spi_misaligned()` / `_spi_misaligned_32()`**：合法通道（0..10）读到 `STATUS_SPI_ERROR` 不可能（固件仅在 `CH>=NUM_CHANNELS` 时置 `bit7`），命中即错位；filler（16-bit 在 `resp[5]`、32-bit 在 `resp[7]`）固件硬编码 `0x00`，非 0 即错位。二者任一异常即该次读不可信。
- **`_read_with_retry()` / `_read_with_retry_32()`**：单帧读错位自动重读，最多 `SPI_READ_RETRIES=8` 次；耗尽后限频 5s 告警提示查 SS(P1.2) 线噪声/上拉/接线。
- **批量读里单帧错位**只退化该帧单帧重读，不重读整批。

## 单线串口协议（STC32G ↔ STC8H 小板）

可变长子帧（STC32G ↔ STC8H 小板，见 STC32G 固件 `build_req_frame` / STC8H 固件 `process_request`）：

```
请求 (主->从): [0xA5, 0x5A, TYPE, LEN, payload[LEN], CRC8]
应答 (从->主): [0xA5, TYPE, STATUS, payload, CRC8]
CRC8-ATM: 多项式 0x07, 初值 0x00, 覆盖 A5..payload 末字节
```

TYPE 与 payload（取消分区，12 脚统一，固定发全 12 个、无 mask）：

| TYPE | 请求 payload | 应答 payload |
| --- | --- | --- |
| `FT_IO_SYNC` 0x01 | DIR(2)+DATA(2)+PULLUP(2)=6B | INPUT(2) |
| `FT_PWM_CFG` 0x02 | PWM_EN(2,bits0-11)+12×period(24)=26B | 无 |
| `FT_PWM_DUTY` 0x03 | 12×duty(24)=24B（F1[9] 含 WS2812 B；R/G 在 F0[9] 走 FT_PWM_CFG） | 无 |
| `FT_ADC_CFG` 0x04 | ADC_EN(2,bits0-11)=2B | 无 |
| `FT_POLL` 0x05 | 无 | INPUT(2) + 使能位 ADC_VAL(每位2B) + 诊断(2B) |

> WS2812：颜色集中 `PIN_9`——`F0[9]`=pwm_period[9]（高字节 R、低字节 G），`F1[9]`=pwm_duty[9]（=B）；触发 `PWM_EN bit9`。`F0[9]` 随 `FT_PWM_CFG`、`F1[9]` 随 `FT_PWM_DUTY` 下发；由 raw 寄存器写驱动（`REG_PWM_EN` 置 bit9 + `REG_PIN_F0_BASE+9` + `REG_PIN_F1_BASE+9`），`SPIStcIO.set_ws2812_rgb`（`[spi_stc_io_led]`/`SET_LED` 调用）封装此操作（换色一次 32-bit 写（`send_register_now_32` 原子下发 `F0[9]`+`F1[9]`，`set_register` 仅更新缓存不下发），旧方案 `F1[9/10/11]` 需 3 次 SPI 写）。
> `FT_POLL` 应答末尾 2 字节 = 小板累计传输错误次数（主机->小板请求丢包 = 小板 `tx_err_count`），STC32G 存入独立数组 `ch_tx_loss[]`，经 32-bit 读 `0x26` v0 取（`STC_IO_STATS`）。

## STC32G ↔ STC8H 同步机制

STC32G 自身**不实现任何 IO 功能**，只是一个带影子寄存器表的「数据转发器」：下行用 dirty 标志懒转发（变了才发、发成功才清、失败重发），上行用周期 POLL 拉取（小板被动回 INPUT/ADC/错误计数）。两边通过 `channels[ch].regs[]` 影子表解耦--Klipper 只读写影子，小板只执行/上报，STC32G 负责把差异推下去、把状态拉回来。

```
Klipper MCU ──SPI──▶ STC32G (转发器, 影子表 channels[ch].regs[]) ──单线UART──▶ STC8H 小板×10
                       4 个硬件 UART + 引脚复用 = 10 路 (P1..P10), 各自独立状态机并行轮询
                       P0 = 本地节点 (STC32G 自身 4 路风扇, 不经 UART)
```

UART 与通道映射（`uart_ch_list`）：UART1 = P1,P2,P6,P10（4 路）｜UART2 = P5,P7 ｜UART3 = P3,P9 ｜UART4 = P4,P8。4 路并行，各自 round-robin 轮转其挂的通道。

### 下行（Klipper → STC8H）：dirty 标志懒转发

1. Klipper 通过 SPI 写寄存器，STC32G 在 SPI 中断里存入 `channels[ch].regs[]` 并按寄存器类型置 `dirty_mask` 位（`DIRTY_DIR`/`DIRTY_DATA`/`DIRTY_PULLUP`/`DIRTY_PWM_CFG`/`DIRTY_PWM_DUTY`/`DIRTY_ADC_EN`）。**只改缓存，不立即发 UART**。
2. 每个 UART 状态机 round-robin 轮到某通道时，`build_req_frame` 按 dirty 优先级选帧：`IO_SYNC > PWM_CFG > PWM_DUTY > ADC_CFG > POLL`。有配置变更先发变更帧，都没变更且未到 `MAX_POLL_GAP` 则发 `FT_POLL`。
3. **发后不清 dirty**，等 `on_rsp_done` 确认小板 CRC 通过才清对应 dirty 位（失败/超时重发，保证可靠送达）。
4. `MAX_POLL_GAP=8`：连续 8 轮被 dirty 帧占满没发 POLL，强制插一次 `FT_POLL` 刷新 ADC 影子，防「持续改 duty 把 ADC 轮询饿死，host 温度不更新」。

### 上行（STC8H → Klipper）：周期轮询拉取

- 小板自己跑一切：`pwm_scan`（100us 软件定时器）、`adc_avg_update`（1ms 对各 ADC 引脚取平均写入 `adc_val`）、`heater_thermal_tick`（10ms 用 NTC 慢平均判超温/断线，与 ADC 1ms 快平均解耦抗 PWM 耦合尖峰）、`heater_*` 安全保护。**不依赖 STC32G 实时驱动**。
- STC32G 轮询发 `FT_POLL`，小板应答带回 `INPUT`（输入电平）+ 使能位 `ADC_VAL`（采样值）+ 末尾 2 字节错误计数。
- `parse_rsp` 更新 STC32G 侧影子：`regs[REG_INPUT]`、`regs[F0[n]]=ADC_VAL`、`ch_tx_loss[]`（末尾 2B 错误计数，主机->小板丢包）。
- Klipper 的心跳 / 输入轮询 / ADC 轮询再通过 SPI 读这些影子，拿到最新值。**Klipper 从不直接和小板通信**。

### 一次 UART 事务时序

```
IDLE ──(100us 间隔)──▶ 组帧 + 切引脚复用 + TX 切推挽 ──DMA 发──▶ TX_WAIT
   ──(DMA 发完中断)──▶ TX 切高阻 + 武装 RX DMA(清 FIFO 去 TX 回声) ──▶ RX_WAIT
   ──(DMA 收齐 / 2ms 超时)──▶ on_rsp_done(成功清 dirty) / on_rsp_timeout(失联计数)
   ──▶ IDLE (排下一通道)
```

单线半双工的关键：发送时 TX 推挽强驱动，发完切高阻让小板能驱动总线回话；RX DMA 在发送完成后才武装，避免捕获自己的 TX 回声。单事务约 2ms，4 路 UART 并行--UART1（4 通道）满轮一圈约 8ms，2 通道 UART 约 4ms（这也是 ADC 默认轮询 100ms 能容纳很多轮的原因）。

### 可靠性与恢复

- **单帧 CRC 错**：小板回 `STATUS bit0=1`（收到请求但 CRC 错、未执行），STC32G 不清 dirty 下轮重发；小板侧 `tx_err_count++`（主机->小板丢包，`STC_IO_STATS` 的 tx_loss 读取）。
- **小板失联**（连续 `LINK_LOST_THRES=8` 次 2ms 超时）：`link_lost=1`、`INPUT` 清 0。**改发 `FT_ADC_CFG` 短帧探测恢复**（固定 4 字节应答，长度不依赖 `adc_en`）--绝不能发 `FT_POLL`：POLL 应答长度按 master 的 `ADC_EN` 影子算（8+2k 字节），小板复位后 `adc_en=0` 只回 8 字节，DMA 永远收不满 `rx_total` -> 永久 timeout 死锁（`LINK_LOST_REPUSH_TIMEOUT` 兜底与 `adc_en` 重配即绕过此死锁）。恢复后 `on_rsp_done` 检测到 `link_lost`，**强制全量重同步**（标所有 dirty 重推 DIR/DATA/PULLUP/PWM/ADC）。每次应答超时/CRC 错计入 `ch_rx_loss`（小板->主机丢包），`link_lost` 同时镜像到 `ch_tx_total` bit31，均经 `STC_IO_STATS` 读取。
- **STC32G 重启**：见下文「STC32G 重启自动恢复」（`boot_sync_flag` 握手 + Klipper 重推全量配置）。

## 安全限制

- **不可用于 `endstop`**：数字输入是主机轮询，无 MCU 实时通道。
- **`pwm` 类型不可用于加热器**：`pwm` 引脚若设 `maximum_mcu_duration` 会在配置阶段报错（Klipper PID 加热器走 pwm 类型，故无法用本扩展器做 PID 加热器）。
- **`digital_out` 可用于 bang-bang 加热器**：允许 `maximum_mcu_duration`，由主机侧看门狗超时关断（详见上文「digital_out 加热器与主机侧看门狗」）。注意主机侧看门狗不保护 MCU↔STC32G 链路掉线。
- **ADC 可用于加热器温度传感器**：`adc` 引脚可做 extruder / heater_bed 的 `sensor_pin`，由主机侧范围检查在连续越界 `range_check_count` 次时 `invoke_async_shutdown` 停机（详见上文「ADC 用于加热器温度传感器」）。注意主机侧保护不替代独立硬件过温保护。

## STC32G 重启自动恢复

STC32G 任意复位（上电 / 看门狗 / 软件复位）后，固件 `setup()` 把全部通道影子寄存器清成默认（全输入、`enabled=0`、`dirty=0`），自身**不保存也不恢复**任何 IO 状态（EEPROM 配置路为空壳）。主机侧缓存却仍以为各引脚已是目标值，而 `set_digital` 仅在值变化时才下发——若无专门机制，重启前点亮的 LED / 开着的加热器会**静默失效**（主机不重发，引脚一直关着）。

本模块通过**握手标志 `REG_DIAG_BOOT_FLAG`(0x24)** 自动恢复，重启信号搭每帧 SPI 响应的 STATUS `bit1` 捎带，**零额外读开销**：

- 固件每次启动置 `boot_sync_flag = 0xA5A5`；只要该值非 0，固件在每帧读响应的 STATUS 里置 `bit1`（`STATUS_REBOOTED`）。
- 主机在既有的定期读（1s 心跳读 P0 自检口，活动期有事不发自动延后；若有输入/ADC 引脚则 50ms/100ms 轮询）中检查 STATUS `bit1`，**无需为重启专发一次读**。命中即判定 STC32G 刚重启：**先写 `0` 清零固件标志，再重推 `reg_dict` 全量寄存器**（DIR/DATA/PULLUP/PWM_EN/ADC_EN/F0/F1，复用 `handle_connect` 的推送逻辑）。
- 重推后各通道重新 `enabled=1` + `dirty`，STC32G 轮询自然把配置下发到 STC8H 小板；LED / 风扇 / bang-bang 加热 / PWM / ADC 在 ≤1s 内恢复（有输入/ADC 轮询时 ≤100ms）。

**先清后推** + 0.5s 重推冷却保证自愈：若推送期间 STC32G 再次重启，新启动重新置 `0xA5A5`，冷却到期后下次轮询仍能捕获并重推，最终收敛到完整配置（最坏延迟约一个冷却期 0.5s）。

**限制**：

- **检测延迟**：有输入/ADC 引脚时 ≤100ms（轮询），否则 ≤1s（心跳）。期间数字输入轮询可能读到 STC32G 默认 `INPUT=0`，触发一次瞬态"输入变低"回调（如断料传感器假报缺料）；ADC 读到 0 只计 1 次 `range_check` 故障（需连续 4 次才停机），单次重启不致误停机。事件罕见、非危险、可接受。
- 本机制只补 **STC32G -> 主机** 这个方向。主机（Klipper）自身失联仍由固件 `spi_watchdog_check`（2s 无 SPI 则清 DATA，加热器关断）兜底；STC8H 小板掉线由固件 `link_lost` 强制全量重同步兜底。
- 不替代独立硬件过温保护 / 熔断。
