# spi_stc_io 扩展板驱动使用说明

> 项目总览、安装与命令入口见 [README.md](README.md)；换头插件见 [README_stc_toolchanger.md](README_stc_toolchanger.md)。

`spi_stc_io` 是一个基于 **STC32G8K64** 的 SPI 非实时 IO 扩展模块。Klipper MCU 通过 SPI 与板载 STC32G8K64 通信，STC32G 作为**纯数据转发器**，用 4 个硬件串口 + 引脚复用实现 10 路单线串口通道，每通道挂一个分立 STC8H 小板负责 16 路 IO（前 12 路带数据槽位，后 4 路纯 IO；实际物理引脚数由小板决定）。STC32G 只暂存收发数据，IO / 上拉 / PWM / ADC 的实际执行都在 STC8H 小板上。

> 适用场景：风扇、LED、舵机、断料检测、按钮、门开关、腔体温度等慢变量 ADC；加热器（`digital_out` bang-bang 与 `pwm` 数字模式 PID 均可，数字模式经 delta-sigma 调功提供 PID 比例执行权，见后文「加热器」）。  
> 禁止场景：`endstop`、急停等需要 MCU 实时响应的功能；`hardware_pwm: true` 的固件 PWM 模式做加热器（无看门狗且固件不清 PWM_DUTY）。

版本：扩展板驱动 **V1.9.4**（`STC_IO_VERSION` 命令可查询），换头插件 **V1.4.0**（`GET_TOOL_STATUS` 可查看）

本文档只介绍扩展板驱动 `spi_stc_io.py`（配置节 `[spi_stc_io <名称>]`）。它的全部功能（含 `[spi_stc_io_led]` / `[spi_stc_io_button]` / `[spi_stc_io_filament_sensor]` 卫星节）合并为单文件。卫星节无独立模块文件（Klipper 对无对应文件的配置节静默跳过，由本模块经 `get_prefix_sections` 统一扫描创建，与 `display.py` 读 `[display_data]` 同机制），**须放在对应 `[spi_stc_io <名称>]` 节之后**（按钮/断料传感器在配置期解析引脚）。换头插件 `stc_toolchanger.py` 随同一安装脚本装入，说明见 [README_stc_toolchanger.md](README_stc_toolchanger.md)。

## 仓库结构

```
spi_stc_io/
├── klipper/                    # 插件本体 (装到 klippy/extras/)
│   ├── spi_stc_io.py               # 扩展板驱动
│   ├── stc_toolchanger.py          # 换头插件 (与扩展板集成)
│   ├── install.sh                  # 安装脚本 (两个模块一起安装)
│   └── uninstall.sh                # 卸载脚本
├── config/                     # 参考配置
│   ├── printer.cfg                 # [spi_stc_io] 与卫星节的配置示例
│   ├── toolhead_spi_stc_io.cfg     # 工具头外设示例 (WS2812 / 风扇 / 板温 + 热端状态灯 _RGB_* 宏)
│   ├── stc_toolchanger.cfg         # 换头插件配置示例 + T0.. / UNTOOL / M109 等宏
│   ├── stc_toolchanger-test.cfg    # 换头插件的压力测试宏
│   └── moonraker.conf              # Moonraker 自动更新配置
├── tools/
│   └── import_community_modules.py  # CX330换热端插件更新后, 重新导入保留的类
├── test/                       # 冒烟测试 (不依赖打印机)
├── README.md                   # 项目总览 (安装 / 主要命令入口)
├── README_spi_stc_io.md        # 扩展板驱动说明 (本文档)
├── README_stc_toolchanger.md   # 换头插件说明
├── stc32g/                     # STC32G 主控固件源码 (Keil C51 工程)
├── stc8h/                      # STC8H 小板固件源码 (喷头小板 / 风扇扩展板)
└── *.hex                      # 预编译固件 (主控 / 喷头小板 / 风扇扩展板)
```

## 安装

本插件只安装主机端模块，**不修改 Klipper 固件**；STC32G 主控与 STC8H 小板是独立的固件，用仓库根目录的 `.hex` 烧录。

### 方式一：手动安装

```bash
cd ~
git clone https://github.com/chengxg/spi_stc_io.git
# 国内用户: git clone https://gitee.com/chengxiaogang/spi_stc_io.git
cd spi_stc_io
bash ./klipper/install.sh
```

默认安装到 `~/klipper`，klipper 不在默认位置时指定目录：

```bash
bash ./klipper/install.sh /path/to/klipper
```

安装脚本把 `spi_stc_io.py` 和 `stc_toolchanger.py` 以**符号链接**方式放入 `klippy/extras/`（不支持符号链接时
回退为复制）。之前手动复制过的旧文件会自动备份为 `*.bak`。

### 方式二：Moonraker 托管安装（推荐）

先用方式一安装，再把 [config/moonraker.conf](config/moonraker.conf) 的内容追加到
打印机上的 `moonraker.conf`，重启 moonraker：

```ini
[update_manager spi_stc_io]
type: git_repo
# origin: https://gitee.com/chengxiaogang/spi_stc_io.git  # 国内用这个
origin: https://github.com/chengxg/spi_stc_io.git
path: ~/spi_stc_io
install_script: klipper/install.sh
managed_services: klipper
primary_branch: master
```

之后在 Mainsail / Fluidd 的更新页面即可看到本插件，**检查更新、一键升级**，
更新后 Moonraker 自动运行安装脚本并重启 klipper。

> 注意：`primary_branch` 需与仓库默认分支名一致（本仓库为 `master`）。

安装后在 `printer.cfg` 中添加配置并执行 `RESTART`，用 `STC_IO_VERSION` 确认插件
已加载（应显示 `spi_stc_io: V1.9.4`）。配置示例见 [config/printer.cfg](config/printer.cfg)。
启用换头插件时再添加 `[stc_toolchanger]` 配置节和 `T0`、`UNTOOL` 等换头宏，并用 `GET_TOOL_STATUS` 确认
它已加载（应显示 V1.4.0）。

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

11 组 × 16 = **176 个 IO**（每通道前 12 脚带数据槽位支持 PWM/ADC/WS2812，12-15 纯 IO 仅 digital_in/out），通道号 = P 号 = SPI CH 字节：

| 引脚组 | 范围 | 通道 | 物理来源 |
| --- | --- | --- | --- |
| `P0` | `P0.0` ~ `P0.7` | CH0 | STC32G 本机 (P2.0-P2.7, 本地软件 PWM, 无 ADC) |
| `P1` | `P1.0` ~ `P1.15` | CH1 | 串口1通道4 |
| `P2` | `P2.0` ~ `P2.15` | CH2 | 串口1通道2 |
| `P3` | `P3.0` ~ `P3.15` | CH3 | 串口3通道1 |
| `P4` | `P4.0` ~ `P4.15` | CH4 | 串口4通道1 |
| `P5` | `P5.0` ~ `P5.15` | CH5 | 串口2通道1 |
| `P6` | `P6.0` ~ `P6.15` | CH6 | 串口1通道3 |
| `P7` | `P7.0` ~ `P7.15` | CH7 | 串口2通道2 |
| `P8` | `P8.0` ~ `P8.15` | CH8 | 串口4通道2 |
| `P9` | `P9.0` ~ `P9.15` | CH9 | 串口3通道2 |
| `P10` | `P10.0` ~ `P10.15` | CH10 | 串口1通道1 |

引脚 12-15 生效需要小板硬件和固件支持。主机对 12-15 脚配 `pwm`/`adc` 直接配置报错（无 F0/F1 槽位，不拦会与 pin0 的 F1 槽位地址混叠）。

引脚名格式 `P<通道>.<引脚号>`：通道号 0..10 直接作为 SPI CH 字节（P0=本机本地，不经 UART；P1..P10 经 UART 转发到 STC8H 小板）。引脚号 0..15（0-11 带数据槽位，12-15 纯 IO）。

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
#adc_abnormal_delay: 5.0
#adc_max: 4095
#pwm_period_unit: 0.0001
#common_channel: P1
#initial_active_channel:
#link_watchdog_interval: 0.
#watchdog_tool_macro:
#watchdog_open_threshold: 0.998
#watchdog_dock_channels:
#state_repush_interval: 0.
#heater_power_budget: 0.
#heater_powers:
```

参数说明：

- `cs_pin`：SPI 片选引脚，写法遵循 Klipper SPI 设备配置方式。
- `spi_bus` / `spi_software_*`：按实际硬件选择硬件 SPI 或软件 SPI。
- `spi_speed`：SPI 时钟，默认 `1000000`（1 MHz）。STC32G 固件在 SPI 中断里解析 2 字节地址并回填 SPDAT，确认稳定后可通过该参数逐步提高。
- `spi_mode`：SPI 模式，默认 `3`（与 STC32G 从机固件 SPCTL=0x4F 的 Mode 3 一致，MSB first）。Mode 3 (CPHA=1) 下从机在前沿换 MISO、主机在后沿采样，时序干净无 1-bit 漂移。
- `poll_period`：数字输入轮询周期，默认 `0.05` 秒，范围 `0.005` ~ `1.0`。
- `adc_poll_period`：ADC 轮询周期（默认/慢通道周期），默认 `0.1` 秒，范围 `0.05` ~ `2.0`。**分组轮询**：请求更小 `report_time` 的通道（如 `[gcode_button]` analog 的 10ms）按自己的更快周期独立轮询（钳到 ≥0.05s），不拖累其他通道——一个 analog 按钮不会把所有温度传感器的轮询一起加速（SPI 总流量不变）。
- `adc_abnormal_delay`：意外断链（换头之外）时，温度显示沿用最后一次真实读数的时间，默认 `5` 秒，范围 `1` ~ `300`。到期后温度显示改为 -200；加热目标大于 0 的热端按「ADC 用于加热器温度传感器」一节的规则处理。换接窗口内固定为 40 秒，不受此项影响。
- `adc_max`：ADC 满量程，默认 `4095`（STC8H 12-bit ADC）。
- `pwm_period_unit`：F0[n] (PWM_PERIOD) 寄存器的单位（秒），默认 `0.0001`（100 µs，与 STC8H 小板 Timer1 时基及 STC32G 本机软件 PWM 的 100 µs tick 一致）。16 位 → 覆盖约 0.15 Hz ~ 10 kHz，满足风扇/LED/舵机；**不支持**加热器那种 <0.15 Hz 的低频。每引脚独立，同一通道各引脚可设不同周期。
- `common_channel`：多热端工具切换的公共（工具头触点）通道，**可选**，不能是 P0。配置后活动工具的逻辑通道经 `STC_IO_SET_ACTIVE` 映射到该通道，映射由主控固件的路由表执行（主机写 `REG_DIAG_CH_ROUTE`，需固件 V1.8.0 及以上），见「通道映射与挂起」。**不配置 = 全拉线模式**：每个热端独立走线到自己的通道，没有公共通道，插件不做通道映射、空槽自动挂起和看门狗映射同步，见下文「全拉线模式」。
- `initial_active_channel`：klippy 重启后恢复的初始活动工具通道（可选，不能是 P0，须同时配置 `common_channel`）。配置期即恢复映射，`handle_connect` 的全量下发按映射落地，无需另推；同时自动挂起该工具的空停靠槽。
- `link_watchdog_interval`：链路看门狗轮询周期（秒），默认 `0` = 关闭；开启须 ≥1.0（推荐 `5.0`）。开机有 30s 宽限（避开开机工具检测）。空闲期自动同步通道映射（自愈换头插件中途失败残留状态，仅配置了 `common_channel` 时运行）+ 热敏开路联锁，详见「链路看门狗」。
- `watchdog_tool_macro`：映射自动同步后的回调宏名（如 `_STC_TOOLCHANGER_SYNC`），负责维护 `current_tool` 等工具簿记。`link_watchdog_interval > 0` 且配置了 `common_channel` 时**必填**（防止工具状态与映射脱钩）；全拉线模式不需要。
- `watchdog_open_threshold`：热敏开路联锁的满量程判定阈值（`value = raw / adc_max`），默认 `0.998`。合法 NTC 读数不会持续在此之上（Generic 3950 + 4700 上拉下 0.998 ≈ -90°C 以下区间）。
- `watchdog_dock_channels`：显式停靠通道表（逗号分隔，如 `P2,P3,P4,P5,P6`）。缺省 = 已使用通道减去 P0/公共通道。停靠坞之外还在其他通道挂了外设时须显式指定，防误判"空停靠位"。
- `state_repush_interval`：周期性幂等重推已用通道的寄存器状态，默认 `0` = 关闭；开启时范围为 `2` ~ `3600` 秒。用于自愈无回执 SPI 写偶发丢失造成的状态不一致；重推会跳过已知断链或挂起的通道，不替代加热器看门狗或硬件保护。
- `heater_power_budget`：本扩展器上所有热端（含工具头上的）同时输出的总功率上限，单位 W，默认 `0` = 关闭。工具头上的热端不受限，它加热时占用的功率计入总预算，不加热时让给坞内热端。启用时须同时用 `heater_powers` 声明本扩展器上每个加热器的功率，详见「热端功率分配」。
- `heater_powers`：功率分配用的加热片功率表，逗号分隔，格式为 `P<通道>.<引脚>=<瓦数>`，例如 `P2.0=60, P3.0=60`。仅在 `heater_power_budget > 0` 时必填；功率须为大于 0 的有限数值，且本扩展器上的每个加热器都必须列出。

### 使用示例

```ini
# 普通数字输出
[output_pin led]
pin: spi_stc_io_exp:P10.3

# 风扇 (固件 PWM, STC8H 小板执行; 不配 hardware_pwm 则走数字模式)
[fan]
pin: spi_stc_io_exp:P2.5
hardware_pwm: true

# 断料检测 (轮询数字输入, 须用本模块节名, 原生 [filament_switch_sensor] 不支持扩展板引脚)
[spi_stc_io_filament_sensor fsensor]
switch_pin: ^spi_stc_io_exp:P6.2
# pause_on_runout / runout_gcode / insert_gcode / event_delay / pause_delay /
# debounce_delay 可选, 语义与 [filament_switch_sensor] 一致
# (QUERY_FILAMENT_SENSOR / SET_FILAMENT_SENSOR 亦由原生 RunoutHelper 提供)

# 按钮 (触发 gcode, 语义与 [gcode_button] 一致; QUERY_BUTTON BUTTON=my_btn 查询状态)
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

每个远端 STC8H 小板通道一条 WS2812。颜色**借用一个数据槽位** `n`（0..11，常用 9）；`[spi_stc_io_led]` 的 `pin` 必须写成 `spi_stc_io_<配置名>:P<通道>.<槽位>`（如 `spi_stc_io_exp:P10.9`，通道 P1..P10、槽位 0..11）：`F0[n]`=pwm_period[n]（高字节 R、低字节 G），`F1[n]`=pwm_duty[n]（=B）；槽位只是颜色数据的载体，**实际驱动哪个物理引脚由小板固件决定**。占用的槽位不能再当标准 `pwm` 引脚配，须经 `[spi_stc_io_led]` 配置节（复用 Klipper 通用 `LEDHelper`，接口与 `[neopixel]` 一致）：

```ini
[spi_stc_io_led my_led]
pin: spi_stc_io_exp:P10.9 # 扩展器名:通道.数据槽位 (P1..P10.0..11; P0 本地节点无 WS2812)
#initial_RED: 0.         # 启动初始色 (0.~1. 浮点, 默认全 0 = 熄灭)
#initial_GREEN: 0.
#initial_BLUE: 0.
```

之后用 Klipper 标准 `SET_LED` 控制（颜色值为 `0.`~`1.` 浮点，与 `[neopixel]` 一致）：

```
SET_LED LED=my_led RED=0.047 GREEN=0.161 BLUE=0.8
```

也支持 `INDEX`/`TRANSMIT`/`SYNC` 参数与 `SET_LED_TEMPLATE`（均由 `LEDHelper` 提供；`WHITE` 本硬件无对应，忽略）。主机把浮点色转 0..255 字节，经 `SPIStcIO.set_ws2812_rgb` 下发：`set_bits` 安全置 `PWM_EN bit<n>`（`REG 0x05`），不清加热棒 `bit0` / 风扇 `bit4` 的 PWM 位，仅首次置位才发 `FT_PWM_CFG`（幂等）；一次 32-bit 写 `F0[n]`(R/G)+`F1[n]`(B)，从机侧各触发一次 `ws2812_update()` bit-bang，GRB 重排序由从机处理。

**启动自动熄灭**：WS2812 自锁存，klippy 重启后小板仍显示上次颜色（小板/STC32G 不随 klippy 重启）。`[spi_stc_io_led]` 在 connect 时经 `enable_ws2812` 把 `PWM_EN bit<n> + F0[n]=F1[n]=0` 预置进该通道（并标记通道已使用），随全量下发触发一次黑帧 `rgb_write` 把 LED 复位为灭，再推 `initial_*` 初始色（默认黑，与 Klipper `[neopixel]` 启动默认灭一致）。只有配了 `[spi_stc_io_led]` 的通道才预置（无条件预置会让空通道被使能轮询，见下）。

#### 免配置直接控制（`STC_IO_LED`）

临时点灯 / 宏内控制 / 调试不想建 `[spi_stc_io_led]` 配置节时，可直接用 `STC_IO_LED` 命令，路径与 `SET_LED` 完全相同（同样借用 `pin` 槽位）：

```
STC_IO_LED [EXPANDER=<名称>] PIN=<P1..P10>.<0..11> [RED=0.~1.] [GREEN=0.~1.] [BLUE=0.~1.]
```

- `PIN`：`通道.槽位`，与配置文件里的 `pin` 同形（如 `P4.10` = 通道 P4 的 10 号槽位）。
- 只给 `CHANNEL=<P1..P10>`（不写 `PIN`）时沿用默认槽位 `9`。
- 颜色语义与 `SET_LED` 一致：`0.`~`1.` 浮点（内部转 0..255），缺省 0（全缺省 = 熄灭）。
- 首次对该通道该槽位使用时自动注册（等价 `enable_ws2812`），并显式下发模式位 + 黑帧——仅靠缓存变化检测，首次就设黑色（`0,0,0`）时不会发任何帧，小板从未进 WS2812 模式，灯不灭。
- 与 `[spi_stc_io_led]` 同通道共用无冲突（同寄存器同路径），以最后下发者为准。
- 限制：① P0 本地节点无 WS2812；② 槽位（默认 9）不能与该通道真实 PWM 引脚混用（F0/F1 是同一存储）；③ klippy 重启后无 `[spi_stc_io_led]` 节则不重推颜色——WS2812 自锁存，灯保持最后颜色**不自动熄灭**，需要重启恢复/熄灭请配 `[spi_stc_io_led]`（其黑帧机制随 connect 下发）。

#### 按热端状态变色（gcode 宏，可随时开关）

不需要额外的插件模块：给每个热端配好 `[spi_stc_io_led]` 后，用几个 gcode 宏定时读温度并 `SET_LED`，完整写法见 `config/toolhead_spi_stc_io.cfg` 末尾的 `_RGB_*` 一组宏（`_RGB_STATE` / `_RGB_ENABLE` / `_RGB_ONE` / `_RGB_UPDATE` / `_RGB_LOOP`）。宏只在热端温度高于 60°C（`_RGB_STATE` 的 `variable_show_temp`）时点灯，与是否在加热无关：

- 加热中且到温（距目标 2°C 以内）：彩虹渐变，各热端色相错开。
- 其余情况（升温中，或已关闭加热但还很热）：红色。
- 温度不高于 60°C：熄灭。
- 亮度由 `_RGB_STATE` 的 `variable_bright` 决定（默认 0.1）。有热端在加热时每 0.2s 刷新一次，否则每 2s。

```gcode
_RGB_ENABLE ENABLE=0   # 关闭: 不再改灯, 之后可用 SET_LED / STC_IO_LED 自由控制
_RGB_ENABLE ENABLE=1   # 重新开启
```

- 默认按 8 个热端（T0..T7）处理，只启用配置里已有的：加热器（`extruder` / `extruder1`..`extruder7`）和对应的灯（`[spi_stc_io_led T<n>_RGB]`）都存在才会控制，缺任何一个就跳过，不需要改宏。
- 喷头小板固件 V2.8.0+：超温 / 热敏断线 / ADC 故障时小板自己闪红灯，优先于这些宏；报警解除后恢复最后一次下发的颜色。
- 宏的渲染结果由 `test/test_rgb_macro.py` 检查（假温度表下检查输出的 G-code）。

#### 小板工作指示灯模式（`STC_IO_LED_MODE`）

配置小板上的工作指示灯（喷头板 P1.4、风扇板 P1.3）在链路正常时的表现（需主控固件 V1.9.0+，喷头小板 V2.8.0+ 或风扇小板 V1.2.0+）：

```gcode
STC_IO_LED_MODE CHANNEL=P2 MODE=ON     # BLINK (默认, 0.5s 亮灭) / ON 常亮 / SLOW 慢闪 / OFF 常灭
```

- 喷头板链路断联时的 0.1s 快闪不受模式影响（常灭时仍能看出哪块板掉线）。
- 模式由主控固件保存；链路失联恢复 / 小板换接后自动重发。**主控固件重启后回到默认 `BLINK`**，需要时放进开机宏。
- 通道尚未被任何配置使用时，模式在该通道启用后的首轮通信下发。

## 端口操作策略

本模块按寄存器类型区分操作粒度:

- **普通 IO(DIR / DATA / PULLUP / INPUT)= 整端口操作**。这些是 16 位整端口寄存器(bits 0-15, 前 12 脚带数据槽位 + 12-15 纯 IO),一个通道的 16 个引脚共享一个寄存器。
- **PWM(F0[n]=PWM_PERIOD / F1[n]=PWM_DUTY)与 ADC(F0[n]=ADC_VAL)= 单引脚操作**。每引脚 2 个 16 位字段(`0x07+n`=F0、`0x13+n`=F1),按单引脚读写,不做整端口合并。

### 普通 IO 的整端口优化

- **配置阶段(DIR/PULLUP 设置)**:各引脚的 `__init__` 只改缓存位,`handle_connect` 统一把每个端口的 DIR/PULLUP/PWM_EN/ADC_EN 各发**一次**整端口写,同端口多引脚自动合并。
- **运行期 DATA 写**:`set_digital` 仅在缓存值**真的变化**时才发整端口 SPI,值未变则跳过。
- **轮询读(INPUT)**:`_input_poll_event` 按通道循环,每通道每周期只读**一次** 16 位 INPUT,同端口所有输入引脚共享这次读;本周期内不重复读。

### 普通 IO 整端口 API

自定义模块可通过 expander 对象直接整端口操作(绕过单引脚 RMW,用于需原子地同时翻转多个引脚的场景):

```python
exp = printer.lookup_object("spi_stc_io exp")
exp.set_port_dir(3, 0x00FF, print_time)     # CH3: bits 0-7 输入, bits 8-11 输出
exp.set_port_data(3, 0x00FF, print_time)    # CH3: 一次置 bits 0-7 为高
exp.set_port_pullup(3, 0x0F00, print_time)  # CH3: bits 8-11 上拉
value, status = exp.read_port(3)            # CH3: 读 16 位 INPUT, 返回 (value, status)
# print_time 为 None 时立即下发 (connect 之后用)
```

### PWM / ADC

- **PWM**:`set_pwm` 仅 duty 变化时经**延迟合并**写该引脚的 `F1[n]`(=PWM_DUTY, 以 period tick 为单位 0..period, 与固件 counter 同单位, 见「延迟合并」);`cycle_time` 变更(period+duty 同变)走 32-bit 配对写一次发 `F0[n]`+`F1[n]`(每引脚独立周期)。
- **ADC**:`_adc_poll_event` 分组轮询（每通道独立周期：默认 `adc_poll_period`，快消费者按自己的 `report_time` 收紧、钳到 ≥50ms），每次批量读到期通道的 `F0[n]`(=ADC_VAL,单引脚)，定时器排到最近到期时刻。



| 类型 | 支持引脚 | 说明 |
| --- | --- | --- |
| `digital_out` | 任意引脚 0..15 | DIR=0 输出，写 DATA 寄存器位。**允许 `maximum_mcu_duration`**（可用于加热器等），由主机侧看门狗提供超时关断 |
| `digital_in` | 任意引脚 0..15 | DIR=1 输入，主机轮询 INPUT 寄存器，可配内部上拉。**不可用于 endstop** |
| `pwm` | 引脚 0..11（12-15 无数据槽位，配置报错防槽位混叠） | 缺省**数字模式**（不开 PWM_EN，写 DATA 位；0<d<1 经 delta-sigma 时间比例调功，可用于 PID 加热器，允许 `maximum_mcu_duration`，见「加热器」一节）。`hardware_pwm: true` 切**固件 PWM**（STC8H Timer1 执行，占空比 0..period tick，周期写 `F0[n]`，每引脚独立），无看门狗**不可用于加热器**。本地 P0 节点走本地软件 PWM（P2.0-7，可用 PIN_0..7） |
| `adc` | 引脚 0..11（本地 P0 拒绝） | 12-bit，主机轮询 ADC_VAL。**可用于加热器温度传感器**（extruder / heater_bed 的 sensor_pin），由主机侧范围检查（1s 启动预热 + 异常宽限，见下文）提供越界停机保护。本地 P0 节点无 ADC |

> 引脚能力**不校验**：主机可任意配置任意远端引脚为 IO/PWM/ADC（小板"真 IO"硬件参考为 PIN_0, 2..8；PIN_1=板载 LED、PIN_9=WS2812 默认槽），小板能否实际执行由用户/硬件负责；引脚到 STC8H ADC 通道的映射由小板固件负责（非 ADC 硬件脚读值为 0，无害）。

## 通道映射与挂起（多热端工具切换）

本节适用于**触点模式**：配置了 `common_channel`，小板随热端在工具头触点与停靠坞之间换接。全拉线模式（不配置 `common_channel`）见本节末尾。

小板随热端移动：工具头触点接**公共通道**（`common_channel`），停靠坞各槽位接**停靠通道**（P2..P10 专线）。Klipper 配置按停靠通道给每个工具配引脚；物理换接完成后调 `STC_IO_SET_ACTIVE`，把活动工具的逻辑通道映射到公共通道——**映射在主控固件里执行**（固件 V1.8.0 的路由表 `REG_DIAG_CH_ROUTE=0x29`）：主机始终按逻辑通道读写（SPI 帧的 CH 字节不改写），固件决定该逻辑通道从哪根线收发，并把数据放进该逻辑通道自己的寄存器块。

- **逻辑通道** = 配置引脚用的 P 号（工具的停靠通道）；**物理线** = UART 线。路由为单条：活动工具 → 公共线，其余走自己的线。一根线同一时刻只由一个逻辑通道收发（被接管的公共线，其自身的通道号不再轮询）。
- `initial_active_channel` 配置项在 klippy 重启后恢复映射（工具头上是哪个热端只有用户知道），并自动挂起该工具的空停靠槽。
- 换接期间固件**保留 INPUT / ADC 影子的末次值**，`STATUS` 照常报失联：数字输入不会先读成全 0 再读回真实值，ADC 也不会出现"链路已恢复但值为 0"的空窗。链路恢复后固件按自己的影子向小板全量重同步，小板无论是否断电复位都能恢复配置；`STC_IO_SET_ACTIVE` 默认仍全量重推 `reg_dict`（含 ADC_EN / DIR / PULLUP / 加热 DATA / PWM duty，即停靠保温的末次目标状态）。
- 注意：数字输入在链路断开期间保持断开前的状态，直到链路恢复（固件 V1.8.0 之前是读到全 0）。
- **空槽自动挂起**：活动工具的停靠槽是空的 → 自动挂起（免 2ms/轮超时 + rx_loss 噪声）；旧活动工具回自己的停靠线 → 自动恢复（固件 ADC_CFG 短帧探活 + 失联恢复路径全量重同步）。用户 `STC_IO_SUSPEND` 手动挂的位不被自动管理覆盖（只动自动管理的两个位）。
- **通道挂起**（`REG_DIAG_CH_SUSPEND=0x27`）：bit=1 固件停止轮询该物理线（不发不收），作用于当时使用这根线的逻辑通道。换接窗口工具头触点与停靠坞触点短暂同时接触 → 两线 TX 推挽互打（电气冲突）+ 小板应答串到非请求线（幽灵应答），换接前应静默公共线。
- **链路状态镜像**：`get_status`（宏内 `printer['spi_stc_io <名>']`）提供 `common_channel` / `active_channel` / `channel_map` / `suspended_channels` / `link_lost`（断链通道列表，每次成功读到 STATUS 刷新；从未读过/刚换接保守报断链）以及 `watchdog`（链路看门狗状态，见下节）。换头插件据断链与否判定换接是否成功：

```ini
{% if 'P1' in printer['spi_stc_io exp'].link_lost %} ... {% endif %}
```

换头时的通道操作时序如下（换头插件按这个顺序使用这些命令，自己写换头逻辑时也应照此顺序）：

1. 旧工具降温/保温（`SET_HEATER_TEMPERATURE HEATER=<旧工具> TARGET=...`）
2. `STC_IO_SET_ACTIVE CHANNEL=NONE` + `STC_IO_WAIT_LINK CHANNEL=P<旧工具停靠通道> EXPECT=LOST`（放回前确认目标停靠坞为空，占用则抛错中止防撞机）
3. `STC_IO_SUSPEND CHANNEL=P1 ENABLE=1`（静默公共通道：换接中双触点短暂同时接触，两线 TX 推挽互打 + 应答串线，静默最稳妥）
4. 物理换接：停靠旧热端 + 拾取新热端（触点换接，两块小板断电复位）
5. `STC_IO_SET_ACTIVE CHANNEL=P<n>`（n=新工具的停靠通道；自动重推 + 挂起空槽）
6. `STC_IO_SUSPEND CHANNEL=P1 ENABLE=0`（恢复公共通道，固件探活后全量重同步）
7. `ACTIVATE_EXTRUDER EXTRUDER=extruder<k>` + 设定新工具温度

## 链路看门狗

**动机**：换头插件在换接中途失败（如抓取校验重试用尽后 `PAUSE`）会残留不一致状态——热端物理上已到工具头，但映射没同步、`current_tool` 停在旧值，工具头温度显示 ~-109°C（满量程 ADC 经热敏表外推；断链/热敏开路/启动竞态三条路径显示值相同，无法从显示区分）无人发现。同时暴露一个安全洞：**UART 链路正常但热敏开路 + 加热目标>0 = PID 满功率加热无任何保护**——`min_temp` 不能收紧（换接期合法显示 -109）、从机 `heater_overtemp_off` 只防高温方向（ADC<105≈290°C）、从机 `heater_safety_off` 只在 UART 断链时动作。

开启 `link_watchdog_interval` 后，模块定期做两件事：

### 1. 映射自动同步（空闲期）

探测纯 SPI 读（经 `spi_xfer` 串行化，不产生 gcode 活动）。**安静门控**：只在 `idle_timeout` 处于 Idle/Ready、gcode 互斥锁空闲、非打印时评估——换头插件全程持 gcode 互斥锁（含 `TEMPERATURE_WAIT`/`G4` 等待），换接窗口被天然屏蔽，不会与宏互踩。映射/挂起每次变更后有 5s 静置窗（镜像刷新 + 探活重同步）。开机 30s 宽限避开开机工具检测。

判定表（A=活动映射，P1=公共线探测，E=空停靠位 [未挂起/非活动/镜像断链]）：

| 规则 | 条件 | 动作（同一判定连续 2 轮稳定后） |
| --- | --- | --- |
| A | A=None ∧ P1 有板 ∧ \|E\|=1 | **自动同步**：`set_active_channel(E[0])` + 回调宏 `ACTION=SET` |
| B | A≠None ∧ P1 确认失联 | 清映射 + 告警 + 回调宏 `ACTION=CLEAR`（旧工具停靠线恢复轮询，下轮探测揭示热端实际位置） |
| C | A≠None ∧ \|E\|≥1 | 仅告警（另有热端不在坞） |
| D | A=None ∧ \|E\|≥2 | 仅告警（歧义，请手动 `STC_IO_SET_ACTIVE`） |
| E | A=None ∧ P1 失联 ∧ \|E\|=1 | 告警"热端去向不明" + 重挂 P1 + 60s 探测冷却（防探测/告警循环） |
| X | A=None ∧ P1 有板 ∧ \|E\|=0 | 仅告警（矛盾：头数异常） |
| OK1-3 | 一致态 | 静默；OK3（无工具且 P1 未挂起）顺手重挂 P1 恢复空线静默 |

修复步（检测到宏中断残留时**立即执行**，免二次确认）：

| 修复 | 条件 | 动作 |
| --- | --- | --- |
| R0a | P1 挂起 ∧ A≠None | 恢复 P1 轮询（宏在"挂起公共线"与 `SET_ACTIVE` 之间中断） |
| R0b | 停靠位挂起 ∧ ≠A | 恢复轮询（放回动作中断残留） |
| R0c | P1 挂起 ∧ A=None ∧ \|E\|=1 | 恢复 P1 探测（区分 UNTOOL 后正常静默与抓取中断残留：前者停靠位全占用，后者恰一空） |
| R0d | A=None ∧ P1 未使能 | 直发写 P1 DIR（0xFFFF 全输入，安全方向）启用固件轮询——读不置 enabled，未使能通道直读 STATUS 不可靠 |

### 2. 热敏开路联锁（每轮无条件，**不受安静门控**）

打印中热敏开路正是失控场景，联锁扫描不能被门控冻结；换接窗口宏先把目标温度清 0 再断接触，不会误触。规则：用了本扩展器 ADC 的加热器，传感器持续处于**开路方向满量程**（`value ≥ watchdog_open_threshold`，持续 >3s，且采样链路正常——即"链路活着但热敏开路"）且目标>0 → `heater.set_temp(0)` 强制清零，**每轮重触发**（故障未排除时用户重新设温也会被再次清零）+ 限频告警（60s/同类）。目标已为 0 时只限频警告。

与既有保护的分工：断链（`openwire`）/ 读失败（`readfault`）持续超过异常宽限时从机 `heater_safety_off` / master `spi_watchdog` 已强制关断加热器，联锁对这两类只暴露状态（纵深防御）；`raw==0` 短路高温方向由 `max_temp`/range-check 停机保护。联锁堵住的是其中唯一无固件保护的洞。

### 回调宏契约（`watchdog_tool_macro`）

自动同步改变映射后，模块执行：

```
<宏名> CHANNEL=P<n> ACTION=SET    # 规则 A: 通道 n 的工具上了工具头
<宏名> CHANNEL=P<n> ACTION=CLEAR  # 规则 B: 原活动通道 n 失联
```

回调只做簿记（更新并保存 `current_tool`），**不做任何运动/加热**——运动安全永远属于换头插件，看门狗不持有工具语义。换头插件已经提供了这样的回调命令 `_STC_TOOLCHANGER_SYNC`，在配置里把 `watchdog_tool_macro` 指向它即可。

### status 键（`printer['spi_stc_io <名>'].watchdog`）

```ini
enabled:       # 是否启用 (interval>0)
interval:      # 轮询周期
last_result:   # 末轮结果: 'boot'/'ok'/'settle'/'cooldown'/'repair:R0*'/
               #   'watch:<规则>'/'sync:A'/'clear:B'/'alert:<规则>'
last_sync:     # 末次自动同步 {'action','channel'} 或 None
open_circuit:  # [{'heater','kind','duration'}] 开路/断链异常中的加热器
interlocked:   # 联锁强制清零目标中的加热器名
```

在终端里执行 `STC_IO_WATCHDOG` 可以直接看到这些状态：末轮结果及其含义、空闲门控是否满足、
静置和重探冷却的剩余时间、各停靠位和公共通道的链路与挂起状态。该命令只读，不改映射、不运动。

### 手动把热端放到工具头上后，多久能被识别

空载空闲时公共通道处于挂起状态，看门狗按下面的顺序识别，时间都是按代码推算的：

1. 发现恰好一个停靠位空出：最多等一个周期 `link_watchdog_interval`。
2. 恢复公共通道的轮询，然后固定静置 5 秒（`WD_SETTLE`）等链路稳定。
3. 连续两轮读到公共通道上有小板，才建立映射并回调宏更新 `current_tool`：两个周期。

周期为 1 秒时合计约 6–8 秒，周期为 5 秒时约 15–20 秒。

热端取下后没有马上放到位时，公共通道会继续保持轮询 `watchdog_place_wait` 秒（默认 15 秒），
期间读到小板就立即识别，所以从取下热端到放好用时十几秒以内都能在放好后的 2 秒内识别，
`watchdog.last_result` 在这段时间显示 `await`。超过这个时间公共通道上仍没有小板，才按
“热端去向不明”处理（规则 E）：公共通道重新挂起，60 秒后重新探测。

以下情况不会被识别，或要等更久：

- **不止一个停靠位是空的**（规则 D）：只告警，不同步。`watchdog_dock_channels` 应只列出实际
  装了热端的通道。
- **超过 `watchdog_place_wait` 仍未放到位**（规则 E）：60 秒后才重新探测。
- **不在空闲状态**：打印中、`idle_timeout` 不在 Idle / Ready、或有命令正在执行时，不做映射评估。
- **klippy 启动后的前 30 秒**：开机宽限期。
- **刚发生过换头或挂起变化的 5 秒内**：处于静置期。

不想等的时候，放好热端后执行 `TC_BOOT_DETECT` 或 `SET_CURRENT_TOOL T=<头号>` 即可立即识别。

### 已知限制 / 风险

- **R0b 会恢复用户故意手动挂起的停靠位**（宏挂起的公共通道不在其列，但手动 `STC_IO_SUSPEND` 的停靠位会被当作"放回中断残留"恢复）。需要长期静默某停靠位时，请勿依赖手动挂起（后续版本可加手动挂起锁存）。
- **规则 B 对瞬时接触抖动可能误清映射**：2 轮稳定（≥2×interval）+ 静置窗兜底，且规则 A 会自动纠正回来（自愈闭环，期间温度显示可能短暂波动）。
- 联锁重触发延迟 ≤ interval（默认 5s）；不可接受可调小 interval（最小 1.0）。
- 满量程阈值 0.998 假设 NTC 接 GND 拓扑 + Generic 3950 类曲线；异构传感器可通过 `watchdog_open_threshold` 调整。

## 加热器（digital_out / pwm 数字模式）与主机侧看门狗

加热器引脚可用 `digital_out`（bang-bang）或 `pwm` **数字模式**（即不配 `hardware_pwm: true` 的缺省模式）。两种模式都写 DATA 位，都允许 `maximum_mcu_duration`（即 Klipper 的 `max_duration`）。由于本扩展器链路没有 MCU 固件级的看门狗（真实 MCU 引脚的 `max_duration` 由 MCU 固件定时器在主机停发时关断，而本扩展器的 `set_digital` 只是 SPI 即发即忘，MCU 固件不跟踪扩展器状态），模块在主机侧实现了一个看门狗：

- 每次 `set_digital` / `set_pwm` 调用都把看门狗重置到 `print_time + max_duration`；pwm 数字模式的调制器**每 tick 也重臂**（Heater 的 MIN_PWM_CHANGE 小变化抑制可 >2s 不调 `set_pwm`，不能靠 `set_pwm` 喂狗）。
- 若超过 `max_duration` 未收到新命令，看门狗触发：强制将该引脚关断到 OFF（尊重 invert 配置），并记一条 WARNING 日志（每次失联只记一次，主机恢复发命令后允许下次再记）。
- 主机恢复发命令时看门狗自动重新计时。

### pwm 数字模式时间比例调功（PID 比例执行权）

`pwm` 引脚缺省为数字模式：不开 PWM_EN，用 DATA 位输出。`set_pwm` 的连续值（0<d<1）经 **delta-sigma 调制**转为 0/1 序列：每 tick 累加 duty，≥1 输出 ON 并扣 1，否则 OFF——时间平均功率 == 占空比，脉冲自动分散、无固定周期纹波。

- 调制 tick = `max(0.1s, cycle_time)`（`MOD_TICK_MIN`）：SPI 写经 MCU 命令队列 + STC32G 转发 + 单线 UART，边沿抖动 ~10-50ms，更短 tick 脉宽失真大；tick << 热时间常数（热头秒级），纹波热学不可见。占空比分辨率 = 1/tick（0.1s → 10%）。
- 边沿写调度到 `print_time + 0.05s`（预留 MCU 队列 + UART 转发时间）；上升/下降沿同路径同延迟，脉宽不因传播延迟失真（只有相位平移）。
- duty=0 停止调制并确保关断；满功率（≥1）立即开不等下个 tick（升温段不被调制延迟）；duty>0 期间调制定时器常驻运行（全开/全关的 tick 零流量：输出不变不写）。
- `klippy:shutdown` 停机：立即停调制并强制关断——调制器若继续运行会持续写 DATA 喂活 master `spi_watchdog`（2s 无 SPI 才清 DATA），阻止其安全关断兜底。
- **执行死区收窄**：`handle_connect` 给用了本扩展器 ADC 的加热器补 `Heater.pwm_delay = 实际轮询周期`（原为 sensor 层常量 REPORT_TIME=0.3s，对主机轮询型 ADC 是纯执行死区，会 3 倍放大调功振荡周期；只改本模块，不动 heaters.py / adc_temperature.py）。
- **注意**：加热棒改为由本扩展板控制后，建议重新执行一次 `PID_CALIBRATE`。

### 限制

- **反相脚（`!`）非崩溃安全**：反相加热器脚 DATA=0=导通，固件 `spi_watchdog` 清 0 反而加热，须配硬件栅极下拉使关断态=0。
- `hardware_pwm: true` 的固件 PWM 模式**不可用于加热器**：无主机看门狗，固件 `spi_watchdog` 也不清 PWM_DUTY。
- 主机侧看门狗只能保护主机卡死（Klipper 进程挂起/调度阻塞），**不能**保护 MCU↔STC32G 的 SPI 链路掉线——那由 STC32G 固件侧的 `spi_watchdog_check` 兜底（2s 无 SPI 事务则把所有通道 `DATA` 寄存器清零并标脏转发给小板，加热器关断）。即便如此仍建议加热器配独立硬件过温/熔断保护做最终防线。

## 热端功率分配

多个热端的数字模式调制器各自独立工作，升温时可能同时输出。设置 `heater_power_budget` 可限制本扩展器上**所有热端**同时输出的总功率，工具头上的热端也计入。此功能适用于本扩展器的数字模式 `pwm` 加热器，不适用于 `hardware_pwm: true`。

预算的分配方式：

- **工具头上的热端不受限**，可以全功率运行。它正在加热时，占用的功率从总预算里扣除；不加热时，这份功率让给坞内热端。
- **剩余部分是坞内预算**，分给停靠坞里的热端。

例如总预算 200 W，热端都是 60 W：工具头上的热端不加热时，坞内最多同时开三个（180 W）；工具头上的热端开始加热时，坞内可用功率立刻变为 140 W，坞内在开的总功率会立即压到 120 W 以内，合计不超过 180 W；工具头上的热端停止加热后，坞内热端在下一个调制周期（约 0.1 秒）重新申请到功率。

```ini
[spi_stc_io exp]
heater_power_budget: 200
heater_powers: P2.0=60, P3.0=60, P4.0=60
```

`heater_powers` 中的引脚须与对应加热器的输出引脚一致。预算大于 0 时，启动阶段会检查本扩展器上的每个加热器是否都已声明功率；漏项会报配置错误，多余的声明会记 WARNING。预算为 0（默认）时关闭分配，无需配置 `heater_powers`。

每个调制 tick 中，想要输出的坞内热端先申请坞内预算；有余量则开启，否则可让近期输出比例较高的其他坞内热端暂时让出功率。负载低于预算时不改变原有输出；超预算时各热端轮转共享，最终趋向于获得接近相同的自身满功率比例。工具切换时调用 `STC_IO_SET_ACTIVE` 更新活动通道，插件会立即把刚回到坞内的热端输出压回坞内预算以内。未登记为活动通道时，所有已登记热端都按坞内热端计算；直接接在公共通道上的热端不受限。

如果坞内预算比某个坞内热端自己的功率还小（工具头上的热端正在加热，剩余功率不足），这个热端在工具头上的热端停止加热前不会开启，并在日志里告警一次。有加热目标的热端长时间不加热会被 Klipper 的 `verify_heater` 停机，出现这种情况需要调大 `heater_power_budget`。

可通过 `printer['spi_stc_io exp'].power_budget` 查看运行状态：`budget_w` 为总预算，`reserved_w` 为工具头热端当前占用的功率（不加热时为 0），`dock_budget_w` 为坞内预算，`load_w` 为当前坞内负载，`total_w` 为全部在开负载，`exempt_channel` 为活动通道，`heaters` 列出各引脚的 `power_w`、`on`、`exempt` 和目标 `duty`。分配会降低坞内热端的升温速度；若触发 Klipper 的 `verify_heater`“not heating”检查，请根据实际情况调整对应加热器的 `check_time` / `max_error`。

## ADC 用于加热器温度传感器

`adc` 引脚**可用于** extruder / heater_bed 的 `sensor_pin`（热敏/PT100 等通过 `adc_temperature` 读取）。由于本扩展器没有 MCU 固件级的 ADC 范围检查（真实 MCU 的 `range_check_count` 由 MCU 固件在 ADC 越界时 `force_local_shutdown`），模块在主机侧复刻了该行为：

- 加热器温度传感器会调用 `setup_adc_sample(..., range_check_count=N)`（`adc_temperature.py` 默认 `N=4`）。
- 主机轮询 ADC 时，若采样值越界（超出 `minval..maxval` 对应的 ADC 范围），连续累计 `range_check_count` 次，主机 `invoke_async_shutdown` 关停整个打印机（含加热器）。
- SPI 读 ADC 失败（链路异常）也计入故障计数，同样可触发停机。
- 采样值回到范围内时故障计数复位。
- **启动预热（1s，`ADC_RANGE_WARMUP`）**：从机 `adc_val` 上电为 0，主机首帧轮询可能跑在从机收到 ADC_EN 并完成首次采样之前。预热期内不累计 range fault（仍正常上报采样值给加热器），过期后恢复计数，兼顾启动竞态与"传感器真坏"的安全检测。
- **异常宽限**：断链（`STATUS_LINK_LOST`）/ raw==0 / SPI 读失败持续超过宽限才喂异常值（断线方向 -200 / 短路高温方向 0.0）或计 range fault，期间沿用末次真实温度。三种异常共用一个持续异常锚点（可交错出现），正常采样清锚点重计。启动竞态（从未有过有效采样）无末次可沿用，仍立即喂 -200。宽限时长：
  - **意外断链**（换头之外）：`adc_abnormal_delay`，默认 5 秒。断链本身在几十毫秒内就能检出，这个时间只决定检出后温度显示沿用多久。
  - **换接窗口内**：换头插件在换接期间声明该通道暂时读不到属于正常（`set_expected_outage`），此时固定为 40 秒，用来覆盖重新抓放的重试过程。
- **意外断链时加热目标大于 0 的处理**（不依赖链路看门狗）：断链持续到宽限到期前 2 秒（宽限 5 秒时即第 3 秒），
  - 不在打印时（含暂停）：直接把该热端的加热目标清零并告警，不做入坞切换。
  - 打印中的非当前工具热端（停靠备用、保温）：同样只清零加热目标并告警，不中断打印。
  - 打印中的当前工具热端：`spi_stc_io` 不处理，交给换头插件（暂停打印、清零加热目标、自动入坞切换一次）。没有安装换头插件时，宽限到期后显示 -200，由 Klipper 的加热检查停机。
  - 换接窗口内的通道不处理，换头插件或宏已自行清零加热目标。
- 小板失联（断链）或通道挂起时，固件保留 INPUT/ADC 影子的末次值（固件 V1.8.0 起；之前清 0），`STATUS` bit0 报失联：数字输入保持断链前的状态、不产生回调，ADC 走上述断链宽限路径。

**非加热器 ADC**（ADC 型断料传感器、`[gcode_button]` 模拟按键、以及其他读 ADC 的模块，V1.9.4 起）在换头期间同样有保护：

- **换接窗口内沿用末次值**：换头插件声明换接窗口期间（`set_expected_outage`，从换接动作开始到链路确认结束），该通道上的非加热器 ADC 不采纳任何采样，一直上报窗口前的最后一个值。触点弹跳的错值和影子未刷新的 0 都不会传给上层，断料传感器不会误报缺料，模拟按键不会误触发。
- **跳变护栏对所有 ADC 生效**：单个采样周期的跳变超过 60 counts 时先不采纳，连续 2 次一致才采纳。它覆盖没有声明换接窗口的情况（手动宏换头）以及窗口结束后的第一个读数。代价是真实的大幅电平变化最多晚一个轮询周期生效（默认 0.1 秒，模拟按键和 ADC 型断料传感器为 50ms）。
- 窗口之外的读数为 0 仍是合法电平；跳变采纳后的回滚和错值隔离仍只对加热器 ADC 生效。

### 安全边界

- 主机侧范围检查**只能**保护"主机仍在运行"的情况（采样到了越界值或读失败）。
- 它**不能**保护"采样值看似正常但实际传感器已失效"的隐蔽故障，也不能替代独立硬件过温保护。
- 若 MCU↔STC32G 链路掉线：读失败持续超过异常宽限后按 `range_check_count` 次停机，但停机生效前加热器仍可能继续加热；建议加热器引脚同时配 `maximum_mcu_duration` 看门狗兜底（host 侧另有 link_lost 持续 2s 主动重推 ADC_EN 触发短帧探活恢复的兜底）。
- **链路正常但热敏开路**（UART 活着、raw 持续满量程、显示 ~-109°C）：`min_temp` 被换接期合法低温显示卡死不能收紧，从机 `heater_overtemp_off` 只防高温方向。链路看门狗的**热敏开路联锁**（`link_watchdog_interval` 开启后每轮无条件运行）堵住此洞——满量程持续 >3s 且目标>0 即强制 `set_temp(0)`。注意这是**主机运行期保护**：klippy 崩溃/失联时仍由 master `spi_watchdog`（2s 无 SPI 清 DATA）兜底，不替代独立硬件过温/熔断保护。
- ADC 轮询周期 `adc_poll_period`（默认 0.1s）即温度刷新粒度，影响 PID 调参；过短会增加 SPI 总线负载，过长会降低温度异常响应速度。



## G-code 调试命令

连接后自动注册（所有 `spi_stc_io` 实例共用）。命令 `STC_IO_LED`（WS2812 免配置直接控制）见上文「WS2812」一节；通道映射/挂起/链路等待三命令（`STC_IO_SET_ACTIVE` / `STC_IO_SUSPEND` / `STC_IO_WAIT_LINK`）见下文各节。

### `STC_IO_VERSION`

显示插件版本与已配置的扩展器，用于确认更新是否生效。

```
STC_IO_VERSION
```

同一版本号也经 `get_status` 暴露：`printer['spi_stc_io <名>'].version`。

### `STC_IO_READ`

读取某通道方向/输出/输入寄存器状态。

```
STC_IO_READ [EXPANDER=<名称>] PIN=<P0..P10>.<0..15> [REG=INPUT|DATA|DIR|...] [QUIET=0|1] [SETTLE=<秒>]
STC_IO_READ [EXPANDER=<名称>] CHANNEL=<P0..P10> [PIN=ALL] [REG=...] [QUIET=0|1] [SETTLE=<秒>]
```

- `PIN`：`通道.引脚`，与配置文件里的 `pin` 同形（如 `P4.10`），只读这一脚。读整个通道时不写 `PIN`、改给 `CHANNEL`。
- `CHANNEL`：`P0`..`P10` 或 `0`..`10`，读整个通道（`PIN` 省略或 `ALL`）。
- `REG`：选择打印哪些 16 位寄存器，默认 `INPUT`，可用 `|` 组合多个。可取：
  - `INPUT`：输入寄存器 `0x04`（只读，输出脚被固件跳过故恒 0）。
  - `DATA`：输出数据寄存器 `0x02`（即 `SET_PIN` 写入的主控影子缓存）。
  - `DIR`：方向寄存器 `0x01`（`bit=1` 输入，`bit=0` 输出）。
  - 组合如 `DIR|DATA|INPUT` 一条命令看全：方向 + 输出缓存 + 输入状态，避免把输出脚误当输入读而困惑。
- `PIN`：读单脚时写 `P4.10` 形式；读整通道时为 `ALL`（默认）。
- `QUIET`：`1` 抑制全部回显（寄存器照读、链路镜像照刷新），供宏内静默强制直读刷新链路镜像。
- `SETTLE`：读前 `reactor.pause` 让出 `<秒>`（默认 0 不等，从 gcode 命令上下文让出 reactor，背景轮询/已排队运动不受影响）。用于刚恢复轮询的通道（`STC_IO_SUSPEND ENABLE=0` / `STC_IO_SET_ACTIVE` 之后），等固件毫秒级探活完成再读，保证 STATUS 反映的是恢复后真实链路状态而非挂起残留的 link_lost=1。

单寄存器模式每脚一行无前缀（`P1.7: HIGH`；`DIR` 用 `IN`/`OUT`）；多寄存器模式并排带前缀，例如 `REG=DIR|DATA|INPUT` 时 `P1.7: DIR=OUT DATA=HIGH INPUT=LOW`：输出脚的 DATA 反映你写入的值，INPUT 因输出脚被跳过恒为 LOW（属正常，非故障）。

### `STC_IO_READ_RAW`

读取原始 SPI 返回字节，用于排查时序。

```
STC_IO_READ_RAW EXPANDER=exp CHANNEL=P1 REG=0x04 COUNT=6
```

- `REG`：寄存器类型（hex，如 `0x04`=INPUT）。
- `COUNT`：事务字节数，默认 `6`，范围 `6`~`8`。

### `STC_IO_REG_TEST`

写一个寄存器并读回，验证链路。

```
STC_IO_REG_TEST EXPANDER=exp CHANNEL=P1 REG=0x02 VALUE=0x00FF
```

### `STC_IO_SPI_TEST`

检测 Klipper MCU 与 STC32G 的 SPI 通信是否正常。使用 STC32G 本地端口 P0（CH0 / P2.0–P2.7）做写后读回，**不依赖 STC8H 小板**，是验证 SPI 主链路的第一步。

```
STC_IO_SPI_TEST [EXPANDER=<名称>] [PIN=P0.<0..7>] [TOGGLE=0|1]
```

- `EXPANDER`：扩展器名称；仅一个实例时可省略。
- `PIN`：`P0.0`~`P0.7`（或只写引脚号 `0`~`7`），默认 `P0.1`。选择 P0 哪一位做翻转，便于观察板载 LED。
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
STC_IO_ADC_EN [EXPANDER=<名称>] PIN=P10.1 [ENABLE=0|1]
```

- `PIN`：`通道.引脚`，与配置文件里的 `pin` 同形（如 `P4.10`），引脚 `0`~`11`。
- `ENABLE`：`1`=使能（默认），`0`=停用。

置位/清零 `ADC_EN` 对应位，经 `FT_ADC_CFG` 下发小板。写 `ADC_EN` 即标记该通道 `enabled`，主控默认 `FT_POLL` 会把从机 `adc_val` 拉回影子，之后 `STC_IO_ADC` 可读。无需 Klipper `adc` 引脚配置即可使能任意远端引脚（`setup_pin` 已不校验引脚能力，任意引脚均可）。非 ADC 硬件脚使能后读值为 0（从机跳过采样），无害。

### `STC_IO_ADC`

读取某通道某引脚的 ADC 值（12-bit，0..4095）。

```
STC_IO_ADC [EXPANDER=<名称>] PIN=P10.1
```

读 `F0[pin]`=pwm_period[pin]（ADC 模式脚即 `ADC_VAL`），取低 12 位。前提是该脚已用 `STC_IO_ADC_EN` 使能，否则读到 0。ADC 是轮询的（非实时），不可做 endstop。

### `STC_IO_STATS`

读取每通道链路可靠性统计：**发包总量 / 发送错误 / 接受错误 / 丢包率**，用于判断数据传输可靠性。

```
STC_IO_STATS [EXPANDER=<名称>] [CHANNEL=<P0..P10|0..10>] [CLEAR=0|1]
```

经**两次 32-bit SPI 读** `0x25` + `0x26` 取 STC32G 每通道三项计数（存于 STC32G 独立数组，**不占各通道引脚槽位**）：

| reg | 类型 | 含义 |
| --- | --- | --- |
| `0x25` TX_TOTAL_LO | 32-bit 读 | 发包总量（`ch_tx_total`）：主控向该通道小板累计发送的请求帧数。**bit31 = 断链镜像**（与 `STATUS_LINK_LOST` 同源）；16-bit 读返 0。 |
| `0x26` LOSS | 32-bit 读 | **发送/接受错误计数打包**：v0 = 发送错误（`ch_tx_loss`，主机->小板丢包 = 小板 `tx_err_count`，`FT_POLL` 末尾 2B 回传）；v1 = 接受错误（`ch_rx_loss`，小板->主机丢包 = 应答超时 + CRC 错）。16-bit 读返 0。 |

- 指定 `CHANNEL` 读单通道；省略则列出远端小板（P1..P10，跳过本地 P0 无小板；也跳过从未使用的空通道）。
- **只有已使用的通道会被使能轮询**（配置了引脚 / `[spi_stc_io_led]` / 运行期写过寄存器的通道）。固件侧"写**表内**寄存器即 enabled"（表外/未定义 reg 的写不使能；`enabled` 只被固件重启清除，klippy 重启不清），若主机把所有通道的默认寄存器都推下去，没插小板的空通道也会被轮询、每轮 2ms 超时记断链 + rx_loss 100%（纯噪声计数）。主机 `_push_all_registers` 按"已使用通道"过滤，空通道不发包、不出现在本命令默认列表。
- 丢包率 = 丢包数 / 发包总量 ×100%（发包总量为 0 时显示 `-`）。丢包计数为 **16 位，饱和封顶于 65535 不回绕**——封顶后显示的百分比失真（真实丢包 ≥ 65535），须清零重计。
- 断链期间（`bit31=1`）：发送错误为末次成功 POLL 的快照（陈旧），接受错误随每笔失败应答持续累积。
- 计数在 STC32G 重启时清零（`channels_init` 清主控自身计数 + `FT_STATS_CLEAR` 帧清小板 `tx_err_count`）；运行期经 `CLEAR=1` 清零（见下）。
- `CLEAR=1`：**先报当前值再清零重新累计**（长压测分段测丢包率用）。指定 `CHANNEL` 清该通道，省略清全部远端 P1..P10。机制：写每通道 `0x28` 诊断寄存器（`REG_DIAG_STATS_CLEAR`），发包总量 / rx_loss 即时清零（bit31 断链镜像按当前状态保留）；tx_loss 待固件经 `FT_STATS_CLEAR` 帧清小板 `tx_err_count` 后归零（帧 ACK 前极短窗口内回读可能仍见旧值）。
- 本地 P0 不经 UART、无小板，三项恒 0（命令跳过 P0）。

### `STC_IO_API_STATS`

统计**主机（klippy）向每通道发送的 SPI 请求数**：读帧 / 写帧 / 合计及全部通道总量。排查用：看哪个通道请求量异常（空通道被轮询、轮询周期过快、写合并失效等）。

```
STC_IO_API_STATS [EXPANDER=<名称>] [CHANNEL=<P0..P10|0..10>] [RESET=0|1]
```

- **主机侧内存计数**（klippy 启动起累计），读计数零额外 SPI 事务；与 `STC_IO_STATS` 互补：那是 STC32G 固件侧对小板 UART 的发包/丢包（下游一层），本命令是主机对 STC32G 的 SPI 请求（上游一层）。
- **读** = `spi_transfer` 读帧，含错位重试（每次尝试都是真实发出的请求）；覆盖输入轮询 / ADC 轮询 / 心跳 / 手动 `STC_IO_READ` 等。
- **写** = `spi_send` 写帧，批量拼帧按帧逐个计数（非事务数）；覆盖 `SET_PIN` / `SET_LED` / 配置重推 / link_lost 重推等。
- 指定 `CHANNEL` 读单通道；省略则列出所有非零通道 + 总计行。
- `RESET=1` 先报当前值再全部清零重新累计（对比"打印中 vs 空闲"请求量时用）。
- `STC_IO_REG_TEST` / `STC_IO_PERF` 的裸 `spi_xfer` 诊断读不计入。

### `STC_IO_SET_ACTIVE`

多热端工具切换：设定/清除活动通道映射（详见「通道映射与挂起」）。

```
STC_IO_SET_ACTIVE [EXPANDER=<名称>] CHANNEL=<P1..P10|NONE> [REPUSH=0|1]
```

- `CHANNEL`：要映射到公共通道的逻辑通道（该工具的停靠通道）；`NONE`/`OFF`/`-` 清除映射（恢复全恒等，旧活动工具停靠线自动恢复）。不能是 P0。
- `REPUSH`：默认 `1`，换映射后按新映射全量重推 `reg_dict`——换接瞬间小板断电复位寄存器全丢，公共线新小板与停靠线旧小板都需恢复配置（含停靠保温的末次目标状态）。`0` 不重推（先按旧映射 flush 在途延迟写）。
- 自动挂起新活动工具的空停靠槽（免空槽 2ms/轮超时噪声）、恢复旧活动工具的停靠线（探活 + 全量重同步）；公共通道的挂起与恢复由换头插件在换接窗口管理（见 `STC_IO_SUSPEND`）。

### `STC_IO_SUSPEND`

挂起/恢复通道的固件 UART 轮询（`REG_DIAG_CH_SUSPEND=0x27`）。

```
STC_IO_SUSPEND [EXPANDER=<名称>] CHANNEL=<P1..P10|ALL> [ENABLE=0|1]
```

- `ENABLE=1`（默认）挂起：固件停止在该通道 UART 线收发（不发不收），通道立即标失联（STATUS 如实上报，不静默冻结旧值）。用途：① 换接窗口静默公共通道（双触点同时接触 → 两线 TX 推挽互打 + 幽灵应答）；② 静默无小板的空通道（免每轮 2ms 超时 + rx_loss 噪声，拖慢同 UART 其他通道）。
- `ENABLE=0` 恢复：固件发 ADC_CFG 短帧探活，首次成功应答走失联恢复路径全量重同步（小板若断电复位过寄存器全丢，整表重推后自动恢复）。
- `CHANNEL=ALL` 作用于全部远端通道 P1..P10。手动挂起的位不会被 `STC_IO_SET_ACTIVE` 的自动管理覆盖，须手动恢复。

### 全拉线模式（不配置 `common_channel`）

每个热端独立走线到自己的通道（小板不随工具移动），没有工具头触点公共通道。此时 `[spi_stc_io <名称>]` 只需照常给各通道配引脚，不写 `common_channel`，插件行为如下：

- **无通道映射**：`STC_IO_SET_ACTIVE CHANNEL=P<n>` 不再改写 SPI CH 字节，只登记"当前活动工具"，`get_status` 的 `common_channel` 为 `null`、`channel_map` 为空。
- **不自动挂起**：活动工具的小板就在自己的线上，不挂起任何通道；`initial_active_channel` 不能配置（它只用于恢复到公共通道的映射，配置会报错）。
- **链路看门狗只做热敏开路联锁**：映射自动同步和修复步不运行，`watchdog_tool_macro` 不需要配置，`watchdog.last_result` 恒为 `wired`。
- **热端功率分配仍然可用**：`heater_power_budget` 把除活动工具以外的热端都算作坞内热端（详见「热端功率分配」）。换工具时在宏里调用 `STC_IO_SET_ACTIVE CHANNEL=P<新工具通道>`，新工具的热端才不限功率；不调用则所有热端一起受限。

两种模式可以并存于不同的 `[spi_stc_io <名称>]` 实例：配置了 `common_channel` 的实例按触点模式工作，没配置的按全拉线模式工作。

### `STC_IO_WAIT_LINK`

阻塞等待通道链路到达期望状态（换头插件判定换接成功/停靠坞为空，支持重试循环）。

```
STC_IO_WAIT_LINK [EXPANDER=<名称>] CHANNEL=<P1..P10> [TIMEOUT=5] [EXPECT=LINKED|LOST] [ERROR=0|1]
                 [FIRST_TIMEOUT=<秒>] [RETRY=<gcode>] [MAX_RETRY=0] [RETRY_WAIT=0]
```

- `EXPECT=LINKED`（默认）：等链路恢复（`STATUS_LINK_LOST` 镜像变 0）。SET_ACTIVE + 恢复公共通道后在 1~2 个轮询周期内返回 = 小板已接到位并完成重同步；超时仍断链 = 换接失败（小板没接到/接触不良），抛错中断宏（应停在安全位置）。
- `EXPECT=LOST`：等链路确认断开（放回热端前确认目标停靠坞位为空，防撞机）。先静置 0.5s 跳过通道恢复探活窗口（在位小板恢复期间可能短暂报失联，立即确认会把占用的坞位误判为空），再连续 2 次强制直读断链才确认（单次读可能撞上探活/瞬态）；超时仍链接 = 坞位被占用（或链路不稳），抛错。
- `FIRST_TIMEOUT`：首轮等待的超时时间，默认与 `TIMEOUT` 相同；仅对 `EXPECT=LINKED` 有意义。若配置 `RETRY`，重试动作后的后续轮次仍使用 `TIMEOUT`。
- `ERROR=0`：超时不抛错只提示（开机链路探测等需要无错分支的场合），调用方随后从 `printer['spi_stc_io <名>'].link_lost` 读最终镜像状态分支。
- `RETRY=<gcode>`（仅 `EXPECT=LINKED`）：本轮超时后执行该 gcode（如换头插件的重新抓放动作），静置 `RETRY_WAIT` 秒后进入下一轮等待（每轮重新计时 `TIMEOUT`），直到链路恢复 / `MAX_RETRY` 用尽（按 `ERROR` 语义抛错或提示）/ RETRY gcode 自身抛错（异常原样上抛中止整个调用链）。`MAX_RETRY=0`（默认）= 无限重试直到链路成功。RETRY gcode 经 `run_script_from_command` 执行——每次从全新宏调用栈进入，**绕开 gcode_macro 的宏自递归保护**（`in_script`）：换头插件"校验失败→重抓→再校验"的回环因此在本命令内闭环，而非宏层递归。RETRY gcode 须为**纯动作不带链路校验**（其内再嵌 `WAIT_LINK RETRY` 会逐轮加深 Python 调用栈）。换头插件的重新抓放就是在它的确认流程里完成这类循环的，见 [README_stc_toolchanger.md](README_stc_toolchanger.md)。
- 等待期每个迭代强制直读一次该通道刷新链路镜像（经逻辑→物理通道映射，不依赖背景轮询，未配引脚的通道也能判定）；从未使用的通道先补写一次 DIR 缓存强制使能固件轮询（空线 2ms 超时即标失联，否则 link_lost 初始 0 = 假"在位"），静置 0.2s 等首个轮询周期后再判定；挂起中的通道报错（固件不收发该线，无从判定）——挂起检查每轮等待开始时重做（RETRY gcode 可能改过映射/挂起状态）。
- 实现：`reactor.pause` 让出主线程，期间 ADC/输入轮询定时器正常推进（与 M109 等温同机制），不阻塞其他任务。

## SPI 寄存器协议

STC32G 为 SPI 从机（**Mode 3**，MSB first，与固件从机 SPCTL=0x4F 一致，见上文 `spi_mode`）。采用 **2 字节寄存器地址** `[CH, REG_TYPE]`。`REG_TYPE` 字节编码：`bit7`=读（`0x80`）、`bit6`=32-bit 事务（`0x40`，见下）、`bits0-5`=reg_type（`0x3F`）。

```
16-bit 写 (4 字节): [CH, REG_TYPE & 0x3F,           DATA_H, DATA_L]
16-bit 读 (6 字节): [CH, REG_TYPE | 0x80,           0,0,0,0]
   返回:             [dummy, dummy, STATUS, DATA_H, DATA_L, filler]
   解码:             STATUS = resp[2]; value = (resp[3]<<8)|resp[4]

双 16-bit 读 (7 字节): [CH, REG1 | 0x80, REG2, 0,0,0]
   返回:                       [dummy, 0x00, STATUS, V1H, V1L, V2H, V2L]
   解码:                       STATUS = resp[2]; v1 = (resp[3]<<8)|resp[4]; v2 = (resp[5]<<8)|resp[6]

32-bit 写 (6 字节): [CH, 0x40 | REG_TYPE & 0x3F,     D0H, D0L, D1H, D1L]
32-bit 读 (8 字节): [CH, 0xC0 | REG_TYPE,           0,0,0,0,0,0]
   返回:             [dummy, dummy, STATUS, D0H, D0L, D1H, D1L, filler]
   解码:             STATUS = resp[2]; v0 = (resp[3]<<8)|resp[4]; v1 = (resp[5]<<8)|resp[6]
```

**32-bit 写**仅对 `REG_PIN_F0_BASE+n`（`0x07+n`，n=0..11）有效：`D0`→`F0[n]`（PWM_PERIOD / R·G）、`D1`→`F1[n]`（PWM_DUTY / B）。一次写完 PWM 引脚的 period+duty，或 RGB 的 R/G+B（WS2812 借用槽位，可配置默认 9）。`F1[n]` 寄存器索引 = `reg_type + 12`（`F1_BASE - F0_BASE = 12`）。**32-bit 读**还支持诊断 LO 寄存器一次取 32-bit 计数：`MAXLOOP_LO`(0x20) 返回 `maxLoopTime` 低/高 16 位并清零（max-reset）；`LOOPCNT_LO`(0x22) 返回 `loopCount` 低/高 16 位（不清零）。原子读消除 LO/HI 分读间计数被更新的竞态。其它 reg_type：32-bit 写忽略，32-bit 读返回 0。

**双 16-bit 读**利用 16-bit 读里**字节 2 恒为 0 的哑元字节**作判别：非 0 即第二寄存器地址 `REG2`，帧从 6 字节变 7 字节，一次事务返回两个 16 位值。`REG1` 同 16-bit 读（含诊断寄存器语义），`REG2` **仅影子表寄存器**（`< 0x1F`，如 `REG_INPUT`/`F0[n]`）有效，表外/诊断 reg 返 0。典型用途：ADC 轮询捎带 `REG_INPUT`（`_pack_dual_frames` 打包），省独立的 INPUT 批量读。错位检测用 `resp[1]`（固件入口硬编码 `0x00`）替代 16-bit 读的 `resp[5]` filler（双读 `resp[5]`=V2H 可为任意值）。

> **版本配套**：主机驱动与本仓库根目录的 STC32G 固件（`.hex`）须配套使用，固件按仓库里的最新版本烧录。主机 V1.10.0 起通道路由改由固件执行，**须搭配固件 V1.8.0 及以上**，不能与旧固件混用。

`STATUS` 位：`bit0` = 本通道 STC8H 小板失联（单总线无响应）；`bit1` = STC32G 刚重启（`boot_sync_flag!=0`，全局位，每帧 STATUS 捎带，见下文「STC32G 重启自动恢复」）；`bit7` = STC32G SPI 写队列溢出。

| REG_TYPE | 名称 | 读写 | 含义 |
| --- | --- | --- | --- |
| `0x01` | DIR | RW | bits 0-15，1=输入，0=输出（前 12 脚带数据槽位，12-15 纯 IO） |
| `0x02` | DATA | RW | bits 0-15，数字输出电平 |
| `0x03` | PULLUP | RW | bits 0-15，上拉使能 |
| `0x04` | INPUT | RO | bits 0-15，输入引脚实时电平（轮询读回） |
| `0x05` | PWM_EN | RW | bits 0-11（取消分区，任一真 IO 可 PWM；WS2812 借用某槽位 bit 触发，槽位可配置默认 9） |
| `0x06` | ADC_EN | RW | bits 0-11（取消分区，任一真 IO 可 ADC；后 4 脚无数据槽位不支持） |
| `0x07+n` | F0[n] | RW/RO | n=0..11：PWM_PERIOD(PWM模式,可写) / ADC_VAL(ADC模式,只读,0..adc_max)。单线帧固定发全 12 个（无 mask）。**被 WS2812 借用的槽位复用为颜色 R/G（高/低字节）** |
| `0x13+n` | F1[n] | RW/RO | n=0..11：PWM_DUTY(PWM模式,可写,0..period) / 调试(ADC模式,只读)。单线帧固定发全 12 个。**被 WS2812 借用的槽位复用为颜色 B**；F1 不承载诊断计数（丢包数存独立数组 `ch_tx_loss[]`，经 `0x26` 读取） |
| `0x20` | DIAG_MAXLOOP_LO | RO | 固件全局：`maxLoopTime` 峰值。**32-bit 读**返回低/高16位并清零（max-reset）；16-bit 读已废返 0 |
| `0x22` | DIAG_LOOPCNT_LO | RO | 固件全局：`loopCount` 累计。**32-bit 读**返回低/高16位（不清零）；16-bit 读已废返 0 |
| `0x24` | DIAG_BOOT_FLAG | RW | 固件全局：重启握手标志。固件启动置 `0xA5A5`，**主机通过每帧 STATUS `bit1` 捎带检测**（不专读此寄存器），检测后写 `0` 清零并重推全量配置；寄存器本身保留供 `STC_IO_READ_RAW` 调试直读（见下文「STC32G 重启自动恢复」） |
| `0x25` | DIAG_TX_TOTAL_LO | RO | 每通道：发包总量（`ch_tx_total`）。**32-bit 读**返回低/高16位（高16的 bit15=断链镜像）；16-bit 读返 0。见 `STC_IO_STATS` |
| `0x26` | DIAG_LOSS | RO | 每通道：发送/接受错误计数打包。**32-bit 读** v0=发送错误（`ch_tx_loss`=小板 `tx_err_count`，POLL 回传）、v1=接受错误（`ch_rx_loss`=应答超时+CRC错）；16-bit 读返 0。主控重启后经 `FT_STATS_CLEAR` 帧清小板计数（见下文帧表） |
| `0x27` | DIAG_CH_SUSPEND | RW | 通道挂起掩码（多热端工具切换）：16-bit 读写，bit ch=1 停止轮询物理通道 ch（bit0=P0 本地被固件屏蔽）。见 `STC_IO_SUSPEND` |
| `0x28` | DIAG_STATS_CLEAR | WO | 每通道：运行期清链路统计：16-bit 写任意值（CH 字节寻址通道）即清 `0x25`/`0x26` 三计数（bit31 断链镜像按当前 link_lost 保留），并置 `DIRTY_STATS_CLEAR` 经 `FT_STATS_CLEAR` 帧清小板 `tx_err_count`（防下轮 POLL 旧值回填 tx_loss）。不置 enabled。读返 0。见 `STC_IO_STATS` 的 `CLEAR=1` |

`0x20`/`0x22` 为固件全局性能诊断寄存器（`>= REG_TABLE_SIZE`，不占各通道 regs 表，通道无关），`STC_IO_PERF` 经 32-bit 读访问（`0x20` 读后清零 `maxLoopTime`）；`0x21`/`0x23` 未分配（原 HI 高半位并入对应 LO 的 32-bit 读）；`0x24` 为重启握手标志（见下文）；`0x25`/`0x26` 为每通道链路可靠性统计（`ch_tx_total`/`ch_tx_loss`/`ch_rx_loss` 独立数组，不经各通道 regs 表/pin 槽位，经 CH 字节寻址），`STC_IO_STATS` 经两次 32-bit 读访问；`0x27` 为通道挂起掩码，`0x28` 为清链路统计，`0x29` 为逻辑通道路由（写：该逻辑通道使用的物理线号；读：当前线号，固件 V1.8.0）。其余 16 位寄存器大端传输（H 字节在前），标量寄存器有效位：DIR/DATA/PULLUP/INPUT 全 16 位，PWM_EN/ADC_EN 低 12 位（后 4 脚无数据槽位）。

## SPI 请求合并流程

本节描述**主机侧如何把多个寄存器访问请求合并进单次 SPI 事务**，以省掉每事务的固定开销（Klipper 命令调度 + MCU 往返 + CS 翻转）。合并 = 拼帧 + 切片 + 串行化，配合固件逐帧重入的 SPI ISR，主机侧零改动适配。

### 合并的固件前提：逐帧重入 ISR

STC32G 固件 SPI ISR（`stc32g/spi_stc32_io_master.c` 的 `SPI_ISR`）是**线性/逐帧重入**版：

- 每帧 byte0=CH 触发一次 SPI 中断；ISR 内用 `WAIT_BYTE()` 轮询同步收/发完该帧的全部字节（16-bit 写 4B / 16-bit 读 6B / 双 16-bit 读 7B / 32-bit 写 6B / 32-bit 读 8B），处理完到 `spi_done` 返回；
- 帧结束 phase 回 0，**下一帧 byte0 重新触发中断**，按 byte1 的 REG（`bit7`=READ、`bit6`=SIZE32）自适应本帧类型；16-bit 读帧再按 byte2（0=哑元单读 / 非0=REG2 双读）自适应帧长。

因此主机把 N 个完整帧拼接进一次长 CS 脉冲（一次 `spi_transfer`/`spi_send`），从机逐帧循环处理，响应也按帧长切片。**零固件改动**即可合并。

> 注：固件早年用 `spi_xact_phase` 状态机版，后演进为线性轮询版（注释"线性版不再用 spi_xact_phase 状态机"）。对外行为一致（每帧 phase 复位），故主机侧注释里"phase 状态机按帧循环"的说法仍成立。

### 切片约束（为什么必须分批）

Klipper 单命令报文上限 `MESSAGE_MAX=64B`（`klippy/msgproto.py`），扣头尾开销后**单条 `spi_send`/`spi_transfer` 的 data ≤ 56B**。拼超长（如全量 11 通道×5 寄存器=220B）会被 `check_packet` 判 `msglen>64` 拒收：连接期致失步（klipper 起不来）；运行期致读超时退化。故批量必须按帧数切片成多条命令：

| 帧类型 | 帧长 | 每批帧数 | 常量 |
| --- | --- | --- | --- |
| 16-bit 写 | 4B | 6 帧 = 24B | `SPI_WRITE_BATCH_REGS = 6` |
| 16-bit 读 | 6B | 4 帧 = 24B | `SPI_READ_BATCH_REGS = 4` |

每批 24B（写 6 帧×4B / 读 4 帧×6B），远低于 56B 上限，是主动缩短下包长度的保守取值（缩短单次 CS 脉冲与单事务字节数，代价是事务数增多）；`spi_stc_io.py` 中 `SPI_WRITE_BATCH_REGS` / `SPI_READ_BATCH_REGS` 常量的注释有完整推导。

### 四套合并机制

#### 1. 批量写 `_push_all_registers()`

用途：`handle_connect` 初次连接 + STC32G 重启后状态重推（见后文「STC32G 重启自动恢复」）+ `STC_IO_SET_ACTIVE` 换接后按新映射重推。

做法：遍历 `reg_dict` 缓存，把所有可写 16-bit 帧拼成字节流 `[ch, reg&0x7F, DH, DL]`，按 `SPI_WRITE_BATCH_REGS*4=24B` 步长切片，逐片 `spi_send`。含 `reg_dict` 里全部可写键：标量寄存器（DIR/DATA/PULLUP/PWM_EN/ADC_EN）+ 已配置 PWM 引脚的 `F0[n]`/`F1[n]` 与 WS2812 黑帧预置槽位（16-bit 单帧下发）。只读寄存器（`_is_readonly`，如 ADC 模式脚的 F0/F1）跳过。

替代了逐个 `send_register` 的 N 次事务，且强制写（不经值变化去重），保证重启后状态完整重推。

#### 2. 批量读 `_read_batch_16()` / `_read_batch_dual()`

用途：`_input_poll_event`（一次读所有有回调通道的 INPUT，`_read_batch_16`）、`_adc_poll_event`（一次读所有到期 ADC 通道的 `F0[n] + REG_INPUT`，`_read_batch_dual` 双读捎带）。

做法：把多个读帧拼进一次 `spi_transfer`——16-bit 帧 `[ch, reg|READ, 0,0,0,0]` 按 `SPI_READ_BATCH_REGS=4`（6B/帧）切片，双读帧 `[ch, reg1|READ, reg2, 0,0,0]` 按 `SPI_DUAL_READ_BATCH_REGS=4`（7B/帧）切片；响应按对应帧长（6/7 字节）切片，每帧独立 `_decode_read_response`/`_decode_dual_response` + `_spi_misaligned`/`_spi_misaligned_dual` 检测。N 个寄存器 → `ceil(N/4)` 次事务，替代 N 次 `read_register_with_status`。

**ADC 捎带 INPUT + 同通道多 ADC 配对**：`_adc_poll_event` 先按通道分组打包双读帧（`_pack_dual_frames`）——同通道多个到期 ADC 的 `F0[n]` **两两配对一帧**（帧数从 N 降到 ~ceil(N/2)）；有输入回调的通道**每轮恰带一帧 INPUT**（落单 F0 与 INPUT 配对；F0 全配对完时 INPUT 独占一帧、reg2 重复读 F0 填充——双读 reg2 须非 0，重复读影子寄存器无副作用）。INPUT 值经 `_process_input_read`（变更检测 + 回调，`_input_cache` 异或检测幂等）消费；`_input_poll_event` 跳过「存在轮询周期 ≤ 输入周期（50ms）的 ADC」的通道——其 INPUT 已由 ADC 轮询以相同或更快节奏代刷（故有回调通道每轮必带 INPUT，一轮不漏），省一次独立批量 transfer。ADC 更慢（如加热器 300ms）的通道仍在 `_input_poll_event` 轮询，按钮延迟不劣化。

**错位退化**：某帧 `misaligned=True` 不拖累整批，交回调用方对该帧单帧重读（`read_register_with_status` / `read_dual_register`，内含 `SPI_READ_RETRIES=8` 次重试）。保持批量方法纯粹，且退化只针对真正错位的帧。

#### 3. 32-bit 配对写 `send_register_32()`

用途：PWM period+duty 同变、RGB R/G+B 一次写。

做法：`F0[n]`+`F1[n]` 配对，6 字节 `[ch, 0x40|reg&0x3F, D0H, D0L, D1H, D1L]` 一次事务（`bit6`=SIZE32 标志），原子且省一次 SPI 事务。ADC 模式脚只读不下发。

调用点：`SPIStcIO_pwm.set_pwm`（固件 PWM 模式）在 period+duty 同时变化时走 32-bit 写 `F0[n]+F1[n]`；仅 duty 变化时走 16-bit 写 `F1[n]`（经延迟合并，见机制 4）。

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

加热器安全：单引脚（bang-bang 加热器典型）走 IDLE 即时发，零延迟；批量场景后续写 ≤1ms 延迟相对加热控制周期（≥100ms）可忽略。主机侧看门狗（`maximum_mcu_duration`）按 `set_digital` / `set_pwm` 调用计时而非下发时机，不受影响——pwm 数字模式的调制器每 tick 重臂看门狗（Heater 的 MIN_PWM_CHANGE 抑制可 >2s 不调 set_pwm，不能靠 set_pwm 喂狗），`klippy:shutdown` 时调制器同步停止并强制关断（防持续写 DATA 喂活 master spi_watchdog 阻其安全清零）；shutdown 同步 flush + 固件 2s 兜底，关停语义不退化。

### 串行化：`_ReactorMutex`

所有 `spi_transfer`（读）共用同一 MCU oid 的 `('spi_transfer_response', oid)` 回调槽。若两个读并发（一个在 `spi_transfer` 的 `completion.wait()` 让出 reactor 时，另一定时器/命令的读也启动），后者会覆盖前者的回调槽：前者的响应落到后者手里（错读），且先结束者删除该槽，后结束者 cleanup 时 `del` 抛 `KeyError` → gcode except → `invoke_shutdown` 关停打印。

`spi_xfer()` 是所有 SPI 读的**唯一入口**：先 `acquire()` 互斥锁，再调底层 `_spi.spi_transfer`。锁被占用时通过 `completion.wait()` 让出 reactor（其他定时器/IO 照常调度），被唤醒后重新检查 `_busy`（可能输给另一被唤醒者则重新排队等待）。非重入：持锁者不得再次 `acquire`（死锁）——仅 `spi_xfer` 单一入口持锁，其下只调底层 `_spi.spi_transfer` 不会再回 `acquire`，故无嵌套。

这样心跳 / 输入轮询 / ADC 轮询 / 手动 `STC_IO_*` 命令的批量读全部串行化，杜绝并发踩回调槽。

### 错位检测与重读

SPI 读可能因 SS 毛刺/相位错位导致字节流整体移位。检测与恢复：

- **`_spi_misaligned()` / `_spi_misaligned_32()` / `_spi_misaligned_dual()`**：合法通道（0..10）读到 `STATUS_SPI_ERROR` 不可能（固件仅在 `CH>=NUM_CHANNELS` 时置 `bit7`），命中即错位；filler（16-bit 在 `resp[5]`、32-bit 在 `resp[7]`）固件硬编码 `0x00`，非 0 即错位；双读无 filler，改查 `resp[1]`（固件 ISR 入口硬编码 `SPDAT=0x00`）。任一异常即该次读不可信。
- **`_read_with_retry()` / `_read_with_retry_32()` / `read_dual_register()`**：单帧读错位自动重读，最多 `SPI_READ_RETRIES=8` 次；耗尽后限频 5s 告警提示查 SS(P1.2) 线噪声/上拉/接线。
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
| `FT_IO_SYNC` 0x01 | DIR(2)+DATA(2)+PULLUP(2)=6B（16 位位图，含 12-15 纯 IO 脚） | INPUT(2) |
| `FT_PWM_CFG` 0x02 | PWM_EN(2,bits0-11)+12×period(24)=26B | 无 |
| `FT_PWM_DUTY` 0x03 | 12×duty(24)=24B（被 WS2812 借用的槽位 F1[n] 含颜色 B；R/G 在 F0[n] 走 FT_PWM_CFG） | 无 |
| `FT_ADC_CFG` 0x04 | ADC_EN(2,bits0-11)=2B | 无 |
| `FT_STATS_CLEAR` 0x06 | 无 | 无 |
| `FT_POLL` 0x05 | 无 | INPUT(2) + 使能位 ADC_VAL(每位2B) + 诊断(2B) |

> WS2812：颜色借用可配置数据槽位 `n`（默认 9）——`F0[n]`=pwm_period[n]（高字节 R、低字节 G），`F1[n]`=pwm_duty[n]（=B）；触发 `PWM_EN bit<n>`。实际驱动哪个物理引脚由小板固件决定（主机只管往槽位写颜色）。`F0[n]` 随 `FT_PWM_CFG`、`F1[n]` 随 `FT_PWM_DUTY` 下发；由 raw 寄存器写驱动（`REG_PWM_EN` 置 bit\<n\> + `REG_PIN_F0_BASE+n` + `REG_PIN_F1_BASE+n`），`SPIStcIO.set_ws2812_rgb`（`[spi_stc_io_led]`/`SET_LED` 调用）封装此操作（换色一次 32-bit 写（`send_register_now_32` 原子下发 `F0[n]`+`F1[n]`，`set_register` 仅更新缓存不下发）。
> `FT_POLL` 应答末尾 2 字节 = 小板累计传输错误次数（主机->小板请求丢包 = 小板 `tx_err_count`），STC32G 存入独立数组 `ch_tx_loss[]`，经 32-bit 读 `0x26` v0 取（`STC_IO_STATS`）。
> `FT_STATS_CLEAR`（0x06）：**STC32G 重启清链路统计**——小板不随主控重启，其 `tx_err_count` 旧累计值会经首轮 `FT_POLL` 回填 `ch_tx_loss` 污染新会话丢包率。主控 `channels_init` 置 `DIRTY_STATS_CLEAR`，通道使能后**最高优先级**首发本帧（抢在首次 `FT_POLL` 之前），小板清 `tx_err_count`；ACK 才清 dirty（失败/失联重发保障送达，失联放弃其他重发时保留本位）。**运行期复用**：主机写 `0x28` 后固件对每通道再置 `DIRTY_STATS_CLEAR` 走同一通路清小板计数（`STC_IO_STATS CLEAR=1`）——只清主控侧会被下轮 `FT_POLL` 旧值立即回填。

## STC32G ↔ STC8H 同步机制

STC32G 自身**不实现任何 IO 功能**，只是一个带影子寄存器表的「数据转发器」：下行用 dirty 标志懒转发（变了才发、发成功才清、失败重发），上行用周期 POLL 拉取（小板被动回 INPUT/ADC/错误计数）。两边通过 `channels[ch].regs[]` 影子表解耦--Klipper 只读写影子，小板只执行/上报，STC32G 负责把差异推下去、把状态拉回来。

```
Klipper MCU ──SPI──▶ STC32G (转发器, 影子表 channels[ch].regs[]) ──单线UART──▶ STC8H 小板×10
                       4 个硬件 UART + 引脚复用 = 10 路 (P1..P10), 各自独立状态机并行轮询
                       P0 = 本地节点 (STC32G 自身 4 路风扇, 不经 UART)
```

UART 与通道映射（`uart_ch_list`）：UART1 = P1,P2,P6,P10（4 路）｜UART2 = P5,P7 ｜UART3 = P3,P9 ｜UART4 = P4,P8。4 路并行，各自 round-robin 轮转其挂的通道。

### 下行（Klipper → STC8H）：dirty 标志懒转发

1. Klipper 通过 SPI 写寄存器，STC32G 在 SPI 中断里存入 `channels[ch].regs[]` 并按寄存器类型置 `dirty_mask` 位（`DIRTY_DIR`/`DIRTY_DATA`/`DIRTY_PULLUP`/`DIRTY_PWM_CFG`/`DIRTY_PWM_DUTY`/`DIRTY_ADC_EN`）。**只改缓存，不立即发 UART**。另有 `DIRTY_STATS_CLEAR`（`channels_init` 对远端通道重启时置位，非 SPI 写触发，见帧表 `FT_STATS_CLEAR`）。
2. 每个 UART 状态机 round-robin 轮到某通道时，`build_req_frame` 按 dirty 优先级选帧：`STATS_CLEAR > IO_SYNC > PWM_CFG > PWM_DUTY > ADC_CFG > POLL`。有配置变更先发变更帧，都没变更且未到 `MAX_POLL_GAP` 则发 `FT_POLL`。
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
- **`pwm` 数字模式可用于加热器**：允许 `maximum_mcu_duration`，由主机侧看门狗超时关断 + delta-sigma 时间比例调功提供 PID 比例执行权（详见上文「加热器」一节）。注意主机侧看门狗不保护 MCU↔STC32G 链路掉线；反相脚（`!`）非崩溃安全，须硬件栅极下拉。
- **`hardware_pwm: true` 的固件 PWM 模式不可用于加热器**：无主机看门狗，固件 `spi_watchdog` 也不清 PWM_DUTY。
- **`digital_out` 可用于 bang-bang 加热器**：允许 `maximum_mcu_duration`，由主机侧看门狗超时关断（详见上文「加热器」一节）。
- **ADC 可用于加热器温度传感器**：`adc` 引脚可做 extruder / heater_bed 的 `sensor_pin`，由主机侧范围检查（1s 启动预热 + 异常宽限后）在连续越界 `range_check_count` 次时 `invoke_async_shutdown` 停机（详见上文「ADC 用于加热器温度传感器」）。注意主机侧保护不替代独立硬件过温保护。

## STC32G 重启自动恢复

STC32G 任意复位（上电 / 看门狗 / 软件复位）后，固件 `setup()` 把全部通道影子寄存器清成默认（全输入、`enabled=0`、`dirty=0`），自身**不保存也不恢复**任何 IO 状态（EEPROM 配置路为空壳）。主机侧缓存却仍以为各引脚已是目标值，而 `set_digital` 仅在值变化时才下发——若无专门机制，重启前点亮的 LED / 开着的加热器会**静默失效**（主机不重发，引脚一直关着）。

本模块通过**握手标志 `REG_DIAG_BOOT_FLAG`(0x24)** 自动恢复，重启信号搭每帧 SPI 响应的 STATUS `bit1` 捎带，**零额外读开销**：

- 固件每次启动置 `boot_sync_flag = 0xA5A5`；只要该值非 0，固件在每帧读响应的 STATUS 里置 `bit1`（`STATUS_REBOOTED`）。
- 主机在既有的定期读（1s 心跳读 P0 自检口，活动期有事不发自动延后；若有输入/ADC 引脚则 50ms/100ms 轮询）中检查 STATUS `bit1`，**无需为重启专发一次读**。命中即判定 STC32G 刚重启：**先写 `0` 清零固件标志，再重推 `reg_dict` 全量寄存器**（DIR/DATA/PULLUP/PWM_EN/ADC_EN/F0/F1，复用 `handle_connect` 的推送逻辑）；固件重启后挂起掩码清零，`_check_reboot` 一并补发挂起掩码（空槽静默/换接窗口静默恢复原状），并复位链路状态镜像为保守全断。
- 重推后各通道重新 `enabled=1` + `dirty`，STC32G 轮询自然把配置下发到 STC8H 小板；LED / 风扇 / bang-bang 加热 / PWM / ADC 在 ≤1s 内恢复（有输入/ADC 轮询时 ≤100ms）。
- **链路统计同时清零**：`channels_init` 对每个远端通道置 `DIRTY_STATS_CLEAR`，通道重新使能后**最高优先级**首发 `FT_STATS_CLEAR` 帧清小板 `tx_err_count`（小板不随主控重启，旧累计值会经首轮 `FT_POLL` 回填 `ch_tx_loss` 污染新会话丢包率；ACK 才清 dirty，失败重发保障送达，见帧表）。`STC_IO_STATS` 因此从每次 STC32G 固件重启起重新计。

**先清后推** + 0.5s 重推冷却保证自愈：若推送期间 STC32G 再次重启，新启动重新置 `0xA5A5`，冷却到期后下次轮询仍能捕获并重推，最终收敛到完整配置（最坏延迟约一个冷却期 0.5s）。

**限制**：

- **检测延迟**：有输入/ADC 引脚时 ≤100ms（轮询），否则 ≤1s（心跳）。期间数字输入轮询可能读到 STC32G 默认 `INPUT=0`，触发一次瞬态"输入变低"回调（如断料传感器假报缺料）；ADC 读到 0 落在异常宽限期内（宽限内不计数、沿用末次温度），单次重启不致误显误停机。事件罕见、非危险、可接受。
- 本机制只补 **STC32G -> 主机** 这个方向。主机（Klipper）自身失联仍由固件 `spi_watchdog_check`（2s 无 SPI 则清 DATA，加热器关断）兜底；STC8H 小板掉线由固件 `link_lost` 强制全量重同步兜底。
- 不替代独立硬件过温保护 / 熔断。

## 换头插件 stc_toolchanger

同仓库的 `stc_toolchanger.py` 是触点方案换热端插件，与本扩展板集成，支持触点热端、拉线热端和本地热端（加热直连主 MCU）混用。
它有自己的说明文档：[README_stc_toolchanger.md](README_stc_toolchanger.md)，配置示例见
[config/stc_toolchanger.cfg](config/stc_toolchanger.cfg)。不使用换头功能时不需要配置它。

## 测试

本机没有 Klipper 运行依赖时，可以用冒烟测试检查插件的判断逻辑（用空壳对象代替 Klipper 和扩展板）：

```bash
python -B spi_stc_io/test/test_wired_mode.py    # 全拉线 / 触点模式、断链保护、链路探测
```

真实运动和扩展板链路需要在机器上验证。

## 更新

- **Moonraker 托管**：前端更新页面直接升级，无需手动操作。
- **手动更新**：

```bash
cd ~/spi_stc_io
git pull
```

符号链接安装方式下 `git pull` 即时生效（复制安装方式需重跑
`bash ./klipper/install.sh`），之后重启 klipper 并用 `STC_IO_VERSION` 确认扩展板驱动的版本号，
启用了换头插件时再用 `GET_TOOL_STATUS` 确认它的版本号。

> 注意：Moonraker 更新本插件后只会重启 klipper。若本次更新涉及 STC32G / STC8H
> 固件（`stc32g/`、`stc8h/` 或 `.hex` 有变化），需手动重新烧录对应的板子。

## 卸载

```bash
cd ~/spi_stc_io
bash ./klipper/uninstall.sh
```

卸载脚本会同时移除 `spi_stc_io.py` 和 `stc_toolchanger.py`。并从 `printer.cfg` 删除 `[spi_stc_io ...]` 节与卫星节
（`[spi_stc_io_led ...]` / `[spi_stc_io_button ...]` / `[spi_stc_io_filament_sensor ...]`）
以及其他引用了 `spi_stc_io_<名称>:P<通道>.<引脚>` 引脚的配置，从 `moonraker.conf`
删除 `[update_manager spi_stc_io]` 节，最后重启 klipper。

## 许可证

GNU GPLv3。
- 不替代独立硬件过温保护 / 熔断。
