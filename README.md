# 小螃蟹 SPI IO 扩展板 + 触点方案换热端

嘉立创开源广场：[https://oshwhub.com/cxg01/project_cjhtauiq](https://oshwhub.com/cxg01/project_cjhtauiq)

本项目是一套基于 **STC32G8K64 + STC8H** 的 Klipper SPI 非实时 IO 扩展方案，含两个主机端插件：

- **`spi_stc_io`**（扩展板驱动）：Klipper MCU 经 SPI 连到板载 STC32G8K64，STC32G 作纯转发器，
  用 4 个硬件串口 + 引脚复用拉出 10 路单线串口通道，每通道挂一块 STC8H 小板，提供
  风扇 / LED / 舵机 / 断料检测 / 按钮 / 腔体温度 / 加热器等慢变量 IO、PWM、ADC、WS2812。
- **`stc_toolchanger`**（触点方案换热端插件，可选）：与扩展板集成，支持触点热端、拉线热端、
  本地热端（加热直连主 MCU）混用，含链路确认、开机工具检测、坞坐标测量、断料 / 对刀、
  换头计时统计、定制 Mainsail 前端兼容层等。

版本：扩展板驱动 **V1.9.4**（`STC_IO_VERSION` 查询），换头插件 **V1.4.0**（`GET_TOOL_STATUS` 查看）。

> 适用场景：风扇、LED、舵机、断料检测、按钮、腔体温度等慢变量，以及数字模式加热器。
> 禁止场景：`endstop`、急停等需要 MCU 实时响应的功能。

## 文档导航

| 文档 | 内容 |
|---|---|
| 本文件 `README.md` | 项目总览、安装、主要命令入口 |
| [README_spi_stc_io.md](README_spi_stc_io.md) | 扩展板驱动详解：引脚命名、配置项、WS2812、通道映射、链路看门狗、加热器看门狗、功率分配、全部调试命令、寄存器/帧协议 |
| [README_stc_toolchanger.md](README_stc_toolchanger.md) | 换头插件详解：三种热端、配置项、换头流程、开机检测、测坞、断料 / 对刀、统计与前端兼容层 |

## 安装

主机端插件**不修改 Klipper 固件**；STC32G 主控与 STC8H 小板是独立固件，用仓库根目录的 `.hex` 烧录。

### 方式一：手动安装

```bash
cd ~
git clone https://github.com/chengxg/spi_stc_io.git
# 国内用户: git clone https://gitee.com/chengxiaogang/spi_stc_io.git
cd spi_stc_io
bash ./klipper/install.sh            # klipper 不在 ~/klipper 时: bash ./klipper/install.sh /path/to/klipper
```

安装脚本把 `spi_stc_io.py` 和 `stc_toolchanger.py` 以符号链接方式放入 `klippy/extras/`（不支持时回退复制）。

### 方式二：Moonraker 托管（推荐）

先按方式一安装，再把 [config/moonraker.conf](config/moonraker.conf) 的内容追加到 `moonraker.conf` 并重启 moonraker，
之后在 Mainsail / Fluidd 更新页即可**一键升级**。详见 [README_spi_stc_io.md](README_spi_stc_io.md#安装)。

### 配置与验证

在 `printer.cfg` 添加配置后执行 `RESTART`：

- `STC_IO_VERSION` 确认扩展板驱动已加载（显示 `spi_stc_io: V1.9.4`）。
- 启用换头时再加 `[stc_toolchanger]` 配置节和 `T0` / `UNTOOL` 等宏，用 `GET_TOOL_STATUS` 确认（显示 V1.4.0）。

配置示例：
[config/printer.cfg](config/printer.cfg)（扩展板）、
[config/toolhead_spi_stc_io.cfg](config/toolhead_spi_stc_io.cfg)（工具头外设 + 热端状态灯宏）、
[config/stc_toolchanger.cfg](config/stc_toolchanger.cfg)（换头 + 换头宏）。

## 主要命令

### 扩展板驱动（`spi_stc_io`）

| 命令 | 说明 |
|---|---|
| `STC_IO_VERSION` | 查询驱动与固件版本 |
| `STC_IO_LED PIN=<P1..P10>.<0..11> [RED= GREEN= BLUE=]` | 免配置直接点 WS2812 |
| `STC_IO_LED_MODE CHANNEL=P<n> MODE=<BLINK\|ON\|SLOW\|OFF>` | 小板工作指示灯模式 |
| `STC_IO_STATS` / `STC_IO_API_STATS` | 链路可靠性统计（小板 / SPI 两层） |
| `STC_IO_WATCHDOG` | 链路看门狗状态（只读，不改映射、不运动） |
| `STC_IO_SET_ACTIVE` / `STC_IO_SUSPEND` / `STC_IO_WAIT_LINK` | 多热端通道映射 / 挂起 / 链路等待 |
| `STC_IO_DIAG` / `STC_IO_PERF` / `STC_IO_SPI_TEST` / `STC_IO_READ` 等 | 诊断调试（见驱动文档「G-code 调试命令」） |

### 换头插件（`stc_toolchanger`）

| 命令 | 说明 |
|---|---|
| `STC_CHANGE_TOOL T=<n\|-1>` / `T0`..`Tn` / `UNTOOL` | 切换到指定工具，`-1` / `UNTOOL` 为卸载 |
| `SET_CURRENT_TOOL T=<n\|-1>` | 只修改当前工具记录，不动作 |
| `GET_TOOL_STATUS` | 当前工具、各热端类型 / 通道 / 链路、坞坐标 |
| `TC_BOOT_DETECT` | 重新执行开机工具检测 |
| `GET_TOOL_CHANGE_COUNT` / `RESET_TOOL_CHANGE_COUNT` / `GET_TOOL_CHANGE_STATS` | 换头次数 / 计时统计 |
| `MEASURE_DOCK_POSITION [T=<n>]` / `DOCK_MEASURE_REPORT` / `DOCK_MEASURE_UNLOCK` | 停靠坞坐标测量 |

完整命令、参数和语义见对应文档。

## 仓库结构

```
spi_stc_io/
├── klipper/                    # 主机端插件 (装到 klippy/extras/)
│   ├── spi_stc_io.py               # 扩展板驱动
│   ├── stc_toolchanger.py          # 换头插件
│   ├── install.sh / uninstall.sh   # 安装 / 卸载脚本
├── config/                     # 参考配置
│   ├── printer.cfg                 # [spi_stc_io] 与卫星节示例
│   ├── toolhead_spi_stc_io.cfg     # 工具头外设 + 热端状态灯 _RGB_* 宏
│   ├── stc_toolchanger.cfg         # 换头配置 + T0.. / UNTOOL / M109 宏
│   ├── stc_toolchanger-test.cfg    # 换头压力测试宏
│   └── moonraker.conf              # Moonraker 自动更新配置
├── tools/                      # 社区模块重导入脚本
├── test/                       # 冒烟测试 (不依赖打印机)
├── stc32g/                     # STC32G 主控固件源码 (Keil C51)
├── stc8h/                      # STC8H 小板固件源码 (喷头小板 / 风扇扩展板)
├── *.hex                       # 预编译固件 (主控 / 喷头小板 / 风扇扩展板)
├── README.md                   # 项目总览 (本文件)
├── README_spi_stc_io.md        # 扩展板驱动说明
└── README_stc_toolchanger.md   # 换头插件说明
```

## 许可证

GNU GPLv3。换头插件基于 CX330换热端插件 `my_toolchanger.py` 修改。
