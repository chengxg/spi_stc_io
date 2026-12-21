
/**
 * @file    spi_stc_io_slave_head-V2.c
 * @brief   Klipper SPI IO 扩展 - STC8H 喷头小板固件 V2 (IO 扩展从机, 单线 UART2)
 *
 * 系统拓扑中的角色 (配套主控固件 src/stc32g/spi_stc32_io_master.c,
 * 上位机模块 klippy/extras/spi_stc_io.py, 用法见 spi_stc_io.md):
 *
 *   Klipper MCU ──SPI──▶ STC32G8K64 主控 (纯转发) ──单线 UART2 1Mbps──▶ 本板 (12 IO 从机)
 *
 * 本固件职责: 自主执行 IO / 上拉 / 软件 PWM / 12-bit ADC 采样与平均, 不依赖主控
 *   实时驱动; 作为喷头板还承载加热输出与独立安全保护 (不依赖上位机):
 *   - 超温 / 热敏断线: heater_safety_tick 用 NTC 10ms 慢平均判定 (与 2ms 快平均
 *     解耦, 抗 PWM 耦合尖峰), 触发即锁存 HEATER_FORCED_OFF 强制关断加热棒;
 *   - 24V 欠压: PIN_5 分压 (1k/10k) 始终纳入 DMA 扫描 (不依赖上位机 ADC_EN 配置),
 *     每批按单次结果判定: 低于阈值即强制关断加热棒 20ms,
 *     窗口过后自动恢复 (防电源跌落时 MOS 管半开区线性发热 / MCU 复位窗口失控);
 *   - 链路掉线: 超时收不到主控有效帧即强制关断加热棒 (主循环看门狗兜底);
 *   - 1 颗 WS2812 (数据线 P3.7, 颜色集中 PIN_9 虚拟槽), 由主控 PWM_EN bit9 触发; 超温/断线/
 *     ADC 故障强制关断加热棒时小板自行闪红灯 (不依赖主机), 见 ws2812_alarm_tick.
 *
 * 硬件/编译: STC8H1K17T @ 24MHz (STC-ISP 烧录 IRC=24MHz), Keil C51;
 *   依赖 lib/delay.h, lib/rgb.h.
 *
 * @version V2.7.0  2026-12-17  ADC DMA 每批固定依次扫描 7 个 ADC 引脚通道 (CHS2/3/5/10/12/13/14),
 *                              不再按 ADC_EN 逐引脚计算扫描表: 固定配置 (缓冲地址/格式/扫描通道)
 *                              仅初始化写一次 (DMA_ADC_Init), 每批只清标志+启动 (DMA_ADC_Start);
 *                              结果累加不看使能位 (写 ADC_VAL 仍由 ADC_EN 门控); 超温/断线慢平均
 *                              不再依赖 ADC_EN bit1.
 *                              (临时) ADC_AVG_ENABLE=0: 关闭 2ms 平均, 每批 DMA 结果直接写 ADC_VAL.
 * @version V2.8.0  2026-12-17  ① 工作指示灯 (P1.4) 正常态模式可由主机配置: 新帧 FT_LED_CFG (0x07),
 *                              BLINK (默认, 同原 0.5s 翻转) / ON 常亮 / SLOW 慢闪 / OFF 常灭; 断联
 *                              快闪不受模式影响. ② WS2812 报警 (基础版): 加热棒被板载保护强制
 *                              关断 (超温/断线/ADC 故障) 时小板自行闪红灯, 覆盖主机颜色; 解除后
 *                              恢复主机颜色 (未启用 WS2812 模式则熄灭). 链路掉线与 24V 欠压
 *                              不触发红灯 (断联由 P1.4 快闪表示). 配套主控
 *                              固件 V1.9.0 (reg 0x2A), 主机 spi_stc_io.py V1.10.5.
 * @version V2.6.0  2026-12-11  ADC 改为单次多通道 DMA 异步采样; 2ms/10ms 平均与欠压保护保留.
 * @version V2.5.0  2026-12-06  P1.5 由红外光源 (推挽恒高) 改为 ADC 引脚 = PIN_11 (CHS5):
 *                              引脚映射/ADC 通道/PIN_VALID_MASK(bit11)/默认 ADC_EN 补 bit11,
 *                              删除 ir_light_init; 上电默认高阻 (关内部弱上拉).
 * @version V2.4.0  2026-11-29  PIN_10 = P5.4 板载 NTC ADC (CHS2): 引脚映射/ADC 通道/
 *                              PIN_VALID_MASK(bit10)/默认 ADC_EN 补 bit10; 端口辅助函数
 *                              (模式/上拉/读写) 增加 P5 分支. P5.4 默认为复位脚, 须在
 *                              STC-ISP 下载选项中设为 IO.
 * @version V2.3.0  2026-11-19  加热棒超温联锁阈值 300C/280C -> 290C/270C (ADC 90/120 ->
 *                              105/135, 迟滞 20C 不变): 原阈值与 Klipper 主机 max_temp
 *                              量程检查同值, 主机路径失效时 (末次 OFF 帧丢失卡恒 ON,
 *                              klippy(63)(66).log T4 三次 150->300°C, 11-18 全程链路
 *                              活着且看门狗 forcing OFF 后温度仍 192->300) 本联锁是
 *                              唯一防线, 却要烧到 300C 才动作. 290C 高于常见打印温度,
 *                              日后用 >270C 高温耗材须回调. 配套主控固件 V1.4.2
 *                              (REG_DATA 同值写不再吞 + spi_watchdog 无条件置脏).
 * @version V2.2.0  2026-09-17  PIN_8 = P1.3 霍尔2 ADC (CHS3): 引脚映射/ADC 通道/
 *                              PIN_VALID_MASK(bit8)/默认 ADC_EN 补 bit8
 * @version V2.1.0  2026-09-10  FT_STATS_CLEAR (0x06): 主控重启清 tx_err_count (链路统计
 *                              随主控固件重启重新计; 配套主控固件 V1.4.0)
 * @version V2.0.0  2026-09-07  新喷头板: 引脚重排 (霍尔 P3.6/焊盘 P3.2/24V 监测
 *                P3.5/下载脚 P3.0,P3.1 转 IO), 24V 欠压保护, 断联 LED 快闪
 * @version V1.0.0  2026-08-16  实现 SPI 转 10 路串口总线的非实时 IO 扩展
 *
 * Copyright (C) 2026  b站-仁泉之子
 * 本文件可在 GNU GPLv3 许可证条款下分发。
 * This file may be distributed under the terms of the GNU GPLv3 license.
 */

// 通信: UART2 (P1.0 RX / P1.1 TX) 单线半双工, 定时器2 做波特率发生器, 1Mbps
//   UART1 (P3.0/P3.1) = ISP 下载脚, 兼作 PIN_6/PIN_7 普通 IO (默认高阻, 动态配置)
// 定时器0: 软件定时 (50us tick, JSTime 时基; PWM/ADC/LED 软定时器均基于此)
// 定时器1: 空闲 (PWM 改用 JSTime 软件定时器, 与主机 local_pwm_scan 一致)
// 定时器2: UART2 波特率发生器
// ADC: 12 位
//
// 可用引脚 (12 IO 设计, 取消 ADC/PWM 分区, 11 真 IO):
//   PIN_0 = P3.3  加热棒 (出, PWM; 超温/断线用 PIN_1 的 10ms 慢平均, 24V 欠压每批 DMA 单次判定并关断 20ms)
//   PIN_1 = P3.4  热敏 NTC (4.7k 上拉, 入, ADC CHS12)
//   PIN_2 = P3.6  霍尔 ADC (入, ADC CHS14)
//   PIN_3 = P3.2  焊盘引出 ADC (入, ADC CHS10)
//   PIN_4 = P1.7  风扇 (出, PWM)
//   PIN_5 = P3.5  24V 电源电压监测 (入, ADC CHS13; 1k/10k 分压, 低于 15V 停止加热)
//   PIN_6 = P3.0  普通 IO (下载脚, 动态配置, 默认高阻)
//   PIN_7 = P3.1  普通 IO (下载脚, 动态配置, 默认高阻)
//   PIN_8 = P1.3  霍尔2 ADC (入, ADC CHS3)
//   PIN_9 = WS2812 颜色 (虚拟槽, 无物理脚; 数据线 P3.7)
//   PIN_10 = P5.4 板载 NTC (入, ADC CHS2; 复位脚, STC-ISP 须设为 IO)
//   PIN_11 = P1.5  ADC (入, ADC CHS5; V2.5.0 前为红外光源推挽恒高, 已改 ADC)
//   P1.0 P1.1 = UART2 通信, 不参与 IO
//   P3.7 = WS2812 数据线 (rgb 库 bit-bang, 不参与 IO)
//   P1.4 = 工作闪烁指示 (高电平亮; 正常态模式由主机 FT_LED_CFG 配置, 默认 0.5s 翻转; 断联 0.1s 快闪; led_init 推挽, 不参与 IO)
//   P1.6 = 加热棒指示 (高电平亮, 跟随 P3.3 原始电平; led_init 推挽, 不参与 IO)
//
// 协议: 与 STC32G 主控固件 (spi_stc32_io_master.c) 对齐的可变长子帧
//   请求 (主->从): [A5, 5A, TYPE, LEN, payload[LEN], CRC8]
//   应答 (从->主): [A5, TYPE, STATUS, payload, CRC8]
//   TYPE: 0x01 IO_SYNC / 0x02 PWM_CFG / 0x03 PWM_DUTY / 0x04 ADC_CFG / 0x05 POLL / 0x06 STATS_CLEAR
//         0x07 LED_CFG (指示灯模式, 2B payload)
//   CRC8-ATM: poly 0x07, init 0x00, 覆盖 A5..payload 末字节
//
#define boolean unsigned char
#define true 1
#define false 0
#define HIGH 1
#define LOW 0
typedef long int32_t;

#include <STC8HX.h>
#define TM0PS (*(unsigned char volatile xdata *)0xfea0)
#define TM1PS (*(unsigned char volatile xdata *)0xfea1)
#define DMA_ADC_CFG (*(unsigned char volatile xdata *)0xfa10)
#define DMA_ADC_CR (*(unsigned char volatile xdata *)0xfa11)
#define DMA_ADC_STA (*(unsigned char volatile xdata *)0xfa12)
#define DMA_ADC_RXAH (*(unsigned char volatile xdata *)0xfa17)
#define DMA_ADC_RXAL (*(unsigned char volatile xdata *)0xfa18)
#define DMA_ADC_CFG2 (*(unsigned char volatile xdata *)0xfa19)
#define DMA_ADC_CHSW0 (*(unsigned char volatile xdata *)0xfa1a)
#define DMA_ADC_CHSW1 (*(unsigned char volatile xdata *)0xfa1b)
uint32 sys_clk = 24000000; // 设置PWM、定时器、串口、EEPROM频率参数 (STC8H1K17T @24MHz)

#include "lib/delay.h"
// #include "lib/UART.h"
// WS2812 (1颗): 复用天问 rgb 库, 数据线 P3.7. 颜色集中 PIN_9 (F0[9]=R/G, F1[9]=B); PIN_9 虚拟槽,
// 无物理脚, 不影响真 IO). 触发: PWM_EN bit9. 须在 #include "lib/rgb.h" 前定义 RGB_PIN 等.
#define RGB_NUMLEDS 1
#define RGB_PIN P3_7
#define RGB_PIN_MODE   \
    {                  \
        P3M1 &= ~0x80; \
        P3M0 |= 0x80;  \
    } /* P3.7 推挽 */
#include "lib/rgb.h"
// 基本类型 uint8/uint16/uint32 由 STC8HX.h (STC 官方 Keil 头) 提供, 与 STC32G.H 一致.
// ---- 中断号 (STC8HX.h 可能只定义了 0-4, 其余按 STC8H 数据手册; 用 ifndef 避免重复) ----
#ifndef UART2_VECTOR
#define UART2_VECTOR 8
#endif
#ifndef ADC_VECTOR
#define ADC_VECTOR 5
#endif
// Timer4 不存在 (STC8H1K17T); PWM 用 JSTime 软件定时器 (setInterval_us(pwm_scan, PWM_TICK_US)),
// 与主机 local_pwm_scan 一致. Timer1 空闲 (不再做 PWM 时基).

// ---- 12 IO 引脚映射 (取消 ADC/PWM 分区, 11 真 IO) ----
// PIN_0 = P3.3  加热棒 (出, PWM)
// PIN_1 = P3.4  热敏 NTC (入, ADC CHS12)
// PIN_2 = P3.6  霍尔 ADC (入, ADC CHS14)
// PIN_3 = P3.2  焊盘引出 ADC (入, ADC CHS10)
// PIN_4 = P1.7  风扇 (出, PWM)
// PIN_5 = P3.5  24V 电源电压监测 (入, ADC CHS13; 1k/10k 分压)
// PIN_6 = P3.0  普通 IO (下载脚, 默认高阻)
// PIN_7 = P3.1  普通 IO (下载脚, 默认高阻)
// PIN_8 = P1.3  霍尔2 ADC (入, ADC CHS3)
// PIN_9 = WS2812 颜色 (虚拟槽, 无物理脚, 移出 PIN_VALID_MASK; 数据线 P3.7)
// PIN_10 = P5.4 板载 NTC (入, ADC CHS2; 复位脚, STC-ISP 须设为 IO)
// PIN_11 = P1.5  ADC (入, ADC CHS5)
#define PINS_PER_CHANNEL 12
#define PIN_VALID_MASK 0x0FFF // PIN_0..8,10,11 有效 (11 真 IO); 仅 PIN_9(WS2812 槽) 清除

/* 输入态强制高阻的引脚 (M1=1,M0=0, 无内部弱上拉, 引脚仍可读):
   PIN_5 (P3.5): 24V 分压测量精度 (准双向弱上拉会抬高 1k 分压节点读数);
   PIN_6/7 (P3.0/P3.1): ISP 下载脚, 默认不驱动外部电路 (下载安全), 输出态正常推挽. */
#define PIN_FORCE_HIZ_MASK 0x00E0

#define LED_PIN P1_4        /* 工作闪烁指示 (高电平亮), 正常 0.5s / 断联 0.1s 翻转 */
#define LED1_PIN P1_6       /* 加热棒指示 (高电平亮), 跟随 P3.3 电平 */
#define HW_UART_BRT 1000000 // 硬件串口波特率 (UART2/T2)

// 引脚描述: port(3=P3,1=P1,5=P5), pin 位号, 0xFF=无效
struct PinMap
{
    uint8 port;
    uint8 pin;
};
// code: 放程序ROM而非内部RAM. 该表初始化后只读, 查表用 MOVC 访问无碍,
// 从 data 区腾出 32B (STC8H2K12 仅 256B 内部RAM, data 区紧张).
code struct PinMap pin_map[PINS_PER_CHANNEL] = {
    {3, 3},    /* PIN_0 = P3.3 加热棒 */
    {3, 4},    /* PIN_1 = P3.4 热敏 NTC */
    {3, 6},    /* PIN_2 = P3.6 霍尔 ADC */
    {3, 2},    /* PIN_3 = P3.2 焊盘引出 ADC */
    {1, 7},    /* PIN_4 = P1.7 风扇 */
    {3, 5},    /* PIN_5 = P3.5 24V 电源电压监测 (1k/10k 分压) */
    {3, 0},    /* PIN_6 = P3.0 普通 IO (下载脚) */
    {3, 1},    /* PIN_7 = P3.1 普通 IO (下载脚) */
    {1, 3},    /* PIN_8 = P1.3 霍尔2 ADC */
    {0xFF, 0}, /* PIN_9 = WS2812 RGB (F0[9]=R/G, F1[9]=B; 无物理脚, 数据线 P3.7) */
    {5, 4},    /* PIN_10 = P5.4 板载 NTC (ADC CHS2) */
    {1, 5}     /* PIN_11 = P1.5 ADC (CHS5) */
};

// ---- 寄存器类型 (与主机/STC32G SPI 协议一致; 从机只说 FT_* 帧, 此处仅作文档) ----
#define REG_DIR 0x01
#define REG_DATA 0x02
#define REG_PULLUP 0x03
#define REG_INPUT 0x04
#define REG_PWM_EN 0x05      // bits 0-11 (取消分区, 12 脚统一)
#define REG_ADC_EN 0x06      // bits 0-11
#define REG_PIN_F0_BASE 0x07 // + n (n=0..11): F0 = PWM_PERIOD / ADC_VAL (按引脚模式)
#define REG_PIN_F1_BASE 0x13 // + n (n=0..11): F1 = PWM_DUTY / debug (按引脚模式)
#define REG_TABLE_SIZE 0x1F  // 31×uint16: REG_DIR(0x01)..REG_PIN_F1_BASE+11(0x1E), 紧密排列无空隙 (与主机 channels[].regs 一致)

// ---- 帧类型 ----
#define FT_IO_SYNC 0x01
#define FT_PWM_CFG 0x02
#define FT_PWM_DUTY 0x03
#define FT_ADC_CFG 0x04
#define FT_POLL 0x05
#define FT_STATS_CLEAR 0x06 /* 主控重启清统计: 清 tx_err_count (应答 4B 无 payload) */
#define FT_LED_CFG 0x07     /* 工作指示灯模式: payload LED_MODE(2, 低字节有效); 应答 4B 无 payload */
// 工作指示灯 (P1.4) 正常态模式 (主机 FT_LED_CFG 下发; 断联快闪不受影响). 表见工作指示灯段.
#define LED_MODE_BLINK 0 /* 0.5s 亮 / 0.5s 灭 (默认) */
#define LED_MODE_ON 1    /* 常亮 */
#define LED_MODE_SLOW 2  /* 1s 亮 / 1s 灭 */
#define LED_MODE_OFF 3   /* 常灭 */
#define LED_MODE_COUNT 4
uint8 led_mode = LED_MODE_BLINK; /* 断电复位回默认 */
uint8 led_div = 0;               /* 正常态周期内计数 (100ms 节拍) */
#define FRAME_HDR_REQ0 0xA5
#define FRAME_HDR_REQ1 0x5A
#define FRAME_HDR_RSP 0xA5

#define REQ_MAX 40
#define RSP_MAX 40

// ---- 寄存器影子表 (平铺数组, 与主机 spi_stc32_io_master.c 的 channels[ch].regs 布局一致) ----
// 直接以 reg_type 为下标取值 (无映射, 中断/主循环零分支). F0/F1 语义按引脚模式
// (PWM_EN/ADC_EN bit), 不按号段: PWM 脚 F0=PWM_PERIOD/F1=PWM_DUTY, ADC 脚 F0=ADC_VAL/F1=调试(只读).
// 故 pwm_period 与 adc_val 共用 F0 槽 (互斥模式, 同一引脚不会同时 PWM+ADC; 旧 RegShadow 拆两数组已合并).
uint16 xdata regs[REG_TABLE_SIZE]; /* 放 XRAM (内部 RAM 不够; 31×uint16=62B, 旧 RegShadow 42×=84B) */

// ---- 单线 UART2 收发状态 ----
uint8 xdata rx_buf[REQ_MAX]; // XRAM
uint8 rx_idx;
uint8 rx_ready;
uint8 rx_len;                // 期望请求总长 (收到 TYPE/LEN 后确定)
uint8 xdata tx_buf[RSP_MAX]; // XRAM
uint8 last_status;           // bit0 = 上帧 CRC 错
uint16 tx_err_count = 0;     // 主机->小板请求丢包数: 小板收到的损坏/断裂请求帧累计 (CRC错 + 帧断裂超时).
                             // 借 FT_POLL 应答末尾2字节回传, 主控存 ch_tx_loss[] (经 0x26 v0 读).
#define ADC_DMA_SAMPLES 1
#define ADC_DMA_ROW_SIZE (2 * ADC_DMA_SAMPLES + 4)
// 每批固定扫描的通道 (与 ADC_EN 无关, 不逐引脚计算): 7 个 ADC 引脚各 1 路.
//   PIN_10/P5.4 -> CHS2, PIN_8/P1.3 -> CHS3, PIN_11/P1.5 -> CHS5, PIN_3/P3.2 -> CHS10,
//   PIN_1/P3.4 -> CHS12, PIN_5/P3.5 -> CHS13, PIN_2/P3.6 -> CHS14
// 其余引脚 (加热棒/风扇/普通 IO/LED/UART2/WS2812) 不是 ADC 输入, 不扫描.
#define ADC_DMA_CHSW0 0x2C /* CHS2, CHS3, CHS5 */
#define ADC_DMA_CHSW1 0x74 /* CHS10, CHS12, CHS13, CHS14 */
#define ADC_DMA_CHANNELS 7 /* = CHSW0/CHSW1 置位个数 */
#define ADC_DATA (ADC_DMA_CHANNELS * ADC_DMA_ROW_SIZE)
#define ADC_DMA_TIMEOUT_US 1000ul // DMA 扫描超时按故障处理, 立即关闭加热棒.
// 每个通道: 原始结果(2*n字节), 通道号, 平均余数, 平均结果(2字节).
uint8 volatile xdata ADC_DMABuffer[ADC_DATA];
uint8 adc_dma_in_flight;
uint8 adc_dma_fault;
uint8 adc_dma_safety_mask;
uint32 adc_dma_started_us;

//========================================================================
// ---------------------- 类javascript定时器  开始-------------------------
//========================================================================
// 由于只能使用定时器0, 并且定时器0是16位的, 最大单次定时为1638.4微秒@40.000MHz
// 因此实际定时时间只有正常时间的1/40, 在定时是相应扩大40倍
#define JSTimeSize 4 // 初始化定时的个数, 数量越多, 运行效率越低, 够用就好
                     // 实际常驻 setInterval: led_toggle/pwm_scan (ADC_AVG_ENABLE=1 时再加 adc_avg_update), 留余量给将来 setTimeout

unsigned long system_us = 0; // 系统微秒计时 (ISR 频繁访问, 留内部 RAM; 32 位读须 EA=0 原子化)
// (globeTime / tempTH0 / tempTL0 原先声明于此但无处使用, 已删除: 内部 RAM (data) 紧张)
struct JSTimeStruct
{
    unsigned long id;         // 定时器id,用来取消定时器, id>0x80000000是setTimeout的id, id<0x80000000是setInterval的id
    unsigned long startTime;  // 开始执行的时间, 单位us
    unsigned long periodTime; // 延时的时间 或者 间隔执行的时间, 单位us
    void (*callback)();       // 回调函数
};
struct JSTimeStruct xdata JSTime_arr[JSTimeSize]; // XRAM (4槽 ~56B, 内部RAM放不下)
// 获取系统微秒计时
unsigned long micros()
{
    return system_us;
}

// 定时器0中断 每50us 计时一次
// 读改写原子化: UART2_ISR(更高优先级)若在写回一半时抢入, 读到的撕裂 system_us 会被
// 写进 rx_last_byte_us, 差值回绕假性超时 (帧断裂误判来源之二); EA=0 仅 ~2us.
// (8 位机 32 位访问非原子; STC32G 是 32 位机才天然原子, 此处别照搬)
void T_IRQ0(void) interrupt 1 using 1
{
    EA = 0;
    system_us = system_us + 50; // 定时器0溢出次数
    EA = 1;
}
void Timer0_Init(void) // 50us @24MHz 1T (1200 计数) -> micros() 实时
{
    AUXR |= 0x80; // 定时器时钟1T模式
    TMOD &= 0xF0; // 设置定时器模式
    TL0 = 0x50;   // 50us @24MHz 1T (65536-1200=0xFB50)
    TH0 = 0xFB;
    TF0 = 0; // 清除TF0标志
    TR0 = 1; // 定时器0开始计时
    ET0 = 1; // 使能定时器0中断
}

// 定时器初始化函数
void JSTime_init()
{
    unsigned char i = 0;
    for (i = 0; i < JSTimeSize; i++)
    {
        JSTime_arr[i].callback = 0;
        JSTime_arr[i].periodTime = 0;
        JSTime_arr[i].startTime = 0;
        JSTime_arr[i].id = 0;
    }
    Timer0_Init();
}
// 以下 4 个 id/缓存变量放 XRAM (原注释即标 XRAM 但实际落在内部 RAM; 内部 RAM 紧张, 链接曾报
// "Could not get N consecutive bytes in internal RAM"). 仅 JSTime_* 主循环函数访问, 不在 ISR 里.
unsigned long xdata JSTime_createTimeId = 0x80000000; // `setTimeout`的id (XRAM)
unsigned long xdata JSTime_createIntervalTimeId = 1;  // `setInterval`的id (XRAM)
unsigned long xdata JSTime_cacheId = 0;     // 缓存id (XRAM)
unsigned long xdata JSTime_currentTime = 0; // (XRAM)
unsigned char JSTime_i = 0;
unsigned char JSTime_isFree = 0;
void JSTime_refresh()
{
    JSTime_currentTime = micros();
    for (JSTime_i = 0; JSTime_i < JSTimeSize; JSTime_i++)
    {
        if (JSTime_arr[JSTime_i].id != 0)
        {
            // 防止 micros 回退 (globeTime 溢出, TH0/TL0 进位) 导致定时器误触发
            if (JSTime_currentTime - JSTime_arr[JSTime_i].startTime > 0xffff0000)
            {
                JSTime_currentTime = micros();
            }
            if (JSTime_currentTime - JSTime_arr[JSTime_i].startTime >=
                JSTime_arr[JSTime_i].periodTime)
            {
                JSTime_cacheId = JSTime_arr[JSTime_i].id;
                if (JSTime_cacheId >= 0x80000000)
                {
                    // setTimeout 执行完毕就销毁
                    JSTime_isFree = 1;
                }
                else
                {
                    JSTime_isFree = 0;
                    // setInteval 不断进行
                    JSTime_arr[JSTime_i].startTime = JSTime_currentTime;
                }
                if (JSTime_arr[JSTime_i].callback)
                {
                    JSTime_arr[JSTime_i].callback();
                    JSTime_currentTime = micros();
                }
                // 防止在回调函数里调用了 clearTime 而引发bug
                if (JSTime_isFree == 1 && JSTime_arr[JSTime_i].id == JSTime_cacheId)
                {
                    // setTimeout 执行完毕就销毁
                    JSTime_arr[JSTime_i].id = 0;
                }
            }
        }
    }
}
// 延时执行, delayTime单位为us
unsigned long setTimeout_us(void (*callback)(), uint32 delayTime)
{
    unsigned char i = 0;
    for (i = 0; i < JSTimeSize; i++)
    {
        // 找出失效的 结构体
        if (JSTime_arr[i].id == 0)
        {
            JSTime_arr[i].callback = callback;
            JSTime_arr[i].periodTime = delayTime;
            JSTime_arr[i].startTime = micros();
            if (JSTime_createTimeId > 0xfffffff0)
            {
                JSTime_createTimeId = 0x80001000;
            }
            JSTime_createTimeId++;
            JSTime_arr[i].id = JSTime_createTimeId;
            return JSTime_createTimeId;
        }
    }
    return 0;
}
// 延时执行, delayTime单位为ms
unsigned long setTimeout(void (*callback)(), uint32 delayTime)
{
    return setTimeout_us(callback, delayTime * 1000);
}
// 间隔时间执行, intervalTime单位为us
unsigned long setInterval_us(void (*callback)(), uint32 intervalTime)
{
    unsigned char i = 0;
    for (i = 0; i < JSTimeSize; i++)
    {
        // 找出失效的 结构体
        if (JSTime_arr[i].id == 0)
        {
            JSTime_arr[i].startTime = micros();
            JSTime_arr[i].callback = callback;
            JSTime_arr[i].periodTime = intervalTime;
            if (JSTime_createIntervalTimeId > 0x7ffffff0)
            {
                JSTime_createIntervalTimeId = 1000;
            }
            JSTime_createIntervalTimeId++;
            JSTime_arr[i].id = JSTime_createIntervalTimeId;
            return JSTime_createIntervalTimeId;
        }
    }
    return 0;
}
// 间隔时间执行, intervalTime单位为ms
unsigned long setInterval(void (*callback)(), uint32 intervalTime)
{
    return setInterval_us(callback, intervalTime * 1000);
}
// 停止软件定时器计时
void clearTime(unsigned long timeId)
{
    unsigned char i = 0;
    for (i = 0; i < JSTimeSize; i++)
    {
        if (timeId == JSTime_arr[i].id)
        {
            JSTime_arr[i].id = 0;
        }
    }
}
// 停止所有软件定时器计时
void clearAllTime()
{
    unsigned char i = 0;
    for (i = 0; i < JSTimeSize; i++)
    {
        JSTime_arr[i].id = 0;
    }
}
//========================================================================
// ---------------------- 类javascript定时器  结束-------------------------
//========================================================================

// ---- RX 帧间隔超时 (用 micros 判定, 不占 JSTime 槽) ----
uint32 rx_last_byte_us;

// ---- 加热棒断连保护 (安全件: STC32G<->STC8H 单线链路掉线时强制关断加热棒 PIN_0/P3.3, 防热失控) ----
// 收不到主控有效帧(CRC通过)超过 HEATER_LINK_TIMEOUT_US -> 置 heater_safety_off,
// pwm_scan/apply_output 见标志即强制拉低加热棒, 不按 duty 输出; 主循环 watchdog 亦兜底拉低.
// 主控恢复通信后 process_request 收到任一有效帧即清零, 恢复跟随 (主控失联恢复会全量重同步).
// 时基: Timer0 @24MHz reload 0xFB50 -> 50us 周期, micros() 为实时;
//   1000000 单位 = 1s 实时. 远大于主控数 ms 级轮询间隔, 短暂重启不误触发.
#define HEATER_PIN_IDX 0 /* PIN_0 = P3.3 加热棒 */
#define HEATER_LINK_TIMEOUT_US 1000000ul
uint32 last_rx_ok_us;    /* 最近一次收到有效帧的 micros() (主循环上下文, 非 ISR, 无需 volatile) */
uint8 heater_safety_off; /* 1=断连保护触发, 强制加热棒关断 */
// ---- 加热棒超温/断线保护 (安全件: 独立于上位机, DMA 采样热敏 NTC 比对阈值并强制关断加热棒) ----
// NTC 100K (Generic 3950) + 4.7k 上拉, NTC 接 GND 拓扑: 温度高=ADC 低, 断线=ADC 趋近 4095.
// 阈值由 Klipper thermistor 三点表 (25C/100k, 150C/1770, 250C/230) pullup=4700 12-bit 算得:
//   300C->ADC 90, 280C->ADC 120 (20C 迟滞恢复); 室温25C->ADC3911, 0C->4034, 断线->4095.
// V2.3.0 (2026-11-19, klippy(63)(66).log T4 三次 150->300°C 热失控): 阈值 300C/280C ->
// 290C/270C (线性内插: 290C->ADC 105, 270C->ADC 135, 20C 迟滞不变). 原 300C 与
// Klipper 主机 max_temp 量程检查同值 -- 主机路径失效时 (末次 OFF 帧丢失卡恒 ON,
// 11-18 实测 192->300 期间主机看门狗 forcing OFF 无效), 本联锁成为唯一防线, 却要
// 烧到 300C 才动作. 290C 仍高于常见打印温度, 若日后用 >270C 高温耗材须回调.
#define HEATER_NTC_PIN_IDX 1             /* PIN_1 = P3.4 热敏 NTC */
#define HEATER_NTC_ADC_CHS 12            /* P3.4 -> ADC CHS12 (与 adc_chs_to_pin 一致) */
#define HEATER_OVERTEMP_ADC 105          /* ~290C: ADC 低于此值=超温, 强制关断加热棒 */
#define HEATER_OVERTEMP_RECOVER_ADC 135  /* ~270C: ADC 升回此值以上才恢复 (迟滞防边界震荡) */
#define HEATER_OPENWIRE_ADC 4080         /* 断线: ADC 高于此值(趋近4095)=断线, 强制关断; 室温/0C 远低于 */
#define HEATER_OPENWIRE_RECOVER_ADC 4050 /* ADC 降回此值以下才恢复 (迟滞) */
uint8 heater_overtemp_off;               /* 1=超温保护触发 (NTC ADC < HEATER_OVERTEMP_ADC) */
uint8 heater_openwire_off;               /* 1=热敏断线保护触发 (NTC ADC > HEATER_OPENWIRE_ADC) */
// ---- 加热棒 24V 欠压保护 (安全件: 电源电压跌落时强制关断加热棒) ----
// PIN_5/P3.5 分压: 24V ──10k──┬──1k── GND, 中点接 P3.5: V(P3.5)=V24/11 (24V->2.18V, 15V->1.36V).
// ADC 计数 = 4095 * V24 / (11*VCC), VCC=3.3V (ADC 参考电压): 15V -> 1693.
// 判定: 每个 DMA 批次对 CHS13 采 1 次, 不做软件平均/迟滞; 低于阈值即强制关断加热棒 20ms.
// DMA 通道始终包含 CHS13, 不依赖上位机 ADC_EN; 批次完成即检查该单次结果.
// 用途: 24V 跌落 (电源故障/接线不良) 时加热 MOS 半开区线性发热烧管, 且欠压下风扇停转
// 散热失效.
#define HEATER_VIN_PIN_IDX 5           /* PIN_5 = P3.5 24V 电源电压监测 */
#define HEATER_VIN_ADC_CHS 13          /* P3.5 -> ADC CHS13 (与 adc_chs_to_pin 一致) */
#define HEATER_VIN_LOW_ADC 1354        /* 12V @VCC=3.3V: 单次采样低于此值=欠压, 立即强制关断 */
#define HEATER_VIN_OFF_HOLD_US 20000ul /* 欠压强制关断窗口 20ms (过后自动恢复, 仍低再触发) */
uint8 heater_vin_low_off;              /* 1=24V 欠压保护触发 (20ms 窗口内) */
uint32 heater_vin_off_until_us;        /* 欠压关断窗口截止 micros() (窗口到期自动清标志) */
/* 加热棒强制关断: 链路掉线 / 超温 / 热敏断线 / 24V 欠压 任一即关 (pwm_scan/apply_output/watchdog 共用) */
#define HEATER_FORCED_OFF() (heater_safety_off || heater_overtemp_off || heater_openwire_off || heater_vin_low_off || adc_dma_fault)
#define RX_TIMEOUT_US 120000 // 5ms 无字节视为帧断裂 (Timer0 tick=41.6667ns, micros 返回 tick 非 us, 5ms=200000tick=5000us*24)
// 发送单字节等 S2TI 的忙等循环上限 (~1ms@24M 1T): 超 S2TI 不置位放弃整帧, 防 send_response 死循环
// 卡死主循环 -> 需断电 (且 heater_watchdog_check 停转致加热棒失控). 单字节@250k=40us, 1ms=30×余量
#define TX_BYTE_WAIT 4000

// ---- 软件 PWM (定时器4, 100us tick) ----
volatile uint16 pwm_counter[PINS_PER_CHANNEL]; // 每引脚独立计数器, ISR 频繁访问, 留内部 RAM
#define PWM_TICK_US 100

// ---- ADC (专用小板: 默认启用, 不需上位机 FT_ADC_CFG; 每批 DMA 采样) ----
// 临时开关: 0 = 关闭 2ms 平均, 每批 DMA 结果在主循环直接写入 ADC_VAL; 1 = 恢复 2ms 窗口平均.
#define ADC_AVG_ENABLE 0
// 注: 定时器 id (led / adc_avg) 原先存入 ledTimerId / adc_avg_timer_id 但从未读取, 已删除 (省内部 RAM).
#define ADC_AVG_INTERVAL_US 2000        // 2ms 对各 ADC 引脚取平均写入 adc_val
#define THERMAL_CHECK_INTERVAL_US 10000 // 10ms 慢平均判加热超温/断线 (独立于 ADC 2ms 快平均, 抗 PWM 耦合尖峰)
// 每引脚 2ms 窗口累加器 (取平均后清零; uint32 防 ~300+样本*4095 溢出)
#if ADC_AVG_ENABLE
uint32 xdata adc_sum[PINS_PER_CHANNEL];
uint16 xdata adc_count[PINS_PER_CHANNEL];
#endif
// 加热保护专用 10ms 慢平均累加器 (仅 NTC PIN_1; 独立于 2ms 的 adc_sum).
// heater_safety_tick 取平均后交 heater_thermal_check 判定, 恢复 10ms 窗口
// 抗尖峰能力 (2ms 样本仍不足以稀释 PWM 耦合尖峰).
// 24V 欠压不走慢平均: adc_poll_one 每个 DMA 批次单次判定 (低于阈值立即强制关断 20ms),
// 宁可误关不可迟关, 见 HEATER_VIN_LOW_ADC 注释块.
uint32 xdata adc_sum_thermal;
uint16 xdata adc_count_thermal;
uint16 adc_thermal_val; /* NTC 的 10ms 慢平均 (heater_thermal_check 读此值, 非 2ms 的 adc_val) */

// ---- CRC8-ATM (poly 0x07, init 0x00) ----
uint8 crc8_atm(uint8 *buf, uint8 len)
{
    uint8 i, j;
    uint8 crc = 0;
    for (i = 0; i < len; i++)
    {
        crc ^= buf[i];
        for (j = 0; j < 8; j++)
        {
            if (crc & 0x80)
                crc = (crc << 1) ^ 0x07;
            else
                crc <<= 1;
        }
    }
    return crc;
}

// ---- 引脚 RMW 辅助 (SFR 直操作, 按 port 分派) ----
// 端口模式: M1=0,M0=0 准双向; M1=0,M0=1 推挽; M1=1,M0=0 高阻输入; M1=1,M0=1 开漏
static void pin_set_mode_out(uint8 port, uint8 mask) /* 推挽输出 (强驱动, LED 高电平点亮需要) */
{
    if (port == 3)
    {
        P3M1 &= ~mask;
        P3M0 |= mask;
    }
    else if (port == 1)
    {
        P1M1 &= ~mask;
        P1M0 |= mask;
    }
    else if (port == 5)
    {
        P5M1 &= ~mask;
        P5M0 |= mask;
    }
}
static void pin_set_mode_in(uint8 port, uint8 mask) /* 准双向 (不切高阻) */
{
    if (port == 3)
    {
        P3M0 &= ~mask;
        P3M1 &= ~mask;
    }
    else if (port == 1)
    {
        P1M0 &= ~mask;
        P1M1 &= ~mask;
    }
    else if (port == 5)
    {
        P5M0 &= ~mask;
        P5M1 &= ~mask;
    }
}
static void pin_set_mode_hiz(uint8 port, uint8 mask) /* 高阻输入 (M1=1,M0=0): 关内部弱上拉, ADC 用防读数偏高 */
{
    if (port == 3)
    {
        P3M0 &= ~mask;
        P3M1 |= mask;
    }
    else if (port == 1)
    {
        P1M0 &= ~mask;
        P1M1 |= mask;
    }
    else if (port == 5)
    {
        P5M0 &= ~mask;
        P5M1 |= mask;
    }
}
static void pin_set_pullup(uint8 port, uint8 mask, uint8 on)
{
    (void)on; /* 不开 PxPU 上拉 (总线串联电阻+上拉分压致电平识别问题), 一律清 PxPU.
                 V1 板 P3.5 霍尔曾走准双向+弱上拉; V2 板 P3.5 改接 24V 分压, 输入态
                 一律高阻 (PIN_FORCE_HIZ_MASK, 防弱上拉抬高 1k 分压节点致读数偏高). */
    if (port == 3)
        P3PU &= ~mask;
    else if (port == 1)
        P1PU &= ~mask;
    else if (port == 5)
        P5PU &= ~mask;
}
static void pin_write(uint8 port, uint8 mask, uint8 high) /* 写端口锁存器 */
{
    if (port == 3)
    {
        if (high)
            P3 |= mask;
        else
            P3 &= ~mask;
    }
    else if (port == 1)
    {
        if (high)
            P1 |= mask;
        else
            P1 &= ~mask;
    }
    else if (port == 5)
    {
        if (high)
            P5 |= mask;
        else
            P5 &= ~mask;
    }
}
static uint8 pin_read(uint8 port, uint8 mask) /* 读端口引脚 */
{
    if (port == 3)
        return (P3 & mask) ? 1 : 0;
    if (port == 1)
        return (P1 & mask) ? 1 : 0;
    if (port == 5)
        return (P5 & mask) ? 1 : 0;
    return 0;
}

// ---- IO 应用: 把寄存器影子应用到物理引脚 ----
void apply_direction(void)
{
    uint8 i;
    uint8 port, mask;
    for (i = 0; i < PINS_PER_CHANNEL; i++)
    {
        if (!(PIN_VALID_MASK & (1 << i)))
            continue;
        port = pin_map[i].port;
        mask = 1 << pin_map[i].pin;
        /* dir bit=1 输入, bit=0 输出; PWM_EN 引脚保持输出 (PWM 管) */
        if (regs[REG_PWM_EN] & (1 << i))
            pin_set_mode_out(port, mask); /* PWM 引脚由 T4 翻转, 设输出 */
        else if (regs[REG_DIR] & (1 << i))
        {
            /* ADC 脚与 PIN_FORCE_HIZ_MASK 脚 (PIN_5 24V 分压 / PIN_6,7 下载脚)
               切真高阻 (M1=1,M0=0, 关内部弱上拉, 引脚仍可读); 其余数字输入脚
               走准双向 (保留弱上拉, 无外部上拉的按键/开关可直读). */
            if ((regs[REG_ADC_EN] & (1 << i)) || (PIN_FORCE_HIZ_MASK & (1 << i)))
                pin_set_mode_hiz(port, mask);
            else
                pin_set_mode_in(port, mask);
            pin_write(port, mask, 1); /* 输入锁存器置1 */
        }
        else
        {
            /* 先设锁存器=目标输出值, 再切推挽: 避免切输出瞬间锁存器仍为旧值(默认高)
               导致高有效 LED 在首次配置时闪一下 (System_Init P3=0xFF -> 锁存器=1).
               PWM 引脚不走此分支 (由 T4 翻转), 不受影响. */
            pin_write(port, mask, (regs[REG_DATA] & (1 << i)) ? 1 : 0);
            pin_set_mode_out(port, mask);
        }
    }
}

void apply_pullup(void)
{
    uint8 i;
    uint8 port, mask;
    for (i = 0; i < PINS_PER_CHANNEL; i++)
    {
        if (!(PIN_VALID_MASK & (1 << i)))
            continue;
        port = pin_map[i].port;
        mask = 1 << pin_map[i].pin;
        pin_set_pullup(port, mask, (regs[REG_PULLUP] & (1 << i)) ? 1 : 0);
    }
}

void apply_output(void)
{
    uint8 i;
    uint8 port, mask;
    for (i = 0; i < PINS_PER_CHANNEL; i++)
    {
        if (!(PIN_VALID_MASK & (1 << i)))
            continue;
        if (regs[REG_PWM_EN] & (1 << i))
            continue; /* PWM 引脚由 T4 管, 不直接写 */
        if (regs[REG_DIR] & (1 << i))
            continue; /* 输入引脚不写 */
        port = pin_map[i].port;
        mask = 1 << pin_map[i].pin;
        /* 加热棒强制关断 (断连/超温/断线): 数字输出模式下也强制关断 (兜底; PWM 模式由 pwm_scan 处理) */
        if (HEATER_FORCED_OFF() && i == HEATER_PIN_IDX)
            pin_write(port, mask, 0);
        else
            pin_write(port, mask, (regs[REG_DATA] & (1 << i)) ? 1 : 0);
    }
}

void read_input_pins(void)
{
    uint8 i;
    uint8 port, mask;
    regs[REG_INPUT] = 0;
    for (i = 0; i < PINS_PER_CHANNEL; i++)
    {
        if (!(PIN_VALID_MASK & (1 << i)))
            continue;
        /* PWM/输出引脚不读输入; 仅输入引脚读 */
        if (!(regs[REG_DIR] & (1 << i)))
            continue;
        if (regs[REG_PWM_EN] & (1 << i))
            continue;
        port = pin_map[i].port;
        mask = 1 << pin_map[i].pin;
        if (pin_read(port, mask))
            regs[REG_INPUT] |= (1 << i);
    }
}

// ---- UART2 单线物理层 ----
// P1.0=RX, P1.1=TX. 空闲: RX 准双向口(不开4K上拉), TX 高阻不上拉; 发送: P1.1 切推挽强驱动, 发完切回高阻.
void uart2_tx_drive(uint8 drive) /* drive=1 推挽, 0 高阻 (不开上拉) */
{
    uint8 mask = 0x02; /* P1.1 */
    if (drive)
    {
        P1M1 &= ~mask;
        P1M0 |= mask; /* 推挽 */
    }
    else
    {
        P1M0 &= ~mask;
        P1M1 |= mask; /* 高阻输入 (不开上拉) */
    }
}

void uart2_pins_idle(void) /* RX 准双向口(不开4K上拉), TX 高阻(不开上拉) */
{
    uint8 rx_mask = 0x01; /* P1.0 RX */
    uint8 tx_mask = 0x02; /* P1.1 TX */
    /* RX: 准双向口 (M1=0,M0=0, 内部弱上拉维持idle高), 不开 PxPU 4K上拉 */
    P1M0 &= ~rx_mask;
    P1M1 &= ~rx_mask;
    P1 |= rx_mask;
    P1PU &= ~rx_mask;
    /* TX: 高阻输入 (M1=1,M0=0), 不开上拉, 锁存器=1 */
    P1M0 &= ~tx_mask;
    P1M1 |= tx_mask;
    P1 |= tx_mask;
    P1PU &= ~tx_mask;
}

void UART2_Init(void) /* 1Mbps @ 24MHz (sys_clk), 定时器2 波特率 */
{
    uint16 brt = 65536 - sys_clk / 4 / HW_UART_BRT; /* 1M @ 24M: 24M/4/1M=6, brt=65530 (整除, 干净 1Mbps) */
    S2CON = 0x50;                                   /* 模式1, 允许接收 */
    T2L = brt & 0xFF;
    T2H = (brt >> 8) & 0xFF;
    AUXR |= 0x14;          /* bit4=T2R 启动T2, bit2=T2x12 1T */
    P_SW2 &= ~(0x01 << 0); /* UART2 选 P1.0/P1.1 */
    uart2_pins_idle();
    IE2 |= 0x01;  /* ES2 = 1 允许串口2中断 */
    IP2 |= 0x01;  /* PS2=1: UART2 中断高优先级 (IP2.0) */
    IP2H |= 0x01; /* PS2H=1: 最高优先级, 不被 Timer0/Timer1 打断丢字节 */
}

// 发送应答帧 (阻塞, 发完切回高阻)
void send_response(uint8 len)
{
    uint8 i;
    volatile uint16 ti_wait; /* 发送等 S2TI 忙等计数 (volatile 防优化删除) */
    IE2 &= ~0x01;            /* 关 RX 中断 (UART2 ES2) */
    P1 |= 0x02;              /* P1.1 锁存器=1 (推挽默认高=idle) */
    uart2_tx_drive(1);       /* TX 切推挽 */
    for (i = 0; i < len; i++)
    {
        S2BUF = tx_buf[i];
        for (ti_wait = 0; ti_wait < TX_BYTE_WAIT && !(S2CON & 0x02); ti_wait++)
            ; /* 等 S2TI (bit1); 带 TX_BYTE_WAIT 上限防 S2TI 异常不置位死循环卡死 */
        if (!(S2CON & 0x02))
            break;      /* S2TI 未置: TX 异常, 放弃剩余字节, 仍走下方清理切回高阻, 防死循环 */
        S2CON &= ~0x02; /* 清 S2TI */
    }
    // 延时 1bit 时间, 避免最后一个字节发完后立即切高阻导致总线被拉低, 影响下帧起始位识别
    delay5us();
    uart2_tx_drive(0); /* TX 切回高阻(不开上拉) */
    EA = 0;
    S2CON &= ~0x01; /* 清 S2RI */
    (void)S2BUF;
    rx_idx = 0;
    rx_ready = 0;
    rx_len = REQ_MAX;
    EA = 1;
    IE2 |= 0x01; /* 重开 RX (UART2) */
}

// ---- 应答帧组装 ----
// 应答: [A5, TYPE, STATUS, payload, CRC]. IO_SYNC/POLL 带 INPUT(2); POLL 另带使能位 ADC_VAL.
uint8 build_response(uint8 type)
{
    uint8 p = 3; /* 指向 payload 起点 (tx_buf[0]=A5, [1]=TYPE, [2]=STATUS) */
    uint16 mask;
    uint8 i;
    tx_buf[0] = FRAME_HDR_RSP;
    tx_buf[1] = type;
    tx_buf[2] = last_status;
    if (type == FT_IO_SYNC || type == FT_POLL)
    {
        read_input_pins();
        tx_buf[p++] = regs[REG_INPUT] >> 8;
        tx_buf[p++] = regs[REG_INPUT] & 0xFF;
    }
    if (type == FT_POLL)
    {
        mask = regs[REG_ADC_EN]; /* 与 master compute_rsp_total/parse_rsp 对齐: 不过滤, 无效位 adc_val=0 照发 */
        for (i = 0; i < PINS_PER_CHANNEL; i++)
        {
            if (mask & (1 << i))
            {
                tx_buf[p++] = regs[REG_PIN_F0_BASE + i] >> 8;
                tx_buf[p++] = regs[REG_PIN_F0_BASE + i] & 0xFF;
            }
        }
        /* POLL 应答末尾追加 2 字节 = 主机->小板请求丢包数 (tx_err_count).
           主机 compute_rsp_total/parse_rsp 配对多收 2 字节, 存 ch_tx_loss[] (经 0x26 v0 读). */
        tx_buf[p++] = tx_err_count >> 8;
        tx_buf[p++] = tx_err_count & 0xFF;
    }
    tx_buf[p] = crc8_atm(tx_buf, p);
    return p + 1;
}

//========================================================================
// ---- WS2812 (1颗, 复用 rgb 库, 数据线 P3.7) ----------------------------
//========================================================================
// RGB 集中 PIN_9: F0[9]=pwm_period[9] (高字节 R, 低字节 G), F1[9]=pwm_duty[9]=B.
// 换色仅写 F0[9]+F1[9] 两寄存器 (旧 F1[9/10/11] 三次). PIN_9 虚拟槽, 无物理脚, 不影响真 IO.
// 触发: PWM_EN bit9 置位 = WS2812 模式. rgb_write 内部已 EA=0/1 包住 24bit
// (≈30us; 24MHz 与 delay.h 标称 @24MHz 一致, rgb/delay 库时序原生匹配, 无需重校). 帧间 ms 级低电平自然形成
// >50us reset, 无需显式 rgb_rst. 主循环消费 ws2812_pending (process_request 置位).
uint8 ws2812_mode = 0;    /* PWM_EN bit9 */
uint8 ws2812_pending = 0; /* 颜色变脏, 主循环 bit-bang */

/* WS2812 报警 (基础版): 加热棒被板载保护强制关断 (超温/热敏断线/ADC 故障) 时,
   小板自行闪红灯 (0.5s 亮 / 0.5s 灭), 覆盖主机下发的颜色; 解除后恢复主机颜色 (未启用 WS2812
   模式则熄灭). 不依赖主机, 链路断开时仍能指示加热为何被关断.
   不触发红灯的两种关断: 链路掉线 (由 P1.4 工作指示灯 0.1s 快闪表示)、24V 欠压
   (欠压时 20ms 关断窗口反复触发/解除, 且按"宁可误关"设计, 不作为加热故障报警).
   节拍复用 led_toggle (100ms): 此处只翻转相位并置 ws2812_pending, bit-bang 仍由主循环做
   (rx_idx==0 时), 不在定时回调里关中断. */
#define WS2812_ALARM_R 0x50        /* 报警红亮度 (约 31%, 全亮刺眼) */
#define WS2812_ALARM_HALF_TICKS 5  /* 亮 / 灭各 5 个 100ms 节拍 */
/* 触发 WS2812 报警的保护: 与 HEATER_FORCED_OFF() 相比不含链路掉线与 24V 欠压 */
#define WS2812_ALARM_ACTIVE() (heater_overtemp_off || heater_openwire_off \
                               || adc_dma_fault)
uint8 ws2812_alarm = 0;     /* 1 = 报警中, WS2812 显示报警色 */
uint8 ws2812_alarm_lit = 0; /* 1 = 报警点亮相位 */
uint8 ws2812_alarm_div = 0;

void ws2812_alarm_tick(void)
{
    if (!ws2812_alarm)
    {
        if (!WS2812_ALARM_ACTIVE())
            return;
        ws2812_alarm = 1; /* 进入报警: 立即点亮 */
        ws2812_alarm_lit = 1;
        ws2812_alarm_div = 0;
    }
    else if (!WS2812_ALARM_ACTIVE())
    {
        ws2812_alarm = 0; /* 报警解除: 重写主机颜色 (未启用 WS2812 模式则熄灭) */
    }
    else
    {
        if (++ws2812_alarm_div < WS2812_ALARM_HALF_TICKS)
            return;
        ws2812_alarm_div = 0;
        ws2812_alarm_lit = !ws2812_alarm_lit;
    }
    ws2812_pending = 1;
}

void ws2812_update(void)
{
    uint8 r, g, b;
    if (ws2812_alarm)
    {
        /* 报警色优先于主机颜色 (报警期间主机改色不会盖掉闪烁) */
        r = ws2812_alarm_lit ? WS2812_ALARM_R : 0;
        g = 0;
        b = 0;
    }
    else if (ws2812_mode)
    {
        r = (uint8)((regs[REG_PIN_F0_BASE + 9] >> 8) & 0xFF); /* F0[9] 高字节 = R */
        g = (uint8)(regs[REG_PIN_F0_BASE + 9] & 0xFF);        /* F0[9] 低字节 = G */
        b = (uint8)(regs[REG_PIN_F1_BASE + 9] & 0xFF);        /* F1[9] = B */
    }
    else
    {
        r = 0; /* 报警刚解除且主机未启用 WS2812: 熄灭 */
        g = 0;
        b = 0;
    }
    rgb_write(g, r, b); /* GRB 顺序; rgb_write 内部 EA=0/1 */
}

void ws2812_init(void)
{
    RGB_PIN = 0; /* 先拉低锁存器, 避免切推挽瞬间输出高 */
    rgb_init();  /* P3.7 推挽 (RGB_PIN_MODE) */
}

// ---- 请求处理 ----
void process_request(void)
{
    uint8 type, len, total;
    uint8 p, i;
    uint16 val;
    uint8 crc;

    total = rx_idx;
    if (total < 5)
    {
        rx_ready = 0;
        return;
    } /* 至少 A5,5A,TYPE,LEN,CRC */
    crc = crc8_atm(rx_buf, total - 1);
    if (crc != rx_buf[total - 1])
    {
        last_status |= 0x01; /* CRC 错: 回响应但不应用 */
        tx_err_count++;      /* 主机->小板请求丢包: 请求帧 CRC 错 (未应用) */
        type = rx_buf[2];
        send_response(build_response(type));
        rx_ready = 0;
        return;
    }
    last_status &= ~0x01;
    /* 任一 CRC 通过的有效帧 = 链路存活: 刷新加热棒断连看门狗并解除强制关断.
       主控恢复后会全量重同步, 从机恢复跟随. */
    last_rx_ok_us = micros();
    heater_safety_off = 0;
    type = rx_buf[2];
    len = rx_buf[3];
    p = 4; /* payload 起点 */

    if (type == FT_IO_SYNC && len >= 6)
    {
        // uart_putbuff(UART_1, rx_buf, total); /* 收到请求, 透传到 UART1 (调试) */
        regs[REG_DIR] = (rx_buf[p] << 8) | rx_buf[p + 1];
        regs[REG_DATA] = (rx_buf[p + 2] << 8) | rx_buf[p + 3];
        regs[REG_PULLUP] = (rx_buf[p + 4] << 8) | rx_buf[p + 5];
        apply_direction();
        apply_pullup();
        apply_output();
    }
    else if (type == FT_PWM_CFG && len >= 26)
    {
        /* payload: PWM_EN(2, bits 0-11) + 12 period (pin 0-11), 固定 26B, 无 mask (取消分区) */
        regs[REG_PWM_EN] = ((uint16)rx_buf[p] << 8) | rx_buf[p + 1];
        regs[REG_PWM_EN] &= 0x0FFF;                        /* bits 0-11 */
        ws2812_mode = (regs[REG_PWM_EN] & 0x0200) ? 1 : 0; /* bit9: WS2812 模式 (PIN_9 颜色) */
        if (ws2812_mode)
            ws2812_pending = 1; /* 模式启用/重配, 主循环重发当前色 */
        p += 2;
        for (i = 0; i < PINS_PER_CHANNEL; i++)
        {
            val = (rx_buf[p] << 8) | rx_buf[p + 1];
            p += 2;
            regs[REG_PIN_F0_BASE + i] = val;
            pwm_counter[i] = 0; /* period 变更, 计数器复位 */
        }
        apply_direction(); /* PWM_EN 变化要重设引脚模式 */
    }
    else if (type == FT_PWM_DUTY && len >= 24)
    {
        /* payload: 12 duty (pin 0-11), 固定 24B, 无 mask (含 WS2812 B @pin9; R/G 走 FT_PWM_CFG) */
        for (i = 0; i < PINS_PER_CHANNEL; i++)
        {
            val = (rx_buf[p] << 8) | rx_buf[p + 1];
            p += 2;
            regs[REG_PIN_F1_BASE + i] = val;
        }
        if (ws2812_mode)
            ws2812_pending = 1; /* 颜色变, 主循环 bit-bang */
    }
    else if (type == FT_ADC_CFG && len >= 2)
    {
        /* payload: ADC_EN(2, bits 0-11) (取消分区, 12 脚统一) */
        regs[REG_ADC_EN] = ((uint16)rx_buf[p] << 8) | rx_buf[p + 1];
        regs[REG_ADC_EN] &= 0x0FFF;
        p += 2;
        /* ADC 使能的引脚切真高阻输入 (M1=1,M0=0): 关内部弱上拉, 防分压节点被抬高致读数偏高.
           (V1 板 P3.5 霍尔曾例外走准双向+弱上拉; V2 板无此例外, P3.5 已是 24V 低阻分压.) */
        for (i = 0; i < PINS_PER_CHANNEL; i++)
        {
            if ((regs[REG_ADC_EN] & (1 << i)) && (PIN_VALID_MASK & (1 << i)))
            {
                uint8 port = pin_map[i].port;
                uint8 pmask = 1 << pin_map[i].pin;
                pin_set_mode_hiz(port, pmask);
            }
        }
    }
    else if (type == FT_STATS_CLEAR)
    {
        /* 主控重启清链路统计: 清累计请求丢包数 (tx_err_count 跨主控重启残留, 会经
           FT_POLL 回填主控 ch_tx_loss 污染新会话丢包率), STC_IO_STATS 从主控固件
           重启起重新计. 主控 channels_init 置 DIRTY_STATS_CLEAR, 使能后首帧发本类型,
           ACK 才清脏 (失败重发, 保障送达). */
        tx_err_count = 0;
    }
    else if (type == FT_LED_CFG && len >= 2)
    {
        /* payload: LED_MODE(2, 低字节有效): 工作指示灯正常态模式, 越界值回落默认闪烁 */
        led_mode = (rx_buf[p + 1] < LED_MODE_COUNT) ? rx_buf[p + 1] : LED_MODE_BLINK;
        led_div = 0; /* 模式变更, 相位从头开始 */
    }
    /* FT_POLL: 无 payload, 仅回 INPUT+ADC_VAL */

    send_response(build_response(type));
    rx_ready = 0;
}

// ---- UART 中断 (请求帧接收状态机) ----
// UART2 接收中断 (interrupt 8 / UART2_VECTOR, S2CON/S2BUF)
void UART2_ISR(void) interrupt UART2_VECTOR
{
    uint8 rx;
    if (S2CON & 0x02)
    {
        S2CON &= ~0x02;
    }
    if (S2CON & 0x01)
    {
        S2CON &= ~0x01;
        rx = S2BUF;
        rx_last_byte_us = system_us; /* 记录最近收字时间, 供主循环判帧间隔超时 */
        if (rx_idx == 0)
        {
            if (rx == FRAME_HDR_REQ0)
            {
                rx_buf[0] = rx;
                rx_idx = 1;
            }
        }
        else if (rx_idx == 1)
        {
            if (rx == FRAME_HDR_REQ1)
            {
                rx_buf[1] = rx;
                rx_idx = 2;
            }
            else if (rx == FRAME_HDR_REQ0)
            {
                rx_buf[0] = rx;
                rx_idx = 1;
            }
            else
            {
                rx_idx = 0;
            }
        }
        else
        {
            if (rx_ready)
                return; /* 上一帧未处理, 丢弃后续字节 (单线半双工下不应有, 防御) */
            if (rx_idx >= REQ_MAX)
            {
                rx_idx = 0; /* 超长保护: LEN 异常或状态机错位, 复位 */
                return;
            }
            rx_buf[rx_idx++] = rx;
            if (rx_idx == 4)
            {
                /* 收到 [A5,5A,TYPE,LEN], 算请求总长 */
                rx_len = 4 + rx_buf[3] + 1; /* 头4 + payload + CRC1 */
                if (rx_len > REQ_MAX)
                    rx_len = REQ_MAX;
            }
            if (rx_idx >= rx_len)
            {
                rx_ready = 1; /* 收齐, 交主循环处理 (中断里不处理, 避免耗时) */
            }
        }
    }
}

// ---- 软件 PWM 扫描 (JSTime 回调, PWM_TICK_US 节拍; 与主机 local_pwm_scan 一致) ----
// STC8H1K17T 无 Timer4, PWM 不再用 Timer1 硬件中断, 改由 JSTime 软件定时器 (Timer0 时基)
// 驱动: 主循环 JSTime_refresh 到期即扫描. 逐引脚独立周期/计数器, 各自在自身周期起点
// 置高(duty>0), 在 counter==duty 翻低. Timer1 空闲 (UART2 用 T2 波特率, Timer0 做 JSTime).
// 注: 软节拍有 ~JSTime 粒度抖动 (非硬件 ISR 精确), 适用于加热棒/风扇等低频 PWM.
void pwm_scan(void)
{
    uint8 i;
    uint8 port, mask;
    uint16 period, duty;
    if (regs[REG_PWM_EN] == 0)
    {
        for (i = 0; i < PINS_PER_CHANNEL; i++)
            pwm_counter[i] = 0;
        return;
    }
    /* 每引脚独立周期/计数: 各自在自身周期起点置高, 在 counter==duty 翻转置低 */
    for (i = 0; i < PINS_PER_CHANNEL; i++)
    {
        if (!(regs[REG_PWM_EN] & (1 << i)))
            continue;
        if (!(PIN_VALID_MASK & (1 << i)))
            continue;
        /* 加热棒强制关断 (断连/超温/断线): 强制关断, 跳过正常 PWM (防 duty 把加热棒拉高热失控) */
        if (HEATER_FORCED_OFF() && i == HEATER_PIN_IDX)
        {
            pin_write(pin_map[i].port, 1 << pin_map[i].pin, 0);
            continue;
        }
        period = regs[REG_PIN_F0_BASE + i];
        if (period == 0)
            period = 1;
        pwm_counter[i]++;
        if (pwm_counter[i] >= period)
        {
            /* 该引脚周期起点: duty>0 置高 (输出有效) */
            pwm_counter[i] = 0;
            if (regs[REG_PIN_F1_BASE + i] != 0)
            {
                port = pin_map[i].port;
                mask = 1 << pin_map[i].pin;
                pin_write(port, mask, 1);
            }
        }
        duty = regs[REG_PIN_F1_BASE + i];
        if (duty == 0)
        {
            /* 占空比0: 始终低 */
            port = pin_map[i].port;
            mask = 1 << pin_map[i].pin;
            pin_write(port, mask, 0);
        }
        else if (duty < period && pwm_counter[i] == duty)
        {
            /* 该引脚翻转点: 置低 */
            port = pin_map[i].port;
            mask = 1 << pin_map[i].pin;
            pin_write(port, mask, 0);
        }
    }
}

// ---- ADC ----
// ADC 通道 -> 引脚号 (STC8H1K17T; P1.x->CHS(x), P3.x->CHS(8+x), P5.4->CHS2), 0xFF = 非扫描通道.
// DMA 结果行自带通道号, 直接查表落到引脚 (替代旧的 pin_to_adc_chs 逐引脚 if 链).
//   PIN_1 P3.4 热敏     -> CHS 12
//   PIN_2 P3.6 霍尔     -> CHS 14
//   PIN_3 P3.2 焊盘引出 -> CHS 10
//   PIN_5 P3.5 24V 分压 -> CHS 13
//   PIN_8 P1.3 霍尔2    -> CHS 3
//   PIN_10 P5.4 板载NTC -> CHS 2
//   PIN_11 P1.5 ADC     -> CHS 5
code uint8 adc_chs_to_pin[16] = {
    0xFF, /* CHS0  P1.0 UART2 RX */
    0xFF, /* CHS1  P1.1 UART2 TX */
    10,   /* CHS2  P5.4 PIN_10 板载 NTC */
    8,    /* CHS3  P1.3 PIN_8 霍尔2 */
    0xFF, /* CHS4  P1.4 工作指示 LED */
    11,   /* CHS5  P1.5 PIN_11 ADC */
    0xFF, /* CHS6  P1.6 加热指示 LED */
    0xFF, /* CHS7  P1.7 PIN_4 风扇 */
    0xFF, /* CHS8  P3.0 PIN_6 */
    0xFF, /* CHS9  P3.1 PIN_7 */
    3,    /* CHS10 P3.2 PIN_3 */
    0xFF, /* CHS11 P3.3 PIN_0 加热棒 */
    1,    /* CHS12 P3.4 PIN_1 热敏 NTC */
    5,    /* CHS13 P3.5 PIN_5 24V 分压 */
    2,    /* CHS14 P3.6 PIN_2 霍尔 */
    0xFF  /* CHS15 P3.7 WS2812 数据线 */
};

void ADC_Init(void)
{
    ADC_CONTR |= 1 << 7; /* 开 ADC 电源 */
    ADCCFG &= ~0x0F;
    ADCCFG |= 0x02;   /* ADC 时钟 = SYSclk/2/(2+1) */
    ADCCFG |= 1 << 5; /* 右对齐 */
}

static uint32 adc_dma_now(void)
{
    uint8 interrupt_state = EA;
    uint32 now;
    EA = 0;
    now = system_us;
    EA = interrupt_state;
    return now;
}

// ADC DMA 固定配置 (缓冲地址 / 结果格式 / 扫描通道): 每批都相同, 仅初始化时执行一次.
// 启动一批固定依次扫描 7 个 ADC 引脚通道 (每通道采 1 次), 与 ADC_EN 无关.
// 含 PIN_5/CHS13 (欠压保护) 与 PIN_1/CHS12 (超温/断线保护), 两者均不依赖上位机配置.
void DMA_ADC_Init(void)
{
    uint16 dma_addr = (uint16)&ADC_DMABuffer[0];
    DMA_ADC_CR = 0x00;
    DMA_ADC_STA = 0x00;
    DMA_ADC_CFG = 0x00; // 不启用 DMA 中断, 主循环轮询 ADCIF
    DMA_ADC_RXAH = (uint8)(dma_addr >> 8);
    DMA_ADC_RXAL = (uint8)dma_addr;
    DMA_ADC_CFG2 = 0x00; // 每通道采 1 次; 结果行长度为 2*1+4 = 6 字节
    DMA_ADC_CHSW0 = ADC_DMA_CHSW0;
    DMA_ADC_CHSW1 = ADC_DMA_CHSW1;
}

// 启动一批 ADC DMA (主循环每批调用): 只做清完成标志 + 启动, 不重复写固定配置.
void DMA_ADC_Start(void)
{
    adc_dma_safety_mask = 0;
    DMA_ADC_STA = 0x00;
    DMA_ADC_CR = 0xc0; // bit7 1:Enable ADC_DMA, bit6 1:Start ADC_DMA
    adc_dma_started_us = adc_dma_now();
    adc_dma_in_flight = 1;
}

// DMA 完成后处理该通道的一次结果 (7 个 ADC 引脚都处理, 不看 ADC_EN):
//   ADC_AVG_ENABLE=0: ADC_EN 使能且非 PWM 的引脚, 结果直接写入 ADC_VAL (F0); 其余引脚丢弃.
//   ADC_AVG_ENABLE=1: 累加到 adc_sum/adc_count, 由 adc_avg_update 按 2ms 窗口取平均后写入.
// 24V 监测按单次结果判定, 不做软件平均.
static void adc_consume_dma_sample(uint8 chs, uint16 val)
{
    uint8 i = adc_chs_to_pin[chs];
    val &= 0x0FFF;
    if (chs == HEATER_NTC_ADC_CHS
            && val > HEATER_OVERTEMP_RECOVER_ADC
            && val < HEATER_OPENWIRE_RECOVER_ADC)
        adc_dma_safety_mask |= 0x01;
    if (chs == HEATER_VIN_ADC_CHS && val >= HEATER_VIN_LOW_ADC)
        adc_dma_safety_mask |= 0x02;

    /* 欠压保护按 DMA 单次结果判定, 不参与软件平均, 且不依赖 ADC_EN. */
    if (chs == HEATER_VIN_ADC_CHS && val < HEATER_VIN_LOW_ADC)
    {
        heater_vin_low_off = 1;
        EA = 0; /* system_us 32-bit 写原子化 (同 rx_timeout_check 的读保护) */
        heater_vin_off_until_us = system_us + HEATER_VIN_OFF_HOLD_US;
        EA = 1;
    }

    if (i == 0xFF)
        return; /* 不在本板扫描表内, 结果丢弃 */
#if ADC_AVG_ENABLE
    adc_sum[i] += val;
    adc_count[i]++;
#else
    /* PWM 脚 F0 = PWM_PERIOD, 不能写入 ADC 值 */
    if ((regs[REG_ADC_EN] & (1 << i)) && !(regs[REG_PWM_EN] & (1 << i)))
        regs[REG_PIN_F0_BASE + i] = val;
#endif
    if (i == HEATER_NTC_PIN_IDX)
    {
        adc_sum_thermal += val;
        adc_count_thermal++;
    }
}

void adc_poll_one(void)
{
    uint8 slot, offset, chs;
    uint16 val;
    if (!adc_dma_in_flight)
    {
        DMA_ADC_Start();
        return;
    }
    if (!(DMA_ADC_STA & 0x01))
    {
        uint32 now = adc_dma_now();
        if ((uint32)(now - adc_dma_started_us) >= ADC_DMA_TIMEOUT_US)
        {
            adc_dma_fault = 1;
            pin_write(pin_map[HEATER_PIN_IDX].port,
                      1 << pin_map[HEATER_PIN_IDX].pin, 0);
            DMA_ADC_CR = 0x00;
            DMA_ADC_STA = 0x00;
            adc_dma_in_flight = 0;
            DMA_ADC_Start();
        }
        return;
    }

    DMA_ADC_STA = 0x00; /* 清 ADCIF */
    adc_dma_in_flight = 0;
    for (slot = 0; slot < ADC_DMA_CHANNELS; slot++)
    {
        offset = slot * ADC_DMA_ROW_SIZE;
        chs = ADC_DMABuffer[offset + 2 * ADC_DMA_SAMPLES];
        val = ((uint16)ADC_DMABuffer[offset + 2 * ADC_DMA_SAMPLES + 2] << 8)
            | ADC_DMABuffer[offset + 2 * ADC_DMA_SAMPLES + 3];
        adc_consume_dma_sample(chs, val);
    }
    // DMA 超时后, 只有热敏与 VIN 都恢复到安全范围才解除加热禁止.
    if (adc_dma_safety_mask == 0x03)
        adc_dma_fault = 0;
    DMA_ADC_Start();
}

#if ADC_AVG_ENABLE
// 每 2ms: 各使能 ADC 引脚取平均写入 adc_val, 清零累加器 (主循环 JSTime 回调).
// 2ms 窗口内该引脚若无 DMA 结果则保留旧 adc_val 不动, 仍清零累加器防陈旧累积.
// 加热超温/断线由 heater_safety_tick 用 NTC 的 10ms 慢平均 (adc_thermal_val) 独立判断;
// 24V 欠压在每个 DMA 批次按单次样本即时判定, 见上.
void adc_avg_update(void)
{
    uint8 i;
    for (i = 0; i < PINS_PER_CHANNEL; i++)
    {
        /* 累加对所有通道进行 (不看 ADC_EN), 仅 ADC_EN 使能且非 PWM 的引脚写入 F0:
           PWM 脚 F0 = PWM_PERIOD, 写入 ADC 值会破坏周期. 无 ADC 通道的引脚 (PIN_9) 计数恒 0, 自然跳过. */
        if ((regs[REG_ADC_EN] & (1 << i)) && !(regs[REG_PWM_EN] & (1 << i)) && adc_count[i] > 0)
            regs[REG_PIN_F0_BASE + i] = (uint16)(adc_sum[i] / adc_count[i]);
        adc_sum[i] = 0;
        adc_count[i] = 0;
    }
}
#endif /* ADC_AVG_ENABLE */

// ---- RX 帧间隔超时检查 (主循环调用, 用 micros 判定) ----
// 32-bit 时间读必须 EA=0 原子化: 8 位机裸读会被 Timer0/UART2 ISR 劈中读到撕裂值,
// 偏低 256us 即令差值无符号回绕假性 >=RX_TIMEOUT_US, 帧接收中途误判断裂复位
// (= tx_loss==rx_loss 成对丢包的根因). EA=0 仅包两次读 (~2-4us < 10us 字节窗, 不丢 RX).
void rx_timeout_check(void)
{
    uint32 now, last;
    if (rx_idx > 0 && !rx_ready)
    {
        EA = 0;
        now = system_us;
        last = rx_last_byte_us;
        EA = 1;
        if ((uint32)(now - last) >= RX_TIMEOUT_US)
        {
            tx_err_count++; /* 主机->小板请求丢包: 帧断裂/超时 (接收中途断) */
            rx_idx = 0;
            rx_len = REQ_MAX;
        }
    }
}

// ---- 加热棒断连保护检查 (主循环调用) ----
void heater_vin_window_check(void); /* 前置声明: 定义在 heater_thermal_check 之后 */
// 收不到主控有效帧超过 HEATER_LINK_TIMEOUT_US -> 置 heater_safety_off 强制关断加热棒.
// 先跑 heater_vin_window_check: 24V 欠压 20ms 强制关断窗口到期清标志 (仍欠压会被下次
// 采样立即再触发), 其余保护 (超温/断线) 各自在 heater_safety_tick 里迟滞自愈.
// 再检 HEATER_FORCED_OFF(): 任一标志成立时持续拉低 (与断连保护同兜底).
// 主控恢复通信 -> process_request 清零 heater_safety_off, 恢复跟随.
void heater_watchdog_check(void)
{
    uint32 now;
    heater_vin_window_check();
    if (HEATER_FORCED_OFF())
    {
        pin_write(pin_map[HEATER_PIN_IDX].port,
                  1 << pin_map[HEATER_PIN_IDX].pin, 0);
        return;
    }
    EA = 0; /* system_us 32-bit 读原子化: 撕裂回绕会假性断连误关加热棒 (同 rx_timeout_check) */
    now = system_us;
    EA = 1;
    if ((uint32)(now - last_rx_ok_us) >= HEATER_LINK_TIMEOUT_US)
    {
        heater_safety_off = 1;
        pin_write(pin_map[HEATER_PIN_IDX].port,
                  1 << pin_map[HEATER_PIN_IDX].pin, 0);
    }
}

// ---- 加热棒超温/断线保护判断 (heater_safety_tick 每 10ms 调用, 用 NTC 10ms 慢平均) ----
// 用 adc_thermal_val (NTC 的 10ms 慢平均) 比对阈值迟滞, 置/清标志.
// 不再每轮主循环单次采样: 单次采样会抓到加热棒(P3.3)开关瞬态耦合到相邻 P3.4 的
// 单次 ADC 尖峰 (室温 ADC~3884, 尖峰可瞬时 >4080), 单次采样即锁存 openwire -> 加热棒
// 强制关断 -> 下一轮标志清除, 但数字模式(output_pin)下 apply_output 仅在收到 IO_SYNC 时
// 跑, 主机不重发 -> 加热棒永久关断, 表现"无法控制加热器". 10ms 慢平均免疫单次尖峰.
// 标志经 HEATER_FORCED_OFF() 由 pwm_scan/apply_output/heater_watchdog_check 强制关断.
// 迟滞: 超温 <OVERTEMP 触发 >OVERTEMP_RECOVER 恢复; 断线 >OPENWIRE 触发 <OPENWIRE_RECOVER 恢复.
// 短路 (R=0, ADC=0) 落入超温分支一并保护; 启动时室温 ADC~3884, 两标志均不触发.
// DMA 每批固定扫描 CHS12, 加热保护不依赖 adc_en bit1 (adc_en bit1 只决定 adc_val[1] 是否每 2ms 刷新供主机读).
// 24V 欠压同样不走慢平均: DMA 通道扫描始终包含 CHS13, 见 HEATER_VIN_LOW_ADC 注释块.
void heater_thermal_check(void)
{
    uint16 adc = adc_thermal_val;
    if (!heater_overtemp_off)
    {
        if (adc < HEATER_OVERTEMP_ADC)
            heater_overtemp_off = 1;
    }
    else if (adc > HEATER_OVERTEMP_RECOVER_ADC)
    {
        heater_overtemp_off = 0;
    }
    if (!heater_openwire_off)
    {
        if (adc > HEATER_OPENWIRE_ADC)
            heater_openwire_off = 1;
    }
    else if (adc < HEATER_OPENWIRE_RECOVER_ADC)
    {
        heater_openwire_off = 0;
    }
}

// ---- 加热棒 24V 欠压 20ms 强制关断窗口到期检查 (主循环 heater_watchdog_check 调用) ----
// 欠压触发 (adc_poll_one 单次采样 <15V) 时锁 20ms 无条件关断窗口, 到期由本函数清标志
// 恢复跟随; 若窗口过后仍欠压, 下一批 DMA 结果仍低时立即再触发 -> 持续欠压下
// 加热棒近乎全关 (每 20ms 至多导通一个 PWM 节拍), 不需要迟滞恢复阈值.
// 到期判定用无符号差值回绕安全比较 (同 rx_timeout_check), system_us 读 EA=0 原子化.
void heater_vin_window_check(void)
{
    uint32 now;
    if (!heater_vin_low_off)
        return;
    EA = 0;
    now = system_us;
    EA = 1;
    if ((uint32)(now - heater_vin_off_until_us) < 0x80000000UL)
        heater_vin_low_off = 0; /* 窗口到期恢复; 若仍欠压, 下一批 DMA 结果会重新触发保护 */
}

// 每 10ms (JSTime): 用 NTC 的 10ms 慢平均刷新 adc_thermal_val, 再调 heater_thermal_check
// (超温/断线). 独立于 ADC 2ms 快平均 (adc_val): 加热棒 PWM 开关瞬态耦合 P3.4 的单次尖峰
// 在 10ms 窗口被稀释, 2ms 窗口样本仍不足以抗尖峰 -> 加热保护单独走 10ms 累加器.
// 10ms 内无采样则保留旧值 (NTC/CHS12 固定在 DMA 扫描内, 不依赖 adc_en).
// 24V 欠压不在此处: DMA 每批单次判定 + heater_vin_window_check 窗口到期恢复.
void heater_safety_tick(void)
{
    if (adc_count_thermal > 0)
        adc_thermal_val = (uint16)(adc_sum_thermal / adc_count_thermal);
    adc_sum_thermal = 0;
    adc_count_thermal = 0;
    heater_thermal_check();
}

//========================================================================
// ---------------------- 工作指示灯 (P1.4 闪烁 / P1.6 加热指示) --------
//========================================================================
// P1.4 接工作指示: 链路断联 (heater_safety_off, 含换接挂起静默期) 改 0.1s 快闪 (10Hz),
// 现场一眼分辨"在跑但没连上" (多热端换接排障用); 正常态的模式由主机配置 (FT_LED_CFG,
// 断电复位回默认 BLINK): BLINK 0.5s 翻转 (1Hz, 原行为) / ON 常亮 / SLOW 慢闪 / OFF 常灭.
// 实现以 100ms 固定节拍 + 模式表 {周期, 点亮时长} (单位: 节拍数), 断联时每拍翻转.
// P1.6 接加热棒指示, 由主循环跟随 P3.3 (加热棒) 原始电平:
//   加热棒开则亮, 关则灭; 若加热棒走 PWM 则按 PWM 频率闪 (跟随原始电平, 用户确认).
// 两脚均推挽输出, 不在 IO 引脚映射表 (PIN_VALID_MASK) 内, 不与 IO/PWM/ADC 冲突.
// 模式号 LED_MODE_* 与 led_mode/led_div 定义在帧类型段 (process_request 要用).
struct LedPattern
{
    uint8 period; /* 周期 (100ms 节拍数) */
    uint8 on;     /* 每周期点亮时长 (100ms 节拍数) */
};
code struct LedPattern led_pattern[LED_MODE_COUNT] = {
    {10, 5},  /* BLINK */
    {1, 1},   /* ON */
    {20, 10}, /* SLOW */
    {1, 0}    /* OFF */
};
void led_toggle(void)
{
    ws2812_alarm_tick(); /* WS2812 报警闪烁共用本 100ms 节拍 (只置 pending, 不在此 bit-bang) */
    if (heater_safety_off)
    {
        /* 断联: 0.1s 快闪 (恢复后 led_div 重新计数) */
        LED_PIN = !LED_PIN;
        led_div = 0;
        return;
    }
    led_div++;
    if (led_div >= led_pattern[led_mode].period)
        led_div = 0;
    LED_PIN = (led_div < led_pattern[led_mode].on);
}
// 初始化 LED: P1.4(闪烁) + P1.6(加热指示) 推挽输出, 起始灭, 注册 100ms 翻转回调.
// 注意: P3.4 是热敏 NTC (ADC 输入), 此处不再碰 (主板曾用 P3.4 做 LED2, 喷头板不可).
void led_init(void)
{
    uint8 m1 = 1 << 6; /* P1.6 加热指示 */
    uint8 m2 = 1 << 4; /* P1.4 闪烁 */
    P1M1 &= ~m1;
    P1M0 |= m1; /* P1.6 推挽 (M1=0,M0=1) */
    P1M1 &= ~m2;
    P1M0 |= m2;  /* P1.4 推挽 */
    LED_PIN = 0; /* 起始灭 */
    LED1_PIN = 0;
    setInterval(led_toggle, 100); /* 定时器 id 不保存 (无需 clearTime) */
}
// 注: P1.5 原为红外光源 (ir_light_init 推挽恒高), V2.5.0 起改为 ADC 引脚 PIN_11,
// 不再驱动; 引脚模式由 apply_direction 按 DIR/ADC_EN 配置 (默认高阻输入).
//========================================================================
// ---------------------- 工作指示灯  结束--------------------------------
//========================================================================

// ---- 系统初始化 ----
void System_Init(void)
{
    uint8 i;
    /* 端口默认准双向输入 */
    P1M0 = 0x00;
    P1M1 = 0x00;
    P1 = 0xFF;
    P3M0 = 0x00;
    P3M1 = 0x00;
    P3 = 0xFF;
    /* PIN_6/7 (P3.0/P3.1 下载脚) 默认高阻: 上电即不驱动外部电路 (下载安全);
       上位机 IO_SYNC 配置后按 DIR 走 (输入仍高阻见 PIN_FORCE_HIZ_MASK, 输出推挽). */
    P3M0 &= ~0x03;
    P3M1 |= 0x03;
    /* PIN_10 (P5.4 板载 NTC) 默认高阻: 上电即关内部弱上拉, 防抬高 NTC 分压节点致读数偏高
       (复位脚是否转 IO 由 STC-ISP 下载选项决定, 未设则 PxM 对 P5.4 无效, 仍为复位脚) */
    P5M0 &= ~0x10;
    P5M1 |= 0x10;
    /* PIN_11 (P1.5 ADC) 默认高阻: 上电即关内部弱上拉并停驱动 (原红外光源推挽已取消),
       防弱上拉抬高模拟输入节点致读数偏高; 之后由 apply_direction 按 DIR/ADC_EN 配置 */
    P1M0 &= ~0x20;
    P1M1 |= 0x20;
    /* 寄存器影子默认值: 整表清 0, 再设 DIR=全输入 (与主机 channels_init 一致) */
    for (i = 0; i < REG_TABLE_SIZE; i++)
        regs[i] = 0x0000;
    regs[REG_DIR] = 0xFFFF;
    regs[REG_ADC_EN] = 0x0D2E; /* 专用小板: ADC 默认启用 PIN_1(热敏)/PIN_2(霍尔)/PIN_3(焊盘)/PIN_5(24V)/PIN_8(霍尔2)/PIN_10(板载 NTC)/PIN_11(P1.5), 不需上位机 FT_ADC_CFG */
    for (i = 0; i < PINS_PER_CHANNEL; i++)
    {
        pwm_counter[i] = 0;
#if ADC_AVG_ENABLE
        adc_sum[i] = 0;
        adc_count[i] = 0;
#endif
    }
    adc_sum_thermal = 0;
    adc_count_thermal = 0;
    adc_thermal_val = 0;
    rx_idx = 0;
    rx_ready = 0;
    rx_len = REQ_MAX;
    last_status = 0;
    tx_err_count = 0;
    rx_last_byte_us = 0;
    adc_dma_in_flight = 0;
    adc_dma_fault = 0;
    adc_dma_safety_mask = 0;
    adc_dma_started_us = 0;
    heater_safety_off = 0;
    heater_overtemp_off = 0;
    heater_openwire_off = 0;
    heater_vin_low_off = 0;
    heater_vin_off_until_us = 0;
    last_rx_ok_us = 0;
}

void main(void)
{
    P_SW2 |= 0x80; // 使能访问 XFR，没有冲突不用关闭
    AUXR &= ~0x02; // 允许访问内部扩展 RAM
    System_Init();
    UART2_Init();  /* UART2 (P1.0/P1.1) 单线半双工通信, T2 波特率 */
    JSTime_init(); /* 定时器0 时基 + JSTime 槽清零 */
    ADC_Init();
    DMA_ADC_Init(); /* ADC DMA 固定配置 (地址/格式/扫描通道), 仅此一次 */
    apply_direction();
    apply_pullup();
    DMA_ADC_Start(); /* 启动第一批: 每批固定扫描 7 个 ADC 引脚通道 (含 CHS13 供 24V 欠压保护), 不依赖 ADC_EN. */
    EA = 1; /* 开总中断 */
    /* 工作指示灯: P1.4 正常 0.5s / 断联 0.1s 翻转 (JSTime 驱动); P1.6 加热指示由主循环跟随加热棒 */
    led_init();
    ws2812_init(); /* WS2812 (P3.7) 数据线推挽初始化 */
    /* ADC DMA: 每批固定扫描 7 个 ADC 引脚通道 (含 CHS13 供 24V 欠压保护), 不依赖 ADC_EN. */
#if ADC_AVG_ENABLE
    setInterval_us(adc_avg_update, ADC_AVG_INTERVAL_US);
#endif
    /* 加热保护: 10ms 慢平均判超温/断线 (独立于 ADC 2ms 快平均, 抗 PWM 耦合尖峰). */
    setInterval_us(heater_safety_tick, THERMAL_CHECK_INTERVAL_US);
    /* 软件 PWM: JSTime 软定时器驱动 (PWM_TICK_US 节拍), 与主机 local_pwm_scan 一致; Timer1 空闲 */
    setInterval_us(pwm_scan, PWM_TICK_US);
    last_rx_ok_us = micros(); /* 加热棒断连看门狗 grace 起点 (Timer0 已起跑) */
    WDT_CONTR = 0x35 | 0x80;  /* 使能看门狗 (bit7 EN 写一次硬件锁存; 代码使能不依赖 ISP 配置字).
                                 主循环挂死 (如 send_response 的 S2TI 死等) 时复位自恢复, 免断电;
                                 亦保加热棒安全: 挂死会令 heater_watchdog_check 停转 -> 复位关断加热.
                                 PS 与喂狗 0x35 一致 (作者选定, 时限已验, 主循环 <1ms 远小于). */
    while (1)
    {
        adc_poll_one();   /* 上一批 DMA 已完成则读出各通道结果写入 ADC_VAL 并启动下一批; 未完成时不阻塞. */
        JSTime_refresh(); /* 刷新软件定时器, 执行到期回调 (2ms ADC 平均 / 10ms 热保护 / PWM / LED) */
        if (rx_ready)
            process_request();   /* 处理收齐的请求帧 */
        rx_timeout_check();      /* 帧间隔超时重置接收状态机 */
        heater_watchdog_check(); /* 加热棒断连保护: 链路掉线强制关断 (含超温/断线标志由 heater_safety_tick 判, 欠压窗口到期也在此清) */
        /* WS2812 刷色: process_request 置 ws2812_pending 后, 总线空闲(rx_idx==0 无半帧)时消费.
           rgb_write 内部关 EA ~30us, 避开正在接收的帧; 万一撞上下一帧首字节 -> CRC 错下轮重发. */
        if (ws2812_pending && rx_idx == 0)
        {
            ws2812_pending = 0;
            ws2812_update();
        }
        LED1_PIN = P3_3;  /* LED1 跟随加热棒 P3.3 原始电平 (开亮/关灭; 走PWM则按PWM频率闪) */
        WDT_CONTR = 0x35; /* 喂狗 (如启用) */
    }
}
