
/**
 * @file    spi_stc_io_slave_head.c
 * @brief   Klipper SPI IO 扩展 - STC8H 喷头小板固件 (IO 扩展从机, 单线 UART2)
 *
 * 系统拓扑中的角色 (配套主控固件 src/stc32g/spi_stc32_io_master.c,
 * 上位机模块 klippy/extras/spi_stc_io.py, 用法见 spi_stc_io.md):
 *
 *   Klipper MCU ──SPI──▶ STC32G8K64 主控 (纯转发) ──单线 UART2 1Mbps──▶ 本板 (12 IO 从机)
 *
 * 本固件职责: 自主执行 IO / 上拉 / 软件 PWM / 12-bit ADC 采样与平均, 不依赖主控
 *   实时驱动; 作为喷头板还承载加热输出与独立安全保护 (不依赖上位机):
 *   - 超温 / 热敏断线: heater_thermal_tick 用 NTC 10ms 慢平均判定 (与 1ms 快平均
 *     解耦, 抗 PWM 耦合尖峰), 触发即锁存 HEATER_FORCED_OFF 强制关断加热棒;
 *   - 链路掉线: 超时收不到主控有效帧即强制关断加热棒 (主循环看门狗兜底);
 *   - 1 颗 WS2812 (数据线 P3.7, 颜色集中 PIN_9 虚拟槽), 由主控 PWM_EN bit9 触发; 超温/断线
 *     强制关断加热棒时小板自行闪红灯 (不依赖主机), 见 ws2812_alarm_tick.
 *
 * 硬件/编译: STC8H1K08T/STC8H1K17T @ 24MHz (STC-ISP 烧录 IRC=24MHz), Keil C51;
 *   依赖 lib/delay.h, lib/rgb.h.
 *
 * @version V1.3.0  2026-12-17  (同步自 V2 喷头板通用逻辑) ① WS2812 报警: 超温/热敏断线
 *                              强制关断加热棒时小板自行闪红灯 (0.5s 亮/灭), 覆盖主机颜色,
 *                              解除后恢复 (ws2812_alarm_tick). ② 工作指示灯 (P1.4) 正常态
 *                              模式可由主机配置: 新帧 FT_LED_CFG (0x07) BLINK/ON/SLOW/OFF,
 *                              断联快闪不受影响 (100ms 节拍 + 模式表).
 * @version V1.2.0  2026-12-17  加热棒超温联锁阈值 300C/280C -> 290C/270C (ADC 90/120 ->
 *                              105/135, 迟滞 20C 不变): 主机路径失效时本联锁是唯一防线,
 *                              原 300C 与主机 max_temp 量程同值动作太晚. 290C 仍高于常见
 *                              打印温度, 日后用 >270C 高温耗材须回调.
 * @version V1.1.0  2026-09-10  FT_STATS_CLEAR (0x06): 主控重启清 tx_err_count (链路统计
 *                              随主控固件重启重新计; 配套主控固件 V1.4.0)
 * @version V1.0.0  2026-08-16  实现 SPI 转 10 路串口总线的非实时 IO 扩展
 *
 * Copyright (C) 2026  b站-仁泉之子
 * 本文件可在 GNU GPLv3 许可证条款下分发。
 * This file may be distributed under the terms of the GNU GPLv3 license.
 */

// 通信: UART2 (P1.0 RX / P1.1 TX) 单线半双工, 定时器2 做波特率发生器, 1Mbps
//   UART1 (P3.0/P3.1) = ISP 下载 + 调试打印, 不参与通信 (空闲)
// 定时器0: 软件定时 (50us tick, JSTime 时基; PWM/ADC/LED 软定时器均基于此)
// 定时器1: 空闲 (PWM 改用 JSTime 软件定时器, 与主机 local_pwm_scan 一致)
// 定时器2: UART2 波特率发生器
// ADC: 12 位
//
// 可用引脚 (12 IO 设计, 取消 ADC/PWM 分区, 5 真 IO):
//   PIN_0 = P3.3  加热棒 (出, PWM; 独立超温300C/断线保护: heater_thermal_tick 用 PIN_1 的 10ms 慢平均 ADC 强制关断)
//   PIN_1 = P3.4  热敏 NTC (4.7k 上拉, 入, ADC CHS12)
//   PIN_2 = P3.5  霍尔1 MT9105ET (入, ADC CHS13)
//   PIN_3 = P3.6  霍尔2 MT9105ET (入, ADC CHS14)
//   PIN_4 = P1.7  风扇 (出, PWM)
//   PIN_5..8 = 空 (0xFF)
//   PIN_9,10,11 = WS2812 R/G/B 颜色 (虚拟槽, 无物理脚; 数据线 P3.7)
//   P3.0 P3.1 = UART1 下载/调试, 不参与 IO
//   P1.0 P1.1 = UART2 通信, 不参与 IO
//   P3.7 = WS2812 数据线 (rgb 库 bit-bang, 不参与 IO)
//   P1.4 = 工作闪烁指示 (高电平亮; 正常态模式由主机 FT_LED_CFG 配置, 默认 0.5s 翻转; 断联 0.1s 快闪; led_init 推挽, 不参与 IO)
//   P1.5 = 红外光源 (恒高, ir_light_init 推挽, 不参与 IO)
//   P1.6 = 加热棒指示 (高电平亮, 跟随 P3.3 原始电平; led_init 推挽, 不参与 IO)
//
// 协议: 与 STC32G 主控固件 (spi_stc32_io_master.c) 对齐的可变长子帧
//   请求 (主->从): [A5, 5A, TYPE, LEN, payload[LEN], CRC8]
//   应答 (从->主): [A5, TYPE, STATUS, payload, CRC8]
//   TYPE: 0x01 IO_SYNC / 0x02 PWM_CFG / 0x03 PWM_DUTY / 0x04 ADC_CFG / 0x05 POLL / 0x06 STATS_CLEAR / 0x07 LED_CFG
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
uint32 sys_clk = 24000000; // 设置PWM、定时器、串口、EEPROM频率参数 (STC8H1K08T @24MHz)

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
// Timer4 不存在 (STC8H2K12U); PWM 用 JSTime 软件定时器 (setInterval_us(pwm_scan, PWM_TICK_US)),
// 与主机 local_pwm_scan 一致. Timer1 空闲 (不再做 PWM 时基).

// ---- 12 IO 引脚映射 (取消 ADC/PWM 分区, 5 真 IO) ----
// PIN_0 = P3.3  加热棒 (出, PWM)
// PIN_1 = P3.4  热敏 NTC (入, ADC CHS12)
// PIN_2 = P3.5  霍尔1 (入, ADC CHS13)
// PIN_3 = P3.6  霍尔2 (入, ADC CHS14)
// PIN_4 = P1.7  风扇 (出, PWM)
// PIN_5..8 = 空 (0xFF)
// PIN_9,10,11 = WS2812 R/G/B (虚拟槽, 无物理脚, 移出 PIN_VALID_MASK; 数据线 P3.7)
#define PINS_PER_CHANNEL 12
#define PIN_VALID_MASK 0x001F // PIN_0..4 有效 (5 真 IO); PIN_9(WS2812 槽)/PIN_10,11(未用) 清除

#define LED_PIN P1_4        /* 工作闪烁指示 (高电平亮), 0.5s 翻转 */
#define LED1_PIN P1_6       /* 加热棒指示 (高电平亮), 跟随 P3.3 电平 */
#define HW_UART_BRT 1000000 // 硬件串口波特率 (UART2/T2)

// 引脚描述: port(3=P3,1=P1), pin 位号, 0xFF=无效
struct PinMap
{
    uint8 port;
    uint8 pin;
};
// code: 放程序ROM而非内部RAM. 该表初始化后只读, 查表用 MOVC 访问无碍,
// 从 data 区腾出 32B (STC8H2K12 仅 256B 内部RAM, data 区紧张).
code struct PinMap pin_map[PINS_PER_CHANNEL] = {
    {3, 3}, /* PIN_0 = P3.3 加热棒 */
    {3, 4}, /* PIN_1 = P3.4 热敏 NTC */
    {3, 5}, /* PIN_2 = P3.5 霍尔1 */
    {3, 6}, /* PIN_3 = P3.6 霍尔2 */
    {1, 7}, /* PIN_4 = P1.7 风扇 */
    {0xFF, 0},
    {0xFF, 0},
    {0xFF, 0},
    {0xFF, 0}, /* PIN_5..8 空 */
    {0xFF, 0},
    {0xFF, 0},
    {0xFF, 0} /* PIN_9 = WS2812 RGB (F0[9]=R/G, F1[9]=B); PIN_10/11 空 (数据线 P3.7) */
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

//========================================================================
// ---------------------- 类javascript定时器  开始-------------------------
//========================================================================
// 由于只能使用定时器0, 并且定时器0是16位的, 最大单次定时为1638.4微秒@40.000MHz
// 因此实际定时时间只有正常时间的1/40, 在定时是相应扩大40倍
#define JSTimeSize 4 // 初始化定时的个数, 数量越多, 运行效率越低, 够用就好
                     // 实际常驻 3 个 setInterval (led_toggle/adc_avg_update/pwm_scan), 留 1 个余量给将来 setTimeout

volatile unsigned long globeTime = 0; // 定时器0溢出次数 (ISR 频繁访问, 留内部 RAM; volatile: T_IRQ0 中断改, micros 读, 防 do-while 竞态缓存漏读 -> micros 回退)
unsigned long system_us = 0;          // 系统微秒计时 (XRAM)
unsigned char tempTH0 = 0;            // 临时存储TH0
unsigned char tempTL0 = 0;            // 临时存储TL0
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
unsigned long JSTime_createTimeId = 0x80000000; // `setTimeout`的id (XRAM)
unsigned long JSTime_createIntervalTimeId = 1;  // `setInterval`的id (XRAM)
// loop循环中不断刷新定时器, JSTime_refresh中的局部变量变成全局变量
unsigned long JSTime_cacheId = 0;     // 缓存id (XRAM)
unsigned long JSTime_currentTime = 0; // (XRAM)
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
// ---- 加热棒超温/断线保护 (安全件: 独立于上位机, 直采热敏 NTC 比对阈值强制关断加热棒) ----
// NTC 100K (Generic 3950) + 4.7k 上拉, NTC 接 GND 拓扑: 温度高=ADC 低, 断线=ADC 趋近 4095.
// 阈值由 Klipper thermistor 三点表 (25C/100k, 150C/1770, 250C/230) pullup=4700 12-bit 算得:
//   300C->ADC 90, 280C->ADC 120 (20C 迟滞恢复); 室温25C->ADC3911, 0C->4034, 断线->4095.
// V2.3.0 对齐 (2026-11-19, klippy(63)(66).log T4 三次 150->300°C 热失控): 阈值 300C/280C ->
// 290C/270C (线性内插: 290C->ADC 105, 270C->ADC 135, 20C 迟滞不变). 原 300C 与
// Klipper 主机 max_temp 量程检查同值 -- 主机路径失效时 (末次 OFF 帧丢失卡恒 ON,
// 实测 192->300 期间主机看门狗 forcing OFF 无效), 本联锁成为唯一防线, 却要烧到 300C
// 才动作. 290C 仍高于常见打印温度, 若日后用 >270C 高温耗材须回调.
#define HEATER_NTC_PIN_IDX 1             /* PIN_1 = P3.4 热敏 NTC */
#define HEATER_NTC_ADC_CHS 12            /* P3.4 -> ADC CHS12 (与 pin_to_adc_chs 一致) */
#define HEATER_OVERTEMP_ADC 105          /* ~290C: ADC 低于此值=超温, 强制关断加热棒 */
#define HEATER_OVERTEMP_RECOVER_ADC 135  /* ~270C: ADC 升回此值以上才恢复 (迟滞防边界震荡) */
#define HEATER_OPENWIRE_ADC 4080         /* 断线: ADC 高于此值(趋近4095)=断线, 强制关断; 室温/0C 远低于 */
#define HEATER_OPENWIRE_RECOVER_ADC 4050 /* ADC 降回此值以下才恢复 (迟滞) */
uint8 heater_overtemp_off;               /* 1=超温保护触发 (NTC ADC < HEATER_OVERTEMP_ADC) */
uint8 heater_openwire_off;               /* 1=热敏断线保护触发 (NTC ADC > HEATER_OPENWIRE_ADC) */
/* 加热棒强制关断: 链路掉线 / 超温 / 热敏断线 任一即关 (pwm_scan/apply_output/watchdog 共用) */
#define HEATER_FORCED_OFF() (heater_safety_off || heater_overtemp_off || heater_openwire_off)
#define RX_TIMEOUT_US 120000 // 5ms 无字节视为帧断裂 (Timer0 tick=41.6667ns, micros 返回 tick 非 us, 5ms=200000tick=5000us*24)
// 发送单字节等 S2TI 的忙等循环上限 (~1ms@24M 1T): 超 S2TI 不置位放弃整帧, 防 send_response 死循环
// 卡死主循环 -> 需断电 (且 heater_watchdog_check 停转致加热棒失控). 单字节@250k=40us, 1ms=30×余量
#define TX_BYTE_WAIT 4000

// ---- 软件 PWM (定时器4, 100us tick) ----
volatile uint16 pwm_counter[PINS_PER_CHANNEL]; // 每引脚独立计数器, ISR 频繁访问, 留内部 RAM
#define PWM_TICK_US 100

// ---- ADC (专用小板: 默认启用, 不需上位机 FT_ADC_CFG; 主循环每圈全通道采样, 1ms 取平均) ----
uint32 adc_avg_timer_id;
#define ADC_AVG_INTERVAL_US 2000        // 2ms 对各 ADC 引脚取平均写入 adc_val
#define THERMAL_CHECK_INTERVAL_US 10000 // 10ms 慢平均判加热超温/断线 (独立于 ADC 1ms 快平均, 抗 PWM 耦合尖峰)
// 每引脚 1ms 窗口累加器 (取平均后清零; uint32 防 ~300+样本*4095 溢出)
uint32 xdata adc_sum[PINS_PER_CHANNEL];
uint16 xdata adc_count[PINS_PER_CHANNEL];
// 加热保护专用 10ms 慢平均累加器 (仅 NTC PIN_1; 独立于 1ms 的 adc_sum). heater_thermal_tick 取平均
// 后交 heater_thermal_check 判超温/断线, 恢复 10ms 窗口抗尖峰能力 (1ms 样本太少不足以稀释 PWM 耦合尖峰).
uint32 xdata adc_sum_thermal;
uint16 xdata adc_count_thermal;
uint16 adc_thermal_val; /* NTC 的 10ms 慢平均 (heater_thermal_check 读此值, 非 1ms 的 adc_val) */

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
}
static void pin_set_pullup(uint8 port, uint8 mask, uint8 on)
{
    (void)on; /* 不开 PxPU 上拉 (总线串联电阻+上拉分压致电平识别问题), 一律清 PxPU.
                 P3.5 (PIN_2 霍尔1) 改走准双向+弱上拉 (pin_set_mode_in), 不再用 PxPU 4K. */
    if (port == 3)
        P3PU &= ~mask;
    else if (port == 1)
        P1PU &= ~mask;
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
}
static uint8 pin_read(uint8 port, uint8 mask) /* 读端口引脚 */
{
    if (port == 3)
        return (P3 & mask) ? 1 : 0;
    if (port == 1)
        return (P1 & mask) ? 1 : 0;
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
            /* ADC 脚切真高阻 (关内部弱上拉防读数偏高); 数字输入脚走准双向.
               例外: P3.5 (PIN_2 霍尔1) 走准双向+弱上拉, 不切高阻. */
            if ((regs[REG_ADC_EN] & (1 << i)) && !(port == 3 && pin_map[i].pin == 5))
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

/* WS2812 报警 (V2.8.0 对齐, 基础版): 加热棒被板载保护强制关断 (超温/热敏断线) 时,
   小板自行闪红灯 (0.5s 亮 / 0.5s 灭), 覆盖主机下发的颜色; 解除后恢复主机颜色 (未启用
   WS2812 模式则熄灭). 不依赖主机, 链路断开时仍能指示加热为何被关断.
   不触发红灯的关断: 链路掉线 (由 P1.4 工作指示灯 0.1s 快闪表示).
   节拍复用 led_toggle (100ms): 此处只翻转相位并置 ws2812_pending, bit-bang 仍由主循环做
   (rx_idx==0 时), 不在定时回调里关中断. */
#define WS2812_ALARM_R 0x50        /* 报警红亮度 (约 31%, 全亮刺眼) */
#define WS2812_ALARM_HALF_TICKS 5  /* 亮 / 灭各 5 个 100ms 节拍 */
/* 触发 WS2812 报警的保护: 与 HEATER_FORCED_OFF() 相比不含链路掉线 */
#define WS2812_ALARM_ACTIVE() (heater_overtemp_off || heater_openwire_off)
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
           例外: P3.5 (PIN_2 霍尔1) 走准双向+弱上拉 (pin_set_mode_in), 不切高阻. */
        for (i = 0; i < PINS_PER_CHANNEL; i++)
        {
            if ((regs[REG_ADC_EN] & (1 << i)) && (PIN_VALID_MASK & (1 << i)))
            {
                uint8 port = pin_map[i].port;
                uint8 pmask = 1 << pin_map[i].pin;
                if (port == 3 && pin_map[i].pin == 5)
                {
                    pin_set_mode_in(port, pmask);
                    pin_write(port, pmask, 1); /* 锁存器置1 激活弱上拉 */
                }
                else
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
// STC8H2K12U 无 Timer4, PWM 不再用 Timer1 硬件中断, 改由 JSTime 软件定时器 (Timer0 时基)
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
// 5 真 IO 的 ADC 通道映射 (STC8H2K12U-QFN20; P1.x->CHS(x), P3.x->CHS(8+x), 由主板已验证点推得):
//   PIN_0 P3.3 加热棒 -> CHS 11 (出, 通常不 ADC)
//   PIN_1 P3.4 热敏  -> CHS 12
//   PIN_2 P3.5 霍尔1 -> CHS 13
//   PIN_3 P3.6 霍尔2 -> CHS 14
//   PIN_4 P1.7 风扇  -> CHS 7  (出, 通常不 ADC)
//   PIN_5..8 (空)/PIN_9,10,11 (WS2812 虚拟): 非 ADC -> 0xFF
uint8 pin_to_adc_chs(uint8 pin)
{
    if (pin == 0)
        return 11; /* P3.3 加热棒 (出, 通常不 ADC) */
    if (pin == 1)
        return 12; /* P3.4 热敏 NTC */
    if (pin == 2)
        return 13; /* P3.5 霍尔1 */
    if (pin == 3)
        return 14; /* P3.6 霍尔2 */
    if (pin == 4)
        return 7; /* P1.7 风扇 (出, 通常不 ADC) */
    return 0xFF;
}

void ADC_Init(void)
{
    ADC_CONTR |= 1 << 7; /* 开 ADC 电源 */
    ADCCFG &= ~0x0F;
    ADCCFG |= 0x02;   /* ADC 时钟 = SYSclk/2/(2+1) */
    ADCCFG |= 1 << 5; /* 右对齐 */
}

// 采样指定 ADC 通道 (CHS 0..15; ch15=内部 1.19V 参考源), 返回 12 位右对齐.
uint16 adc_sample_ch(uint8 chs)
{
    uint16 val;
    ADC_CONTR &= 0xF0;
    ADC_CONTR |= (chs & 0x0F);
    ADC_CONTR |= 0x40; /* 启动转换 */
    while (!(ADC_CONTR & 0x20))
        ;               /* 等完成 */
    ADC_CONTR &= ~0x20; /* 清完成标志 */
    val = ADC_RES;
    val <<= 8;
    val |= ADC_RESL;
    val &= 0x0FFF; /* 12 位 */
    ADC_RES = 0;
    ADC_RESL = 0;
    return val;
}

// 主循环每圈调用: 直接采各使能引脚累加 (1.19V 反推 VCC 校正已屏蔽, 回到直接取值),
// adc_avg_update 每 1ms 取平均写入 adc_val.
void adc_poll_one(void)
{
    uint8 i, chs;
    uint16 val;
    for (i = 0; i < PINS_PER_CHANNEL; i++)
    {
        if (!((regs[REG_ADC_EN] & (1 << i)) && (PIN_VALID_MASK & (1 << i))))
            continue;
        chs = pin_to_adc_chs(i);
        if (chs == 0xFF)
            continue;
        val = adc_sample_ch(chs);
        adc_sum[i] += val;
        adc_count[i]++;
        if (i == HEATER_NTC_PIN_IDX)
        {
            adc_sum_thermal += val;
            adc_count_thermal++;
        }
    }
}

// 每 1ms: 各使能 ADC 引脚取平均写入 adc_val, 清零累加器 (主循环 JSTime 回调).
// 1ms 窗口内该引脚若无采样 (adc_count==0) 则保留旧 adc_val 不动, 仍清零累加器防陈旧累积.
// 注: 加热超温/断线判断不在此处 (1ms 窗口样本太少不足以抗 PWM 耦合尖峰), 改由 heater_thermal_tick
// 用 NTC 的 10ms 慢平均 (adc_thermal_val) 独立判断, 见下.
void adc_avg_update(void)
{
    uint8 i;
    for (i = 0; i < PINS_PER_CHANNEL; i++)
    {
        if ((regs[REG_ADC_EN] & (1 << i)) && (PIN_VALID_MASK & (1 << i)) && adc_count[i] > 0)
            regs[REG_PIN_F0_BASE + i] = (uint16)(adc_sum[i] / adc_count[i]);
        adc_sum[i] = 0;
        adc_count[i] = 0;
    }
}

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
// 收不到主控有效帧超过 HEATER_LINK_TIMEOUT_US -> 置 heater_safety_off 强制关断加热棒.
// 首检 HEATER_FORCED_OFF(): 超温/断线标志成立时也持续拉低 (与断连保护同兜底, 见 heater_thermal_check).
// 主控恢复通信 -> process_request 清零 heater_safety_off, 恢复跟随 (超温/断线各自迟滞自愈).
void heater_watchdog_check(void)
{
    uint32 now;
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

// ---- 加热棒超温/断线保护判断 (heater_thermal_tick 每 10ms 调用, 用 NTC 10ms 慢平均) ----
// 用 adc_thermal_val (NTC 的 10ms 慢平均) 比对阈值迟滞, 置/清标志.
// 不再每轮主循环 adc_sample_ch 直采: 直采会抓到加热棒(P3.3)开关瞬态耦合到相邻 P3.4 的
// 单次 ADC 尖峰 (室温 ADC~3884, 尖峰可瞬时 >4080), 单次采样即锁存 openwire -> 加热棒
// 强制关断 -> 下一轮标志清除, 但数字模式(output_pin)下 apply_output 仅在收到 IO_SYNC 时
// 跑, 主机不重发 -> 加热棒永久关断, 表现"无法控制加热器". 10ms 慢平均免疫单次尖峰.
// 标志经 HEATER_FORCED_OFF() 由 pwm_scan/apply_output/heater_watchdog_check 强制关断.
// 迟滞: 超温 <OVERTEMP 触发 >OVERTEMP_RECOVER 恢复; 断线 >OPENWIRE 触发 <OPENWIRE_RECOVER 恢复.
// 短路 (R=0, ADC=0) 落入超温分支一并保护; 启动时室温 ADC~3884, 两标志均不触发.
// 依赖 adc_en bit1=1 (专用小板默认 0x000E 持续采样热敏; adc_val[1] 每 1ms 刷新供主机读, 加热保护用其 10ms 慢平均).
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

// 每 10ms (JSTime): 用 NTC 的 10ms 慢平均刷新 adc_thermal_val, 再调 heater_thermal_check 判超温/断线.
// 独立于 ADC 1ms 快平均 (adc_val): 加热棒 PWM 开关瞬态耦合 P3.4 的单次尖峰在 10ms 窗口被稀释,
// 1ms 窗口样本太少不足以抗尖峰 -> 加热保护单独走 10ms 累加器. 10ms 内无采样则保留旧 adc_thermal_val.
void heater_thermal_tick(void)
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
uint32 ledTimerId = 0;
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
    ledTimerId = setInterval(led_toggle, 100);
}

// P1.5 接红外光源 (IR LED 恒亮), 为红外传感器提供光源: 推挽输出恒高.
// 推挽强驱动: 准双向内部弱上拉 (~百uA) 驱不动 LED; 锁存器先置 1 (System_Init
// 已 P1=0xFF, 本就为 1) 再切推挽, 切换瞬间无低毛刺, 上电即输出高.
// 不在 IO 引脚映射表 (PIN_VALID_MASK) 内, 不与 IO/PWM/ADC 冲突.
void ir_light_init(void)
{
    uint8 m = 1 << 5; /* P1.5 */
    P1 |= m;          /* 锁存器=1, 先于切推挽 (避免瞬间输出旧值) */
    P1M1 &= ~m;
    P1M0 |= m;        /* P1.5 推挽 (M1=0,M0=1) */
}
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
    /* 寄存器影子默认值: 整表清 0, 再设 DIR=全输入 (与主机 channels_init 一致) */
    for (i = 0; i < REG_TABLE_SIZE; i++)
        regs[i] = 0x0000;
    regs[REG_DIR] = 0xFFFF;
    regs[REG_ADC_EN] = 0x000E; /* 专用小板: ADC 默认启用 PIN_1(热敏)/PIN_2(霍尔1)/PIN_3(霍尔2), 不需上位机 FT_ADC_CFG */
    for (i = 0; i < PINS_PER_CHANNEL; i++)
    {
        pwm_counter[i] = 0;
        adc_sum[i] = 0;
        adc_count[i] = 0;
    }
    adc_sum_thermal = 0;
    adc_count_thermal = 0;
    adc_thermal_val = 0;
    rx_idx = 0;
    rx_ready = 0;
    rx_len = REQ_MAX;
    last_status = 0;
    tx_err_count = 0;
    globeTime = 0;
    rx_last_byte_us = 0;
    adc_avg_timer_id = 0;
    heater_safety_off = 0;
    heater_overtemp_off = 0;
    heater_openwire_off = 0;
    last_rx_ok_us = 0;
    led_mode = LED_MODE_BLINK; /* 工作指示灯默认 0.5s 翻转 (主机可经 FT_LED_CFG 改) */
    led_div = 0;
    ws2812_alarm = 0;
    ws2812_alarm_lit = 0;
    ws2812_alarm_div = 0;
}

void main(void)
{
    P_SW2 |= 0x80; // 使能访问 XFR，没有冲突不用关闭
    AUXR &= ~0x02; // 允许访问内部扩展 RAM
    System_Init();
    UART2_Init();  /* UART2 (P1.0/P1.1) 单线半双工通信, T2 波特率 */
    JSTime_init(); /* 定时器0 时基 + JSTime 槽清零 */
    ADC_Init();
    apply_direction();
    apply_pullup();
    EA = 1; /* 开总中断 */
    /* 工作指示灯: P1.4 每 0.5s 翻转 (JSTime 驱动); P1.6 加热指示由主循环跟随加热棒 */
    led_init();
    ir_light_init(); /* P1.5 红外光源恒亮 (推挽高, 为红外传感器提供光源) */
    ws2812_init(); /* WS2812 (P3.7) 数据线推挽初始化 */
    /* ADC: 专用小板默认启用, 主循环每圈采全部使能脚 (最大化密度), 1ms 取平均写入 adc_val */
    adc_avg_timer_id = setInterval_us(adc_avg_update, ADC_AVG_INTERVAL_US);
    /* 加热保护: 10ms 慢平均判超温/断线 (独立于 ADC 1ms 快平均, 抗 PWM 耦合尖峰) */
    setInterval_us(heater_thermal_tick, THERMAL_CHECK_INTERVAL_US);
    /* 软件 PWM: JSTime 软定时器驱动 (PWM_TICK_US 节拍), 与主机 local_pwm_scan 一致; Timer1 空闲 */
    setInterval_us(pwm_scan, PWM_TICK_US);
    last_rx_ok_us = micros(); /* 加热棒断连看门狗 grace 起点 (Timer0 已起跑) */
    WDT_CONTR = 0x35 | 0x80;  /* 使能看门狗 (bit7 EN 写一次硬件锁存; 代码使能不依赖 ISP 配置字).
                                 主循环挂死 (如 send_response 的 S2TI 死等) 时复位自恢复, 免断电;
                                 亦保加热棒安全: 挂死会令 heater_watchdog_check 停转 -> 复位关断加热.
                                 PS 与喂狗 0x35 一致 (作者选定, 时限已验, 主循环 <1ms 远小于). */
    while (1)
    {
        adc_poll_one();   /* ADC: 每圈把所有使能脚各采一次 (主循环驱动, 最大化采样密度) */
        JSTime_refresh(); /* 刷新软件定时器, 执行到期回调 (1ms ADC 平均 / 10ms 热保护 / PWM / LED) */
        if (rx_ready)
            process_request();   /* 处理收齐的请求帧 */
        rx_timeout_check();      /* 帧间隔超时重置接收状态机 */
        heater_watchdog_check(); /* 加热棒断连保护: 链路掉线强制关断 (含超温/断线标志; 超温/断线由 heater_thermal_tick 每 10ms 判) */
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
