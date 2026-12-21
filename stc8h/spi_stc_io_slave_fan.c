/**
 * @file    spi_stc_io_slave_fan.c
 * @brief   Klipper SPI IO 扩展 - STC8H 8 路风扇小板固件 (IO 扩展从机, 单线 UART2)
 *
 * 系统拓扑中的角色 (配套主控固件 src/stc32g/spi_stc32_io_master.c,
 * 上位机模块 klippy/extras/spi_stc_io.py, 用法见 spi_stc_io.md):
 *
 *   Klipper MCU ──SPI──▶ STC32G8K64 主控 (纯转发) ──单线 UART2 1Mbps──▶ 本板 (12 IO 从机)
 *
 * 本固件职责: 自主执行 IO / 上拉 / 软件 PWM, 不依赖主控实时驱动; 定位为纯风扇
 *   输出板 (从喷头板 spi_stc_io_slave_head.c 裁剪而来): 8 路 PWM 风扇输出,
 *   无 ADC / 无 WS2812 / 无加热保护逻辑, LED 仅工作闪烁指示.
 *
 * 硬件/编译: STC8H1K08T/STC8H1K17T @ 24MHz (STC-ISP 烧录 IRC=24MHz), Keil C51;
 *   依赖 lib/delay.h.
 *
 * @version V1.2.0  2026-12-17  工作指示灯 (P1.3) 模式可由主机配置: 新帧 FT_LED_CFG (0x07),
 *                              BLINK (默认, 同原 0.5s 翻转) / ON 常亮 / SLOW 慢闪 / OFF 常灭.
 *                              配套主控固件 V1.9.0 (reg 0x2A), 主机 spi_stc_io.py V1.10.5
 *                              (命令 STC_IO_LED_MODE).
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
// 定时器0: 软件定时 (50us tick, JSTime 时基; PWM/LED 软定时器均基于此)
// 定时器1: 空闲 (PWM 用 JSTime 软件定时器, 与主机 local_pwm_scan 一致)
// 定时器2: UART2 波特率发生器
// 无 ADC 引脚, 无 WS2812 (纯风扇输出板; 从喷头板 spi_stc_io_slave_head.c 裁剪而来)
//
// 可用引脚 (12 IO 设计, 8 真 IO, 全部风扇输出):
//   PIN_0 = P1.6  风扇0 (出, PWM)
//   PIN_1 = P1.5  风扇1 (出, PWM)
//   PIN_2 = P1.4  风扇2 (出, PWM)
//   PIN_3 = P3.7  风扇3 (出, PWM)
//   PIN_4 = P3.6  风扇4 (出, PWM)
//   PIN_5 = P3.5  风扇5 (出, PWM)
//   PIN_6 = P3.4  风扇6 (出, PWM)
//   PIN_7 = P3.3  风扇7 (出, PWM)
//   PIN_8..11 = 空 (0xFF)
//   P3.0 P3.1 = UART1 下载/调试, 不参与 IO
//   P1.0 P1.1 = UART2 通信, 不参与 IO
//   P1.3 = 工作闪烁指示 (高电平亮; 模式由主机 FT_LED_CFG 配置, 默认 0.5s 翻转; led_init 推挽, 不参与 IO)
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
uint32 sys_clk = 24000000; // 设置PWM、定时器、串口、EEPROM频率参数 (STC8H1K08T @24MHz)

#include "lib/delay.h"
// 基本类型 uint8/uint16/uint32 由 STC8HX.h (STC 官方 Keil 头) 提供, 与 STC32G.H 一致.
// ---- 中断号 (STC8HX.h 可能只定义了 0-4, 其余按 STC8H 数据手册; 用 ifndef 避免重复) ----
#ifndef UART2_VECTOR
#define UART2_VECTOR 8
#endif
// Timer4 不存在 (STC8H2K12U); PWM 用 JSTime 软件定时器 (setInterval_us(pwm_scan, PWM_TICK_US)),
// 与主机 local_pwm_scan 一致. Timer1 空闲 (不再做 PWM 时基).

// ---- 12 IO 引脚映射 (8 真 IO, 全部风扇输出; 无 ADC/WS2812) ----
// PIN_0..7 = 风扇0..7 (出, PWM), PIN_8..11 = 空
#define PINS_PER_CHANNEL 12
#define PIN_VALID_MASK 0x00FF // PIN_0..7 有效 (8 真 IO); 其余清除 (主机 WS2812 bit9 预置落空, 无害)

#define LED_PIN P1_3        /* 工作闪烁指示 (高电平亮), 0.5s 翻转 */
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
    {1, 6}, /* PIN_0 = P1.6 风扇0 */
    {1, 5}, /* PIN_1 = P1.5 风扇1 */
    {1, 4}, /* PIN_2 = P1.4 风扇2 */
    {3, 7}, /* PIN_3 = P3.7 风扇3 */
    {3, 6}, /* PIN_4 = P3.6 风扇4 */
    {3, 5}, /* PIN_5 = P3.5 风扇5 */
    {3, 4}, /* PIN_6 = P3.4 风扇6 */
    {3, 3}, /* PIN_7 = P3.3 风扇7 */
    {0xFF, 0},
    {0xFF, 0},
    {0xFF, 0},
    {0xFF, 0} /* PIN_8..11 空 */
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
// 工作指示灯 (P1.3) 模式 (主机 FT_LED_CFG 下发; 模式号与喷头板固件一致). 表见工作指示灯段.
#define LED_MODE_BLINK 0 /* 0.5s 亮 / 0.5s 灭 (默认) */
#define LED_MODE_ON 1    /* 常亮 */
#define LED_MODE_SLOW 2  /* 1s 亮 / 1s 灭 */
#define LED_MODE_OFF 3   /* 常灭 */
#define LED_MODE_COUNT 4
uint8 led_mode = LED_MODE_BLINK; /* 断电复位回默认 */
uint8 led_div = 0;               /* 周期内计数 (100ms 节拍) */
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
                     // 实际常驻 2 个 setInterval (led_toggle/pwm_scan), 留 2 个余量给将来 setTimeout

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

// 风扇板无安全件 (无加热棒/热敏): 不做断连/超温/断线强制关断, 风扇电平完全跟随主机
// (主机侧 fan watchdog + STC32G master spi_watchdog 2s 清 DATA 已兜底).
#define RX_TIMEOUT_US 120000 // 帧间隔超时视为断裂 (24MHz micros 实时 us)
// 发送单字节等 S2TI 的忙等循环上限 (~1ms@24M 1T): 超 S2TI 不置位放弃整帧, 防 send_response 死循环
// 卡死主循环 -> 需断电. 单字节@1M=10us, 1ms=100×余量
#define TX_BYTE_WAIT 4000

// ---- 软件 PWM (JSTime 软定时器, 100us tick) ----
volatile uint16 pwm_counter[PINS_PER_CHANNEL]; // 每引脚独立计数器, ISR 频繁访问, 留内部 RAM
#define PWM_TICK_US 100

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
            /* ADC_EN 脚切真高阻 (关内部弱上拉防读数偏高); 数字输入脚走准双向.
               风扇板无 ADC 引脚, 主机不置 ADC_EN, 此分支实际不达. */
            if (regs[REG_ADC_EN] & (1 << i))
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
        regs[REG_PWM_EN] &= 0x0FFF; /* bits 0-11 (主机 WS2812 bit9 预置落空: PIN_9 不在 PIN_VALID_MASK, 无害) */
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
        /* payload: 12 duty (pin 0-11), 固定 24B, 无 mask */
        for (i = 0; i < PINS_PER_CHANNEL; i++)
        {
            val = (rx_buf[p] << 8) | rx_buf[p + 1];
            p += 2;
            regs[REG_PIN_F1_BASE + i] = val;
        }
    }
    else if (type == FT_ADC_CFG && len >= 2)
    {
        /* payload: ADC_EN(2, bits 0-11) (取消分区, 12 脚统一).
           风扇板无 ADC 引脚: 仅存影子 (主机 connect 会推 ADC_EN=0, POLL 应答长度按此算),
           不做引脚模式切换 (ADC_EN 恒 0). */
        regs[REG_ADC_EN] = ((uint16)rx_buf[p] << 8) | rx_buf[p + 1];
        regs[REG_ADC_EN] &= 0x0FFF;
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
        /* payload: LED_MODE(2, 低字节有效): 工作指示灯模式, 越界值回落默认闪烁 */
        led_mode = (rx_buf[p + 1] < LED_MODE_COUNT) ? rx_buf[p + 1] : LED_MODE_BLINK;
        led_div = 0; /* 模式变更, 相位从头开始 */
    }
    /* FT_POLL: 无 payload, 仅回 INPUT+ADC_VAL (ADC_EN=0 -> 应答 8+2 字节固定长度) */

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
// 注: 软节拍有 ~JSTime 粒度抖动 (非硬件 ISR 精确), 适用于风扇等低频 PWM.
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

//========================================================================
// ---------------------- 工作指示灯 (P1.3 闪烁) --------------------------
//========================================================================
// P1.3 接工作指示, 默认 0.5s 亮 / 0.5s 灭 (1Hz), 表示程序正常运行. 正常态模式由主机配置
// (FT_LED_CFG, 断电复位回默认 BLINK): BLINK / ON 常亮 / SLOW 慢闪 / OFF 常灭.
// 实现以 100ms 固定节拍 + 模式表 {周期, 点亮时长} (单位: 节拍数).
// 推挽输出, 不在 IO 引脚映射表 (PIN_VALID_MASK) 内, 不与 IO/PWM 冲突.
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
uint32 ledTimerId = 0;
void led_toggle(void)
{
    led_div++;
    if (led_div >= led_pattern[led_mode].period)
        led_div = 0;
    LED_PIN = (led_div < led_pattern[led_mode].on); /* P1.3 */
}
// 初始化 LED: P1.3 推挽输出, 起始灭, 注册 100ms 节拍回调 (模式表决定亮灭).
void led_init(void)
{
    uint8 m = 1 << 3; /* P1.3 闪烁 */
    P1M1 &= ~m;
    P1M0 |= m;   /* P1.3 推挽 (M1=0,M0=1) */
    LED_PIN = 0; /* 起始灭 */
    ledTimerId = setInterval(led_toggle, 100);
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
    regs[REG_ADC_EN] = 0x0000; /* 风扇板无 ADC 引脚, 恒 0 (POLL 应答固定 8+2 字节) */
    for (i = 0; i < PINS_PER_CHANNEL; i++)
    {
        pwm_counter[i] = 0;
    }
    rx_idx = 0;
    rx_ready = 0;
    rx_len = REQ_MAX;
    last_status = 0;
    tx_err_count = 0;
    globeTime = 0;
    rx_last_byte_us = 0;
}

void main(void)
{
    P_SW2 |= 0x80; // 使能访问 XFR，没有冲突不用关闭
    AUXR &= ~0x02; // 允许访问内部扩展 RAM
    System_Init();
    UART2_Init();  /* UART2 (P1.0/P1.1) 单线半双工通信, T2 波特率 */
    JSTime_init(); /* 定时器0 时基 + JSTime 槽清零 */
    apply_direction();
    apply_pullup();
    EA = 1; /* 开总中断 */
    /* 工作指示灯: P1.3 默认 0.5s 亮灭, 模式可由主机配置 (JSTime 100ms 节拍驱动) */
    led_init();
    /* 软件 PWM: JSTime 软定时器驱动 (PWM_TICK_US 节拍), 与主机 local_pwm_scan 一致; Timer1 空闲 */
    setInterval_us(pwm_scan, PWM_TICK_US);
    WDT_CONTR = 0x35 | 0x80; /* 使能看门狗 (bit7 EN 写一次硬件锁存; 代码使能不依赖 ISP 配置字).
                                主循环挂死 (如 send_response 的 S2TI 死等) 时复位自恢复, 免断电.
                                PS 与喂狗 0x35 一致 (作者选定, 时限已验, 主循环 <1ms 远小于). */
    while (1)
    {
        JSTime_refresh(); /* 刷新软件定时器, 执行到期回调 (PWM / LED) */
        if (rx_ready)
            process_request(); /* 处理收齐的请求帧 */
        rx_timeout_check();    /* 帧间隔超时重置接收状态机 */
        WDT_CONTR = 0x35;      /* 喂狗 (如启用) */
    }
}
