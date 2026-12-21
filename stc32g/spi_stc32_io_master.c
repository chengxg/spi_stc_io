
/**
 * @file    spi_stc32_io_master.c
 * @brief   Klipper SPI IO 扩展 - STC32G8K64 主控固件 (SPI 从机 + 10 路单线串口转发器)
 *
 * 系统拓扑 (配套 Klipper 上位机模块 klippy/extras/spi_stc_io.py, 用法见 spi_stc_io.md):
 *
 *   Klipper MCU ──SPI 从机──▶ STC32G8K64 (本固件, 纯数据转发器)
 *                              ├─ P0 本地节点: 4 路风扇 (P4.0/P3.2/P3.3/P3.4 软件 PWM)
 *                              │              + 8 路缓冲器 (P2.0-P2.4 输出 / P2.5-P2.7 输入, 不经 UART)
 *                              ├─ P1/P2/P6/P10 ── UART1 引脚分时复用 ─▶ STC8H 小板 ×4
 *                              ├─ P5/P7         ── UART2 ──────────────▶ STC8H 小板 ×2
 *                              ├─ P3/P9         ── UART3 ──────────────▶ STC8H 小板 ×2
 *                              └─ P4/P8         ── UART4 ──────────────▶ STC8H 小板 ×2
 *
 * 本固件职责:
 *   - SPI 从机 (Mode 3, MSB first, SS=P1.2): 2 字节寄存器地址 [CH, REG_TYPE],
 *     16/32-bit 读写 + 双 16-bit 读 (byte2=REG2, V1.2); ISR 线性逐帧重入,
 *     支持主机把多帧拼进一次 CS 脉冲批量访问.
 *   - 影子寄存器表 channels[ch].regs[]: 主机只写影子, 本固件按 dirty 标志懒转发
 *     (小板确认收妥才清 dirty, 失败自动重发), 周期 FT_POLL 拉回 INPUT/ADC/错误计数.
 *   - 4 个硬件 UART + 引脚分时复用 = 10 路单线半双工 1Mbps, 各 UART 独立状态机
 *     并行轮询, 单事务约 2ms.
 *   - 可靠性与安全: 小板失联探测/恢复 + 强制全量重同步; spi_watchdog (2s 无 SPI
 *     事务即清 DATA, 关断加热输出); 每通道收发丢包计数 (reg 0x25/0x26, 32-bit 读);
 *     重启握手标志 (每帧 STATUS bit1 捎带, 主机零额外读检测).
 *   - 多热端工具切换支持 (reg 0x27 通道挂起掩码): 热端换接窗口静默公共/空槽通道
 *     (防双 TX 电气冲突与幽灵应答), 幽灵应答过滤 (应答 TYPE != 请求 TYPE 即丢弃),
 *     挂起恢复探活 + 全量重同步; 逻辑通道路由表 (reg 0x29): 小板随热端换线时主机
 *     仍按逻辑通道读写, 换线/挂起/失联期间影子保留末次值.
 *
 * 硬件/编译: STC32G8K64, IRC 40MHz (PLL_NO), Keil C251;
 *   依赖 lib/ (rcclock / UART / ADC / delay / eeprom).
 * 配套从机固件: src/stc8h/spi_stc_io_slave_head.c (喷头板),
 *               src/stc8h/spi_stc_io_slave_fan.c (8 路风扇板).
 *
 * @version V1.9.0  2026-12-17  小板指示灯模式配置: 新诊断寄存器 REG_DIAG_LED_MODE (0x2A,
 *                              每通道, 16-bit 读写) + 新帧 FT_LED_CFG (0x07, 2B payload, 应答 4B).
 *                              主机写 0x2A -> 存 ch_led_mode[] + 置 DIRTY_LED_CFG, 懒转发, ACK 才
 *                              清脏; 失联恢复全量重同步带本位 (小板断电复位后自动重发). 不置
 *                              enabled (同 0x28/0x29 诊断写). 旧小板对未知 type 回 4B: 不死锁,
 *                              仅模式不变. 主机命令 STC_IO_LED_MODE (spi_stc_io.py V1.10.5).
 *@version V1.8.1  2026-12-16  修复 V1.8.0 pick_next_enabled 的 UART 号错位一位:
 *                              hw_uarts[] 下标 uart_idx 为 0..3 (0=UART1), 而 channel_mux[]
 *                              .uart_id 为 1..4, V1.8.0 直接比较二者: 0 号状态机永远选不出
 *                              通道, 1..3 号状态机选中 UART1 的通道、用 UART1 硬件发送却等
 *                              待各自串口的完成事件 -> 事务无法完成, 实际没有任何通道被轮询.
 *                              现象 (2026-12-16 实机): 所有通道 STATUS 恒不报失联 (上电
 *                              link_lost=0 的假"链接"), 主机 WAIT_LINK EXPECT=LOST 逐个超时 /
 *                              开机检测误报"所有热端都在停靠坞" / 看门狗报"公共线上有小板
 *                              但所有停靠位都被占用", 且收不到任何小板数据.
 *                              改为 uart_id == uart_idx+1 (仅此一处比较, 其余调用均直接传
 *                              channel_mux[].uart_id, 不受影响).
 *                              同轮一并修复 pick_next_enabled 轮转漏掉 hint 自身: 循环
 *                              k=1..NUM_CHANNELS-1 只考察 hint 之外的通道, 本串口仅有
 *                              一个可轮询通道时发完一帧 (发包=1) 后再也选不中 -> 该串口
 *                              停摆, 通道既收不到数据也攒不满 LINK_LOST_THRES 次超时而
 *                              永远不报失联 (空坞被当成"在位"). 改为 k<=NUM_CHANNELS,
 *                              最后一轮绕回 hint 自身.
 * @version V1.8.0  2026-12-16  逻辑通道路由表 (reg 0x29) + 换接期间影子保留末次值:
 *                              多热端换接的"逻辑通道走哪根线"由本固件承担 (原为主机把 SPI
 *                              CH 字节改写成公共通道号): 主机始终按逻辑通道 (热端的停靠通道)
 *                              读写, 写 reg 0x29 指定该逻辑通道当前使用的物理线 (在工具头上
 *                              = 公共线, 在停靠坞 = 自己的线). 每个寄存器块只属于一块小板,
 *                              公共线不再被多个逻辑通道先后共用. 由此:
 *                              ① 挂起/失联/换线不再清 REG_INPUT 与 F0 影子 (原 V1.7.1 兜底
 *                                 针对的"跨占用者陈值"按构造不再发生), STATUS 仍如实报失联,
 *                                 主机在失联期间读到的是末次值而非全 0 / raw=0;
 *                              ② 换线按"保守失联 + ADC_CFG 短帧探活 + 成功后全量重同步"处理,
 *                                 小板掉电复位与否都能恢复;
 *                              ③ 一根线同一时刻只由一个逻辑通道收发 (line_owner): 被路由接管
 *                                 的线, 其自身逻辑通道不再轮询. 挂起掩码 (reg 0x27) 仍按
 *                                 物理线号: 挂起某根线即静默当时使用该线的逻辑通道.
 *                              需配套主机 spi_stc_io.py V1.10.0 (不再改写 CH 字节).
 * @version V1.7.1  2026-11-26  ch_suspend_task 挂起作废 ADC 数据槽 (F0, 仅非 PWM 脚):
 *                              实机 klippy(70).log (2026-11-25) 公共线恒显 148.9°C 数小时 --
 *                              主机侧后写覆盖把本固件 ADC_EN 影子清零, 复位小板默认 0x012E
 *                              的 adc_en 又被 ADC_CFG(0) 抹掉, FT_POLL 两侧同为空载 8 字节
 *                              长度恰好匹配 -> 链路"健康"零失联零丢包, F0 影子冻结上一
 *                              占用者末值且永远等不到新数据覆盖, 主机全部护栏绕过 (根因
 *                              与配套主机修复见 spi_stc_io.py V1.7.1). 固件侧兜底: 挂起即
 *                              清非 PWM 脚 F0 (同 REG_INPUT 清零思路), 主机读 raw=0 走
 *                              'zero' 异常路径报警可见, 不再静默显示陈值.
 * @version V1.4.2  2026-11-19  REG_DATA 同值写不再吞: apply_write 原仅当影子值变化才置
 *                              DIRTY_DATA (省流优化, 注释明言给"Klipper 重复 SET_PIN 同值
 *                              不重发"让路), 但主机写无回执 (spi_send 单向下发) 且主机侧一切
 *                              自愈机制 (spi_stc_io.py V1.6.6 state_repush 幂等重推 / V1.6.8
 *                              看门狗 OFF 心跳) 全是同值帧 -- 末次 OFF 帧丢失后影子已 0,
 *                              同值重推被本抑制吞掉 = 小板永久恒 ON: T4 三次 150->300°C 热失控
 *                              (2026-11-16/17/18, klippy(63)(66).log; 11-18 全程链路活着,
 *                              看门狗 forcing OFF 触发后温度仍 192->300 为决定性证据).
 *                              现同值 DATA 写也置脏: 懒转发 + ACK 重试 + 失联全量重同步
 *                              语义保证送达, 任意丢帧 <=2s (主机重推周期) 收敛. 与主机侧
 *                              V1.6.9 载波位翻转 (翻转输入脚 DATA 位使帧值恒不同, 绕过
 *                              本抑制) 互为双保险, 新旧主机固件搭配均有效.
 * @version V1.4.1  2026-09-15  运行期清链路统计: 新诊断写寄存器 REG_DIAG_STATS_CLEAR (0x28,
 *                              每通道), 写即清 ch_tx_total/ch_tx_loss/ch_rx_loss (bit31 断链
 *                              镜像按当前 link_lost 重置) + 置 DIRTY_STATS_CLEAR 复用重启清
 *                              逻辑发 FT_STATS_CLEAR 清小板 tx_err_count. 主机 STC_IO_STATS
 *                              CLEAR=1 调用 (长压测分段测丢包率; 16位计数器饱和后须清零再用).
 *                              附带收紧 apply_write: enabled 仅对表内 reg 置位 (表外/未定义
 *                              reg 的写不再把通道挂上轮询), 写路径守卫改 spi_isr_c!=NULL
 *                              (防非法 CH 时陈旧 spi_xact_ch 经 NULL 指针误写)
 * @version V1.4.0  2026-09-10  重启清链路统计: 新帧 FT_STATS_CLEAR, 重启后对每通道先发
 *                              (最高优先级, ACK 重发保障) 令小板清 tx_err_count -- 小板不随
 *                              主控重启, 旧累计值会经首轮 FT_POLL 回填 ch_tx_loss 污染新会话
 *                              丢包率; 旧小板未知 type 亦回 4B 应答 (不死锁), 仅沿用旧计数
 * @version V1.3.0  2026-09-09  16 IO/通道: DIR/DATA/PULLUP/INPUT 位图扩至 bit12-15 (纯 IO, 无
 *                              F0/F1 槽位, PWM/ADC 仍限前 12 脚); WS2812 槽位解绑 pin9 (由小板解释)
 * @version V1.2.0  2026-09-09  双 16-bit 读事务 (byte2=REG2): 读 ADC 捎带 REG_INPUT 一次回两值
 * @version V1.1.0  2026-09-07  多热端工具切换: 通道挂起掩码 (reg 0x27) + 幽灵应答过滤
 * @version V1.0.0  2026-08-16  实现 SPI 转 10 路串口总线的非实时 IO 扩展
 *
 * Copyright (C) 2026  b站-仁泉之子
 * 本文件可在 GNU GPLv3 许可证条款下分发。
 * This file may be distributed under the terms of the GNU GPLv3 license.
 */
#define IRC_40M
#define PLL_NO
#define boolean unsigned char
#define true 1
#define false 0
#define HIGH 1
#define LOW 0
typedef long int32_t; // 32 bits

// P_SW1 S1_S[1:0] CAN_S[1:0] SPI_S[1:0] LIN_S[1:0]
// P_SW2 EAXFR - I2C_S[1:0] CMPOS S4_S S3_S S2_S
#include <STC32G.h>
#define ID_ADDR (&CHIPID0)
sbit S2_S = P_SW2 ^ 0; // 串口2 引脚切换
sbit S3_S = P_SW2 ^ 1; // 串口3 引脚切换
sbit S4_S = P_SW2 ^ 2; // 串口4 引脚切换

sbit ES2 = IE2 ^ 0;      // 串口2 中断使能
sbit ESPI = IE2 ^ 1;     // SPI 中断使能
sbit ESPIF = SPSTAT ^ 7; // SPI 中断标志 (SPSTAT@0xCD 非位寻址, sbit 编译为 byte&0x80, 供 ISR 内轮询重装)
#define SS_PIN P1_2      // P1.2 = SS: 轮询 CS 脉冲结束 (STC32G.h 已声明 sbit P1_2=P1^2, 位寻址可直读)
sbit ET2 = IE2 ^ 2;      // 定时器2 中断使能
sbit ES3 = IE2 ^ 3;      // 串口3 中断使能
sbit ES4 = IE2 ^ 4;      // 串口4 中断使能
sbit ET3 = IE2 ^ 5;      // 定时器3 中断使能
sbit ET4 = IE2 ^ 6;      // 定时器4 中断使能

// 下拉电阻寄存器地址 (仅 STC32G8K64 系列有 PxPD; STC32G12K128 系列无下拉电阻, 这些地址无效. 本固件=8K64)
#define P0PD (*(unsigned char volatile far *)0x7efe40)
#define P1PD (*(unsigned char volatile far *)0x7efe41)
#define P2PD (*(unsigned char volatile far *)0x7efe42)
#define P3PD (*(unsigned char volatile far *)0x7efe43)
#define P4PD (*(unsigned char volatile far *)0x7efe44)
#define P5PD (*(unsigned char volatile far *)0x7efe45)
#define P6PD (*(unsigned char volatile far *)0x7efe46)
#define P7PD (*(unsigned char volatile far *)0x7efe47)

uint32 sys_clk = 40000000; // 40M主频 设置PWM、定时器、串口、EEPROM频率参数
#include <stdio.h>
#include "lib/rcclock.h"
#include "lib/UART.h"
#include "lib/ADC.h"
#include "lib/delay.h"
#include "lib/eeprom.h"

//========================================================================
// ---------------------- 类javascript定时器  开始-------------------------
//========================================================================
#define JSTimeSize 8 // 初始化定时的个数, 数量越多, 运行效率越低, 够用就好
// 实际占用: 永久2(local_pwm_scan + LED) + 命令一次性最多2(rebootChip 10s / sendDeviceParams 1s) = 4, 留4余量

volatile unsigned long globeTime = 0; // 定时器0溢出次数 (volatile: T_IRQ0 中断改, micros 读, 防 do-while 竞态缓存漏读 -> micros 回退 -> spi_xact_timeout_check 误判复位 phase 打断 SPI)
unsigned long system_us = 0;          // 系统微秒计时
unsigned long tempGlobeTime = 0;      // 临时存储globeTime
unsigned char tempTH0 = 0;            // 临时存储TH0
unsigned char tempTL0 = 0;            // 临时存储TL0
struct JSTimeStruct
{
  unsigned long id;         // 定时器id,用来取消定时器, id>0x80000000是setTimeout的id, id<0x80000000是setInterval的id
  unsigned long startTime;  // 开始执行的时间, 单位us
  unsigned long periodTime; // 延时的时间 或者 间隔执行的时间, 单位us
  void (*callback)();       // 回调函数
};
struct JSTimeStruct JSTime_arr[JSTimeSize];
// 获取系统微秒计时
unsigned long micros()
{
  // 系统微秒计时, 保持严格单调递增, 禁止出现时间倒退, 32位溢出时间为71分钟
  // globeTime*65536+(TH0-0)*256+(TL0-0)
  do
  {
    // 如果在读取过程中发生溢出，重新读取
    tempTH0 = TH0;
    tempTL0 = TL0;
    tempGlobeTime = globeTime;
  } while (tempTH0 != TH0 || tempTL0 != TL0 || tempGlobeTime != globeTime);

  // 计算当前时间
  system_us = (tempGlobeTime << 16) + (tempTH0 << 8 | tempTL0);
  return system_us;
}
// 定时器0中断
void T_IRQ0(void) interrupt 1 using 1
{
  globeTime++; // 定时器0溢出次数
}
// 定时器0初始化
void Timer0_Init(void) // 65536微秒@40.000MHz
{
  TM0PS = 0x27; // 设置定时器时钟预分频
  AUXR |= 0x80; // 定时器时钟1T模式
  TMOD &= 0xF0; // 设置定时器模式
  TL0 = 0x00;   // 设置定时初始值
  TH0 = 0x00;   // 设置定时初始值
  TF0 = 0;      // 清除TF0标志
  TR0 = 1;      // 定时器0开始计时
  ET0 = 1;      // 打开定时器0中断
  // T0 = level 1 (只置 IP, 不置 IPH): 让 SPI(level 3) 可抢占 T0, 去掉同优先级阻塞.
  // 原先 IPH|=0x02 把 T0 也设成 level 3, 与 SPI 同级 -> SPI 反被 T0 的 globeTime++
  // (~15 周期) 阻塞, 字节间隙裕量被吃掉. T0 只是 65ms 溢出计数, 延迟几 us 无碍
  // (micros() 直读 TH0/TL0 硬件计数器, do-while 已防溢出竞态).
  IP |= 0x02;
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
unsigned long JSTime_createTimeId = 0x80000000; // `setTimeout`的id
unsigned long JSTime_createIntervalTimeId = 1;  // `setInterval`的id
// loop循环中不断刷新定时器, JSTime_refresh中的局部变量变成全局变量
unsigned long JSTime_cacheId = 0; // 缓存id
unsigned long JSTime_currentTime = 0;
unsigned char JSTime_i = 0;
unsigned char JSTime_isFree = 0;
void JSTime_refresh()
{
  JSTime_currentTime = micros();
  for (JSTime_i = 0; JSTime_i < JSTimeSize; JSTime_i++)
  {
    if (JSTime_arr[JSTime_i].id != 0)
    {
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

// 通用参数
#define LED_PIN P5_4            /* 运行指示 LED: led_init() 推挽输出, setLed1State(1) 每 0.5s 翻转 (1Hz 闪烁) */
uint8 version = 0x05;           // 程序版本号 2:运算放大器升级版 3:CS1237版 4:LDC1612电感涡流版
uint32 loopCount = 0;           // 程序循环次数
uint32 lastLoopTime = 0;        // 上次循环时间
uint32 maxLoopTime = 0;         // 单次最大循环间隔时间
uint32 debugInt1 = 0;           // 测试数据1
uint32 refreshCount = 0;        // 记录刷新次数
uint8 cmdData[32] = {0};        // 发送命令缓存数组
uint32 EEPROMSaveTimeoutId = 0; // EEPROM延时保存配置的定时器id
uint32 uart1Baud = 1000000;     // 串口1波特率, 默认1M
// led1 指示灯
uint32 led1TimeId = 0;              // led1 的定时器id
uint8 led1State2ChangeCount = 0;    // led1State2状态改变的次数
uint8 currentLed1State = 0;         // 当前led1状态
void setLed1State(uint8 led1State); // 设置LED1指示灯的状态

void led1State1Callback()
{
  LED_PIN = !LED_PIN;
}
void led1State2Callback()
{
  LED_PIN = !LED_PIN;
  led1State2ChangeCount++;
  if (led1State2ChangeCount > 16)
  {
    // 恢复正常状态
    setLed1State(1);
  }
}
void setLed1State(uint8 led1State)
{
  if (currentLed1State == led1State)
  {
    return;
  }
  clearTime(led1TimeId);
  // 正常工作, 每0.5s闪烁一次
  if (led1State == 1)
  {
    led1TimeId = setInterval(led1State1Callback, 500);
  }
  // 自动校准成功, 快闪几次
  if (led1State == 2)
  {
    led1State2ChangeCount = 0;
    led1TimeId = setInterval(led1State2Callback, 30);
  }
  currentLed1State = led1State;
}

// LED 运行指示初始化: P5.4 推挽输出 (准双向弱上拉驱动不足致 LED 暗/不亮), 起始灭.
// setLed1State(1) 起每 0.5s 翻转 -> 1Hz 闪烁 = 程序运行指示.
void led_init(void)
{
  uint8 mask = 1 << 4; /* P5.4 */
  LED_PIN = 0;         /* 先置灭, 再切推挽 (避免锁存器默认高在切推挽瞬间点亮一下) */
  P5M1 &= ~mask;       /* M1=0, M0=1 -> 推挽输出 */
  P5M0 |= mask;
}

//========================================================================
// ---------------------- 通信指令相关  开始-------------------------------
//========================================================================
// 重启, 复位
void rebootChip()
{
  IAP_CONTR = 0x60; // 重启进入ISP下载
}
// 发送配置参数
void sendDeviceParams()
{
  uint8 i = 0;
  uint8 *buffer = NULL;     // DMA缓存
  int8 dmaBufferIndex = -1; // DMA缓存的索引
  uint8 tempTH0 = 0;
  uint8 tempTL0 = 0;
  uint32 tempGlobeTime = 0;
  do
  {
    // 如果在读取过程中发生溢出，重新读取
    tempTH0 = TH0;
    tempTL0 = TL0;
    tempGlobeTime = globeTime;
  } while (tempTH0 != TH0 || tempTL0 != TL0 || tempGlobeTime != globeTime);
  // TODO
  maxLoopTime = 0;
}
// 检查设置的参数范围
void checkSetParams()
{
  // TODO
}
// 从EEPROM读取配置
uint8 readConfigFromEEPROM()
{
  uint8 i = 0;
  uint8 j = 0;
  eeprom_read(0, cmdData, 32); // EEPROM读数据
  if (cmdData[0] == 0xf2 && cmdData[1] == 0xf3)
  {
    // 程序版本号
    if (cmdData[2] == version)
    {
      i = 3;
      // TODO
      checkSetParams();
      return 1;
    }
  }
  return 0;
}
// 保存配置到EEPROM
void saveConfigToEEPROM()
{
  uint8 i = 0;
  uint8 j = 0;
  cmdData[i++] = 0xf2; // 标识
  cmdData[i++] = 0xf3;
  cmdData[i++] = version; // 程序版本号
  // TODO
  eeprom_sector_erase(0);          // EEPROM擦除指定地址所在扇区
  eeprom_write(0, cmdData, i + 2); // EEPROM写数据
}
// 上位机设置参数
void setConfigParams(uint8 *buffer, uint8 length)
{
  // TODO
}
// 发送确认信号
void sendAck()
{
  uint8 i = 0;
  uint8 *buffer = NULL; // DMA缓存
  // TODO
}
// 接收指令回调
void receiveUartDataCallback(uint8 *buffer, uint8 length)
{
  // 重启芯片, 使用stc isp下载程序
  if (buffer[0] == 0x06 && buffer[1] == 0x07)
  {
    sendAck();
    // 10s后重启
    setTimeout(rebootChip, 10000);
  }
  // 读取配置参数
  // f2 f3 02 02 04 03 e2 e3
  else if (buffer[0] == 0x02 && buffer[1] == 0x02)
  {
    setTimeout_us(sendDeviceParams, 1000); // 报告当前状态
  }
  // 设置配置参数, 参数数值就是 读取配置参数的参数
  else if (buffer[0] == 0x03 && buffer[1] == 0x02)
  {
    setConfigParams(buffer, length);
  }
}
//========================================================================
// ---------------------- 通信指令相关  结束-------------------------------
//========================================================================

//========================================================================
// ---------------------- STC32G IO 转发核心  开始-------------------------
//========================================================================
// STC32G 作为纯数据转发器: SPI(主机Klipper MCU) <--> 单线UART(STC8H小板)
// 11个逻辑通道(P0..P10), 每通道16个IO (前12个带PWM/ADC数据槽位, 后4个纯IO无槽位),
// (P0=本机本地, P1..P10 经UART转发).
// 4个硬件UART + 引脚复用 = 10路单线通道, 分时轮询.
// 协议详见 klippy/extras/spi_stc32g_io.md

#define NUM_CHANNELS 11 // P0..P10 (CH0=P0 为本机本地节点, 不经UART转发)
#define PINS_PER_CHANNEL 12 // 有 F0/F1 数据槽位的引脚数 (PWM period/duty, ADC_VAL)
#define IO_PER_CHANNEL 16   // IO 引脚总数: 前 12 带数据槽位, 后 4 纯 IO (仅 DIR/DATA/PULLUP/INPUT 位图)
#define NUM_HW_UARTS 4      // 硬件串口数
#define HW_UART_BRT 1000000 // 硬件串口波特率

// ---- SPI 寄存器类型 (与主机 spi_stc32g_io.py 的 REG_TYPE 一致) ----
// DIR/DATA/PULLUP/INPUT: bits 0-15 全有效 (V1.3.0: 前 12 脚带数据槽位, 后 4 脚纯 IO);
// PWM_EN/ADC_EN: 仅 bits 0-11 (后 4 脚无 F0/F1 槽位, 写入被掩码).
#define REG_DIR 0x01
#define REG_DATA 0x02
#define REG_PULLUP 0x03
#define REG_INPUT 0x04       // 只读, 来自小板
#define REG_PWM_EN 0x05      // bits 0-11 (12 脚统一; 任一槽位 bit 可由小板作 WS2812 触发, 不再固定 pin9)
#define REG_ADC_EN 0x06      // bits 0-11 (12 脚统一; 后 4 脚无 ADC)
#define REG_PIN_F0_BASE 0x07 // + n (n=0..11): F0 = PWM_PERIOD(PWM模式,可写) / ADC_VAL(ADC模式,只读)
#define REG_PIN_F1_BASE 0x13 // + n (n=0..11): F1 = PWM_DUTY(PWM模式,可写) / 调试(ADC模式,只读)
#define CMD_READ_BIT 0x80
// 32-bit (4 字节) 事务标志 (REG 字节 bit6). 仅对 REG_PIN_F0_BASE+n 有效:
// D0->F0[n] (period / R·G), D1->F1[n] (duty / B). PWM period+duty 与 RGB 一次写.
// 旧固件无此位 (mask 0x7F 把 bit6 当 reg_type 高位) -> 新主机 32-bit 须与固件同时烧录.
#define CMD_SIZE32_BIT 0x40
// 每引脚 2×uint16 统一存储: F0/F1 语义按引脚模式 (PWM_EN/ADC_EN bit), 不再按引脚号段 (取消 ADC0-7/PWM8-15 分区).
// 紧密排列 (去掉旧 0x07-0x0F 空隙), 直接以 reg_type 下标取值, 无映射, ISR 零分支.
// 表大小 0x1F = 31×uint16 = 62B/通道 + 4B 控制 = 66B/通道; channels 去 xdata 放 edata (2KB 快速 RAM).
#define REG_TABLE_SIZE 0x1F
// 诊断 reg_type (>= REG_TABLE_SIZE, 不占 regs 表; 触发固件全局性能上报, 通道无关).
// 主机 STCG_IO_PERF 经 32-bit 读 MAXLOOP_LO(0x20) + LOOPCNT_LO(0x22) 各取 32-bit 计数 (LO+HI 原子).
// 读 0x20 即清零 maxLoopTime (max-reset: 下次报的是清零后重新累积的峰值); loopCount 累计不清零 (算频率取差值).
// 0x20/0x22 仅 32-bit 读有效 (16-bit 读返 0); 0x21/0x23 未分配 (原 HI 高半位已并入对应 LO 的 32-bit 读); 仅 0x24 BOOT_FLAG 保留 16-bit 读 (调试).
#define REG_DIAG_MAXLOOP_LO 0x20 /* 32-bit 读: maxLoopTime 低/高16位 + 清零 (max-reset); 16-bit 读返 0 */
#define REG_DIAG_LOOPCNT_LO 0x22 /* 32-bit 读: loopCount 低/高16位 (累计不清零); 16-bit 读返 0 */
// 重启握手标志 (通道无关全局诊断): 固件每次启动置 0xA5A5. 主机不专读此寄存器, 而是看每帧 STATUS
// 的 STATUS_REBOOTED 位 (boot_sync_flag!=0 即置位, 零额外读开销). 检测后写 0 清零并重推全量配置.
// 寄存器本身保留供 STCG_IO_READ_RAW 调试直读. 读: 返回 boot_sync_flag; 写: 主机清零.
#define REG_DIAG_BOOT_FLAG 0x24
// 链路可靠性诊断 (每通道, 经 CH 字节寻址; >= REG_TABLE_SIZE, 不占 regs 表, 不用 pin 槽位).
// STCG_IO_STATS 经两次 32-bit 读: TX_TOTAL_LO(0x25)=发包总量+断链, LOSS(0x26)=发送/接受错误计数.
#define REG_DIAG_TX_TOTAL_LO 0x25 /* 32-bit 读: 发包总量低/高16位 (v1.bit15=断链标志镜像); 16-bit 读返 0 */
#define REG_DIAG_LOSS 0x26        /* 32-bit 读: v0=发送错误(主机->小板丢包=tx_err_count), v1=接受错误(小板->主机丢包); 16-bit 读返 0 */
// 通道挂起掩码 (通道无关全局诊断, 16-bit 读写): bit ch=1 挂起通道 ch 的 UART 轮询 (完全不发不收).
// 多热端工具切换 (小板随热端移动) 两个用途:
//   ① 换接窗口静默公共通道: 热端换接时工具头触点与停靠坞触点短暂同时接触, 两条 UART 线
//      的 TX (推挽) 会经小板 RX 互打 (电气冲突), 且小板应答同时出现在两线 RX, 被非请求线
//      的 RX 捕获成"幽灵应答" (误清 dirty 丢命令/污染影子状态).
//   ② 静默空槽位: 活动工具的停靠槽无小板, 持续轮询每轮 ~2ms 超时 (拖慢同 UART 其他通道
//      轮询节奏) + rx_loss 噪声计数.
// 挂起变迁语义 (主循环 ch_suspend_task 应用): 挂起 -> 立即标失联 (STATUS 如实上报);
// 恢复 -> 置 DIRTY_ADC_EN 发短帧探活, 应答成功走失联恢复路径全量重同步 (小板换接触点
// 断电复位后寄存器全丢, 须整表重推). bit0=P0 本地节点不经 UART, 写入被屏蔽.
// 掩码位按物理线号: bit line=1 -> 使用该线的逻辑通道 (line_owner[line], 见 REG_DIAG_CH_ROUTE)
// 不参与轮询. 挂起/失联均不清 REG_INPUT / F0 影子 (V1.8.0: 寄存器块只属于一块小板,
// 保留末次值; 是否可信看 STATUS bit0).
#define REG_DIAG_CH_SUSPEND 0x27  /* 16-bit 读: 当前挂起掩码 (ch_suspend_pending); 16-bit 写: 设置挂起掩码 */
// 逻辑通道路由表 (每通道, 经 CH 字节寻址, 16-bit 读写, 固件 V1.8.0): 写 0x29 DATA=物理线号
// (1..10) 即令逻辑通道 CH 改用该线收发; 读 0x29 返回该逻辑通道当前使用的线号 (已生效值).
// 多热端工具切换 (小板随热端移动): 热端在工具头上 -> 其逻辑通道路由到公共线; 在停靠坞 ->
// 路由回自己的线 (恒等). 主机始终按逻辑通道读写, SPI CH 字节不再改写.
// 应用规则 (主循环 ch_route_task): 该通道有帧在途时延后到事务结束; 换线后保守标失联 +
// ADC_CFG 短帧探活 + 成功后全量重同步. 一根线同一时刻只由一个逻辑通道收发 (line_owner).
#define REG_DIAG_CH_ROUTE 0x29    /* 16-bit 读: 该逻辑通道当前物理线号; 16-bit 写: DATA=物理线号 (1..10) */
// 运行期清链路统计 (每通道, 经 CH 字节寻址; 16-bit 写, 固件 V1.4.1): 写 0x28 (值忽略) 清该通道
// ch_tx_total (bit31 断链镜像按当前 link_lost 重置)/ch_tx_loss/ch_rx_loss, 并置 DIRTY_STATS_CLEAR
// 复用重启清逻辑发 FT_STATS_CLEAR 清小板 tx_err_count -- tx_loss 是 FT_POLL 回传的小板绝对值,
// 只清主控侧会被下轮 POLL 旧值立即回填 (ACK 时再清一次 tx_loss 防抢先 POLL 带回旧快照).
// 长压测分段测丢包率用 (16位计数器饱和封顶后百分比失真). 不置 enabled (诊断写, 不唤醒
// 未使用通道轮询). 旧固件无此分支, 写 0x28 落默认路径忽略 (无害降级, 仅不清).
#define REG_DIAG_STATS_CLEAR 0x28 /* 16-bit 写: 清该通道链路三计数 + 小板 tx_err_count (值忽略); 读返 0 */
// 小板工作指示灯模式 (每通道, 经 CH 字节寻址, 固件 V1.9.0; 16-bit 读写): 写 DATA 低字节 = 模式号,
// 固件存 ch_led_mode[] 并置 DIRTY_LED_CFG, 经 FT_LED_CFG 帧下发小板 (小板断电复位即回默认,
// 故须可重发: 失联恢复全量重同步带本位). 读返回固件存的模式号. 不置 enabled (诊断写).
// 仅喷头小板 V2.8.0+ / 风扇小板 V1.2.0+ 认识 FT_LED_CFG; 其他/旧小板对未知 type 回 4B 应答, 模式不变.
#define REG_DIAG_LED_MODE 0x2A   /* 16-bit 写: DATA=指示灯模式; 16-bit 读: 模式号 */
#define STATUS_LINK_LOST 0x01     // 本通道STC8H小板失联
#define STATUS_REBOOTED 0x02      // STC32G刚重启 (boot_sync_flag!=0, 通道无关全局位, 搭每帧STATUS捎带, 主机零额外读)
#define STATUS_SPI_ERROR 0x80     // SPI协议错误(如非法CH)

// ---- 通道脏标志 (主机改过哪些寄存器组, 需转发给小板) ----
#define DIRTY_DIR 0x01
#define DIRTY_DATA 0x02
#define DIRTY_PULLUP 0x04
#define DIRTY_PWM_CFG 0x08  // PWM_EN / PWM_PERIOD
#define DIRTY_PWM_DUTY 0x10 // 某个 PWM_DUTY[n]
#define DIRTY_ADC_EN 0x20
#define DIRTY_STATS_CLEAR 0x40 // 重启清小板统计: channels_init 置位, build_req_frame 最高优先级发 FT_STATS_CLEAR, ACK 才清 (失败重发)
#define DIRTY_LED_CFG 0x80 // 小板指示灯模式待下发 (主机写 0x2A / 失联恢复置位), 发 FT_LED_CFG, ACK 才清
// 最多连续 dirty 帧不发 FT_POLL 的轮数. 超过则强制插一次 FT_POLL 刷新 ADC 影子,
// 防持续标脏的 dirty (如 PWM 风扇周期更新 duty -> DIRTY_PWM_DUTY) 把 FT_POLL 饿死,
// 致 ADC 影子冻结 -> host 温度不更新 ("有时设加热目标才更新"). 每轮 ~2ms, 8 轮 ~16ms 内必刷新.
#define MAX_POLL_GAP 8

// ---- 单线帧类型 (STC32G <-> STC8H小板) ----
#define FT_IO_SYNC 0x01
#define FT_PWM_CFG 0x02
#define FT_PWM_DUTY 0x03
#define FT_ADC_CFG 0x04
#define FT_POLL 0x05
#define FT_STATS_CLEAR 0x06 /* 重启清统计: 小板清 tx_err_count (应答 4B 无 payload, 同 PWM_CFG/ADC_CFG; 旧小板未知 type 亦回 4B 兜底) */
#define FT_LED_CFG 0x07       /* 小板指示灯模式: LED_MODE(2, 低字节有效), 应答 4B 无 payload (旧小板未知 type 亦回 4B) */
#define FRAME_HDR_REQ0 0xA5
#define FRAME_HDR_REQ1 0x5A
#define FRAME_HDR_RSP 0xA5

// ---- 帧长度上限 ----
// 请求: [A5,5A,TYPE,LEN, payload, CRC]; PWM_DUTY 最长 = 2(mask)+32(16duty) = 34B payload
#define REQ_MAX 40
// 应答: [A5,TYPE,STATUS, INPUT(2), adc_val..., CRC]; POLL 最多 INPUT(2)+32(16adc) = 34B payload
#define RSP_MAX 40

// ---- 调度时序 ----
#define RX_TIMEOUT_US 2000  // 等响应超时 2ms
#define CHANNEL_GAP_US 100  // 切通道引脚复用稳定间隔
#define POLL_PERIOD_US 2000 // 无使能通道时周期再查间隔
#define LINK_LOST_THRES 8   // 连续超时8次判失联

// ---- 通道: 逻辑通道号 -> 硬件UART(1..4) + 引脚复用组 ----
struct UartMux
{
  uint8 uart_id;
  uint8 mux_group;
};
// 本表按物理线号索引 (= P 号). P0=本机本地(不经UART); P1..P10 经4个硬件UART的引脚
// 复用转发到 STC8H 小板. P 顺序按 PCB/物理布局编排, 不按 UART 连续分组 (UART1 的线
// 散布在 P1/P2/P6/P10), 故 UART 轮询调度按 ch_line[] 现查各线所属 UART (见下).
// 逻辑通道 (SPI CH 字节) 用哪根线由 ch_line[] 决定 (V1.8.0 路由表, 上电恒等).
// (uart_id, mux_group): uart_id=1..4 选硬件串口, mux_group 选该串口的引脚复用组
// (UART1 有4组 mux 0..3, UART2/3/4 各2组 mux 0..1). uart_id=0 哨兵=本地节点.
code struct UartMux channel_mux[NUM_CHANNELS] = {
    {0, 0}, // CH0  = P0  本地节点 (uart_id=0 哨兵, 无UART转发, 直接操作本机P2)
    {1, 3}, // CH1  = P1  串口1通道4
    {1, 1}, // CH2  = P2  串口1通道2
    {3, 0}, // CH3  = P3  串口3通道1
    {4, 0}, // CH4  = P4  串口4通道1
    {2, 0}, // CH5  = P5  串口2通道1
    {1, 2}, // CH6  = P6  串口1通道3
    {2, 1}, // CH7  = P7  串口2通道2
    {4, 1}, // CH8  = P8  串口4通道2
    {3, 1}, // CH9  = P9  串口3通道2
    {1, 0}, // CH10 = P10 串口1通道1
};

// ---- 每通道寄存器影子表 (去 xdata, 放 edata 快速 RAM; LARGE 模型默认) ----
struct Channel
{
  /* 寄存器影子表, 直接以 reg_type 为下标取值 (无映射, 中断内零分支).
     布局: regs[REG_DIR]/[REG_DATA]/[REG_PULLUP]/[REG_INPUT]/[REG_PWM_EN]/[REG_ADC_EN]
            [REG_PIN_F0_BASE+n] (字段0: PWM周期/ADC_VAL) / [REG_PIN_F1_BASE+n] (字段1: PWM占空比/调试).
     紧密排列 (REG_TABLE_SIZE=0x1F=31, 无空隙). F0/F1 语义按引脚模式 (PWM_EN/ADC_EN bit), 不按号段.
     放 edata (去 xdata): ISR 内读 1 周期 (xdata 2-3 周期). 11 通道共 ~726B, 2KB edata 可容纳. */
  uint16 regs[REG_TABLE_SIZE];
  /* 调度 */
  uint8 dirty_mask; // DIRTY_* 组合
  uint8 miss_count; // 连续无应答次数
  uint8 link_lost;  // 0=正常 1=失联 -> STATUS bit0
  uint8 enabled;    // 0=该通道未使用, 不参与轮询
  uint8 poll_gap;   // 距上次 FT_POLL 的轮数; >=MAX_POLL_GAP 强制 FT_POLL 防 dirty 饿死 ADC 影子
};
struct Channel channels[NUM_CHANNELS]; /* 去 xdata -> edata (快速 RAM), 加速 ISR 访问 */

/* 链路可靠性统计 (独立数组, 不入 channels[].regs pin 槽位). 与 channels[] 同放 edata 加速 ISR 访问.
   ch_tx_total: bit31=link_lost 镜像 (与 STATUS_LINK_LOST 同源), bits0-30=主控向该通道累计发包数. 经 0x25 32-bit 读.
   ch_tx_loss:  发送错误 (主机->小板丢包 = 小板 tx_err_count, 经 FT_POLL 末尾 2B 回传). 0x26 v0 读.
   ch_rx_loss:  接受错误 (小板->主机丢包 = 应答超时 + 应答 CRC错). 0x26 v1. 仅 P1..P10 有意义 (P0 不经 UART). */
uint32 ch_tx_total[NUM_CHANNELS];
uint16 ch_tx_loss[NUM_CHANNELS];
uint16 ch_rx_loss[NUM_CHANNELS];

/* 每通道小板指示灯模式 (REG_DIAG_LED_MODE 0x2A 写入, 经 FT_LED_CFG 下发; 不入 regs pin 槽位).
   P0 本地节点无小板, 恒 0. */
uint8 ch_led_mode[NUM_CHANNELS];

// ---- reg_type -> dirty 位 查表 (0=只读/非法, 写忽略) ----
// setup 时 reg_lut_init() 填充. SPI 写路径用其去分支 (免 local/转发双 switch).
// 放 edata (LARGE 模型默认, 去 xdata): ISR 内读 1 周期 (xdata 要 2-3 周期). phase 3 写每事务读 1~2 次.
uint8 reg_dirty_lut[REG_TABLE_SIZE];

// 通用 GPIO 引脚定位 (port, pin): port 编码 0=P0..5=P5; pin 为该端口位号.
// 本地风扇 (fan_pin_tab) 与缓冲器 (buf_in_pin/buf_out_pin) 共用. (UART 引脚用 struct UartPin, 同构)
struct GpioPin
{
  uint8 port;
  uint8 pin;
};

// ---- 本地节点 (P0 = CH0, 4 路风扇 IO) ----
// STC32G 自身作为一个逻辑通道, 不经UART转发: SPI写只更新影子状态,
// 主循环再把脏状态落到 4 个分散风扇引脚 (软件 PWM), SPI读返回引脚电平.
// 仅 4 路 (bit0-3), 其余位不支持 (写忽略); 仅 IO/上拉/软件PWM, 无ADC.
// 引脚映射见 fan_pin_tab. 实现见后 "本地节点" 段.
#define LOCAL_CH 0
#define LOCAL_PIN_MASK 0x000Fu // 仅 bit0-3 (4 路风扇) 有效, 其余位不支持
#define NUM_FAN_PINS 4         // 本地风扇 IO 数 (经 SPI 控制, 软件 PWM)
#define LOCAL_PWM_TICK_US 100u // 软件PWM扫描周期 (与小板T1时基一致, 由JSTime驱动, 无需精确)
// 前向声明 (定义在本文件后面 "本地节点" 段)
void local_node_task(void);
void local_apply_output(void);
// 通用 pin 操作前向声明 (定义在 UART 段 pin_highz_nopullup 附近; 本地节点/缓冲器共用)
static void pin_highz_nopullup(uint8 port, uint8 mask);
static void pin_pushpull_high(uint8 port, uint8 mask);
static void pin_pushpull_low(uint8 port, uint8 mask);
static uint8 pin_read_bit(uint8 port, uint8 bit1);
static void pin_write_bit(uint8 port, uint8 bit1, uint8 val);
static void pin_set_pullup(uint8 port, uint8 bit1, uint8 on);
static void pin_set_pulldown(uint8 port, uint8 bit1, uint8 on);
// 本地风扇引脚映射: bit0-3 -> (port, pin). bit0=P4.0(IO1) bit1=P3.2(IO2) bit2=P3.3(IO3) bit3=P3.4(IO4)
code struct GpioPin fan_pin_tab[NUM_FAN_PINS] = {{4, 0}, {3, 2}, {3, 3}, {3, 4}};

// ---- SPI 事务上下文 (中断私有, 跨字节持久; data 区直寻址, 与 spi_isr_* 同组) ----
// 原 struct SpiXact 拆成独立全局变量 (去掉结构体成员访问的层间接).
uint8 spi_xact_phase = 0; // 16-bit写:0CH 1REG 2DATA_H 3DATA_L; 16-bit读:0CH 1REG 2-5; 32-bit读:0-7; 32-bit写:0-5
uint8 spi_xact_ch = 0;
uint8 spi_xact_reg_type = 0;
uint8 spi_xact_is_read = 0;
uint8 spi_xact_dat_h = 0;
uint8 spi_xact_dat_l = 0;
uint8 spi_xact_resp_status = 0;
uint16 spi_xact_resp_value = 0;
// 32-bit 事务扩展 (data 区, 与 spi_xact_* 同组, ISR 零间址)
uint8 spi_xact_is_32bit = 0;     // phase 1 由 REG 字节 bit6 置位
uint16 spi_xact_resp_value1 = 0; // 32-bit 读: 第二个 16-bit = F1[n] (duty / B)
uint8 spi_xact_dat1_h = 0;       // 32-bit 写: D1H (F1[n] 高字节)
uint8 spi_xact_dat1_l = 0;       // 32-bit 写: D1L (F1[n] 低字节)

static uint32 last_spi_us = 0; // 上次SPI事务时间 (链路掉线看门狗)

// STC32G 重启握手标志: setup() 置 0xA5A5, 主机心跳读到后写 0 清零并重推全量配置.
// 0=已同步, 0xA5A5=刚启动待主机重推 (每次复位都经 crt+setup 重置为 0xA5A5).
uint16 boot_sync_flag = 0;

// ---- 通道挂起掩码 (REG_DIAG_CH_SUSPEND 0x27, 多热端工具切换用) ----
// ch_suspend:         已生效掩码 (主循环+ISR 读). bit ch=1 -> ch 通道不参与 UART 轮询.
// ch_suspend_pending: SPI ISR 写入的待应用掩码 (主机写 0x27 只置此+标志, 不在 ISR 里动
//                    channels[]/调度 — ISR 时序脆弱, 变迁逻辑留给主循环 ch_suspend_task).
// ch_suspend_written: ISR 置位 "有新掩码待应用", 主循环取走后清零.
// 必须 uint16: bit10=P10. 8051 16-bit 访问非原子, 主循环读 pending 前后须 EA=0.
// 掩码 bit0 (P0) 屏蔽: 本地节点不经 UART, 挂起无意义. 上电默认 0=全不挂起.
uint16 ch_suspend = 0;
volatile uint16 ch_suspend_pending = 0;
volatile uint8 ch_suspend_written = 0;

// ---- 逻辑通道路由表 (REG_DIAG_CH_ROUTE 0x29, 多热端工具切换用) ----
// ch_line[ch]:     逻辑通道 ch 当前使用的物理线号 (channel_mux 下标 = UART + 引脚复用组).
//                  上电恒等 (ch_line[ch]=ch), 不写 0x29 时与旧固件行为一致.
// line_owner[line]: 物理线 line 当前由哪个逻辑通道收发. 无路由时恒等; 某逻辑通道路由到
//                  line 后接管该线, line 自身的逻辑通道不再轮询 (一根线只接一块小板).
//                  由 ch_route_rebuild() 在换线后重建, 调度 (pick_next_enabled) 与挂起任务按它判定.
// ch_route_pending[] / ch_route_dirty: SPI ISR 写入的待应用路由 (bit ch=1 -> ch_route_pending[ch]
//                  待生效). ISR 不动 ch_line/line_owner -- 该通道可能正有帧在途, 事务收尾
//                  (停 DMA/切引脚复用) 须沿用发起时的线; 应用留给主循环 ch_route_task.
// 必须 uint16: bit10=P10. 8051 16-bit 访问非原子, 主循环清脏位前后须 EA=0.
uint8 ch_line[NUM_CHANNELS];
uint8 line_owner[NUM_CHANNELS];
volatile uint8 ch_route_pending[NUM_CHANNELS];
volatile uint16 ch_route_dirty = 0;

// ---- CRC8-ATM (poly 0x07, init 0x00), 与既有桥接固件一致 ----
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

// ---- 初始化所有通道为默认值 (全输入, 数据/上拉/PWM/ADC=0, 未使能) ----
void channels_init(void)
{
  uint8 ch, i;
  for (ch = 0; ch < NUM_CHANNELS; ch++)
  {
    /* 整张 regs 清 0, 再单独设 DIR=全输入(0xFFFF). (memset 等价的逐项清零) */
    for (i = 0; i < REG_TABLE_SIZE; i++)
      channels[ch].regs[i] = 0x0000;
    channels[ch].regs[REG_DIR] = 0xFFFF;
    channels[ch].dirty_mask = (ch == LOCAL_CH) ? 0 : DIRTY_STATS_CLEAR; /* 重启清小板统计: 通道使能后首帧发 FT_STATS_CLEAR (小板 tx_err_count 跨主控重启残留) */
    channels[ch].miss_count = 0;
    channels[ch].link_lost = 0;
    channels[ch].poll_gap = 0;
    channels[ch].enabled = 0;
    /* 链路可靠性统计清零 (与 link_lost 同步: tx_total bit31 起始为 0=未断链) */
    ch_tx_total[ch] = 0;
    ch_tx_loss[ch] = 0;
    ch_rx_loss[ch] = 0;
    ch_led_mode[ch] = 0; /* 指示灯模式上电为 0 (闪烁), 等主机下发 */
    /* 路由表上电恒等: 每个逻辑通道走自己的线 */
    ch_line[ch] = ch;
    line_owner[ch] = ch;
    ch_route_pending[ch] = ch;
  }
  ch_route_dirty = 0;
}

// ---- 重建 line_owner[]: 每根线先归自己, 再被路由到该线的逻辑通道接管 ----
// (同一根线被多个逻辑通道路由到属主机配置错误: 通道号大者接管, 其余不收发.)
void ch_route_rebuild(void)
{
  uint8 ch, line;
  for (line = 0; line < NUM_CHANNELS; line++)
    line_owner[line] = line;
  for (ch = 1; ch < NUM_CHANNELS; ch++)
  {
    line = ch_line[ch];
    if (line != ch)
      line_owner[line] = ch;
  }
}

// ---- 填充 reg_dirty_lut: reg_type -> DIRTY_* (0=只读/非法, 写忽略) ----
// 标量: DIR/DATA/PULLUP/PWM_EN/ADC_EN; 每引脚: F0->DIRTY_PWM_CFG(周期), F1->DIRTY_PWM_DUTY(占空比).
// 取消分区后 F0/F1 语义按引脚模式 (PWM_EN/ADC_EN bit): PWM 脚 F0=周期/F1=占空比(可写), ADC 脚 F0=ADC_VAL/F1=调试(只读).
// reg_type 无法区分通道/模式, 故 lut 统一标可写; ADC 脚只读改由主机 _is_readonly 按 (ch, ADC_EN bit) 强制.
// REG_INPUT(0x04) 保持 0 -> 写忽略.
void reg_lut_init(void)
{
  uint8 i;
  for (i = 0; i < REG_TABLE_SIZE; i++)
    reg_dirty_lut[i] = 0;
  reg_dirty_lut[REG_DIR] = DIRTY_DIR;
  reg_dirty_lut[REG_DATA] = DIRTY_DATA;
  reg_dirty_lut[REG_PULLUP] = DIRTY_PULLUP;
  reg_dirty_lut[REG_PWM_EN] = DIRTY_PWM_CFG;
  reg_dirty_lut[REG_ADC_EN] = DIRTY_ADC_EN;
  for (i = REG_PIN_F0_BASE; i < REG_PIN_F0_BASE + PINS_PER_CHANNEL; i++)
    reg_dirty_lut[i] = DIRTY_PWM_CFG; /* F0: PWM周期 (ADC脚F0=ADC_VAL只读由主机强制) */
  for (i = REG_PIN_F1_BASE; i < REG_PIN_F1_BASE + PINS_PER_CHANNEL; i++)
    reg_dirty_lut[i] = DIRTY_PWM_DUTY; /* F1: PWM占空比 (ADC脚F1=调试只读由主机强制) */
}

//========================================================================
// ---------------------- 本地节点 (P0, 4 路风扇 IO)  开始-----------
//========================================================================
// STC32G 自身作为一个逻辑通道 (LOCAL_CH=P0), 不经单线UART转发, 直接操作 4 个分散风扇引脚.
// 仅 4 路 (bit0-3, LOCAL_PIN_MASK=0x000F): bit0=P4.0 bit1=P3.2 bit2=P3.3 bit3=P3.4 (fan_pin_tab).
// 仅实现: IO方向/输出, 上拉, 软件PWM. 不实现ADC (REG_ADC_EN 写忽略; 本地 F0 存 PWM_PERIOD).
// 软件PWM由 JSTime 软件定时器 setInterval_us 按 LOCAL_PWM_TICK_US(100us) 驱动扫描,
// 无需精确 (所有硬件定时器已被 micros()(T0) 与 4路UART波特率(T1..T4) 占用).
// 扫描逻辑与小板固件 Timer1_ISR 一致 (period/duty 单位均为100us tick).
// 注: P2 口不再属本地节点 (P2.0-P2.4=缓冲器输出, P2.5-P2.7=缓冲器输入, 见 buffer_* 段).
// 引脚模式/上拉/电平经通用 pin_* 函数 (按 port/bit RMW), 不再用 P2 整端口操作.

volatile uint16 local_pwm_counter[NUM_FAN_PINS]; // 每风扇引脚独立PWM计数, JSTime软节拍扫描
uint32 local_pwm_timer_id = 0;                   // JSTime 软件PWM扫描定时器id
volatile uint8 local_dirty_mask = 0;             // bit复用DIRTY_*, SPI中断置位, 主循环消费
struct Channel *local_c;                         // = &channels[LOCAL_CH], local_node_init 时赋值一次 (本地节点固定通道, 免每次进入函数重算地址)

// 应用方向: dir bit=1 输入, bit=0 输出; PWM使能位强制推挽输出 (交PWM扫描翻转)
void local_apply_direction(void)
{
  uint8 i;
  uint16 pwm = local_c->regs[REG_PWM_EN] & LOCAL_PIN_MASK;
  uint16 dir = local_c->regs[REG_DIR] & LOCAL_PIN_MASK;
  for (i = 0; i < NUM_FAN_PINS; i++)
  {
    uint8 port = fan_pin_tab[i].port;
    uint8 mask = 1 << fan_pin_tab[i].pin;
    uint8 bm = 1 << i;
    if (pwm & bm)
      pin_pushpull_high(port, mask); /* PWM 脚: 推挽 (交 PWM 扫描翻转电平) */
    else if (dir & bm)
      pin_highz_nopullup(port, mask); /* 输入: 高阻不上拉 */
    else
      pin_pushpull_high(port, mask); /* 输出: 推挽 */
  }
}

// 应用上拉 (只开关 PxPU, 模式由 local_apply_direction 管)
void local_apply_pullup(void)
{
  uint8 i;
  uint16 pu = channels[LOCAL_CH].regs[REG_PULLUP] & LOCAL_PIN_MASK;
  for (i = 0; i < NUM_FAN_PINS; i++)
    pin_set_pullup(fan_pin_tab[i].port, fan_pin_tab[i].pin, (pu & (1 << i)) ? 1 : 0);
}

// 应用输出: PWM引脚跳过; 普通输出位写电平.
// 若某位 dir 缓存为输入(默认0xFFFF)但 out_data 要求该位为高,
// 视为"主机想输出高", 强制该位为推挽输出并写高, 不改 dir 缓存值.
// 仅 dir=输入 且 out_data=0 的位保持输入态跳过 (避免误把输入引脚拉低).
void local_apply_output(void)
{
  uint8 i;
  uint16 pwm = local_c->regs[REG_PWM_EN] & LOCAL_PIN_MASK;
  uint16 dir = local_c->regs[REG_DIR] & LOCAL_PIN_MASK;
  uint16 dat = local_c->regs[REG_DATA] & LOCAL_PIN_MASK;
  for (i = 0; i < NUM_FAN_PINS; i++)
  {
    uint8 bm = 1 << i;
    if (pwm & bm)
      continue;
    if ((dir & bm) && !(dat & bm))
      continue; /* 输入且不要求高: 跳过 */
    if (dat & bm)
      pin_pushpull_high(fan_pin_tab[i].port, 1 << fan_pin_tab[i].pin); /* 强制推挽输出高 */
    else
      pin_write_bit(fan_pin_tab[i].port, fan_pin_tab[i].pin, 0); /* 输出低 (模式由 direction 保证推挽) */
  }
}

// 本地节点: 主循环消费 SPI 中断置位的脏状态并落风扇引脚硬件
void local_node_task(void)
{
  uint8 dirty = local_dirty_mask;
  uint8 i;
  uint16 inp = 0;
  if (dirty)
  {
    local_dirty_mask = 0;
    if (dirty & (DIRTY_PULLUP | DIRTY_DIR | DIRTY_PWM_CFG))
      local_apply_pullup();
    if (dirty & (DIRTY_DIR | DIRTY_PWM_CFG))
    {
      local_apply_direction();
      local_apply_output();
    }
    else if (dirty & DIRTY_DATA)
    {
      local_apply_output();
    }
    if (dirty & DIRTY_PWM_CFG)
    {
      /* period/pwm_en 变更: 复位全部计数器 (无 per-pin dirty, 与从机 FT_PWM_CFG 一致) */
      for (i = 0; i < NUM_FAN_PINS; i++)
        local_pwm_counter[i] = 0;
    }
    /* DIRTY_PWM_DUTY: duty 变更不复位计数器, 无需额外处理 */
  }
  /* 刷新输入: 读 4 风扇引脚电平拼成 bit0-3 (bit4-15 保持 0) */
  for (i = 0; i < NUM_FAN_PINS; i++)
  {
    if (pin_read_bit(fan_pin_tab[i].port, fan_pin_tab[i].pin))
      inp |= (1 << i);
  }
  channels[LOCAL_CH].regs[REG_INPUT] = inp;
}

// 软件PWM扫描 (JSTime 回调, ~100us 软节拍), 逐引脚独立周期/计数器,
// 逻辑与小板 Timer1_ISR 一致: 各引脚在自身周期起点置高(duty>0), 在counter==duty翻低.
void local_pwm_scan(void)
{
  uint16 pwm = local_c->regs[REG_PWM_EN] & LOCAL_PIN_MASK;
  uint16 period, duty;
  uint8 i;
  if (pwm == 0)
  {
    for (i = 0; i < NUM_FAN_PINS; i++)
      local_pwm_counter[i] = 0;
    return;
  }
  for (i = 0; i < NUM_FAN_PINS; i++)
  {
    uint8 bm = 1 << i;
    if (!(pwm & bm))
      continue;
    period = local_c->regs[REG_PIN_F0_BASE + i]; /* F0 = PWM_PERIOD */
    if (period == 0)
      period = 1;
    local_pwm_counter[i]++;
    if (local_pwm_counter[i] >= period)
    {
      /* 该引脚周期起点: duty>0 置高 (输出有效) */
      local_pwm_counter[i] = 0;
      if (local_c->regs[REG_PIN_F1_BASE + i] != 0) /* F1 = PWM_DUTY */
        pin_write_bit(fan_pin_tab[i].port, fan_pin_tab[i].pin, 1);
    }
    duty = local_c->regs[REG_PIN_F1_BASE + i];
    if (duty == 0)
      pin_write_bit(fan_pin_tab[i].port, fan_pin_tab[i].pin, 0); /* 占空比0: 始终低 */
    else if (duty < period && local_pwm_counter[i] == duty)
      pin_write_bit(fan_pin_tab[i].port, fan_pin_tab[i].pin, 0); /* 翻转点: 置低 */
  }
}

// 本地节点硬件初始化 (setup中调用, channels_init之后)
void local_node_init(void)
{
  uint8 i;
  local_c = &channels[LOCAL_CH]; // 本地节点固定通道指针, 仅赋值一次 (此后各 local_* 直接用)
  for (i = 0; i < NUM_FAN_PINS; i++)
    local_pwm_counter[i] = 0;
  /* channels_init() 已置 channels[LOCAL_CH] 为默认 (dir=0xFFFF全输入, 其余0) */
  /* P2 不再由此初始化 (P2 归缓冲器: P2.0-2.4 输出, P2.5-2.7 输入, 由 buffer_init 配) */
  local_apply_direction();
  local_apply_pullup();
  local_apply_output();
}
//========================================================================
// ---------------------- 本地节点 (P0, 4 路风扇 IO)  结束-----------
//========================================================================

//========================================================================
// ---------------------- 8 路硬件缓冲器 (输入直通输出)  -------------
//========================================================================
// SN74HC595 缓冲器替代: 8 输入 (Klipper MCU GPIO 直驱, 高阻+内部下拉) 直通
// 8 输出 (推挽, 驱动 MOS 管, 默认低). 不经 SPI, 主循环 buffer_task 读输入写输出.
// STC32G 内置 PxPD 下拉 (0x7efe40+, 与 PxPU 上拉对称): 输入设高阻+不开 PxPU 上拉
// (避免上拉/下拉同开致分压) + 开 PxPD 下拉 (MCU 复位/高阻时钳输入低, 缓冲器输出默认关断).
// 输入引脚绝对保持高阻, 不被其他代码改模式.

code struct GpioPin buf_in_pin[8] = {
    {2, 6}, {2, 5}, {2, 7}, {4, 5}, {0, 4}, {0, 5}, {0, 6}, {0, 7}};
code struct GpioPin buf_out_pin[8] = {
    {3, 5}, {4, 1}, {4, 2}, {2, 0}, {2, 1}, {2, 2}, {2, 4}, {2, 3}};

// 缓冲器硬件初始化 (setup 中, local_node_init 之后)
void buffer_init(void)
{
  uint8 i;
  for (i = 0; i < 8; i++)
  {
    /* 输入: 高阻 (M1=1,M0=0) + 不开上拉 (避免与下拉冲突); 锁存器=1 */
    pin_highz_nopullup(buf_in_pin[i].port, 1 << buf_in_pin[i].pin);
    /* 开内部下拉 PxPD: MCU 复位/高阻时钳输入低, 缓冲器输出默认关断(低) */
    pin_set_pulldown(buf_in_pin[i].port, buf_in_pin[i].pin, 1);
    /* 输出: 推挽 + 默认低 (MOS 默认关断) */
    pin_pushpull_low(buf_out_pin[i].port, 1 << buf_out_pin[i].pin);
  }
}

// 缓冲器直通: 主循环每次读 8 输入引脚 -> 写 8 输出锁存器 (不经 SPI)
// 位赋值直通: 读 sbit = 读物理引脚电平 (输入高阻+PxPD 下拉), 写 sbit = 写输出锁存器 (推挽);
// 免 pin_read/write_bit 的 port switch 开销 (主循环热路径). 映射与 buf_in_pin/buf_out_pin 表一致
// (buffer_init 用表配模式/下拉, 此处只直写电平; 改引脚须同步两处).
void buffer_task(void)
{
  P3_5 = P2_6; /* H1: P2.6 -> P3.5 */
  P4_1 = P2_5; /* H2: P2.5 -> P4.1 */
  P4_2 = P2_7; /* H3: P2.7 -> P4.2 */
  P2_0 = P4_5; /* H4: P4.5 -> P2.0 */
  P2_1 = P0_4; /* H5: P0.4 -> P2.1 */
  P2_2 = P0_5; /* H6: P0.5 -> P2.2 */
  P2_4 = P0_6; /* H7: P0.6 -> P2.4 */
  P2_3 = P0_7; /* H8: P0.7 -> P2.3 */
}
//========================================================================
// ---------------------- 8 路硬件缓冲器  结束------------------------
//========================================================================

// 请求帧: [A5, 5A, TYPE, LEN, payload[LEN], CRC], CRC覆盖A5..payload末字节
// 返回帧总长 (含CRC). 按通道dirty_mask选TYPE, 优先级: IO_SYNC > PWM_CFG >
// PWM_DUTY > ADC_CFG > POLL(仅轮询读INPUT/ADC).
uint8 build_req_frame(uint8 *b, uint8 ch)
{
  struct Channel *c = &channels[ch];
  uint8 p; /* 指向下一个待写位置 */
  uint8 i;
  uint8 force_poll; /* =1: 距上次 FT_POLL 已 >=MAX_POLL_GAP, 强制插一次 POLL 刷新 ADC 影子 */
  b[0] = FRAME_HDR_REQ0;
  b[1] = FRAME_HDR_REQ1;

  force_poll = (c->poll_gap >= MAX_POLL_GAP) && !c->link_lost; /* 失联中不强制 FT_POLL: 维持发 ADC_CFG 短帧探测恢复 (FT_POLL 长帧小板复位后长度不匹配) */
  if (!force_poll && (c->dirty_mask & DIRTY_STATS_CLEAR))
  {
    /* STATS_CLEAR: 无 payload, 小板清 tx_err_count (重启清链路统计, channels_init 置位).
       最高优先级: 须抢在首次 FT_POLL 之前送达, 否则小板旧累计值先回填 ch_tx_loss 污染
       新会话丢包率. 应答 4B 固定长度 (无 payload): 旧小板未知 type 亦回 4B (build_response
       兜底) -> ACK 清脏正常, 仅计数没清 (沿用旧值), 不死锁不须两侧同烧. */
    b[2] = FT_STATS_CLEAR;
    b[3] = 0; /* LEN */
    p = 4;
    /* 不清 dirty: 等 on_rsp_done 成功才清 (失败/失联重发, 失联路径保留本位) */
    c->poll_gap++;
  }
  else if (!force_poll && (c->dirty_mask & (DIRTY_DIR | DIRTY_DATA | DIRTY_PULLUP)))
  {
    /* IO_SYNC: DIR + DATA + PULLUP (6B payload) */
    b[2] = FT_IO_SYNC;
    b[4] = c->regs[REG_DIR] >> 8;
    b[5] = c->regs[REG_DIR] & 0xFF;
    b[6] = c->regs[REG_DATA] >> 8;
    b[7] = c->regs[REG_DATA] & 0xFF;
    b[8] = c->regs[REG_PULLUP] >> 8;
    b[9] = c->regs[REG_PULLUP] & 0xFF;
    b[3] = 6; /* LEN */
    p = 10;
    /* 不清 dirty: 等 on_rsp_done 成功才清 (失败重发直到 LINK_LOST_THRES 次放弃) */
    c->poll_gap++;
  }
  else if (!force_poll && (c->dirty_mask & DIRTY_PWM_CFG))
  {
    /* PWM_CFG: PWM_EN(2, bits 0-11) + 12 period (pin 0-11), 固定 26B payload.
       取消分区: 任一引脚可 PWM. 无 mask: 每次发全 12 个 F0 (非 PWM 脚的 F0=ADC_VAL/0, 小板忽略). */
    b[2] = FT_PWM_CFG;
    b[4] = (c->regs[REG_PWM_EN] >> 8) & 0xFF; /* PWM_EN H 字节 (bits 8-11) */
    b[5] = c->regs[REG_PWM_EN] & 0xFF;        /* PWM_EN L 字节 (bits 0-7) */
    p = 6;
    for (i = 0; i < PINS_PER_CHANNEL; i++)
    {
      b[p++] = c->regs[REG_PIN_F0_BASE + i] >> 8; /* F0 = PWM_PERIOD (PWM 脚) */
      b[p++] = c->regs[REG_PIN_F0_BASE + i] & 0xFF;
    }
    b[3] = 26; /* LEN = 2(en) + 24(12 period) */
    /* 不清 (失败重发) */
    c->poll_gap++;
  }
  else if (!force_poll && (c->dirty_mask & DIRTY_PWM_DUTY))
  {
    /* PWM_DUTY: 12 duty (pin 0-11), 固定 24B payload, 无 mask (含 WS2812 颜色, 槽位由小板解释) */
    b[2] = FT_PWM_DUTY;
    p = 4;
    for (i = 0; i < PINS_PER_CHANNEL; i++)
    {
      b[p++] = c->regs[REG_PIN_F1_BASE + i] >> 8; /* F1 = PWM_DUTY (PWM 脚) / WS2812 颜色 */
      b[p++] = c->regs[REG_PIN_F1_BASE + i] & 0xFF;
    }
    b[3] = 24; /* LEN = 24(12 duty) */
    /* 不清 (失败重发) */
    c->poll_gap++;
  }
  else if (!force_poll && (c->dirty_mask & DIRTY_ADC_EN))
  {
    /* ADC_CFG: ADC_EN(2, bits 0-11) (取消分区, 12 脚统一) */
    b[2] = FT_ADC_CFG;
    b[4] = (c->regs[REG_ADC_EN] >> 8) & 0xFF; /* ADC_EN H 字节 (bits 8-11) */
    b[5] = c->regs[REG_ADC_EN] & 0xFF;        /* ADC_EN L 字节 (bits 0-7) */
    b[3] = 2;
    p = 6;
    /* 不清 (失败重发) */
    c->poll_gap++;
  }
  else if (!force_poll && (c->dirty_mask & DIRTY_LED_CFG))
  {
    /* LED_CFG: 指示灯模式 (2B, 低字节有效, 与 ADC_CFG 同格式), 应答 4B 无 payload */
    b[2] = FT_LED_CFG;
    b[4] = 0x00;
    b[5] = ch_led_mode[ch];
    b[3] = 2;
    p = 6;
    /* 不清 dirty: 等 on_rsp_done 成功才清 */
    c->poll_gap++;
  }
  else
  {
    /* POLL: 无 payload, 小板用自己的 adc_en 回 INPUT + 使能的 ADC_VAL.
       force_poll=1 (dirty 持续致 poll_gap 撑到 MAX_POLL_GAP) 也走此分支:
       强制插一次 POLL 刷新 host 侧 ADC 影子, dirty 保留下一轮再发. */
    b[2] = FT_POLL;
    b[3] = 0;
    p = 4;
    c->poll_gap = 0; /* 已发 FT_POLL, 重置计数 */
  }
  b[p] = crc8_atm(b, p); /* CRC 覆盖 A5..payload */
  return p + 1;          /* 总长 (含CRC) */
}

// 应答帧: [A5, TYPE, STATUS, payload, CRC]
// 返回应答期望总字节数 (含CRC), 供RX中断/主循环判收齐.
// payload: IO_SYNC/POLL 都带 INPUT(2); POLL 另带使能位数量的 ADC_VAL(每个2B).
uint8 compute_rsp_total(uint8 type, uint8 ch)
{
  uint8 total = 4; /* A5 + TYPE + STATUS + ... + CRC, 至少4字节(无payload) */
  if (type == FT_IO_SYNC)
    total += 2; /* INPUT(2) */
  else if (type == FT_POLL)
  {
    uint16 m = channels[ch].regs[REG_ADC_EN];
    uint8 k = 0, i;
    total += 2; /* INPUT(2) */
    /* 使能的ADC位数 -> 每位2字节 */
    for (i = 0; i < PINS_PER_CHANNEL; i++)
      if (m & (1 << i))
        k++;
    total += k + k; // k*2
    total += 2;     /* 末尾2字节 = 小板累计传输错误次数 (主机->小板丢包), parse_rsp 存入 ch_tx_loss[] */
  }
  /* PWM_CFG/PWM_DUTY/ADC_CFG/STATS_CLEAR/LED_CFG 应答无payload (基长 4B) */
  return total;
}

// 解析应答帧 (主循环 RX_DONE 时调用). 成功返回1, CRC错返回0.
// 更新 channels[ch].regs[REG_INPUT] / regs[REG_PIN_F0_BASE+n](ADC_VAL) / ch_tx_loss[ch], 清失联.
uint8 parse_rsp(uint8 *r, uint8 total, uint8 ch)
{
  struct Channel *c = &channels[ch];
  uint8 type = r[1];
  uint8 p = 3; /* 指向 payload 起点 (r[0]=A5, r[1]=TYPE, r[2]=STATUS) */
  if (crc8_atm(r, total - 1) != r[total - 1])
    return 0; /* CRC 错 */
  /* r[2] STATUS: bit0 = 小板报上帧CRC错, 此处仅记录不阻断 */
  if (type == FT_IO_SYNC || type == FT_POLL)
  {
    c->regs[REG_INPUT] = (r[p] << 8) | r[p + 1];
    p += 2;
  }
  if (type == FT_POLL)
  {
    uint16 mask = c->regs[REG_ADC_EN];
    uint8 i;
    for (i = 0; i < PINS_PER_CHANNEL; i++)
    {
      if (mask & (1 << i))
      {
        c->regs[REG_PIN_F0_BASE + i] = (r[p] << 8) | r[p + 1]; /* F0 = ADC_VAL (ADC 模式脚) */
        p += 2;
      }
    }
    /* 末尾2字节 = 小板累计传输错误次数 (主机->小板请求丢包 = 小板 tx_err_count).
       存入 ch_tx_loss[] 独立数组. 与 compute_rsp_total 的 +2 配对. 0x26 v0 读返回此值 (见 SPI_ISR). */
    ch_tx_loss[ch] = (r[p] << 8) | r[p + 1];
    p += 2;
  }
  return 1;
}

//========================================================================
// ---- 4路UART状态机 (中断只打标记, 主循环消费) ----
//========================================================================
// 设计: 4个硬件UART各自独立状态机, 由主循环 uart_poll_task() 推进.
// DMA发送完成中断 / RX字节中断 只置 events 标志, 不做任何调度.
// 2ms超时与切通道间隔用 micros() 比对判定, 不占软件定时器槽位.

enum UartState
{
  USTATE_IDLE = 0, // 空闲, 待切通道间隔到期后启动下一通道
  USTATE_TX_WAIT,  // DMA 发送中, 等完成中断
  USTATE_RX_WAIT   // 等小板应答, 带2ms超时
};

// 中断->主循环 事件标志 (bit)
#define UEVT_TX_DONE 0x01 // DMA 发送完成 (TX DMA-done 中断置)
#define UEVT_RX_DONE 0x02 // 应答收齐 (RX DMA-done 中断置)

struct HwUart
{
  enum UartState state;
  uint8 cur_logical;  // 当前服务的逻辑通道 (0..9)
  uint8 next_logical; // 下一个要轮询的逻辑通道
  uint8 tx_len;
  uint8 rx_total;          // 发送时预定的应答总字节 (DMA 武装长度, 亦作 parse 长度)
  uint8 events;            // UEVT_* 组合, 中断置, 主循环清
  uint8 gap_pending;       // 1=切通道间隔期未到
  uint32 rx_wait_start_us; // 进入RX_WAIT的时间 (主循环判2ms超时)
  uint32 next_ch_due_us;   // 下一通道到期时间 (主循环判间隔)
};
/* hw_uarts 放 data 区 (去 xdata), 加快主循环对 state/events 等的访问.
   rx_bufs/tx_bufs 必须单独留 xdata: DMA 收发把 buf 当 XRAM 地址, 须在 XRAM,
   data 区地址不能给 DMA. 每路硬件 UART 各一个独立 DMA 收发缓冲, 按 uart_idx 索引. */
struct HwUart hw_uarts[NUM_HW_UARTS];
uint8 xdata tx_bufs[NUM_HW_UARTS][REQ_MAX]; /* DMA 发送缓冲 (xdata) */
uint8 xdata rx_bufs[NUM_HW_UARTS][RSP_MAX]; /* DMA 接收缓冲 (xdata) */

// ---- 引脚复用切换分派 ----
void uartx_channel(uint8 uart_id, uint8 mux_group)
{
  if (uart_id == 1)
  {
    // P_SW1 S1_S[1:0] CAN_S[1:0] SPI_S[1:0] LIN_S[1:0]
    if (mux_group == 0)
    {
      // S1_S = 0,0
      // 串口1 通道1
      P_SW1 = 0x00; // P3.0 P3.1
    }
    else if (mux_group == 1)
    {
      // S1_S = 0,1
      // 串口1 通道2
      P_SW1 = 0x40; // P3.6 P3.7
    }
    else if (mux_group == 2)
    {
      // S1_S = 1,0
      // 串口1 通道3
      P_SW1 = 0x80; // P1.6 P1.7
    }
    else if (mux_group == 3)
    {
      // S1_S = 1,1
      // 串口1 通道4
      P_SW1 = 0xC0; // P4.3 P4.4
    }
  }
  else if (uart_id == 2)
  {
    if (mux_group == 0)
    {
      // 串口2 通道1
      S2_S = 0; // P1.0 P1.1
    }
    else if (mux_group == 1)
    {
      // 串口2 通道2
      S2_S = 1; // P4.6 P4.7
    }
  }
  else if (uart_id == 3)
  {
    if (mux_group == 0)
    {
      // 串口3 通道1
      S3_S = 0; // P0.0 P0.1
    }
    else if (mux_group == 1)
    {
      // 串口3 通道2
      S3_S = 1; // P5.0 P5.1
    }
  }
  else if (uart_id == 4)
  {
    if (mux_group == 0)
    {
      // 串口4 通道1
      S4_S = 0; // P0.2 P0.3
    }
    else if (mux_group == 1)
    {
      // 串口4 通道2
      S4_S = 1; // P5.2 P5.3
    }
  }
}

// ---- DMA发送启动分派 (length = tx_len) ----
void uartx_send_dma(uint8 uart_id, uint8 xdata *buf, uint8 length)
{
  /* 各UART的DMA地址已绑定各自 sendBuffer; 这里把帧拷进去再启动.
     注: 现有 UARTx_Send_DMA_Config 用固定 UartN_sendBuffer 作DMA源,
     故先拷帧到对应缓冲. 缓冲长度 Uart_SendBufferSize=32 够放 REQ_MAX. */
  if (uart_id == 1)
  {
    DMA_UR1T_CFG = 0x80;                       // bit7 1:Enable Interrupt
    DMA_UR1T_STA = 0x00;                       // UART1_DMA状态寄存器 bit1 1:UR1TIF 清除中断标志
    DMA_UR1T_AMT = length - 1;                 // 设置传输总字节数(低8位)：n+1
    DMA_UR1T_AMTH = 0x00;                      // 设置传输总字节数(高8位)：n+1
    DMA_UR1T_TXAH = (uint8)((uint16)buf >> 8); // 缓冲区地址
    DMA_UR1T_TXAL = (uint8)((uint16)buf);
    DMA_UR1T_CR = 0xc0; // UR1T_DMA控制寄存器 bit7 1:使能 UART1_DMA, bit6 1:开始 UART1_DMA 自动发送
  }
  else if (uart_id == 2)
  {
    DMA_UR2T_CFG = 0x80;                       // bit7 1:Enable Interrupt
    DMA_UR2T_STA = 0x00;                       // UART2_DMA状态寄存器 bit1 1:UR2TIF 清除中断标志
    DMA_UR2T_AMT = length - 1;                 // 设置传输总字节数(低8位)：n+1
    DMA_UR2T_AMTH = 0x00;                      // 设置传输总字节数(高8位)：n+1
    DMA_UR2T_TXAH = (uint8)((uint16)buf >> 8); // 缓冲区地址
    DMA_UR2T_TXAL = (uint8)((uint16)buf);
    DMA_UR2T_CR = 0xc0; // UR2T_DMA控制寄存器 bit7 1:使能 UART2_DMA, bit6 1:开始 UART2_DMA 自动发送
  }
  else if (uart_id == 3)
  {
    DMA_UR3T_CFG = 0x80;                       // bit7 1:Enable Interrupt
    DMA_UR3T_STA = 0x00;                       // UART3_DMA状态寄存器 bit1 1:UR3TIF 清除中断标志
    DMA_UR3T_AMT = length - 1;                 // 设置传输总字节数(低8位)：n+1
    DMA_UR3T_AMTH = 0x00;                      // 设置传输总字节数(高8位)：n+1
    DMA_UR3T_TXAH = (uint8)((uint16)buf >> 8); // 缓冲区地址
    DMA_UR3T_TXAL = (uint8)((uint16)buf);
    DMA_UR3T_CR = 0xc0; // UR3T_DMA控制寄存器 bit7 1:使能 UART3_DMA, bit6 1:开始 UART3_DMA 自动发送
  }
  else if (uart_id == 4)
  {
    DMA_UR4T_CFG = 0x80;                       // bit7 1:Enable Interrupt
    DMA_UR4T_STA = 0x00;                       // UART4_DMA状态寄存器 bit1 1:UR4TIF 清除中断标志
    DMA_UR4T_AMT = length - 1;                 // 设置传输总字节数(低8位)：n+1
    DMA_UR4T_AMTH = 0x00;                      // 设置传输总字节数(高8位)：n+1
    DMA_UR4T_TXAH = (uint8)((uint16)buf >> 8); // 缓冲区地址
    DMA_UR4T_TXAL = (uint8)((uint16)buf);
    DMA_UR4T_CR = 0xc0; // UR4T_DMA控制寄存器 bit7 1:使能 UART4_DMA, bit6 1:开始 UART4_DMA 自动发送
  }
}

void uartx_receive_dma(uint8 uart_id, uint8 xdata *buf, uint8 length)
{
  if (uart_id == 1)
  {
    DMA_UR1R_CFG = 0x80;                       // bit7 1:Enable Interrupt
    DMA_UR1R_STA = 0x00;                       // 状态: bit0 接收完成(清), bit2 数据覆盖
    DMA_UR1R_AMT = length - 1;                 // 设置传输总字节数(低8位)：n+1
    DMA_UR1R_AMTH = 0x00;                      // 设置传输总字节数(高8位)：n+1
    DMA_UR1R_RXAH = (uint8)((uint16)buf >> 8); // 缓冲区地址
    DMA_UR1R_RXAL = (uint8)((uint16)buf);
    DMA_UR1R_CR = 0xa1; // bit7 1:使能 UART1_DMA, bit5 1:开始 UART1_DMA 自动接收, bit0 1:清除 FIFO
    // DMA_UR1R_DONE // 当前传输完成字节数
  }
  else if (uart_id == 2)
  {
    DMA_UR2R_CFG = 0x80;                       // bit7 1:Enable Interrupt
    DMA_UR2R_STA = 0x00;                       // 状态: bit0 接收完成(清), bit2 数据覆盖
    DMA_UR2R_AMT = length - 1;                 // 设置传输总字节数(低8位)：n+1
    DMA_UR2R_AMTH = 0x00;                      // 设置传输总字节数(高8位)：n+1
    DMA_UR2R_RXAH = (uint8)((uint16)buf >> 8); // 缓冲区地址
    DMA_UR2R_RXAL = (uint8)((uint16)buf);
    DMA_UR2R_CR = 0xa1; // bit7 1:使能 UART2_DMA, bit5 1:开始 UART2_DMA 自动接收, bit0 1:清除 FIFO
  }
  else if (uart_id == 3)
  {
    DMA_UR3R_CFG = 0x80;                       // bit7 1:Enable Interrupt
    DMA_UR3R_STA = 0x00;                       // 状态: bit0 接收完成(清), bit2 数据覆盖
    DMA_UR3R_AMT = length - 1;                 // 设置传输总字节数(低8位)：n+1
    DMA_UR3R_AMTH = 0x00;                      // 设置传输总字节数(高8位)：n+1
    DMA_UR3R_RXAH = (uint8)((uint16)buf >> 8); // 缓冲区地址
    DMA_UR3R_RXAL = (uint8)((uint16)buf);
    DMA_UR3R_CR = 0xa1; // bit7 1:使能 UART3_DMA, bit5 1:开始 UART3_DMA 自动接收, bit0 1:清除 FIFO
  }
  else if (uart_id == 4)
  {
    DMA_UR4R_CFG = 0x80;                       // bit7 1:Enable Interrupt
    DMA_UR4R_STA = 0x00;                       // 状态: bit0 接收完成(清), bit2 数据覆盖
    DMA_UR4R_AMT = length - 1;                 // 设置传输总字节数(低8位)：n+1
    DMA_UR4R_AMTH = 0x00;                      // 设置传输总字节数(高8位)：n+1
    DMA_UR4R_RXAH = (uint8)((uint16)buf >> 8); // 缓冲区地址
    DMA_UR4R_RXAL = (uint8)((uint16)buf);
    DMA_UR4R_CR = 0xa1; // bit7 1:使能 UART4_DMA, bit5 1:开始 UART4_DMA 自动接收, bit0 1:清除 FIFO
  }
}

// ---- 停止 UART 接收 DMA (收齐/超时后调用, 防止继续捕获下一通道字节) ----
// 关 DMA RX 使能 + 清状态标志 + 关 DMA-done 中断. 与 uartx_receive_dma 配对.
void uartx_receive_dma_stop(uint8 uart_id)
{
  if (uart_id == 1)
  {
    DMA_UR1R_CR = 0x00;  // bit7 0:关 UART1_DMA接收
    DMA_UR1R_STA = 0x00; // 清完成/覆盖标志
    DMA_UR1R_CFG = 0x00; // 关 DMA-done 中断
  }
  else if (uart_id == 2)
  {
    DMA_UR2R_CR = 0x00;
    DMA_UR2R_STA = 0x00;
    DMA_UR2R_CFG = 0x00;
  }
  else if (uart_id == 3)
  {
    DMA_UR3R_CR = 0x00;
    DMA_UR3R_STA = 0x00;
    DMA_UR3R_CFG = 0x00;
  }
  else if (uart_id == 4)
  {
    DMA_UR4R_CR = 0x00;
    DMA_UR4R_STA = 0x00;
    DMA_UR4R_CFG = 0x00;
  }
}

// ---- TX/RX 引脚定位 (单线半双工物理层) ----
// 每个逻辑通道的 TX 引脚, 按 (uart_id, mux_group) 索引.
// port 编码: 0=P0 1=P1 2=P2 3=P3 4=P4 5=P5; bit 为该端口位号.
// 引脚来源见 UARTx_channel 注释 (注释里两引脚为 RX, TX).
struct UartPin
{
  uint8 port;
  uint8 pin;
};
// 索引: [uart_id-1][mux_group]; 注释里引脚顺序为 RX, TX
code struct UartPin rx_pin_tab[4][4] = {
    /* UART1 (4 组复用) */ {{3, 0}, {3, 6}, {1, 6}, {4, 3}},
    /* UART2 (2 组, 后2项未用) */ {{1, 0}, {4, 6}, {0, 0}, {0, 0}},
    /* UART3 (2 组) */ {{0, 0}, {5, 0}, {0, 0}, {0, 0}},
    /* UART4 (2 组) */ {{0, 2}, {5, 2}, {0, 0}, {0, 0}},
};
code struct UartPin tx_pin_tab[4][4] = {
    /* UART1 (4 组复用) */ {{3, 1}, {3, 7}, {1, 7}, {4, 4}},
    /* UART2 (2 组, 后2项未用) */ {{1, 1}, {4, 7}, {0, 0}, {0, 0}},
    /* UART3 (2 组) */ {{0, 1}, {5, 1}, {0, 0}, {0, 0}},
    /* UART4 (2 组) */ {{0, 3}, {5, 3}, {0, 0}, {0, 0}},
};

// ---- 对指定端口位做 RMW: M0=0,M1=1 (高阻输入) + 上拉 + 锁存器=1 ----
// STC32G 端口模式寄存器是 SFR (固定地址, 不能间接寻址), 故按 port 分派.
static void pin_highz_pullup(uint8 port, uint8 mask)
{
  switch (port)
  {
  case 0:
    P0M0 &= ~mask;
    P0M1 |= mask;
    P0PU |= mask;
    P0 |= mask;
    break;
  case 1:
    P1M0 &= ~mask;
    P1M1 |= mask;
    P1PU |= mask;
    P1 |= mask;
    break;
  case 2:
    P2M0 &= ~mask;
    P2M1 |= mask;
    P2PU |= mask;
    P2 |= mask;
    break;
  case 3:
    P3M0 &= ~mask;
    P3M1 |= mask;
    P3PU |= mask;
    P3 |= mask;
    break;
  case 4:
    P4M0 &= ~mask;
    P4M1 |= mask;
    P4PU |= mask;
    P4 |= mask;
    break;
  case 5:
    P5M0 &= ~mask;
    P5M1 |= mask;
    P5PU |= mask;
    P5 |= mask;
    break;
  default:
    break;
  }
}

// ---- 对指定端口位做 RMW: M0=0,M1=1 (高阻输入) + 锁存器=1, 不开上拉 ----
// 单线半双工: TX 引脚高阻态不开上拉 (某些小板串口加上拉通信失败); RX 用 pin_quasi 准双向口(不开4K上拉).
static void pin_highz_nopullup(uint8 port, uint8 mask)
{
  switch (port)
  {
  case 0:
    P0M0 &= ~mask;
    P0M1 |= mask;
    P0 |= mask;
    break;
  case 1:
    P1M0 &= ~mask;
    P1M1 |= mask;
    P1 |= mask;
    break;
  case 2:
    P2M0 &= ~mask;
    P2M1 |= mask;
    P2 |= mask;
    break;
  case 3:
    P3M0 &= ~mask;
    P3M1 |= mask;
    P3 |= mask;
    break;
  case 4:
    P4M0 &= ~mask;
    P4M1 |= mask;
    P4 |= mask;
    break;
  case 5:
    P5M0 &= ~mask;
    P5M1 |= mask;
    P5 |= mask;
    break;
  default:
    break;
  }
}

// ---- 对指定端口位做 RMW: M0=0,M1=0 (准双向口) + 锁存器=1, 不开 PxPU 上拉 ----
// 单线半双工: 所有引脚统一准双向 (idle 弱上拉维持高, 发送时 UART 硬件驱动), 不切推挽, 不开 PxPU.
// 准双向口输出高=内部弱上拉, 输出低=强下拉; 锁存器=1 让 idle 输出高.
static void pin_quasi(uint8 port, uint8 mask)
{
  switch (port)
  {
  case 0:
    P0M0 &= ~mask;
    P0M1 &= ~mask;
    P0 |= mask;
    P0PU &= ~mask;
    break;
  case 1:
    P1M0 &= ~mask;
    P1M1 &= ~mask;
    P1 |= mask;
    P1PU &= ~mask;
    break;
  case 2:
    P2M0 &= ~mask;
    P2M1 &= ~mask;
    P2 |= mask;
    P2PU &= ~mask;
    break;
  case 3:
    P3M0 &= ~mask;
    P3M1 &= ~mask;
    P3 |= mask;
    P3PU &= ~mask;
    break;
  case 4:
    P4M0 &= ~mask;
    P4M1 &= ~mask;
    P4 |= mask;
    P4PU &= ~mask;
    break;
  case 5:
    P5M0 &= ~mask;
    P5M1 &= ~mask;
    P5 |= mask;
    P5PU &= ~mask;
    break;
  default:
    break;
  }
}

// ---- 对指定端口位做 RMW: M0=1,M1=0 (推挽输出) + 锁存器=1 ----
// 单线发送前把 TX 切推挽强驱动; 锁存器=1 使推挽默认输出高 (=idle, 不产生伪起始位).
static void pin_pushpull_high(uint8 port, uint8 mask)
{
  switch (port)
  {
  case 0:
    P0 |= mask;
    P0M1 &= ~mask;
    P0M0 |= mask;
    break;
  case 1:
    P1 |= mask;
    P1M1 &= ~mask;
    P1M0 |= mask;
    break;
  case 2:
    P2 |= mask;
    P2M1 &= ~mask;
    P2M0 |= mask;
    break;
  case 3:
    P3 |= mask;
    P3M1 &= ~mask;
    P3M0 |= mask;
    break;
  case 4:
    P4 |= mask;
    P4M1 &= ~mask;
    P4M0 |= mask;
    break;
  case 5:
    P5 |= mask;
    P5M1 &= ~mask;
    P5M0 |= mask;
    break;
  default:
    break;
  }
}

// ---- 推挽输出 + 锁存器=0 (默认低): 缓冲器输出 init 用 (pin_pushpull_high 是推挽+高) ----
static void pin_pushpull_low(uint8 port, uint8 mask)
{
  switch (port)
  {
  case 0:
    P0 &= ~mask;
    P0M1 &= ~mask;
    P0M0 |= mask;
    break;
  case 1:
    P1 &= ~mask;
    P1M1 &= ~mask;
    P1M0 |= mask;
    break;
  case 2:
    P2 &= ~mask;
    P2M1 &= ~mask;
    P2M0 |= mask;
    break;
  case 3:
    P3 &= ~mask;
    P3M1 &= ~mask;
    P3M0 |= mask;
    break;
  case 4:
    P4 &= ~mask;
    P4M1 &= ~mask;
    P4M0 |= mask;
    break;
  case 5:
    P5 &= ~mask;
    P5M1 &= ~mask;
    P5M0 |= mask;
    break;
  default:
    break;
  }
}

// ---- 按 (port, bit) 读引脚电平 (0/1): 本地节点读 INPUT / 缓冲器读输入 ----
static uint8 pin_read_bit(uint8 port, uint8 bit1)
{
  uint8 mask = 1 << bit1;
  switch (port)
  {
  case 0:
    return (P0 & mask) ? 1 : 0;
  case 1:
    return (P1 & mask) ? 1 : 0;
  case 2:
    return (P2 & mask) ? 1 : 0;
  case 3:
    return (P3 & mask) ? 1 : 0;
  case 4:
    return (P4 & mask) ? 1 : 0;
  case 5:
    return (P5 & mask) ? 1 : 0;
  default:
    return 0;
  }
}

// ---- 按 (port, bit) 写引脚电平: 本地节点写输出 / 缓冲器写输出 ----
static void pin_write_bit(uint8 port, uint8 bit1, uint8 val)
{
  uint8 mask = 1 << bit1;
  switch (port)
  {
  case 0:
    if (val)
      P0 |= mask;
    else
      P0 &= ~mask;
    break;
  case 1:
    if (val)
      P1 |= mask;
    else
      P1 &= ~mask;
    break;
  case 2:
    if (val)
      P2 |= mask;
    else
      P2 &= ~mask;
    break;
  case 3:
    if (val)
      P3 |= mask;
    else
      P3 &= ~mask;
    break;
  case 4:
    if (val)
      P4 |= mask;
    else
      P4 &= ~mask;
    break;
  case 5:
    if (val)
      P5 |= mask;
    else
      P5 &= ~mask;
    break;
  default:
    break;
  }
}

// ---- 按 (port, bit) 开关 PxPU 上拉 (不改模式, 模式由 direction 管): 本地风扇上拉 ----
static void pin_set_pullup(uint8 port, uint8 bit1, uint8 on)
{
  uint8 mask = 1 << bit1;
  switch (port)
  {
  case 0:
    if (on)
      P0PU |= mask;
    else
      P0PU &= ~mask;
    break;
  case 1:
    if (on)
      P1PU |= mask;
    else
      P1PU &= ~mask;
    break;
  case 2:
    if (on)
      P2PU |= mask;
    else
      P2PU &= ~mask;
    break;
  case 3:
    if (on)
      P3PU |= mask;
    else
      P3PU &= ~mask;
    break;
  case 4:
    if (on)
      P4PU |= mask;
    else
      P4PU &= ~mask;
    break;
  case 5:
    if (on)
      P5PU |= mask;
    else
      P5PU &= ~mask;
    break;
  default:
    break;
  }
}

// ---- 按 (port, bit) 开关 PxPD 下拉 (不改模式/上拉, 模式由 direction 管): 缓冲器输入下拉 ----
// PxPD 为 far 扩展SFR (0x7efe40+, 与 PxPU 对称; EAXFR 已在 setup 经 rcclock_set_irc 全局打开, 无需手动).
// 仅覆盖 P0-P5 (与本仓 pin_* 其余函数一致; P6/P7 未被任何引脚表使用).
static void pin_set_pulldown(uint8 port, uint8 bit1, uint8 on)
{
  uint8 mask = 1 << bit1;
  switch (port)
  {
  case 0:
    if (on)
      P0PD |= mask;
    else
      P0PD &= ~mask;
    break;
  case 1:
    if (on)
      P1PD |= mask;
    else
      P1PD &= ~mask;
    break;
  case 2:
    if (on)
      P2PD |= mask;
    else
      P2PD &= ~mask;
    break;
  case 3:
    if (on)
      P3PD |= mask;
    else
      P3PD &= ~mask;
    break;
  case 4:
    if (on)
      P4PD |= mask;
    else
      P4PD &= ~mask;
    break;
  case 5:
    if (on)
      P5PD |= mask;
    else
      P5PD &= ~mask;
    break;
  default:
    break;
  }
}

// ---- TX切推挽 (单线半双工: 发送前强驱动, 压过总线串联电阻) ----
void uartx_tx_pushpull(uint8 uart_id, uint8 mux_group)
{
  uint8 port, pin_num, mask;
  if (uart_id < 1 || uart_id > 4)
    return;
  if (uart_id == 1 && mux_group > 3)
    return;
  if (uart_id >= 2 && mux_group > 1)
    return;
  port = tx_pin_tab[uart_id - 1][mux_group].port;
  pin_num = tx_pin_tab[uart_id - 1][mux_group].pin;
  if (port > 5)
    return;
  mask = 1 << pin_num;
  pin_pushpull_high(port, mask);
}

// ---- RX 准双向口(不开内部4K上拉), TX 高阻不上拉 (idle态, 切到新通道复用组后调用) ----
// 单线半双工: RX 准双向口维持 idle 高 (内部弱上拉, 不开 PxPU 4K上拉); TX 高阻不上拉; 发送时 TX 切推挽.
void uartx_pins_idle(uint8 uart_id, uint8 mux_group)
{
  uint8 port, pin_num, mask;
  if (uart_id < 1 || uart_id > 4)
    return;
  if (uart_id == 1 && mux_group > 3)
    return;
  if (uart_id >= 2 && mux_group > 1)
    return;
  /* RX 准双向口 (M1=0,M0=0, 内部弱上拉维持idle高), 不开 PxPU 4K上拉 */
  port = rx_pin_tab[uart_id - 1][mux_group].port;
  pin_num = rx_pin_tab[uart_id - 1][mux_group].pin;
  if (port <= 5)
  {
    mask = 1 << pin_num;
    pin_quasi(port, mask);
  }
  /* TX 高阻 (不开上拉) */
  port = tx_pin_tab[uart_id - 1][mux_group].port;
  pin_num = tx_pin_tab[uart_id - 1][mux_group].pin;
  if (port <= 5)
  {
    mask = 1 << pin_num;
    pin_highz_nopullup(port, mask);
  }
}

// ---- TX切高阻 (不开上拉) (单线半双工: 发完转收) ----
// M1=1, M0=0 = 高阻输入; 不开 PxPU (总线串联电阻+上拉分压致电平识别问题); 锁存器=1.
void uartx_tx_highz(uint8 uart_id, uint8 mux_group)
{
  uint8 port, pin_num, mask;
  if (uart_id < 1 || uart_id > 4)
    return;
  if (uart_id == 1 && mux_group > 3)
    return;
  if (uart_id >= 2 && mux_group > 1)
    return;
  port = tx_pin_tab[uart_id - 1][mux_group].port;
  pin_num = tx_pin_tab[uart_id - 1][mux_group].pin;
  if (port > 5)
    return;
  mask = 1 << pin_num;
  pin_highz_nopullup(port, mask);
}

// ---- 清UART收发标志 / 准备接收应答 ----
// 单线发送时 RX 会听到自己的 TX (RI悬置), DMA发送结束TI也可能悬置;
// 发完进入RX前清 TI/RI/SBUF, 避免随后开RX中断(ES=1)时悬置标志立即触发一次空ISR.
void uartx_clear_rx(uint8 uart_id)
{
  if (uart_id == 1)
  {
    TI = 0;     /* 清 SCON.1 串口1发送标志 (DMA发完悬置) */
    RI = 0;     /* 清 SCON.0 串口1接收标志 (清RX回声) */
    (void)SBUF; /* 读 SBUF 清硬件接收缓冲 */
  }
  else if (uart_id == 2)
  {
    S2CON &= ~0x03; /* 清 S2TI/S2RI (bit1/bit0) */
    (void)S2BUF;
  }
  else if (uart_id == 3)
  {
    S3CON &= ~0x03; /* 清 S3TI/S3RI */
    (void)S3BUF;
  }
  else if (uart_id == 4)
  {
    S4CON &= ~0x03; /* 清 S4TI/S4RI */
    (void)S4BUF;
  }
}

// 各硬件UART挂的物理线: UART1: P1,P2,P6,P10; UART2: P5,P7; UART3: P3,P9; UART4: P4,P8
// (channel_mux 按线号给出 UART 与引脚复用组). 逻辑通道走哪根线由 ch_line[] 决定
// (V1.8.0 路由表, 上电恒等), 故不再用固定的"每 UART 通道列表", pick_next_enabled 按
// ch_line[] 现查.

// ---- 选下一个可轮询的逻辑通道 (在使用某硬件UART各线的通道间轮转) ----
// 返回通道号; 若本UART无可轮询通道, 返回 0xFF.
// hint = 上次服务的通道号; 从其下一个起按通道号轮转 (round-robin).
// hint=0 (初始) -> 从 P1 起. 可轮询条件: 已使能 + 是其所在线的占用者 (line_owner,
// 被别的逻辑通道路由接管的线不再收发) + 该线未挂起 + 该线属本硬件UART.
uint8 pick_next_enabled(uint8 uart_idx, uint8 hint)
{
  uint8 ch, k, line;
  /* k = 1..NUM_CHANNELS: 依次考察 hint 之后的 10 个通道号, 最后一轮 (k=NUM_CHANNELS)
     绕回 hint 自身. 本串口只有 hint 一个可轮询通道时必须能再选它 -- 循环若在
     k<NUM_CHANNELS 结束则永远跳过 hint, 单通道串口发完一帧后再无轮询
     (V1.8.0/V1.8.1 实机: 空坞 P4/P5 发包=1 后停摆, 攒不满失联判定). */
  for (k = 1; k <= NUM_CHANNELS; k++)
  {
    ch = (uint8)(hint + k);
    if (ch >= NUM_CHANNELS)
      ch -= NUM_CHANNELS;
    if (ch == LOCAL_CH)
      continue; /* P0 本地节点不经 UART */
    line = ch_line[ch];
    if (channels[ch].enabled && line_owner[line] == ch
        && !(ch_suspend & (1u << line))
        /* uart_idx = hw_uarts[] 下标 0..3 (0=UART1); channel_mux[].uart_id = 1..4
           (见上表), 须 +1 再比较. V1.8.0 直接比较二者: 0 号状态机选不出通道,
           1..3 号状态机选中 UART1 的通道却等自己串口的完成事件, 事务无法完成
           -> 实际没有任何通道被轮询. */
        && channel_mux[line].uart_id == (uint8)(uart_idx + 1))
      return ch;
  }
  return 0xFF;
}

// ---- 启动某硬件UART的下一使能通道 ----
void uart_start_channel(uint8 uart_idx)
{
  struct HwUart *u = &hw_uarts[uart_idx];
  uint8 line;
  uint8 ch = pick_next_enabled(uart_idx, u->next_logical);
  if (ch == 0xFF)
  {
    /* 本UART无使能通道: 周期后再查 */
    u->gap_pending = 1;
    u->next_ch_due_us = micros() + POLL_PERIOD_US;
    return;
  }
  u->cur_logical = ch;
  line = ch_line[ch]; /* 本事务使用的物理线 (发起时定下, 收尾沿用同一根) */
  /* 发包总量 +1 (保 bit31 断链标志): bits0-30 累计本通道主控发出的请求帧数 */
  ch_tx_total[ch] = (ch_tx_total[ch] & 0x80000000UL) | (((ch_tx_total[ch] & 0x7FFFFFFFUL) + 1UL) & 0x7FFFFFFFUL);
  /* next_logical = 刚服务的通道号, 供 pick_next_enabled 下次从其后一个起轮转 */
  u->next_logical = ch;
  /* 切引脚复用 (按该逻辑通道当前使用的物理线; 换线不会发生在本通道有帧在途时,
     见 ch_route_task) */
  uartx_channel(channel_mux[line].uart_id, channel_mux[line].mux_group);
  /* 该复用组 RX 准双向口(不开4K上拉) / TX 高阻不上拉 (idle态), 确保单线总线空闲为高 */
  uartx_pins_idle(channel_mux[line].uart_id, channel_mux[line].mux_group);
  /* 组帧 */
  u->tx_len = build_req_frame(tx_bufs[uart_idx], ch);
  /* 发送时即预定应答总长 (小板应答 TYPE==请求 TYPE; POLL 的 ADC 个数在 POLL 触发时已同步,
     故 compute_rsp_total 与小板实发严格相等, 含 POLL 末尾 +2 诊断字节). DMA 武装此长度,
     DMA-done 即收齐, 无需收到 TYPE 再修正. */
  u->rx_total = compute_rsp_total(tx_bufs[uart_idx][2], ch);
  if (u->rx_total < 4)
    u->rx_total = 4;
  if (u->rx_total > RSP_MAX)
    u->rx_total = RSP_MAX;
  /* 单线半双工: 发送前把 TX 切推挽强驱动 (锁存器=1, 推挽默认输出高=idle) */
  uartx_tx_pushpull(channel_mux[line].uart_id, channel_mux[line].mux_group);
  /* 启动DMA发送 (4路可同时, 各自独立硬件). RX DMA 仅在 on_tx_done (发送完成后) 武装,
     发送期间不武装, 故单线回环的 TX 回声不会被 DMA 捕获 (保持DMA发送期间CPU空闲). */
  uartx_send_dma(channel_mux[line].uart_id, tx_bufs[uart_idx], u->tx_len);
  u->state = USTATE_TX_WAIT;
}

void schedule_next_channel(uint8 uart_idx)
{
  struct HwUart *u = &hw_uarts[uart_idx];
  /* 停 DMA 接收: 应答已收齐/超时, 不再接收. 丢弃可能迟到的 DMA-done (超时后 DMA 已停,
     再到的完成事件无意义, 防止污染下一通道). 按该事务发起时的线停 (ch_line 在本通道
     有帧在途期间不变, 见 ch_route_task). */
  uartx_receive_dma_stop(channel_mux[ch_line[u->cur_logical]].uart_id);
  u->events &= ~UEVT_RX_DONE;
  u->state = USTATE_IDLE;
  u->gap_pending = 1;
  u->next_ch_due_us = micros() + 100; /* 100us 停留给引脚复用切换稳定 */
}

void on_tx_done(uint8 uart_idx)
{
  struct HwUart *u = &hw_uarts[uart_idx];
  u->events &= ~UEVT_RX_DONE;
  u->rx_wait_start_us = system_us; /* 记2ms超时起点 */
  u->state = USTATE_RX_WAIT;
  uartx_clear_rx(channel_mux[ch_line[u->cur_logical]].uart_id);
  uartx_tx_highz(channel_mux[ch_line[u->cur_logical]].uart_id, channel_mux[ch_line[u->cur_logical]].mux_group); /* TX切高阻 */
  /* 武装 DMA 接收: uartx_receive_dma 内部清 FIFO (冲掉单线 TX 回声残字节) + 开 DMA-done 中断,
     按发送时预定的 rx_total 武装; 收齐即触发 interrupt 51/53/55/57 -> UEVT_RX_DONE. */
  uartx_receive_dma(channel_mux[ch_line[u->cur_logical]].uart_id, rx_bufs[uart_idx], u->rx_total);
}

void on_rsp_done(uint8 uart_idx)
{
  struct HwUart *u = &hw_uarts[uart_idx];
  /* 幽灵应答过滤 (多热端换接: 工具头触点与停靠坞触点短暂同时接触): 换接期间小板的应答
     会同时出现在两条 UART 线的 RX, 本 UART 的 RX DMA 可能捕获到别的线请求触发的应答.
     应答帧 [A5, TYPE, STATUS, ...] 的 TYPE 必须等于本线刚发的请求 TYPE (tx_buf[2]);
     小板 CRC 错也回显请求 TYPE, 故不等必是幽灵 -> 丢弃不计 miss_count (不是本线的
     小板失联), 计 rx_loss 噪声, 直接调下一通道. 若不查: 幽灵帧清 dirty -> 实际命令
     没送达小板 ("设了没生效"); 或污染 ADC 影子 (错误通道温度). */
  if (rx_bufs[uart_idx][1] != tx_bufs[uart_idx][2])
  {
    if (ch_rx_loss[u->cur_logical] != 0xFFFF)
      ch_rx_loss[u->cur_logical]++;
    schedule_next_channel(uart_idx);
    return;
  }
  if (parse_rsp(rx_bufs[uart_idx], u->rx_total, u->cur_logical))
  {
    struct Channel *c = &channels[u->cur_logical];
    uint8 type = rx_bufs[uart_idx][1];
    uint8 status = rx_bufs[uart_idx][2]; /* bit0=小板报上帧请求CRC错 (未执行) */
    c->miss_count = 0;
    /* 失联恢复全量重同步: 小板可能已丢状态 (复位/长时间掉线期间 dirty 被
       on_rsp_timeout 清过). 修复"关灯命令在失联期丢失, 恢复后 master 影子=off
       但小板仍=on, Klipper 重复 SET_PIN 0 因无变化不触发重发 -> LED 关不掉". */
    if (c->link_lost)
    {
      /* 失联恢复: 强制全量重同步 (DIR/DATA/PULLUP/PWM/ADC/LED). 无 per-pin dirty,
         PWM_CFG/DUTY 帧固定 8 脚 (~22B), 无溢出风险. LED 模式同理: 小板可能断电复位过. */
      c->dirty_mask |= DIRTY_DIR | DIRTY_DATA | DIRTY_PULLUP | DIRTY_PWM_CFG | DIRTY_PWM_DUTY | DIRTY_ADC_EN | DIRTY_LED_CFG;
    }
    c->link_lost = 0;
    /* 链路恢复: 同步清 ch_tx_total bit31 断链镜像 */
    ch_tx_total[u->cur_logical] &= ~0x80000000UL;
    /* STATUS bit0=1: 小板收到请求但CRC错, 没执行 -> 不清dirty, 下轮重发.
       否则 master 误认为成功而清dirty, 实际IO没更新 ("有时打开未打开") */
    if (status & 0x01)
    {
      schedule_next_channel(uart_idx);
      return; /* 不清 dirty, 下次重发 */
    }
    /* 成功才清 dirty (build_req_frame 发后不清, 失败重发直到成功或放弃) */
    if (type == FT_IO_SYNC)
      c->dirty_mask &= ~(DIRTY_DIR | DIRTY_DATA | DIRTY_PULLUP);
    else if (type == FT_PWM_CFG)
      c->dirty_mask &= ~DIRTY_PWM_CFG;
    else if (type == FT_PWM_DUTY)
      c->dirty_mask &= ~DIRTY_PWM_DUTY;
    else if (type == FT_ADC_CFG)
      c->dirty_mask &= ~DIRTY_ADC_EN;
    else if (type == FT_LED_CFG)
      c->dirty_mask &= ~DIRTY_LED_CFG;
    else if (type == FT_STATS_CLEAR)
    {
      c->dirty_mask &= ~DIRTY_STATS_CLEAR;
      /* 防 force_poll 抢先发过 FT_POLL 带回旧快照: 清掉, 下轮 POLL 回小板清零后的值 */
      ch_tx_loss[u->cur_logical] = 0;
    }
  }
  else
  {
    /* 应答 CRC 错 (小板->主机丢包): DMA 收齐 rx_total 字节但帧损坏. 16位饱和不回绕. */
    if (ch_rx_loss[u->cur_logical] != 0xFFFF)
      ch_rx_loss[u->cur_logical]++;
  }
  schedule_next_channel(uart_idx);
}

void on_rsp_timeout(uint8 uart_idx)
{
  struct HwUart *u = &hw_uarts[uart_idx];
  struct Channel *c = &channels[u->cur_logical];
  /* 应答超时 (小板->主机丢包): DMA 未在窗口内收齐 rx_total. 16位饱和不回绕. */
  if (ch_rx_loss[u->cur_logical] != 0xFFFF)
    ch_rx_loss[u->cur_logical]++;
  if (++c->miss_count >= LINK_LOST_THRES)
  {
    c->link_lost = 1;
    /* 同步置 ch_tx_total bit31 断链镜像 (与 STATUS_LINK_LOST 同源) */
    ch_tx_total[u->cur_logical] |= 0x80000000UL;
    /* V1.8.0: 不再清 REG_INPUT 影子. 每个寄存器块只属于一块小板 (逻辑通道路由表),
       失联期间保留末次值供主机沿用; 是否可信由 STATUS bit0 表达. */
    /* 失联放弃重发原帧, 改标 DIRTY_ADC_EN 让 build_req_frame 发 ADC_CFG (固定 4 字节短应答) 探测恢复.
       绝不能清 dirty=0 发 FT_POLL: FT_POLL 应答长度按 master 的 REG_ADC_EN 影子算 (8+2k 字节),
       而小板断电复位后 adc_en=0 只回 8 字节, DMA 收不满 rx_total 永远 timeout -> link_lost 无法清除
       ("断连重连温度不恢复, 需设目标才行" 根因: 设目标->DIRTY_DATA->IO_SYNC 短帧恰好绕过此死锁能恢复).
       ADC_CFG 应答长度固定不依赖 adc_en, 复位后小板也能应答; 恢复后 on_rsp_done 检测 link_lost
       标全量 dirty 重同步 (含 DIRTY_ADC_EN 重配小板 adc_en, 之后 FT_POLL 长度恢复匹配). */
    c->dirty_mask = DIRTY_ADC_EN | (c->dirty_mask & DIRTY_STATS_CLEAR); /* 保留重启清统计 pending: 失联放弃其他重发, 但小板回来后仍须清 (旧累计值跨失联残留); STATS_CLEAR 4B 短帧本身可作探活帧 */
  }
  schedule_next_channel(uart_idx);
}

// ---- 主循环: 4路UART状态机推进 ----
void uart_poll_task(void)
{
  uint8 i;
  uint32 now = micros();
  struct HwUart *u;
  for (i = 0; i < NUM_HW_UARTS; i++)
  {
    u = &hw_uarts[i];
    /* DMA 收齐由 interrupt 51/53/55/57 置 UEVT_RX_DONE; rx_total 已在发送时预定. */
    switch (u->state)
    {
    case USTATE_IDLE:
      if (u->gap_pending && ((uint32)(now - u->next_ch_due_us) < 0x80000000))
      {
        u->gap_pending = 0;
        uart_start_channel(i);
      }
      break;
    case USTATE_TX_WAIT:
      if (u->events & UEVT_TX_DONE)
      {
        u->events &= ~UEVT_TX_DONE;
        on_tx_done(i);
      }
      break;
    case USTATE_RX_WAIT:
      /* DMA-done 中断置 UEVT_RX_DONE -> 收齐处理; 否则 2ms 超时判失联. */
      if (u->events & UEVT_RX_DONE)
      {
        u->events &= ~UEVT_RX_DONE;
        on_rsp_done(i);
      }
      else if ((uint32)(now - u->rx_wait_start_us) >= RX_TIMEOUT_US)
      {
        on_rsp_timeout(i);
      }
      break;
    }
  }
}

// ---- 启动所有有使能通道的硬件UART轮询链 ----
void uart_start_all(void)
{
  uint8 i;
  for (i = 0; i < NUM_HW_UARTS; i++)
  {
    hw_uarts[i].state = USTATE_IDLE;
    hw_uarts[i].gap_pending = 1;
    hw_uarts[i].next_ch_due_us = micros() + CHANNEL_GAP_US;
    hw_uarts[i].next_logical = 0;
  }
}

// ---- SPI链路掉线看门狗 ----
// 长时间无SPI事务(主机失联) -> 所有通道DATA清零(加热器关断) + 标脏转发.
// 保护MCU<->STC32G链路掉线场景 (主机侧看门狗/ADC范围检查保护不到这层).
// V1.4.2: 置脏改为无条件 (原仅影子!=0才标脏) -- 主机死在"末次 OFF 帧丢失"态时
// (影子已 0 而小板 bit=1, 正是 klippy(63)(66).log T4 热失控的卡死态), 原 !=0 门
// 把清零转发同样吞掉, 唯一剩保是小板 300°C 超温联锁. 现每 2s 对全部已用通道重推
// DATA=0 (含失联通道: FT_IO_SYNC 应答固定 6B 不依赖 adc_en, 可兼作探活帧, 恢复
// 即送达; 后续 DIRTY_ADC_EN 探活流程不受影响). 正常运行时主机心跳 1s 刷新
// last_spi_us, 本看门狗不触发, 无额外流量.
#define SPI_WATCHDOG_US 2000000 // 2s 无SPI事务视为链路掉线
void spi_watchdog_check(void)
{
  uint8 ch;
  uint32 now = system_us;
  if ((uint32)(now - last_spi_us) >= SPI_WATCHDOG_US)
  {
    for (ch = 0; ch < NUM_CHANNELS; ch++)
    {
      if (!channels[ch].enabled)
        continue;
      // STC32G 本地P0口用于板载LED/通信自检, 不参与安全关断.
      // 否则 Klipper 空闲超过2s 会把 P0.1 自动清零, 看起来像LED控制无效.
      if (ch == LOCAL_CH)
        continue;
      if (channels[ch].regs[REG_DATA] != 0)
      {
        channels[ch].regs[REG_DATA] = 0;       // 关断所有输出
      }
      // V1.4.2: 无条件标脏 -- 影子==0 但小板仍卡 1 的丢帧态也强制重推清零
      channels[ch].dirty_mask |= DIRTY_DATA;
    }
    last_spi_us = now; // 避免反复触发
  }
}

// ---- SPI 事务状态机超时复位 (支持主机热重启) ----
// 背景: spi_xact_phase 跟踪多字节 SPI 事务(写4/读6字节)进度, 正常走完回0.
//   但若事务被截断在 phase=1..5 的合法中间值 (主机 FIRMWARE_RESTART 复位 MCU
//   时, STM32 SPI 引脚从推挽切到浮空产生毛刺, 或事务进行到一半被打断),
//   phase 永久卡死 -> 下次事务字节错位 -> 全链路读写错乱, 表现为"无法控制",
//   只能断电重启(清 RAM)才能恢复. SSIG=0 模式下 SS 边沿只复位硬件 bit 计数器,
//   不回调软件复位 phase; spi_watchdog_check (2s) 只清 out_data 不动 phase.
// 修复: 主循环检测到 phase!=0 且距上次 SPI 字节超过 SPI_XACT_TIMEOUT_US
//   (远大于单事务 48us@1MHz, 容忍主循环抖动), 强制 phase=0. 下次事务从 CH
//   重新对齐. 热重启场景下 MCU 静默期 >> 2ms, phase 自动归位, 无需断电.
// 竞态: phase 单字节读写原子; 与 SPI_ISR 推进 phase 的最坏竞态是丢一个事务的
//   语义(下次重新对齐), 可接受, 故不加 EA 保护以免拖慢最高优先级 SPI ISR.
#define SPI_XACT_TIMEOUT_US 2000 // 2ms: 远大于单事务~48us, 远小于热重启静默期
void spi_xact_timeout_check(void)
{
  if (spi_xact_phase != 0 &&
      (uint32)(system_us - last_spi_us) >= SPI_XACT_TIMEOUT_US)
  {
    spi_xact_phase = 0;
  }
}

// ---- 逻辑通道路由应用 (REG_DIAG_CH_ROUTE 0x29, 多热端工具切换用) ----
// SPI ISR 只写 ch_route_pending[] + ch_route_dirty (ISR 内不动调度/引脚复用, 时序脆弱);
// 本任务在主循环里逐通道应用.
//  - 该通道正有帧在途 (某硬件 UART 非空闲且 cur_logical 为它): 本轮跳过, 等事务结束.
//    事务收尾 (schedule_next_channel/on_tx_done 停 DMA/切脚) 按发起时的线进行, 换线
//    不能插在中间.
//  - 换线生效: 重建 line_owner; 新线上的小板状态未知 (换接途中可能掉电复位, 也可能
//    保持供电), 一律按失联处理: 标 link_lost + 断链镜像, dirty 只留 ADC_CFG 短帧探活
//    (同 on_rsp_timeout 路径, 规避 FT_POLL 应答长度依赖 adc_en 的问题), 首次成功应答走
//    on_rsp_done 失联恢复路径全量重同步. 这样 STATUS 在真正收到小板应答前一直报失联
//    (主机不会把换线前的链路状态当成换线后的).
//  - REG_INPUT / F0 影子保留末次值: 寄存器块只属于本逻辑通道的小板 (V1.8.0), 主机在
//    STATUS 报失联期间沿用末次值, 不再读到清零产生的全 0 / raw=0.
void ch_route_task(void)
{
  uint8 ch, line, i;
  if (!ch_route_dirty)
    return;
  for (ch = 1; ch < NUM_CHANNELS; ch++)
  {
    if (!(ch_route_dirty & (uint16)(1u << ch)))
      continue;
    for (i = 0; i < NUM_HW_UARTS; i++)
    {
      if (hw_uarts[i].state != USTATE_IDLE && hw_uarts[i].cur_logical == ch)
        break; /* 有帧在途: 下一轮再换线 */
    }
    if (i < NUM_HW_UARTS)
      continue;
    line = ch_route_pending[ch];
    EA = 0;
    ch_route_dirty &= (uint16)~(1u << ch);
    EA = 1;
    if (line == ch_line[ch])
      continue;
    ch_line[ch] = line;
    ch_route_rebuild();
    channels[ch].link_lost = 1;
    channels[ch].miss_count = LINK_LOST_THRES;
    ch_tx_total[ch] |= 0x80000000UL;
    channels[ch].dirty_mask = DIRTY_ADC_EN | (channels[ch].dirty_mask & DIRTY_STATS_CLEAR);
  }
}

// ---- 通道挂起掩码应用 (REG_DIAG_CH_SUSPEND 0x27, 多热端工具切换用) ----
// SPI ISR 只写 ch_suspend_pending + ch_suspend_written (ISR 内不动调度/通道状态,
// 时序脆弱); 本任务在主循环里原子取走新掩码, 与已生效的 ch_suspend 求差分逐位应用.
// 掩码位按物理线号 (V1.8.0): 位 line 作用于当时使用该线的逻辑通道 line_owner[line]
// (逻辑通道路由到公共线后, 挂起公共线即静默该逻辑通道).
//  - 新挂起 (0->1): 立即置失联 + miss_count 饱和 + 断链镜像. pick_next_enabled 已跳过
//    该线, 此状态实际不会再被轮询; 置失联是为了 STATUS 如实上报 (主机读到 link_lost
//    知道挂起生效). 影子 (REG_INPUT / F0) 保留末次值不清零 (V1.8.0; V1.7.1 曾在此清
//    非 PWM 脚 F0, 兜底公共通道寄存器块被多个逻辑通道先后共用时的"跨占用者陈值"
//    -- 2026-11-25 实机 "公共端恒显 148.9°C". 路由表之后寄存器块与小板一一对应,
//    该问题按构造不再发生, 故取消清零以免换接期间读数跳 0).
//  - 恢复 (1->0): miss_count 清零 + 置 DIRTY_ADC_EN 发 ADC_CFG 短帧 (4B 固定应答)
//    探活, 与 on_rsp_timeout 失联恢复同机制: 小板换接触点断电复位后 adc_en=0,
//    长 FT_POLL 应答长度不匹配会死锁, ADC_CFG 短帧必能应答; 应答成功走 on_rsp_done
//    失联恢复路径全量重同步 (小板复位后寄存器全丢, 必须整表重推).
//    link_lost 保持 1, 由首次成功应答自然清除.
// 原子性: pending 是 uint16 (bit10=P10), 8051 16-bit 读非原子, 取走须 EA=0.
void ch_suspend_task(void)
{
  uint16 pending;
  uint8 line, ch;
  if (!ch_suspend_written)
    return;
  EA = 0;
  pending = ch_suspend_pending & 0x07FEu; /* bit0=P0 本地屏蔽 (不经UART) */
  ch_suspend_written = 0;
  EA = 1;
  for (line = 1; line < NUM_CHANNELS; line++)
  {
    uint16 bitv = 1u << line;
    ch = line_owner[line];
    if ((ch_suspend & bitv) == 0 && (pending & bitv))
    {
      /* 0->1 挂起: 立即标失联 (STATUS 如实上报), 影子保留末次值 */
      channels[ch].link_lost = 1;
      channels[ch].miss_count = LINK_LOST_THRES;
      ch_tx_total[ch] |= 0x80000000UL;
    }
    else if ((ch_suspend & bitv) && (pending & bitv) == 0)
    {
      /* 1->0 恢复: ADC_CFG 短帧探活 -> 成功应答走失联恢复全量重同步 */
      channels[ch].miss_count = 0;
      channels[ch].dirty_mask |= DIRTY_ADC_EN;
      /* link_lost 故意保持 1: 首次成功应答时 on_rsp_done 置全量 dirty 并清零 */
    }
  }
  ch_suspend = pending;
}

//========================================================================
// ---------------------- STC32G IO 转发核心  结束-------------------------
//========================================================================

void Uart1_Init(void)
{
  uint16 brt = 65536 - sys_clk / 4 / HW_UART_BRT;
  SCON = 0x50;             // 8位数据,可变波特率
  AUXR |= 0x40;            // 定时器时钟1T模式
  AUXR &= 0xFE;            // 串口1选择定时器1为波特率发生器
  TMOD &= 0x0F;            // 设置定时器模式
  TL1 = brt & 0xFF;        // 设置定时初始值
  TH1 = (brt >> 8) & 0xFF; // 设置定时初始值
  ET1 = 0;                 // 禁止定时器中断
  TR1 = 1;                 // 定时器1开始计时
}

void Uart2_Init(void)
{
  uint16 brt = 65536 - sys_clk / 4 / HW_UART_BRT;
  S2CON = 0x50;            // 8位数据,可变波特率
  AUXR |= 0x04;            // 定时器时钟1T模式
  T2L = brt & 0xFF;        // 设置定时初始值
  T2H = (brt >> 8) & 0xFF; // 设置定时初始值
  AUXR |= 0x10;            // 定时器2开始计时
}

void Uart3_Init(void)
{
  uint16 brt = 65536 - sys_clk / 4 / HW_UART_BRT;
  S3CON = 0x10;            // 8位数据,可变波特率
  S3CON |= 0x40;           // 串口3选择定时器3为波特率发生器
  T4T3M |= 0x02;           // 定时器时钟1T模式
  T3L = brt & 0xFF;        // 设置定时初始值
  T3H = (brt >> 8) & 0xFF; // 设置定时初始值
  T4T3M |= 0x08;           // 定时器3开始计时
}

void Uart4_Init(void)
{
  uint16 brt = 65536 - sys_clk / 4 / HW_UART_BRT;
  S4CON = 0x10;            // 8位数据,可变波特率
  S4CON |= 0x40;           // 串口4选择定时器4为波特率发生器
  T4T3M |= 0x20;           // 定时器时钟1T模式
  T4L = brt & 0xFF;        // 设置定时初始值
  T4H = (brt >> 8) & 0xFF; // 设置定时初始值
  T4T3M |= 0x80;           // 定时器4开始计时
}

// ---- UART DMA 接收完成中断 (interrupt 51/53/55/57, 紧随 TX 的 50/52/54/56) ----
// DMA 按 on_tx_done 武装的 rx_total 收齐即触发 -> 置 UEVT_RX_DONE, 主循环消费.
// (DMA 期间 ES=0, 逐字节 UART 中断 interrupt 4/8/17/18 不再使用, 已删.)
void UART1_Recv_DMA_Interrupt(void) interrupt 51
{
  if (DMA_UR1R_STA & 0x01) /* 接收完成 (STA bit0, 与 TX 的 done 对称) */
  {
    DMA_UR1R_STA &= ~0x01; /* 清完成标志 */
    hw_uarts[0].events |= UEVT_RX_DONE;
  }
  if (DMA_UR1R_STA & 0x02) /* 数据丢弃 */
    DMA_UR1R_STA &= ~0x02;
}
void UART2_Recv_DMA_Interrupt(void) interrupt 53
{
  if (DMA_UR2R_STA & 0x01)
  {
    DMA_UR2R_STA &= ~0x01;
    hw_uarts[1].events |= UEVT_RX_DONE;
  }
  if (DMA_UR2R_STA & 0x02)
    DMA_UR2R_STA &= ~0x02;
}
void UART3_Recv_DMA_Interrupt(void) interrupt 55
{
  if (DMA_UR3R_STA & 0x01)
  {
    DMA_UR3R_STA &= ~0x01;
    hw_uarts[2].events |= UEVT_RX_DONE;
  }
  if (DMA_UR3R_STA & 0x02)
    DMA_UR3R_STA &= ~0x02;
}
void UART4_Recv_DMA_Interrupt(void) interrupt 57
{
  if (DMA_UR4R_STA & 0x01)
  {
    DMA_UR4R_STA &= ~0x01;
    hw_uarts[3].events |= UEVT_RX_DONE;
  }
  if (DMA_UR4R_STA & 0x02)
    DMA_UR4R_STA &= ~0x02;
}

void UART1_Send_DMA_Interrupt(void) interrupt 50
{
  if (DMA_UR1T_STA & 0x01) // 发送完成
  {
    DMA_UR1T_STA &= ~0x01;              // 清除中断标志
    hw_uarts[0].events |= UEVT_TX_DONE; // ★ 只打标记, 主循环消费
  }
  if (DMA_UR1T_STA & 0x04) // 数据覆盖
  {
    DMA_UR1T_STA &= ~0x04; // 清除中断标志
  }
}
void UART2_Send_DMA_Interrupt(void) interrupt 52
{
  if (DMA_UR2T_STA & 0x01) // 发送完成
  {
    DMA_UR2T_STA &= ~0x01; // 清除中断标志
    hw_uarts[1].events |= UEVT_TX_DONE;
  }
  if (DMA_UR2T_STA & 0x04) // 数据覆盖
  {
    DMA_UR2T_STA &= ~0x04; // 清除中断标志
  }
}
void UART3_Send_DMA_Interrupt(void) interrupt 54
{
  if (DMA_UR3T_STA & 0x01) // 发送完成
  {
    DMA_UR3T_STA &= ~0x01; // 清除中断标志
    hw_uarts[2].events |= UEVT_TX_DONE;
  }
  if (DMA_UR3T_STA & 0x04) // 数据覆盖
  {
    DMA_UR3T_STA &= ~0x04; // 清除中断标志
  }
}
void UART4_Send_DMA_Interrupt(void) interrupt 56
{
  if (DMA_UR4T_STA & 0x01) // 发送完成
  {
    DMA_UR4T_STA &= ~0x01; // 清除中断标志
    hw_uarts[3].events |= UEVT_TX_DONE;
  }
  if (DMA_UR4T_STA & 0x04) // 数据覆盖
  {
    DMA_UR4T_STA &= ~0x04; // 清除中断标志
  }
}

/* ======================== SPI 初始化 (从机, Mode 0) ======================= */
uint8 xdata SpiTxBuffer[16] = {0};
uint8 xdata SpiRxBuffer[16] = {0};
void SPI_Init(void)
{
  /* STC32G SPI 从机引脚模式:
   * P1.2(SS): 高阻输入 (M1=1, M0=0), 不开 P1PU 上拉.
   *   [测试] SS 改纯高阻输入, 完全靠 MCU CS 推挽驱动, 去掉准双向口弱上拉与内部上拉.
   *   排查准双向口弱上拉是否与 MCU CS 相争致 SS 边沿/相移 -> SPI phase 错位.
   *   代价: MCU 未上电/未接线时 SS 浮空, 无防误触发保护 (仅 MCU 主导时可用).
   * P1.3(MOSI)/P1.5(SCLK): 高阻输入 (M1=1, M0=0), 不开上拉.
   *   高速数据/时钟线, 去掉 4.8V 上拉与 3.3V 主机驱动的相争, 边沿更陡.
   * P1.4(MISO): 推挽输出 (从机发送, 强驱动) — 必须保持输出, 不能设高阻. */
  P1M1 |= 0x04; /* P1.2 SS: M1=1, M0=0 -> 高阻输入 (纯输入, 靠 MCU CS 推挽驱动) */
  P1M0 &= ~0x04;
  P1M1 |= 0x28; /* P1.3/P1.5 (MOSI/SCLK): M1=1, M0=0 -> 高阻输入 */
  P1M0 &= ~0x28;
  P1M1 &= ~0x10; /* P1.4 MISO: M1=0, M0=1 -> 推挽输出 */
  P1M0 |= 0x10;
  P1PU &= ~0x28; /* MOSI/SCLK 不开上拉 */
  P1PU &= ~0x04; /* [测试] SS 不开内部 ~4K 上拉, 排查 SS 毛刺致 phase 错位 */
  // P1PU |= 0x04; // 上拉电阻4K

  P1SR = 0x00; /* P1.3/P1.5 (MOSI/SCLK) 高速口, 边沿陡 */

  SPSTAT = 0xC0; /*SPI状态寄存器 清 SPIF / WCOL */
  // 10MHz SCLK = SYS_CLK / 8, 满足 1Mbps SPI 需求; Mode 3, MSB first, 从机模式
  // SSIG SPEN DORD MSTR CPOL CPHA SPR1 SPR0
  SPCTL = 0x4F; /* SSIG=0, SPEN=1, Slave, MSB first, Mode 3 (CPOL=1 CPHA=1)  SPR[1:0] 11*/
  SPDAT = 0x00;
  ESPI = 1; /* ESPI=1 */
  // SPI 中断设为最高优先级(4级之最高).
  // ESPI = IE2^1 -> PSPI = IP2^1 / PSPIH = IP2H^1.
  // 从机在字节间隙内必须完成中断响应+重装SPDAT, 提到最高优先级可避免被
  // T0/UART 等同级或更高中断延迟, 提升 1Mbps 下的响应裕量.
  // 注意: SCLK 1MHz 是 bit 率, 一字节 8 bit = 8us = 320 时钟周期/字节.
  // SPI_ISR 最坏路径(phase=1 读) 约 90~100 周期, 占字节窗口 ~30%, 裕量充足.
  // 寄存器分派已用 switch+default 分段索引(见 phase=1), 避免线性 else-if 拖慢最坏路径.
  // 提高 SCLK 时 (如 4MHz -> 80 周期/字节) 才需进一步压缩 ISR, 1MHz 无需担心.
  IP2H |= 0x02; /* PSPIH = 1 */
  IP2 |= 0x02;  /* PSPI  = 1 */

  // DMA_HSSPI_CFG2 |= 0x20; // 高速SPI

  // DMA SPI固定寄存器设置
  DMA_SPI_STA = 0x00;
  DMA_SPI_CFG = 0xe3;
  DMA_SPI_AMTH = 0;                                  // 设置传输总字节数(高8位)：n+1
  DMA_SPI_TXAH = (uint8)((uint16)&SpiTxBuffer >> 8); // SPI发送数据存储地址
  DMA_SPI_TXAL = (uint8)((uint16)&SpiTxBuffer);
  DMA_SPI_RXAH = (uint8)((uint16)&SpiRxBuffer >> 8); // SPI接收数据存储地址
  DMA_SPI_RXAL = (uint8)((uint16)&SpiRxBuffer);
  DMA_SPI_CR = 0;
  DMA_SPI_CFG2 = 0x00; // 00:SS-P1.2
}
/* ======================== SPI 中断 (2字节地址寄存器协议) ================== */
// REG 字节: bit7=READ(0x80), bit6=SIZE32(0x40, 32-bit 事务), bits0-5=reg_type(0x3F)
//
// 16-bit 写 (4字节): [CH, REG&0x3F,           DATA_H, DATA_L]
// 16-bit 读 (6字节): [CH, REG|0x80,           0,0,0,0]
//   返回:             [dummy, dummy, STATUS, DATA_H, DATA_L, x]
//   主机解码:         STATUS=resp[2], value=(resp[3]<<8)|resp[4]
//
// 双 16-bit 读 (7字节, V1.2): [CH, REG1|0x80, REG2, 0,0,0]
//   返回:                       [dummy, 0x00, STATUS, V1H, V1L, V2H, V2L]
//   主机解码:                   STATUS=resp[2], v1=(resp[3]<<8)|resp[4], v2=(resp[5]<<8)|resp[6]
//   判别: 旧协议 byte2 恒 0 (哑元), 非 0 即第二寄存器地址 REG2 -> 帧 7 字节.
//   用途: 读 ADC (F0[n]) 时捎带 REG_INPUT, 一次事务回两个 16 位值 (省一次批量读).
//   REG2 仅影子表寄存器 (< REG_TABLE_SIZE) 有效, 表外/诊断 reg 返 0.
//   resp[1] 固件硬编码 0x00, 主机用作错位检测 (旧 16-bit 读用 resp[5] filler).
//   兼容: 旧主机 byte2 全 0 走原 6 字节路径不受影响; 新主机双读须与新固件同烧
//   (旧固件把 REG2 当哑元回 6 字节应答 -> 字节流错位, 同 32-bit bit6 的版本同步约束).
//
// 32-bit 写 (6字节): [CH, 0x40|REG&0x3F,      D0H, D0L, D1H, D1L]
// 32-bit 读 (8字节): [CH, 0xC0|REG,           0,0,0,0,0,0]
//   返回:             [dummy, dummy, STATUS, D0H, D0L, D1H, D1L, filler]
//   主机解码:         STATUS=resp[2], v0=(resp[3]<<8)|resp[4], v1=(resp[5]<<8)|resp[6]
//   仅读对 REG_PIN_F0_BASE+n 与诊断 LO 寄存器有效:
//     F0[n]: v0=F0[n](period/R·G), v1=F1[n](duty/B). F1 索引 = reg_type + PINS_PER_CHANNEL.
//     MAXLOOP_LO(0x20): v0/v1=maxLoopTime 低/高16, 读即清零 (max-reset).
//     LOOPCNT_LO(0x22): v0/v1=loopCount 低/高16 (不清零).
//   32-bit 写仅 F0[n] 有效; 其它 reg_type: 写忽略, 读返回 0.
//
// 注意: STC从机在收到当前字节后装载下一字节的MISO数据, 所以phase=1时
// 写入SPDAT的是主机第3字节收到的STATUS, phase=2/3分别装载DATA_H/DATA_L.
//
// [线性阻塞版] byte0(CH) + byte1(REG) 收完后, 事务类型(读/写 × 16/32-bit)与 resp_value
//   全部确定, 后续字节不再走 switch(phase) 状态机分派, 而是按事务类型进各自线性分支:
//   每步 "等 ESPIF (当前字节移完) -> 立即赋 SPDAT (下一字节 MISO)". 数据在 byte1 已预取
//   (resp_value/resp_value1), 后续纯装载, 零分派开销. 每 CS 脉冲只进一次中断入口
//   (对比原 per-byte 版每字节一次), 抬高从机速率天花板.
//   EA=0 阻塞期间 T0/UART/PWM 延迟到 CS 结束: T0 65ms 溢出不漏 (micros 直读 TH0/TL0);
//   UART 有硬件移位+DMA buffer 不丢字节 (主循环 uart_poll_task 在 CS 间隙推进);
//   local_pwm_scan 软定时器基于 micros 比对延迟补执行; WDT 周期 >> CS 脉冲 (卡死时复位兜底).
//   SS 提前拉高 (毛刺/截断) 时 WAIT_BYTE 内 while(SS==0&&ESPIF==0) 退出 goto spi_done 防死等.
// using 3: bank3 空闲 (T0=bank1, UART/DMA=bank0), 省 byte0 入口 R0-R7 压栈.
//   SPI 已设最高优先级 (IP2H|IP2, 见 SPI_Init), EA=0 为双保险.
//   ISR 局部变量转全局(data区)提速, 仅 SPI_ISR 使用无重入冲突.
//   (ch/rt 直接用 spi_xact_* 持久变量; dbit 直接读 reg_dirty_lut 内联)
// 注: 线性版不再用 spi_xact_phase 状态机 (事务在 ISR 内同步完成, 不会卡中间值);
//   spi_xact_timeout_check 保留无害 (phase 恒 0 不触发, 或清残留).
//
// WAIT_BYTE: 等当前字节移完 (ESPIF 置位) 或 SS 升高; SS 升高即 goto spi_done 结束事务.
//   用法: WAIT_BYTE(); 紧跟 SPDAT=下一字节MISO; (清 SPSTAT 在宏内完成)
#define WAIT_BYTE()                   \
  do                                  \
  {                                   \
    while (SS_PIN == 0 && ESPIF == 0) \
      ;                               \
    if (SS_PIN)                       \
      goto spi_done;                  \
    SPSTAT = 0xC0;                    \
  } while (0)
/* 末字节专用: 等 ESPIF (数据完整) 才往下 apply; 仅 SS 拉高且 ESPIF 未置位 (真截断) 才放弃.
   写事务末字节后主机拉高 SS 与 ESPIF 重合, 若用 WAIT_BYTE 的 if(SS_PIN)goto 会误跳过 apply
   (原 per-byte 版末字节 SPIF 中断里 apply 不看 SS; 线性版须用此宏还原该语义, 否则 RGB/写失效).
   if(ESPIF==0) 而非 if(SS_PIN): ESPIF 置位=末字节已移完=数据完整, 即便 SS 同步拉高也 apply. */
#define WAIT_BYTE_LAST()              \
  do                                  \
  {                                   \
    while (SS_PIN == 0 && ESPIF == 0) \
      ;                               \
    if (ESPIF == 0)                   \
      goto spi_done;                  \
    SPSTAT = 0xC0;                    \
  } while (0)
uint16 spi_isr_value = 0; // phase 3 写: (dat_h<<8)|dat_l 计算值, 多处复用
struct Channel *spi_isr_c = NULL;
void SPI_ISR(void) interrupt 9 using 3 /* STC8H SPI_VECTOR = 9; using 3: bank3 空闲省入口压栈 */
{
  uint8 rx;
  uint8 v0h, v0l, v1h, v1l; /* 读事务预分解 MISO 字节: 移位提前算好, WAIT_BYTE 返回后 SPDAT 直赋省重装窗口运算 */
  SPSTAT = 0xC0;            /* 清 byte0 的 SPIF / WCOL */
  rx = SPDAT;               /* byte0 = CH (从硬件寄存器读入, 留局部; 其余变量转全局 data 区提速) */
  SPDAT = 0x00;             /* byte1 MISO = dummy (主机不关心) */
  EA = 0;                   /* 阻塞整段 CS 脉冲独占收发 (SPI 已最高优先级, EA=0 双保险); 期间 T0/UART/PWM 延迟到 CS 结束 */
  /* ===== byte0 = CH: 预算 STATUS + 通道指针, 装 byte1 MISO = dummy ===== */
  if (rx >= NUM_CHANNELS)
  {
    spi_isr_c = NULL;
    spi_xact_resp_status = STATUS_SPI_ERROR;
  }
  else
  {
    spi_xact_ch = rx;
    spi_isr_c = &channels[rx];
    spi_xact_resp_status = channels[rx].link_lost ? STATUS_LINK_LOST : 0;
  }
  /* 重启标志捎带入 STATUS (全局位, 每帧响应都带): boot_sync_flag!=0 即置 STATUS_REBOOTED,
     主机在既有读 (心跳/输入/ADC轮询) 的 STATUS 里就能看到, 无需为重启专发一次读. */
  if (boot_sync_flag)
    spi_xact_resp_status |= STATUS_REBOOTED;
  last_spi_us = system_us; /* 刷新SPI链路看门狗 */

  /* ===== byte1 = REG: 解码 read/32bit/reg_type, 装 byte2 MISO = STATUS, 取 resp_value =====
     投机先装 STATUS 再解码: 防 SPDAT 重装晚过 byte2 起始边沿致 resp[2] 漏装. resp_value
     在 byte2 期间取 (phase2 才需 DATA_H), 有整个 byte2 时间, 不影响重装. */
  WAIT_BYTE();
  rx = SPDAT;                   /* byte1 = REG: bit7=READ, bit6=SIZE32, bits0-5=reg_type */
  SPDAT = spi_xact_resp_status; /* byte2 MISO = STATUS (投机先装) */
  spi_xact_is_32bit = (rx & CMD_SIZE32_BIT) ? 1 : 0;
  spi_xact_reg_type = rx & 0x3F;
  if (rx & CMD_READ_BIT)
  {
    /* ===== 读事务: resp[3..] 由 resp_value/resp_value1 驱动, 线性装载 ===== */
    if (spi_xact_is_32bit)
    {
      /* 32-bit 读: resp_value=F0[n]/maxLoop/loop 低16, resp_value1=F1[n]/高16.
         非 F0+n / 非诊断 LO 返回 0. maxLoopTime 读即清零 (max-reset). */
      if (spi_xact_ch < NUM_CHANNELS && spi_xact_reg_type >= REG_PIN_F0_BASE && spi_xact_reg_type < REG_PIN_F0_BASE + PINS_PER_CHANNEL)
      {
        spi_xact_resp_value = spi_isr_c->regs[spi_xact_reg_type];                     /* F0[n] */
        spi_xact_resp_value1 = spi_isr_c->regs[spi_xact_reg_type + PINS_PER_CHANNEL]; /* F1[n] */
      }
      else if (spi_xact_reg_type == REG_DIAG_MAXLOOP_LO)
      {
        spi_xact_resp_value = maxLoopTime & 0xFFFF;
        spi_xact_resp_value1 = (maxLoopTime >> 16) & 0xFFFF;
        maxLoopTime = 0;
      }
      else if (spi_xact_reg_type == REG_DIAG_LOOPCNT_LO)
      {
        spi_xact_resp_value = loopCount & 0xFFFF;
        spi_xact_resp_value1 = (loopCount >> 16) & 0xFFFF;
      }
      else if (spi_xact_ch < NUM_CHANNELS && spi_xact_reg_type == REG_DIAG_TX_TOTAL_LO)
      {
        /* 发包总量 (32-bit): v0=低16, v1=高16 (v1.bit15=断链镜像). EA=0 期间主循环不更新, 两半原子. */
        spi_xact_resp_value = ch_tx_total[spi_xact_ch] & 0xFFFF;
        spi_xact_resp_value1 = (ch_tx_total[spi_xact_ch] >> 16) & 0xFFFF;
      }
      else if (spi_xact_ch < NUM_CHANNELS && spi_xact_reg_type == REG_DIAG_LOSS)
      {
        /* 发送/接受错误计数 (32-bit): v0=发送错误(ch_tx_loss), v1=接受错误(ch_rx_loss). EA=0 期间原子. */
        spi_xact_resp_value = ch_tx_loss[spi_xact_ch];
        spi_xact_resp_value1 = ch_rx_loss[spi_xact_ch];
      }
      else
      {
        spi_xact_resp_value = 0;
        spi_xact_resp_value1 = 0;
      }
      /* 预分解 MISO 字节: 移位提前算好, WAIT_BYTE 返回后 SPDAT 直赋, 省重装窗口运算周期 */
      v0h = (spi_xact_resp_value >> 8) & 0xFF;
      v0l = spi_xact_resp_value & 0xFF;
      v1h = (spi_xact_resp_value1 >> 8) & 0xFF;
      v1l = spi_xact_resp_value1 & 0xFF;
      /* 8 字节: byte2(STATUS 已装) -> byte3=D0H, byte4=D0L, byte5=D1H, byte6=D1L, byte7=filler */
      WAIT_BYTE();
      SPDAT = v0h; /* byte3 = D0H */
      WAIT_BYTE();
      SPDAT = v0l; /* byte4 = D0L */
      WAIT_BYTE();
      SPDAT = v1h; /* byte5 = D1H */
      WAIT_BYTE();
      SPDAT = v1l; /* byte6 = D1L */
      WAIT_BYTE();
      SPDAT = 0x00; /* byte7 = filler */
      WAIT_BYTE();  /* byte7 收完, 8 字节事务结束 */
    }
    else
    {
      /* 16-bit 读: resp_value = regs[reg_type] / boot_sync_flag / 挂起掩码 / 0.
         链路统计 (0x25/0x26) 仅 32-bit 读有效 (16-bit 读返 0, 同 MAXLOOP_LO/LOOPCNT_LO). */
      if (spi_xact_ch < NUM_CHANNELS && spi_xact_reg_type < REG_TABLE_SIZE)
        spi_xact_resp_value = spi_isr_c->regs[spi_xact_reg_type];
      else if (spi_xact_reg_type == REG_DIAG_BOOT_FLAG)
        spi_xact_resp_value = boot_sync_flag;
      else if (spi_xact_reg_type == REG_DIAG_CH_SUSPEND)
        spi_xact_resp_value = ch_suspend_pending & 0x07FEu; /* 读待应用掩码 (bit0=P0屏蔽) */
      else if (spi_xact_reg_type == REG_DIAG_CH_ROUTE)
        spi_xact_resp_value = (spi_isr_c != NULL) ? ch_line[spi_xact_ch] : 0; /* 读已生效的物理线号 */
      else if (spi_xact_reg_type == REG_DIAG_LED_MODE)
        spi_xact_resp_value = (spi_isr_c != NULL) ? ch_led_mode[spi_xact_ch] : 0; /* 读指示灯模式 */
      else
        spi_xact_resp_value = 0;
      /* 预分解 MISO 字节 (同 32-bit 读, 提前移位省重装窗口运算) */
      v0h = (spi_xact_resp_value >> 8) & 0xFF;
      v0l = spi_xact_resp_value & 0xFF;
      /* byte2 = 双读判别字节: 旧协议恒 0 (哑元); 非 0 = REG2 (双 16-bit 读第二寄存器).
         MISO 前 3 字节两路径完全一致 (byte3=V1H=regs[REG1]>>8, REG1 即 reg_type),
         故判别前后装载不冲突. */
      WAIT_BYTE();
      rx = SPDAT;          /* byte2: 0=旧 16-bit 读; 非 0 = REG2 */
      SPDAT = v0h;         /* byte3 = V1H / DATA_H (两路径同值) */
      if (rx != 0)
      {
        /* 双 16-bit 读 (7 字节): [CH, REG1|0x80, REG2, 0,0,0] ->
           [x, 0x00, STATUS, V1H, V1L, V2H, V2L]. REG2 仅影子表寄存器有效
           (< REG_TABLE_SIZE), 表外/诊断 reg 返 0 (主机错位检测靠 resp[1] 恒 0). */
        if (spi_xact_ch < NUM_CHANNELS && rx < REG_TABLE_SIZE)
          spi_xact_resp_value1 = spi_isr_c->regs[rx]; /* V2 = regs[REG2] */
        else
          spi_xact_resp_value1 = 0;
        v1h = (spi_xact_resp_value1 >> 8) & 0xFF;
        v1l = spi_xact_resp_value1 & 0xFF;
        WAIT_BYTE();
        SPDAT = v0l; /* byte4 = V1L */
        WAIT_BYTE();
        SPDAT = v1h; /* byte5 = V2H */
        WAIT_BYTE();
        SPDAT = v1l; /* byte6 = V2L */
        WAIT_BYTE(); /* byte6 收完, 7 字节事务结束 */
      }
      else
      {
        /* 旧 16-bit 读 (6 字节): byte2..5 = 0,0,0,0 */
        WAIT_BYTE();
        SPDAT = v0l; /* byte4 = DATA_L */
        WAIT_BYTE();
        SPDAT = 0x00; /* byte5 = filler */
        WAIT_BYTE();  /* byte5 收完, 6 字节事务结束 */
      }
    }
  }
  else
  {
    /* ===== 写事务: byte2 MISO=STATUS(已装, 写事务主机不读 byte2 无害), 续收数据字节 ===== */
    if (spi_xact_is_32bit)
    {
      /* 32-bit 写: 收 D0H D0L D1H D1L (6 字节) */
      WAIT_BYTE();
      rx = SPDAT;
      spi_xact_dat_h = rx;
      SPDAT = 0x00; /* byte2 = D0H */
      WAIT_BYTE();
      rx = SPDAT;
      spi_xact_dat_l = rx;
      SPDAT = 0x00; /* byte3 = D0L */
      WAIT_BYTE();
      rx = SPDAT;
      spi_xact_dat1_h = rx;
      SPDAT = 0x00; /* byte4 = D1H */
      WAIT_BYTE_LAST();
      rx = SPDAT;
      spi_xact_dat1_l = rx; /* byte5 = D1L (末字节, LAST 保 apply 不被 SS 拉高误跳) */
      /* apply_write_32: 仅 F0+n 有效, D0->F0[n] D1->F1[n] (period/duty / RGB).
         守卫用 spi_isr_c!=NULL (本事务 CH 合法): 非法 CH 时 spi_xact_ch 是上一事务
         陈旧值, 判它会误经 NULL 指针写低地址内存. */
      if (spi_isr_c != NULL && spi_xact_reg_type >= REG_PIN_F0_BASE && spi_xact_reg_type < REG_PIN_F0_BASE + PINS_PER_CHANNEL)
      {
        spi_isr_value = (spi_xact_dat_h << 8) | spi_xact_dat_l; /* v0 = F0[n] */
        spi_isr_c->enabled = 1;
        if (spi_isr_c->regs[spi_xact_reg_type] != spi_isr_value)
        {
          spi_isr_c->regs[spi_xact_reg_type] = spi_isr_value;
          if (spi_xact_ch == LOCAL_CH)
            local_dirty_mask |= DIRTY_PWM_CFG;
          else
            spi_isr_c->dirty_mask |= DIRTY_PWM_CFG;
        }
        spi_isr_value = (spi_xact_dat1_h << 8) | spi_xact_dat1_l; /* v1 = F1[n] */
        if (spi_isr_c->regs[spi_xact_reg_type + PINS_PER_CHANNEL] != spi_isr_value)
        {
          spi_isr_c->regs[spi_xact_reg_type + PINS_PER_CHANNEL] = spi_isr_value;
          if (spi_xact_ch == LOCAL_CH)
            local_dirty_mask |= DIRTY_PWM_DUTY;
          else
            spi_isr_c->dirty_mask |= DIRTY_PWM_DUTY;
        }
      }
    }
    else
    {
      /* 16-bit 写: 收 DATA_H DATA_L (4 字节) */
      WAIT_BYTE();
      rx = SPDAT;
      spi_xact_dat_h = rx;
      SPDAT = 0x00; /* byte2 = DATA_H */
      WAIT_BYTE_LAST();
      rx = SPDAT;
      spi_xact_dat_l = rx; /* byte3 = DATA_L (末字节, LAST 保 apply 不被 SS 拉高误跳) */
      /* 主机确认重启: 写 REG_DIAG_BOOT_FLAG 清 boot_sync_flag (通道无关, 不置 enabled) */
      if (spi_xact_reg_type == REG_DIAG_BOOT_FLAG)
      {
        boot_sync_flag = (spi_xact_dat_h << 8) | spi_xact_dat_l;
        goto spi_done;
      }
      /* 主机设置通道挂起掩码 (通道无关全局, 不置 enabled): ISR 只暂存 pending+标志,
         变迁逻辑 (挂起标失联/恢复探活) 留给主循环 ch_suspend_task (ISR 时序脆弱).
         bit0=P0 本地节点不经 UART, 写入屏蔽. EA 已=0, volatile 写原子. */
      if (spi_xact_reg_type == REG_DIAG_CH_SUSPEND)
      {
        ch_suspend_pending = ((spi_xact_dat_h << 8) | spi_xact_dat_l) & 0x07FEu;
        ch_suspend_written = 1;
        goto spi_done;
      }
      /* 主机设置小板指示灯模式 (REG_DIAG_LED_MODE 0x2A, 每通道, V1.9.0): DATA 低字节 = 模式号.
         ISR 只存值 + 置 DIRTY_LED_CFG, 由 build_req_frame 懒转发, ACK 才清脏. P0 本地节点无
         小板, 忽略. 不置 enabled (诊断写, 同 0x29). */
      if (spi_xact_reg_type == REG_DIAG_LED_MODE)
      {
        if (spi_isr_c != NULL && spi_xact_ch != LOCAL_CH)
        {
          ch_led_mode[spi_xact_ch] = spi_xact_dat_l;
          spi_isr_c->dirty_mask |= DIRTY_LED_CFG;
        }
        goto spi_done;
      }
      /* 主机设置逻辑通道路由 (REG_DIAG_CH_ROUTE 0x29, 每通道): DATA = 该逻辑通道改用的
         物理线号 (1..10), 越界/P0 忽略. ISR 只暂存 pending+脏位, 不动 ch_line/line_owner
         (该通道可能正有帧在途), 应用留给主循环 ch_route_task. 不置 enabled (诊断写). */
      if (spi_xact_reg_type == REG_DIAG_CH_ROUTE)
      {
        if (spi_isr_c != NULL && spi_xact_ch != LOCAL_CH)
        {
          spi_isr_value = (spi_xact_dat_h << 8) | spi_xact_dat_l;
          if (spi_isr_value < NUM_CHANNELS && spi_isr_value != LOCAL_CH)
          {
            ch_route_pending[spi_xact_ch] = (uint8)spi_isr_value;
            ch_route_dirty |= (uint16)(1u << spi_xact_ch);
          }
        }
        goto spi_done;
      }
      /* 主机运行期清链路统计 (STC_IO_STATS CLEAR=1, V1.4.1): 写 0x28 (值忽略) 清该通道三计数;
         远端通道置 DIRTY_STATS_CLEAR 复用重启清逻辑发 FT_STATS_CLEAR 清小板 tx_err_count.
         bit31 断链镜像按当前 link_lost 重置 (清计数不清失联状态). 不置 enabled (诊断写,
         不唤醒未使用通道轮询). P0 本地无 UART/小板, 只清计数 (恒 0, 无害).
         判 spi_isr_c 而非 spi_xact_ch: 非法 CH 事务里 spi_xact_ch 是上一事务的陈旧值
         (byte0 非法分支不更新), spi_isr_c==NULL 恰好只在本事务 CH 合用时非空. */
      if (spi_xact_reg_type == REG_DIAG_STATS_CLEAR && spi_isr_c != NULL)
      {
        ch_tx_total[spi_xact_ch] = spi_isr_c->link_lost ? 0x80000000UL : 0;
        ch_tx_loss[spi_xact_ch] = 0;
        ch_rx_loss[spi_xact_ch] = 0;
        if (spi_xact_ch != LOCAL_CH)
          spi_isr_c->dirty_mask |= DIRTY_STATS_CLEAR;
        goto spi_done;
      }
      /* apply_write: regs[reg_type] 存值 + 置脏 + enabled (只改缓存不发UART).
         守卫用 spi_isr_c!=NULL (本事务 CH 合法, 同 apply_write_32). enabled 仅对表内
         reg_type 置位 (V1.4.1): 表外/未定义 reg 的写不再使能通道 -- 否则主机向旧固件
         不认识的新诊断寄存器写 (如 STC_IO_STATS CLEAR=1 的 0x28) 会把空通道挂上轮询
         (2ms/轮超时 + rx_loss 噪声), 错位流的垃圾 REG 字节同理. */
      if (spi_isr_c != NULL)
      {
        spi_isr_value = (spi_xact_dat_h << 8) | spi_xact_dat_l;
        if (spi_xact_reg_type < REG_TABLE_SIZE)
          spi_isr_c->enabled = 1;
        if (spi_xact_reg_type < REG_TABLE_SIZE && reg_dirty_lut[spi_xact_reg_type])
        {
          if (spi_xact_reg_type < REG_PIN_F0_BASE)
          {
            if (spi_xact_ch == LOCAL_CH)
              spi_isr_value &= LOCAL_PIN_MASK; /* P0 仅 4 路风扇脚 */
            else if (spi_xact_reg_type == REG_PWM_EN || spi_xact_reg_type == REG_ADC_EN)
              spi_isr_value &= 0x0FFF; /* PWM/ADC 仅前 12 脚 (有 F0/F1 数据槽位) */
            /* DIR/DATA/PULLUP: 16 位全有效 (bit12-15 纯 IO, V1.3.0), 不再掩码 */
          }
          if (spi_isr_c->regs[spi_xact_reg_type] != spi_isr_value)
          {
            spi_isr_c->regs[spi_xact_reg_type] = spi_isr_value;
            if (spi_xact_ch == LOCAL_CH)
              local_dirty_mask |= reg_dirty_lut[spi_xact_reg_type];
            else
              spi_isr_c->dirty_mask |= reg_dirty_lut[spi_xact_reg_type];
          }
          else if (spi_xact_reg_type == REG_DATA)
          {
            /* V1.4.2 (2026-11-19, klippy(63)(66).log T4 三次 150->300°C 热失控定因):
               同值 DATA 写不再被吞. 原同值抑制为省流优化, 但主机写无回执, 且主机侧
               自愈机制 (V1.6.6 state_repush 幂等重推 / V1.6.8 看门狗 OFF 心跳) 全是
               同值帧 -- 末次 OFF 帧丢失 (SPI 单向下发丢 / UART 幽灵 ACK 清脏) 后影子
               已 0, 一切"重发 OFF"在这里变成无变化空操作 = 小板永久恒 ON. 现无条件
               置 DIRTY_DATA: 懒转发 + ACK 重试 + 失联全量重同步保证送达, 任意丢帧
               <=2s (主机重推周期) 收敛. 开销: 每重推周期每通道多一帧 FT_IO_SYNC, 可忽略.
               DIR/PULLUP/PWM/ADC 维持同值抑制 (无安全联动的普通丢失可等下一个真实变化). */
            if (spi_xact_ch == LOCAL_CH)
              local_dirty_mask |= DIRTY_DATA; /* 本地节点: 幂等重刷 P0 输出寄存器, 无害 */
            else
              spi_isr_c->dirty_mask |= DIRTY_DATA;
          }
        }
      }
    }
  }
spi_done:
  SPSTAT = 0xC0;
  EA = 1;
}

void SPI_DMA_Interrupt(void) interrupt 49
{
  if (DMA_SPI_STA & 0x01) // 通信完成
  {
    DMA_SPI_STA &= ~0x01;
    spi_xact_phase = 0;
    DMA_SPI_CR = 0;
  }
  if (DMA_SPI_STA & 0x02) // 数据丢弃
  {
    DMA_SPI_STA &= ~0x02;
  }
  if (DMA_SPI_STA & 0x04) // 数据覆盖
  {
    DMA_SPI_STA &= ~0x04;
  }
}

// void SPI_DMA_Config(void)
// {
//   DMA_SPI_STA = 0x00;
//   DMA_SPI_CFG = 0xc0;                                // bit7 1:Enable Interrupt
//   DMA_SPI_AMT = 2;                                   // 设置传输总字节数(低8位)：n+1
//   DMA_SPI_AMTH = 0;                                  // 设置传输总字节数(高8位)：n+1
//   DMA_SPI_TXAH = (uint8)((uint16)&SpiTxBuffer >> 8); // SPI发送数据存储地址
//   DMA_SPI_TXAL = (uint8)((uint16)&SpiTxBuffer);
//   DMA_SPI_RXAH = (uint8)((uint16)&SpiRxBuffer >> 8); // SPI接收数据存储地址
//   DMA_SPI_RXAL = (uint8)((uint16)&SpiRxBuffer);
//   DMA_SPI_CFG2 = 0x00; // 00:SS-P1.2
//   DMA_SPI_CR = 0xa1;   // bit7 1:使能 SPI_DMA, bit6 1:开始 SPI_DMA 主机模式,  bit5 1:开始 SPI_DMA 从机模式, bit0 1:清除 SPI_DMA FIFO
// }

// void SPI_DMA_Slave(void)
// {
//   DMA_SPI_CR = 0;
//   _nop_();
//   _nop_();
//   _nop_();
//   _nop_();
//   _nop_();
//   _nop_();
//   SPCTL = 0x40;      // 重新设置为从机待机
//   DMA_SPI_CR = 0xa0; // bit7 1:使能 SPI_DMA, bit6 1:开始 SPI_DMA 主机模式,  bit5 1:开始 SPI_DMA 从机模式, bit0 1:清除 SPI_DMA FIFO
// }

void setup()
{
  rcclock_set_irc(1);
  WTST = 0;  // 设置程序指令延时参数，赋值为0可将CPU执行指令的速度设置为最快
  CKCON = 1; // 0: 提高访问XRAM速度 写入2个时钟, 读取3个时钟, 1: 标准速度 写入3个时钟, 读取4个时钟
  JSTime_init();
  channels_init();   // IO转发寄存器表初始化
  reg_lut_init();    // reg_dirty_lut 填充 (SPI 写路径去分支用)
  local_node_init(); // 本地节点(4 路风扇)硬件初始化
  buffer_init();     // 8 路硬件缓冲器初始化 (输入高阻+内部下拉, 输出推挽低)
  Uart1_Init();
  Uart2_Init();
  Uart3_Init();
  Uart4_Init();
  SPI_Init();
  spi_xact_phase = 0;      // SPI事务状态机复位
  last_spi_us = micros();  // SPI看门狗起点
  boot_sync_flag = 0xA5A5; // 标记刚启动, 主机心跳读到后重推全量配置再清零
  // 本地节点软件PWM扫描: JSTime软定时器 ~100us 节拍 (无需精确, 主循环JSTime_refresh驱动)
  local_pwm_timer_id = setInterval_us(local_pwm_scan, LOCAL_PWM_TICK_US);
  EA = 1;           // 允许总中断
  led_init();       // P5.4 LED 推挽输出初始化 (运行指示; 准双向弱上拉驱动不足, 需推挽 LED 才亮)
  setLed1State(1);  // 启动 LED 运行指示 (每0.5s翻转 -> 1Hz 闪烁), 否则 JSTime 无该回调 -> LED_PIN 永不翻转
  uart_start_all(); // 启动4路UART轮询链
  readConfigFromEEPROM();
  WDT_CONTR = 0x23; // 使能看门狗
}

void main(void)
{
  setup();
  lastLoopTime = micros();
  // 事件循环, 所有任务需要全程异步无阻塞执行
  while (1)
  {
    micros();
    // 记录任务最大循环时间
    if (system_us - lastLoopTime > maxLoopTime)
    {
      maxLoopTime = system_us - lastLoopTime;
    }
    lastLoopTime = system_us;
    // 刷新javascript软件定时器, 执行定时任务
    JSTime_refresh();

    // 本地P0节点: SPI中断只改影子/置脏, 这里落风扇引脚并刷新输入
    local_node_task();
    // 8 路硬件缓冲器: 读输入直通写输出 (不经 SPI, 替代 SN74HC595)
    buffer_task();

    // 4路UART状态机推进 (消费中断标记, 推进轮询)
    uart_poll_task();

    // 逻辑通道路由应用 (REG 0x29 写入后: 该通道无帧在途时换线, 保守标失联 + 探活重同步).
    // 须先于 ch_suspend_task: 主机"换线 -> 恢复该线"两帧相邻, 先换线则随后的恢复正好
    // 作用于换线后的占用者.
    ch_route_task();

    // 通道挂起掩码应用 (REG 0x27 写入后: 挂起标失联 / 恢复探活重同步)
    ch_suspend_task();

    // SPI链路掉线看门狗 (主机失联 -> DATA清零)
    spi_watchdog_check();

    // SPI 事务状态机超时复位: 主机 FIRMWARE_RESTART 期间事务被截断/总线毛刺
    // 导致 phase 卡在中间值, 超时后强制归零, 下次事务重新对齐 (支持热重启)
    spi_xact_timeout_check();

    WDT_CONTR = 0x33; // 清看门狗,否则系统复位
    loopCount++;
  }
}
