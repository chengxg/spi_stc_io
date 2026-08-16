# SPI STC32G IO Expander - 基于 STC32G8K64 的非实时性 IO 扩展
#
# 拓扑:
#   Klipper MCU ──SPI──▶ 板载 STC32G8K64 (纯数据转发) ──单线串口──▶ 分立 STC8H 小板
#   STC32G 用 4 个硬件串口 + 引脚复用实现 10 路串口通道, 每通道挂 1 个 STC8H 小板,
#   每个小板负责 12 路 IO (8 真 IO + LED/WS2812 虚拟槽). STC32G 只暂存收发数据, 不实现功能;
#   IO/上拉/PWM/ADC 的实际执行都在 STC8H 小板上.
#
# 引脚命名 (11 组 × 12 = 132 IO, P0=本机本地, P1..P10 经 UART 转发):
#   P0.0..P0.11 -> CH0(本地)   P1.0..P1.11 -> CH1   ...   P10.0..P10.11 -> CH10
#   引脚名 P<通道>.<引脚号>: 通道号 = SPI CH 字节 = P 号 (P0=本机本地, 不经UART).
#   物理映射: P0=stc32g自身 P1=串口1通道4 P2=串口1通道2 P3=串口3通道1 P4=串口4通道1
#             P5=串口2通道1 P6=串口1通道3 P7=串口2通道2 P8=串口4通道2 P9=串口3通道2 P10=串口1通道1
#
# 适用场景: 风扇 / LED / 舵机 / 断料检测 / 按钮 / 门开关 / 慢变量 ADC / bang-bang 加热器
# 绝对禁止: endstop (无 MCU 级实时通道)
# 加热器: 仅 bang-bang (digital_out / pwm 数字模式, 写 DATA 位). 主机 max_duration 看门狗
#   超时关断 + 固件 spi_watchdog_check (2s 无 SPI) 清 DATA 兜底主机崩溃.
#   限制: ① 须 control=watermark (PID 模拟值会量化成开关); ② 仅非反相脚崩溃安全
#   (反相 ! 脚 DATA=0=导通, 固件清 0 反而加热, 须硬件栅极下拉); ③ hardware_pwm=True
#   的固件 PWM 模式无看门狗且固件不清 PWM_DUTY, 不可用于加热器.
#
# SPI 协议 (Mode 0, MSB first, STC32G 为从机), 2 字节寄存器地址 [CH, REG_TYPE]:
#   写 (4 字节): [CH, REG_TYPE & 0x7F, DATA_H, DATA_L]
#   读 (6 字节): [CH, REG_TYPE | 0x80, 0x00, 0x00, 0x00, 0x00]
#       返回:     [dummy, dummy, STATUS, DATA_H, DATA_L, x]
#       解码:     STATUS = response[2]; value = (response[3]<<8)|response[4]
#   STATUS: bit0 = 本通道 STC8H 小板失联, bit1 = STC32G 刚重启 (全局, 每帧捎带), bit7 = STC32G SPI 写队列溢出
#
# REG_TYPE (每通道独立, 16-bit, 大端, 紧密排列):
#   普通 IO (DIR/DATA/PULLUP/INPUT) 为 12 位整端口寄存器 (bits 0-11), 整端口读写;
#   F0[n]/F1[n] 为每引脚寄存器, 单引脚读写 (语义按引脚模式, 取消 ADC/PWM 分区).
#   0x01 DIR       1=输入, 0=输出 (bits 0-11)
#   0x02 DATA      数字输出电平 (bits 0-11)
#   0x03 PULLUP    上拉使能 (bits 0-11)
#   0x04 INPUT     输入读取 (只读, bits 0-11)
#   0x05 PWM_EN    bits 0-11, bit=1 表示该引脚为 PWM 模式 (bit9=WS2812 触发)
#   0x06 ADC_EN    bits 0-11, bit=1 表示该引脚为 ADC 模式
#   0x07+n F0[n]   n=0..11: PWM_PERIOD(PWM模式,可写) / ADC_VAL(ADC模式,只读)
#   0x13+n F1[n]   n=0..11: PWM_DUTY(PWM模式,可写) / 调试(ADC模式,只读)
#
# version: V1.0.0 2026-08-16 实现spi转10路串口总线扩展非实时IO
#
# Copyright (C) 2026  b站-仁泉之子
# 本文件可在 GNU GPLv3 许可证条款下分发。
# This file may be distributed under the terms of the GNU GPLv3 license.

import logging
import pins
from . import bus
from . import buttons
from . import filament_switch_sensor
from . import led

# ============================================================================
# 通道与寄存器定义
# ============================================================================
NUM_CHANNELS = 11          # P0..P10 (CH0=P0 为 STC32G 本机本地节点, P2.0-P2.7)
LOCAL_CH = 0               # P0: STC32G 本机 P2.0-P2.7, 用于 SPI 通信自检
PINS_PER_CHANNEL = 12

# REG_TYPE
REG_DIR         = 0x01
REG_DATA        = 0x02
REG_PULLUP      = 0x03
REG_INPUT       = 0x04  # 只读
REG_PWM_EN      = 0x05  # bits 0-11 (取消分区, 12 脚统一; bit9=WS2812 触发)
REG_ADC_EN      = 0x06  # bits 0-11 (取消分区, 12 脚统一)
# 每引脚 2×uint16 统一存储 (与固件 spi_stc32_io_master.c 一致, 紧密排列):
#   F0 (字段0): PWM_PERIOD(PWM模式,可写) / ADC_VAL(ADC模式,只读)
#   F1 (字段1): PWM_DUTY(PWM模式,可写) / 调试(ADC模式,只读,固件写)
# F0/F1 语义按引脚模式 (PWM_EN/ADC_EN bit), 不再按引脚号段 (取消 ADC0-7/PWM8-15 分区).
REG_PIN_F0_BASE = 0x07  # + n (n=0..11)
REG_PIN_F1_BASE = 0x13  # + n (n=0..11)

# 诊断 reg_type (固件全局性能, 不占 regs 表, 通道无关; >= REG_TABLE_SIZE=0x1F).
# STC_IO_PERF 经 32-bit 读 MAXLOOP_LO(0x20)+LOOPCNT_LO(0x22) 各取 32-bit 计数 (LO+HI 原子).
# 读 0x20 触发固件清零 maxLoopTime (max-reset); loopCount 累计不清零 (算频率取差值). 与固件定义一致.
# 0x21/0x23 未分配 (原 MAXLOOP_HI/LOOPCNT_HI 高半位, 已并入对应 LO 的 32-bit 读; 固件 16-bit 读返 0).
REG_DIAG_MAXLOOP_LO = 0x20
REG_DIAG_LOOPCNT_LO = 0x22
# STC32G 重启握手 (固件 setup() 置 boot_sync_flag=0xA5A5, 通道无关全局诊断): 主机不专读此寄存器,
# 而是看每帧 STATUS 的 STATUS_REBOOTED 位 (零额外读); 检测后写 0 清零并重推全量配置.
REG_DIAG_BOOT_FLAG = 0x24

# 链路可靠性诊断 (每通道, 经 CH 字节寻址; >= REG_TABLE_SIZE=0x1F, 不占 regs 表, 不用 pin 槽位).
# STC_IO_STATS 经两次 32-bit 读: TX_TOTAL_LO(0x25)=发包总量+断链, LOSS(0x26)=发送/接受错误计数.
# ch_tx_total: bit31=断链镜像 (与 STATUS_LINK_LOST 同源), bits0-30=主控累计发包数.
# ch_tx_loss:  发送错误 (主机->小板丢包 = 小板 tx_err_count, FT_POLL 末尾2B 回传).
# ch_rx_loss:  接受错误 (小板->主机丢包 = 应答超时 + 应答 CRC错). 仅 P1..P10 有意义.
REG_DIAG_TX_TOTAL_LO = 0x25  # 32-bit 读: v0=发包总量低16, v1=高16 (bit15=断链); 16-bit 读返 0
REG_DIAG_LOSS        = 0x26  # 32-bit 读: v0=发送错误(tx_loss), v1=接受错误(rx_loss); 16-bit 读返 0

CMD_READ_BIT = 0x80
# 32-bit (4 字节) 事务标志 (REG 字节 bit6). 仅对 REG_PIN_F0_BASE+n 有效:
# D0->F0[n] (period / R·G), D1->F1[n] (duty / B). PWM period+duty 与 RGB 一次写.
# 须与固件同时烧录 (旧固件 mask 0x7F 把 bit6 当 reg_type 高位 -> 字节流错位).
CMD_SIZE32_BIT = 0x40

# STATUS 字节 (固件回填 resp[2])
STATUS_LINK_LOST = 0x01  # bit0: 本通道 STC8H 小板失联 (单总线无响应)
STATUS_REBOOTED   = 0x02  # bit1: STC32G 刚重启 (boot_sync_flag!=0, 全局位, 每帧 STATUS 捎带, 零额外读)
STATUS_SPI_ERROR  = 0x80 # bit7: 固件仅在 CH>=NUM_CHANNELS 时置位; 主机只发 0..NUM_CHANNELS-1, 合法读到 => SPI 事务错位

# SPI 读错位自动重读次数 (SS 毛刺/相位错位导致字节流移位时, 重读取干净结果)
SPI_READ_RETRIES = 8

# Klipper 命令报文上限 MESSAGE_MAX=64B (klippy/msgproto.py): 头2+尾3+msgid1+oid1+len1=8B
# 开销, 故单条 spi_send/spi_transfer 的 data ≤ 56B. 留 VLQ 多字节 (msgid/oid>127) 余量:
# 上限: 16-bit 写帧 4B/帧 -> ≤ 13 帧 (52B); 16-bit 读帧 6B/帧 -> ≤ 8 帧 (48B).
# 实际取 写 6 帧/批 (24B) / 读 4 帧/批 (24B), 远低于 56B 上限, 主动减小下包长度: 缩短单次 CS 脉冲
# 与单事务字节数提升实时性; 代价是事务数增多 (写 ceil(N/6) / 读 ceil(N/4) 次事务).
# 拼超长 (如全量 11 通道×5 寄存器=220B) 会被 check_packet 判 msglen>64 拒收, 连接期致
# 失步 -> klipper 起不来; 运行期致读超时退化. 故批量必须按帧数切片成多条命令.
SPI_WRITE_BATCH_REGS = 6   # 批量 16-bit 写每批帧数 (4B/帧, 6帧=24B data)
SPI_READ_BATCH_REGS = 4    # 批量 16-bit 读每批帧数 (6B/帧, 4帧=24B data)

# 运行期写延迟合并窗口 (秒): set_digital/set_pwm 的数字与 duty 路径只更新缓存并登记,
# WRITE_COALESCE_DELAY 内无新增请求则批量 flush (按 SPI_WRITE_BATCH_REGS 切片).
# N 次写 -> ≤ ceil(N/6) 次事务. 恢复/重推/32-bit/整端口路径仍即时. 见 _defer_write.
WRITE_COALESCE_DELAY = 0.001

# STC32G 重启重推冷却 (秒): 一次重推后短期内不重复触发, 给 MCU 清零 boot_sync_flag 生效,
# 避免心跳/输入轮询/ADC轮询 相邻触发重复重推; 推送期间再次重启由冷却到期后下次轮询自愈捕获.
REBOOT_REPUSH_COOLDOWN = 0.5

# 小板失联 host 主动重推兜底 (秒): link_lost 持续超过 LINK_LOST_REPUSH_TIMEOUT, host 主动
# _push_all_registers 触发 master 标 DIRTY_DATA -> 发 IO_SYNC 短帧 (固定 6 字节应答, 不依赖
# 小板 adc_en 长度) 恢复 link. 兜底 master 断连后仍发 FT_POLL 长帧死锁 (FT_POLL 应答长度按
# master 的 adc_en 影子算 8+2k, 小板复位后 adc_en=0 只回 8 字节, DMA 收不满 -> 永久 timeout
# -> link_lost 清不掉, "断连重连温度不恢复, 需设目标才行"; 设目标=写 REG_DATA=发 IO_SYNC 短帧恰好能恢复).
LINK_LOST_REPUSH_TIMEOUT = 2.0
LINK_LOST_REPUSH_COOLDOWN = 2.0

# 心跳/保活周期 (秒): 仅当本周期内无任何 SPI 事务 (读/写) 时才 fire 一次 P0 INPUT 保活读,
# 刷新 master 的 last_spi_us (防 spi_watchdog 误清 out_data) 并查 STATUS_REBOOTED.
# 有事不发: 任何 SPI 事务都经 _touch_heartbeat 把心跳定时器自动延后 HEARTBEAT_PERIOD
# (input_poll 50ms / adc_poll 100ms / 各类写均会持续推后, 活动期心跳永不 fire).
# HEARTBEAT_PERIOD(1s) < SPI_WATCHDOG_US(2s), 空闲满 1s 才补一次保活读, 留 1s 余量.
HEARTBEAT_PERIOD = 1.0

# 默认量程 (可被配置覆盖)
DEFAULT_ADC_MAX = 4095.0      # STC8H 12-bit ADC
DEFAULT_PWM_PERIOD_UNIT = 1e-4  # 100us (与 STC8H 小板 Timer1 / STC32G 本机软件 PWM 的 100us tick 一致) -> 16-bit 覆盖约 0.15Hz~10kHz
# ADC 轮询周期下限 (秒): SPI 扩展器每次采样是经互斥锁串行化的 SPI 事务, 过快会挤占
# 心跳/输入轮询的 reactor 时间. 消费者 report_time 低于此值时被钳到此处; adc_poll_period
# 的 minval 与之保持一致, 不可漂移.
ADC_POLL_MIN = 0.05

# ADC range-check 启动预热 (秒): 从机 adc_val 上电为 0, 主机首帧 ADC 轮询 (handle_connect
# 里 register_timer NOW) 可能跑在从机收到 ADC_EN 并完成首次采样之前 -> 读到 0. 预热期内
# 不累计 range fault (仍正常上报采样值给加热器), 过期后恢复计数, 兼顾启动竞态与"传感器真
# 坏"的安全检测 (仅延后 预热期+4 次采样 才关停; 加热器启动 1s 内不会被命令加热, 可接受).
# 时基为 print_time (与 _adc_poll_event 传入的 sample_time 一致).
ADC_RANGE_WARMUP = 1.0

# 引脚能力 (取消分区): 8 真 IO 脚 (0,2-8) 全部同时支持 PWM 与 ADC.
# PIN_1=P3.4(LED), PIN_9=WS2812-R, PIN_10/11=WS2812 G/B(虚拟) 不做标准 IO.
# 本地 P0 节点豁免 (P2.0-7, 本地软件 PWM, 无 ADC).
# 以下两个集合仅为硬件参考 (小板"真 IO"脚), setup_pin 不再据此校验 -- 主机可任意
# 配置任意远端引脚为 IO/PWM/ADC, 小板能否实际执行由用户/硬件负责.
ADC_CAPABLE_PINS = frozenset([0, 2, 3, 4, 5, 6, 7, 8])
PWM_CAPABLE_PINS = frozenset([0, 2, 3, 4, 5, 6, 7, 8])

# 只读寄存器集合 (send_register 跳过, 不下发)
_READONLY_REGS = frozenset([REG_INPUT])
def _is_readonly(ch, reg_type, adc_en):
    if reg_type in _READONLY_REGS:
        return True
    # 每引脚 F0/F1: 该 pin 为 ADC 模式 (adc_en 位置位) 时只读 (F0=ADC_VAL, F1=调试, 均固件写).
    # PWM 模式或未用 -> 可写. 本地节点无 ADC (adc_en=0), 故本地 F0/F1 可写 (软件 PWM).
    if REG_PIN_F0_BASE <= reg_type < REG_PIN_F0_BASE + PINS_PER_CHANNEL:
        pin = reg_type - REG_PIN_F0_BASE
    elif REG_PIN_F1_BASE <= reg_type < REG_PIN_F1_BASE + PINS_PER_CHANNEL:
        pin = reg_type - REG_PIN_F1_BASE
    else:
        return False
    return ch != LOCAL_CH and bool(adc_en & (1 << pin))


def _parse_pin_name(pin_name):
    """解析 'P3.7' / 'P10.5' / 'P0.1' -> (channel, pin_num). 通道号 = P 号 = SPI CH 字节 (P0..P10).

    格式 P<通道>.<引脚号>: 通道号 0..10 直接作为固件 SPI 的 CH 字节 (P0=本机本地,
    不经UART; P1..P10 经4个硬件UART转发到 STC8H 小板). 引脚号 0..11."""
    if (not pin_name or pin_name[0] != 'P' or '.' not in pin_name[1:]):
        raise pins.error(
            "Invalid pin name '%s' - expected P<0..10>.<0..11> (e.g. P3.7)"
            % pin_name)
    ch_str, _, pin_str = pin_name[1:].partition('.')
    try:
        ch = int(ch_str)
    except ValueError:
        raise pins.error("Invalid pin name '%s' - bad channel number" % pin_name)
    if ch < 0 or ch >= NUM_CHANNELS:
        raise pins.error(
            "Invalid pin channel '%s' - expected P0..P10" % pin_name)
    try:
        pin_num = int(pin_str)
    except ValueError:
        raise pins.error("Invalid pin name '%s' - bad pin number" % pin_name)
    if pin_num < 0 or pin_num >= PINS_PER_CHANNEL:
        raise pins.error("Pin %s out of range (0-%d)"
                         % (pin_name, PINS_PER_CHANNEL - 1))
    return ch, pin_num


class _ReactorMutex:
    """Reactor 线程 greenlet 互斥锁: 非实时串行化并发 SPI 读.

    同一 expander 上的所有 spi_transfer (心跳/输入轮询/ADC 轮询 + 手动 STC_IO_*) 共用
    MCU 单个 oid 的 handlers[('spi_transfer_response', oid)] 回调槽。若两个读并发
    (一个在 spi_transfer 的 completion.wait() 让出 reactor 时, 另一定时器/命令的
    spi_transfer 也启动), 后者 __init__ 会覆盖前者的回调槽, 前者的响应落到后者手里
    (错读), 且先结束者删除该槽, 后结束者 cleanup 时 del 抛 KeyError -> gcode except ->
    invoke_shutdown 关停打印。本锁串行化 spi_transfer 杜绝并发。

    acquire() 在被占用时通过 completion.wait() 让出 reactor, 其他定时器/IO 照常调度;
    被唤醒后重新检查 _busy (可能输给了另一被唤醒者, 则重新排队等待)。非重入: 持锁者不得
    再次 acquire (死锁) - 仅 spi_xfer 单一入口持锁, 其下只调底层 _spi.spi_transfer
    不会再回 acquire, 故无嵌套。"""
    def __init__(self, reactor):
        self._reactor = reactor
        self._busy = False
        self._waiters = []  # FIFO: ReactorCompletion

    def acquire(self):
        while self._busy:
            comp = self._reactor.completion()
            self._waiters.append(comp)
            comp.wait()
            # 被唤醒: 重新检查 _busy, 可能已输给另一被唤醒者, 则重新排队等待
        self._busy = True

    def release(self):
        self._busy = False
        if self._waiters:
            # 唤醒队首; 它醒后重新检查, 抢到则置 _busy, 否则重新排队
            self._waiters.pop(0).complete(True)


# ============================================================================
# 主类
# ============================================================================
class SPIStcIO(object):
    def __init__(self, config):
        self._printer = config.get_printer()
        self._name = config.get_name().split()[1]
        # STC32G @ 40MHz SPI 从机; 固件在 SPI 中断里解析 2 字节地址并回填 SPDAT.
        # 默认 1MHz, 用户确认稳定后可通过 spi_speed 逐步提高.
        spi_mode = config.getint('spi_mode', 3, minval=0, maxval=3)
        self._spi = bus.MCU_SPI_from_config(
            config, spi_mode, default_speed=1000000)
        # 6 字节读协议给 STC32G 预留 2 个 dummy 字节准备响应.
        # 固件 SPI 从机为 Mode 3 (CPHA=1): 从机在前沿换 MISO、主机在后沿采样,
        # 时序干净无 1-bit 漂移 (旧 Mode 0 CPHA=0 需 spi_miso_shift 补偿, 已随 Mode 3 弃用).
        self._mcu = self._spi.get_mcu()
        # 串行化所有 spi_transfer: 心跳/输入轮询/ADC 轮询 + 手动 STC_IO_* 共用同一 oid
        # 的响应回调槽, 并发会互删槽位抛 KeyError 致 invoke_shutdown (见 _ReactorMutex)
        self._spi_mutex = _ReactorMutex(self._printer.get_reactor())
        self._ppins = self._printer.lookup_object("pins")
        self._ppins.register_chip("spi_stc_io_" + self._name, self)
        self._last_clock = 0
        # 运行期写延迟合并: set_digital/set_pwm 热路径只更新 reg_dict + 登记 key 到
        # _pending_writes, WRITE_COALESCE_DELAY 内无新增则 _flush_deferred_writes 批量下发.
        # 多次写同 key 合并 (取最新值); 不同 key 拼帧省事务. 见 _defer_write.
        self._pending_writes = {}   # key (ch,reg_type) -> print_time (最新), 待 flush
        self._defer_timer = None    # reactor 定时器 (NEVER, 按需 update 到 1ms 后)
        self._defer_armed = False

        # 数字输入轮询 (主机侧, 按通道缓存最近一次输入)
        self._poll_period = config.getfloat('poll_period', 0.05,
                                            minval=0.005, maxval=1.0)
        self._input_callbacks = {ch: [] for ch in range(NUM_CHANNELS)}
        self._input_cache = {ch: 0x0000 for ch in range(NUM_CHANNELS)}
        self._poll_timer = None
        self._heartbeat_timer = None  # handle_connect 注册; None 时 _touch_heartbeat 直接返回
        self._link_lost_logged = 0  # bit ch = 通道 ch 失联, 限频日志
        self._last_misalign_log = 0.0  # SPI 读错位告警限频 (reactor monotonic)
        self._last_reboot_push = -999.0  # STC32G 重启重推冷却时间戳 (reactor monotonic)
        self._link_lost_time = {}  # ch -> reactor monotonic 失联开始 (host 主动重推兜底计时)
        self._link_lost_repush_next = 0.0  # 下次允许 link_lost 重推时间 (冷却, 防多通道频繁触发)

        # ADC 轮询 (主机侧)
        self._adc_poll_period = config.getfloat('adc_poll_period', 0.1,
                                                minval=ADC_POLL_MIN, maxval=2.0)
        self._adc_channels = []  # [SPIStcIO_adc, ...]
        self._adc_timer = None

        # ADC 量程 (须与 STC8H 小板固件约定一致)
        self._adc_max = config.getfloat('adc_max', DEFAULT_ADC_MAX,
                                        minval=1., maxval=65535.)
        self._pwm_period_unit = config.getfloat(
            'pwm_period_unit', DEFAULT_PWM_PERIOD_UNIT, minval=1e-9,
            maxval=1e-3)

        # 寄存器缓存: 键 (ch, reg_type) -> 16-bit int. 只存可写寄存器.
        self.reg_dict = {}
        # 已使用通道集合: 配置了引脚 (setup_pin) / WS2812 (enable_ws2812) / 运行期
        # send_register* 写过的通道. 固件侧"写寄存器即 enabled"并开始轮询小板, 故
        # _push_all_registers 只推已使用通道 -- 否则没插小板的空通道也被使能轮询,
        # 每轮 2ms 超时记断链+rx_loss (STC_IO_STATS 里表现为 100% 丢包的噪声计数).
        self._used_channels = set()
        for ch in range(NUM_CHANNELS):
            self.reg_dict[(ch, REG_DIR)] = 0x0FFF    # 全输入 (12 位)
            self.reg_dict[(ch, REG_DATA)] = 0x0000
            self.reg_dict[(ch, REG_PULLUP)] = 0x0000
            # WS2812 黑帧不再无条件预置 (仅 [spi_stc_io_led] 声明的通道经 enable_ws2812
            # 预置, 否则空通道也被使能轮询, 见 _used_channels 注释).
            self.reg_dict[(ch, REG_PWM_EN)] = 0x0000
            self.reg_dict[(ch, REG_ADC_EN)] = 0x0000
            # 其余 PWM_PERIOD / PWM_DUTY[n] 按需在 pwm 引脚配置时填入

        config.get_printer().register_event_handler(
            "klippy:connect", self.handle_connect)
        # 关停时同步 flush 待发写, 保留"最后命令值已下发"语义 (与改造前即时发等价);
        # 之后 reactor 停调度, 加热器关断仍由固件 spi_watchdog (2s) 兜底.
        config.get_printer().register_event_handler(
            "klippy:shutdown", self._flush_deferred_now)

    def _push_all_registers(self):
        """下发 reg_dict 中全部缓存寄存器 (强制写, 不经值变化去重).
        供 handle_connect 初次连接与 STC32G 重启后的状态重推复用.
        只推已使用通道 (_used_channels: 配置了引脚 / WS2812 / 运行期写过的通道) --
        固件"写寄存器即 enabled"并轮询小板, 推空通道会让没插小板的通道持续超时记断链.
        批量合并: 拼所有标量 16-bit 写帧 [ch,reg&0x7F,DH,DL] 后按 SPI_WRITE_BATCH_REGS
        切片下发 (零固件改动, 从机 phase 状态机按帧循环), 替代逐个 send_register 的 N 次事务.
        必须切片: Klipper 单命令 data ≤ 56B (MESSAGE_MAX=64), 通道多时超限会被
        check_packet 拒收致连接失步 (klipper 起不来). F0/F1 仅 WS2812 的 F0[9]/F1[9]
        黑帧预置 (enable_ws2812) 进本表, 其余 F0/F1 按需 send_register_32 推."""
        self._cancel_deferred()   # 即将全量下发, pending 作废 (其值已在 reg_dict 里)
        reactor = self._mcu.get_printer().get_reactor()
        printtime = self._mcu.estimated_print_time(reactor.monotonic())
        buf = []
        for key in self.reg_dict:
            ch, reg_type = key
            if ch not in self._used_channels:
                continue  # 未使用通道不下发 (避免使能空通道轮询致断链噪声)
            if _is_readonly(ch, reg_type,
                            self.reg_dict.get((ch, REG_ADC_EN), 0)):
                continue  # 只读寄存器不下发 (ADC 模式脚的 F0/F1; 此处无 F0/F1)
            value = self.reg_dict[key]
            buf += [ch & 0xFF,
                    reg_type & 0x7F,
                    (value >> 8) & 0xFF,
                    value & 0xFF]
        if buf:
            clock = self._mcu.print_time_to_clock(printtime)
            step = SPI_WRITE_BATCH_REGS * 4   # 每批 6 帧×4B = 24B (≤56B data 上限)
            self._touch_heartbeat()
            for i in range(0, len(buf), step):
                self._spi.spi_send(buf[i:i + step],
                                   minclock=self._last_clock, reqclock=clock)
            self._last_clock = clock

    def handle_connect(self):
        """连接时下发所有缓存寄存器, 启动需要的轮询定时器"""
        self._push_all_registers()
        reactor = self._mcu.get_printer().get_reactor()
        if any(self._input_callbacks.values()):
            self._poll_timer = reactor.register_timer(
                self._input_poll_event, reactor.NOW)
        if self._adc_channels:
            self._adc_timer = reactor.register_timer(
                self._adc_poll_event, reactor.NOW)
        # 心跳/保活: 空闲满 HEARTBEAT_PERIOD(1s) 才 fire 一次 P0 INPUT 保活读, 刷新 master 的
        # last_spi_us (防 spi_watchdog 2s 无 SPI 误清 out_data), 并查 STATUS_REBOOTED 检测 STC32G 重启
        # -> 先清零再重推全量配置. 有事不发: 任何 SPI 读/写都经 _touch_heartbeat 把本定时器自动延后
        # (input/adc 轮询与各类写持续推后, 活动期永不 fire). 无轮询引脚时心跳是唯一保活读, 空闲每 1s 补一次.
        self._heartbeat_timer = reactor.register_timer(
            self._heartbeat_event, reactor.NOW)

    # ---- 引脚注册回调 ----

    def register_input_callback(self, ch, bitmask, invert, callback):
        self._input_callbacks[ch].append((bitmask, invert, callback))

    def register_adc_channel(self, adc):
        self._adc_channels.append(adc)

    def _tighten_adc_poll_period(self, requested_report_time):
        """消费者 report_time 收紧共享 ADC 轮询周期 (时基修正).

        原先 setup_adc_sample 把 report_time 存进 _report_time 后从不使用, 实际采样
        一律按 adc_poll_period (默认 100ms) 走. 对 [gcode_button] analog 模式即时基
        错配: buttons.py 请求 ADC_REPORT_TIME=0.010, 实际却按 100ms 采样, 25ms debounce
        退化为单采样且间隔 100ms -> 按钮延迟 ~100ms.

        收紧到 min(当前周期, 请求值), 不低于 ADC_POLL_MIN (50ms). 只收紧不放宽:
        后注册的慢消费者 (如 heater 300ms) 不会拖回已收紧的周期. 多在配置加载期
        (_adc_timer 尚未建) 调用, 仅改 _adc_poll_period 由 handle_connect 建表用;
        connect 后调用则 update_timer 立即按新周期重排. report_time 低于 50ms
        (如 buttons 的 10ms) 被钳到 50ms -- 50ms 下 25ms debounce 仍为单采样,
        延迟降到 ~50-100ms."""
        want = max(ADC_POLL_MIN,
                   min(self._adc_poll_period, requested_report_time))
        if want >= self._adc_poll_period:
            return
        self._adc_poll_period = want
        if self._adc_timer is not None:
            reactor = self._printer.get_reactor()
            reactor.update_timer(self._adc_timer, reactor.NOW)

    # ---- 轮询事件 ----

    def _input_poll_event(self, eventtime):
        # 批量读: 一次 spi_transfer 读所有有回调通道的 INPUT (零固件改动, 从机 phase
        # 状态机按帧循环), 替代逐通道 N 次事务. 错位帧退化单帧重读 (read_register_with_status).
        chs = [ch for ch in range(NUM_CHANNELS) if self._input_callbacks[ch]]
        reboot_status = 0  # 任一通道 STATUS 都带全局 reboot 位, 取最后一次成功的用于检测
        if chs:
            try:
                results = self._read_batch_16([(ch, REG_INPUT) for ch in chs])
            except Exception as e:
                logging.warning("spi_stc_io '%s' batch read INPUT failed: %s",
                                self._name, e)
                results = [(0, 0, True)] * len(chs)  # 全标错位 -> 逐帧退化单帧重读
            for ch, (new_state, status, mis) in zip(chs, results):
                if mis:
                    # 错位退化: 单帧重读该通道 (read_register_with_status 内含 8 次重试)
                    try:
                        new_state, status = self.read_register_with_status(
                            (ch, REG_INPUT))
                    except Exception as e:
                        logging.warning(
                            "spi_stc_io '%s' read CH%d INPUT failed: %s",
                            self._name, ch, e)
                        continue
                reboot_status = status
                if status & 0x01:
                    self._note_link_lost(ch)
                old_state = self._input_cache[ch]
                if new_state != old_state:
                    changed = new_state ^ old_state
                    for bitmask, invert, callback in self._input_callbacks[ch]:
                        if changed & bitmask:
                            value = bool(new_state & bitmask) ^ invert
                            callback(eventtime, value)
                    self._input_cache[ch] = new_state
        self._check_reboot(reboot_status)
        return eventtime + self._poll_period

    def _adc_poll_event(self, eventtime):
        # 批量读: 一次 spi_transfer 读所有 ADC 通道的 F0[n] (零固件改动, 从机 phase
        # 状态机按帧循环), 替代逐 ADC M 次事务. 错位帧退化单帧重读 (read_register_with_status).
        # 采样时间用 print_time (非 reactor monotonic): 加热器 set_pwm 的
        # verify_mainthread_time 检查和 pwm_time 调度 (print_time_to_clock) 都在
        # print_time 域. 传 monotonic 会让 read_time > verify 强制 value=0 不加热,
        # 且 print_time_to_clock(pwm_time) 时钟错位. (output_pin 不经此路故不受影响)
        sample_time = self._mcu.estimated_print_time(eventtime)
        reboot_status = 0  # 任一通道 STATUS 都带全局 reboot 位, 取最后一次成功的用于检测
        adcs = self._adc_channels
        if adcs:
            try:
                results = self._read_batch_16(
                    [(adc.ch, REG_PIN_F0_BASE + adc.pin_num) for adc in adcs])
            except Exception as e:
                logging.warning("spi_stc_io '%s' batch read ADC failed: %s",
                                self._name, e)
                results = [(0, 0, True)] * len(adcs)  # 全标错位 -> 逐帧退化单帧重读
            diag_log = []
            for adc, (raw, status, mis) in zip(adcs, results):
              try:
                if mis:
                    # 错位退化: 单帧重读该 ADC (read_register_with_status 内含 8 次重试)
                    try:
                        raw, status = self.read_register_with_status(
                            (adc.ch, REG_PIN_F0_BASE + adc.pin_num))
                    except Exception as e:
                        logging.warning(
                            "spi_stc_io '%s' read CH%d ADC%d failed: %s",
                            self._name, adc.ch, adc.pin_num, e)
                        # 读失败也是故障: 若该 ADC 做加热器监测, 计入范围检查故障计数
                        adc.process_read_fault(sample_time)
                        diag_log.append((adc.ch, adc.pin_num, raw, status, "readfault"))
                        continue
                reboot_status = status
                if status & STATUS_LINK_LOST:
                    # 小板失联 (STATUS_LINK_LOST): master on_rsp_timeout 已将 adc_val 影子清 0.
                    # 用户要求: 小板断连 + ADC=0 -> 显示 -200. process_openwire 喂 -200 (1.0),
                    # 复位故障计数, 保持传感器新鲜. 加热棒由从机 heater_safety_off 关断. 恢复后
                    # ADC 回真实值自动续采. 未配 verify_heater, -200 不会触发加热器 fault.
                    self._note_link_lost(adc.ch)
                    # 兜底: link_lost 持续超时 -> host 主动重推配置触发 master 发 IO_SYNC 短帧恢复
                    # (绕过 master 可能仍发 FT_POLL 长帧死锁: 小板复位 adc_en=0 致 FT_POLL 长度不匹配).
                    _reactor = self._mcu.get_printer().get_reactor()
                    _now = _reactor.monotonic()
                    _lost_t = self._link_lost_time.get(adc.ch)
                    if _lost_t is None:
                        self._link_lost_time[adc.ch] = _now
                        _lost_t = _now
                    if (_now - _lost_t > LINK_LOST_REPUSH_TIMEOUT
                            and _now >= self._link_lost_repush_next):
                        self._link_lost_repush_next = _now + LINK_LOST_REPUSH_COOLDOWN
                        logging.warning(
                            "spi_stc_io '%s': CH%d link_lost 持续 %.1fs, "
                            "host 主动写 ADC_EN 触发 ADC_CFG 短帧恢复 link",
                            self._name, adc.ch, _now - _lost_t)
                        try:
                            # 轻量: 只写该通道 ADC_EN 触发 DIRTY_ADC_EN -> 发 ADC_CFG
                            # (固定 4 字节短帧, 绕过 FT_POLL 长帧死锁). 不调 _push_all_registers
                            # 写全部 reg_dict, 避免大量 SPI 写事务抬高 MCU 占用率.
                            self.send_register_now((adc.ch, REG_ADC_EN))
                        except Exception:
                            logging.exception(
                                "spi_stc_io '%s' link_lost 重推失败", self._name)
                    adc.process_openwire(sample_time)
                    diag_log.append((adc.ch, adc.pin_num, raw, status, "openwire(LINK_LOST)"))
                    continue
                self._link_lost_time.pop(adc.ch, None)  # 恢复: 清失联计时
                adc.process_sample(sample_time, raw & 0x0FFF)
                diag_log.append((adc.ch, adc.pin_num, raw, status, "sample"))
              except Exception:
                # callback (heater.temperature_callback -> PID -> set_pwm) 抛异常不能逃出本函数:
                # 否则尾部 return (重新调度 timer) 不执行, _adc_poll_event 永久停止 -> 温度不再
                # 更新 ("断开再连接温度不恢复" 的根因之一). 捕获并完整记录 traceback, 保 timer 续跑.
                logging.exception(
                    "spi_stc_io '%s' ADC CH%d PIN%d process error (callback?)",
                    self._name, adc.ch, adc.pin_num)
                diag_log.append((adc.ch, adc.pin_num, raw, status, "EXCEPTION"))
            # 限频诊断 (2s): 看每个 ADC 读到的 raw/status 与走的分支, 定位"断开再连接温度不恢复"
            _mono = self._printer.get_reactor().monotonic()
            if _mono >= getattr(self, '_adc_diag_next', 0.0):
                self._adc_diag_next = _mono + 2.0
                for _ch, _pin, _raw, _st, _br in diag_log:
                    logging.warning(
                        "spi_stc_io '%s' ADC diag CH%d PIN%d: raw=%d(0x%03X) "
                        "status=0x%02X -> %s",
                        self._name, _ch, _pin, _raw, _raw, _st, _br)
        try:
            self._check_reboot(reboot_status)
        except Exception:
            # _check_reboot (STATUS_REBOOTED 时 _clear_boot_flag/_push_all_registers) 异常不能
            # 断 _adc_poll timer, 否则温度永久停更新 ("设置目标才更新" 的根因之一). 捕获记录, 保 timer 续跑.
            logging.exception("spi_stc_io '%s' _adc_poll _check_reboot error",
                             self._name)
        return eventtime + self._adc_poll_period

    def _note_link_lost(self, ch):
        bit = 1 << ch
        if not (self._link_lost_logged & bit):
            logging.warning(
                "spi_stc_io '%s': P%d STC8H 小板失联 (单总线无响应)",
                self._name, ch)
            self._link_lost_logged |= bit

    def _clear_boot_flag(self):
        """写 0 清固件 boot_sync_flag (REG_DIAG_BOOT_FLAG, 通道无关全局诊断寄存器).
        直接 spi_send, 不经 send_register 以免把握手标志塞进 reg_dict 配置缓存."""
        data = [LOCAL_CH & 0xFF, REG_DIAG_BOOT_FLAG & 0x7F, 0x00, 0x00]
        self._spi.spi_send(data)

    def _check_reboot(self, status):
        """检查 STATUS bit1 (STATUS_REBOOTED): STC32G 刚重启则先清零固件标志, 再重推全量配置.
        重启位由固件搭每帧 STATUS 捎带, 由各定期读 (心跳/输入轮询/ADC轮询) 各调用一次, 零额外读.
        冷却防多定时器相邻触发重复重推; 推送期间再次重启由冷却到期后下次轮询自愈捕获 (最坏延迟一个冷却期)."""
        if not (status & STATUS_REBOOTED):
            return
        reactor = self._printer.get_reactor()
        now = reactor.monotonic()
        if now - self._last_reboot_push < REBOOT_REPUSH_COOLDOWN:
            return
        self._last_reboot_push = now
        logging.warning(
            "spi_stc_io '%s': STC32G 重启检测 (STATUS_REBOOTED), 重推全量配置", self._name)
        # 先清后推: 推送期间若再次重启, 新启动重置 boot_sync_flag, 冷却到期后下次轮询仍能捕获 -> 自愈.
        # 反之先推后清, 重启落在推送与清零之间会漏检.
        self._clear_boot_flag()
        self._push_all_registers()
        self._link_lost_logged = 0  # 复位失联日志限频, 允许重启后重新记录

    def _touch_heartbeat(self):
        """有事不发: 任何 SPI 事务 (读/写) 调本方法把心跳定时器延后到 HEARTBEAT_PERIOD 之后.
        活动期心跳被持续推后, 仅当 HEARTBEAT_PERIOD 内无任何 SPI 事务才 fire 一次保活读.
        心跳自身的保活读也经 spi_xfer -> 本方法, 但 reactor 用 callback 返回值覆盖 waketime
        (reactor.py _check_timers: t.waketime = callback(eventtime)), 故延后值被 return
        eventtime + HEARTBEAT_PERIOD 覆盖, 不会自延后导致永不 fire. handle_connect 前 timer 为 None."""
        if self._heartbeat_timer is not None:
            reactor = self._printer.get_reactor()
            reactor.update_timer(self._heartbeat_timer,
                                 reactor.monotonic() + HEARTBEAT_PERIOD)

    def _heartbeat_event(self, eventtime):
        """空闲保活: 仅当 HEARTBEAT_PERIOD(1s) 内无任何 SPI 事务时才 fire. 读 P0 自检口 INPUT
        刷新 master 的 last_spi_us (防 spi_watchdog 2s 误清 out_data), 并查 STATUS_REBOOTED 检测
        STC32G 重启 -> 先清零再重推全量配置. 重启位由固件搭每帧 STATUS 捎带 (零额外读).
        有事不发: 读/写都经 _touch_heartbeat 把本定时器延后; 返回值覆盖自读的延后, 空闲每 1s 补一次.
        HEARTBEAT_PERIOD(1s) < SPI_WATCHDOG_US(2s), 只要 Klipper 活着 master 就不误关."""
        try:
            _value, status = self.read_register_with_status((LOCAL_CH, REG_INPUT))
        except Exception:
            return eventtime + HEARTBEAT_PERIOD
        self._check_reboot(status)
        return eventtime + HEARTBEAT_PERIOD

    # ---- 引脚工厂 ----

    def setup_pin(self, pin_type, pin_params):
        ch, pin_num = _parse_pin_name(pin_params['pin'])
        self._used_channels.add(ch)  # 配置了引脚的通道才算已使用 (见 _used_channels)
        if pin_type == 'digital_out':
            return SPIStcIO_digital_out(self, pin_params, ch, pin_num)
        elif pin_type == 'digital_in':
            return SPIStcIO_digital_in(self, pin_params, ch, pin_num)
        elif pin_type == 'pwm':
            # 不校验引脚能力: 主机可任意配置任意引脚为 PWM (含原 LED/WS2812 槽),
            # 小板能否实际执行由用户/硬件负责. 本地 P0 走本地软件 PWM.
            return SPIStcIO_pwm(self, pin_params, ch, pin_num)
        elif pin_type == 'adc':
            # 不校验远端引脚能力: 主机可任意配置远端引脚为 ADC.
            # 仅本地 P0 节点拒绝 (F0/F1 用于本地软件 PWM, 无 ADC 硬件通道).
            if ch == LOCAL_CH:
                raise pins.error(
                    "Pin %s: 本地 P0 节点无 ADC (F0/F1 用于软件 PWM), "
                    "ADC 仅远端 STC8H 小板可用" % pin_params['pin'])
            return SPIStcIO_adc(self, pin_params, ch, pin_num)
        raise pins.error("Pin %s does not support type %s"
                         % (pin_params['pin'], pin_type))

    def get_mcu(self):
        return self._mcu

    # ---- 寄存器缓存操作 (键为 (ch, reg_type)) ----
    # 这些方法只改缓存, 不发 SPI. 返回 True 表示缓存值发生了变化,
    # 调用方可据此决定是否需要 send_register (避免发未变化的整端口写).

    def clear_bits_in_register(self, key, bitmask):
        old = self.reg_dict.get(key, 0)
        new = old & (~bitmask & 0xFFFF)
        self.reg_dict[key] = new
        return new != old

    def set_bits_in_register(self, key, bitmask):
        old = self.reg_dict.get(key, 0)
        new = (old | bitmask) & 0xFFFF
        self.reg_dict[key] = new
        return new != old

    def set_register(self, key, value):
        value &= 0xFFFF
        old = self.reg_dict.get(key)
        self.reg_dict[key] = value
        return old != value

    # ---- SPI 通信 ----

    def send_register(self, key, print_time):
        """写寄存器: [CH, REG_TYPE & 0x7F, DATA_H, DATA_L]"""
        ch, reg_type = key
        if _is_readonly(ch, reg_type, self.reg_dict.get((ch, REG_ADC_EN), 0)):
            return  # 只读寄存器不下发 (ADC 模式脚的 F0/F1=ADC_VAL/调试)
        if key not in self.reg_dict:
            return  # 未配置的寄存器 (如未用的 PWM_DUTY) 不下发
        self._used_channels.add(ch)  # 写过即已使用 (重推/统计口径, 见 _used_channels)
        value = self.reg_dict[key]
        data = [ch & 0xFF,
                reg_type & 0x7F,
                (value >> 8) & 0xFF,
                value & 0xFF]
        self._touch_heartbeat()
        clock = self._mcu.print_time_to_clock(print_time)
        self._spi.spi_send(data, minclock=self._last_clock, reqclock=clock)
        self._last_clock = clock

    def send_register_now(self, key):
        reactor = self._printer.get_reactor()
        print_time = self._mcu.estimated_print_time(reactor.monotonic())
        self.send_register(key, print_time)

    # ---- 运行期写延迟合并 (set_digital/set_pwm 热路径用) ----

    def _defer_write(self, key, print_time):
        """登记延迟写. 优化: 无待 flush 项 (IDLE) 时第一个写立即走 send_register 即时发
        (单引脚稀疏场景零延迟), 并 arm WRITE_COALESCE_DELAY (1ms) 窗口收集同伴; 窗口内
        后续写进 _pending_writes 合并 flush. 即"第1个即时, 2~N 合并": 单引脚不付延迟代价,
        批量场景仅多 1 个事务 (第1个), N 大时合并率近满. 同 key 连写: 第1次即时发旧值,
        后续取最新值合并 flush (罕见, 多发一次旧值不算错). 替代 send_register 的即时单帧.
        只走 16-bit 路径 (DATA / F1 duty); 32-bit (period+duty/RGB) 仍即时 (见 send_register_32)."""
        if not self._defer_armed:
            # IDLE: 第一个写立即发 (单引脚零延迟), arm 窗口收后续同伴
            self._defer_armed = True
            reactor = self._printer.get_reactor()
            if self._defer_timer is None:
                self._defer_timer = reactor.register_timer(
                    self._defer_flush_event, reactor.NEVER)
            reactor.update_timer(self._defer_timer,
                                 reactor.monotonic() + WRITE_COALESCE_DELAY)
            self.send_register(key, print_time)
        else:
            # ARMED: 窗口内后续写, 进 pending 等批量合并
            self._pending_writes[key] = print_time

    def _defer_flush_event(self, eventtime):
        self._flush_deferred_writes()
        return self._printer.get_reactor().NEVER

    def _flush_deferred_writes(self):
        """把 _pending_writes 全部 key 按 reg_dict 最新值批量下发 (复用 _push_all_registers
        切片逻辑, 但只发 pending key). reqclock 取 max(pending print_time): IO 引脚软调度,
        取最大保证不早于任一请求; lookahead 的未来 print_time 由 MCU reqclock 原样尊重,
        过去的视作 ASAP. flush 读最新 reg_dict, 故中途有即时写插队也不发陈旧值 (可能重发同值)."""
        self._defer_armed = False
        if not self._pending_writes:
            return
        pending = self._pending_writes
        self._pending_writes = {}
        print_time = max(pending.values())
        clock = self._mcu.print_time_to_clock(print_time)
        buf = []
        for key in pending:
            ch, reg_type = key
            if _is_readonly(ch, reg_type, self.reg_dict.get((ch, REG_ADC_EN), 0)):
                continue
            if key not in self.reg_dict:
                continue
            value = self.reg_dict[key]
            buf += [ch & 0xFF, reg_type & 0x7F, (value >> 8) & 0xFF, value & 0xFF]
        if buf:
            step = SPI_WRITE_BATCH_REGS * 4   # 每批 6 帧×4B = 24B
            self._touch_heartbeat()
            for i in range(0, len(buf), step):
                self._spi.spi_send(buf[i:i + step],
                                   minclock=self._last_clock, reqclock=clock)
            self._last_clock = clock

    def _cancel_deferred(self):
        """取消待 flush (恢复/重推路径已即时发完全量, pending 作废)."""
        if self._defer_timer is not None and self._defer_armed:
            self._printer.get_reactor().update_timer(self._defer_timer,
                                                     self._printer.get_reactor().NEVER)
        self._defer_armed = False
        self._pending_writes.clear()

    def _flush_deferred_now(self):
        """klippy:shutdown 回调: 同步 flush 一次待发写, 保留"最后命令值已下发"语义.
        关停后 reactor 停调度, 加热器关断由固件 spi_watchdog (2s 无 SPI 清 DATA) 兜底."""
        self._flush_deferred_writes()

    def read_register(self, key):
        """读寄存器: 返回 16-bit 数据 (忽略 STATUS)"""
        value, _ = self.read_register_with_status(key)
        return value

    def _decode_read_response(self, response):
        status = response[2]
        value = (response[3] << 8) | response[4]
        return value, status

    def _spi_misaligned(self, ch, response, status):
        """检测 SPI 读是否错位 (SS 毛刺/相位错位导致字节流移位).
        合法通道 (0..NUM_CHANNELS-1) 读到 STATUS_SPI_ERROR 不可能: 固件仅在
        CH>=NUM_CHANNELS 时置 bit7, 而主机只发 0..NUM_CHANNELS-1.
        filler (resp[5]) 固件 phase 4 硬编码 SPDAT=0x00, 非0 => 字节流错位.
        二者任一异常 => 该次读不可信, 应重读."""
        if (status & STATUS_SPI_ERROR) and ch < NUM_CHANNELS:
            return True
        # filler (resp[5]) 固件硬编码 0x00, 非 0 => 字节流错位
        if len(response) >= 6 and response[5] != 0x00:
            return True
        return False

    def spi_xfer(self, data):
        """spi_transfer 的串行化包装 (所有 SPI 读的唯一入口)。

        持 _spi_mutex 后再调底层 _spi.spi_transfer。因 spi_transfer 内部
        completion.wait() 会让出 reactor, 此期间心跳/输入轮询/ADC 轮询/其他命令的
        spi_xfer 会在 acquire() 排队等待, 而非并发覆盖 oid 的响应回调槽。
        见 _ReactorMutex 文档。"""
        self._touch_heartbeat()
        self._spi_mutex.acquire()
        try:
            return self._spi.spi_transfer(data)
        finally:
            self._spi_mutex.release()

    def _read_with_retry(self, ch, reg_type, count=6):
        """spi_transfer 读 count 字节, 检测错位自动重读.
        返回 (value, status, response, retries). retries>0 表示发生了错位重读."""
        req = [ch & 0xFF, reg_type | CMD_READ_BIT] + [0x00] * (count - 2)
        response = bytearray()
        value = 0
        status = 0
        retries = 0
        for _ in range(SPI_READ_RETRIES):
            params = self.spi_xfer(req)
            response = bytearray(params['response'])
            value, status = self._decode_read_response(response)
            if not self._spi_misaligned(ch, response, status):
                return value, status, response, retries
            retries += 1
        # 重试耗尽仍错位: 限频告警 (5s 一次), 提示查 SS 线
        reactor = self._printer.get_reactor()
        now = reactor.monotonic()
        if now - self._last_misalign_log > 5.0:
            self._last_misalign_log = now
            logging.warning(
                "spi_stc_io '%s': SPI 读持续错位 (CH%d reg=0x%02X, %d 次重读仍异常) "
                "- 查 SS(P1.2) 线噪声/上拉/接线",
                self._name, ch, reg_type, SPI_READ_RETRIES)
        return value, status, response, retries

    def _read_batch_16(self, keys):
        """批量 16-bit 读: 按 SPI_READ_BATCH_REGS 切片, 每片一次 spi_transfer 读多个寄存器
        (零固件改动).

        从机 SPI phase 状态机每帧 (6 字节) 处理完回 phase 0, 按帧自适应 16/32-bit,
        故主机把多个完整 16-bit 读帧 [ch, reg|READ, 0,0,0,0] 拼进一次 spi_transfer,
        从机逐帧循环处理, 响应亦按 6 字节切片. N 个寄存器 -> ceil(N/4) 次事务 (替代 N 次
        read_register_with_status), 省每事务固定开销 (Klipper 命令调度+MCU 往返+CS 翻转).
        必须切片: Klipper 单命令 data ≤ 56B (MESSAGE_MAX=64), 9+ 帧 (6B/帧) 超限致读超时退化.

        keys: [(ch, reg_type), ...]
        返回 [(value, status, misaligned), ...], 顺序与 keys 一致.
        misaligned=True 的帧交由调用方退化单帧重读 (read_register_with_status),
        保持本方法纯粹, 且退化只针对真正错位的帧不拖累整批.
        每帧独立走 _decode_read_response/_spi_misaligned 检测错位."""
        if not keys:
            return []
        out = []
        step = SPI_READ_BATCH_REGS   # 每批 4 帧×6B = 24B (≤56B data 上限)
        for i in range(0, len(keys), step):
            chunk_keys = keys[i:i + step]
            buf = []
            for ch, reg_type in chunk_keys:
                buf += [ch & 0xFF, reg_type | CMD_READ_BIT, 0, 0, 0, 0]
            params = self.spi_xfer(buf)
            resp = bytearray(params['response'])
            for j, key in enumerate(chunk_keys):
                off = j * 6
                # 防御: spi_transfer 等长全双工, 响应应 == 6N; 不足 (异常) 标错位退化
                if off + 6 > len(resp):
                    out.append((0, STATUS_SPI_ERROR, True))
                    continue
                piece = resp[off:off + 6]
                value, status = self._decode_read_response(piece)
                out.append((value, status,
                           self._spi_misaligned(key[0], piece, status)))
        return out

    def read_register_with_status(self, key):
        """读寄存器: [CH, REG_TYPE|0x80, 0,0,0,0] -> [dummy,dummy,STATUS,DATA_H,DATA_L,x]
        自动检测 SPI 事务错位 (合法通道读到 STATUS_SPI_ERROR / filler 非0) 并重读."""
        ch, reg_type = key
        value, status, _resp, _retries = self._read_with_retry(ch, reg_type, 6)
        return value, status

    # ---- 32-bit (4 字节) 读写: F0[n]+F1[n] 配对 (PWM period+duty / RGB R/G+B 一次事务) ----

    def send_register_32(self, key_f0, print_time):
        """32-bit 写: [CH, 0x40|REG&0x3F, D0H, D0L, D1H, D1L]
        key_f0 = (ch, REG_PIN_F0_BASE+n); F1[n] 自动配对. 两值读自 reg_dict.
        D0->F0[n] (period / R·G), D1->F1[n] (duty / B). ADC 模式脚只读不下发."""
        ch, reg = key_f0
        if _is_readonly(ch, reg, self.reg_dict.get((ch, REG_ADC_EN), 0)):
            return
        self._used_channels.add(ch)  # 写过即已使用 (重推/统计口径, 见 _used_channels)
        v0 = self.reg_dict.get(key_f0, 0) & 0xFFFF
        v1 = self.reg_dict.get(
            (ch, REG_PIN_F1_BASE + (reg - REG_PIN_F0_BASE)), 0) & 0xFFFF
        data = [ch & 0xFF,
                (reg & 0x3F) | CMD_SIZE32_BIT,
                (v0 >> 8) & 0xFF, v0 & 0xFF,
                (v1 >> 8) & 0xFF, v1 & 0xFF]
        self._touch_heartbeat()
        clock = self._mcu.print_time_to_clock(print_time)
        self._spi.spi_send(data, minclock=self._last_clock, reqclock=clock)
        self._last_clock = clock

    def send_register_now_32(self, key_f0):
        reactor = self._printer.get_reactor()
        print_time = self._mcu.estimated_print_time(reactor.monotonic())
        self.send_register_32(key_f0, print_time)

    def enable_ws2812(self, ch):
        """注册通道的 WS2812 (由 [spi_stc_io_led] 调用): 标记通道已使用 + 预置黑帧
        (PWM_EN bit9 + F0[9]=F1[9]=0). WS2812 自锁存, klippy 重启后小板仍显示上次颜色
        (小板/STC32G 不随 klippy 重启, gcode 设的颜色也随 reg_dict 重建丢失), 黑帧随
        connect 全量下发触发小板 FT_PWM_CFG(置 ws2812_pending)+FT_PWM_DUTY -> rgb_write
        复位熄灭. 幂等: 重复调用只保留已置的 bit/值. 仅 [spi_stc_io_led] 声明的通道预置,
        不再无条件给所有远端通道预置 (那会使空通道被使能轮询, 见 _used_channels)."""
        self._used_channels.add(ch)
        self.set_bits_in_register((ch, REG_PWM_EN), 1 << 9)
        self.set_register((ch, REG_PIN_F0_BASE + 9), 0x0000)  # R/G = 0
        self.set_register((ch, REG_PIN_F1_BASE + 9), 0x0000)  # B = 0

    def set_ws2812_rgb(self, ch, r, g, b):
        """设置通道 WS2812 颜色 (R/G/B 各 0..255), 供 spi_stc_io_led (SET_LED) 调用.

        WS2812 颜色集中 PIN_9 虚拟槽 (PIN_VALID_MASK 外, 不能当标准 pwm 引脚配):
        F0[9]=pwm_period[9] (高字节R 低字节G), F1[9]=pwm_duty[9] (=B); 触发 PWM_EN
        bit9. PWM_EN 用 set_bits 安全 OR 置 bit9, 不清加热棒 bit0/风扇 bit4 的 PWM
        位; 仅 bit9 未置位时才发 FT_PWM_CFG (幂等, 之后调本方法不重复发). SPI 侧一次
        32-bit 写 F0[9](R/G)+F1[9](B), 任一变化即发 (未变重发同值, 从机不置脏不触发
        额外 bit-bang); 从机侧 F0[9] 走 FT_PWM_CFG, F1[9] 走 FT_PWM_DUTY, 各触发一次
        ws2812_update bit-bang. GRB 重排序由从机处理."""
        if self.set_bits_in_register((ch, REG_PWM_EN), 1 << 9):
            self.send_register_now((ch, REG_PWM_EN))
        rg = (r << 8) | g
        changed_f0 = self.set_register((ch, REG_PIN_F0_BASE + 9), rg)
        changed_f1 = self.set_register((ch, REG_PIN_F1_BASE + 9), b)
        if changed_f0 or changed_f1:
            self.send_register_now_32((ch, REG_PIN_F0_BASE + 9))

    def _spi_misaligned_32(self, ch, response, status):
        """32-bit 读错位检测: filler 在 resp[7] (16-bit 在 resp[5])."""
        if (status & STATUS_SPI_ERROR) and ch < NUM_CHANNELS:
            return True
        if len(response) >= 8 and response[7] != 0x00:
            return True
        return False

    def _read_with_retry_32(self, ch, reg_type):
        """32-bit 读 (8 字节): [CH, 0xC0|REG, 0,0,0,0,0,0] -> [d,d,STATUS,D0H,D0L,D1H,D1L,filler]
        错位自动重读. 返回 (v0, v1, status, response, retries). 32-bit 读仅诊断用."""
        req = [ch & 0xFF,
               (reg_type & 0x3F) | CMD_READ_BIT | CMD_SIZE32_BIT] + [0x00] * 6
        response = bytearray()
        v0 = 0
        v1 = 0
        status = 0
        retries = 0
        for _ in range(SPI_READ_RETRIES):
            params = self.spi_xfer(req)
            response = bytearray(params['response'])
            status = response[2]
            v0 = (response[3] << 8) | response[4]
            v1 = (response[5] << 8) | response[6]
            if not self._spi_misaligned_32(ch, response, status):
                return v0, v1, status, response, retries
            retries += 1
        reactor = self._printer.get_reactor()
        now = reactor.monotonic()
        if now - self._last_misalign_log > 5.0:
            self._last_misalign_log = now
            logging.warning(
                "spi_stc_io '%s': SPI 32-bit 读持续错位 (CH%d reg=0x%02X, %d 次重读仍异常) "
                "- 查 SS(P1.2) 线噪声/上拉/接线",
                self._name, ch, reg_type, SPI_READ_RETRIES)
        return v0, v1, status, response, retries

    def read_register_32_with_status(self, key):
        """32-bit 读 F0[n]+F1[n]: 返回 (value0, value1, status).
        key = (ch, REG_PIN_F0_BASE+n)."""
        ch, reg_type = key
        v0, v1, status, _r, _rt = self._read_with_retry_32(ch, reg_type)
        return v0, v1, status

    # ---- 整端口操作 (供自定义模块一次操作整通道 16 个引脚) ----
    # 这些 API 绕过单引脚 RMW, 直接以 16 位值读写整端口, 用于需要原子地
    # 同时翻转多个引脚或一次刷新整个端口的场景.

    def set_port_dir(self, ch, value, print_time=None):
        if self.set_register((ch, REG_DIR), value):
            self._send_key((ch, REG_DIR), print_time)

    def set_port_data(self, ch, value, print_time=None):
        if self.set_register((ch, REG_DATA), value):
            self._send_key((ch, REG_DATA), print_time)

    def set_port_pullup(self, ch, value, print_time=None):
        if self.set_register((ch, REG_PULLUP), value):
            self._send_key((ch, REG_PULLUP), print_time)

    def read_port(self, ch):
        """读整通道 INPUT: 返回 (value16, status)"""
        return self.read_register_with_status((ch, REG_INPUT))

    def _send_key(self, key, print_time):
        if print_time is None:
            self.send_register_now(key)
        else:
            self.send_register(key, print_time)


# ============================================================================
# 数字输出
# ============================================================================
class SPIStcIO_digital_out(object):
    def __init__(self, expander, pin_params, ch, pin_num):
        self._expander = expander
        self._mcu = expander.get_mcu()
        self._ch = ch
        self._pin_num = pin_num
        self._bitmask = 1 << pin_num
        self._pin = pin_params['pin']
        self._invert = pin_params['invert']
        self._mcu.register_config_callback(self._build_config)
        self._start_value = self._shutdown_value = self._invert
        self._max_duration = 0.  # 默认不启用看门狗 (普通 LED/输出保持); 配 maximum_mcu_duration (加热器) 时 setup_max_duration 设值才启用
        # 主机侧看门狗 (仅当 max_duration>0 时启用): 若超过 max_duration 未收到
        # 新的 set_digital, 强制关断到 off. 注意: 这是主机侧看门狗, 只能保护
        # 主机卡死, 不能保护 MCU<->STC32G SPI 链路掉线 (那需 STC32G 固件侧
        # 实现 SPI 超时安全态).
        self._watchdog_timer = None
        self._wd_logged = False
        # DIR=0 -> 输出; 同时关 PWM_EN / ADC_EN 防误配
        self._expander.clear_bits_in_register((ch, REG_DIR), self._bitmask)
        self._expander.clear_bits_in_register((ch, REG_PWM_EN), self._bitmask)
        self._expander.clear_bits_in_register((ch, REG_ADC_EN), self._bitmask)

    def _build_config(self):
        # digital_out 允许带 max_duration (可用于加热器等), 由主机侧看门狗提供
        # 超时关断保护. 不再拒绝.
        if self._max_duration:
            reactor = self._mcu.get_printer().get_reactor()
            self._watchdog_timer = reactor.register_timer(
                self._watchdog_event, reactor.NEVER)

    def get_mcu(self):
        return self._mcu

    def setup_max_duration(self, max_duration):
        self._max_duration = max_duration

    def setup_start_value(self, start_value, shutdown_value):
        self._start_value = (not not start_value) ^ self._invert
        self._shutdown_value = self._invert
        if self._start_value:
            self._expander.set_bits_in_register((self._ch, REG_DATA),
                                                self._bitmask)
        else:
            self._expander.clear_bits_in_register((self._ch, REG_DATA),
                                                  self._bitmask)

    def _apply_digital(self, value, print_time):
        """改 DATA 位并在变化时按 print_time 整端口下发; 返回是否变化"""
        if int(value) ^ self._invert:
            changed = self._expander.set_bits_in_register(
                (self._ch, REG_DATA), self._bitmask)
        else:
            changed = self._expander.clear_bits_in_register(
                (self._ch, REG_DATA), self._bitmask)
        if changed:
            self._expander._defer_write((self._ch, REG_DATA), print_time)
        return changed

    def _arm_watchdog(self, print_time):
        """把看门狗重置到 print_time + max_duration 触发"""
        if not self._watchdog_timer:
            return
        reactor = self._mcu.get_printer().get_reactor()
        mono = reactor.monotonic()
        ptnow = self._mcu.estimated_print_time(mono)
        # print_time 可能在未来 (lookahead), 看门狗在该命令生效后 max_duration 触发
        fire = mono + max(0., print_time - ptnow) + self._max_duration
        reactor.update_timer(self._watchdog_timer, fire)
        self._wd_logged = False  # 主机恢复发命令, 允许下次失联再记一次

    def _watchdog_event(self, eventtime):
        # 超时未收到新命令: 强制关断到 off (尊重 invert), 即时下发, 不重新计时
        if not self._wd_logged:
            logging.warning(
                "spi_stc_io '%s' P%d.%d watchdog: no update within %.3fs, "
                "forcing pin OFF", self._expander._name,
                self._ch, self._pin_num, self._max_duration)
            self._wd_logged = True
        pt = self._mcu.estimated_print_time(eventtime)
        self._apply_digital(0., pt)
        return self._mcu.get_printer().get_reactor().NEVER

    def set_digital(self, print_time, value):
        self._apply_digital(value, print_time)
        if self._watchdog_timer:
            self._arm_watchdog(print_time)

    def set_pwm(self, print_time, value, cycle_time=None):
        # 兼容 fan.py 等以 set_pwm(0/1) 调用 digital_out 的场景
        self.set_digital(print_time, value >= 0.5)


# ============================================================================
# 数字输入 (主机侧轮询, 不能用于 endstop)
# ============================================================================
class SPIStcIO_digital_in(object):
    def __init__(self, expander, pin_params, ch, pin_num):
        self._expander = expander
        self._mcu = expander.get_mcu()
        self._ch = ch
        self._pin_num = pin_num
        self._bitmask = 1 << pin_num
        self._pin = pin_params['pin']
        self._invert = pin_params['invert']
        self._last_value = False

        # DIR=1 输入, 默认上拉, 关 PWM/ADC
        self._expander.set_bits_in_register((ch, REG_DIR), self._bitmask)
        self._expander.set_bits_in_register((ch, REG_PULLUP), self._bitmask)
        self._expander.clear_bits_in_register((ch, REG_PWM_EN), self._bitmask)
        self._expander.clear_bits_in_register((ch, REG_ADC_EN), self._bitmask)

        self._expander.register_input_callback(
            ch, self._bitmask, self._invert, self._on_state_change)

    def get_mcu(self):
        return self._mcu

    def setup_internal_pullup(self, pullup):
        if pullup:
            self._expander.set_bits_in_register(
                (self._ch, REG_PULLUP), self._bitmask)
        else:
            self._expander.clear_bits_in_register(
                (self._ch, REG_PULLUP), self._bitmask)
        # connect 之前由 handle_connect 统一下发, 之后即时下发
        self._expander.send_register_now((self._ch, REG_PULLUP))

    def _on_state_change(self, eventtime, value):
        self._last_value = value

    def get_last_value(self):
        return self._last_value


# ============================================================================
# 硬件 PWM (STC8H 小板执行, STC32G 转发配置)
# ============================================================================
class SPIStcIO_pwm(object):
    def __init__(self, expander, pin_params, ch, pin_num):
        self._expander = expander
        self._mcu = expander.get_mcu()
        self._ch = ch
        self._pin_num = pin_num
        self._bitmask = 1 << pin_num
        self._duty_key = (ch, REG_PIN_F1_BASE + pin_num)
        self._period_key = (ch, REG_PIN_F0_BASE + pin_num)
        self._data_key = (ch, REG_DATA)
        self._pin = pin_params['pin']
        self._invert = pin_params['invert']
        self._mcu.register_config_callback(self._build_config)
        self._start_value = self._shutdown_value = float(self._invert)
        self._max_duration = 0.
        # 默认数字/bang-bang (加热器 software_pwm): 用 DATA 位, 不开 PWM_EN.
        # setup_cycle_time(hardware_pwm=True) 切到固件 PWM (servo/output_pin).
        self._hardware_pwm = False
        self._cycle_time = 0.
        self._pwm_period_unit = expander._pwm_period_unit
        # 主机侧看门狗 (数字模式 + max_duration 时启用): 超时强制 DATA=off
        self._watchdog_timer = None
        self._wd_logged = False
        # DIR=0 输出, 关 ADC/上拉. PWM_EN 在 _build_config 按模式决定 (数字模式不开).
        self._expander.clear_bits_in_register((ch, REG_DIR), self._bitmask)
        self._expander.clear_bits_in_register((ch, REG_PULLUP), self._bitmask)
        self._expander.clear_bits_in_register((ch, REG_ADC_EN), self._bitmask)

    def _build_config(self):
        if self._hardware_pwm:
            # 固件 PWM (servo/output_pin hardware_pwm=True): PWM_EN=1, 写 PWM_PERIOD/DUTY.
            # 此模式无主机看门狗, 固件 spi_watchdog 也不清 PWM_DUTY -> 不要用于加热器.
            self._expander.set_bits_in_register((self._ch, REG_PWM_EN), self._bitmask)
            self._expander.set_register(self._duty_key, 0)
            self._write_period(self._cycle_time)
        else:
            # 数字/bang-bang (加热器 software_pwm): 不开 PWM_EN, 用 DATA 位.
            # 主机 max_duration 看门狗超时强制 DATA=off (主机卡死保护);
            # 固件 spi_watchdog_check (2s 无 SPI) 清 DATA 兜底主机崩溃.
            # 注意: 仅非反相加热器崩溃安全 -- 反相脚 (!) DATA=0=导通, 固件清 0 反而加热,
            # 须配硬件栅极下拉使关断态=0.
            if self._max_duration:
                reactor = self._mcu.get_printer().get_reactor()
                self._watchdog_timer = reactor.register_timer(
                    self._watchdog_event, reactor.NEVER)

    def _apply_digital(self, value, print_time):
        """改 DATA 位 (逻辑 value, 尊重 invert: int(bool(value))^invert), 变化时整端口下发"""
        if int(bool(value)) ^ self._invert:
            changed = self._expander.set_bits_in_register(
                self._data_key, self._bitmask)
        else:
            changed = self._expander.clear_bits_in_register(
                self._data_key, self._bitmask)
        if changed:
            self._expander._defer_write(self._data_key, print_time)
        return changed

    def _arm_watchdog(self, print_time):
        """把看门狗重置到 print_time + max_duration 触发 (仅数字模式)"""
        if not self._watchdog_timer:
            return
        reactor = self._mcu.get_printer().get_reactor()
        mono = reactor.monotonic()
        ptnow = self._mcu.estimated_print_time(mono)
        fire = mono + max(0., print_time - ptnow) + self._max_duration
        reactor.update_timer(self._watchdog_timer, fire)
        self._wd_logged = False

    def _watchdog_event(self, eventtime):
        # 超时未收到新 set_pwm: 强制逻辑 off (尊重 invert), 即时下发, 不重新计时
        if not self._wd_logged:
            logging.warning(
                "spi_stc_io '%s' P%d.%d pwm(bang-bang) watchdog: no update "
                "within %.3fs, forcing OFF", self._expander._name,
                self._ch, self._pin_num, self._max_duration)
            self._wd_logged = True
        pt = self._mcu.estimated_print_time(eventtime)
        self._apply_digital(0, pt)
        return self._mcu.get_printer().get_reactor().NEVER

    def _write_period(self, cycle_time):
        period_ticks = int(cycle_time / self._pwm_period_unit + 0.5)
        if period_ticks < 1:
            period_ticks = 1
        if period_ticks > 0xFFFF:
            logging.warning(
                "spi_stc_io '%s' P%d.%d cycle_time=%.4fs -> %d ticks > 65535, "
                "clamped (lower freq not supported)",
                self._expander._name, self._ch,
                self._pin_num, cycle_time, period_ticks)
            period_ticks = 0xFFFF
        self._expander.set_register(self._period_key, period_ticks)

    def _period_ticks(self):
        """当前 cycle_time 换算的 PWM_PERIOD (tick, pwm_period_unit 单位). 与固件 counter/period 同单位.
        duty 直接以 tick 下发 (0..period): 调光分辨率 = period tick 数, duty 永远 <= period 不会饱和."""
        pt = int(self._cycle_time / self._pwm_period_unit + 0.5)
        if pt < 1:
            pt = 1
        return pt

    def get_mcu(self):
        return self._mcu

    def setup_max_duration(self, max_duration):
        self._max_duration = max_duration

    def setup_cycle_time(self, cycle_time, hardware_pwm=False):
        self._cycle_time = cycle_time
        self._hardware_pwm = hardware_pwm

    def setup_start_value(self, start_value, shutdown_value):
        if self._hardware_pwm:
            if self._invert:
                start_value = 1. - start_value
                shutdown_value = 1. - shutdown_value
            self._start_value = max(0., min(1., start_value))
            self._shutdown_value = max(0., min(1., shutdown_value))
            # duty 以 period tick 为单位 (0..period), 与固件 counter/period 同单位.
            duty = int(self._start_value * self._period_ticks() + 0.5)
            self._expander.set_register(self._duty_key, duty)
        else:
            # 数字模式: 缓存 DATA 位 (逻辑 start_value, 尊重 invert), connect 时统一下发
            self._start_value = (not not start_value) ^ self._invert
            self._shutdown_value = self._invert
            if self._start_value:
                self._expander.set_bits_in_register(self._data_key, self._bitmask)
            else:
                self._expander.clear_bits_in_register(self._data_key, self._bitmask)

    def next_aligned_print_time(self, print_time, allow_early=0.):
        # 硬件 PWM 由 STC8H 定时器自维持; 数字模式无需对齐 -- 均直接返回
        return print_time

    def set_pwm(self, print_time, value, cycle_time=None):
        if self._hardware_pwm:
            if self._invert:
                value = 1. - value
            period_changed = (cycle_time is not None
                               and cycle_time != self._cycle_time)
            if period_changed:
                self._cycle_time = cycle_time
                self._write_period(cycle_time)  # 缓存 F0 (period), 不单独发
            # PWM_DUTY[n] (period tick 0..period, 与固件 counter 同单位)
            v = int(max(0., min(1., value)) * self._period_ticks() + 0.5)
            self._expander.set_register(self._duty_key, v)  # 缓存 F1 (duty)
            if period_changed:
                # period+duty 都变: 一次 32-bit 写 F0[n]+F1[n] (原子, 省一次 SPI 事务)
                self._expander.send_register_32(self._period_key, print_time)
            else:
                # 仅 duty 变: 16-bit 写 F1[n]
                self._expander._defer_write(self._duty_key, print_time)
        else:
            # 数字/bang-bang: DATA 位 (value>=0.5 视为 on). _apply_digital 内部处理 invert.
            # 加热器须用 control=watermark (PID 模拟值会被量化成开关).
            self._apply_digital(value >= 0.5, print_time)
            if self._watchdog_timer:
                self._arm_watchdog(print_time)


# ============================================================================
# ADC (主机侧轮询, STC8H 小板执行采样)
# ============================================================================
class SPIStcIO_adc(object):
    """
    ADC 引脚 - 主机侧轮询, STC8H 12-bit 采样

    * 8 真 IO 脚 (P?0,2~8) 均支持 (取消分区), 引脚到 STC8H ADC 通道的映射由小板固件负责
    * 可用于加热器温度传感器 (extruder / heater_bed 的 sensor_pin):
      通过主机侧范围检查复刻 MCU 的 range_check_count 行为 —— ADC 值越界连续
      range_check_count 次, 主机 invoke_async_shutdown 关停加热器.
    * 注意: 主机侧范围检查只能保护"主机仍在运行且能读到值"; 若 MCU<->STC32G
      SPI 链路掉线导致读不到值, 应配合 digital_out 加热器引脚的主机侧看门狗
      (max_duration) 兜底, 或由 STC32G 固件侧 SPI 超时安全态保护.
    * 实现 Klipper MCU_adc 兼容接口, 但采样逻辑在主机侧运行.
    """

    def __init__(self, expander, pin_params, ch, pin_num):
        self._expander = expander
        self._mcu = expander.get_mcu()
        self.ch = ch
        self.pin_num = pin_num
        self._bitmask = 1 << pin_num
        self._pin = pin_params['pin']
        self._adc_max = expander._adc_max
        self._printer = expander._printer

        self._callback = None
        self._min_sample = 0.
        self._max_sample = 1.
        self._sample_time = 0.
        self._sample_count = 1
        self._report_time = 0.
        self._range_check_count = 0
        self._last_state = (0., 0.)
        self._has_valid_sample = False  # 曾读到 raw>0 (从机真实采样); False=启动竞态, raw==0 喂 -200 而非 0->高温
        self._invalid_count = 0        # 越界计数 (日志用)
        self._range_fault_count = 0    # 连续越界计数 (停机用)
        self._fault_triggered = False  # 已触发停机, 避免重复
        self._warmup_end = -1.0        # range-check 启动预热截止 (print_time); <0 尚未首次采样

        # ADC 使能, DIR=1 输入, 关上拉/PWM
        self._expander.set_bits_in_register((ch, REG_ADC_EN), self._bitmask)
        self._expander.set_bits_in_register((ch, REG_DIR), self._bitmask)
        self._expander.clear_bits_in_register((ch, REG_PULLUP), self._bitmask)
        self._expander.clear_bits_in_register((ch, REG_PWM_EN), self._bitmask)

        self._expander.register_adc_channel(self)

    def get_mcu(self):
        return self._mcu

    def setup_adc_sample(self, report_time, sample_time=0., sample_count=1,
                         batch_num=1, minval=0., maxval=1.,
                         range_check_count=0):
        # range_check_count>0 表示该 ADC 做加热器温度监测: 主机侧范围检查会在
        # 连续越界 range_check_count 次时 invoke_async_shutdown 关停加热器.
        self._report_time = report_time
        self._sample_time = sample_time
        self._sample_count = max(1, sample_count)
        self._min_sample = minval
        self._max_sample = maxval
        self._range_check_count = range_check_count
        # 时基修正: report_time 此前存而不用 (实际按 adc_poll_period 走) ->
        # [gcode_button] analog 请求 10ms 却按 300ms 采样. 收紧共享轮询周期到
        # min(配置, report_time), 见 SPIStcIO._tighten_adc_poll_period.
        self._expander._tighten_adc_poll_period(report_time)

    def setup_adc_callback(self, callback):
        self._callback = callback

    def get_last_value(self):
        return self._last_state

    def _arm_warmup(self, eventtime):
        """首次 ADC 活动时锚定 range-check 预热截止时刻 (print_time + ADC_RANGE_WARMUP).
        锚定在首次采样而非首次故障: 真实运行中故障不受预热延迟影响. process_sample 与
        _note_fault (read_fault 先于首次 sample 时) 均调用, 幂等."""
        if self._warmup_end < 0.0:
            self._warmup_end = eventtime + ADC_RANGE_WARMUP

    def _note_fault(self, eventtime, value, raw, is_read_fault=False):
        """记录一次越界/读失败, 达到 range_check_count 则主机停机.

        启动预热期内 (ADC_RANGE_WARMUP) 不累计: 从机 adc_val 上电为 0, 首帧轮询可能跑
        在从机首次采样之前, 0 是启动竞态非真故障. 预热过期后恢复正常计数."""
        if not self._range_check_count or self._fault_triggered:
            return
        self._arm_warmup(eventtime)
        if eventtime < self._warmup_end:
            return  # 启动竞态: 从机尚未产出有效采样, 不计故障
        self._range_fault_count += 1
        if self._range_fault_count >= self._range_check_count:
            self._fault_triggered = True
            self._printer.invoke_async_shutdown(
                "spi_stc_io ADC P%d.%d out of range / read fault: %d "
                "consecutive (range_check_count=%d, value=%.3f, "
                "min=%.3f max=%.3f)" % (
                    self.ch, self.pin_num,
                    self._range_fault_count, self._range_check_count,
                    value, self._min_sample, self._max_sample))

    def process_sample(self, eventtime, raw):
        """由主类 _adc_poll_event 调用. raw: 0..adc_max"""
        self._arm_warmup(eventtime)
        # 加热器温度 ADC (range_check_count>0): raw==0 且 STATUS 正常 (非 STATUS_LINK_LOST
        # 主动断连) = 启动竞态 (从机刚上电 adc_val=0 未采样) / 恢复窗口 (影子未刷新) / 热敏短路.
        # 有有效采样 (_has_valid_sample): 保留末次真实温度 (恢复窗口/短路). 无有效采样 (启动竞态):
        # 喂 -200 (1.0, 断线方向) -- 非 0.0 (0->高温 1800+ 显示且可能触发 max_temp). 复位故障计数.
        # master 几轮 FT_POLL 刷新 adc_val 后自动喂真实值. 加热棒由从机本地 adc_val 的
        # heater_overtemp_off 兜底. 非加热器 ADC (range_check_count=0): 0 是有效读数, 正常处理.
        if raw == 0 and self._range_check_count:
            self._invalid_count = 0
            self._range_fault_count = 0
            if self._has_valid_sample:
                cb_value = self._last_state[1]  # 恢复窗口/短路: 末次真实温度
            else:
                cb_value = 1.0  # 启动竞态 (从机尚未采样): -200 (非 0.0->1800+)
            self._last_state = (eventtime, cb_value)
            if self._callback is not None:
                self._callback([(eventtime, cb_value)])
            return
        value = raw / self._adc_max
        self._has_valid_sample = True  # raw>0 = 从机真实采样
        cb_value = value
        if value < self._min_sample or value > self._max_sample:
            self._invalid_count += 1
            if self._invalid_count == 1 or self._invalid_count % 50 == 0:
                logging.warning(
                    "spi_stc_io ADC P%d.%d out of range: "
                    "%.3f (min=%.3f max=%.3f, raw=%d, count=%d)",
                    self.ch, self.pin_num, value,
                    self._min_sample, self._max_sample, raw, self._invalid_count)
            self._note_fault(eventtime, value, raw)
        else:
            self._invalid_count = 0
            self._range_fault_count = 0  # 恢复在范围内, 复位故障计数
        self._last_state = (eventtime, cb_value)
        if self._callback is not None:
            self._callback([(eventtime, cb_value)])

    def process_openwire(self, eventtime):
        """断线/失联 (STATUS_LINK_LOST): master on_rsp_timeout 已将 adc_val 影子清 0.
        NTC 接 GND 拓扑下断线 (开路) 方向 = -200° (cb_value=1.0). 用户要求: 小板断连 +
        ADC=0 -> 显示 -200. 喂 -200 让上位机显示断线温度; 复位越界/故障计数 (断线非越界
        故障, 不计停机); 更新 _last_state 保持传感器新鲜 (避免 get_temp 因 QUELL_STALE_TIME
        返回 0). 加热棒由从机 heater_safety_off (链路掉线) / heater_overtemp_off (ADC<90)
        强制关断兜底, 不会误开热. 恢复后 ADC 回真实值, process_sample 自动续采 (自动恢复温度).
        未配 verify_heater, -200 不会触发加热器 fault.
        注意: _last_state 只刷新时间戳不覆盖 value (保留断连前真实末次), 供恢复窗口
        (status OK, raw==0) process_sample 喂末次温度 (用户要求: 恢复->末次温度)."""
        self._arm_warmup(eventtime)
        self._invalid_count = 0
        self._range_fault_count = 0
        if self._range_check_count:
            cb_value = 1.0  # 加热器 ADC: 断线方向 -200° (喂 callback 显示)
        else:
            cb_value = self._last_state[1]  # 非加热器 ADC: 保留末次值
        self._last_state = (eventtime, self._last_state[1])  # 时间戳刷新, value 保留末次
        if self._callback is not None:
            self._callback([(eventtime, cb_value)])

    def process_read_fault(self, eventtime):
        """SPI 读 ADC 失败 (host<->master 链路故障 = 运行中断链): 读不到值. 用户要求:
        运行中断链 -> 显示上次温度. 喂末次值保持传感器新鲜 (避免 get_temp 返回 0), 仍计
        range fault (持续读失败达 range_check_count 则停机 -- 安全兜底; brief glitch 不触发,
        重新连接后自动恢复). 加热棒由 master spi_watchdog (2s 无 host 通信) 关断兜底."""
        self._arm_warmup(eventtime)
        if self._range_check_count and not self._fault_triggered:
            # 加热器 ADC: 喂末次温度 (显示上次温度, 传感器新鲜) + 计故障 (持续失败才停机)
            self._last_state = (eventtime, self._last_state[1])
            if self._callback is not None:
                self._callback([(eventtime, self._last_state[1])])
            self._note_fault(eventtime, -1.0, -1, is_read_fault=True)
        # 非加热器 ADC: 原行为 (不计故障不喂)


# ============================================================================
# G-code 查询命令 (单例 - 所有 spi_stc_io 实例共用)
# ============================================================================
class SPIStcIOQuery:
    def __init__(self, printer):
        self._printer = printer
        # STC_IO_PERF 频率计算用: 上次 loopCount / 时刻
        self._last_perf_loopcnt = None
        self._last_perf_mono = None
        self._printer.register_event_handler(
            "klippy:connect", self._handle_connect)

    def _handle_connect(self):
        gcode = self._printer.lookup_object("gcode")
        gcode.register_command("STC_IO_READ", self.cmd_STC_IO_READ,
                               desc=self.cmd_STC_IO_READ_help)
        gcode.register_command("STC_IO_READ_RAW",
                               self.cmd_STC_IO_READ_RAW,
                               desc=self.cmd_STC_IO_READ_RAW_help)
        gcode.register_command("STC_IO_REG_TEST",
                               self.cmd_STC_IO_REG_TEST,
                               desc=self.cmd_STC_IO_REG_TEST_help)
        gcode.register_command("STC_IO_SPI_TEST",
                               self.cmd_STC_IO_SPI_TEST,
                               desc=self.cmd_STC_IO_SPI_TEST_help)
        gcode.register_command("STC_IO_PERF",
                               self.cmd_STC_IO_PERF,
                               desc=self.cmd_STC_IO_PERF_help)
        gcode.register_command("STC_IO_ADC",
                               self.cmd_STC_IO_ADC,
                               desc=self.cmd_STC_IO_ADC_help)
        gcode.register_command("STC_IO_ADC_EN",
                               self.cmd_STC_IO_ADC_EN,
                               desc=self.cmd_STC_IO_ADC_EN_help)
        gcode.register_command("STC_IO_STATS",
                               self.cmd_STC_IO_STATS,
                               desc=self.cmd_STC_IO_STATS_help)

    def _get_expanders(self):
        result = {}
        for name, obj in self._printer.lookup_objects("spi_stc_io"):
            parts = name.split()
            if len(parts) == 2 and isinstance(obj, SPIStcIO):
                result[parts[1]] = obj
        return result

    def _get_expander(self, gcmd):
        expanders = self._get_expanders()
        expander_name = gcmd.get('EXPANDER', None)
        if expander_name is None and len(expanders) == 1:
            expander_name = list(expanders.keys())[0]
        if expander_name not in expanders:
            raise gcmd.error("Unknown expander '%s'. Available: %s"
                             % (expander_name,
                                ', '.join(expanders.keys()) or '<none>'))
        return expander_name, expanders[expander_name]

    def _parse_channel(self, gcmd):
        """解析 CHANNEL=<P0..P10|0..10> -> ch"""
        ch_str = gcmd.get('CHANNEL')
        if ch_str is None:
            raise gcmd.error("Missing parameter 'CHANNEL'")
        ch_str = ch_str.strip()
        if ch_str[:1].upper() == 'P':
            # P0..P10 (P + 通道号, 通道号 = SPI CH 字节 = P 号)
            try:
                ch = int(ch_str[1:], 0)
            except ValueError:
                raise gcmd.error("Invalid CHANNEL '%s' (expect P0..P10 or 0..10)"
                                 % ch_str)
        else:
            try:
                ch = int(ch_str, 0)
            except ValueError:
                raise gcmd.error("Invalid CHANNEL '%s' (expect P0..P10 or 0..10)"
                                 % ch_str)
        if ch < 0 or ch >= NUM_CHANNELS:
            raise gcmd.error("CHANNEL out of range (0-%d)" % (NUM_CHANNELS - 1))
        return ch

    def _format_bytes(self, data):
        return ' '.join(['0x%02X' % (b & 0xFF) for b in data])

    def _write_readback(self, expander, ch, reg, value):
        key = (ch, reg)
        expander.set_register(key, value)
        expander.send_register_now(key)
        return expander.read_register_with_status(key)

    cmd_STC_IO_READ_help = (
        "读取 spi_stc_io 扩展器某通道方向/输出/输入寄存器状态 "
        "(REG=INPUT|DATA|DIR, 可组合, 默认 INPUT)")

    def cmd_STC_IO_READ(self, gcmd):
        """用法: STC_IO_READ EXPANDER=<名称> CHANNEL=<P0..P10|0..10>
                   [REG=INPUT|DATA|DIR|...] [PIN=<0..11|ALL>]

        REG 选择打印哪些 12 位寄存器 (默认 INPUT, 可用 | 组合多个):
          INPUT  输入寄存器 (0x04, 只读; 输出脚被固件跳过故恒 0)
          DATA   输出数据寄存器 (0x02; SET_PIN 写的就是它, 主控影子缓存)
          DIR    方向寄存器 (0x01; bit=1 输入, bit=0 输出)
        例: REG=DIR|DATA|INPUT 一条命令看全 (方向+输出缓存+输入状态)
        """
        expander_name, expander = self._get_expander(gcmd)
        ch = self._parse_channel(gcmd)

        # 解析 REG: DIR / DATA / INPUT 任意组合. 默认 INPUT (向后兼容)
        reg_str = gcmd.get('REG', 'INPUT').upper()
        wanted = set()
        for tok in reg_str.split('|'):
            tok = tok.strip()
            if tok in ('DIR', 'DATA', 'INPUT'):
                wanted.add(tok)
            elif tok:
                raise gcmd.error(
                    "REG '%s' invalid - expect DIR/DATA/INPUT (e.g. DIR|DATA|INPUT)"
                    % reg_str)
        if not wanted:
            raise gcmd.error("REG '%s' empty" % reg_str)

        # 解析 PIN
        pin_str = gcmd.get('PIN', 'ALL').upper()
        if pin_str == 'ALL':
            pin_iter = range(PINS_PER_CHANNEL)
        else:
            try:
                pin_num = int(pin_str)
            except ValueError:
                raise gcmd.error("PIN must be 0-11 or ALL")
            if pin_num < 0 or pin_num >= PINS_PER_CHANNEL:
                raise gcmd.error("PIN out of range (0-%d)"
                                 % (PINS_PER_CHANNEL - 1))
            pin_iter = [pin_num]

        # 按需读寄存器并打摘要行 (顺序固定 DIR -> DATA -> INPUT)
        vals = {}  # name -> (value, status)
        for name, reg in (('DIR', REG_DIR), ('DATA', REG_DATA), ('INPUT', REG_INPUT)):
            if name in wanted:
                v, st = expander.read_register_with_status((ch, reg))
                vals[name] = (v, st)
                gcmd.respond_info(
                    "spi_stc_io '%s' P%d_%s: 0x%04X  STATUS: 0x%02X"
                    % (expander_name, ch, name, v, st))

        # per-pin 展开:
        #  单寄存器: 沿用原格式无前缀 (P3.0: HIGH/LOW; DIR 用 IN/OUT)
        #  多寄存器: 并排带前缀 (DIR=OUT DATA=HIGH INPUT=LOW)
        single = len(vals) == 1
        for i in pin_iter:
            if single:
                name = next(iter(vals))
                v = vals[name][0]
                if name == 'DIR':
                    label = "IN" if (v & (1 << i)) else "OUT"
                else:
                    label = "HIGH" if (v & (1 << i)) else "LOW"
                gcmd.respond_info("  P%d.%d: %s" % (ch, i, label))
            else:
                cols = []
                for name in ('DIR', 'DATA', 'INPUT'):
                    if name in vals:
                        v = vals[name][0]
                        if name == 'DIR':
                            cols.append("DIR=%s" % ("IN" if (v & (1 << i)) else "OUT"))
                        else:
                            cols.append("%s=%s" % (
                                name, "HIGH" if (v & (1 << i)) else "LOW"))
                gcmd.respond_info("  P%d.%d: %s" % (ch, i, " ".join(cols)))

    cmd_STC_IO_READ_RAW_help = "读取 spi_stc_io 原始 SPI 返回字节"

    def cmd_STC_IO_READ_RAW(self, gcmd):
        """用法: STC_IO_READ_RAW EXPANDER=<名称> CHANNEL=<P0..P10|0..10> REG=<hex> [COUNT=<n>]
        自动错位重读 (SS 毛刺等); retries>0 表示该次读发生了重读."""
        expander_name, expander = self._get_expander(gcmd)
        ch = self._parse_channel(gcmd)
        reg = gcmd.get('REG', parser=lambda v: int(v, 0), minval=0, maxval=0x7f)
        count = gcmd.get_int('COUNT', 6, minval=6, maxval=8)
        value, status, response, retries = expander._read_with_retry(ch, reg, count)
        msg = "spi_stc_io '%s' CH%d raw reg=0x%02X count=%d: %s" % (
            expander_name, ch, reg, count, self._format_bytes(response))
        if count >= 5:
            msg += "  decoded=0x%04X status=0x%02X" % (value, status)
        if retries:
            msg += "  retries=%d (错位重读)" % retries
        gcmd.respond_info(msg)

    cmd_STC_IO_REG_TEST_help = "测试 spi_stc_io 寄存器写入和读回"

    def cmd_STC_IO_REG_TEST(self, gcmd):
        """用法: STC_IO_REG_TEST EXPANDER=<名称> CHANNEL=<P0..P10|0..10> REG=<hex> VALUE=<hex>"""
        expander_name, expander = self._get_expander(gcmd)
        ch = self._parse_channel(gcmd)
        reg = gcmd.get('REG', parser=lambda v: int(v, 0), minval=0, maxval=0x7f)
        value = gcmd.get('VALUE', parser=lambda v: int(v, 0),
                         minval=0, maxval=0xffff)
        key = (ch, reg)
        expander.set_register(key, value)
        expander.send_register_now(key)
        read_value, status = expander.read_register_with_status(key)
        params = expander.spi_xfer(
            [ch & 0xFF, reg | CMD_READ_BIT, 0x00, 0x00, 0x00, 0x00])
        raw = bytearray(params['response'])
        gcmd.respond_info(
            "spi_stc_io '%s' CH%d reg 0x%02X write=0x%04X read=0x%04X "
            "status=0x%02X raw=%s"
            % (expander_name, ch, reg, value, read_value, status,
               self._format_bytes(raw)))

    cmd_STC_IO_ADC_help = "读取 spi_stc_io 某引脚 ADC 值 (CHANNEL + PIN, 12-bit 0..4095)"

    def cmd_STC_IO_ADC(self, gcmd):
        """用法: STC_IO_ADC [EXPANDER=<名称>] CHANNEL=<P0..P10|0..10> PIN=<0..11>

        读 F0[pin]=pwm_period[pin] (ADC 模式脚即 ADC_VAL), 取低 12 位 (0..4095).
        前提: 该脚已用 STC_IO_ADC_EN 使能 ADC, 否则从机不采样, 读到 0.
        无需 Klipper adc 配置: STC_IO_ADC_EN 写 ADC_EN 即标记通道 enabled, 主控默认
        FT_POLL 会把从机 adc_val 拉回影子, 本命令 SPI 读 F0[pin] 即得新鲜值."""
        expander_name, expander = self._get_expander(gcmd)
        ch = self._parse_channel(gcmd)
        pin = gcmd.get_int('PIN', minval=0, maxval=PINS_PER_CHANNEL - 1)
        raw, status = expander.read_register_with_status((ch, REG_PIN_F0_BASE + pin))
        val = raw & 0x0FFF
        gcmd.respond_info(
            "spi_stc_io '%s' CH%d PIN%d ADC = %d (0x%03X)  status=0x%02X"
            % (expander_name, ch, pin, val, val, status))

    cmd_STC_IO_ADC_EN_help = "使能/停用 spi_stc_io 某引脚 ADC (CHANNEL + PIN + ENABLE=0|1)"

    def cmd_STC_IO_ADC_EN(self, gcmd):
        """用法: STC_IO_ADC_EN [EXPANDER=<名称>] CHANNEL=<P0..P10|0..10> PIN=<0..11> [ENABLE=0|1]

        置位(ENABLE=1, 默认)/清零(ENABLE=0) ADC_EN 的对应 pin 位, 经 FT_ADC_CFG 下发小板.
        写 ADC_EN 即标记通道 enabled, 主控默认 FT_POLL 拉回 adc_val, 之后 STC_IO_ADC 可读.
        纯 G-code 使能任意远端引脚 ADC (setup_pin 不再校验引脚能力).
        非 ADC 硬件脚使能后读值为 0 (从机 pin_to_adc_chs 返回 0xFF 跳过采样), 无害."""
        expander_name, expander = self._get_expander(gcmd)
        ch = self._parse_channel(gcmd)
        pin = gcmd.get_int('PIN', minval=0, maxval=PINS_PER_CHANNEL - 1)
        enable = gcmd.get_int('ENABLE', 1, minval=0, maxval=1)
        bit = 1 << pin
        if enable:
            changed = expander.set_bits_in_register((ch, REG_ADC_EN), bit)
        else:
            changed = expander.clear_bits_in_register((ch, REG_ADC_EN), bit)
        if changed:
            expander.send_register_now((ch, REG_ADC_EN))
        adc_en = expander.reg_dict.get((ch, REG_ADC_EN), 0)
        gcmd.respond_info(
            "spi_stc_io '%s' CH%d PIN%d ADC %s (ADC_EN=0x%04X)"
            % (expander_name, ch, pin, "enabled" if enable else "disabled", adc_en))

    cmd_STC_IO_STATS_help = (
        "读取每通道链路可靠性统计: 发包总量 / 主机->小板丢包 / 小板->主机丢包 / 丢包率. "
        "CHANNEL 指定单通道; 省略则列出所有远端小板 P1..P10")

    def cmd_STC_IO_STATS(self, gcmd):
        """用法: STC_IO_STATS [EXPANDER=<名称>] [CHANNEL=<P0..P10|0..10>]

        读 STC32G 每通道链路可靠性统计 (经两次 32-bit SPI 读 0x25 + 0x26):
          - 发包总量 (32-bit, ch_tx_total): 主控向该通道小板累计发送的请求帧数; bit31=断链镜像.
          - 发送错误 (ch_tx_loss, 0x26 的 v0): 主机->小板丢包 = 小板 tx_err_count (请求 CRC错 + 帧断裂), POLL 回传.
          - 接受错误 (ch_rx_loss, 0x26 的 v1): 小板->主机丢包 = 主控侧应答超时 + 应答 CRC错.
        并据发包总量算丢包率 (loss/total). 断链期间 tx_loss 为末次 POLL 快照 (陈旧), rx_loss 持续累积.
        仅远端通道 P1..P10 有小板; 本地 P0 无小板 (恒 0).
        指定 CHANNEL 读单通道; 省略则列出远端小板 (跳过从未使用的空通道: 未配置引脚/
        WS2812 且发包=0 且未断链 -- 空通道不被使能轮询, 无有意义统计)."""
        expander_name, expander = self._get_expander(gcmd)
        ch_str = gcmd.get('CHANNEL', None)
        if ch_str is not None:
            chs = [self._parse_channel(gcmd)]
        else:
            # 省略 CHANNEL: 列出所有远端小板 (P1..P10, 跳过本地 P0 无小板)
            chs = [ch for ch in range(NUM_CHANNELS) if ch != LOCAL_CH]

        lines = []
        for ch in chs:
            try:
                v0, v1, _st = expander.read_register_32_with_status(
                    (ch, REG_DIAG_TX_TOTAL_LO))
                tx_total = ((v1 << 16) | v0) & 0xFFFFFFFF
                link_lost = (tx_total >> 31) & 1
                count = tx_total & 0x7FFFFFFF
                # 0x26 单次 32-bit 读: v0=发送错误(tx_loss), v1=接受错误(rx_loss)
                lv0, lv1, _stl = expander.read_register_32_with_status(
                    (ch, REG_DIAG_LOSS))
                tx_loss = lv0 & 0xFFFF
                rx_loss = lv1 & 0xFFFF
            except Exception as e:
                lines.append("  P%d: read failed: %s" % (ch, e))
                continue
            # 空通道 (未配置引脚/WS2812 且从未发包且未断链) 不列出
            if (count == 0 and not link_lost
                    and ch not in expander._used_channels):
                continue
            # 丢包率: count==0 时无法计算 (显示 "-")
            if count > 0:
                tx_rate_s = "%.4f%%" % (tx_loss * 100.0 / count)
                rx_rate_s = "%.4f%%" % (rx_loss * 100.0 / count)
            else:
                tx_rate_s = "-"
                rx_rate_s = "-"
            link_s = "是" if link_lost else "否"
            lines.append(
                "  P%d: 发包=%d  断链=%s  主机->小板丢包=%d (%s)  小板->主机丢包=%d (%s)"
                % (ch, count, link_s, tx_loss, tx_rate_s, rx_loss, rx_rate_s))
        gcmd.respond_info(
            "spi_stc_io '%s' 链路可靠性统计:\n%s"
            % (expander_name, "\n".join(lines)))

    cmd_STC_IO_SPI_TEST_help = "检测 Klipper MCU 与 STC32G 的 SPI 通信"

    def cmd_STC_IO_SPI_TEST(self, gcmd):
        """用法: STC_IO_SPI_TEST [EXPANDER=<名称>] [PIN=<0..7>] [TOGGLE=0|1]

        使用 STC32G 本地节点 P0(CH0/P2.0-P2.7) 做写后读回检测:
        1) 读出 P0 DIR/DATA/PULLUP 原值;
        2) 写入两组 DATA 测试花样并读回;
        3) 可选把 P0<PIN> 短暂拉低/拉高, 方便观察板载 LED;
        4) 恢复原值.
        """
        expander_name, expander = self._get_expander(gcmd)
        pin = gcmd.get_int('PIN', 1, minval=0, maxval=7)
        do_toggle = gcmd.get_int('TOGGLE', 1, minval=0, maxval=1)
        bit = 1 << pin
        ch = LOCAL_CH
        failures = []

        try:
            old_dir, st_dir = expander.read_register_with_status((ch, REG_DIR))
            old_data, st_data = expander.read_register_with_status((ch, REG_DATA))
            old_pullup, st_pullup = expander.read_register_with_status(
                (ch, REG_PULLUP))
        except Exception as e:
            raise gcmd.error(
                "spi_stc_io '%s' SPI TEST FAIL: unable to read P0 "
                "registers: %s" % (expander_name, e))

        old_dir &= 0x00FF
        old_data &= 0x00FF
        old_pullup &= 0x00FF
        if st_dir or st_data or st_pullup:
            failures.append("initial status DIR/DATA/PULLUP = 0x%02X/0x%02X/0x%02X"
                            % (st_dir, st_data, st_pullup))

        test_dir = old_dir & (~bit & 0x00FF)
        test_pullup = old_pullup & (~bit & 0x00FF)
        pattern_a = old_data ^ bit
        pattern_b = old_data
        if pattern_a == pattern_b:
            pattern_a ^= bit

        try:
            rb_dir, st = self._write_readback(expander, ch, REG_DIR, test_dir)
            if (rb_dir & 0x00FF) != test_dir or st:
                failures.append("DIR write/read mismatch: wrote=0x%02X read=0x%02X status=0x%02X"
                                % (test_dir, rb_dir & 0x00FF, st))
            rb_pullup, st = self._write_readback(expander, ch, REG_PULLUP,
                                                 test_pullup)
            if (rb_pullup & 0x00FF) != test_pullup or st:
                failures.append("PULLUP write/read mismatch: wrote=0x%02X read=0x%02X status=0x%02X"
                                % (test_pullup, rb_pullup & 0x00FF, st))
            rb_data_a, st_a = self._write_readback(expander, ch, REG_DATA,
                                                   pattern_a)
            rb_data_b, st_b = self._write_readback(expander, ch, REG_DATA,
                                                   pattern_b)
            if (rb_data_a & 0x00FF) != pattern_a or st_a:
                failures.append("DATA pattern A mismatch: wrote=0x%02X read=0x%02X status=0x%02X"
                                % (pattern_a, rb_data_a & 0x00FF, st_a))
            if (rb_data_b & 0x00FF) != pattern_b or st_b:
                failures.append("DATA pattern B mismatch: wrote=0x%02X read=0x%02X status=0x%02X"
                                % (pattern_b, rb_data_b & 0x00FF, st_b))

            if do_toggle:
                reactor = expander._printer.get_reactor()
                off_value = old_data & (~bit & 0x00FF)
                on_value = old_data | bit
                self._write_readback(expander, ch, REG_DATA, off_value)
                reactor.pause(reactor.monotonic() + 0.25)
                self._write_readback(expander, ch, REG_DATA, on_value)
                reactor.pause(reactor.monotonic() + 0.25)
                self._write_readback(expander, ch, REG_DATA, old_data)
        except Exception as e:
            failures.append("SPI transfer exception: %s" % (e,))
        finally:
            try:
                expander.set_register((ch, REG_DATA), old_data)
                expander.send_register_now((ch, REG_DATA))
                expander.set_register((ch, REG_PULLUP), old_pullup)
                expander.send_register_now((ch, REG_PULLUP))
                expander.set_register((ch, REG_DIR), old_dir)
                expander.send_register_now((ch, REG_DIR))
            except Exception as e:
                failures.append("restore P0 registers failed: %s" % (e,))

        if failures:
            raise gcmd.error(
                "spi_stc_io '%s' SPI TEST FAIL on P0.%d: %s"
                % (expander_name, pin, "; ".join(failures)))
        gcmd.respond_info(
            "spi_stc_io '%s' SPI TEST PASS: Klipper MCU <-> STC32G "
            "read/write OK via P0.%d (old DIR=0x%02X DATA=0x%02X PULLUP=0x%02X)"
            % (expander_name, pin, old_dir, old_data, old_pullup))

    cmd_STC_IO_PERF_help = (
        "读取 STC32G 主循环性能: maxLoopTime(单次最大循环间隔us, 读后清零) 与 "
        "loopCount(累计循环数), 并据两次调用差值算主循环频率")

    def cmd_STC_IO_PERF(self, gcmd):
        """用法: STC_IO_PERF [EXPANDER=<名称>]

        读固件 maxLoopTime / loopCount (各一次 32-bit 读, LO+HI 原子取值, 经 SPI 诊断 reg 0x20/0x22).
        读 maxLoopTime 即触发固件清零 (max-reset) -> 下次报清零后重新累积的峰值.
        loopCount 累计不清零, 据两次调用差值算主循环频率 (Hz / 周期us).

        用裸 spi_transfer 单次 32-bit 读 (不走 _read_with_retry_32): 读 MAXLOOP 即清零,
        重读会把清零后的值当高16位拼错. ch=LOCAL_CH 本地节点, 不触发远端小板通信."""
        expander_name, expander = self._get_expander(gcmd)
        ch = LOCAL_CH

        def _read_diag_32(reg):
            # 32-bit 原子读: [ch, 0xC0|reg, 0,0,0,0,0,0] -> [d,d,STATUS,LO_H,LO_L,HI_H,HI_L,filler]
            params = expander.spi_xfer([ch, reg | CMD_READ_BIT | CMD_SIZE32_BIT,
                                        0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
            resp = bytearray(params['response'])
            lo = (resp[3] << 8) | resp[4]
            hi = (resp[5] << 8) | resp[6]
            return (hi << 16) | lo

        maxloop = _read_diag_32(REG_DIAG_MAXLOOP_LO)
        loopcnt = _read_diag_32(REG_DIAG_LOOPCNT_LO)

        reactor = expander._printer.get_reactor()
        now = reactor.monotonic()
        freq_str = ""
        if self._last_perf_mono is not None:
            dt = now - self._last_perf_mono
            dloop = (loopcnt - self._last_perf_loopcnt) & 0xFFFFFFFF
            if dt > 0 and dloop > 0:
                freq = dloop / dt
                freq_str = "\n  loop freq ~ %.1f kHz (%.1f us/loop) over last %.2fs" % (
                    freq / 1000.0, 1e6 / freq, dt)
        self._last_perf_loopcnt = loopcnt
        self._last_perf_mono = now

        gcmd.respond_info(
            "spi_stc_io '%s' PERF: maxLoopTime=%d us  loopCount=%d%s"
            % (expander_name, maxloop, loopcnt, freq_str))


# ============================================================================
# 卫星模块: 无独立 .py 文件, 由 load_config_prefix 统一扫描创建 (klippy 对无对应
# 模块文件的配置节静默跳过, 参见 display.py 读 [display_data] 的同一机制).
# 配置节写法与独立文件时期完全相同: [spi_stc_io_led x] / [spi_stc_io_button x] /
# [spi_stc_io_filament_sensor x]. 注意: 卫星节须放在对应 [spi_stc_io <名称>] 节之后
# (按钮/断料传感器在配置期解析引脚, 引用的扩展器须已创建; LED 在 connect 期解析无此限制).
# ============================================================================

# ---- WS2812 LED ([spi_stc_io_led] + Klipper 通用 SET_LED) ----

class SPIStcIOLed:
    """每个远端 STC8H 小板通道一条 WS2812 (PIN_9 虚拟槽). 包装成 Klipper 标准 LED
    对象, 用通用 SET_LED / SET_LED_TEMPLATE 控制 (与 [neopixel] 同接口), 颜色值为
    0.~1. 浮点 (内部转 0..255 字节下发):

      [spi_stc_io_led my_led]
      expander: exp            # 对应 [spi_stc_io exp] 的配置名
      channel: P10             # WS2812 所在小板通道 (P1..P10; P0 本地节点无 WS2812)
      #initial_RED: 0.
      #initial_GREEN: 0.
      #initial_BLUE: 0.

    之后即可: SET_LED LED=my_led RED=0.047 GREEN=0.161 BLUE=0.8"""

    def __init__(self, config):
        self.printer = printer = config.get_printer()
        self._expander_name = config.get('expander').strip()
        # 解析 channel: P1..P10 (或 1..10); P0 本地节点不经 UART、无 WS2812
        ch_str = config.get('channel').strip()
        if ch_str[:1].upper() == 'P':
            ch_str = ch_str[1:]
        try:
            ch = int(ch_str, 0)
        except ValueError:
            ch = -1
        if ch < 1 or ch >= NUM_CHANNELS:
            raise config.error(
                "spi_stc_io_led '%s': channel must be P1..P%d "
                "(P0 本地节点无 WS2812)"
                % (config.get_name(), NUM_CHANNELS - 1))
        self._ch = ch
        self._expander = None
        # LEDHelper 注册 SET_LED / SET_LED_TEMPLATE (LED=<本节名>), 颜色 0.~1. 浮点,
        # led_state 每灯 4 元组 (R,G,B,W); W 本硬件无对应, 忽略.
        self.led_helper = led.LEDHelper(config, self.update_color_data, 1)
        printer.register_event_handler("klippy:connect", self._handle_connect)

    def _handle_connect(self):
        try:
            self._expander = self.printer.lookup_object(
                "spi_stc_io " + self._expander_name)
        except self.printer.config_error:
            raise self.printer.config_error(
                "spi_stc_io_led: unknown expander '%s' "
                "(need [spi_stc_io %s] section)"
                % (self._expander_name, self._expander_name))
        # 注册 WS2812 (标记通道已使用 + 预置黑帧). 若扩展器的 handle_connect 已跑过
        # (先注册先执行), 下方 update_color_data 立即补发, 黑帧照常落地; 反之黑帧随
        # 扩展器全量下发. 之后 STC32G 重启重推也含 F0[9]/F1[9] (已在 reg_dict).
        self._expander.enable_ws2812(self._ch)
        # 推送初始颜色 (initial_RED/GREEN/BLUE, 默认全 0 = 黑帧熄灭; 预置黑帧后此处
        # 重发同值, 从机不置脏不触发额外 bit-bang)
        self.update_color_data(self.led_helper.get_status()['color_data'], None)

    def update_color_data(self, led_state, print_time):
        """LEDHelper 回调 (SET_LED / SET_LED_TEMPLATE / 启动): 浮点 0.~1. -> 0..255
        字节, 经扩展器 32-bit 写 F0[9](R/G)+F1[9](B) 下发小板 bit-bang.
        print_time 忽略 (非实时 LED, 立即下发)."""
        red, green, blue = led_state[0][:3]
        self._expander.set_ws2812_rgb(
            self._ch,
            int(red * 255. + 0.5), int(green * 255. + 0.5),
            int(blue * 255. + 0.5))

    def get_status(self, eventtime=None):
        return self.led_helper.get_status(eventtime)


# ---- 按钮 ([spi_stc_io_button], 触发 gcode) ----

class SPIStcIOButton:
    """轮询数字输入按钮 (触发 gcode), 语义与 [gcode_button] 一致.

    为什么需要本类: Klipper 的 [gcode_button] 走 buttons.py, 后者把引脚的 chip
    当成真 MCU, 调 register_config_callback 并下发 config_buttons 固件 oid (2ms 硬件
    边沿中断查 GPIO). spi_stc_io 是轮询型 SPI 扩展 (50ms 经 _input_poll_event 读
    INPUT), 既无 register_config_callback 也无 GPIO 边沿, 故 [gcode_button] 配扩展板
    引脚必报 AttributeError. 本类复用扩展板已有的 register_input_callback + 50ms 轮询
    做电平变化检测, 用 buttons.DebounceButton 去抖 (press_gcode / release_gcode /
    QUERY_BUTTON).

    用法:
      [spi_stc_io_button stc_P1_2]
      pin: spi_stc_io_exp:P1.2       # 扩展板引脚, 支持 ! 反相 / ^ 上拉
      press_gcode: ...
      release_gcode: ...             # 可选
      debounce_delay: 0.05           # 可选, 默认 0 (靠轮询周期自然去抖)

    延迟 <= poll_period (默认 50ms); 不可用于 endstop (无 MCU 实时通道)."""

    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        self.gcode = self.printer.lookup_object('gcode')
        # 解析引脚 (支持 chip 限定 + ! / ^ 前缀)
        ppins = self.printer.lookup_object('pins')
        pin_params = ppins.lookup_pin(config.get('pin'),
                                      can_invert=True, can_pullup=True)
        chip = pin_params['chip']
        # 必须是 spi_stc_io 扩展板 (有 register_input_callback 的轮询输入机制)
        if not hasattr(chip, 'register_input_callback'):
            raise config.error(
                "spi_stc_io_button '%s': pin 必须在 spi_stc_io 扩展板上, "
                "got chip '%s'" % (self.name, pin_params.get('chip_name')))
        self._expander = chip
        # setup_pin('digital_in') 配置该脚 DIR=输入/PULLUP/关PWM/关ADC
        # (复用 SPIStcIO_digital_in 的引脚配置逻辑), 返回的 digital_in 对象自带
        # 一个存 last_value 的回调; 我们再注册一个去抖回调用于触发 gcode.
        self._din = chip.setup_pin('digital_in', pin_params)
        ch, pin_num = _parse_pin_name(pin_params['pin'])
        bitmask = 1 << pin_num
        invert = pin_params['invert']
        # DebounceButton 与 [gcode_button] 同款: 电平稳定 debounce_delay 后才触发,
        # 期间更新的电平覆盖旧的 (defer + supersede). 读 config 的 debounce_delay.
        self._debounce = buttons.DebounceButton(config, self.button_callback)
        self._expander.register_input_callback(
            ch, bitmask, invert, self._debounce.button_handler)
        # gcode 模板
        gcode_macro = self.printer.load_object(config, 'gcode_macro')
        self.press_template = gcode_macro.load_template(config, 'press_gcode')
        self.release_template = gcode_macro.load_template(
            config, 'release_gcode', '')
        self.last_state = 0
        # QUERY_BUTTON BUTTON=<name> (mux 命令, 与 [gcode_button] 的并存)
        self.gcode.register_mux_command(
            "QUERY_BUTTON", "BUTTON", self.name, self.cmd_QUERY_BUTTON,
            desc=self.cmd_QUERY_BUTTON_help)

    cmd_QUERY_BUTTON_help = "Report on the state of a spi_stc_io button"

    def cmd_QUERY_BUTTON(self, gcmd):
        gcmd.respond_info(self.name + ": " + self.get_status()['state'])

    def button_callback(self, eventtime, state):
        self.last_state = 1 if state else 0
        template = self.press_template if state else self.release_template
        try:
            commands = template.render()
            if not commands.strip():
                return
            self.gcode.run_script(commands)
        except:
            logging.exception(
                "spi_stc_io_button '%s' script running error" % self.name)

    def get_status(self, eventtime=None):
        return {'state': "PRESSED" if self.last_state else "RELEASED"}


# ---- 断料检测 ([spi_stc_io_filament_sensor]) ----

class SPIStcIOFilamentSensor:
    """耗材断料/插入检测 (runout/insert), 语义与 [filament_switch_sensor] 一致,
    复用 Klipper 原生 filament_switch_sensor.RunoutHelper (runout 暂停 / insert_gcode /
    event_delay / "仅打印中触发 runout" 状态判断 / QUERY_FILAMENT_SENSOR /
    SET_FILAMENT_SENSOR 全继承).

    为什么需要本类: Klipper 的 [filament_switch_sensor] (SwitchSensor) 走 buttons.py
    的 register_debounce_button -> register_buttons -> MCU_buttons, 后者把引脚的 chip
    当成真 MCU, 调 register_config_callback 并下发 config_buttons 固件 oid (2ms 硬件
    边沿中断查 GPIO). spi_stc_io 是轮询型 SPI 扩展 (50ms 经 _input_poll_event 读
    INPUT), 既无 register_config_callback 也无 GPIO 边沿, 故 [filament_switch_sensor]
    配扩展板引脚必报 AttributeError -- 与 [gcode_button] 数字路径同根因 (见上文
    SPIStcIOButton).

    为什么不能像 [gcode_button] 那样用 ADC 绕过: [gcode_button] 有 analog_range 分支
    走 setup_pin('adc') (原生可用, 时基已修正), 但 [filament_switch_sensor] 是纯数字的
    (SwitchSensor 硬编码 register_debounce_button, 无 ADC 模式), 没有这条 ADC 逃生路.
    SPIStcIOButton 又只是 [gcode_button] 的轮询版 (press/release gcode + QUERY_BUTTON),
    不含 RunoutHelper, 没有 runout 暂停 / 打印态感知. 故断料检测须用本类: RunoutHelper
    (全语义) + 扩展板 register_input_callback (50ms 轮询) + DebounceButton 去抖.

    用法 (语义与 [filament_switch_sensor] 一致, 仅改 section 名与 pin 形式):
      [spi_stc_io_filament_sensor my_sensor]
      switch_pin: spi_stc_io_exp:P1.2    # 扩展板引脚, 支持 ! 反相 / ^ 上拉
      pause_on_runout: True               # 可选, 默认 True
      runout_gcode: ...                   # 可选
      insert_gcode: ...                   # 可选
      event_delay: 3.0                    # 可选, 默认 3
      pause_delay: 0.5                    # 可选, 默认 0.5
      debounce_delay: 0.05                # 可选, 默认 0 (靠 50ms 轮询周期自然去抖)

    延迟 <= poll_period (默认 50ms); 不可用于 [filament_motion_sensor] 的编码器测速
    (那是 register_buttons 数字边沿计数, 同样断, 且需要边沿时序, 轮询型不适合)."""

    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        # 解析 switch_pin (支持 chip 限定 + ! / ^ 前缀), 语义对齐 [filament_switch_sensor]
        ppins = self.printer.lookup_object('pins')
        pin_params = ppins.lookup_pin(config.get('switch_pin'),
                                     can_invert=True, can_pullup=True)
        chip = pin_params['chip']
        # 必须是 spi_stc_io 扩展板 (有 register_input_callback 的轮询输入机制)
        if not hasattr(chip, 'register_input_callback'):
            raise config.error(
                "spi_stc_io_filament_sensor '%s': switch_pin 必须在 "
                "spi_stc_io 扩展板上, got chip '%s'"
                % (self.name, pin_params.get('chip_name')))
        self._expander = chip
        # setup_pin('digital_in') 配置该脚 DIR=输入/PULLUP/关PWM/关ADC (复用
        # SPIStcIO_digital_in 的引脚配置逻辑). state 语义: True=有耗材.
        self._din = chip.setup_pin('digital_in', pin_params)
        ch, pin_num = _parse_pin_name(pin_params['pin'])
        bitmask = 1 << pin_num
        invert = pin_params['invert']
        # DebounceButton 与 [gcode_button]/[filament_switch_sensor] 同款去抖:
        # 电平稳定 debounce_delay 后才触发, 期间更新的电平覆盖旧的 (defer + supersede).
        self._debounce = buttons.DebounceButton(config, self._button_handler)
        self._expander.register_input_callback(
            ch, bitmask, invert, self._debounce.button_handler)
        # 复用原生 RunoutHelper: 注册 QUERY_FILAMENT_SENSOR / SET_FILAMENT_SENSOR
        # (mux key=SENSOR, name=section 后缀), runout 暂停 / insert_gcode / event_delay /
        # 打印态感知全在这里. get_status 也委托给它 (与 SwitchSensor 一致).
        self.runout_helper = filament_switch_sensor.RunoutHelper(config)
        self.get_status = self.runout_helper.get_status

    def _button_handler(self, eventtime, state):
        # state 已由扩展板 _input_poll_event 按 invert 异或过 (逻辑电平):
        # True=有耗材, False=缺料. 直接喂给 RunoutHelper 做断料/插入判定
        # (note_filament_present 内部去重 + 打印态判定 + gcode 执行的异常捕获).
        self.runout_helper.note_filament_present(eventtime, state)


def _load_satellite_sections(config):
    """扫描并创建本模块的卫星配置节 (无独立 .py 文件, 见上文说明)."""
    printer = config.get_printer()
    for section_prefix, klass in (
            ('spi_stc_io_led ', SPIStcIOLed),
            ('spi_stc_io_button ', SPIStcIOButton),
            ('spi_stc_io_filament_sensor ', SPIStcIOFilamentSensor)):
        for sec in config.get_prefix_sections(section_prefix):
            printer.add_object(sec.get_name(), klass(sec))


def load_config_prefix(config):
    expander = SPIStcIO(config)
    printer = config.get_printer()
    if printer.lookup_object('spi_stc_io_query', None) is None:
        printer.add_object('spi_stc_io_query',
                           SPIStcIOQuery(printer))
        # 卫星节只扫描一次 (多扩展器实例共用; 节须排在对应 [spi_stc_io] 之后)
        _load_satellite_sections(config)
    return expander
