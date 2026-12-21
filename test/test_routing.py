# 通道路由 (主机 spi_stc_io.py V1.10.0 + 固件 V1.8.0) 的主机侧行为检查
#
# 用法 (仓库根目录):  python -B spi_stc_io/test/test_routing.py
#
# 用假的 SPI 设备替代 Klipper 的 MCU, 设备里带一个按新协议写的固件模型: 寄存器块按
# 逻辑通道存放, 路由表决定每个逻辑通道从哪根线收发, 挂起掩码按线号, 失联/挂起/换线
# 期间保留 INPUT 影子末次值. 检查的是主机一侧:
#   - 所有 SPI 帧的 CH 字节恒为逻辑通道号 (不再改写成公共线号)
#   - set_active_channel / handle_connect / 主控重启后下发路由的帧内容与顺序
#   - 换头全过程 (放回旧热端 + 抓取新热端) 中数字输入不产生回调
#   - 直读被接管的公共线通道号时改读接管者; 全拉线模式不发路由
# 固件模型是按固件源码的设计转写的 Python, 不是编译后的固件: 本测试不能代替
# 主控固件的编译与上机验证.
import importlib.util
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
MODULE_PATH = os.path.join(HERE, '..', 'klipper', 'spi_stc_io.py')

REG_DIR, REG_INPUT, REG_ADC_EN = 0x01, 0x04, 0x06
REG_DATA = 0x02
REG_PIN_F0_BASE = 0x07
STATUS_LINK_LOST, STATUS_REBOOTED = 0x01, 0x02


# ---------------------------------------------------------------- 固件模型
class FakeMaster(object):
    """按 spi_stc32_io_master.c V1.8.0 的设计转写 (单线程, 无 "帧在途" 延后)."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.regs = [[0] * 0x1F for _ in range(11)]
        for ch in range(11):
            self.regs[ch][REG_DIR] = 0xFFFF
        self.enabled = [False] * 11
        self.ch_line = list(range(11))
        self.line_owner = list(range(11))
        self.link_lost = [False] * 11
        self.suspend = 0
        self.boot_sync_flag = 0xA5A5
        self.pending_route = {}
        self.pending_suspend = None
        self.sent = []          # [(ch, reg, value)] 全部写帧, 按到达顺序
        self.reads = []         # [ch] 全部 16-bit 读帧的 CH 字节

    def rebuild(self):
        self.line_owner = list(range(11))
        for ch in range(1, 11):
            if self.ch_line[ch] != ch:
                self.line_owner[self.ch_line[ch]] = ch

    def apply(self):
        for ch, line in sorted(self.pending_route.items()):
            if line != self.ch_line[ch]:
                self.ch_line[ch] = line
                self.rebuild()
                self.link_lost[ch] = True
        self.pending_route = {}
        if self.pending_suspend is not None:
            old, new, self.pending_suspend = self.suspend, self.pending_suspend, None
            for line in range(1, 11):
                bit = 1 << line
                if not old & bit and new & bit:
                    self.link_lost[self.line_owner[line]] = True
            self.suspend = new

    def poll(self):
        self.apply()
        for line in range(1, 11):
            owner = self.line_owner[line]
            if not self.enabled[owner] or self.suspend & (1 << line):
                continue
            board = self.boards.get(line)
            if board is None:
                self.link_lost[owner] = True    # 影子保留末次值
                continue
            self.link_lost[owner] = False
            self.regs[owner][REG_INPUT] = board['input']
            for pin, raw in board['adc'].items():
                if self.regs[owner][REG_ADC_EN] & (1 << pin):
                    self.regs[owner][REG_PIN_F0_BASE + pin] = raw


class FakeSPI(object):
    def __init__(self, master):
        self.master = master

    def get_mcu(self):
        return MCU

    def spi_send(self, data, minclock=0, reqclock=0):
        data = bytearray(data)
        for i in range(0, len(data), 4):
            ch, reg, value = data[i], data[i + 1], (data[i + 2] << 8) | data[i + 3]
            self.master.sent.append((ch, reg, value))
            if reg == 0x27:
                self.master.pending_suspend = value & 0x07FE
            elif reg == 0x29:
                if 1 <= value <= 10:
                    self.master.pending_route[ch] = value
            elif reg == 0x24:
                self.master.boot_sync_flag = value
            elif reg < 0x1F and ch < 11:
                self.master.regs[ch][reg] = value
                self.master.enabled[ch] = True

    def spi_transfer(self, data):
        out = bytearray()
        data = bytearray(data)
        for i in range(0, len(data), 6):
            ch, reg = data[i], data[i + 1] & 0x3F
            self.master.reads.append(ch)
            self.master.poll()
            if reg == 0x29:
                value = self.master.ch_line[ch]
            elif reg == 0x27:
                value = self.master.suspend
            else:
                value = self.master.regs[ch][reg]
            status = STATUS_LINK_LOST if (ch < 11 and
                                          self.master.link_lost[ch]) else 0
            if self.master.boot_sync_flag:
                status |= STATUS_REBOOTED
            out += bytes([0, 0, status, (value >> 8) & 0xFF, value & 0xFF, 0])
        return {'response': bytes(out)}


# ------------------------------------------------------------ Klipper 替身
class FakeReactor(object):
    NOW, NEVER = 0., 1e300

    def __init__(self):
        self.now = 1000.

    def monotonic(self):
        self.now += 0.001
        return self.now

    def register_timer(self, callback, waketime):
        return len(callback.__name__) + waketime

    def update_timer(self, timer, waketime):
        pass


class FakeMCU(object):
    def get_printer(self):
        return PRINTER

    def estimated_print_time(self, eventtime):
        return eventtime - 1000.

    def print_time_to_clock(self, print_time):
        return int(print_time * 1000)

    def register_config_callback(self, callback):
        pass    # 延迟到 connect 的配置回调 (SPIStcIO_pwm._build_config), 测试里不触发


class FakeGcode(object):
    error = RuntimeError


class FakePins(object):
    def register_chip(self, name, chip):
        pass


class FakePrinter(object):
    def __init__(self):
        self.reactor = FakeReactor()
        self.handlers = {}

    def lookup_object(self, name, default=None):
        return {'reactor': self.reactor, 'pins': FakePins(),
                'gcode': FakeGcode()}.get(name, default)

    def get_reactor(self):
        return self.reactor

    def register_event_handler(self, event, callback):
        self.handlers[event] = callback

    def fire(self, event):
        if event in self.handlers:
            self.handlers[event]()


class FakeConfig(object):
    error = RuntimeError

    def __init__(self, name, options):
        self._name = name
        self._options = options

    def get_printer(self):
        return PRINTER

    def get_name(self):
        return self._name

    def get(self, option, default=None):
        return self._options.get(option, default)

    def getint(self, option, default, minval=None, maxval=None):
        return int(self._options.get(option, default))

    def getfloat(self, option, default, minval=None, maxval=None):
        return float(self._options.get(option, default))

    def getboolean(self, option, default):
        return bool(self._options.get(option, default))


# ---------------------------------------------------------------- 载入模块
def load_module():
    pkg_name = 'stcio_test_pkg'
    package = types.ModuleType(pkg_name)
    package.__path__ = [os.path.join(HERE, '..', 'klipper')]
    sys.modules[pkg_name] = package
    bus = types.ModuleType(pkg_name + '.bus')
    holder = []

    def spi_from_config(config, mode, default_speed):
        return holder[-1]
    bus.MCU_SPI_from_config = spi_from_config
    sys.modules[bus.__name__] = bus
    for sub in ('buttons', 'filament_switch_sensor', 'led'):
        sys.modules[pkg_name + '.' + sub] = types.ModuleType(
            pkg_name + '.' + sub)
    pins = types.ModuleType('pins')
    pins.error = RuntimeError
    sys.modules['pins'] = pins
    spec = importlib.util.spec_from_file_location(
        pkg_name + '.spi_stc_io', MODULE_PATH)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    module.holder = holder
    return module


PRINTER = FakePrinter()
MCU = FakeMCU()
MOD = load_module()
REG_DIAG_CH_ROUTE = MOD.REG_DIAG_CH_ROUTE


# ------------------------------------------------------------------ 工具
def make_expander(master, add_pins=None, **options):
    """建扩展器并连接. add_pins(expander) 在连接前登记引脚 (同 Klipper 配置期)."""
    MOD.holder.append(FakeSPI(master))
    PRINTER.handlers.clear()
    expander = MOD.SPIStcIO(FakeConfig('spi_stc_io test', options))
    if add_pins is not None:
        add_pins(expander)
    expander.handle_connect()
    PRINTER.reactor.now += 1000.
    return expander


def add_input(expander, name, invert=False):
    """登记一个数字输入, 返回 (回调记录列表)."""
    log = []
    pin_params = {'pin': name, 'invert': invert, 'chip': expander}
    expander.setup_pin('digital_in', pin_params)
    ch, pin = MOD._parse_pin_name(name)
    expander.register_input_callback(
        ch, 1 << pin, invert, lambda t, v, l=log, n=name: l.append((n, v)))
    return log


def route_frames(master):
    return [f for f in master.sent if f[1] == REG_DIAG_CH_ROUTE]


def changed_routes(master):
    """非恒等的路由帧 (逻辑通道改走别的线). handle_connect 整表同步 (V1.10.2): 未路由
    的通道各发一条恒等路由帧 (固件对它们不做任何处理), 判定只看非恒等的项."""
    return [f for f in route_frames(master) if f[2] != f[0]]


def common_config_frames(master, common):
    """写到公共线自身通道号的配置寄存器帧 (应为 0 个: 该线由路由来的通道接管)."""
    return [f for f in master.sent if f[0] == common and f[1] < 0x1F]


def poll(expander, times=3):
    for _ in range(times):
        expander._input_poll_event(PRINTER.reactor.monotonic())


def check(condition, message):
    if not condition:
        FAILURES.append(message)


FAILURES = []


# ------------------------------------------------------- 1. 触点换头全过程
def test_contact_switch():
    master = FakeMaster()
    b3, b5 = {'input': 0x0004, 'adc': {}}, {'input': 0x0020, 'adc': {}}
    master.boards = {3: b3, 5: b5}
    logs = []

    def add_pins(expander):
        logs.append(add_input(expander, 'P3.2'))
        logs.append(add_input(expander, 'P3.5', invert=True))
        logs.append(add_input(expander, 'P5.5'))
    expander = make_expander(master, add_pins, common_channel='P10')
    log3a, log3b, log5 = logs
    poll(expander)
    # 真实电平: P3.2 高 (上电全 0 -> 高, 一次回调) / P3.5 低 (反相脚读数恒 True,
    # 位没变过, 无回调) / P5.5 高 (一次回调)
    check([v for _, v in log3a] == [True] and not log3b and
          [v for _, v in log5] == [True],
          'contact: 首次输入电平不对: %r %r %r' % (log3a, log3b, log5))
    for log in logs:
        del log[:]
    # 首次轮询顺带确认了固件的"刚启动"标志 (会全量重推一次); 之后从干净状态开始
    master.sent[:] = []

    # T5 上工具头 (路由到公共线 P10)
    expander.set_active_channel(5)
    master.boards = {3: b3, 10: b5}
    poll(expander)
    check(not expander.get_link_lost(5), 'contact: T5 上头后应链接')
    check(route_frames(master) == [(5, REG_DIAG_CH_ROUTE, 10)],
          'contact: T5 上头的路由帧不对: %r' % route_frames(master))
    check(master.line_owner[10] == 5, 'contact: 固件模型: 公共线应由 P5 接管')

    # 放回 T5: 换接窗口静默公共线与 T5 停靠线 -> 清路由 -> 恢复 T5 停靠线
    expander.set_channel_suspended(10, True)
    expander.set_channel_suspended(5, True)
    master.boards = {3: b3}
    poll(expander)
    check(expander.get_link_lost(5), 'contact: 换接途中 T5 应报失联')
    expander.set_active_channel(None)
    master.boards = {3: b3, 5: b5}
    expander.set_channel_suspended(5, False)
    poll(expander)
    check(not expander.get_link_lost(5), 'contact: T5 入坞后应链接')
    check(master.regs[5][REG_INPUT] == 0x0020,
          'contact: 固件模型: T5 影子应保留末次值')

    # 抓取 T3: 静默公共线与 T3 停靠线 -> T3 在途中 -> 路由到公共线 -> 恢复公共线
    expander.set_channel_suspended(10, True)
    expander.set_channel_suspended(3, True)
    master.boards = {5: b5}
    poll(expander)
    check(expander.get_link_lost(3), 'contact: 换接途中 T3 应报失联')
    expander.set_active_channel(3)
    master.boards = {5: b5, 10: b3}
    expander.set_channel_suspended(10, False)
    poll(expander)
    check(not expander.get_link_lost(3), 'contact: T3 上头后应链接')
    check(master.line_owner[10] == 3 and master.line_owner[5] == 5,
          'contact: 固件模型: 换头后各线占用者不对')
    check(not common_config_frames(master, 10),
          'contact: 不应向公共线自身的通道号写配置: %r'
          % common_config_frames(master, 10))

    # 全程输入回调: 三个引脚的真实电平都没变, 不应有任何回调
    check(not log3a and not log3b and not log5,
          'contact: 换头期间输入产生回调: %r %r %r' % (log3a, log3b, log5))
    check(sorted(set(master.reads)) == [3, 5],
          'contact: 读帧的 CH 字节应只有被轮询的逻辑通道: %r'
          % sorted(set(master.reads)))

    # 直读公共线自身的通道号 -> 读到的是接管者 T3 的状态
    _value, status = expander.read_register_with_status((10, REG_DIR))
    check(not status & STATUS_LINK_LOST and master.reads[-1] == 3,
          'contact: 直读 P10 应改读接管者 P3')

    # 主控重启: 路由表与挂起掩码随全量配置补发 (只发当前路由表)
    PRINTER.reactor.now += 1000.   # 跨过重启重推的冷却期
    master.reset()
    master.boards = {5: b5, 10: b3}
    _value, status = expander.read_register_with_status((0, REG_INPUT))
    expander._check_reboot(status)
    check(changed_routes(master) == [(3, REG_DIAG_CH_ROUTE, 10)],
          'contact: 主控重启后应补发当前路由表: %r' % route_frames(master))
    check(not common_config_frames(master, 10),
          'contact: 主控重启后不应向公共线自身的通道号写配置')
    poll(expander)
    check(not expander.get_link_lost(3) and not log3a and not log3b,
          'contact: 主控重启恢复后不应产生输入回调: %r %r' % (log3a, log3b))
    return expander


# ------------------------------------------- 2. 配置期恢复路由 / 3. 全拉线
def test_initial_active_channel():
    master = FakeMaster()
    master.boards = {10: {'input': 0x0004, 'adc': {}}}
    expander = make_expander(
        master, lambda e: add_input(e, 'P3.2'),
        common_channel='P10', initial_active_channel='P3')
    check(changed_routes(master) == [(3, REG_DIAG_CH_ROUTE, 10)],
          'initial: handle_connect 应下发 initial_active_channel 的路由: %r'
          % route_frames(master))
    check(expander.get_suspend_mask() & (1 << 3),
          'initial: 活动工具的空停靠线应挂起')
    poll(expander)
    check(not expander.get_link_lost(3), 'initial: P3 应经公共线链接')
    check(not common_config_frames(master, 10),
          'initial: 不应向公共线自身的通道号写配置')


def test_wired_mode():
    master = FakeMaster()
    master.boards = {3: {'input': 0x0004, 'adc': {}}}
    expander = make_expander(master, lambda e: add_input(e, 'P3.2'))
    master.sent[:] = []
    expander.set_active_channel(3)
    check(not route_frames(master) and not master.sent,
          'wired: 全拉线模式不应发路由/挂起/重推帧: %r' % master.sent)
    poll(expander)
    check(not expander.get_link_lost(3), 'wired: P3 应在自己的线上链接')


def test_boot_detect():
    """冷启动时 T3 已经在工具头上 (它的停靠线是空的), 按 stc_toolchanger._boot_detect
    的步骤检测: 清路由 -> 逐个停靠线判断链 -> 唯一不在坞的工具路由到公共线 -> 判链接."""
    master = FakeMaster()
    b3, b5 = {'input': 0x0004, 'adc': {}}, {'input': 0x0020, 'adc': {}}
    master.boards = {5: b5, 10: b3}
    expander = make_expander(
        master,
        lambda e: (add_input(e, 'P3.2'), add_input(e, 'P5.5')),
        common_channel='P10')
    poll(expander)
    check(expander.get_link_lost(3) and not expander.get_link_lost(5),
          'boot: T3 不在坞 (断链), T5 在坞 (链接)')

    expander.set_active_channel(None)
    poll(expander)
    expander.set_active_channel(3)
    check(changed_routes(master) == [(3, REG_DIAG_CH_ROUTE, 10)],
          'boot: 开机检测的路由帧不对: %r' % route_frames(master))
    poll(expander)
    check(not expander.get_link_lost(3),
          'boot: 开机时已在工具头上的 T3 应能经公共线检测到')

    # 没装换头插件时的看门狗路径: 公共线从未使能 -> 先 poke 再直读公共线
    master = FakeMaster()
    master.boards = {5: b5, 10: b3}
    expander = make_expander(
        master, lambda e: (add_input(e, 'P3.2'), add_input(e, 'P5.5')),
        common_channel='P10')
    poll(expander)
    expander._wd_poke_common()
    _value, status = expander.read_register_with_status((10, REG_DIR))
    check(not status & STATUS_LINK_LOST,
          'boot: poke 后应能探到公共线上的小板 (status=0x%02X)' % status)
    check(not master.link_lost[10] and master.enabled[10],
          'boot: poke 应使能公共线自身的通道号去轮询')
    expander.set_active_channel(3)
    poll(expander)
    check(not expander.get_link_lost(3), 'boot: 看门狗同步后 T3 应链接')


def test_klippy_restart_stale_route():
    """klippy 重启而主控未重启 (2026-12-16 实机 klippy(74).log): 上一会话结束时 T3 在
    工具头上 (固件里 P3 路由在公共线上). 新会话的主机路由表为空, 若连接时只重发主机
    自己的表, 固件里的残留路由永远不清: P3 继续从公共线收发 (显示"链接"), 它的空停靠
    位被判"在位" -> 开机检测误报全在停靠坞 -> 工具头上的热端随后被看门狗断开.
    连接时须把整表同步为恒等 (未路由的通道各发一条恒等路由)."""
    master = FakeMaster()
    b3, b5 = {'input': 0x0004, 'adc': {}}, {'input': 0x0020, 'adc': {}}
    master.boards = {5: b5, 10: b3}
    add_pins = lambda e: (add_input(e, 'P3.2'), add_input(e, 'P5.5'))
    old = make_expander(master, add_pins, common_channel='P10')
    old.set_active_channel(3)
    poll(old)
    check(not old.get_link_lost(3), 'restart: 上一会话 T3 应经公共线链接')
    check(master.ch_line[3] == 10,
          'restart: 固件模型: 上一会话 P3 应路由到公共线')

    # klippy 重启: 新的扩展器对象连接同一个 (未重启的) 主控 (固件状态保留, 帧记录清零)
    master.sent[:] = []
    new = make_expander(master, add_pins, common_channel='P10')
    master.apply()   # 真实固件在主循环里应用路由, 不依赖主机是否来读; 模型须手动推进
    check(master.ch_line == list(range(11)),
          'restart: 连接后固件路由表应回到恒等: %r' % master.ch_line)
    check(master.line_owner[10] == 10,
          'restart: 连接后公共线不应仍被上一会话的通道接管')
    poll(new)
    check(new.get_link_lost(3) and not new.get_link_lost(5),
          'restart: T3 的停靠线空 (断链), T5 在坞 (链接)')

    # 开机检测: 清路由 (主机表已空, 无帧可发) -> 唯一断链的 T3 -> 路由到公共线验证
    new.set_active_channel(None)
    master.apply()
    check(changed_routes(master) == [],
          'restart: 清路由后不应再有非恒等路由帧: %r' % changed_routes(master))
    check(new.get_link_lost(3), 'restart: 开机检测应判 T3 不在停靠坞')
    new.set_active_channel(3)
    poll(new)
    check(not new.get_link_lost(3), 'restart: 开机检测应确认 T3 在工具头上')
    check(changed_routes(master) == [(3, REG_DIAG_CH_ROUTE, 10)],
          'restart: 开机检测的路由帧不对: %r' % changed_routes(master))


def test_deferred_flush_uses_logical_channel():
    """合并延迟写 (_defer_write 的 1ms 合并窗 -> _flush_deferred_writes): 同一轮里
    先后写两个通道的 DATA, 后一个进合并窗. 帧 CH 字节必须是逻辑通道号 -- 工具在
    工具头上 (路由到公共线) 时, 其 DATA 开关若按物理线号发出, 会落进公共线自身的
    寄存器块, 加热开关命令丢失 (V1.10.3 修复)."""
    master = FakeMaster()
    master.boards = {5: {'input': 0, 'adc': {}}, 10: {'input': 0, 'adc': {}}}
    expander = make_expander(master, None, common_channel='P10')
    expander.set_active_channel(5)          # P5 路由到公共线 P10
    expander._flush_deferred_writes()
    master.sent[:] = []
    pt = PRINTER.reactor.monotonic()
    # 同 SPIStcIO_pwm._apply_digital 的写法: 改 DATA 位, 变化时 _defer_write
    expander.set_bits_in_register((2, REG_DATA), 1)
    expander._defer_write((2, REG_DATA), pt)     # 第一个写: 即时发
    expander.set_bits_in_register((5, REG_DATA), 1)
    expander._defer_write((5, REG_DATA), pt)     # 1ms 窗内的写: 进合并窗
    expander.clear_bits_in_register((5, REG_DATA), 1)
    expander._defer_write((5, REG_DATA), pt)
    expander._flush_deferred_writes()
    data_frames = [f for f in master.sent if f[1] == REG_DATA]
    # 合并窗内同一寄存器连写只发最新值: 共两帧, CH 字节都是逻辑通道号
    check(data_frames == [(2, REG_DATA, 1), (5, REG_DATA, 0)],
          'deferred: 合并写的 CH 字节应为逻辑通道号: %r' % data_frames)
    check(master.regs[5][REG_DATA] & 1 == 0 and master.regs[2][REG_DATA] & 1 == 1,
          'deferred: DATA 应落在各自逻辑通道的寄存器块')
    check(master.regs[10][REG_DATA] == 0,
          'deferred: 不应写公共线自身的寄存器块 (值 %r)' % master.regs[10][REG_DATA])


if __name__ == '__main__':
    test_contact_switch()
    test_initial_active_channel()
    test_wired_mode()
    test_boot_detect()
    test_klippy_restart_stale_route()
    test_deferred_flush_uses_logical_channel()
    if FAILURES:
        for failure in FAILURES:
            print('FAIL test_routing: %s' % failure)
        sys.exit(1)
    print('test_routing: ok')
