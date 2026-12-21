# stc_toolchanger 模式与链路流程冒烟测试
#
# 用法 (仓库根目录):  python -B spi_stc_io/test/test_modes.py
#
# 本机没有 Klipper 运行依赖, 无法启动真实 klippy, 所以把 Klipper 对象 (gcode /
# printer / reactor / 扩展板 / 加热器) 全部换成记录调用序列的空壳, 只验证插件的
# 判断与调用顺序: 配置解析、触点热端放回/抓取时的映射/挂起/加热目标/链路确认与
# 重试、拉线热端不产生链路调用、开机工具检测. 真实运动与扩展板链路需在机器上验证.
import ast
import importlib.util
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
MODULE = os.path.join(HERE, '..', 'klipper', 'stc_toolchanger.py')

spec = importlib.util.spec_from_file_location('stc_toolchanger_under_test',
                                              MODULE)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)


class CommandError(Exception):
    pass


class ConfigError(Exception):
    pass


class GcmdMock(object):
    error = CommandError

    def __init__(self, params):
        self.params = params
        self.messages = []

    def get(self, key, default=None):
        return self.params.get(key, default)

    def get_int(self, key, default=0, **kw):
        value = self.params.get(key, default)
        return None if value is None else int(value)

    def get_float(self, key, default=0., **kw):
        return float(self.params.get(key, default))

    def respond_info(self, msg):
        self.messages.append(msg)


class Mutex(object):
    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False


class GcodeMock(object):
    error = CommandError

    def __init__(self):
        self.commands = {}
        self.scripts = []
        self.messages = []
        self.on_script = None

    def register_command(self, name, callback, desc=None):
        self.commands[name] = callback

    def run_script_from_command(self, script):
        self.scripts.append(script)
        if self.on_script is not None:
            self.on_script(script)

    def create_gcode_command(self, command, commandline, params):
        return GcmdMock(params)

    def respond_info(self, msg):
        self.messages.append(msg)

    def get_mutex(self):
        return Mutex()


class ReactorMock(object):
    NEVER = 2. ** 32

    def __init__(self):
        self.now = 1000.
        self.timers = []

    def monotonic(self):
        return self.now

    def pause(self, until):
        self.now = max(self.now, until)

    def register_timer(self, callback, when):
        self.timers.append((callback, when))
        return callback


class PrinterMock(object):
    config_error = ConfigError
    command_error = CommandError

    def __init__(self):
        self.objects = {}
        self.handlers = {}

    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)

    def register_event_handler(self, event, callback):
        self.handlers[event] = callback

    def get_reactor(self):
        return self.objects['reactor']

    def is_shutdown(self):
        return False


class HeaterMock(object):
    def __init__(self, target=0.):
        self.target_temp = target
        self.sets = []

    def set_temp(self, value):
        self.target_temp = value
        self.sets.append(value)

    def get_temp(self, eventtime):
        return (200., self.target_temp)


class ExtruderMock(object):
    def __init__(self, heater):
        self.heater = heater

    def get_heater(self):
        return self.heater


class ToolheadMock(object):
    max_accel = 5000.

    def __init__(self):
        self.waits = 0

    def get_status(self, eventtime):
        return {'homed_axes': 'xyz', 'axis_minimum': [-50., -50., -10.],
                'axis_maximum': [250., 250., 200.]}

    def wait_moves(self):
        self.waits += 1

    def dwell(self, seconds):
        pass


class GcodeMoveMock(object):
    def get_status(self, eventtime):
        # 机器坐标 = 逻辑坐标 (无 G92 偏移), 当前停在模型区 (Y=120)
        return {'absolute_coordinates': True, 'position': [100., 120., 5., 0.],
                'gcode_position': [100., 120., 5., 0.]}


class StcMock(object):
    """spi_stc_io 扩展器的替身: 记录调用; 链路状态由测试直接设置."""

    def __init__(self, common):
        self.common = common
        self.calls = []
        self.lost = set(range(1, 11))     # 默认全部断链
        self.suspended = set()
        self.active = None
        self.wd_interval = 0.
        self.wd_docks = None
        self.abnormal_delay = 5.

    def set_active_channel(self, logical_ch, repush=True, mapped=True):
        self.active = logical_ch
        self.calls.append(('active', logical_ch, mapped))

    def get_active_channel(self):
        return self.active

    def get_status(self, eventtime=None):
        return {'adc_abnormal_delay': self.abnormal_delay}

    def set_channel_suspended(self, ch, suspend=True):
        if suspend:
            self.suspended.add(ch)
        else:
            self.suspended.discard(ch)
        self.calls.append(('suspend', ch, bool(suspend)))

    def get_suspend_mask(self):
        return sum(1 << ch for ch in self.suspended)

    def get_link_lost(self, ch):
        return ch in self.lost

    def get_common_channel(self):
        return self.common

    def get_watchdog_interval(self):
        return self.wd_interval

    def set_expected_outage(self, ch, active=True):
        self.calls.append(('outage', ch, bool(active)))

    def start_link_probe(self, ch):
        self.calls.append(('probe_start', ch))

    def probe_link(self, ch, wait=True):
        self.calls.append(('probe', ch, bool(wait)))
        return ch in self.lost

    def set_watchdog_dock_channels(self, channels, force=False):
        if self.wd_docks is not None and not force:
            return False
        self.wd_docks = sorted(channels)
        return True


class QueryMock(object):
    """STC_IO_WAIT_LINK 的替身: 只登记; 每次等待的结果取自 responses 队列.
    True = 期望的状态达到, False = 未达到."""

    def __init__(self):
        self.waits = []
        self.responses = []

    def cmd_STC_IO_WAIT_LINK(self, gcmd):
        ch = int(gcmd.get('CHANNEL')[1:])
        expect = gcmd.get('EXPECT')
        self.waits.append((ch, expect))
        ok = bool(self.responses.pop(0)) if self.responses else True
        if (expect == 'LOST') == ok:
            self.lost_add(ch)
        else:
            self.lost_discard(ch)


class ConfigMock(object):
    error = ConfigError

    def __init__(self, options):
        self.options = options
        self.printer = None

    def get(self, key, default=None):
        return self.options.get(key, default)

    def getint(self, key, default=0, **kw):
        return int(self.options.get(key, default))

    def getfloat(self, key, default=0., **kw):
        return float(self.options.get(key, default))

    def getboolean(self, key, default=False):
        return bool(self.options.get(key, default))

    def getlist(self, key, default=None, separator=','):
        raw = self.options.get(key, default)
        if raw is None:
            return []
        if isinstance(raw, (list, tuple)):
            return list(raw)
        return [item.strip() for item in str(raw).split(separator)
                if item.strip()]

    def get_printer(self):
        return self.printer

    def getsection(self, name):
        return ConfigMock({'kinematics': self.options.get('kinematics', 'corexy')})


BASE = {
    'tool_count': 3, 'dock_safe_y': 30., 'dock_dodge_y': 14.,
    'dock_shift_x': -3., 'feed_fast': 24000., 'feed_slow': 5000.,
    'link_retry': 2, 'link_retry_wait': 0.,
    't0_dock_x': 200., 't0_dock_y': 10.,
    't1_dock_x': 170., 't1_dock_y': 10.,
    't2_dock_x': 140., 't2_dock_y': 10.,
}

results = []


def check(label, cond):
    results.append((label, bool(cond)))


def raises(label, callback, error_class, text=None):
    try:
        callback()
    except error_class as error:
        check(label, text is None or text in str(error))
    else:
        check(label, False)


def build(extra=None, common=10, link=True, variables=None):
    """构造插件实例. common=None 表示扩展器没有公共通道; link=False 表示不接扩展板."""
    options = dict(BASE)
    options.update(extra or {})
    config = ConfigMock(options)
    printer = PrinterMock()
    config.printer = printer
    gcode = GcodeMock()
    reactor = ReactorMock()
    printer.objects.update({
        'gcode': gcode, 'reactor': reactor, 'toolhead': ToolheadMock(),
        'gcode_move': GcodeMoveMock(),
    })
    if variables is not None:
        printer.objects['save_variables'] = type(
            'SaveVariables', (), {'allVariables': dict(variables)})()
    heaters = {}
    for tool in range(options['tool_count']):
        heater = HeaterMock()
        heaters[tool] = heater
        name = 'extruder' if tool == 0 else 'extruder%d' % tool
        printer.objects[name] = ExtruderMock(heater)
    stc = query = None
    if link:
        stc = StcMock(common)
        query = QueryMock()
        query.lost_add = stc.lost.add
        query.lost_discard = stc.lost.discard
        printer.objects['spi_stc_io exp'] = stc
        printer.objects['spi_stc_io_query'] = query
        options['stc_io'] = 'exp'
    plugin = m.StcToolchanger(config)
    printer.objects['stc_toolchanger'] = plugin
    plugin._handle_connect()
    return plugin, stc, query, heaters


def moves(plugin):
    return [s for s in plugin.gcode.scripts if s.startswith('G0 ')]


def suspends(stc):
    return [c for c in stc.calls if c[0] == 'suspend']


def actives(stc, tool_channel, mapped=True):
    return len([c for c in stc.calls
                if c == ('active', tool_channel, mapped)])


# ===================================================================== 配置解析
plugin, stc, query, heaters = build()
check("config: default modes are all contact",
      all(plugin.modes[t] == 'contact' for t in range(3)))
check("config: default channels are P1..P3",
      [plugin.channels[t] for t in range(3)] == [1, 2, 3])
raises("config: mode count must equal tool_count",
       lambda: build({'tool_modes': 'contact,wired'}), ConfigError)
raises("config: unknown mode rejected",
       lambda: build({'tool_modes': 'contact,wired,other'}), ConfigError)
raises("config: duplicate dock channel rejected",
       lambda: build({'t1_channel': 'P1'}), ConfigError)
raises("config: dock channel cannot be the common channel",
       lambda: build({'t2_channel': 'P10'}), ConfigError)
raises("config: contact tools need common_channel",
       lambda: build(common=None), ConfigError)
plugin, stc, query, heaters = build({'tool_modes': 'wired,wired,wired'},
                                    common=None)
check("config: wired-only works without common_channel", stc.common is None)
options = dict(BASE, stc_io='nope')
config = ConfigMock(options)
config.printer = PrinterMock()
config.printer.objects.update({'gcode': GcodeMock(),
                               'reactor': ReactorMock()})
raises("config: missing spi_stc_io section rejected",
       lambda: m.StcToolchanger(config)._handle_connect(), ConfigError)
plugin, stc, query, heaters = build({'tool_modes': 'contact,wired,contact',
                                     't2_channel': 'P7'})
check("config: mixed modes parsed",
      plugin.modes == {0: 'contact', 1: 'wired', 2: 'contact'})
check("config: channel override honoured", plugin.channels[2] == 7)

plugin, stc, query, heaters = build()
stc.wd_interval = 5.
plugin._handle_connect()
check("config: watchdog dock list limited to contact tools",
      stc.wd_docks == [1, 2, 3])
plugin, stc, query, heaters = build({'tool_modes': 'contact,wired,contact'})
stc.wd_interval = 5.
plugin._handle_connect()
check("config: watchdog dock list skips wired tools", stc.wd_docks == [1, 3])

# ============================================================ 触点热端放回: 正常
plugin, stc, query, heaters = build()
heaters[0].set_temp(250.)
plugin.current_tool = 0
# 坞位检查通过 (P1 空) -> 入坞确认成功
query.responses = [True]
plugin._release_tool(0)
check("release: heater target cleared before motion",
      heaters[0].sets[:2] == [250., 0.])
check("release: heater target restored after dock confirm",
      heaters[0].target_temp == 250. and plugin.heater_window['tool'] == -1)
check("release: mapping cleared before moving",
      stc.calls[0] == ('outage', 1, True)
      and stc.calls[1] == ('active', None, True))
check("release: dock probe starts before the entry move",
      stc.calls[2] == ('probe_start', 1))
check("release: dock occupancy read without a blocking wait",
      ('probe', 1, True) in stc.calls and (1, 'LOST') not in query.waits)
check("release: switch window suspends common, then dock line",
      suspends(stc)[:2] == [('suspend', 10, True), ('suspend', 1, True)])
check("release: dock line resumed after seating",
      suspends(stc)[2:4] == [('suspend', 1, False), ('suspend', 10, False)])
check("release: occupancy check precedes dock confirm",
      query.waits == [(1, 'LINKED')])
check("release: entry move, occupancy check, then five seat moves",
      len(moves(plugin)) == 6)
check("release: common channel resumes probing once docked",
      ('probe_start', 10) in stc.calls and 10 not in stc.suspended)
check("release: switch window declared then released",
      stc.calls.count(('outage', 1, True)) == 1
      and stc.calls.count(('outage', 1, False)) == 1)

# ========================================================== 触点热端放回: 坞位被占
plugin, stc, query, heaters = build()
heaters[0].set_temp(250.)
plugin.current_tool = 0
query.responses = []
stc.lost.discard(1)                         # 停靠通道仍为链接 = 坞位被占
raises("release: occupied dock aborts", lambda: plugin._release_tool(0),
       CommandError)
check("release: occupied dock keeps heater target",
      heaters[0].target_temp == 250. and plugin.heater_window['tool'] == -1)
check("release: occupied dock only moves to the entry",
      len(moves(plugin)) == 1)
check("release: occupied dock suspends nothing", suspends(stc) == [])

# ======================================================== 触点热端放回: 自动重抓放
# 队列: 坞位检查 / 入坞确认 / 重抓放定位 (工具头线断链 = 热端已离头) ...
plugin, stc, query, heaters = build()
heaters[0].set_temp(250.)
plugin.current_tool = 0
query.responses = [False, False, False, False, True]
plugin._release_tool(0)
confirms = [w for w in query.waits if w == (1, 'LINKED')]
check("release: two failed confirms trigger two re-seats",
      len(confirms) == 5 and len(query.waits) == 5)
# 每次重抓放: 定位时映射一次 + 重新抓取时映射一次
check("release: each re-seat re-picks the tool", actives(stc, 1) == 4)
check("release: heater restored after successful retry",
      heaters[0].target_temp == 250.)

# 半入坞桥接: 工具头线与停靠通道同时链接 -> 抓回工具头重新放回
# (重新放回带坞位占用检查: 抓回后坞位已空, 这里让占用检查读到"断链")
plugin, stc, query, heaters = build()
heaters[0].set_temp(250.)
plugin.current_tool = 0
stc.probe_link = lambda ch, wait=True: True
query.responses = [False, True, True, True]
plugin._release_tool(0)
check("release: bridged contacts re-pick before re-seating",
      actives(stc, 1) == 2 and heaters[0].target_temp == 250.)

# 热端仍在工具头上 (上次未放回): 只重新放回, 不重新抓取
plugin, stc, query, heaters = build()
heaters[0].set_temp(250.)
plugin.current_tool = 0
stc.probe_link = lambda ch, wait=True: True
query.responses = [False, True, False, True]
plugin._release_tool(0)
# 只在定位时映射过一次, 之后仅重新放回
check("release: tool still on head is only re-seated",
      actives(stc, 1) == 1 and heaters[0].target_temp == 250.)

# ========================================================== 触点热端放回: 重试用尽
plugin, stc, query, heaters = build()
heaters[0].set_temp(250.)
plugin.current_tool = 0
query.responses = [False, False, False, False, False]
raises("release: exhausted retries raise", lambda: plugin._release_tool(0),
       CommandError)
check("release: exhausted retries leave heater off",
      heaters[0].target_temp == 0. and plugin.heater_window['tool'] == -1)

# ============================================================ 触点热端抓取: 正常
plugin, stc, query, heaters = build()
heaters[1].set_temp(230.)
plugin.current_tool = -1
query.responses = [True, True]               # 预检: 在坞内; 上头确认: 成功
plugin._pickup_tool(1)
check("pickup: dock line must be linked before picking",
      query.waits[0] == (2, 'LINKED'))
check("pickup: heater target cleared then restored",
      heaters[1].sets == [230., 0., 230.])
check("release: switch window then mapping then common resumed",
      suspends(stc) == [('suspend', 10, True), ('suspend', 2, True),
                        ('suspend', 10, False)]
      and ('active', 2, True) in stc.calls)
check("pickup: six motion steps", len(moves(plugin)) == 6)

# ========================================================== 触点热端抓取: 坞内无热端
plugin, stc, query, heaters = build()
heaters[1].set_temp(230.)
plugin.current_tool = -1
query.responses = [False, False, False]      # 预检 + 2 次重探仍断链
raises("pickup: empty dock aborts", lambda: plugin._pickup_tool(1),
       CommandError)
check("pickup: empty dock turns heater off and moves nothing",
      heaters[1].target_temp == 0. and moves(plugin) == [])

# ======================================================== 触点热端抓取: 自动重切换
# 上头确认失败 -> 热端已在工具头上 (停靠通道断链) -> 放回后重新抓取, 再次成功
plugin, stc, query, heaters = build()
heaters[1].set_temp(230.)
plugin.current_tool = -1
query.responses = [True, False, False, True]
plugin._pickup_tool(1)
check("pickup: head contact fault re-seats and re-picks",
      actives(stc, 2) == 2 and heaters[1].target_temp == 230.)

# 上头确认失败 -> 热端仍在坞内, 工具头线为空 -> 直接重新抓取
plugin, stc, query, heaters = build()
heaters[1].set_temp(230.)
plugin.current_tool = -1
query.responses = [True, False, True, True, True]
plugin._pickup_tool(1)
check("pickup: tool left in dock is re-picked",
      actives(stc, 2) == 2 and heaters[1].target_temp == 230.)

# 上头确认失败 -> 热端仍在坞内, 但工具头线上已有热端 -> 报错中止
# (工具头线为空与否由探活直读公共通道的链路状态, 不走 WAIT_LINK 队列)
plugin, stc, query, heaters = build()
heaters[1].set_temp(230.)
plugin.current_tool = -1
stc.lost.discard(10)                           # 公共通道链接 = 工具头上有热端
query.responses = [True, False, True]
raises("pickup: occupied head aborts re-pick", lambda: plugin._pickup_tool(1),
       CommandError)
check("pickup: occupied head does not re-pick", actives(stc, 2) == 1)

# 上头确认重试用尽
plugin, stc, query, heaters = build()
heaters[1].set_temp(230.)
plugin.current_tool = -1
query.responses = [True, False, False, False, False, False,
                   True]                      # 最后一项: 用尽后定位, 热端仍在坞里
raises("pickup: exhausted retries raise", lambda: plugin._pickup_tool(1),
       CommandError, '热端仍在停靠坞 (未抓到)')
check("pickup: exhausted retries leave heater off",
      heaters[1].target_temp == 0. and plugin.heater_window['tool'] == -1)
# 用尽后的最后一次定位 (清除映射后直读停靠通道): 仍在坞里 -> 不封锁工具头
check("pickup: exhausted retries clear the mapping left by re-picks",
      stc.active is None and plugin.head_blocked is None
      and plugin._pickup_position == 'indock')

# 用尽时热端已离开坞位、工具头线又读不到它 -> 封锁工具头, 直到人工确认
plugin, stc, query, heaters = build()
plugin.current_tool = -1
query.responses = [True, False, False, False, False, False, False]
raises("pickup: lost tool blocks the head",
       lambda: plugin._pickup_tool(1), CommandError, '确认之前不会抓取其他热端')
check("pickup: block names the tool that cannot be found",
      'T1 已离开停靠坞' in plugin.head_blocked and stc.active is None)
raises("pickup: no other tool is picked while the head is blocked",
       lambda: plugin._execute_tool_change(2), CommandError, '工具头上可能还有热端')
plugin.cmd_SET_CURRENT_TOOL(GcmdMock({'T': -1}))
check("pickup: SET_CURRENT_TOOL lifts the block",
      plugin.head_blocked is None)
query.responses = [True, True]
plugin._execute_tool_change(1)
check("pickup: picking works again after the block is lifted",
      plugin.current_tool == 1)

# 残留映射: 上次抓取失败后热端其实仍在坞里, 再次抓取前先清掉指向它的映射,
# 否则抓取前检查读到的是工具头线而不是坞位线
plugin, stc, query, heaters = build()
plugin.current_tool = -1
stc.active = 2                                  # 上次抓取 T1 失败留下的映射
query.responses = [True, True]
plugin._execute_tool_change(1)
check("stale mapping: cleared before the pickup checks the dock line",
      stc.calls[0] == ('active', None, True)
      and query.waits[0] == (2, 'LINKED') and plugin.current_tool == 1)
plugin, stc, query, heaters = build()
plugin.current_tool = -1
stc.active = 3                                  # 映射指向别的热端: 不是残留
query.responses = [True, True]
plugin._execute_tool_change(1)
check("stale mapping: mapping to another tool is left alone",
      ('active', None, True) not in stc.calls)

# ================================================================= 抓取前的空载检查
plugin, stc, query, heaters = build()
stc.lost = {10}
plugin._assert_head_empty()
check("head check: empty head passes", True)
check("head check: probe starts before the head is sampled",
      ('probe_start', 10) in stc.calls)
stc.lost = set()
raises("head check: occupied head rejected", plugin._assert_head_empty,
       CommandError)

# ============================== 不清零加热目标直接切换 (clear_target_on_switch=False)
plugin, stc, query, heaters = build({'clear_target_on_switch': False})
heaters[0].set_temp(250.)
plugin.current_tool = 0
query.responses = [True]
plugin._release_tool(0)
check("no clear: release keeps the heater target throughout",
      heaters[0].sets == [250.] and heaters[0].target_temp == 250.)
check("no clear: switch window still declared",
      ('outage', 1, True) in stc.calls and ('outage', 1, False) in stc.calls)

plugin, stc, query, heaters = build({'clear_target_on_switch': False})
heaters[1].set_temp(230.)
plugin.current_tool = -1
query.responses = [True, True]
plugin._pickup_tool(1)
check("no clear: pickup keeps the heater target",
      heaters[1].sets == [230.] and heaters[1].target_temp == 230.)

plugin, stc, query, heaters = build({'clear_target_on_switch': False})
heaters[0].set_temp(250.)
plugin.current_tool = 0
query.responses = [False, False, False, False, False]
raises("no clear: exhausted retries still turn the heater off",
       lambda: plugin._release_tool(0), CommandError)
check("no clear: failed release leaves heater off", heaters[0].target_temp == 0.)

# ==================================================================== 拉线热端
MIXED = {'tool_modes': 'contact,wired,contact', 't1_channel': 'P6'}
plugin, stc, query, heaters = build(MIXED)
heaters[1].set_temp(210.)
check("wired: link checks are skipped", not plugin._uses_link(1))
plugin._pickup_tool(1)
check("wired: pickup waits on no link", query.waits == [])
check("wired: pickup suspends nothing and maps nothing",
      suspends(stc) == [] and stc.calls == [])
check("wired: pickup leaves heater target alone",
      heaters[1].sets == [210.])
check("wired: pickup still runs six motion steps", len(moves(plugin)) == 6)
stc.calls = []
plugin._release_tool(1)
check("wired: release only clears the active tool record",
      stc.calls == [('active', None, True)])
check("wired: release still runs six motion steps", len(moves(plugin)) == 12)
plugin._register_active(1)
check("wired: registered without mapping to the common channel",
      stc.calls[-1] == ('active', 6, False))
plugin._register_active(2)
check("contact: registered with mapping to the common channel",
      stc.calls[-1] == ('active', 3, True))
plugin._register_active(-1)
check("empty: mapping cleared", stc.calls[-1] == ('active', None, True))

# ==================================================================== 开机工具检测
def boot(extra, responses, variables=None):
    plugin, stc, query, heaters = build(extra, variables=variables)
    query.responses = responses
    plugin._boot_detect()
    return plugin, stc


plugin, stc = boot({}, [True, False, False, True])
check("boot: single candidate found on head",
      plugin.current_tool == 0
      and plugin.boot_result['candidates'] == [0])
plugin, stc = boot({}, [True, False, False, False])
check("boot: single candidate not on head means empty",
      plugin.current_tool == -1 and stc.active is None)
check("boot: unaccounted tool blocks the head",
      'T0 不在停靠坞' in plugin.head_blocked)
raises("boot: no pickup while a tool is unaccounted",
       lambda: plugin._execute_tool_change(1), CommandError)
plugin, stc = boot({}, [False, False, False])
check("boot: all tools docked means empty",
      plugin.current_tool == -1 and plugin.boot_result['candidates'] == []
      and plugin.head_blocked is None)
plugin, stc = boot({}, [True, True, False])
check("boot: several candidates cannot be identified",
      plugin.current_tool == -1 and len(plugin.boot_result['candidates']) == 2)
check("boot: several candidates block the head",
      plugin.head_blocked is not None)
# 没装在打印机上的热端 (absent_tools) 不算下落不明
plugin, stc = boot({'absent_tools': '2'}, [False, False])
check("boot: absent tools do not block the head",
      plugin.current_tool == -1 and plugin.head_blocked is None
      and plugin.boot_result['candidates'] == [])
raises("boot: absent tools cannot be picked",
       lambda: plugin._execute_tool_change(2), CommandError, 'absent_tools')
plugin, stc = boot({}, [False, True, False, False])
check("boot: a missing tool blocks the head without absent_tools",
      plugin.head_blocked is not None and 'T1' in plugin.head_blocked)
raises("config: bad absent_tools rejected",
       lambda: build({'absent_tools': 'a,1'}), ConfigError)
raises("config: duplicate absent_tools rejected",
       lambda: build({'absent_tools': '1,1'}), ConfigError)
plugin, stc = boot({'tool_modes': 'contact,wired,contact'}, [False, False],
                   variables={'current_tool': 1})
check("boot: wired tool falls back to the saved record",
      plugin.current_tool == 1 and stc.active == plugin.channels[1])
plugin, stc = boot({'tool_modes': 'contact,wired,contact'}, [False, False],
                   variables={'current_tool': 0})
check("boot: wired tool absent per record means empty",
      plugin.current_tool == -1)

# ================================================== 打印中当前热端断链: 自动入坞切换
def printing(state):
    return type('PrintStats', (), {'state': state})()


def lost_for(plugin, stc, seconds, state='printing'):
    """模拟当前热端断链 seconds 秒后的一次监视检查 (PAUSE 后状态转为 paused)."""
    stats = printing(state)
    plugin.printer.objects['print_stats'] = stats
    plugin.gcode.on_script = (
        lambda script: setattr(stats, 'state', 'paused')
        if script == 'PAUSE' else None)
    stc.lost.add(plugin.channels[plugin.current_tool])
    plugin._link_watch_check(plugin.reactor.now)
    plugin._link_watch_check(plugin.reactor.now + seconds)


plugin, stc, query, heaters = build()
heaters[0].set_temp(250.)
plugin.current_tool = 0
query.responses = [True, True, True]          # 入坞 / 在坞 / 上头
lost_for(plugin, stc, 3.5)
scripts = plugin.gcode.scripts
check("recover: pauses the print before moving",
      'PAUSE' in scripts and scripts.index('PAUSE') < scripts.index('G90'))
check("recover: heater target cleared during the switch",
      heaters[0].sets[-2:] == [0., 250.] and heaters[0].target_temp == 250.)
check("recover: docks and picks the tool again",
      len(moves(plugin)) == 12 and plugin.current_tool == 0)
check("recover: resumes the print after the switch",
      scripts[-1] == 'RESUME' and plugin.link_recover_result['ok'])
check("recover: switch window released afterwards",
      stc.calls[-1] == ('outage', 1, False))

plugin, stc, query, heaters = build()
heaters[0].set_temp(250.)
plugin.current_tool = 0
lost_for(plugin, stc, 2.0)                    # 断链不足 3 秒
check("recover: brief link loss ignored",
      'PAUSE' not in plugin.gcode.scripts and heaters[0].target_temp == 250.)

plugin, stc, query, heaters = build()
heaters[0].set_temp(250.)
plugin.current_tool = 0
lost_for(plugin, stc, 3.5, state='paused')     # 不在打印: 只由 spi_stc_io 清目标
check("recover: no re-seat when not printing",
      'PAUSE' not in plugin.gcode.scripts and moves(plugin) == [])

plugin, stc, query, heaters = build()
heaters[0].set_temp(250.)
plugin.current_tool = 0
query.responses = [False, False, False, False, False, False, False]
lost_for(plugin, stc, 3.5)                     # 放回后入坞确认一直失败
check("recover: failed re-seat stays paused with heater off",
      'RESUME' not in plugin.gcode.scripts and heaters[0].target_temp == 0.
      and not plugin.link_recover_result['ok'] and plugin.is_changing is False)
check("recover: failed re-seat releases the switch window",
      ('outage', 1, False) in stc.calls)

plugin, stc, query, heaters = build({'clear_target_on_switch': False})
heaters[0].set_temp(250.)
plugin.current_tool = 0
query.responses = [True, True, True]
lost_for(plugin, stc, 3.5)
check("no clear: link recovery still clears, then restores the target",
      heaters[0].sets[-2:] == [0., 250.] and plugin.gcode.scripts[-1] == 'RESUME')

# ==================================================================== 看门狗回调
plugin, stc, query, heaters = build()
plugin.cmd_WATCHDOG_SYNC(GcmdMock({'CHANNEL': 'P2', 'ACTION': 'SET'}))
check("watchdog: SET maps channel P2 to T1", plugin.current_tool == 1)
plugin.cmd_WATCHDOG_SYNC(GcmdMock({'CHANNEL': 'P1', 'ACTION': 'CLEAR'}))
check("watchdog: CLEAR empties the tool record", plugin.current_tool == -1)
raises("watchdog: bad arguments rejected",
       lambda: plugin.cmd_WATCHDOG_SYNC(GcmdMock({'CHANNEL': 'x', 'ACTION': 'y'})),
       CommandError)

class StepperMock(object):
    def __init__(self, name, mcu, commanded):
        self.name = name
        self.mcu = mcu
        self.commanded = commanded

    def get_name(self):
        return self.name

    def get_mcu_position(self):
        return self.mcu

    def get_commanded_position(self):
        return self.commanded

    def get_step_dist(self):
        return 0.01


class KinMock(object):
    """Cartesian 运动学替身: 归零把两个电机置为 MCU 计数 100 / 指令位置 0."""

    def __init__(self):
        self.steppers = []
        self.limits = [(-1e9, 1e9)] * 3
        self.rails = []
        self.cleared = []
        self.reset()

    def reset(self):
        self.steppers = [StepperMock('stepper_x', 21330, 212.3),
                         StepperMock('stepper_y', 1970, 18.7)]

    def get_steppers(self):
        return self.steppers

    def calc_position(self, stepper_pos):
        return [stepper_pos['stepper_x'], stepper_pos['stepper_y'], 0.]

    def clear_homing_state(self, axes):
        self.cleared.append(axes)


class HomingMock(object):
    def __init__(self, kin):
        self.kin = kin
        self.axes = []

    def cmd_G28(self, hcmd):
        self.axes.append(list(hcmd.params)[0])
        for stepper in self.kin.steppers:
            stepper.mcu, stepper.commanded = 100, 0.


# ==================================================================== 测坞
# 开机: 变量文件里测得的坞坐标覆盖配置文件, 没测过的热端仍用配置值
plugin, stc, query, heaters = build(variables={'dock_positions': {
    1: {'x': 171.5, 'y': 9.5}, 7: {'x': 1., 'y': 2.}}})
check("measure: saved dock overrides the configured one",
      plugin.docks[1] == {'x': 171.5, 'y': 9.5})
check("measure: unmeasured docks keep the configured values",
      plugin.docks[0] == {'x': 200., 'y': 10.} and plugin.docks[2] == {'x': 140., 'y': 10.})
check("measure: records beyond tool_count are kept out of the docks",
      7 not in plugin.docks and plugin.dock_measure.measured_tools() == {1})
check("measure: without saved docks nothing is marked as measured",
      build()[0].dock_measure.measured_tools() == set())
plugin, stc, query, heaters = build(variables={'dock_positions': {'bad': 1}})
check("measure: corrupt table falls back to the configured docks",
      plugin.docks[1] == {'x': 170., 'y': 10.}
      and plugin.dock_measure.measured_tools() == set()
      and any('dock_positions' in text for text in plugin.gcode.messages))

# 保存: 写入变量文件并核对成功后, 换头立即使用新坞坐标
plugin, stc, query, heaters = build(variables={})
def saver(plugin):
    """让 SAVE_VARIABLE 替身像原生实现一样写回变量表."""
    def apply_save(script):
        if script.startswith('SAVE_VARIABLE VARIABLE=dock_positions VALUE='):
            plugin.save_variables.allVariables['dock_positions'] = ast.literal_eval(
                script.split('VALUE=', 1)[1].strip('"'))
    return apply_save


plugin.gcode.on_script = saver(plugin)
plugin.dock_measure._save_dock(2, 141.25, 11.)
check("measure: saved dock takes effect immediately",
      plugin.docks[2] == {'x': 141.25, 'y': 11.}
      and plugin.dock_measure.measured_tools() == {2})
check("measure: whole table is written to the variable file",
      plugin.save_variables.allVariables['dock_positions']
      == {0: {'x': 200., 'y': 10.}, 1: {'x': 170., 'y': 10.},
          2: {'x': 141.25, 'y': 11.}})
plugin.gcode.scripts = []
plugin._release_motion(2, False)
check("measure: tool moves use the measured dock",
      moves(plugin)[0] == 'G0 X141.250000 Y41.000000 F24000'
      and 'G0 X141.250 Y11.000 F24000' in moves(plugin))
raises("measure: dock outside the travel is not saved",
       lambda: plugin.dock_measure._save_dock(2, 400., 11.), CommandError)
check("measure: rejected dock leaves the table unchanged",
      plugin.docks[2] == {'x': 141.25, 'y': 11.})
plugin.is_changing = True
raises("measure: no measuring during a tool change",
       lambda: plugin.dock_measure._require_idle(GcmdMock({})), CommandError)
plugin.is_changing = False
plugin.nozzle_calibration.active = True
raises("measure: no measuring during contact calibration",
       lambda: plugin.dock_measure._require_idle(GcmdMock({})), CommandError)
raises("measure: bad variable name rejected",
       lambda: build({'dock_variable': 'a b'}), ConfigError)

# 完整测量: Y 退让 -> 归零 X -> 归零 Y, 按电机净位移反算起点并保存为 T0
plugin, stc, query, heaters = build(variables={})
toolhead = plugin.printer.objects['toolhead']
kin = toolhead.kin = KinMock()
toolhead.get_kinematics = lambda: kin
toolhead.velocities = []
toolhead.get_max_velocity = lambda: (500., 5000.)
toolhead.set_max_velocities = lambda *args: toolhead.velocities.append(args)
plugin.printer.objects['homing'] = HomingMock(kin)
plugin.gcode.on_script = saver(plugin)


def near(dock, x, y):
    return abs(dock['x'] - x) < 1e-6 and abs(dock['y'] - y) < 1e-6


plugin.dock_measure.cmd_MEASURE_DOCK_POSITION(GcmdMock({'T': 0}))
check("measure: pullback, then home X before Y",
      any('G0 Y30.000 F1800' in script for script in plugin.gcode.scripts)
      and plugin.printer.objects['homing'].axes == ['X', 'Y'])
check("measure: start point reconstructed from net stepper travel",
      near(plugin.docks[0], 212.3, 18.7)
      and plugin.dock_measure.last_result['saved'] is True)
check("measure: speed limit is restored after measuring",
      not plugin.dock_measure.measuring
      and toolhead.velocities[-1] == (500., 5000., None, None))
kin.reset()
plugin.dock_measure.cmd_MEASURE_DOCK_POSITION(GcmdMock({}))
check("measure: run without T reports without saving",
      near(plugin.dock_measure.last_result, 212.3, 18.7)
      and plugin.dock_measure.last_result['tool'] is None
      and plugin.dock_measure.last_result['saved'] is False
      and plugin.dock_measure.measured_tools() == {0})
plugin.dock_measure.last_result = None
report = GcmdMock({})
plugin.dock_measure.cmd_DOCK_MEASURE_REPORT(report)
check("measure: report without a result says so",
      '没有可用的测量结果' in report.messages[-1])
toolhead.kin = kin = KinMock()
plugin.printer.objects['stepper_enable'] = type(
    'StepperEnable', (), {'set_motors_enable': staticmethod(lambda names, on: None)})()
plugin.dock_measure.cmd_DOCK_MEASURE_UNLOCK(GcmdMock({}))
check("measure: unlock invalidates XY homing state", kin.cleared == ['xy'])

# ========================================================= 入口光电到位检测
def arrive(triggered, enabled=1, configured=True):
    plugin, stc, query, heaters = build()
    plugin.dock_arrive_configured = configured
    plugin.dock_arrive_state = triggered
    plugin.enable_dock_check = enabled
    plugin.current_tool = 0
    return plugin, stc, query, heaters


plugin, stc, query, heaters = arrive(triggered=True)
query.responses = [True]
check("arrive: confirmed entry lets the release continue",
      plugin._release_tool(0) is True and len(moves(plugin)) == 6)
plugin, stc, query, heaters = arrive(triggered=False)
check("arrive: unconfirmed entry stops at the entry",
      plugin._release_tool(0) is False and len(moves(plugin)) == 1)
plugin, stc, query, heaters = arrive(triggered=False)
heaters[0].set_temp(250.)
query.responses = [True]
plugin._release_tool(0)
check("arrive: aborted release restores the heater target",
      heaters[0].target_temp == 250. and plugin.heater_window['tool'] == -1)
check("arrive: aborted release maps the tool back to the head line",
      ('active', 1, True) in stc.calls and suspends(stc) == []
      and stc.calls[-1] == ('outage', 1, False))
plugin, stc, query, heaters = arrive(triggered=False, enabled=0)
query.responses = [True]
check("arrive: disabled check does not block the release",
      plugin._release_tool(0) is True and len(moves(plugin)) == 6)
plugin, stc, query, heaters = arrive(triggered=False, configured=False)
query.responses = [True]
check("arrive: without a sensor pin the release is unchanged",
      plugin._release_tool(0) is True and len(moves(plugin)) == 6)
plugin.gcode.scripts = []
plugin.cmd_DISABLE_DOCK_CHECK(GcmdMock({}))
check("arrive: check can be switched off by command",
      plugin.enable_dock_check == 0)
plugin.cmd_ENABLE_DOCK_CHECK(GcmdMock({}))
plugin.cmd_GET_DOCK_ARRIVE_STATUS(GcmdMock({}))
check("arrive: status commands answer",
      plugin.enable_dock_check == 1 and 'dock_arrive_pin' in plugin.gcode.messages[-1])

# 换头时入口未到位: 热端仍在工具头上. 打印中 -> 暂停并正常返回; 非打印 -> 报错
class PrintStatsMock(object):
    def __init__(self, state):
        self.state = state

    def get_status(self, eventtime):
        return {'state': self.state}


plugin, stc, query, heaters = arrive(triggered=False)
plugin.printer.objects['print_stats'] = PrintStatsMock('printing')
plugin.gcode.scripts = []
plugin._execute_tool_change(1)
check("arrive: failed entry during a print pauses instead of picking",
      plugin.gcode.scripts.count('PAUSE') == 1 and plugin.current_tool == 0
      and plugin.total_changes == 0 and plugin.is_changing is False)
plugin, stc, query, heaters = arrive(triggered=False)
raises("arrive: failed entry outside a print raises",
       lambda: plugin._execute_tool_change(1), CommandError)
check("arrive: failed entry leaves the old tool mounted",
      plugin.current_tool == 0 and plugin.total_changes == 0)
plugin, stc, query, heaters = arrive(triggered=False)
heaters[0].set_temp(250.)
plugin._link_recover(0, 3.5)
check("arrive: link recovery reports the failed entry",
      heaters[0].target_temp == 0. and plugin.link_recover_result['ok'] is False
      and '入口光电' in plugin.link_recover_result['error']
      and 'RESUME' not in plugin.gcode.scripts and plugin.is_changing is False)
plugin, stc, query, heaters = build(MIXED)
plugin.dock_arrive_configured = True
plugin.current_tool = 1
plugin._release_tool(1)
check("arrive: aborted release of a wired tool registers it as active again",
      stc.calls[-1] == ('active', 6, False))

# ====================================================== 工具在位 / 断料检测
plugin, stc, query, heaters = build()
check("presence: inert without a configured sensor",
      plugin.tool_presence.get_status()['filament_detected'] is None
      and plugin.tool_presence.finish(1) is True)
raises("presence: pickup check needs the sensor name",
       lambda: build({'tool_pickup_check_enable': True}), ConfigError)
raises("presence: sensor name must be a plain object name",
       lambda: build({'tool_presence_sensor': 'tool 1'}), ConfigError)
plugin, stc, query, heaters = build({'tool_presence_sensor': 'tool',
                                     'tool_pickup_check_enable': True})
check("presence: sensor and pickup check are parsed",
      plugin.tool_presence.name == 'tool' and plugin.tool_presence.pickup)
raises("presence: SET_TOOL_SENSOR rejected before the sensor is ready",
       lambda: plugin.gcode.commands['SET_TOOL_SENSOR'](GcmdMock({})), CommandError)
query.responses = [True, True]
plugin._pickup_tool(1)
check("presence: pickup without a ready sensor runs unchanged",
      len(moves(plugin)) == 6 and plugin.tool_presence.job is None)

# ============================================================ 接触式对刀
plugin, stc, query, heaters = build()
check("calibration: no commands without calibration_pin",
      'TC_CALIBRATE' not in plugin.gcode.commands
      and plugin.nozzle_calibration.get_status(0.) == {
          'configured': False, 'active': False, 'switch_triggered': None,
          'progress': None, 'pending_offsets': None, 'last': None})

# ================================================================== 状态汇总
plugin, stc, query, heaters = build()
status = plugin.get_status(0.)
check("status: integrated functions are reported",
      all(key in status for key in (
          'dock_measurement', 'dock_position_storage', 'dock_arrive',
          'dock_entry_flow', 'tool_presence', 'nozzle_calibration'))
      and status['dock_arrive'] == {'enabled': True, 'configured': False,
                                    'triggered': False})
plugin.cmd_GET_TOOL_STATUS(GcmdMock({}))
check("status: GET_TOOL_STATUS names the dock coordinate sources",
      any('坐标来源: 配置文件 t1_dock_x/y' in text for text in plugin.gcode.messages)
      and any('接触式对刀: 未配置' in text for text in plugin.gcode.messages))
plugin.dock_measure.measured.add(1)
plugin.cmd_GET_TOOL_STATUS(GcmdMock({}))
check("status: GET_TOOL_STATUS marks measured docks",
      any('T1:' in text and '坐标来源: 测坞' in text
          for text in plugin.gcode.messages))

# ============================================== 换头流程与链路可靠性的其余保护
# SET_CURRENT_TOOL: 只提示不拦截. 记录与链路直读矛盾时给出警告
plugin, stc, query, heaters = build()
stc.lost.discard(1)                           # T0 的停靠通道仍在应答
plugin.cmd_SET_CURRENT_TOOL(GcmdMock({'T': 0}))
check("record: tool still answering in its dock is reported",
      plugin.current_tool == 0
      and any('T0 的停靠通道 P1 仍在应答' in text for text in plugin.gcode.messages))
plugin, stc, query, heaters = build()
stc.lost = {1, 2, 3}                          # 工具头线上仍有小板应答
plugin.cmd_SET_CURRENT_TOOL(GcmdMock({'T': -1}))
check("record: answering head line is reported on unload",
      plugin.current_tool == -1
      and any('工具头线 P10 仍有小板应答' in text for text in plugin.gcode.messages))

# 严格坞位检查: 其余触点热端必须都在自己的坞里, 否则拒绝放回
STRICT = {'strict_dock_occupancy': True}
plugin, stc, query, heaters = build(STRICT)
plugin.current_tool = 0
raises("strict dock: missing spare tool blocks the release",
       lambda: plugin._release_tool(0), CommandError, 'T1, T2')
check("strict dock: blocked release stops at the entry",
      len(moves(plugin)) == 1 and plugin.current_tool == 0)
plugin, stc, query, heaters = build(STRICT)
plugin.current_tool = 0
stc.lost.discard(2)                          # 只有 T0 的坞位是空的
stc.lost.discard(3)
query.responses = [True]
plugin._release_tool(0)
check("strict dock: release continues when every spare tool is docked",
      len(moves(plugin)) == 6)
plugin, stc, query, heaters = build(MIXED)
stc.lost = set()
raises("strict dock: wired tools are not part of the strict check",
       lambda: plugin._release_motion(2, True), CommandError)
check("strict dock: own dock still has to be free",
      len(moves(plugin)) == 1)

# 上次换接在窗口内异常退出, 停靠通道仍是挂起状态: 下一次放回前先恢复
plugin, stc, query, heaters = build()
plugin.current_tool = 0
stc.suspended = {1, 10}
query.responses = [True]
plugin._release_tool(0)
check("release: dock line left suspended by an earlier failure is resumed",
      len(moves(plugin)) == 6 and 1 not in stc.suspended)

# 自动恢复必须赶在温度显示变为 -200 之前清零目标
plugin, stc, query, heaters = build()
plugin._handle_ready()
check("config: default link_recover_delay raises no warning",
      plugin._startup_warnings == [])
plugin, stc, query, heaters = build()
stc.abnormal_delay = 3.
plugin._startup_warnings = []
plugin._handle_connect()
plugin._handle_ready()
check("config: link_recover_delay too close to adc_abnormal_delay is reported",
      len(plugin._startup_warnings) == 1
      and any('link_recover_delay=3.0s' in text for text in plugin.gcode.messages))

failed = [label for label, ok in results if not ok]
for label, ok in results:
    print("PASS" if ok else "FAIL", label)
print("stc_toolchanger V%s: %d checks, %d failed"
      % (m.STC_TOOLCHANGER_VERSION, len(results), len(failed)))
sys.exit(1 if failed else 0)
