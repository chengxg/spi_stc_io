# spi_stc_io 配置模式冒烟测试 (全拉线模式 / 触点模式)
#
# 用法 (仓库根目录):  python spi_stc_io/test/test_wired_mode.py
#
# 本机没有 Klipper 运行依赖 (cffi / termios), 所以把 spi_stc_io 依赖的模块替换成
# 空壳, 只验证不碰硬件的部分: 配置解析 (common_channel 可选)、活动通道登记 /
# 通道映射、get_status、链路看门狗的分支。加热器与真实换头流程仍需在机器上验证。
import os
import shutil
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "..", "klipper", "spi_stc_io.py")
PKG = "xextras"

# 空壳包: 复制被测模块, 依赖模块 (bus / buttons / led ...) 置空
root = tempfile.mkdtemp(prefix="stc_pkg_")
os.makedirs(os.path.join(root, PKG))
open(os.path.join(root, PKG, "__init__.py"), "w").close()
shutil.copy(SRC, os.path.join(root, PKG, "spi_stc_io.py"))
open(os.path.join(root, "pins.py"), "w").write(
    "class error(Exception):\n"
    "    pass\n")
for mod in ("buttons", "filament_switch_sensor", "led"):
    open(os.path.join(root, PKG, mod + ".py"), "w").close()
open(os.path.join(root, PKG, "bus.py"), "w").write(
    "import sys\n"
    "class _SPI(object):\n"
    "    def get_mcu(self):\n"
    "        return sys.modules[__name__].MCU\n"
    "    def spi_send(self, data, **kw):\n"
    "        pass\n"
    "def MCU_SPI_from_config(config, mode, default_speed=None):\n"
    "    return _SPI()\n")
sys.path.insert(0, root)


class MCUMock(object):
    def get_printer(self):
        return PRINTER

    def estimated_print_time(self, t):
        return 0.

    def print_time_to_clock(self, t):
        return 0


class GcodeMock(object):
    def error(self, msg):
        return RuntimeError(msg)

    def respond_info(self, msg):
        pass


class PinsMock(object):
    class ChipMock(object):
        def enable_ws2812(self, ch, pin):
            pass

    def __init__(self):
        self.chip = self.ChipMock()

    def register_chip(self, name, obj):
        pass

    def lookup_pin(self, pin, **kwargs):
        chip_name, pin_name = pin.split(':', 1)
        return {
            'chip': self.chip,
            'chip_name': chip_name,
            'pin': pin_name,
        }


class ReactorMock(object):
    NOW = 0.

    def monotonic(self):
        return 0.

    def pause(self, until):
        pass


class PrinterMock(object):
    def __init__(self):
        self.handlers = {}
        self.objects = {}     # 测试按需放入其他对象 (print_stats 等)

    def lookup_object(self, name, default=None):
        if name in self.objects:
            return self.objects[name]
        if name == "pins":
            return PinsMock()
        if name == "gcode":
            return GcodeMock()
        return default

    def register_event_handler(self, event, cb):
        self.handlers[event] = cb

    def get_reactor(self):
        return ReactorMock()


class ConfigError(Exception):
    pass


class ConfigMock(object):
    error = ConfigError

    def __init__(self, options):
        self.options = options

    def get(self, key, default=None):
        return self.options.get(key, default)

    def getint(self, key, default=0, **kw):
        return int(self.options.get(key, default))

    def getfloat(self, key, default=0., **kw):
        value = float(self.options.get(key, default))
        # 与 Klipper 一致: below / above / minval / maxval 越界报配置错误
        if 'below' in kw and value >= kw['below']:
            raise ConfigError("%s must be below %s" % (key, kw['below']))
        if 'above' in kw and value <= kw['above']:
            raise ConfigError("%s must be above %s" % (key, kw['above']))
        if 'minval' in kw and value < kw['minval']:
            raise ConfigError("%s must have minimum value of %s"
                              % (key, kw['minval']))
        if 'maxval' in kw and value > kw['maxval']:
            raise ConfigError("%s must have maximum value of %s"
                              % (key, kw['maxval']))
        return value

    def get_name(self):
        return "spi_stc_io exp"

    def get_printer(self):
        return PRINTER


PRINTER = PrinterMock()
MCU = MCUMock()

import xextras.bus as bus  # noqa: E402
from xextras import spi_stc_io  # noqa: E402

bus.MCU = MCU
spi_stc_io.config = type("config", (), {"error": ConfigError})

results = []


def check(label, cond):
    results.append((label, bool(cond)))


def build(opts):
    return spi_stc_io.SPIStcIO(ConfigMock(opts))


def rejects(label, opts):
    try:
        build(opts)
    except ConfigError:
        check(label, True)
    else:
        check(label, False)


class LEDHelperMock(object):
    def __init__(self, *args):
        pass


spi_stc_io.led.LEDHelper = LEDHelperMock


def build_led(pin):
    return spi_stc_io.SPIStcIOLed(
        ConfigMock({"pin": pin}))


led = build_led("spi_stc_io_exp:P3.9")
check("LED: names expander and parses channel/slot",
      led._ch == 3 and led._pin == 9
      and isinstance(led._expander, PinsMock.ChipMock))
try:
    build_led("spi_stc_io_exp:P0.9")
except ConfigError:
    check("LED: local channel rejected", True)
else:
    check("LED: local channel rejected", False)
try:
    build_led("spi_stc_io_exp:P3.12")
except ConfigError:
    check("LED: out-of-range slot rejected", True)
else:
    check("LED: out-of-range slot rejected", False)


# ---- 全拉线模式 (不配置 common_channel) ----
e = build({})
check("wired: common_channel 缺省为空", e._common_ch is None)
check("wired: get_status common_channel 为 None",
      e.get_status()["common_channel"] is None)
e.set_active_channel(3)
check("wired: 登记活动工具", e._active_ch == 3)
check("wired: 不建立通道映射", e._ch_route == {})
check("wired: 不挂起任何通道", e._suspend_mask == 0)
check("wired: get_status active_channel", e.get_status()["active_channel"] == "P3")
e.set_active_channel(None)
check("wired: 清除活动工具", e._active_ch is None and e._suspend_mask == 0)

e = build({"common_channel": "  "})
check("wired: common_channel 留空等同不配置", e._common_ch is None)

rejects("wired: initial_active_channel 报错", {"initial_active_channel": "P3"})

e = build({"link_watchdog_interval": 5.})
check("wired: 看门狗不要求 watchdog_tool_macro", e._wd_interval == 5.)
e._wd_evaluate(1000.)
check("wired: 看门狗跳过映射评估", e._wd_last_result == "wired")

# ---- 触点模式 (配置 common_channel) ----
e = build({"common_channel": "P10"})
check("contact: common_channel 解析", e._common_ch == 10)
e.set_active_channel(3)
check("contact: 活动通道映射到公共通道", e._ch_route == {3: 10})
check("contact: 活动工具的停靠槽被挂起", bool(e._suspend_mask & (1 << 3)))
status = e.get_status()
check("contact: get_status", status["common_channel"] == "P10"
      and status["channel_map"] == {"P3": "P10"})
check("contact: 逻辑->物理通道翻译",
      e._phys_ch(3) == 10 and e._phys_ch(10) == 10)
e.set_active_channel(None)
check("contact: 清除映射并恢复停靠槽",
      e._ch_route == {} and e._active_ch is None
      and not (e._suspend_mask & (1 << 3)))

e = build({"common_channel": "P10", "initial_active_channel": "P3"})
check("contact: initial_active_channel 恢复映射",
      e._ch_route == {3: 10} and e._active_ch == 3)

# 混合模式: 触点扩展器上登记拉线热端 (mapped=False), 不建立映射也不挂起通道
e = build({"common_channel": "P10"})
e.set_active_channel(3, mapped=False)
check("mixed: wired tool registered without mapping",
      e._active_ch == 3 and e._ch_route == {} and e._suspend_mask == 0)
e.set_active_channel(3)
check("mixed: contact tool still maps to the common channel",
      e._ch_route == {3: 10})
e.set_active_channel(None, mapped=False)
check("mixed: clearing with mapped=False", e._active_ch is None
      and e._ch_route == {})

e = build({"common_channel": "P10", "link_watchdog_interval": 5.,
           "watchdog_tool_macro": "sync_macro"})
check("watchdog: interval reported", e.get_watchdog_interval() == 5.)
check("watchdog: dock channels accepted", e.set_watchdog_dock_channels([1, 3]))
check("watchdog: dock channels stored", e._wd_dock_channels == [1, 3])
check("watchdog: explicit list not overwritten",
      e.set_watchdog_dock_channels([2]) is False
      and e._wd_dock_channels == [1, 3])
check("watchdog: forced overwrite", e.set_watchdog_dock_channels([2], force=True)
      and e._wd_dock_channels == [2])
try:
    e.set_watchdog_dock_channels([0])
    check("watchdog: P0 rejected", False)
except RuntimeError:
    check("watchdog: P0 rejected", True)
e = build({"common_channel": "P10", "watchdog_dock_channels": "P2,P3"})
check("watchdog: configured list kept",
      e.set_watchdog_dock_channels([1]) is False and e._wd_dock_channels == [2, 3])

rejects("contact: 看门狗缺 watchdog_tool_macro 报错",
        {"common_channel": "P10", "link_watchdog_interval": 5.})
rejects("common_channel 不能是 P0", {"common_channel": "P0"})

# ---- 断链反应: ADC 宽限 / 换接窗口 / 意外断链清加热目标 ----
e = build({"common_channel": "P10"})
check("grace: default abnormal delay is 5s", e._abnormal_delay(3) == 5.0)
e.set_expected_outage(3, True)
check("grace: switch window uses the long hold",
      e._abnormal_delay(3) == 40.0 and e._abnormal_delay(4) == 5.0)
e.set_expected_outage(3, False)
check("grace: hold restored after the switch window", e._abnormal_delay(3) == 5.0)
e = build({"common_channel": "P10", "adc_abnormal_delay": 8.})
check("grace: adc_abnormal_delay configurable", e._abnormal_delay(3) == 8.0)
rejects("grace: delay below the minimum rejected",
        {"common_channel": "P10", "adc_abnormal_delay": 0.5})


class HeaterMock(object):
    def __init__(self, target):
        self.target_temp = target

    def set_temp(self, value):
        self.target_temp = value


class AdcMock(object):
    def __init__(self, ch, lost):
        self.ch = ch
        self.lost = lost

    def get_link_lost_duration(self, print_time):
        return self.lost


class StatsMock(object):
    def __init__(self, state):
        self.state = state


e = build({"common_channel": "P10"})
heater = HeaterMock(200.)
adc = AdcMock(2, None)
e._wd_heaters = [('extruder1', heater, adc)]
e._active_ch = 1
stats = StatsMock('standby')
e._printer.objects['print_stats'] = stats


def guard_clears(state, ch, lost, outage=False):
    """给定打印状态 / 通道 / 断链时长, 返回是否清零了加热目标."""
    heater.target_temp = 200.
    stats.state = state
    adc.ch = ch
    adc.lost = lost
    e._switch_outage = {ch} if outage else set()
    e._link_target_guard(1000.)
    return heater.target_temp == 0.


check("guard: idle active heater cleared after 3s",
      not guard_clears('standby', 1, 2.9) and guard_clears('standby', 1, 3.0))
check("guard: paused active heater cleared",
      guard_clears('paused', 1, 3.0))
check("guard: printing active heater left to the toolchanger",
      not guard_clears('printing', 1, 30.))
check("guard: printing spare heater cleared",
      guard_clears('printing', 2, 3.0))
check("guard: switch window is not touched",
      not guard_clears('printing', 2, 30., outage=True))
check("guard: no outage means no action", not guard_clears('standby', 1, None))
e.set_expected_outage(None, False)
check("grace: all switch windows can be cleared at once",
      e._switch_outage == set())

# ---- 非阻塞链路探测: start_link_probe / probe_link ----
e = build({"common_channel": "P10"})


def fake_read(key):
    # 直读成功: STATUS=0 (链接); 与真实读路径一样刷新链路镜像
    e._note_link_status(key[0], 0)
    return (0, 0)


e.read_register_with_status = fake_read
check("probe: read without a prior start is immediate",
      e.probe_link(4, wait=False) is False)
e.start_link_probe(4)
check("probe: wait flag returns the confirmed state", e.probe_link(4) is False)
check("probe: state cleared after reading", 4 not in e._probe_since)
e.set_channel_suspended(4, True)
try:
    e.probe_link(4)
    check("probe: suspended channel rejected", False)
except RuntimeError:
    check("probe: suspended channel rejected", True)
e.set_channel_suspended(4, False)
e._used_channels = set()
e.start_link_probe(4)
check("probe: unused channel needs the poke settle time",
      e._probe_since[4][1] > 0.6)

# ---- STC_IO_WATCHDOG: 只读状态命令 ----
e._wd_interval = 1.
e._wd_last_result = 'alert:D'
e._wd_dock_channels = [1, 2, 3]
e._link_state_mask = (1 << 2) | (1 << 3) | (1 << 10)
e._suspend_mask = 1 << 10


class WatchPrinterMock(PrinterMock):
    def lookup_objects(self, prefix):
        return [("spi_stc_io exp", e)]

    def lookup_object(self, name, default=None):
        if name == "gcode":
            return GcodeMock()
        return default


class WatchGcmd(object):
    error = RuntimeError

    def __init__(self, params):
        self.params = params
        self.text = []

    def get(self, key, default=None):
        return self.params.get(key, default)

    def respond_info(self, msg):
        self.text.append(msg)


watch_printer = WatchPrinterMock()
query = spi_stc_io.SPIStcIOQuery(watch_printer)
out = WatchGcmd({})
query.cmd_STC_IO_WATCHDOG(out)
text = '\n'.join(out.text)
check("watchdog: command reports the last result and its meaning",
      "末轮结果: alert:D" in text and "无法判断工具头上是哪个热端" in text)
check("watchdog: command lists empty docks and the suspended common line",
      "空停靠位 (断链且未挂起): P2, P3" in text and "P10 (挂起中" in text)
e._wd_interval = 0.
out = WatchGcmd({})
query.cmd_STC_IO_WATCHDOG(out)
check("watchdog: disabled watchdog is reported",
      "未启用" in '\n'.join(out.text))
e._wd_interval = 1.
e._wd_last_result = 'watch:OK1'
e._wd_last_sync = {'action': 'set', 'channel': 'P3'}
out = WatchGcmd({})
query.cmd_STC_IO_WATCHDOG(out)
text = '\n'.join(out.text)
check("watchdog: pending verdict and sync channel are shown correctly",
      "等待下一轮复核" in text and "set P3" in text)

# ---- 放置等待: 停靠位空出后公共线保持轮询, 等热端放到位, 不立即判"去向不明" ----


def placement(board_on_head):
    """空载、P2 的坞位空出、公共线未挂起. board_on_head=True 时公共线上有小板."""
    exp = build({"common_channel": "P10", "link_watchdog_interval": 1.,
                 "watchdog_tool_macro": "sync_macro"})
    exp._wd_dock_channels = [1, 2, 3]
    exp._wd_poked = True
    exp._link_state_mask = (1 << 2) | (1 << 10)     # P2 空, 公共线断链
    exp.read_register_with_status = (
        lambda key: (0, 0 if board_on_head else 1))
    exp._read_batch_16 = lambda keys: [(0, 0, False)] * len(keys)
    return exp


exp = placement(False)
check("place wait: default is 15s", exp._wd_place_wait == 15.)
exp._wd_evaluate(100.)
exp._wd_evaluate(101.)
exp._wd_evaluate(108.)
check("place wait: no board yet keeps the common line polled",
      exp._wd_last_result == 'await' and not exp._suspend_mask & (1 << 10)
      and exp._wd_probe_after == 0.)
exp._wd_evaluate(115.)
check("place wait: two rounds still confirm after the wait",
      exp._wd_last_result == 'watch:E')
exp._wd_evaluate(116.)
check("place wait: declared missing only after the wait",
      exp._wd_last_result == 'alert:E' and exp._suspend_mask & (1 << 10)
      and exp._wd_probe_after == 116. + 60.)
exp = placement(False)
exp._wd_evaluate(100.)
exp._wd_evaluate(101.)
exp._link_state_mask = 0                         # 热端放回了坞里
exp._wd_evaluate(102.)
exp._wd_evaluate(103.)
check("place wait: tool returned to its dock ends the wait",
      exp._wd_wait_since is None and exp._wd_last_result == 'ok')
exp = placement(True)
exp._wd_evaluate(100.)
check("place wait: board on the head is confirmed without waiting",
      exp._wd_last_result == 'watch:A' and exp._wd_wait_since is None)
exp = build({"common_channel": "P10", "link_watchdog_interval": 1.,
             "watchdog_tool_macro": "sync_macro", "watchdog_place_wait": 0.})
check("place wait: can be switched off", exp._wd_place_wait == 0.)

# ---- 带引脚命令: PIN=P<通道>.<引脚> 合并写法 (兼容 CHANNEL + PIN) ----


class PinPrinterMock(PrinterMock):
    def __init__(self, expander):
        PrinterMock.__init__(self)
        self.expander = expander

    def lookup_objects(self, name):
        return [("spi_stc_io exp", self.expander)]


class PinGcmd(object):
    error = RuntimeError

    def __init__(self, params):
        self.params = params
        self.text = []

    def get(self, key, default=None):
        return self.params.get(key, default)

    def get_int(self, key, default=0, minval=None, maxval=None):
        value = int(self.params.get(key, default))
        if minval is not None and value < minval:
            raise RuntimeError("%s must be at least %s" % (key, minval))
        if maxval is not None and value > maxval:
            raise RuntimeError("%s must be at most %s" % (key, maxval))
        return value

    def get_float(self, key, default=0., minval=None, maxval=None):
        value = float(self.params.get(key, default))
        if minval is not None and value < minval:
            raise RuntimeError("%s must be at least %s" % (key, minval))
        if maxval is not None and value > maxval:
            raise RuntimeError("%s must be at most %s" % (key, maxval))
        return value

    def respond_info(self, msg):
        self.text.append(msg)


pin_exp = build({})
pin_exp.reg_dict = {}
pin_exp.read_register_with_status = lambda key: (0x0ABC, 0)
pin_exp.sent = []
pin_exp.send_register_now = lambda key: pin_exp.sent.append(key)
pin_exp.send_register_now_32 = pin_exp.send_register_now
pin_exp.set_ws2812_rgb = (
    lambda ch, r, g, b, pin: pin_exp.sent.append(("rgb", ch, r, g, b, pin)))
pin_query = spi_stc_io.SPIStcIOQuery(PinPrinterMock(pin_exp))


def pin_cmd(name, params):
    out = PinGcmd(params)
    try:
        getattr(pin_query, name)(out)
    except RuntimeError as e:
        return out, str(e)
    return out, None


def pin_rejects(label, name, params, needle):
    out, err = pin_cmd(name, params)
    check(label, err is not None and needle in err)


for gcode, name, rgb in (
        ("ADC_EN", "cmd_STC_IO_ADC_EN", False),
        ("ADC", "cmd_STC_IO_ADC", False),
        ("LED", "cmd_STC_IO_LED", True)):
    for params, ch, pin in (
            ({"PIN": "P4.10"}, 4, 10),
            ({"PIN": "p10.0"}, 10, 0),
            ({"PIN": "P4.10", "CHANNEL": "P4"}, 4, 10),
            ({"CHANNEL": "P4", "PIN": "10"}, 4, 10),
            ({"CHANNEL": "4", "PIN": "10"}, 4, 10)):
        del pin_exp.sent[:]
        pin_exp.reg_dict.clear()
        out, err = pin_cmd(name, params)
        if rgb:
            ok = (err is None and pin_exp.sent[-1] == ("rgb", ch, 0, 0, 0, pin)
                  and "P%d.%d WS2812" % (ch, pin) in '\n'.join(out.text))
        else:
            ok = (err is None and "P%d.%d ADC" % (ch, pin) in '\n'.join(out.text)
                  and ((ch, spi_stc_io.REG_ADC_EN) in pin_exp.sent
                       ) == (gcode == "ADC_EN"))
        check("pin %s: %s -> P%d.%d" % (gcode, params, ch, pin), ok)

out, err = pin_cmd("cmd_STC_IO_LED", {"PIN": "P4.10", "RED": 1., "CHANNEL": "P5"})
check("pin LED: CHANNEL conflicting with PIN is rejected",
      err is not None and "conflicts" in err)
out, err = pin_cmd("cmd_STC_IO_LED", {"CHANNEL": "P4", "RED": 1.})
check("pin LED: CHANNEL alone keeps the default slot 9",
      err is None and pin_exp.sent[-1] == ("rgb", 4, 255, 0, 0, 9))
del pin_exp.sent[:]
pin_exp.enable_ws2812 = lambda ch, pin: pin_exp.sent.append(("enable", ch, pin))
pin_exp.reg_dict = {(4, spi_stc_io.REG_PWM_EN): 0}
out, err = pin_cmd("cmd_STC_IO_LED", {"PIN": "P4.10"})
check("pin LED: first use registers the slot given in PIN",
      err is None and pin_exp.sent[0] == ("enable", 4, 10)
      and (4, spi_stc_io.REG_PIN_F0_BASE + 10) in pin_exp.sent)
pin_exp.reg_dict = {}

# 读回走影子表 (写后读回一致), 供 SPI_TEST 的写后读回检测
pin_exp.reg_dict = {}
pin_exp.read_register_with_status = (
    lambda key: (pin_exp.reg_dict.get(key, 0), 0))


def echo_xfer(data):
    value = pin_exp.reg_dict.get((data[0], data[1] & 0x7F), 0)
    return {'response': bytearray([0, 0, 0, (value >> 8) & 0xFF, value & 0xFF, 0])}


pin_exp.spi_xfer = echo_xfer

pin_exp._read_with_retry = (
    lambda ch, reg, count: (0, 0, bytearray(6), 0))
out, err = pin_cmd("cmd_STC_IO_READ", {"PIN": "P4.10", "REG": "DIR|DATA"})
check("pin READ: PIN=P4.10 reads one pin of channel 4",
      err is None and out.text[-1].strip()[:6] == "P4.10:")
out, err = pin_cmd("cmd_STC_IO_READ", {"CHANNEL": "P4", "PIN": "10"})
check("pin READ: CHANNEL + PIN still reads one pin",
      err is None and out.text[-1].strip()[:6] == "P4.10:")
out, err = pin_cmd("cmd_STC_IO_READ", {"CHANNEL": "P4"})
check("pin READ: CHANNEL alone reads the whole channel",
      err is None and len(out.text) == 1 + 16)
out, err = pin_cmd("cmd_STC_IO_READ", {"CHANNEL": "P4", "PIN": "ALL"})
check("pin READ: PIN=ALL reads the whole channel",
      err is None and len(out.text) == 1 + 16)

pin_rejects("pin ADC: missing PIN and CHANNEL", "cmd_STC_IO_ADC", {},
            "Missing parameter 'PIN'")
pin_rejects("pin ADC: bare pin number without CHANNEL", "cmd_STC_IO_ADC",
            {"PIN": "10"}, "PIN=P")
pin_rejects("pin ADC: slot beyond the data slots", "cmd_STC_IO_ADC",
            {"PIN": "P4.12"}, "out of range")
pin_rejects("pin ADC: malformed pin", "cmd_STC_IO_ADC",
            {"PIN": "4.10"}, "Invalid pin name")
pin_rejects("pin ADC: pin number out of range", "cmd_STC_IO_ADC",
            {"PIN": "P4.16"}, "out of range")
pin_rejects("pin LED: local node has no WS2812", "cmd_STC_IO_LED",
            {"PIN": "P0.9"}, "P0")
pin_rejects("pin LED: negative slot in the old form", "cmd_STC_IO_LED",
            {"CHANNEL": "P4", "PIN": "-1"}, "out of range")
pin_rejects("pin READ: unknown channel", "cmd_STC_IO_READ",
            {"PIN": "P11.1"}, "Invalid pin channel")
out, err = pin_cmd("cmd_STC_IO_READ", {"PIN": "10"})
check("pin READ: bare pin number without CHANNEL is rejected",
      err is not None and "needs CHANNEL" in err)

out, err = pin_cmd("cmd_STC_IO_SPI_TEST",
                   {"PIN": "P0.3", "TOGGLE": 0})
check("pin SPI_TEST: PIN=P0.3 selects local pin 3",
      err is None and "via P0.3" in '\n'.join(out.text))
out, err = pin_cmd("cmd_STC_IO_SPI_TEST", {"PIN": "3", "TOGGLE": 0})
check("pin SPI_TEST: bare pin number still selects a local pin",
      err is None and "via P0.3" in '\n'.join(out.text))
pin_rejects("pin SPI_TEST: remote channel is rejected", "cmd_STC_IO_SPI_TEST",
            {"PIN": "P4.3"}, "P4.3")
pin_rejects("pin SPI_TEST: P0 pin beyond 0..7", "cmd_STC_IO_SPI_TEST",
            {"PIN": "P0.8"}, "out of range")

# ---- 非加热器 ADC (断料传感器 / 模拟按键等): 换接窗口沿用末次值 + 跳变护栏 ----


def build_adc(ch, pin, range_check_count=0):
    """在真实扩展器上建一个 ADC, 返回 (adc, 喂给 callback 的值列表)."""
    exp = build({})
    adc = spi_stc_io.SPIStcIO_adc(exp, {'pin': 'P%d.%d' % (ch, pin)}, ch, pin)
    fed = []
    adc.setup_adc_sample(0.05, minval=0., maxval=1.,
                         range_check_count=range_check_count)
    adc.setup_adc_callback(lambda samples: fed.append(samples[0][1]))
    return adc, fed


def adc_value(adc):
    return round(adc._last_state[1], 6)


def adc_raw_value(adc, raw):
    """raw 对应的归一化读数 (与 adc_value 同样舍入, 便于比较)."""
    return round(raw / adc._adc_max, 6)


adc, fed = build_adc(4, 3)
v1050 = adc_raw_value(adc, 1050)
adc.process_sample(1., 1000)
adc.process_sample(2., 1050)
check("plain adc: first sample and small changes are adopted at once",
      adc_value(adc) == v1050 and round(fed[-1], 6) == adc_value(adc))
adc.process_sample(3., 2000)
check("plain adc: a single jumping sample is not adopted",
      adc_value(adc) == v1050 and round(fed[-1], 6) == adc_value(adc))
adc.process_sample(4., 2100)
adc.process_sample(5., 500)
check("plain adc: an inconsistent jump restarts the confirmation",
      adc_value(adc) == v1050)
adc.process_sample(6., 2000)
adc.process_sample(7., 2000)
check("plain adc: two consistent samples are adopted",
      adc_value(adc) == adc_raw_value(adc, 2000)
      and round(fed[-1], 6) == adc_value(adc))
adc.process_sample(8., 0)
check("plain adc: a single zero sample is not adopted", adc_value(adc) > 0.4)
adc.process_sample(9., 0)
check("plain adc: zero stays a valid level outside the switch window",
      adc_value(adc) == 0. and fed[-1] == 0.)

adc, fed = build_adc(4, 3)
held = adc_raw_value(adc, 1000)
adc.process_sample(1., 1000)
adc._expander.set_expected_outage(4, True)
for t, raw in ((2., 0), (3., 3000), (4., 3000), (5., 3000), (6., 1000)):
    adc.process_sample(t, raw)
check("switch window: plain adc keeps its last value for any sample",
      adc_value(adc) == held
      and [round(v, 6) for v in fed[-5:]] == [held] * 5)
adc.process_openwire(7.)
check("switch window: link loss during the window changes nothing",
      round(fed[-1], 6) == held and adc_value(adc) == held)
adc._expander.set_expected_outage(4, False)
adc.process_sample(8., 3000)
check("switch window: after the window a jump still needs confirmation",
      adc_value(adc) == held and round(fed[-1], 6) == held)
adc.process_sample(9., 3000)
check("switch window: a stable new level is adopted after the window",
      adc_value(adc) == adc_raw_value(adc, 3000))
adc.process_sample(10., 3000)
adc._expander.set_expected_outage(4, True)
adc.process_sample(11., 0)
check("switch window: a second window holds the new value again",
      adc_value(adc) == adc_raw_value(adc, 3000)
      and round(fed[-1], 6) == adc_value(adc))

adc, fed = build_adc(5, 3)
adc._expander.set_expected_outage(4, True)
adc.process_sample(1., 1000)
check("switch window: a window on another channel does not hold this adc",
      adc_value(adc) == adc_raw_value(adc, 1000))
adc, fed = build_adc(4, 3)
adc._expander.set_expected_outage(4, True)
adc.process_sample(1., 1000)
check("switch window: a window before the first sample adopts nothing",
      adc_value(adc) == 0. and fed[-1] == 0.)

# 加热器 ADC 保持原行为: 窗口内一致的真实读数照常采纳, 不被沿用
adc, fed = build_adc(4, 3, range_check_count=8)
adc.process_sample(1., 1000)
adc._expander.set_expected_outage(4, True)
adc.process_sample(2., 2000)
adc.process_sample(3., 2000)
check("switch window: heater adc still adopts consistent readings",
      adc_value(adc) == adc_raw_value(adc, 2000))
check("switch window: heater adc keeps its own jump bookkeeping",
      adc._jump_adopted_at == 3. and adc._window_hold is False)

shutil.rmtree(root, ignore_errors=True)

failed = [label for label, ok in results if not ok]
for label, ok in results:
    print("PASS" if ok else "FAIL", label)
print("spi_stc_io V%s: %d checks, %d failed"
      % (spi_stc_io.SPI_STC_IO_VERSION, len(results), len(failed)))
sys.exit(1 if failed else 0)
