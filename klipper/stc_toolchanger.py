# stc_toolchanger.py
# =============================================================================
# Klipper 磁吸式换头插件 (触点 / 拉线混合模式), 与 spi_stc_io 扩展板集成
# =============================================================================
# 本文件基于社区 my_toolchanger.py 修改而来 (GPLv3), 增加了 spi_stc_io 扩展板集成,
# 并支持触点热端与拉线热端混用.
#
# 两种热端:
#   contact (触点热端): 在停靠坞时走自己的停靠通道, 上到工具头后经触点接到公共
#     通道 (spi_stc_io 的 common_channel). 插件用扩展板的链路状态判断热端位置:
#     放回前确认坞位为空, 放回 / 抓取后确认链路, 接触不良时自动重新抓放.
#   wired (拉线热端): 同样有停靠坞、同样做机械抓放, 但加热和测温始终走自己的
#     固定通道, 不经过公共通道. 链路分不出它在坞里还是在头上, 所以只做机械动作.
#
# 保留自社区版的可选功能 (不配置对应引脚 / 开关时不生效):
#   换头升流 (ToolchangeMotorCurrent)、坞内擦嘴与回抽接管 (DockWipe)、
#   对象排除兼容 (ToolchangeObjectExclusion)、共用挤出电机低温保护 (SharedHotendGuard)、
#   停靠坞入口光电到位检测 (DockEntryFlow, 配置 dock_arrive_pin 后生效)、
#   工具在位 / 断料检测 (ToolPresenceCheck, 配置 tool_presence_sensor 后生效)、
#   接触式 XYZ 对刀 (NozzleCalibration, 配置 calibration_pin 后生效).
#
# 停靠坞坐标测量 (DockMeasure, 集成自独立的 dock_measure.py): 测得的坞坐标写入变量
# 文件并立即生效, 优先于配置文件里的 t<n>_dock_x/y.
#
# 与 spi_stc_io 的断链配合: 换接期间向 spi_stc_io 声明"换接窗口" (该通道暂时
# 读不到属正常, 沿用 40s 宽限); 打印中当前热端意外断链时, 暂停打印 -> 清零加热目标 ->
# 自动入坞切换一次; 不在打印时的断链由 spi_stc_io 直接清零加热目标, 本插件不做入坞切换.
# =============================================================================

import configparser
import inspect
import json
import logging
import math
import os
import re
import shlex
import statistics
import tempfile
from contextlib import contextmanager
from datetime import date, timedelta
from time import monotonic

STC_TOOLCHANGER_VERSION = "1.4.0"

CONTACT = 'contact'
WIRED = 'wired'
# local: 普通拉线热端, 加热棒/热敏直接接主 MCU, 不经过扩展板.
# 与 wired 一样只做机械抓放、不做链路检测; 额外之处是连扩展板功率登记
# (set_active_channel) 也完全跳过, t<n>_channel 可不配.
LOCAL = 'local'

# 换热端计时统计 (移植自 multitool_stats): 按发生顺序的阶段.
# stc 流程里等温 (heat_wait) 发生在抓取 (pickup) 之前, 但键名沿用旧版,
# 阶段耗时按名字归档, 与发生顺序无关.
TOOLCHANGE_STAGES = ('release', 'pickup', 'heat_wait')
STATS_DAILY_HISTORY_DAYS = 7
# print_stats.state 视为"打印中" / "打印结束(中止)"的状态值
STATS_PRINTING_STATES = ('printing',)
STATS_ENDED_STATES = ('complete', 'cancelled', 'error', 'standby')
# print_stats.state 轮询间隔 (秒)
STATS_PRINT_STATE_POLL_S = 1.0
# 等温阈值: 目标温度低于此值视为未加热/冷却中
STATS_HEAT_WAIT_MIN_TARGET = 50.


class StcToolchanger:
    """换头插件的主类."""

    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.reactor = self.printer.get_reactor()

        # ===================== 运动参数 (同社区版) =====================
        self.z_hop = config.getfloat('z_hop', 0., minval=0.)
        self.z_hop_on_manual = config.getboolean('z_hop_on_manual', False)
        self.feed_z = config.getfloat('feed_z', 600., above=0.)
        self.feed_fast = config.getfloat('feed_fast', 24000., above=0.)
        self.feed_slow = config.getfloat('feed_slow', 5000., above=0.)
        self.accel_toolchange = config.getfloat('accel_toolchange', 15000., above=0.)
        self.pickup_retract_len = config.getfloat('pickup_retract_len', 0., minval=0.)
        self.swap_retract_spd = config.getfloat('swap_retract_spd', 2000., above=0.)

        # Dock 几何
        self.dock_shift_x = config.getfloat('dock_shift_x', -3.)
        self.dock_dodge_y = config.getfloat('dock_dodge_y', 14.)
        self.dock_safe_y = config.getfloat('dock_safe_y', 30.)
        self.tool_count = config.getint('tool_count', 4, minval=1, maxval=8)

        # ===================== 停靠坞入口 Y 光电到位检测 =====================
        # buttons 后台跟踪引脚; 读 self.dock_arrive_state 瞬时. 不配置 dock_arrive_pin
        # 时整个到位检测不生效, 换头流程与未集成时相同.
        self.enable_dock_check = config.getint('enable_dock_check', 1, minval=0, maxval=1)
        self.verify_settle_ms = config.getint('verify_settle_ms', 0, minval=0)
        self.verify_sample_interval_ms = config.getint('verify_sample_interval_ms', 10, minval=0)
        self.verify_timeout_ms = config.getint('verify_timeout_ms', 200, minval=0)

        # 光电引脚: ^PA0 / ^!PA0. 由 buttons 维护 self.dock_arrive_state
        self.dock_arrive_state = False
        self.dock_arrive_configured = False
        dock_pin = config.get('dock_arrive_pin', None)
        if dock_pin is not None:
            buttons = self.printer.load_object(config, 'buttons')
            try:
                buttons.register_debounce_button(
                    dock_pin, self._dock_arrive_handler, config)
            except AttributeError:
                buttons.register_buttons([dock_pin], self._dock_arrive_handler)
            self.dock_arrive_configured = True

        # ===================== 各 dock 坐标 =====================
        # 配置文件里的 t<n>_dock_x/y 是初始值; 测量保存过的热端 (变量文件 dock_positions)
        # 在开机时改用测得的坞坐标, 见 DockMeasure.
        self.docks = {}
        for i in range(self.tool_count):
            self.docks[i] = {
                'x': config.getfloat('t%d_dock_x' % i),
                'y': config.getfloat('t%d_dock_y' % i),
            }
        self.dock_measure = DockMeasure(self, config)

        # ===================== spi_stc_io 集成 =====================
        # stc_io: 对应 [spi_stc_io <名>]; 留空 = 不接扩展板 (全部热端只做机械动作).
        self.stc_name = config.get('stc_io', '').strip()
        self.stc = None              # SPIStcIO 实例, connect 后取得
        self.stc_query = None        # SPIStcIOQuery 实例 (STC_IO_WAIT_LINK)
        self.common_ch = None        # 公共 (工具头触点) 通道号
        # 每个热端的类型: contact / wired / local.
        # 缺省全部 wired (拉线, 只做机械动作, 不依赖链路).
        raw_modes = config.get('tool_modes', '').strip()
        if raw_modes:
            modes = [item.strip().lower() for item in raw_modes.split(',')
                     if item.strip()]
        else:
            modes = [WIRED] * self.tool_count
        if len(modes) != self.tool_count or any(
                m not in (CONTACT, WIRED, LOCAL) for m in modes):
            raise config.error(
                "tool_modes 须为逗号分隔的 contact/wired/local 列表, 个数等于 "
                "tool_count (%d), 例如 contact,wired,local" % self.tool_count)
        self.modes = {i: modes[i] for i in range(self.tool_count)}
        # 每个热端的停靠通道, 缺省 P<工具号+1>.
        # local 热端 (加热/测温全走主 MCU) 不需要扩展板通道: t<n>_channel 留空=None,
        # 不参与通道唯一性检查, 也不会向扩展板下发任何该通道的指令.
        self.channels = {}
        for i in range(self.tool_count):
            raw_ch = config.get('t%d_channel' % i, '').strip()
            if not raw_ch:
                if self.modes[i] == LOCAL:
                    self.channels[i] = None
                    continue
                raw_ch = 'P%d' % (i + 1)   # contact/wired 缺省 P<工具号+1>
            self.channels[i] = self._parse_channel(
                raw_ch, 't%d_channel' % i, config.error)
        used = [c for c in self.channels.values() if c is not None]
        if len(set(used)) != len(used):
            raise config.error("各热端的停靠通道 (t<n>_channel) 不能重复")

        # 链路确认参数
        self.link_retry = config.getint('link_retry', 3, minval=0, maxval=100)
        self.link_retry_wait = config.getfloat('link_retry_wait', 0.5,
                                               minval=0., maxval=60.)
        self.dock_free_timeout = config.getfloat('dock_free_timeout', 3.0,
                                                 above=0., maxval=60.)
        # 抓新头/重抓前确认工具头公共线为空的探活次数: 连续 2 次报断链才确认,
        # 期间读到链接或结果反复即判"不确定"并停下, 不盲目放行抓其他热端.
        self.head_probe_retry = config.getint('head_probe_retry', 3,
                                              minval=2, maxval=20)
        # 切换动作后等待链路接通的时间: 第一次切换等得短 (接不通就尽快进入下一次
        # 切换), 从第二次切换开始等得长一些.
        self.first_confirm_timeout = config.getfloat('first_confirm_timeout', 3.0,
                                                     above=0., maxval=60.)
        self.retry_confirm_timeout = config.getfloat('retry_confirm_timeout', 5.0,
                                                     above=0., maxval=60.)
        self.verify_delay = config.getfloat('verify_delay', 0.5, above=0., maxval=60.)
        self.boot_detect_delay = config.getfloat('boot_detect_delay', 3.0, minval=0.,
                                                 maxval=600.)
        self.boot_timeout = config.getfloat('boot_timeout', 1.0, above=0., maxval=60.)
        # 打印中当前热端断链的自动恢复: 断链持续 link_recover_delay 秒 -> 暂停打印
        # -> 清零加热目标 -> 自动入坞切换一次. 0 = 关闭 (此时断链由 spi_stc_io /
        # verify_heater 处理). 不在打印时本插件不做入坞切换, 只由 spi_stc_io 清目标.
        self.link_recover_delay = config.getfloat('link_recover_delay', 3.0,
                                                  minval=0., maxval=60.)
        self.link_recover_resume = config.getboolean('link_recover_resume', True)
        # 换接期间是否清零该热端的加热目标 (默认清零). 清零是为了防止触点换接瞬间
        # 热敏读数失真被 Klipper 的加热检查判为"加热不达标"而关机; 设为 False 时
        # 换接期间保持目标温度继续加热, 但接触不良需要重新抓放时有关机风险.
        # 链路重试用尽、坞位被占等失败路径仍会清零目标.
        self.clear_target_on_switch = config.getboolean('clear_target_on_switch',
                                                        True)
        # 严格坞位检查 (可选): 放回前除了确认目标坞位为空, 还要求其余触点热端都在
        # 各自的停靠坞里. 坞位占用检查只能发现"会应答的小板", 小板失联的热端即使被
        # 放错了坞位也会被当成空坞; 开启后只要有热端下落不明就拒绝放回. 没有装齐
        # 热端 (某些坞位常年空着) 的机器不要开启.
        self.strict_dock_occupancy = config.getboolean('strict_dock_occupancy',
                                                        False)
        # 没有装在打印机上的热端 (逗号分隔的头号): 开机检测和严格坞位检查都不再追究
        # 它们的下落, 也不能抓取. 留空 = 全部装齐.
        self.absent_tools = self._parse_tool_list(
            config.get('absent_tools', '').strip(), 'absent_tools', config.error)

        # ===================== 运行时状态 =====================
        self.current_tool = -1
        self.total_changes = 0
        self.is_changing = False
        # 换头中起止工具 (供前端兼容层显示 "Tx -> Ty"); 空闲时为 -1
        self.change_from_tool = -1
        self.change_to_tool = -1
        # 最近一次应用的喷头偏移 (供前端兼容层 multitool_offsets 显示)
        self.applied_offset = {'x': 0., 'y': 0., 'z': 0., 'tool': -1}
        self.save_variables = None
        # 换接窗口的加热目标保存: {'tool': 工具号 (-1 无), 'target': 换接前的目标}
        self.heater_window = {'tool': -1, 'target': 0.}
        self.boot_result = None
        # 打印中断链监视: 断链起始时刻 / 本轮断链是否已做过入坞切换
        self._link_lost_since = None
        self._link_recover_done = False
        self.link_recover_result = None
        # 工具头「可能有热端」标记 (None = 无): 热端离开了停靠坞、工具头线却读不到它时
        # 置位, 置位期间拒绝抓取任何热端 (见 _execute_tool_change), 只能由
        # SET_CURRENT_TOOL (人工确认实际位置) 解除.
        self.head_blocked = None
        # 本次抓取过程中热端的已知位置: indock (在坞内) / clamped (已夹紧, 链路未确认)
        # / onhead (已离开坞位, 工具头线无应答); 抓取失败时据此决定是否封锁工具头.
        self._pickup_position = None
        self._startup_warnings = []

        # ===================== G-code 命令 =====================
        self.gcode.register_command(
            'STC_CHANGE_TOOL', self.cmd_CHANGE_TOOL,
            desc='STC_CHANGE_TOOL T=<0..n-1|-1>  切换到指定工具，-1=卸载')
        self.gcode.register_command(
            'SET_CURRENT_TOOL', self.cmd_SET_CURRENT_TOOL,
            desc='SET_CURRENT_TOOL T=<n|-1>  强制修改当前工具记录（无物理动作）')
        self.gcode.register_command(
            'GET_TOOL_STATUS', self.cmd_GET_TOOL_STATUS,
            desc='查询当前工具状态、各热端类型/通道/链路')
        # 停靠坞入口光电到位检测 (配置 dock_arrive_pin 后生效)
        self.gcode.register_command(
            'GET_DOCK_ARRIVE_STATUS', self.cmd_GET_DOCK_ARRIVE_STATUS,
            desc='查询坞内侧光电是否触发')
        self.gcode.register_command(
            'ENABLE_DOCK_CHECK', self.cmd_ENABLE_DOCK_CHECK,
            desc='临时开启释放旧头前的停靠坞入口光电检查')
        self.gcode.register_command(
            'DISABLE_DOCK_CHECK', self.cmd_DISABLE_DOCK_CHECK,
            desc='临时关闭停靠坞入口光电检查')
        self.gcode.register_command(
            'DOCK_Y_CLEAR', self.cmd_DOCK_Y_CLEAR,
            desc='坞区过渡走位：T=工具号，X/Y=可选目标，FEED=mm/min')
        self.gcode.register_command(
            'GET_TOOL_CHANGE_COUNT', self.cmd_GET_TOOL_CHANGE_COUNT,
            desc='查询累计换头次数')
        self.gcode.register_command(
            'RESET_TOOL_CHANGE_COUNT', self.cmd_RESET_TOOL_CHANGE_COUNT,
            desc='重置累计换头次数')
        self.gcode.register_command(
            'GET_TOOL_CHANGE_STATS', self.cmd_GET_TOOL_CHANGE_STATS,
            desc='输出换热端计时统计 (本次打印 / 历史累计)')
        self.gcode.register_command(
            'TC_BOOT_DETECT', self.cmd_TC_BOOT_DETECT,
            desc='重新执行开机工具检测（按扩展板链路判断哪个热端在工具头上）')
        # 链路看门狗回调入口: 在 [spi_stc_io <名>] 里配 watchdog_tool_macro: _STC_TOOLCHANGER_SYNC
        self.gcode.register_command(
            '_STC_TOOLCHANGER_SYNC', self.cmd_WATCHDOG_SYNC,
            desc='(内部) spi_stc_io 链路看门狗自动同步后的簿记回调')

        self.object_exclusion = ToolchangeObjectExclusion(self, config)
        self.motor_current = ToolchangeMotorCurrent(self, config)
        self.dock_wipe = DockWipe(self, config)
        self.entry_flow = DockEntryFlow(self, config, dock_pin)
        self.tool_presence = ToolPresenceCheck(self, config)
        self.nozzle_calibration = NozzleCalibration(self, config)
        self.shared_heater = SharedHotendGuard(config, self)
        self.tc_stats = ToolchangeStats(self, config)
        # 前端兼容层: 额外注册 multitool / multitool_stats 两个只读对象,
        # 让按 multitool 对象名订阅的定制 Mainsail 前端直接可用 (只装本插件).
        self.frontend = MultitoolCompat(self, config)
        self.gcode.register_command('_TC_START_VERIFY', self._start_verify)
        self.gcode.register_command('_TC_START_PARK', self._start_park)

        self.printer.register_event_handler('klippy:connect', self._handle_connect)
        self.printer.register_event_handler('klippy:ready', self._handle_ready)

    # ---- 热端类型 / 通道 ----

    @staticmethod
    def _parse_channel(raw, option, error):
        v = raw.strip()
        if v[:1].upper() == 'P':
            v = v[1:]
        try:
            ch = int(v, 0)
        except ValueError:
            raise error("Invalid %s '%s' (expect P1..P10 or 1..10)" % (option, raw))
        if ch < 1 or ch > 10:
            raise error("%s '%s' out of range (P1..P10)" % (option, raw))
        return ch

    def _is_contact(self, tool):
        return self.modes.get(tool) == CONTACT

    @staticmethod
    def _parse_tool_list(raw, option, error):
        tools = []
        for item in raw.split(','):
            item = item.strip()
            if not item:
                continue
            try:
                tools.append(int(item, 0))
            except ValueError:
                raise error("%s 须为逗号分隔的热端编号, 例如 3,4" % option)
        if len(set(tools)) != len(tools) or any(t < 0 for t in tools):
            raise error("%s 的热端编号重复或为负数" % option)
        return set(tools)

    def _is_absent(self, tool):
        return tool in self.absent_tools

    def _is_local(self, tool):
        """该热端是否为普通拉线 (加热/测温直连主 MCU, 不碰扩展板)."""
        return self.modes.get(tool) == LOCAL

    def _channel_label(self, tool):
        """停靠通道的显示串: local 且未配通道时为 '-'."""
        ch = self.channels.get(tool)
        return '-' if ch is None else 'P%d' % ch

    def _mode_label(self, tool):
        """热端类型的中文显示."""
        return {CONTACT: '触点', WIRED: '拉线', LOCAL: '本地'}.get(
            self.modes.get(tool), self.modes.get(tool))

    def _uses_link(self, tool):
        """该热端是否用扩展板链路判断位置 (触点热端且接了扩展板)."""
        return self.stc is not None and self._is_contact(tool)

    def _heater(self, tool):
        name = 'extruder' if tool == 0 else 'extruder%d' % tool
        return self.printer.lookup_object(name).get_heater()

    # ---- 生命周期 ----

    def _handle_connect(self):
        try:
            self.save_variables = self.printer.lookup_object('save_variables')
        except Exception:
            logging.warning("stc_toolchanger: save_variables not found")
        if self.stc_name:
            self.stc = self.printer.lookup_object(
                'spi_stc_io ' + self.stc_name, None)
            self.stc_query = self.printer.lookup_object('spi_stc_io_query', None)
            if self.stc is None or self.stc_query is None:
                raise self.printer.config_error(
                    "stc_toolchanger: 未找到 [spi_stc_io %s], 请先安装 spi_stc_io "
                    "插件并配置该节" % self.stc_name)
            self.common_ch = self.stc.get_common_channel()
            contact = [t for t in range(self.tool_count) if self._is_contact(t)]
            if contact and self.common_ch is None:
                raise self.printer.config_error(
                    "stc_toolchanger: tool_modes 里有触点热端 (contact), 但 "
                    "[spi_stc_io %s] 没有配置 common_channel" % self.stc_name)
            if self.common_ch is not None and self.common_ch in self.channels.values():
                raise self.printer.config_error(
                    "stc_toolchanger: 停靠通道 (t<n>_channel) 不能与公共通道 P%d "
                    "相同" % self.common_ch)
            # 链路看门狗的"空停靠位"判定只看触点热端: 拉线热端在坞和在上头时
            # 通道都是链接状态, 不能参与判定.
            if self.stc.get_watchdog_interval() and contact:
                self.stc.set_watchdog_dock_channels(
                    [self.channels[t] for t in contact])
        else:
            if any(self._is_contact(t) for t in range(self.tool_count)):
                logging.warning(
                    "stc_toolchanger: 未配置 stc_io, 触点热端不做链路确认")
        # 变量文件里测得的坞坐标优先于配置文件里的 t<n>_dock_x/y (只覆盖测量过的热端)
        self.dock_measure.restore()
        for tool, dock in self.docks.items():
            self._validate_dock_path(tool, dock)
        self.motor_current.handle_connect()
        self.entry_flow.handle_connect()
        # 打印中断链的自动恢复必须赶在温度显示变为 -200 (加热检查停机) 之前清零目标:
        # link_recover_delay 留给恢复动作的时间不够时告警.
        if self.stc is not None and self.link_recover_delay > 0.:
            abnormal = self.stc.get_status().get('adc_abnormal_delay')
            if (math.isfinite(abnormal)
                    and self.link_recover_delay > abnormal - 1.5):
                self._startup_warnings.append(
                    "link_recover_delay=%.1fs 距离 adc_abnormal_delay=%.1fs 太近: "
                    "打印中当前热端断链时, 可能在加热目标被清零之前温度显示就变为 "
                    "-200 并触发加热检查停机, 建议把 link_recover_delay 调小"
                    % (self.link_recover_delay, abnormal))

    def _handle_ready(self):
        self.object_exclusion.install()
        self.motor_current.handle_ready()
        self.dock_wipe.install()
        self.tool_presence.ready()
        self.tc_stats.ready()
        for warning in self._startup_warnings:
            self.gcode.respond_info("!! [换头] 配置告警: %s" % warning)
        if self.save_variables is not None:
            svv = self.save_variables.allVariables
            if 'current_tool' in svv:
                try:
                    self.current_tool = int(svv['current_tool'])
                except Exception:
                    self.current_tool = -1
            if 'total_tool_changes' in svv:
                try:
                    self.total_changes = int(svv['total_tool_changes'])
                except Exception:
                    pass
        stc = "spi_stc_io:%s" % self.stc_name if self.stc is not None \
            else "未接扩展板"
        self.gcode.respond_info(
            "[换头] %s | 热端: %s | 入口到位检测:%s | 工具传感器:%s"
            % (stc, " ".join(
                "T%d=%s/%s" % (t, self.modes[t], self._channel_label(t))
                for t in range(self.tool_count)),
               "开" if self.dock_arrive_configured and self.enable_dock_check
               else "关",
               self.tool_presence.name or "未配置"))
        if any(self._uses_link(t) for t in range(self.tool_count)):
            # 开机工具检测延后执行, 避开其他插件的启动动作.
            self.reactor.register_timer(
                self._boot_detect_event,
                self.reactor.monotonic() + self.boot_detect_delay)
            # 打印中当前热端断链的监视
            if self.link_recover_delay > 0.:
                self.reactor.register_timer(
                    self._link_watch_event, self.reactor.monotonic() + 0.5)
        else:
            self._register_active(self.current_tool)

    # ---- 扩展板接口封装 ----

    def _wait_link(self, ch, expect, timeout):
        """等待通道 ch 的链路到达期望状态 ('LINKED' / 'LOST'), 返回是否达到.
        超时不抛错 (ERROR=0), 由调用方决定如何处理."""
        params = {'CHANNEL': 'P%d' % ch, 'EXPECT': expect,
                  'TIMEOUT': '%.3f' % timeout, 'ERROR': '0',
                  'EXPANDER': self.stc_name}
        gcmd = self.gcode.create_gcode_command(
            'STC_IO_WAIT_LINK', 'STC_IO_WAIT_LINK', params)
        self.stc_query.cmd_STC_IO_WAIT_LINK(gcmd)
        return self.stc.get_link_lost(ch) == (expect == 'LOST')

    def _ensure_resumed(self, ch):
        """通道若处于挂起 (上次换头中途失败残留), 先恢复轮询再判定链路."""
        if self.stc.get_suspend_mask() & (1 << ch):
            self.stc.set_channel_suspended(ch, False)

    def _set_switch_window(self, tool, active):
        """换接窗口开始时静默两条线 (公共通道 + 该热端的停靠通道): 双触点短暂
        同时接触期间防止两线互打 / 幽灵应答; 停靠通道挂起也免去空坞轮询的超时
        噪声. 结束时由调用方按动作各自恢复 (放回: 恢复停靠通道; 抓取: 映射后
        恢复公共通道)."""
        ch = self.channels[tool]
        if active:
            if self.common_ch is not None:
                self.stc.set_channel_suspended(self.common_ch, True)
            self.stc.set_channel_suspended(ch, True)
        else:
            self.stc.set_channel_suspended(ch, False)

    def _resume_common(self):
        if self.common_ch is not None:
            self.stc.set_channel_suspended(self.common_ch, False)

    def _register_active(self, tool):
        """把当前活动工具登记到扩展器 (触点热端: 映射到公共通道; 拉线热端: 只登记,
        供坞内热端功率分配豁免; local 热端: 不碰扩展板, 清除活动登记; -1: 清除)."""
        if self.stc is None:
            return
        if tool is None or tool < 0 or self._is_local(tool):
            # local 热端加热不走扩展板, 无通道可登记; 清除上一把刀的活动登记,
            # 让坞内其余热端恢复正常功率预算.
            self.stc.set_active_channel(None)
        elif self._is_contact(tool):
            self.stc.set_active_channel(self.channels[tool])
        else:
            self.stc.set_active_channel(self.channels[tool], mapped=False)

    # ---- 换接窗口的加热目标 ----

    def _heater_window_begin(self, tool):
        """换接动作前登记该热端的加热目标 (clear_target_on_switch 为 True 时同时
        清零). 脱开/咬合触点的瞬间热敏读数会跳变, 目标不为 0 时 Klipper 的加热
        检查会据此关机; 清零后等链路确认完成再恢复 (_heater_window_end)."""
        if self.heater_window['tool'] == tool:
            return     # 重试链重入: 保存的始终是换接前的原值
        heater = self._heater(tool)
        target = heater.target_temp
        self.heater_window = {'tool': tool, 'target': target}
        self.stc.set_expected_outage(self.channels[tool], True)
        if self.clear_target_on_switch and target > 0.:
            heater.set_temp(0.)

    def _heater_window_end(self, tool, ok):
        """换接确认收尾: ok=True 时恢复换接前的加热目标 (清零模式下); ok=False
        (重试用尽) 清零目标 -- 断链期间传感器读数不可信, 不能让加热检查据此关机.
        失败时的清零不受 clear_target_on_switch 影响."""
        if self._uses_link(tool):
            self.stc.set_expected_outage(self.channels[tool], False)
        if self.heater_window['tool'] != tool:
            return
        target = self.heater_window['target']
        self.heater_window = {'tool': -1, 'target': 0.}
        heater = self._heater(tool)
        if not ok:
            heater.set_temp(0.)
        elif self.clear_target_on_switch and target > 0.:
            heater.set_temp(target)

    # ---- 打印中当前热端断链的自动恢复 ----

    def _link_watch_event(self, eventtime):
        """定时检查当前热端的链路 (触点热端). 断链持续 link_recover_delay 秒:
        打印中 -> 暂停打印、清零加热目标、自动入坞切换一次; 不在打印时 -> 本插件
        不做动作, 由 spi_stc_io 直接清零加热目标."""
        try:
            self._link_watch_check(eventtime)
        except Exception as error:
            logging.exception("stc_toolchanger: link watch failed")
            self.gcode.respond_info("[换头] 断链监视异常: %s" % error)
        return eventtime + 0.5

    def _link_watch_check(self, eventtime):
        tool = self.current_tool
        if self.is_changing or tool < 0 or not self._uses_link(tool):
            self._link_lost_since = None
            self._link_recover_done = False
            return
        if not self.stc.get_link_lost(self.channels[tool]):
            self._link_lost_since = None      # 链路正常 (或已恢复): 重新计时
            self._link_recover_done = False
            return
        if self._link_lost_since is None:
            self._link_lost_since = eventtime
        if eventtime - self._link_lost_since < self.link_recover_delay:
            return
        if self._link_recover_done or self.link_recover_delay <= 0.:
            return
        self._link_recover_done = True        # 同一次断链只切换一次
        if not self._is_printing_state('printing'):
            return
        with self.gcode.get_mutex():
            # 取得锁后再确认一次: 等待期间打印可能已被暂停或结束
            if self.is_changing or self.current_tool != tool \
                    or not self._is_printing_state('printing'):
                return
            self._link_recover(tool, eventtime - self._link_lost_since)

    def _is_printing_state(self, state):
        try:
            return self.printer.lookup_object('print_stats').state == state
        except Exception:
            return False

    def _link_recover(self, tool, lost_seconds):
        """打印中当前热端断链的恢复动作: 暂停打印 -> 清零加热目标 -> 自动入坞切换
        一次 (放回停靠坞再重新抓取, 含各自的链路确认与重试). 成功后恢复加热目标,
        到温后恢复打印 (link_recover_resume); 失败则保持暂停、加热目标保持 0."""
        heater = self._heater(tool)
        target = heater.target_temp
        self.gcode.respond_info(
            "!! [换头] T%d 链路断开 %.1fs, 暂停打印并重新入坞切换一次" %
            (tool, lost_seconds))
        self.is_changing = True
        self.link_recover_result = None
        try:
            self.gcode.run_script_from_command(
                "SAVE_GCODE_STATE NAME=link_recover")
            self.gcode.run_script_from_command("PAUSE")
            self._wait_moves()
            heater.set_temp(0.)
            # 换接窗口里保存的"换接前目标"用断链前的原目标: 两次确认成功后恢复它
            self.heater_window = {'tool': tool, 'target': target}
            if self.z_hop > 0:
                self.gcode.run_script_from_command("G91")
                self.gcode.run_script_from_command(
                    "G0 Z%.3f F%.0f" % (self.z_hop, self.feed_z))
                self.gcode.run_script_from_command("G90")
            self.gcode.run_script_from_command(
                "SET_GCODE_OFFSET X=0 Y=0 Z=0")
            released = self._release_tool(tool)
            if not released:
                raise self.gcode.error(
                    "T%d 释放旧头时停靠坞入口光电未确认到位, 重新入坞切换中止"
                    % tool)
            # 已正向确认入坞 (见 _assert_head_empty 说明), 跳过探活以免拖慢恢复.
            self._assert_head_empty(verified=True)
            self._pickup_tool(tool)
            # 抓取检测: 确认耗材已随热端到位并恢复断料检测 (未启用时不做任何事)
            self.tool_presence.finish(tool)
        except Exception as error:
            # 失败: 打印保持暂停; 无论之前保存在途状态如何, 加热目标一律清 0
            self.heater_window = {'tool': -1, 'target': 0.}
            self.stc.set_expected_outage(self.channels[tool], False)
            heater.set_temp(0.)
            self.link_recover_result = {'tool': tool, 'ok': False,
                                        'error': str(error)}
            self.gcode.respond_info(
                "!! [换头] T%d 重新入坞切换失败: %s. 打印保持暂停, 加热目标已清零, "
                "请检查后再恢复" % (tool, error))
            return
        finally:
            self.gcode.run_script_from_command(
                "RESTORE_GCODE_STATE NAME=link_recover MOVE=0")
            self.is_changing = False
        self.current_tool = tool
        self._apply_tool_offset(tool)
        # 断链恢复时目标总是先清零 (与 clear_target_on_switch 无关): 关闭了换接清零的
        # 配置下确认成功不会自动恢复, 这里补回断链前的原目标
        if target > 0. and heater.target_temp <= 0.:
            heater.set_temp(target)
        self.link_recover_result = {'tool': tool, 'ok': True}
        self.gcode.respond_info("[换头] T%d 重新入坞切换完成, 链路已恢复" % tool)
        if not self.link_recover_resume:
            self.gcode.respond_info("[换头] 打印保持暂停, 请确认后手动恢复")
            return
        if heater.target_temp > 0.:
            self._wait_tool_temp(tool)
        if self._is_printing_state('paused'):
            self.gcode.run_script_from_command("RESUME")

    # ---- 状态 ----

    def get_status(self, eventtime):
        return {
            'version': STC_TOOLCHANGER_VERSION,
            'current_tool': self.current_tool,
            'is_changing': self.is_changing,
            'total_changes': self.total_changes,
            'tool_count': self.tool_count,
            'tool_modes': {t: self.modes[t] for t in range(self.tool_count)},
            'channels': {'T%d' % t: self._channel_label(t)
                         for t in range(self.tool_count)},
            'stc_io': self.stc_name or None,
            'link_lost': ['T%d' % t for t in range(self.tool_count)
                          if self._uses_link(t)
                          and self.stc.get_link_lost(self.channels[t])],
            'heater_window': dict(self.heater_window),
            'link_recover_delay': self.link_recover_delay,
            'link_recover_result': self.link_recover_result,
            'head_blocked': self.head_blocked,
            'strict_dock_occupancy': self.strict_dock_occupancy,
            'clear_target_on_switch': self.clear_target_on_switch,
            'boot_result': self.boot_result,
            'docks': {k: dict(v) for k, v in self.docks.items()},
            'dock_position_storage': 'save_variables:%s' % self.dock_measure.variable,
            'dock_measurement': self.dock_measure.get_status(eventtime),
            'dock_arrive': {
                'enabled': bool(self.enable_dock_check),
                'configured': self.dock_arrive_configured,
                'triggered': self.dock_arrive_state},
            'dock_entry_flow': self.entry_flow.get_status(),
            'tool_presence': self.tool_presence.get_status(),
            'nozzle_calibration': self.nozzle_calibration.get_status(eventtime),
            'shared_extruder': self.shared_heater.get_status(eventtime),
            'object_exclusion': self.object_exclusion.get_status(eventtime),
            'toolchange_current': self.motor_current.get_status(eventtime),
            'dock_wipe': self.dock_wipe.status(),
            'stats': self.tc_stats.get_status(eventtime),
        }

    def _is_printing(self):
        try:
            ps = self.printer.lookup_object('print_stats')
            return ps.get_status(self.reactor.monotonic())['state'] in (
                'printing', 'paused')
        except Exception:
            return False

    # =========================================================================
    # G-code 命令
    # =========================================================================

    def _start_verify(self, gcmd):
        tool = gcmd.get_int('T', minval=-1, maxval=self.tool_count-1)
        pause = self.printer.lookup_object('pause_resume', None)
        if self.is_changing or self.current_tool != tool or (pause is not None and pause.is_paused):
            raise gcmd.error('换头未正常完成或已暂停，停止后续打印动作')
        if gcmd.get_int('XYZ', 0, minval=0, maxval=1):
            head = self.printer.lookup_object('toolhead')
            axes = head.get_status(self.reactor.monotonic())['homed_axes']
            if not set('xyz').issubset(axes.lower()):
                raise gcmd.error('开始准备未完成 XYZ 归零')
        return tool

    def _start_park(self, gcmd):
        tool = self._start_verify(gcmd)
        if tool < 0:
            raise gcmd.error('没有挂载热端，不能执行带回抽的回坞')
        recover = gcmd.get_float('RECOVER', minval=0.)
        speed = gcmd.get_float('SPEED', above=0.)
        e_speed = gcmd.get_float('E_SPEED', above=0.)
        dock = self.docks[tool]
        sy = self.dock_safe_y
        y = dock['y'] + sy + (5. if sy > 0. else -5.)
        if not math.isfinite(recover) or not math.isfinite(e_speed):
            raise gcmd.error('回坞回抽参数无效')
        head = self.printer.lookup_object('toolhead').get_status(self.reactor.monotonic())
        if not set('xyz').issubset(head['homed_axes'].lower()):
            raise gcmd.error('回坞前需要 XYZ 已归零')
        send = self.gcode.run_script_from_command
        send('G90\nM83')
        self._move_dock_xy(dock['x'],y,speed*60.)
        if recover > 0.:
            send('G1 E%.6f F%.3f' % (recover,e_speed*60.))

    def _dock_row_envelope(self):
        safe_y = self.dock_safe_y
        if not math.isfinite(safe_y) or safe_y == 0.:
            raise self.gcode.error('坞口方向无效')
        direction = 1. if safe_y > 0. else -1.
        entry_y = [d['y'] + safe_y for d in self.docks.values()]
        xs = [v for d in self.docks.values() for v in (d['x'], d['x'] + self.dock_shift_x)]
        return direction, direction*max(v*direction for v in entry_y), min(xs)-20., max(xs)+20.

    def cmd_CHANGE_TOOL(self, gcmd):
        self._change_tool(gcmd.get_int('T', -1))

    def cmd_SET_CURRENT_TOOL(self, gcmd):
        tool = gcmd.get_int('T', minval=-1, maxval=self.tool_count - 1)
        if self.is_changing:
            raise gcmd.error('换头进行中，不能修改工具记录')
        old = self.current_tool
        # 只提示不拦截: 链路读数与填写的工具号对不上时, 多半是填错了或热端被卡在半路.
        # 先读后改: 登记新工具会挂起它的停靠通道, 之后就读不到了.
        hint = self._record_mismatch(tool)
        self.current_tool = tool
        # 本命令是人工确认热端实际位置的入口: 一经执行即解除"工具头可能有热端"的封锁
        self.head_blocked = None
        self._register_active(tool)
        self._save_current_tool()
        self.frontend.on_tool_changed(tool)
        self.gcode.respond_info("[状态修正] T%d -> T%d（无物理动作）" % (old, tool))
        if hint:
            self.gcode.respond_info("!! [状态修正] %s" % hint)

    def _record_mismatch(self, tool):
        """工具记录与链路直读是否矛盾 (返回提示文字, 一致或无法读取时返回 None)."""
        if self.stc is None:
            return None
        ch = None
        if tool >= 0:
            if self._uses_link(tool):
                ch = self.channels[tool]
                what = "T%d 的停靠通道 P%d 仍在应答, 它可能还在停靠坞里" % (tool, ch)
        elif self.common_ch is not None:
            ch = self.common_ch
            what = "工具头线 P%d 仍有小板应答, 工具头上可能还有热端" % ch
        if ch is None:
            return None
        try:
            linked = not self.stc.probe_link(ch)
        except self.printer.command_error:
            return None        # 通道挂起中读不到: 不下结论
        if linked:
            return what + "; 如与实际不符请重新执行本命令"
        return None

    def cmd_GET_TOOL_STATUS(self, gcmd):
        self.gcode.respond_info(
            "当前工具: T%d | 换头中: %s | 累计: %d 次 | 入口到位检测: %s"
            % (self.current_tool, self.is_changing, self.total_changes,
               "开" if self.dock_arrive_configured and self.enable_dock_check
               else "关"))
        measured = self.dock_measure.measured_tools()
        if self.head_blocked is not None:
            self.gcode.respond_info(
                "!! 工具头封锁中: %s. 确认热端实际位置后执行 SET_CURRENT_TOOL 解除"
                % self.head_blocked)
        for t in range(self.tool_count):
            dock = self.docks[t]
            if self._uses_link(t):
                state = "断链" if self.stc.get_link_lost(self.channels[t]) else "链接"
            else:
                state = "不检测"
            self.gcode.respond_info(
                "T%d: %s | 停靠通道 %s | 链路 %s | 坞坐标 X=%.3f Y=%.3f | 坐标来源: %s"
                % (t, self._mode_label(t), self._channel_label(t),
                   state, dock['x'], dock['y'],
                   "测坞 (变量文件 %s)" % self.dock_measure.variable if t in measured
                   else "配置文件 t%d_dock_x/y" % t))
        presence = self.tool_presence.get_status()
        if presence['filament_detected'] is None:
            sensor = '未就绪' if presence['sensor'] else '未配置'
        else:
            sensor = '已配置 %s' % presence['sensor']
        self.gcode.respond_info(
            '入口光电: %s | 工具传感器: %s | 接触式对刀: %s'
            % ("已配置 dock_arrive_pin, 当前%s" % (
                   "触发" if self.dock_arrive_state else "未触发")
               if self.dock_arrive_configured else "未配置",
               sensor,
               "已配置" if self.nozzle_calibration.get_status(
                   self.reactor.monotonic())['configured'] else "未配置"))
        if self.stc is not None:
            watchdog = self.stc.get_status().get('watchdog')
            if watchdog is not None:
                self.gcode.respond_info(
                    '链路看门狗: %s | 末轮结果: %s (详见 STC_IO_WATCHDOG)'
                    % ('未启用' if not watchdog['enabled']
                       else '周期 %.0fs' % watchdog['interval'],
                       watchdog['last_result']))
        state = self.object_exclusion.get_status(self.reactor.monotonic())
        self.gcode.respond_info(
            '对象排除: %s | 已排除 %d 个 | 全部模型排除后自动取消: %s'
            % ('已启用' if state['available'] else '未配置 [exclude_object]',
               state['excluded_count'], '开' if state['cancel_all'] else '关'))
        self.motor_current.report(gcmd)

    def cmd_GET_DOCK_ARRIVE_STATUS(self, gcmd):
        if not self.dock_arrive_configured:
            self.gcode.respond_info("[入口光电] 未配置 dock_arrive_pin")
        else:
            self.gcode.respond_info(
                "[入口光电] %s（buttons 实时状态）"
                % ("触发(已到停靠坞入口)" if self.dock_arrive_state else "未触发"))

    def cmd_ENABLE_DOCK_CHECK(self, gcmd):
        self.enable_dock_check = 1
        self.gcode.respond_info("[到位检测] 已开启")

    def cmd_DISABLE_DOCK_CHECK(self, gcmd):
        self.enable_dock_check = 0
        self.gcode.respond_info("[到位检测] 已关闭")

    def cmd_TC_BOOT_DETECT(self, gcmd):
        if self.is_changing:
            raise gcmd.error('换头进行中，不能执行工具检测')
        if not any(self._uses_link(t) for t in range(self.tool_count)):
            raise gcmd.error('没有接入扩展板的触点热端，无法按链路检测')
        self._boot_detect()

    def cmd_WATCHDOG_SYNC(self, gcmd):
        """spi_stc_io 链路看门狗自动同步通道映射后的回调:
        <本命令> CHANNEL=P<n> ACTION=SET|CLEAR. 只做簿记 (current_tool 与持久化),
        不做运动 / 加热."""
        ch_str = gcmd.get('CHANNEL', '').strip().upper()
        action = gcmd.get('ACTION', '').strip().upper()
        if action == 'SET' and ch_str[:1] == 'P':
            try:
                tool = [t for t in range(self.tool_count)
                        if self._is_contact(t)
                        and self.channels[t] == int(ch_str[1:])][0]
            except (ValueError, IndexError):
                raise gcmd.error(
                    "_STC_TOOLCHANGER_SYNC: 通道 %s 不对应任何触点热端" % ch_str)
            self.current_tool = tool
            # 看门狗是在"其余坞位都有热端应答"的前提下认出它的: 工具头上是哪一个
            # 已经确定, 之前记下的"可能有热端"随之解除.
            self.head_blocked = None
            self._save_current_tool()
            self.gcode.respond_info(
                "[换头] 看门狗自动同步: T%d 在工具头上，当前工具已更新" % tool)
        elif action == 'CLEAR':
            self.current_tool = -1
            self._save_current_tool()
            self.gcode.respond_info(
                "[换头] 看门狗自动同步: 工具头上的热端已失联，当前工具已清空")
        else:
            raise gcmd.error(
                "_STC_TOOLCHANGER_SYNC: 参数错误 CHANNEL=%s ACTION=%s "
                "(期望 CHANNEL=P<n> ACTION=SET|CLEAR)" % (ch_str, action))

    def _validate_dock_path(self, tool, dock):
        status = self.printer.lookup_object('toolhead').get_status(
            self.reactor.monotonic())
        low, high = status['axis_minimum'], status['axis_maximum']
        xs = (dock['x'], dock['x'] + self.dock_shift_x)
        ys = (dock['y'], dock['y'] + self.dock_dodge_y,
              dock['y'] + self.dock_safe_y)
        if (any(x < low[0] or x > high[0] for x in xs)
                or any(y < low[1] or y > high[1] for y in ys)):
            raise self.gcode.error('T%d 坞坐标或出入坞路径超出 XY 行程，未应用' % tool)

    def cmd_GET_TOOL_CHANGE_COUNT(self, gcmd):
        self.gcode.respond_info("[换头统计] 累计 %d 次" % self.total_changes)

    def cmd_RESET_TOOL_CHANGE_COUNT(self, gcmd):
        self.total_changes = 0
        self._save_total_changes()
        self.gcode.respond_info("[换头统计] 已重置")

    def cmd_GET_TOOL_CHANGE_STATS(self, gcmd):
        self.tc_stats.report()

    # =========================================================================
    # 开机工具检测 (按扩展板链路)
    # =========================================================================

    def _boot_detect_event(self, eventtime):
        try:
            with self.gcode.get_mutex():
                self._boot_detect()
        except Exception as error:
            self.boot_result = {'tool': self.current_tool, 'error': str(error)}
            self.gcode.respond_info("[换头] 开机工具检测失败: %s" % error)
        return self.reactor.NEVER

    def _boot_detect(self):
        """判断哪个热端在工具头上. 停靠通道断链 = 该热端不在坞里; 恰有一个时把
        它映射到公共通道验证工具头线. 拉线热端在坞和在上头时链路相同, 无法判断."""
        contact = [t for t in range(self.tool_count)
                   if self._uses_link(t) and not self._is_absent(t)]
        self.stc.set_active_channel(None)
        candidates = []
        for tool in contact:
            self._ensure_resumed(self.channels[tool])
            if self._wait_link(self.channels[tool], 'LOST', self.boot_timeout):
                candidates.append(tool)
        wired = [t for t in range(self.tool_count) if not self._is_contact(t)]
        if len(candidates) == 1:
            tool = candidates[0]
            self.gcode.respond_info(
                "[换头] 开机检测: T%d 不在停靠坞，正在验证它是否在工具头上..." % tool)
            self.stc.set_active_channel(self.channels[tool])
            if self._wait_link(self.channels[tool], 'LINKED', self.boot_timeout):
                self.current_tool = tool
                self.head_blocked = None
                self.gcode.respond_info("[换头] 开机检测: 确认 T%d 在工具头上" % tool)
            else:
                # 不在自己的坞里、工具头线也无应答: 可能被收起来了, 也可能正夹在
                # 工具头上但小板失联 -- 后者对"工具头为空"的探活同样是不可见的.
                self.current_tool = -1
                self.stc.set_active_channel(None)
                self.head_blocked = "开机检测: T%d 不在停靠坞, 工具头线也无应答" % tool
                self.gcode.respond_info(
                    "!! [换头] 开机检测: T%d 不在工具头上 (热端缺失或未接到位). "
                    "在确认它的实际位置之前不能抓取其他热端: 它不在工具头上时执行 "
                    "SET_CURRENT_TOOL T=-1, 否则执行 SET_CURRENT_TOOL T=%d. "
                    "没有装在打印机上的热端请把头号写进 absent_tools"
                    % (tool, tool))
        elif len(candidates) == 0:
            # 所有触点热端都在各自的坞里应答: 工具头上不可能有触点热端
            self.current_tool = -1
            self.head_blocked = None
            self.gcode.respond_info("[换头] 开机检测: 所有触点热端都在停靠坞")
            if wired:
                saved = self.current_tool_of_record()
                if saved in wired:
                    self.current_tool = saved
                    self.gcode.respond_info(
                        "!! [换头] 开机检测: 无法用链路判断拉线热端是否在工具头上，"
                        "按上次保存的记录当作 T%d 在工具头上 (未经链路验证，"
                        "如与实际不符请执行 SET_CURRENT_TOOL T=<实际工具号>)" % saved)
                else:
                    self.gcode.respond_info(
                        "[换头] 开机检测: 拉线热端按上次记录不在工具头上")
        else:
            self.current_tool = -1
            self.head_blocked = ("开机检测: 多个触点热端不在停靠坞 (%s)"
                                 % ", ".join("T%d" % t for t in candidates))
            self.gcode.respond_info(
                "!! [换头] 开机检测: 多个触点热端不在停靠坞 (%s)，无法确定工具头上"
                "是哪一个，已按空载处理。在确认各热端的实际位置之前不能抓取其他热端, "
                "请人工确认后执行 SET_CURRENT_TOOL T=<实际在工具头上的热端号, 空载为-1>"
                % ", ".join("T%d" % t for t in candidates))
        self.boot_result = {'tool': self.current_tool,
                            'candidates': list(candidates)}
        self._register_active(self.current_tool)
        self._save_current_tool()

    def current_tool_of_record(self):
        """上次保存的当前工具记录 (save_variables 里的 current_tool)."""
        if self.save_variables is None:
            return -1
        try:
            return int(self.save_variables.allVariables.get('current_tool', -1))
        except (TypeError, ValueError):
            return -1

    # =========================================================================
    # 换头主流程
    # =========================================================================

    def _change_tool(self, new_tool):
        wipe = getattr(self, 'dock_wipe', None)
        if wipe is not None:
            wipe.before_change(new_tool)
        # 原生对象排除过滤 G0/G1。机械换头必须正常执行，同时保留原生
        # 坐标/挤出补偿链，不能卸载 transform 或直接清空排除列表。
        with self.object_exclusion.allow_toolchange_moves():
            with self.motor_current.for_toolchange(new_tool):
                self._execute_tool_change(new_tool)

    def _execute_tool_change(self, new_tool):
        if new_tool < -1 or new_tool >= self.tool_count:
            raise self.gcode.error("无效工具号: %d" % new_tool)
        if self._is_absent(new_tool):
            raise self.gcode.error("T%d 未装在打印机上 (absent_tools), 不能抓取" % new_tool)

        old_tool = self.current_tool
        if new_tool == old_tool:
            self.tool_presence.finish(new_tool, changed=False)
            self.gcode.respond_info("[换头] 已是 T%d，跳过" % new_tool)
            return

        if self.is_changing:
            raise self.gcode.error("正在换头中，请等待当前换头完成")

        if new_tool != -1 and self.head_blocked is not None:
            # 工具头为空的探活只能发现"会应答的小板": 此前有热端下落不明时, 工具头上
            # 可能正夹着一个读不到的热端, 带着它去抓别的热端会撞上坞排.
            raise self.gcode.error(
                "工具头上可能还有热端 (%s), 已拒绝抓取 T%d. 请先确认各热端的实际位置, "
                "再执行 SET_CURRENT_TOOL T=<实际在工具头上的热端号, 空载为-1> 解除"
                % (self.head_blocked, new_tool))

        wipe = getattr(self, 'dock_wipe', None)
        wipe_plan = wipe.prepare_pickup(new_tool) if wipe is not None else None
        self.tool_presence.begin()
        self.is_changing = True
        self.change_from_tool = old_tool
        self.change_to_tool = new_tool
        self.tc_stats.tc_begin()
        saved_accel = None
        success = False

        try:
            if new_tool != -1:
                self.gcode.respond_info("[换头] T%d -> T%d" % (old_tool, new_tool))
            else:
                self.gcode.respond_info("[换头] 卸载 T%d" % old_tool)

            self.gcode.run_script_from_command("SAVE_GCODE_STATE NAME=tool_change")
            if wipe is not None:
                wipe.park_for_change(old_tool, new_tool)

            toolhead = self.printer.lookup_object('toolhead')
            saved_accel = toolhead.max_accel
            # 升流在途中确认时，空驶先沿用不高于原打印值的加速度。
            # 推入/松夹前统一确认大电流，再恢复机械换头加速度。
            approach_accel = self.accel_toolchange
            if self.motor_current.boost_job is not None:
                approach_accel = min(saved_accel, self.accel_toolchange,
                                     self.motor_current.approach_accel)
            self.gcode.run_script_from_command(
                "SET_VELOCITY_LIMIT ACCEL=%.0f" % approach_accel)

            if self.z_hop > 0 and (self._is_printing() or self.z_hop_on_manual):
                self.gcode.respond_info(
                    "[换头] 打印中，抬升 Z %.2fmm" % self.z_hop)
                self.gcode.run_script_from_command("G91")
                self.gcode.run_script_from_command(
                    "G0 Z%.3f F%.0f" % (self.z_hop, self.feed_z))
                self.gcode.run_script_from_command("G90")
            else:
                self.gcode.respond_info("[换头] 非打印任务，跳过 Z 抬升")

            self.gcode.run_script_from_command("SET_GCODE_OFFSET X=0 Y=0 Z=0")

            release_ok = True
            if old_tool != -1:
                self.tc_stats.stage_begin('release')
                release_ok = self._release_tool(old_tool)
                self.tc_stats.stage_end('release')
                if not release_ok:
                    # 入口光电未确认到位 (可能丢步): 放回已中止, 热端仍在工具头上.
                    # 打印中保持暂停, 检查后可 RESUME 或手动处理; 非打印时报错中止.
                    message = ("[换头] T%d 释放入口到位失败（Y 未到停靠坞入口，"
                               "可能丢步），热端仍在工具头上" % old_tool)
                    if not self._is_printing():
                        raise self.gcode.error(message)
                    self.gcode.respond_info("!! %s，已暂停。请检查后 RESUME 或手动处理"
                                            % message)
                    self.gcode.run_script_from_command("PAUSE")
                elif wipe is not None and wipe.manages():
                    wipe.finish_release(old_tool)
            else:
                self.gcode.respond_info("[换头] 空载，跳过释放")

            if release_ok and new_tool != -1:
                # 释放动作已经排队，后续抓取按同一队列顺序执行。
                # 换头进行中记录的是已规划状态；真正需要等温时才在下面
                # 同步释放完成。
                self.current_tool = -1
                self._save_current_tool()
                # 上次抓取失败可能留下指向本热端的通道映射, 先清除 (见 _clear_stale_mapping)
                self._clear_stale_mapping(new_tool)
                # 有旧头且释放确认成功 -> 正向 LINKED 已证明工具头为空, 跳过探活;
                # 空载起步 (old_tool == -1) 无此证明, 才探活确认.
                self._assert_head_empty(verified=(old_tool != -1))
                self.tc_stats.stage_begin('heat_wait')
                self._wait_tool_temp(new_tool)
                self.tc_stats.stage_end('heat_wait')
                self.tc_stats.stage_begin('pickup')
                self._pickup_tool(new_tool)
                self.tc_stats.stage_end('pickup')
                # 触点热端在抓取动作里已建立映射; 拉线热端只登记活动工具
                if not self._uses_link(new_tool):
                    self._register_active(new_tool)
                self.current_tool = new_tool
                self._save_current_tool()
                success = True
                if wipe_plan is not None:
                    wipe.clean(wipe_plan)
                elif wipe is not None and wipe.manages():
                    wipe.queue_ordinary_recovery(new_tool)
            elif release_ok and new_tool == -1:
                self.current_tool = -1
                self._register_active(-1)
                self._save_current_tool()
                success = True
                self.gcode.respond_info("[换头] 已空载")
                if wipe is not None and wipe.pending is not None:
                    wipe.pending = None
                    wipe.failed = True
                    self.gcode.respond_info("[坞内擦嘴] 未回补即归还，重新打印前请检查送丝")


        finally:
            self.gcode.run_script_from_command(
                "RESTORE_GCODE_STATE NAME=tool_change MOVE=0")
            if saved_accel is not None:
                self.gcode.run_script_from_command(
                    "SET_VELOCITY_LIMIT ACCEL=%.0f" % saved_accel)
            self.is_changing = False
            self.change_from_tool = -1
            self.change_to_tool = -1
            # 计时提交: 成功 (且确为换上新头) 才计入 print/total 并落盘;
            # 空载/失败丢弃本次计时, 避免污染平均耗时.
            if success and new_tool != -1:
                self.tc_stats.tc_commit(old_tool, new_tool)
            else:
                self.tc_stats.tc_abort()

            if success and new_tool != -1:
                self._apply_tool_offset(new_tool)
            elif self.current_tool == -1:
                # 包括"旧头已卸、但新头等温失败"的情况，保持真实空载偏移。
                self.gcode.run_script_from_command(
                    "SET_GCODE_OFFSET X=0 Y=0 Z=0 MOVE=0")
                self.applied_offset = {'x': 0., 'y': 0., 'z': 0., 'tool': -1}

        # 抓取检测未通过时 (打印中已 PAUSE) 不计入换头次数
        if success and self.tool_presence.finish(new_tool) and new_tool >= 0:
            self.total_changes += 1
            self._save_total_changes()
            self.gcode.respond_info("[换头] 完成。累计 %d 次" % self.total_changes)

        # 前端 / Spoolman / Orca 刷新当前工具 (无论成功换上新头还是空载)
        self.frontend.on_tool_changed(self.current_tool)

    def _assert_head_empty(self, verified=False):
        """抓取任何热端之前, 确认工具头触点线上没有热端 (防撞机).

        verified=True 表示本次换头已有确定的"旧头已离头"证明, 直接放行, 不做
        探活 (避免给每次正常换头增加固定等待):
        - 触点热端: _release_tool 内的 _release_confirm 等到停靠通道正向 LINKED
          才成功返回. 小板失联只会让镜像报断链 -> 等不到 LINKED -> 重试并报错,
          不可能误判成功. 因此确认成功 = 旧头确已入坞 = 工具头必空, 比探活可靠;
        - 拉线/本地热端 (wired/local): _release_motion 机械动作成功返回才走到这里,
          中途异常已抛错中止, 不会带着旧头进入抓新头.
        只有空载起步 (old_tool == -1, 无任何释放动作) 时 verified=False, 才用
        探活确认公共线为空. 单次 probe_link 内部已连续读 LINK_CONFIRM_READS 次
        一致才返回, 判据可靠; 探活不进入正常换头的关键路径."""
        if self.stc is None or self.common_ch is None or verified:
            return
        self._ensure_resumed(self.common_ch)
        # 与 _head_reswitch 同法: 先让固件开始轮询公共线并等探活稳定, 再连续确认.
        # 冷启动后公共线可能从未被轮询过, 直接读到的链路状态不可靠.
        self.stc.start_link_probe(self.common_ch)
        if self._probe_head_empty("[换头] 抓新头前确认工具头为空"):
            return
        raise self.gcode.error(
            "[换头] 工具头触点线 P%d 状态不确定 (链接中或探活反复), 无法确认工具头"
            "为空, 取消抓取以避免带着旧头撞机。请人工确认工具头后执行 SET_CURRENT_TOOL"
            % self.common_ch)

    # =========================================================================
    # 释放工具
    # =========================================================================

    def _release_tool(self, tool):
        """释放热端 (含链路保护). 入口光电未确认到位时返回 False (热端仍在工具头上,
        由调用方决定暂停还是报错); 坞位被占用或链路重试用尽时抛错中止."""
        contact = self._uses_link(tool)
        if contact:
            self._heater_window_begin(tool)
        else:
            # 拉线热端: 放回后不再是活动工具 (触点热端的映射在动作里清除)
            self._register_active(-1)
        try:
            released = self._release_motion(tool, contact, strict=False)
            if released and contact:
                self._release_confirm(tool)
        except Exception:
            # 中途异常 (坞位被占用等): 热端仍在工具头上, 恢复换接前的加热目标.
            # 链路重试用尽的路径已先把加热目标清零并清空保存, 不会被这里恢复.
            self._restore_release_target(tool)
            raise
        if not released:
            # 入口光电未到位, 放回在换接之前中止: 同样恢复换接前的加热目标.
            self._restore_release_target(tool)
            return False
        if contact:
            self._prepare_head_probe()
        return True

    def _restore_release_target(self, tool):
        if self.heater_window['tool'] == tool:
            self._heater_window_end(tool, True)

    def _prepare_head_probe(self):
        """放回确认成功后立即恢复公共通道轮询并开始探活: 接下来还要等温、走位,
        等真正检查"工具头是否为空"时 (_assert_head_empty) 直接读结果, 不必停下
        来等."""
        if self.stc is None or self.common_ch is None:
            return
        self._resume_common()
        self.stc.start_link_probe(self.common_ch)

    def _release_motion(self, tool, contact, check=True, strict=True):
        """释放 6 步 (纯动作, 重试时可直接调用):
        1 安全入口 → 2 推入底座 → 3 横移打开摆臂 → 4 拔出断开磁吸 →
        5 闭合摆臂 → 6 退回安全入口.
        check=True 时在入口处确认停靠坞位为空 (触点热端).
        配置了 dock_arrive_pin 且开启到位检测时, 步骤 1 之后确认入口光电: 未到位则
        不推入. strict=True (重试路径) 抛错中止; strict=False 返回 False."""
        dock = self.docks[tool]
        x, y = dock['x'], dock['y']
        sx = self.dock_shift_x
        dy = self.dock_dodge_y
        sy = self.dock_safe_y
        ch = self.channels[tool]

        self.gcode.respond_info("--- [T%d 释放] 开始" % tool)
        self.gcode.run_script_from_command("G90")
        if contact:
            # 清除映射: 本热端的停靠通道恢复轮询, 固件随即探活, 与下面的移动并行.
            # 上次换接若在窗口内异常退出, 该通道可能仍是挂起状态, 先恢复.
            self.stc.set_active_channel(None)
            self._ensure_resumed(ch)
            self.stc.start_link_probe(ch)

        seated = False
        try:
            self.gcode.respond_info("--- [T%d 释放] 1 安全入口" % tool)
            # 入口光电: 连续模式 (DOCK_CONTINUOUS) 在限距缓冲内确认 (approach 自己走完
            # 最后一段并返回 True/False); 未启用或接口不可用时返回 None, 走完入口后
            # 停车确认 (_verify_dock_arrive).
            flow = self.entry_flow
            verified = self._move_dock_xy(
                x, y + sy, self.feed_fast,
                entry_check=(lambda: flow.approach(tool))
                if flow is not None else None)
            if verified is None:
                verified = self._verify_dock_arrive(tool)
            if not verified:
                self.gcode.respond_info(
                    "--- [T%d 释放] 入口到位失败，中止释放（可能丢步）" % tool)
                if strict:
                    raise self.gcode.error(
                        "T%d 释放旧头时停靠坞入口光电未确认到位 (Y 未到停靠坞入口), "
                        "已中止放回" % tool)
                return False

            if contact and check:
                # 停靠坞占用检查: 探测在走位之前就已开始, 这里直接读结果 (走位不足
                # 探活稳定时间时才补等); 停靠通道须为断链.
                if not self.stc.probe_link(ch):
                    raise self.gcode.error(
                        "T%d 的停靠坞位被占用 (停靠通道 P%d 链接中), 取消放回以避免撞机"
                        % (tool, ch))
                if self.strict_dock_occupancy:
                    self._check_other_tools_docked(tool, gcode_error=self.gcode.error)

            self._mechanical_current_ready()

            if contact:
                self._set_switch_window(tool, True)
            seated = True
        finally:
            if not seated:
                self._abort_release(tool, contact)

        self.gcode.respond_info("--- [T%d 释放] 2 推入底座" % tool)
        self._g0(x, y, self.feed_fast)

        self.gcode.respond_info("--- [T%d 释放] 3 横移打开摆臂" % tool)
        self._g0(x + sx, y, self.feed_slow)

        self.gcode.respond_info("--- [T%d 释放] 4 拔出断开磁吸" % tool)
        self._g0(x + sx, y + dy, self.feed_slow)

        self.gcode.respond_info("--- [T%d 释放] 5 闭合摆臂" % tool)
        self._g0(x, y + dy, self.feed_slow)
        if contact:
            # 恢复停靠线轮询: 固件探活 + 全量重同步, 与下面的退出移动并行
            self._set_switch_window(tool, False)

        self.gcode.respond_info("--- [T%d 释放] 6 退回安全入口" % tool)
        self._g0(x, y + sy, self.feed_fast)
        # 不 wait_moves, 让与后续抓取衔接更顺
        return True

    def _check_other_tools_docked(self, tool, gcode_error):
        """严格坞位检查 (strict_dock_occupancy): 放回 T<tool> 之前, 其余触点热端都必须
        在各自的停靠坞里应答. 它们此刻不可能在工具头上 (工具头上只有正要放回的这个),
        所以不在自己坞里的热端就是下落不明 -- 可能被收起来了, 也可能被放进了别的坞位
        而小板失联. 后一种情况下坞位占用检查会把那个坞位当成空的."""
        missing = []
        for other in range(self.tool_count):
            if other == tool or not self._uses_link(other) \
                    or self._is_absent(other):
                continue
            ch = self.channels[other]
            self._ensure_resumed(ch)
            # 先直读一次, 读到断链再用连续确认复核, 避免单次瞬态误报
            if self.stc.probe_link(ch, wait=False) and self.stc.probe_link(ch):
                missing.append(other)
        if missing:
            raise gcode_error(
                "以下触点热端不在自己的停靠坞里: %s. 无法排除它们被放进了 T%d 的坞位, "
                "已取消放回; 请确认各热端位置 (确实没有装齐热端时请关闭 "
                "strict_dock_occupancy)"
                % (", ".join("T%d" % t for t in missing), tool))

    def _abort_release(self, tool, contact):
        """放回在推入底座之前中止 (入口光电未到位、坞位被占用或走位出错): 热端仍在
        工具头上, 把通道登记恢复到放回之前的状态 -- 触点热端重新映射到公共通道
        (否则工具头上的热端读不到温度, 等宽限期一过就会被加热检查关机), 拉线热端
        重新登记为活动工具."""
        if self.stc is None:
            return
        if contact:
            self.stc.set_active_channel(self.channels[tool])
            if self.common_ch is not None:
                self._ensure_resumed(self.common_ch)
        else:
            self._register_active(tool)

    def _release_confirm(self, tool):
        """放回后的入坞链路确认. 第一次放回后等 first_confirm_timeout, 之后每次
        重新抓放后等 retry_confirm_timeout, 都是在等链路接通; 等不到就自动重新
        抓放再确认, 最多 link_retry 次 (0 = 不限). 重试用尽: 清零加热目标并报错中止."""
        ch = self.channels[tool]
        self._ensure_resumed(ch)
        attempt = 0
        first = True
        while True:
            timeout = self.first_confirm_timeout if first \
                else self.retry_confirm_timeout
            if self._wait_link(ch, 'LINKED', timeout):
                self._heater_window_end(tool, True)
                self.gcode.respond_info("--- [T%d 释放] 已确认入坞" % tool)
                return
            if self.link_retry and attempt >= self.link_retry:
                break
            attempt += 1
            self.gcode.respond_info(
                "--- [T%d 释放] 停靠通道 P%d 未链接 (第 %d 次), 重新抓放" %
                (tool, ch, attempt))
            self._wait_moves()
            self._dock_reswitch(tool)
            first = False
            if self.link_retry_wait > 0.:
                self.reactor.pause(
                    self.reactor.monotonic() + self.link_retry_wait)
        self._heater_window_end(tool, False)
        raise self.gcode.error(
            "T%d 放回后停靠通道 P%d 重试 %d 次后仍未链接: 已清零加热目标 "
            "(断链期间加热棒由小板侧安全关断), 请检查停靠坞触点. "
            "热端可能已在停靠坞, 请确认实际位置后执行 TC_BOOT_DETECT 重新检测, "
            "或用 SET_CURRENT_TOOL T=<实际工具号, 空载为-1> 修正工具记录"
            % (tool, ch, attempt))

    def _dock_reswitch(self, tool):
        """入坞链路未确认时的单次重抓放 (纯动作). 先定位热端: 把它的逻辑通道
        映射到公共通道, 探测工具头线.

        安全约束 (防撞坞补丁): 重试放回一律带坞位占用检查 (check=True), 确认
        目标坞位为空才放入 -- 链路失联时镜像不可信, 若跳过检查就可能把热端
        放入已占用的坞位、撞上其他热端. 检查结果由 _release_motion 直读停靠
        通道定夺, 不依赖失联镜像."""
        ch = self.channels[tool]
        contact = self._uses_link(tool)
        self._resume_common()
        self.stc.set_active_channel(ch)
        if not self._wait_link(ch, 'LINKED', self.verify_delay):
            # 工具头线断链: 热端已离头, 只是停靠触点接触不良, 重新抓放
            self.gcode.respond_info(
                "--- [T%d 释放] 热端已离头但停靠链路未恢复, 重新抓放" % tool)
            self._pickup_motion(tool)
            self._release_motion(tool, contact, check=True)
            return
        # 工具头线链接: 可能仍在工具头上, 也可能是半入坞时两组触点桥接.
        # 清除映射后直接读停靠通道定夺.
        self.stc.set_active_channel(None)
        if self._wait_link(ch, 'LINKED', self.verify_delay):
            # 两组触点同时导通: 先抓回工具头 (抓取目标即本热端, 不会碰其他头),
            # 再带占用检查放回.
            self.gcode.respond_info(
                "--- [T%d 释放] 两组触点同时导通 (半入坞), 抓回工具头重新放回" % tool)
            self._pickup_motion(tool)
            self._release_motion(tool, contact, check=True)
        else:
            # 热端仍在工具头上: 直接放回, 但必须先确认目标坞位为空.
            self.gcode.respond_info(
                "--- [T%d 释放] 热端仍在工具头上 (上次未放回), 重新放回" % tool)
            self._release_motion(tool, contact, check=True)

    # =========================================================================
    # 抓取工具
    # =========================================================================

    def _pickup_tool(self, tool):
        """抓取热端 (含链路保护): 先确认热端在停靠坞里, 抓取后确认已上工具头."""
        contact = self._uses_link(tool)
        if contact:
            self._pickup_precheck(tool)
        self._pickup_position = 'indock'
        try:
            self._pickup_motion(tool)
            if contact:
                self._pickup_confirm(tool)
        except Exception:
            if self.heater_window['tool'] == tool:
                self._heater_window_end(tool, True)
            self._block_head_after_pickup_failure(tool)
            raise

    def _block_head_after_pickup_failure(self, tool):
        """抓取失败后的工具头封锁: 失败时热端不是确定在坞内 (已执行夹紧 / 已离开
        坞位), 就把它记为下落不明. 夹住了但小板无应答的热端对"工具头为空"的探活是
        不可见的, 不封锁的话下一次换别的热端会带着它撞上坞排."""
        position = self._pickup_position
        if position == 'indock':
            return
        where = {'clamped': "T%d 已执行夹紧, 但工具头线没有确认" % tool,
                 'onhead': "T%d 已离开停靠坞, 工具头线无应答" % tool}.get(
            position, "T%d 抓取后位置未能确认" % tool)
        self.head_blocked = "抓取失败: %s" % where

    def _clear_stale_mapping(self, tool):
        """新一轮抓取前清除残留的通道映射. 上次抓取确认失败时, 重抓动作已把该热端
        映射到公共通道; 如果热端其实没抓起来、仍在停靠坞, 这条映射会让它的停靠线
        保持挂起 -- 读温 / 加热 / 抓取前检查都落到工具头线上, 再次抓取必然在
        "确认热端在坞内" 这一步失败. 该热端不是当前工具、映射却指向它, 即属残留
        (正常在头上的热端一定同时是当前工具)."""
        if (self.stc is None or self.current_tool == tool
                or not self._uses_link(tool)):
            return
        if self.stc.get_active_channel() == self.channels[tool]:
            self._register_active(self.current_tool)

    def _pickup_precheck(self, tool):
        """抓取前确认停靠通道链接 (热端在坞内). 链路抖动时静置重探, 重试用尽
        仍断链则清零加热目标并报错 (此时抓取必然失败)."""
        ch = self.channels[tool]
        self._ensure_resumed(ch)
        # 停靠通道由温度轮询持续刷新, 先直读一次: 已链接 (正常情况) 立即继续
        if not self.stc.probe_link(ch, wait=False):
            return
        attempt = 0
        while not self._wait_link(ch, 'LINKED', self.retry_confirm_timeout):
            if self.link_retry and attempt >= self.link_retry:
                self._heater(tool).set_temp(0.)
                raise self.gcode.error(
                    "T%d 的停靠通道 P%d 断链: 停靠坞上没有热端 (或未接到位), "
                    "取消抓取! 已清零加热目标" % (tool, ch))
            attempt += 1
            self.gcode.respond_info(
                "+++ [T%d 抓取] 停靠链路抖动, 静置后重探 (%d)" % (tool, attempt))
            if self.link_retry_wait > 0.:
                self.reactor.pause(
                    self.reactor.monotonic() + self.link_retry_wait)

    def _pickup_motion(self, tool):
        """抓取 6 步 (纯动作, 重试时可直接调用):
        1 安全入口 → 2 避让位 → 3 横移准备切入 → 4 推入磁吸 → 5 夹紧 →
        6 退回安全入口."""
        contact = self._uses_link(tool)
        dock = self.docks[tool]
        x, y = dock['x'], dock['y']
        sx = self.dock_shift_x
        dy = self.dock_dodge_y
        sy = self.dock_safe_y

        self.gcode.respond_info("+++ [T%d 抓取] 开始" % tool)
        self.gcode.run_script_from_command("G90")
        if contact:
            self._pickup_position = 'indock'

        self.gcode.respond_info("+++ [T%d 抓取] 1 安全入口" % tool)
        self._move_dock_xy(x, y + sy, self.feed_fast)
        self._mechanical_current_ready()
        if contact:
            self._heater_window_begin(tool)

        self.gcode.respond_info("+++ [T%d 抓取] 2 避让位" % tool)
        self._g0(x, y + dy, self.feed_fast)

        self.gcode.respond_info("+++ [T%d 抓取] 3 横移准备切入" % tool)
        self._g0(x + sx, y + dy, self.feed_slow)

        self.gcode.respond_info("+++ [T%d 抓取] 4 推入磁吸" % tool)
        if contact:
            # 进入停靠坞前静默公共通道 (换接窗口)
            self._set_switch_window(tool, True)
        self._g0(x + sx, y, self.feed_slow)

        self.gcode.respond_info("+++ [T%d 抓取] 5 夹紧" % tool)
        self._g0(x, y, self.feed_slow)
        if contact:
            # 从这里起热端可能已被夹住: 链路确认之前按"位置未确认"处理
            self._pickup_position = 'clamped'
        # 工具在位 / 抓取检测: 记下夹紧动作在运动队列里的位置, 退坞后采样耗材传感器
        self.tool_presence.arm(tool)
        if contact:
            # 夹紧后把本热端的逻辑通道映射到公共通道 (停靠通道随之自动挂起),
            # 再恢复公共通道轮询 (固件探活 + 全量重同步)
            self.stc.set_active_channel(self.channels[tool])
            self._resume_common()

        wipe = getattr(self, 'dock_wipe', None)
        if wipe is not None and wipe.applies(tool):
            # The caller records the clamped tool before handling E, fan or wiping.
            return
        if wipe is not None and wipe.manages():
            wipe.retract_ordinary_pickup(tool)
        elif self.pickup_retract_len > 0 and self._is_printing():
            # 回抽前按共享E保护的门槛预判被抓热端的温度. 夹紧此时已经完成, 温度不足
            # 就跳过这次小回抽并继续换头, 不让 E 移动被保护拦下而把换头停在半途
            # (调平 / 开机准备阶段的打印任务里, 新头常未达到挤出温度).
            allowed,temp,threshold=self.shared_heater.extrusion_allowed(
                tool,self.reactor.monotonic())
            if not allowed:
                self.gcode.respond_info(
                    "+++ [T%d 抓取] 未达到最低挤出温度 (当前 %.1f℃, 最低 %.1f℃), "
                    "跳过回抽" % (tool, temp, threshold))
            else:
                self.gcode.respond_info(
                    "+++ [T%d 抓取] 打印中，回抽 %.2fmm" % (tool, self.pickup_retract_len))
                self.gcode.run_script_from_command("M83")
                self.gcode.run_script_from_command(
                    "G1 E-%.3f F%.0f" % (self.pickup_retract_len, self.swap_retract_spd))
        else:
            self.gcode.respond_info(
                "+++ [T%d 抓取] 非打印任务，跳过回抽" % tool)

        self.gcode.respond_info("+++ [T%d 抓取] 6 退回安全入口" % tool)
        self._g0(x, y + sy, self.feed_fast)

    def _pickup_confirm(self, tool):
        """上头链路确认. 第一次抓取后等 first_confirm_timeout, 之后每次重新切换后
        等 retry_confirm_timeout; 仍未链接时按热端实际位置重新放回 / 重新抓取后再
        确认, 最多 link_retry 次. 重试用尽: 清零加热目标并报错中止.

        重试全程受防撞约束: 夹紧动作已执行 (活动通道映射已建立) 但链路未确认时,
        _head_reswitch 只原地探活等待, 不做任何跨坞位机械动作 -- 失联镜像无法
        区分空线与热端已夹住, 此时机械重抓会带着热端横扫坞排撞上其他热端.
        重试照常计入 link_retry, 链路自愈即确认成功, 用尽则安全停下."""
        ch = self.channels[tool]
        attempt = 0
        first = True
        while True:
            timeout = self.first_confirm_timeout if first \
                else self.retry_confirm_timeout
            if self._wait_link(ch, 'LINKED', timeout):
                self._heater_window_end(tool, True)
                self.gcode.respond_info("+++ [T%d 抓取] 已确认上头" % tool)
                return
            if self.link_retry and attempt >= self.link_retry:
                self._locate_after_pickup_failure(tool)
                break
            attempt += 1
            self.gcode.respond_info(
                "+++ [T%d 抓取] 工具头线未链接 (第 %d 次), 重新切换" %
                (tool, attempt))
            self._wait_moves()
            try:
                self._head_reswitch(tool)
            except Exception:
                # 重抓被安全保护中止: 断链期间传感器读数不可信, 目标一律清零,
                # 不能让 verify_heater 据此关机 (与重试用尽路径同等处理).
                self._heater_window_end(tool, False)
                raise
            first = False
            if self.link_retry_wait > 0.:
                self.reactor.pause(
                    self.reactor.monotonic() + self.link_retry_wait)
        self._heater_window_end(tool, False)
        if self._pickup_position == 'indock':
            how = ("热端仍在停靠坞 (未抓到), 执行 SET_CURRENT_TOOL T=-1 确认后可重新换头")
        else:
            how = ("请确认热端的实际位置: 已在工具头上 -> 排除接触问题后执行 "
                   "SET_CURRENT_TOOL T=%d; 仍在停靠坞 -> 执行 SET_CURRENT_TOOL T=-1. "
                   "确认之前不会抓取其他热端" % tool)
        raise self.gcode.error(
            "T%d 抓取后工具头线重试 %d 次后仍未链接: 已清零加热目标, 请检查工具头触点. %s"
            % (tool, attempt, how))

    def _locate_after_pickup_failure(self, tool):
        """上头确认重试用尽时最后定位一次热端 (结果写入 _pickup_position): 清除映射后
        直读它的停靠通道 -- 仍链接 = 热端没抓起来, 还在坞里; 断链 = 已离开坞位, 而
        工具头线读不到它. 清除映射同时去掉了重抓动作留下的映射残留 (否则坞内的热端
        读不到温度)."""
        self._pickup_position = 'onhead'
        ch = self.channels[tool]
        try:
            self.stc.set_active_channel(None)
            self._ensure_resumed(ch)
            linked = self._wait_link(ch, 'LINKED', self.verify_delay)
        except Exception:
            logging.exception("stc_toolchanger: locate tool after pickup failure")
            return
        if linked:
            self._pickup_position = 'indock'

    def _head_reswitch(self, tool):
        """上头链路未确认时的单次重抓放 (纯动作, 只针对本工具头 tool).

        安全约束 (防撞坞补丁): 重试全程只操作传入的这一个 tool —— 它的停靠坞、
        它的通道, 绝不切换到其他工具头 (同一头反复抓放路径固定, 不会撞机; 撞机
        只会发生在换头时带着一个头去抓另一个头). 放回一律带坞位占用检查, 公共
        线状态不确定时用探活重试确认, 确认不出才停下, 不盲目放行."""
        ch = self.channels[tool]
        self.stc.set_active_channel(None)
        if not self._wait_link(ch, 'LINKED', self.verify_delay):
            # 停靠通道断链: 热端已离开停靠坞 (在工具头上, 只是触点接触不良)
            self.gcode.respond_info(
                "+++ [T%d 抓取] 热端在工具头上但接触不良, 放回后重新抓取" % tool)
            self._pickup_position = 'onhead'
            self._release_motion(tool, True, check=True)
            self._pickup_motion(tool)
            return
        # 停靠通道链接: 热端仍在坞内. 重抓前确认工具头线上没有别的热端.
        # 公共线失联时镜像同为断链, 单次读不可信 -> 用 start_link_probe +
        # probe_link 连续确认, 把失联/真空调区分开 (与 _assert_head_empty 同法).
        if self.common_ch is not None:
            self._ensure_resumed(self.common_ch)
            self.stc.start_link_probe(self.common_ch)
            if not self._probe_head_empty("+++ [T%d 抓取] 重抓前确认工具头为空" % tool):
                raise self.gcode.error(
                    "+++ [T%d 抓取] 工具头触点线 P%d 状态不确定 (链接中或探活反复), "
                    "无法确定工具头为空, 取消重新抓取以避免撞机, 请人工检查"
                    % (tool, self.common_ch))
        self.gcode.respond_info(
            "+++ [T%d 抓取] 热端仍在停靠坞内 (上次未抓到), 重新抓取" % tool)
        self._pickup_motion(tool)

    def _probe_head_empty(self, tag):
        """探活确认工具头公共线为空 (断链). 调用方须先 start_link_probe 启动探活
        (释放成功后 _prepare_head_probe 已启动; 重抓路径本方法内启动).
        连续 2 次 probe_link 均报断链才确认; 一旦读到链接或结果反复, 视为
        "不确定" 返回 False, 由调用方停下而不是盲目抓取. 最多探 head_probe_retry
        次, 每次间隔 link_retry_wait."""
        if self.common_ch is None:
            return True
        confirmed = 0
        need = 2
        for i in range(self.head_probe_retry):
            lost = self.stc.probe_link(self.common_ch, wait=(i == 0))
            if lost:
                confirmed += 1
                if confirmed >= need:
                    self.gcode.respond_info(
                        "%s: 已确认 (第 %d 次探活)" % (tag, i + 1))
                    return True
            else:
                # 读到链接 = 工具头上有热端, 明确不可用.
                self.gcode.respond_info(
                    "%s: 检测到工具头上仍有热端, 中止" % tag)
                return False
            if self.link_retry_wait > 0.:
                self.reactor.pause(
                    self.reactor.monotonic() + self.link_retry_wait)
        self.gcode.respond_info("%s: 探活 %d 次结果不确定, 中止"
                                % (tag, self.head_probe_retry))
        return False

    # =========================================================================
    # 工具函数
    # =========================================================================

    # =========================================================================
    # 停靠坞入口光电到位检测 (配置 dock_arrive_pin 后生效)
    # =========================================================================

    def _dock_arrive_handler(self, eventtime, state):
        """buttons 回调: MCU 引脚变化时更新本地状态 (极快, 无主机主动查询)."""
        previous = self.dock_arrive_state
        self.dock_arrive_state = bool(state)
        flow = getattr(self, 'entry_flow', None)
        if flow is not None:
            flow.signal(eventtime, bool(state), previous)

    def _verify_dock_arrive(self, tool):
        """释放步骤 1 的 G0 已下发后确认入口光电:
        - 未配置引脚: 立即返回 True (不 wait_moves, 后续可衔接);
        - 检测关闭: 返回 True;
        - 检测开启: wait_moves 等步骤 1 在 MCU 上真正走完 -> 读光电本地状态.
          与主机摄像头 / 延时摄影负载无关, 不靠墙钟固定延时.

        wait_moves 保证「已经走到规划位置」; 光电只确认入口挡片 / 光路是否符合预期.
        连续入口模式 (DockEntryFlow.approach) 已给出结论时不会再调用本方法."""
        if not self.dock_arrive_configured or not self.enable_dock_check:
            return True

        t0 = self.reactor.monotonic()
        self._wait_moves()
        t_move = self.reactor.monotonic() - t0

        if self.verify_settle_ms > 0:
            self.reactor.pause(
                self.reactor.monotonic() + self.verify_settle_ms / 1000.0)

        if self.dock_arrive_state:
            self.gcode.respond_info(
                "--- [T%d 释放] 光电已确认到位（停靠坞入口）| wait_moves=%.3fs"
                % (tool, t_move))
            return True

        # 运动已结束, 仅短窗口防抖 / buttons 上报延迟
        interval = max(self.verify_sample_interval_ms, 5) / 1000.0
        deadline = self.reactor.monotonic() + self.verify_timeout_ms / 1000.0
        while self.reactor.monotonic() < deadline:
            if self.dock_arrive_state:
                self.gcode.respond_info(
                    "--- [T%d 释放] 光电已确认到位（停靠坞入口）| wait_moves=%.3fs"
                    % (tool, t_move))
                return True
            self.reactor.pause(self.reactor.monotonic() + interval)

        self.gcode.respond_info(
            "--- [T%d 释放] 超时光电仍未触发 | wait_moves=%.3fs timeout=%dms "
            "（检查电平：GET_DOCK_ARRIVE_STATUS）"
            % (tool, t_move, self.verify_timeout_ms))
        return False

    def _mechanical_current_ready(self):
        self.motor_current.ensure_boosted()
        self.gcode.run_script_from_command(
            "SET_VELOCITY_LIMIT ACCEL=%.0f" % self.accel_toolchange)

    def _g0(self, x, y, feed):
        self.gcode.run_script_from_command(
            "G0 X%.3f Y%.3f F%.0f" % (x, y, feed))

    def _dock_xy_waypoints(self, start, target, entry_y, direction):
        """Route XY transit around the dock row. Dock push/pull calls bypass this."""
        cx, cy = start
        tx, ty = target
        if abs(tx-cx) < .000001:
            return [(None,ty)] if abs(ty-cy) >= .000001 else []
        start_inside = (cy-entry_y)*direction < -.0005
        target_inside = (ty-entry_y)*direction < -.0005
        if not start_inside and not target_inside:
            return [(tx,ty)]
        if not target_inside:
            return [(None,ty),(tx,None)]
        points = [(None,entry_y+direction)] if start_inside else []
        return points+[(tx,None),(None,ty)]

    def _move_dock_xy(self, x, y, feed, entry_check=None):
        """Execute shared transit in machine XY."""
        now=self.reactor.monotonic()
        gm=self.printer.lookup_object('gcode_move').get_status(now)
        if not gm['absolute_coordinates']:
            raise self.gcode.error('换头过渡走位需要 G90')
        th=self.printer.lookup_object('toolhead')
        machine=gm['position'][:2]
        logical=gm['gcode_position'][:2]
        bx,by=[a-b for a,b in zip(machine,logical)]
        if not all(math.isfinite(v) for v in (x,y,feed,*machine,bx,by)) or feed<=0.:
            raise self.gcode.error('换头过渡坐标或速度无效')
        direction,entry,_,_=self._dock_row_envelope()
        points=self._dock_xy_waypoints(machine,(x,y),entry,direction)
        bounds=th.get_status(now)
        if not set('xy').issubset(bounds['homed_axes']):
            raise self.gcode.error('换头过渡走位需先归零 XY')
        low,high=bounds['axis_minimum'],bounds['axis_maximum']
        if any(v is not None and not low[i]<=v<=high[i]
               for point in points for i,v in enumerate(point)):
            raise self.gcode.error('换头过渡路径超出机器行程')
        motion=getattr(th,'motion_queuing',None)
        scan=motion.get_kin_flush_delay() if motion is not None else 0.
        if not math.isfinite(scan) or scan<0.:
            raise self.gcode.error('输入整形扫描时间无效')
        current_y=machine[1]
        for idx,(px,py) in enumerate(points):
            final=idx==len(points)-1
            if final and entry_check is not None and abs(bx)<.001 and abs(by)<.001:
                result=entry_check()
                if result is not None:
                    return result
            axes=''
            if px is not None:
                axes+=' X%.6f' % (px-bx)
            if py is not None:
                axes+=' Y%.6f' % (py-by)
                current_y=py
            self.gcode.run_script_from_command('G0%s F%.0f' % (axes,feed))
            # Near the dock, an axis must finish its corner before the next
            # axis starts; keep input shaping from cutting across the gate.
            # At a waypoint well outside the row ordinary lookahead can blend.
            if not final and (current_y-entry)*direction<max(5.,feed/60.*scan+1.):
                if scan>0.:
                    th.dwell(scan)
                self._wait_moves()
        return None

    def cmd_DOCK_Y_CLEAR(self, gcmd):
        tool=gcmd.get_int('T',minval=0,maxval=self.tool_count-1)
        feed=gcmd.get_float('FEED',self.feed_fast,above=0.)
        now=self.reactor.monotonic()
        gm=self.printer.lookup_object('gcode_move').get_status(now)
        th=self.printer.lookup_object('toolhead').get_status(now)
        if self.is_changing or not gm['absolute_coordinates'] or not set('xy').issubset(th['homed_axes']):
            raise gcmd.error('DOCK_Y_CLEAR需要空闲换头状态、G90和已归零XY')
        x=gcmd.get_float('X',None)
        y=gcmd.get_float('Y',None)
        if (x is None)!=(y is None):
            raise gcmd.error('过渡走位必须同时填写 X 和 Y')
        with self.object_exclusion.allow_toolchange_moves():
            if x is None:
                self._guard_dock_entry_y(tool,feed)
                return
            if not set('xyz').issubset(th['homed_axes']) or self.current_tool!=tool:
                raise gcmd.error('划线过渡需要 XYZ 已归零且指定热端已挂载')
            end_x=gcmd.get_float('END_X',x)
            if not all(math.isfinite(v) for v in (x,y,end_x)):
                raise gcmd.error('划线坐标无效')
            bx,by=[gm['position'][i]-gm['gcode_position'][i] for i in (0,1)]
            direction,entry,left,right=self._dock_row_envelope()
            if (y+by-entry)*direction<-.0005:
                span=sorted((x+bx,end_x+bx))
                if not (span[1]<left or span[0]>right):
                    raise gcmd.error('划线靠近坞侧，整条线的 X 范围必须避开停靠坞；请调整划线 X、Y 或长度')
            self._move_dock_xy(x+bx,y+by,feed)

    def _guard_dock_entry_y(self, tool, feed=None):
        """Compatibility entry: bring the carriage out and align X only."""
        direction,entry,_,_=self._dock_row_envelope()
        clear=entry+direction
        gm=self.printer.lookup_object('gcode_move').get_status(self.reactor.monotonic())
        if (gm['position'][1]-entry)*direction>=-.0005:
            return False
        self._move_dock_xy(self.docks[tool]['x'],clear,
                           self.feed_fast if feed is None else min(feed,self.feed_fast))
        return True

    def _wait_moves(self):
        self.printer.lookup_object('toolhead').wait_moves()

    def _wait_tool_temp(self, tool):
        # 新头仍在坞内。未到温时先同步卸头再沿用 M109；已到温可连续规划。
        # 必须显式传 T，避免空载状态下 M109 误选共用的活动挤出机。
        name = "extruder" if tool == 0 else "extruder%d" % tool
        try:
            extruder = self.printer.lookup_object(name)
            heater = extruder.get_heater()
            cur, target = heater.get_temp(self.reactor.monotonic())
        except Exception as e:
            raise self.gcode.error(
                "[换头] 无法读取 T%d 温度，已停止抓取: %s" % (tool, str(e)))

        if not math.isfinite(cur) or not math.isfinite(target):
            raise self.gcode.error('[换头] T%d 温度读数无效，已停止抓取' % tool)

        if target <= 0:
            if self._is_printing():
                raise self.gcode.error(
                    "[换头] T%d 未设置加热目标，已停止抓取。"
                    "请先用 M104 S温度 T%d 设置本次目标，再选头。" % (tool, tool))
            self.gcode.respond_info(
                "[换头] T%d 未设置加热目标，非打印状态允许手动冷抓" % tool)
            return

        # 与现有 M109 的 TEMPERATURE_WAIT MINIMUM=目标-2℃ 一致。
        if cur >= target - 2.:
            self.gcode.respond_info(
                '[换头] T%d 已到温（当前 %.1f℃ / 目标 %.1f℃），连续抓取'
                % (tool, cur, target))
            return

        # 仅真正需要等温时：等旧头完成释放，在坞外恢复原电流等温。
        self._wait_moves()
        self.motor_current.restore()

        self.gcode.respond_info(
            "[换头] T%d 在坞内执行 M109 等温：目标 %.1f℃，当前 %.1f℃"
            % (tool, target, cur))
        self.gcode.run_script_from_command("M109 S%.3f T%d" % (target, tool))
        if self.printer.is_shutdown():
            raise self.gcode.error("[换头] 打印机已停机，已停止抓取 T%d" % tool)
        self.motor_current.boost()
        self.gcode.respond_info("[换头] T%d M109 等温完成，现在开始抓取" % tool)

    def _apply_tool_offset(self, tool):
        if self.save_variables is None:
            return
        svv = self.save_variables.allVariables
        ox = float(svv.get("t%d_offset_x" % tool, 0.)) + float(
            svv.get("t%d_fixed_dx" % tool, 0.))
        oy = float(svv.get("t%d_offset_y" % tool, 0.)) + float(
            svv.get("t%d_fixed_dy" % tool, 0.))
        oz = float(svv.get("t%d_offset_z" % tool, 0.))
        self.gcode.run_script_from_command(
            "SET_GCODE_OFFSET X=%.4f Y=%.4f Z=%.4f MOVE=0" % (ox, oy, oz))
        self.applied_offset = {'x': ox, 'y': oy, 'z': oz, 'tool': tool}
        self.gcode.respond_info(
            "[换头] T%d 偏移 X=%.3f Y=%.3f Z=%.3f" % (tool, ox, oy, oz))

    def _save_current_tool(self):
        if self.save_variables is None:
            return
        self.gcode.run_script_from_command(
            "SAVE_VARIABLE VARIABLE=current_tool VALUE=%d" % self.current_tool)

    def _save_total_changes(self):
        if self.save_variables is None:
            return
        self.gcode.run_script_from_command(
            "SAVE_VARIABLE VARIABLE=total_tool_changes VALUE=%d"
            % self.total_changes)


# =============================================================================
# 半自动停靠坞坐标测量 (集成自独立的 dock_measure.py, 与换头插件共用一张坞坐标表)
#
# 原理: 人工把滑架移动到喷嘴正对停靠坞的位置, 本模块记下各步进电机的当前位置,
#   然后 1) 沿 Y 退出一个安全距离 (把喷嘴从坞里拔出), 2) 归零 X, 3) 归零 Y (不动 Z).
#   最终停在固定的机器原点, 用 "起点到最终停止点的净位移" 反推起点坐标, 再经运动学
#   换算成机器坐标系的 X/Y, 即人工对准的那个点. 中间的退让移动不影响结果.
#
# 测量前不需要归零: 用 DOCK_MEASURE_UNLOCK 解锁 XY 电机后手动把滑架拖到测量点即可.
#   注意: 未归零时退让不受限位保护, dock_measure_pullback_y 的方向和距离必须保证
#   不会把滑架推出 Y 行程.
#
# 与换头插件的关系: 测得的坞坐标写入变量文件 (默认键名 dock_positions), 写入并核对
#   成功后立即替换换头使用的坞坐标; 开机时变量文件里的坞坐标优先于配置文件里的
#   t<n>_dock_x/y (只覆盖测量过的热端). 不要同时加载独立的 [dock_measure] 配置节,
#   两边注册的是同一组命令.
# =============================================================================

class DockMeasure:
    """Semi-automatic dock position measurement sharing the toolchanger's docks."""

    def __init__(self, owner, config):
        self.owner = owner
        self.printer = owner.printer
        self.reactor = owner.reactor
        self.gcode = owner.gcode
        self.variable = config.get('dock_variable', 'dock_positions')
        if not re.fullmatch(r'[A-Za-z0-9_]+', self.variable):
            raise config.error('dock_variable 只能由字母、数字和下划线组成')
        self.speed = config.getfloat('dock_measure_speed', 30., above=0.)
        self.accel = config.getfloat('dock_measure_accel', 1000., above=0.)
        self.kinematics_name = config.getsection('printer').get('kinematics')
        # 归零前沿 Y 退出的安全距离 (带方向): 正数向 Y+、负数向 Y-, 把喷嘴从坞里拔出后
        # 再归零 X, 最后归零 Y. 方向应朝远离 Y 归零原点的一侧, 由配置按机型指定.
        self.pullback_y = config.getfloat('dock_measure_pullback_y', 30.)
        if not all(math.isfinite(v) for v in (self.speed, self.accel)) \
                or not math.isfinite(self.pullback_y) or self.pullback_y == 0.:
            raise config.error('dock_measure_speed / dock_measure_accel 必须是有限数值, '
                               'dock_measure_pullback_y 必须是非 0 的有限数值')

        # measured: 当前换头使用的坞坐标来自测量 (变量文件) 的热端
        self.measured = set()
        self.save_variables = None
        self.measuring = False
        self.last_result = None

        self.gcode.register_command(
            'MEASURE_DOCK_POSITION', self.cmd_MEASURE_DOCK_POSITION,
            desc='沿 Y 退出安全距离后先归零 X 再归零 Y，测出当前点的机器坐标；T=保存为该热端的坞坐标并立即生效，不带 T 只报告；不动 Z')
        self.gcode.register_command(
            'DOCK_MEASURE_REPORT', self.cmd_DOCK_MEASURE_REPORT,
            desc='显示本次启动后最近一次有效的停靠坞测量结果')
        self.gcode.register_command(
            'DOCK_MEASURE_UNLOCK', self.cmd_DOCK_MEASURE_UNLOCK,
            desc='只解锁 XY 并作废旧 XY 坐标；Z 电机保留原状态')

    # ---- 状态 ----

    def get_status(self, eventtime):
        return {
            'pullback_y': self.pullback_y,
            'docks': {k: dict(v) for k, v in self.owner.docks.items()},
            'measured_tools': sorted(self.measured),
            'storage': 'save_variables:%s' % self.variable,
            'can_save': self.save_variables is not None,
            'measuring': self.measuring,
            'last_result': self.last_result,
        }

    def measured_tools(self):
        return set(self.measured)

    def restore(self):
        """klippy:connect 时读取变量文件里的坞坐标表, 覆盖配置文件的 t<n>_dock_x/y."""
        self.save_variables = self.printer.lookup_object('save_variables', None)
        if self.save_variables is None:
            return
        stored = self.save_variables.allVariables.get(self.variable, {})
        if not stored:
            return
        # 先校验整张表再采用; 表损坏时不使用并提示.
        try:
            table = self._normalise_table(stored)
        except self.printer.command_error as error:
            self.gcode.respond_info(
                '[测坞] 变量文件中的 %s 无效，本次启动使用配置文件里的坞坐标：%s'
                % (self.variable, error))
            return
        # 超出当前 tool_count 的记录保留在变量文件里 (下次保存整张表时一并写回),
        # 不参与换头.
        for tool, dock in table.items():
            if tool < self.owner.tool_count:
                self.owner.docks[tool] = dock
                self.measured.add(tool)

    def _normalise_table(self, table):
        # 只接受有限数值, 不把任意字符串插入 SAVE_VARIABLE 命令.
        if not isinstance(table, dict):
            raise self.gcode.error('%s 必须是坞坐标字典' % self.variable)
        result = {}
        for tool, dock in table.items():
            if type(tool) is not int or tool < 0:
                raise self.gcode.error('%s 工具号必须是不小于 0 的整数' % self.variable)
            if not isinstance(dock, dict) or set(dock) != {'x', 'y'}:
                raise self.gcode.error('T%d 坞坐标必须包含 x、y 两个数值' % tool)
            if any(type(dock[a]) not in (int, float) or not math.isfinite(dock[a])
                   for a in ('x', 'y')):
                raise self.gcode.error('T%d 坞坐标不是有效的有限数值' % tool)
            result[tool] = {a: round(float(dock[a]), 2) for a in ('x', 'y')}
        return result

    # ---- 前置检查 ----

    def _require_idle(self, gcmd):
        if self.kinematics_name not in ('corexy', 'cartesian'):
            raise gcmd.error('停靠坞测量仅支持 CoreXY / Cartesian 运动学')
        now = self.reactor.monotonic()
        for name, key, values in (
                ('print_stats', 'state', ('printing', 'paused')),
                ('pause_resume', 'is_paused', (True,)),
                ('virtual_sdcard', 'is_active', (True,))):
            obj = self.printer.lookup_object(name, None)
            if obj is not None and obj.get_status(now).get(key) in values:
                raise gcmd.error('打印或暂停期间不能测量/解锁停靠坞坐标')
        if self.owner.is_changing or self.owner.nozzle_calibration.active:
            raise gcmd.error('换头或对刀期间不能测量/解锁停靠坞坐标')
        if self.measuring:
            raise gcmd.error('停靠坞坐标测量正在进行')

    # ---- 保存 ----

    def _save_dock(self, tool, x, y):
        if self.save_variables is None:
            raise self.gcode.error('缺少 [save_variables]，无法保存停靠坞坐标')
        if type(tool) is not int or not 0 <= tool < self.owner.tool_count:
            raise self.gcode.error('T%d 超出已配置的热端数量' % tool)
        # 与换头用的是同一项检查: 坞坐标和出入坞路径 (横移 / 避让 / 安全入口)
        # 都必须在 XY 行程内.
        # 保留两位小数: 测量结果带浮点噪声 (如 6.200000000000003), 保存与运行坐标统一
        # 取两位, 变量文件更干净, 写入后重读也不会因尾数差异核对失败.
        x = round(float(x), 2)
        y = round(float(y), 2)
        self.owner._validate_dock_path(tool, {'x': x, 'y': y})
        candidate = dict(self.owner.docks)
        candidate[tool] = {'x': x, 'y': y}
        # 一次保存整张表; 写入并重读一致后才更新换头实际使用的坞坐标.
        stored = self.save_variables.allVariables.get(self.variable, {})
        try:
            table = self._normalise_table(stored)
        except self.printer.command_error as error:
            raise self.gcode.error(
                '变量文件中的 %s 无效，不能覆盖保存；请先修正或删除该变量：%s'
                % (self.variable, error))
        table.update(candidate)
        self.gcode.run_script_from_command(
            'SAVE_VARIABLE VARIABLE=%s VALUE="%s"' % (self.variable, repr(table)))
        if self.save_variables.allVariables.get(self.variable) != table:
            raise self.gcode.error('停靠坞坐标保存后核对失败，运行坐标未更新')
        self.owner.docks = candidate
        self.measured.add(tool)

    # ---- Y 退出 ----

    def _pull_back(self, toolhead, kin):
        """相对移动 Y 退出安全距离, XY 未归零 (手动拖动到位) 时也能执行.

        相对移动只需要 "走多少步", 不需要知道当前机器坐标: 滑架是断电后手动拖到位的,
        Klipper 记录的坐标虽然不再对应真实位置, 但它与步进电机的指令位置始终一致,
        所以按它做相对移动, 电机走的步数仍然正确.
        Klipper 用 kin.limits 表示是否已归零 (低值 > 高值 = 未归零), 未归零时拒绝
        任何 XY 移动. 这里在退让期间临时放开 XY 的限位, 退让后恢复原状.
        """
        homed = toolhead.get_status(self.reactor.monotonic())['homed_axes']
        xy_homed = set('xy').issubset(homed.lower())
        saved_limits = kin.limits[0], kin.limits[1]
        if not xy_homed:
            kin.limits[0] = kin.limits[1] = (-1e9, 1e9)
        try:
            # 相对移动: 保存/恢复 G-code 状态, 不改变用户当前的 G90/G91 模式.
            self.gcode.run_script_from_command(
                'SAVE_GCODE_STATE NAME=dock_measure_pullback\n'
                'G91\nG0 Y%.3f F%.0f\n'
                'RESTORE_GCODE_STATE NAME=dock_measure_pullback'
                % (self.pullback_y, self.speed * 60.))
        finally:
            if not xy_homed:
                # 坐标仍然未知: 恢复为未归零, 之后的 G28 X / G28 Y 建立真实坐标.
                kin.limits[0], kin.limits[1] = saved_limits

    # ---- 命令 ----

    def cmd_MEASURE_DOCK_POSITION(self, gcmd):
        self._require_idle(gcmd)
        # T 指定保存到哪个坞; 本命令不做任何换头动作.
        tool = gcmd.get_int('T', None, minval=0)
        if tool is not None and tool >= self.owner.tool_count:
            raise gcmd.error('T 超出已配置的热端数量 (tool_count=%d)'
                             % self.owner.tool_count)
        if tool is not None and self.save_variables is None:
            raise gcmd.error('缺少 [save_variables]，测量尚未开始；不能自动保存坞坐标')
        toolhead = self.printer.lookup_object('toolhead')
        kin = toolhead.get_kinematics()
        homing = self.printer.lookup_object('homing')
        self.last_result = None
        toolhead.wait_moves()
        old_speed, old_accel = toolhead.get_max_velocity()
        self.measuring = True
        try:
            toolhead.set_max_velocities(min(old_speed, self.speed),
                                        min(old_accel, self.accel), None, None)
            before = self._snapshot(kin)
            gcmd.respond_info('开始测量：先沿 Y%s 退出安全距离，再归零 X，最后归零 Y；'
                              'Z 保持原高度。' % ('+' if self.pullback_y > 0. else '-'))
            # 1) 沿 Y 退出安全距离 (方向由配置正负决定): 把喷嘴从坞里拔出,
            #    之后的 X 归零不会带着喷嘴扫过坞体. 不要求 XY 已归零 (见 _pull_back).
            self._pull_back(toolhead, kin)
            toolhead.wait_moves()
            # 2) 归零 X  3) 归零 Y
            for axis in ('X', 'Y'):
                # 直接调用原生归零, 绕过 homing_override 的抬 Z 等动作.
                # 两次归零分开调用, 保证先后顺序.
                hcmd = self.gcode.create_gcode_command(
                    'G28', 'G28 ' + axis, {axis: '0'})
                homing.cmd_G28(hcmd)
            toolhead.wait_moves()
            after = self._snapshot(kin)
            # 用 "起点到最终停止点" 的净位移反推起点, 包含退回和二次归零.
            reconstructed = {}
            for name, (end_mcu, end_cmd, step_dist) in after.items():
                start_mcu, _, start_dist = before[name]
                if step_dist != start_dist:
                    raise gcmd.error('测量期间步距发生变化，请重新测量')
                # MCU 同步返回有符号 32 位计数, 取最小有符号差.
                steps = (end_mcu - start_mcu + (1 << 31)) % (1 << 32) - (1 << 31)
                reconstructed[name] = end_cmd - steps * step_dist
            xy = kin.calc_position(reconstructed)[:2]
            if any(p is None or not math.isfinite(p) for p in xy):
                raise gcmd.error('无法反算有效 XY 坐标，请重新测量')
            if tool is not None:
                self._save_dock(tool, xy[0], xy[1])
            self.last_result = {'x': xy[0], 'y': xy[1], 'tool': tool,
                                'saved': tool is not None}
        finally:
            self.measuring = False
            toolhead.set_max_velocities(old_speed, old_accel, None, None)
        self.cmd_DOCK_MEASURE_REPORT(gcmd)

    def cmd_DOCK_MEASURE_REPORT(self, gcmd):
        if self.last_result is None:
            gcmd.respond_info('本次启动后没有可用的测量结果，请先测量。')
            return
        r = self.last_result
        lines = ['手动放置点的机器坐标：X=%.4f Y=%.4f' % (r['x'], r['y']),
                 '退出/归零顺序：Y%s 退让 -> X -> Y；测量结束停在 XY 归零处。'
                 % ('+' if self.pullback_y > 0. else '-')]
        if r['tool'] is not None:
            lines.append('已保存 T%d 到变量文件 %s，立即生效；重启后自动读取，无需 SAVE_CONFIG。'
                         % (r['tool'], self.variable))
        else:
            lines.append('未指定 T：本次仅测量报告，不保存、不修改任何坞坐标。')
        lines.append('结果为机器坐标，不扣除或叠加喷嘴偏移。')
        gcmd.respond_info('\n'.join(lines))

    def cmd_DOCK_MEASURE_UNLOCK(self, gcmd):
        self._require_idle(gcmd)
        toolhead = self.printer.lookup_object('toolhead')
        kin = toolhead.get_kinematics()
        names = [s.get_name() for rail in kin.rails[:2]
                 for s in rail.get_steppers()]
        # 不用 M84: M84 会同时释放 Z. 手动拖动后必须作废旧 XY 坐标.
        toolhead.wait_moves()
        kin.clear_homing_state('xy')
        self.last_result = None
        self.printer.lookup_object('stepper_enable').set_motors_enable(
            names, False)
        toolhead.wait_moves()
        gcmd.respond_info('XY 已解锁。手动拖到测量点后，执行 '
                          'MEASURE_DOCK_POSITION；保持 Z 原高度。')

    @staticmethod
    def _snapshot(kin):
        # MCU 有符号计数在归零重设坐标时保留; 手动拖动之前的值无需可信.
        return {s.get_name(): (s.get_mcu_position(),
                               s.get_commanded_position(), s.get_step_dist())
                for s in kin.get_steppers()}


# RETAINED_COMMUNITY_CLASSES

# 以下类来自社区版 my_toolchanger.py (GPLv3), 内容基本未改 (由
# tools/import_community_modules.py 按类名导入, 社区版更新后重跑该脚本即可同步):
# 换头升流 / 对象排除兼容 / 坞内擦嘴 / 共用挤出电机低温保护 /
# 停靠坞入口光电到位检测 / 工具在位与断料检测 / 接触式 XYZ 对刀.
# 后三类不配置对应引脚 (dock_arrive_pin / tool_presence_sensor / calibration_pin) 时不生效.

class ToolchangeMotorCurrent:
    """机械换头段临时调整 TMC 运行电流，保持打印电流及保持电流策略。"""

    DRIVER_TYPES = ('tmc2130', 'tmc2208', 'tmc2209', 'tmc2240',
                    'tmc2660', 'tmc5160')

    def __init__(self, owner, config):
        self.owner = owner
        self.printer = owner.printer
        self.gcode = owner.gcode
        self.config = config
        self.target = config.getfloat('toolchange_current', 0., minval=0.)
        # 仅异步恢复正常电流；升流仍用原生同步确认，确保机械动作前已到大电流。
        self.async_restore = config.getboolean('toolchange_current_async_restore', True)
        self.async_boost = config.getboolean('toolchange_current_async_boost', False)
        self.approach_accel = config.getfloat('toolchange_current_approach_accel', 3000., above=0.)
        if not math.isfinite(self.approach_accel):
            raise config.error('toolchange_current_approach_accel 必须有限')
        self.async_boost_supported = False
        self.boost_job = None
        self.last_boost = None
        self.async_supported = False
        self.steppers = list(config.getlist(
            'toolchange_current_steppers', ['stepper_x', 'stepper_y']))
        if not math.isfinite(self.target):
            raise config.error('toolchange_current 必须是有限的电流数值')
        if (not self.steppers or len(set(self.steppers)) != len(self.steppers)
                or any(not name or any(c not in
                       'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_'
                       for c in name) for name in self.steppers)):
            raise config.error('toolchange_current_steppers 必须是互不重复的电机名称')
        self.drivers = {}
        self.saved = None
        self.pending = set()
        self.restore_job = None
        self.last_restore = None
        self.fallback_reason = ''
        self.current_command = None
        self.printer.register_event_handler('klippy:shutdown', self._shutdown)
        self.gcode.register_command(
            'SET_TOOLCHANGE_CURRENT', self.cmd_SET_TOOLCHANGE_CURRENT,
            desc='SET_TOOLCHANGE_CURRENT CURRENT=<A RMS>；只调整后续换头电流，0=关闭')

    def _resolve(self, target, error):
        drivers = {}
        for name in self.steppers:
            matches = [obj for kind in self.DRIVER_TYPES
                       for obj in [self.printer.lookup_object(kind + ' ' + name, None)]
                       if obj is not None]
            if len(matches) != 1:
                raise error('换头电流：%s 需要唯一且受支持的 TMC 驱动' % name)
            driver = matches[0]
            # 当前 Klipper 的 get_status 绑定于 TMCCommandHelper。
            # 可读取驱动自己的软件上限时提前校验；实际写入仍由原生命令负责。
            helper = getattr(getattr(driver.get_status, '__self__', None),
                             'current_helper', None)
            if helper is not None:
                maximum = helper.get_current()[3]
                if target > maximum:
                    raise error('换头电流 %.3fA 超过 %s 驱动的 %.3fA 软件上限'
                                % (target, name, maximum))
            drivers[name] = driver
        return drivers

    def handle_connect(self):
        if self.target > 0.:
            self.drivers = self._resolve(self.target, self.config.error)
            self._probe_async_support()

    def _probe_async_support(self):
        try:
            now = self.owner.reactor.monotonic()
            saved = {name: driver.get_status(now)['run_current']
                     for name, driver in self.drivers.items()}
            self.async_supported = bool(self.drivers and
                self._native_restore_helpers(saved, self.drivers))
            targets = {name: self.target for name in self.drivers}
            self.async_boost_supported = bool(self.drivers and
                self._native_restore_helpers(targets, self.drivers, self.async_boost))
        except Exception:
            self.async_supported = False
            self.fallback_reason = '原生接口预检失败，将使用同步恢复'

    def handle_ready(self):
        # 外部手动调流必须排在本次恢复之后，不能被后台恢复覆盖。
        if self.current_command is not None:
            return
        old = self.gcode.register_command('SET_TMC_CURRENT', None)
        if old is not None:
            self.current_command = old
            self.gcode.register_command('SET_TMC_CURRENT', self._external_current)

    def _external_current(self, gcmd):
        if self.boost_job is not None and gcmd.get('STEPPER', '') in self.steppers:
            self.ensure_boosted()
        if self.restore_job is not None and gcmd.get('STEPPER', '') in self.steppers:
            self._drain_restore()
        return self.current_command(gcmd)

    def _shutdown(self, *args):
        boost = self.boost_job
        if boost is not None and not boost['done']:
            boost['cancelled'] = True
            if not boost['completion'].test():
                boost['completion'].complete(False)
        job = self.restore_job
        if job is not None and not job['done']:
            job['cancelled'] = True
            if not job['completion'].test():
                job['completion'].complete(False)

    def _drain_restore(self):
        job = self.restore_job
        if job is None:
            return
        if self.printer.is_shutdown():
            raise self.gcode.error('打印机已停机，换头电流恢复未确认')
        # 仅下一次换头/外部调流抢先到达时才等待前一次；正常打印返回路径不等。
        if job['boundary'] is None:
            self.printer.lookup_object('toolhead').get_last_move_time()
        if not job['completion'].wait():
            raise self.gcode.error(job.get('error') or '换头电流恢复未确认，停止后续调流')

    def _native_restore_helpers(self, saved=None, names=None, enabled=None):
        result = {}
        saved = self.saved if saved is None else saved
        names = self.pending if names is None else names
        if not (self.async_restore if enabled is None else enabled):
            self.fallback_reason = '配置选择同步恢复'
            return None
        th = self.printer.lookup_object('toolhead')
        reactor = self.owner.reactor
        if not all(callable(getattr(obj, name, None)) for obj, name in (
                (th, 'register_lookahead_callback'), (reactor, 'completion'),
                (reactor, 'register_callback'))):
            self.fallback_reason = '当前Klipper不支持队列回调'
            return None
        for name in names:
            helper = getattr(getattr(self.drivers[name].get_status, '__self__', None),
                             'current_helper', None)
            mcu_tmc = getattr(helper, 'mcu_tmc', None)
            if (mcu_tmc is None or type(mcu_tmc).__name__ != 'MCU_TMC_uart'
                    or not callable(getattr(helper, 'set_current', None))
                    or not callable(getattr(helper, '_calc_current', None))):
                self.fallback_reason = '非已验证的原生TMC UART电流接口'
                return None
            # 快速路径只做同一量程内的IHOLD_IRUN恢复；量程变化沿用同步路径。
            hold = helper.get_current()[2]
            if helper._calc_current(saved[name], hold)[0] != helper.fields.get_field('vsense'):
                self.fallback_reason = '恢复需要改变驱动电流量程'
                return None
            mcu = mcu_tmc.get_mcu()
            if not callable(getattr(mcu, 'estimated_print_time', None)):
                self.fallback_reason = '无法读取驱动MCU时间'
                return None
            result[name] = (helper, hold, mcu)
        return result

    def _schedule_restore(self):
        try:
            helpers = self._native_restore_helpers()
        except Exception:
            logging.exception('stc_toolchanger: unsupported deferred current interface')
            self.fallback_reason = '原生电流接口检查失败，改用同步恢复'
            self.restore()
            return
        if not helpers:
            self.restore()
            return
        self.fallback_reason = ''
        reactor = self.owner.reactor
        job = {'saved': dict(self.saved), 'helpers': helpers, 'boundary': None,
               'completion': reactor.completion(), 'done': False, 'cancelled': False,
               'stage': 'awaiting_lookahead', 'error': ''}
        self.restore_job = job

        def boundary_ready(print_time):
            if job['cancelled'] or self.printer.is_shutdown():
                return
            job['boundary'] = print_time
            job['stage'] = 'waiting_exit'
            # 回调只登记时间，不读UART、不等待、不强制刷新前瞻队列。
            reactor.register_callback(lambda eventtime: self._background_restore(job, eventtime))
        try:
            self.printer.lookup_object('toolhead').register_lookahead_callback(boundary_ready)
        except Exception:
            job['cancelled'] = True
            self.restore_job = None
            self.fallback_reason = '队列回调登记失败，改用同步恢复'
            logging.exception('stc_toolchanger: deferred restore registration failed')
            self.restore()

    def _background_restore(self, job, eventtime):
        if job is not self.restore_job or job['cancelled'] or self.printer.is_shutdown():
            return
        try:
            remaining_times = [job['boundary'] - mcu.estimated_print_time(eventtime)
                               for helper, hold, mcu in job['helpers'].values()]
            if not all(math.isfinite(v) for v in remaining_times):
                raise ValueError('MCU时钟不是有限数值')
            remaining = max(remaining_times)
        except Exception as error:
            self._complete_restore(job, ['无法核对退坞时序：%s' % error],
                                   self.owner.reactor.monotonic())
            return
        if remaining > 0.:
            # 退坞实际完成前维持大电流；只延后后台回调，不插入G4或M400。
            self.owner.reactor.register_callback(
                lambda now: self._background_restore(job, now), eventtime + remaining + .001)
            return
        job['stage'] = 'verifying'
        started = self.owner.reactor.monotonic()
        errors = []
        for name in self.steppers:
            if name not in self.pending:
                continue
            if job['cancelled'] or self.printer.is_shutdown():
                errors.append('打印机停机，恢复中止')
                break
            helper, hold, mcu = job['helpers'][name]
            try:
                # 直接使用原生电流计算和UART写入/IFCNT确认，不持有G-code锁。
                # 主机可继续规划退坞→模型运动；后台串口确认仍保留原生重试。
                helper.set_current(job['saved'][name], hold, job['boundary'])
            except Exception as error:
                logging.exception('stc_toolchanger: background current restore failed: %s', name)
                errors.append('%s: %s' % (name, error))
            else:
                self.pending.discard(name)
        self._complete_restore(job, errors, started)

    def _complete_restore(self, job, errors, started):
        job['done'] = True
        job['stage'] = 'error' if errors else 'complete'
        self.last_restore = {'boundary': job['boundary'], 'verify_seconds':
                             self.owner.reactor.monotonic() - started, 'error': '; '.join(errors)}
        if errors:
            job['error'] = '换头电流后台恢复失败，已停止打印：' + '; '.join(errors)
            if not self.printer.is_shutdown():
                self.printer.invoke_shutdown(job['error'])
        else:
            self.restore_job = None
        if not job['completion'].test():
            job['completion'].complete(not errors)

    def _set(self, name, current):
        # Klipper 按已排队运动的时间安排电流切换，不在运动中途提前降流。
        # 不传 HOLDCURRENT，原驱动的保持电流请求值全程保持不变。
        self.gcode.run_script_from_command(
            'SET_TMC_CURRENT STEPPER=%s CURRENT=%.9f' % (name, current))

    def boost(self):
        if self.saved is None:
            return
        if self.boost_job is not None:
            return
        if self.async_boost and not self.pending:
            try:
                helpers = self._native_restore_helpers(
                    {name: self.target for name in self.steppers}, self.steppers, True)
            except Exception:
                helpers = None
                logging.exception('stc_toolchanger: async boost interface unavailable')
            if helpers:
                self._schedule_boost(helpers)
                return
        for name in self.steppers:
            if name in self.pending:
                continue
            # 先登记恢复项，覆盖“寄存器部分更新后 UART 写入失败”的情况。
            self.pending.add(name)
            self._set(name, self.target)

    def _schedule_boost(self, helpers):
        reactor = self.owner.reactor
        job = {'helpers': helpers, 'saved': dict(self.saved), 'boundary': None,
               'completion': reactor.completion(), 'done': False, 'cancelled': False,
               'stage': 'awaiting_lookahead', 'error': '', 'target': self.target}
        self.boost_job = job
        self.pending.update(self.steppers)
        def boundary_ready(print_time):
            if job['cancelled'] or self.printer.is_shutdown():
                return
            job['boundary'] = print_time
            reactor.register_callback(lambda eventtime: self._background_boost(job))
        try:
            self.printer.lookup_object('toolhead').register_lookahead_callback(boundary_ready)
        except Exception:
            job['cancelled'] = True
            self.boost_job = None
            self.pending.clear()
            # 接口不兼容时仍需在任何机械动作前同步升流。
            for name in self.steppers:
                self.pending.add(name)
                self._set(name, self.target)

    def _background_boost(self, job):
        if job is not self.boost_job or job['cancelled'] or self.printer.is_shutdown():
            return
        started = self.owner.reactor.monotonic()
        error = ''
        job['stage'] = 'verifying'
        try:
            for name in self.steppers:
                if job['cancelled'] or self.printer.is_shutdown():
                    raise self.gcode.error('升流期间打印机停机')
                helper, hold, mcu = job['helpers'][name]
                helper.set_current(job['target'], hold, job['boundary'])
        except Exception as exc:
            error = str(exc)
            # 尽量恢复全部驱动，再停机；未知电流不能进入推入/松夹阶段。
            for name in self.steppers:
                try:
                    helper, hold, mcu = job['helpers'][name]
                    helper.set_current(job['saved'][name], hold, job['boundary'])
                    self.pending.discard(name)
                except Exception:
                    logging.exception('stc_toolchanger: boost failure rollback: %s', name)
        job['done'] = True
        self.last_boost = {'boundary': job['boundary'], 'verify_seconds':
                           self.owner.reactor.monotonic() - started, 'error': error}
        if error:
            job['error'] = '换头升流未确认，已停止：' + error
            if not self.printer.is_shutdown():
                self.printer.invoke_shutdown(job['error'])
        else:
            self.boost_job = None
        if not job['completion'].test():
            job['completion'].complete(not error)
        flow = getattr(self.owner, 'entry_flow', None)
        if flow is not None:
            flow.notify_boost()

    def ensure_boosted(self):
        job = self.boost_job
        if job is None:
            return
        if self.printer.is_shutdown():
            raise self.gcode.error(job['error'] or '打印机停机，升流未确认')
        if job['boundary'] is None:
            self.printer.lookup_object('toolhead').get_last_move_time()
        if not job['completion'].wait():
            raise self.gcode.error(job['error'] or '换头升流未确认')

    def restore(self):
        self.ensure_boosted()
        self._drain_restore()
        if not self.pending:
            return
        errors = []
        # 逐个恢复；一个驱动失败也必须尝试恢复其他驱动。
        for name in self.steppers:
            if name not in self.pending:
                continue
            try:
                self._set(name, self.saved[name])
            except Exception as error:
                logging.exception('stc_toolchanger: restore current failed: %s', name)
                errors.append('%s: %s' % (name, error))
            else:
                self.pending.discard(name)
        if errors:
            message = '换头电流恢复失败，已停止打印：' + '; '.join(errors)
            # 不能让未知电流状态继续打印；没有自动重启或自动清除故障。
            if not self.printer.is_shutdown():
                self.printer.invoke_shutdown(message)
            raise self.gcode.error(message)

    @contextmanager
    def for_toolchange(self, new_tool):
        if (self.target <= 0. or self.saved is not None
                or self.owner.is_changing or new_tool == self.owner.current_tool
                or new_tool < -1 or new_tool >= self.owner.tool_count):
            yield
            return
        self._drain_restore()
        self.drivers = self._resolve(self.target, self.gcode.error)
        eventtime = self.owner.reactor.monotonic()
        saved = {}
        for name, driver in self.drivers.items():
            current = driver.get_status(eventtime).get('run_current')
            if current is None or not math.isfinite(current) or current <= 0.:
                raise self.gcode.error('无法读取 %s 的实际运行电流，已停止换头' % name)
            saved[name] = current
        helpers = self._native_restore_helpers(
            {name: self.target for name in self.steppers}, self.steppers, True)
        if helpers and all(
                helper._calc_current(self.target, hold) == tuple(
                    helper.fields.get_field(field) for field in ('vsense', 'irun', 'ihold'))
                for helper, hold, mcu in helpers.values()):
            yield
            return
        self.saved = saved
        completed = False
        try:
            self.boost()
            yield
            completed = True
        finally:
            # 只有完整抓取成功才异步恢复；卸头、光电失败、温度/机械异常仍同步恢复。
            if completed and new_tool >= 0 and self.owner.current_tool == new_tool:
                self._schedule_restore()
            else:
                self.restore()
            self.saved = None

    def get_status(self, eventtime=None):
        return {'target': self.target, 'steppers': list(self.steppers),
                'active': bool(self.pending),
                'saved_run_current': dict(self.saved or (self.restore_job or {}).get('saved', {})),
                'restore_pending': sorted(self.pending),
                'switch_policy': 'approach_boost_background_restore_v3',
                'async_boost': self.async_boost,
                'async_boost_supported': self.async_boost_supported,
                'approach_accel_cap': self.approach_accel,
                'boost_stage': (self.boost_job or {}).get('stage', 'idle'),
                'last_boost': self.last_boost,
                'async_restore': self.async_restore,
                'async_restore_supported': self.async_supported,
                'restore_stage': (self.restore_job or {}).get('stage', 'idle'),
                'fallback_reason': self.fallback_reason,
                'last_restore': self.last_restore}

    def report(self, gcmd):
        gcmd.respond_info(
            '换头电流: %s | 电机: %s | 状态: %s | 升流: %s | 恢复: %s'
            % ('%.3f A RMS' % self.target if self.target else '关闭',
               ', '.join(self.steppers), '换头电流' if self.pending else '原电流',
               '接近途中确认' if self.async_boost else '开始前确认',
               '退坞后后台确认' if self.async_restore else '同步确认'))

    def cmd_SET_TOOLCHANGE_CURRENT(self, gcmd):
        value = gcmd.get_float('CURRENT', self.target, minval=0.)
        if not math.isfinite(value):
            raise gcmd.error('CURRENT 必须是有限的电流数值')
        if self.saved is not None or self.pending or self.owner.is_changing:
            raise gcmd.error('换头中不能修改换头电流，请等待换头完成')
        async_restore = gcmd.get_int('ASYNC_RESTORE', int(self.async_restore), minval=0, maxval=1)
        async_boost = gcmd.get_int('ASYNC_BOOST', int(self.async_boost), minval=0, maxval=1)
        drivers = self._resolve(value, gcmd.error) if value > 0. else {}
        self.target = value
        self.async_restore = bool(async_restore)
        self.async_boost = bool(async_boost)
        self.drivers = drivers
        self._probe_async_support()
        self.report(gcmd)



class ToolchangeObjectExclusion:
    """对象排除兼容层；不改变选头、停靠路径和共用挤出电机的规则。"""

    def __init__(self, owner, config):
        self.owner = owner
        self.printer = owner.printer
        self.gcode = owner.gcode
        self.cancel_all = config.getboolean('exclude_object_cancel_all', True)
        self.exclude = None
        self.original_exclude = None
        self.suspended = False
        self.protected_changes = 0
        self.cancel_pending = False

    def install(self):
        # ready 时其他配置节已全部加载；未启用 [exclude_object] 时本层不生效。
        self.exclude = self.printer.lookup_object('exclude_object', None)
        if self.exclude is None or self.original_exclude is not None:
            return
        self.original_exclude = self.gcode.register_command('EXCLUDE_OBJECT', None)
        self.gcode.register_command(
            'EXCLUDE_OBJECT', self.cmd_EXCLUDE_OBJECT,
            desc='排除指定模型；完整定义的全部模型都排除后可自动取消打印')
        self.printer.register_event_handler(
            'virtual_sdcard:reset_file', self._reset_file)

    def _reset_file(self):
        self.cancel_pending = False

    def get_status(self, eventtime=None):
        status = self.exclude.get_status(eventtime) if self.exclude else {}
        return {
            'available': self.exclude is not None,
            'cancel_all': self.cancel_all,
            'current_object': status.get('current_object'),
            'excluded_count': len(status.get('excluded_objects', [])),
            'protecting_moves': self.suspended,
            'protected_changes': self.protected_changes,
        }

    @contextmanager
    def allow_toolchange_moves(self):
        exclude = self.exclude
        status = exclude.get_status() if exclude is not None else {}
        name = status.get('current_object')
        if not name or name not in status.get('excluded_objects', []):
            yield
            return

        # 仅在换头期间退出“当前被排除对象”。原生 transform 继续负责
        # 被跳过打印段的 XYZE 补偿，床网和工具偏移也继续正常工作。
        # 不修改 excluded_objects，不伪造“已经换好”的工具状态。
        objects = exclude.objects
        exclude.current_object = None
        self.suspended = True
        self.protected_changes += 1
        try:
            yield
        finally:
            self.suspended = False
            # 失败、暂停时也恢复对象标记；若期间已重置文件或进入其他
            # 对象，则尊重新状态，不能把上一任务的对象复活。
            if exclude.objects is objects and exclude.current_object is None:
                exclude.current_object = name

    def cmd_EXCLUDE_OBJECT(self, gcmd):
        self.original_exclude(gcmd)
        if (not self.cancel_all or self.cancel_pending
                or not self.owner._is_printing()):
            return
        # 查询、恢复排除不触发取消；只有明确排除模型的命令才检查。
        if gcmd.get('RESET', None) is not None:
            return
        if not (gcmd.get('NAME', '') or gcmd.get_int('CURRENT', 0)):
            return
        status = self.exclude.get_status()
        objects = status['objects']
        excluded = set(status['excluded_objects'])
        # 只有完整对象定义才可判断“全部模型”。仅通过 START 动态发现
        # 了第一个对象的文件，可能后面还有未出现的模型，不能提前取消。
        fully_defined = objects and all(
            obj.get('polygon') and obj.get('center') is not None
            for obj in objects)
        if not fully_defined or not all(obj['name'] in excluded for obj in objects):
            return

        self.cancel_pending = True
        self.gcode.respond_info(
            '[对象排除] 全部模型均已排除，执行原有 CANCEL_PRINT 安全收尾。')
        # 必须先撤销对象过滤，再运行原有取消宏；否则取消宏的抬 Z、
        # 停车和退头动作也可能被过滤。本机原有退头/关热/重启规则保留。
        self.exclude._reset_file()
        self.gcode.run_script_from_command('CANCEL_PRINT')



class DockWipe:
    """Dock wiping for selected tools in SD prints, with automatic E handoff."""

    def __init__(self, owner, config):
        self.owner = owner
        self.printer = owner.printer
        self.gcode = owner.gcode
        self.enabled = config.getboolean('dock_wipe_enable', False)
        self.managed_retract = config.getboolean('toolchange_managed_retract', False)
        self.park_retract = config.getfloat('toolchange_retract_len', 2., minval=0., maxval=20.)
        self.park_retract_speed = config.getfloat('toolchange_retract_speed', 30., above=0., maxval=100.)
        if not math.isfinite(self.park_retract) or not math.isfinite(self.park_retract_speed):
            raise config.error('换头回抽参数必须是有限数值')
        selection = config.get('dock_wipe_tools', 'ALL').strip()
        if selection.upper() == 'ALL':
            self.tools = tuple(range(owner.tool_count))
        else:
            try:
                self.tools = tuple(int(tool.strip()) for tool in selection.split(','))
            except ValueError:
                raise config.error('dock_wipe_tools 请填写 ALL 或逗号分隔的热端编号，例如 1,3')
            if len(set(self.tools)) != len(self.tools) or any(not 0 <= tool < owner.tool_count for tool in self.tools):
                raise config.error('dock_wipe_tools 的热端编号重复或超出范围')
        for obsolete in ('dock_wipe_y', 'dock_wipe_dx', 'dock_wipe_confirmed', 'dock_wipe_tool', 'dock_wipe_retract'):
            config.get(obsolete, None)
        self.dy = config.getfloat('dock_wipe_dy', 0., minval=0.)
        self.cycles = config.getint('dock_wipe_cycles', 1, minval=1, maxval=5)
        self.return_offset = config.getfloat('dock_wipe_return_offset', 0., minval=0.)
        self.purge = config.getfloat('dock_wipe_purge', 4., above=0., maxval=20.)
        self.purge_speed = config.getfloat('dock_wipe_purge_speed', 2.5, above=0., maxval=20.)
        self.purge_fast_len = config.getfloat('dock_wipe_purge_fast_len', 0., minval=0., below=self.purge)
        self.purge_fast_speed = config.getfloat('dock_wipe_purge_fast_speed', 4.5, above=0., maxval=20.)
        self.park_recover_speed = config.getfloat('dock_wipe_park_recover_speed', 5., above=0., maxval=30.)
        self.retract_speed = config.getfloat('dock_wipe_retract_speed', 25., above=0., maxval=100.)
        self.recover_speed = config.getfloat('dock_wipe_recover_speed', 12., above=0., maxval=100.)
        self.retreat_speed = config.getfloat('dock_wipe_retreat_speed', 20., above=0., maxval=150.)
        self.wipe_speed = config.getfloat('dock_wipe_speed', 30., above=0., maxval=250.)
        self.accel = config.getfloat('dock_wipe_accel', 1500., above=0., maxval=10000.)
        self.cool_ms = config.getint('dock_wipe_cool_ms', 700, minval=0, maxval=5000)
        self.fan_speed = config.getfloat('dock_wipe_fan_speed', .8, minval=0., maxval=1.)
        self.purge_fan_speed = config.getfloat('dock_wipe_purge_fan_speed', 0., minval=0., maxval=1.)
        self.fan_name = config.get('dock_wipe_fan', 'fan')
        self.min_temp = config.getfloat('dock_wipe_min_temp', 170., above=0.)
        self.reset()
        self.cycles_done = 0
        self.gcode.register_command('DOCK_WIPE_PREFLIGHT', self.cmd_PREFLIGHT, desc='验证当前无塔文件和已选擦嘴坞的路径')
        self.gcode.register_command('DOCK_WIPE_CHECK', self.cmd_CHECK, desc='仅验证擦嘴参数和轴限位')
        self.gcode.register_command('DOCK_WIPE_ARM', self.cmd_ARM, desc='仅由SD文件启用本次擦嘴')
        self.gcode.register_command('DOCK_WIPE_RECOVER', self.cmd_RECOVER, desc='在模型起印点补回擦嘴回抽')
        self.gcode.register_command('TOOLCHANGE_START_HANDOFF', self.cmd_START_HANDOFF, desc='记录初始划线末端的回抽，续打时自动回补')
        self.gcode.register_command('DOCK_WIPE_OFF', self.cmd_OFF, desc='结束本次擦嘴会话')
        self.printer.register_event_handler('virtual_sdcard:reset_file', self.reset)
        self.printer.register_event_handler('klippy:shutdown', self.reset)

    def reset(self, *args):
        self.file = None
        self.checked_file = None
        self.pending = None
        self.retreat_tool = None
        self.start_handoff = False
        self.travel_debt = 0.
        self.parked = {}
        self.last_extrusion = {}
        self.in_recover = False
        self.failed = False

    def status(self):
        return dict(enabled=self.enabled, managed_retract=self.managed_retract,
                    armed=self.file is not None and self.owner._is_printing(),
                    tools=list(self.tools), all_tools=self.enabled and len(self.tools) == self.owner.tool_count,
                    pending_retract=self.pending, parked_retract=dict(self.parked), failed=self.failed,
                    purge_at='dock_bottom', wipe_axis='Y', wipe_dy=self.dy, strokes=self.cycles,
                    automatic_handoff=True, cycles_done=self.cycles_done)

    def install(self):
        if not (self.enabled or self.managed_retract):
            return
        self.sd = self.printer.lookup_object('virtual_sdcard')
        self.gm = self.printer.lookup_object('gcode_move')
        self.th = self.printer.lookup_object('toolhead')
        # ArcSupport calls cmd_G1 directly; ordinary moves use the registry.
        def wrap(handler):
            return lambda gcmd: self._move(handler, gcmd)
        self.gm.cmd_G1 = wrap(self.gm.cmd_G1)
        for name in ('G0', 'G1'):
            handler = self.gcode.register_command(name, None)
            self.gcode.register_command(name, wrap(handler))

    def _is_excluded(self):
        exclude = self.owner.object_exclusion.exclude
        if exclude is None:
            return False
        s = exclude.get_status()
        return s.get('current_object') in s.get('excluded_objects', [])

    def _move(self, handler, gcmd):
        tool = self.owner.current_tool
        if (not self.file or tool < 0 or self.owner.is_changing or self.in_recover
                or not self.sd.is_cmd_from_sd() or not (self.managed_retract or tool in self.tools)):
            return handler(gcmd)
        params = gcmd.get_command_parameters()
        if 'E' not in params:
            return handler(gcmd)
        if self.gm.allow_absolute_extrude:
            raise self._error('插件回补需要切片器使用相对E（M83）')
        amount = gcmd.get_float('E')
        if not math.isfinite(amount):
            raise self._error('送丝量无效')
        xy = 'X' in params or 'Y' in params
        pending = self.pending is not None
        if pending and self._is_excluded():
            return handler(gcmd)
        handoff_debt = None
        if pending and amount > 0 and xy:
            if not self.start_handoff and self.travel_debt > .0001:
                raise self._error('切片尚有未配对的空驶回抽，不能开始第一段模型')
            self.cmd_RECOVER(gcmd)
            pending = False
        elif pending and (self.start_handoff or amount > 0):
            factor = self.gm.extrude_factor
            if not math.isfinite(factor) or factor <= 0:
                raise self._error('当前送丝倍率无效')
            if self.start_handoff:
                # Only slicer retraction beyond the held line-tail retract needs to move E.
                handoff_debt = max(0., self.travel_debt - amount * factor)
                previous_extra = max(0., self.travel_debt - self.pending)
                next_extra = max(0., handoff_debt - self.pending)
                keep = (previous_extra - next_extra) / factor
            else:
                keep = min(amount, self.travel_debt / factor)
            if abs(keep - amount) > 1.e-9:
                args = dict(params, E='%.9f' % keep)
                gcmd = self.gcode.create_gcode_command('G1', gcmd.get_commandline(), args)
        old = self.th.get_position()
        result = handler(gcmd)
        new = self.th.get_position()
        if handoff_debt is not None:
            self.travel_debt = handoff_debt
        elif pending:
            self.travel_debt = max(0., self.travel_debt + old[3] - new[3])
        if xy and amount > 0 and new[3] > old[3] and new[:2] != old[:2]:
            self.last_extrusion[tool] = new[3]
        return result

    def _error(self, text):
        return self.gcode.error('[坞内擦嘴] ' + text)

    def _send(self, command):
        self.gcode.run_script_from_command(command)

    def _status(self, name):
        return self.printer.lookup_object(name).get_status(self.owner.reactor.monotonic())

    def _sd_file(self):
        sd = self.printer.lookup_object('virtual_sdcard', None)
        if sd is None or not sd.is_cmd_from_sd() or not self.owner._is_printing():
            raise self._error('此动作只允许由正在执行的虚拟SD测试文件调用')
        filename = sd.get_status(self.owner.reactor.monotonic()).get('file_path')
        if not filename or self._status('pause_resume')['is_paused']:
            raise self._error('没有有效的SD文件，或打印已暂停')
        return filename

    def _session(self):
        if self.file is None or self._sd_file() != self.file or self.failed:
            raise self._error('擦嘴未启用或本轮已中止')

    def _fan(self):
        if self.fan_speed == 0 and self.purge_fan_speed == 0:
            return None
        if self.fan_name != 'fan' and not self.fan_name.startswith('fan_generic '):
            raise self._error('吹料只能使用模型风扇或 fan_generic')
        wrapper = self.printer.lookup_object(self.fan_name, None)
        fan = getattr(wrapper, 'fan', None)
        if fan is None or not hasattr(fan, 'set_speed_from_command') or not 0 < fan.max_power <= 1:
            raise self._error('未找到可调速的吹料风扇')
        return fan

    def _bounds(self, points):
        st = self._status('toolhead')
        for x, y in points:
            if not (math.isfinite(x) and math.isfinite(y) and
                    st['axis_minimum'][0] <= x <= st['axis_maximum'][0] and
                    st['axis_minimum'][1] <= y <= st['axis_maximum'][1]):
                raise self._error('擦嘴路径超出XY行程')

    def _plan(self, tool):
        o = self.owner
        if tool not in o.docks:
            raise self._error('找不到该热端的实际坞坐标')
        if not all(math.isfinite(value) for value in (self.dy, self.return_offset, self.purge, self.purge_speed,
                  self.purge_fast_len, self.purge_fast_speed, self.park_recover_speed, o.pickup_retract_len,
                  self.retract_speed, self.recover_speed, self.retreat_speed, self.wipe_speed, self.accel,
                  self.min_temp, self.fan_speed, self.purge_fan_speed,
                  o.dock_safe_y, o.dock_dodge_y, o.dock_shift_x)):
            raise self._error('参数含非有限数值')
        dock = o.docks[tool]
        x, y = dock['x'], dock['y']
        exit_y = y + o.dock_safe_y
        direction = 1. if o.dock_safe_y > 0 else -1.
        end_y = y + direction * self.dy
        # Check the coordinates that G-code will actually send after rounding.
        purge_y, end_y, exit_y = [round(value, 3) for value in (y, end_y, exit_y)]
        if self.dy < .1 or not 0 < direction * (end_y - purge_y) <= direction * (exit_y - purge_y):
            raise self._error('请填写从坞底沿Y向外的实测擦嘴行程，终点不得越过原安全出口')
        points = [(x, purge_y), (x, end_y), (x, exit_y)]
        return_y = None
        if self.cycles > 1:
            return_y = round(y + direction * self.return_offset, 3)
            if self.return_offset < .1 or not 0 < direction * (return_y - purge_y) < direction * (end_y - purge_y):
                raise self._error('多次擦嘴时须设实测返程点，位于坞底与向外擦嘴终点之间')
            points.append((x, return_y))
        o._validate_dock_path(tool, dock)
        self._bounds(points)
        self._fan()
        extruder = self.printer.lookup_object('extruder')
        if o.pickup_retract_len > 3.:
            raise self._error('擦嘴模式的出坞回抽 pickup_retract_len 不能超过3 mm')
        if max(self.purge, o.pickup_retract_len, self.parked.get(tool, 0.)) > extruder.max_e_dist:
            raise self._error('排料或回抽超过最大单次E行程')
        return x, purge_y, end_y, exit_y, return_y

    def cmd_CHECK(self, gcmd):
        tool = gcmd.get_int('T', minval=0, maxval=self.owner.tool_count - 1)
        x, y, end_y, exit_y, return_y = self._plan(tool)
        detail = '，返程Y%.3f' % return_y if return_y is not None else ''
        gcmd.respond_info('[坞内擦嘴] T%d 坞底排料(%.3f, %.3f)，向外擦至Y%.3f共%d次%s，出口Y%.3f'
                          % (tool, x, y, end_y, self.cycles, detail, exit_y))

    def cmd_PREFLIGHT(self, gcmd):
        if not (self.enabled or self.managed_retract):
            return
        filename = self._sd_file()
        tower = re.compile(rb'^\s*;\s*(?:(?:TYPE|FEATURE)\s*:\s*(?:prime|wipe|purge)\s*tower\b|WIPE_TOWER_START\b|enable_(?:prime|wipe)_tower\s*=\s*(?:1|true)\b)', re.I)
        legacy = re.compile(rb'^\s*(?:M82|G10|G11|DOCK_WIPE_(?:MARK_PARK|SAVE_PARK|RECOVER))\b', re.I)
        slicer_retract = re.compile(rb'^\s*;\s*((?:filament_)?retract_(?:length|restart_extra)_toolchange)\s*=\s*(.*?)\s*$', re.I)
        reactor = self.owner.reactor
        next_yield = reactor.monotonic() + .020
        try:
            with open(filename, 'rb') as stream:
                for block in iter(lambda: stream.readlines(64 * 1024), []):
                    for line in block:
                        line = line.lstrip()
                        if line.startswith(b';'):
                            if self.enabled and tower.match(line):
                                raise self._error('无塔模式开启，请在切片中关闭擦料塔并重新切片')
                            match = slicer_retract.match(line) if self.managed_retract else None
                            if not match:
                                continue
                            try:
                                values = [float(value) for value in re.split(rb'[,;]', match[2])
                                          if value.strip().lower() not in (b'', b'nil')]
                            except ValueError:
                                raise self._error('无法读取切片的换头回抽参数，请检查耗材覆盖设置')
                            if any(values):
                                raise self._error('插件接管换头回抽，请将切片的换头回抽长度和额外回填均设为0后重新切片')
                        elif line[:3].upper() in (b'M82', b'G10', b'G11', b'DOC') and legacy.match(line):
                            raise self._error('请选择相对E，关闭固件回抽并移除旧擦嘴后处理后重新切片')
                    now = reactor.monotonic()
                    if now >= next_yield:
                        # Keep MCU clock sync and web requests responsive during large SD scans.
                        reactor.pause(now + .001)
                        if self.printer.is_shutdown() or self._sd_file() != filename:
                            raise self._error('检查切片时打印已停止或文件已更换')
                        next_yield = reactor.monotonic() + .020
        except OSError as error:
            raise self._error('无法检查当前SD文件：%s' % error)
        if self.enabled:
            for tool in self.tools:
                self._plan(tool)
        if self.managed_retract:
            maximum = self.printer.lookup_object('extruder').max_e_dist
            if self.park_retract + self.owner.pickup_retract_len > maximum:
                raise self._error('换头回抽与普通头出坞回抽的合计超过最大单次E行程')
        self.checked_file = filename

    def cmd_ARM(self, gcmd):
        if not (self.enabled or self.managed_retract):
            return
        filename = self._sd_file()
        if filename != self.checked_file or self.file or self.owner.current_tool != -1 or self.owner.is_changing:
            raise self._error('只能在切片检查和归零完成、实际空载时启用')
        self._check_motion()
        self.file = filename
        self.cycles_done = 0

    def cmd_OFF(self, gcmd):
        self._session()
        if self.pending is not None or self.owner.is_changing:
            raise self._error('还有回抽待回补或换头未结束')
        self.reset()

    def applies(self, tool):
        return self.enabled and self.file is not None and tool in self.tools and self.owner._is_printing()

    def manages(self):
        return self.managed_retract and self.file is not None

    def before_change(self, new_tool):
        if self.file and not self.owner._is_printing():
            self.reset()
        old = self.owner.current_tool
        if self.file is None or old == new_tool:
            return
        if new_tool >= 0:
            self._session()
            if self.pending is not None and not self.start_handoff:
                raise self._error('上一轮擦嘴回抽尚未补回')
        self.retreat_tool = None
        if not self.managed_retract and old in self.last_extrusion and self.pending is None:
            e = self.th.get_position()[3]
            if not math.isfinite(e):
                raise self._error('当前送丝位置无效')
            debt = max(0., self.last_extrusion.pop(old) - e)
            limit = min(20., self.printer.lookup_object('extruder').max_e_dist)
            if debt > limit + 1.e-6:
                raise self._error('停靠净回抽过大，请核对切片E模式')
            self.parked[old] = min(debt, limit)

    def park_for_change(self, old, new):
        if (not self.manages() or old not in self.last_extrusion
                or (self.pending is not None and not self.start_handoff)):
            return
        e = self.th.get_position()[3]
        if not math.isfinite(e):
            raise self._error('当前送丝位置无效')
        debt = max(0., self.last_extrusion[old] - e)
        target = max(debt, self.park_retract) if new >= 0 else debt
        maximum = self.printer.lookup_object('extruder').max_e_dist
        pickup = 0. if self.applies(old) else self.owner.pickup_retract_len
        if target > 20. + 1.e-6 or target + pickup > maximum:
            raise self._error('停靠净回抽过大，请核对切片E模式')
        if target - debt > 1.e-6:
            self._isolated_e(debt - target, self.park_retract_speed, cooling=True)
        self.parked[old] = target
        if self.start_handoff:
            self.pending = target
            self.travel_debt = 0.

    def finish_release(self, tool):
        self.last_extrusion.pop(tool, None)
        if self.start_handoff:
            self.pending = None
            self.start_handoff = False
            self.travel_debt = 0.

    def retract_ordinary_pickup(self, tool):
        self._isolated_e(-self.owner.pickup_retract_len, self.owner.swap_retract_spd / 60., tool=tool)

    def _record_retreat(self, tool):
        # Queued moves are executed in order. Record the physical destination
        # of the retreat before arming recovery; no separate wait is needed.
        x, y = self.th.get_position()[:2]
        dock = self.owner.docks[tool]
        safe_y = self.owner.dock_safe_y
        direction = 1. if safe_y > 0. else -1.
        if (safe_y == 0. or not all(math.isfinite(v) for v in (x,y,safe_y))
                or abs(x-dock['x']) > .005
                or (y-dock['y']-safe_y)*direction < -.005):
            raise self._error('退坞路线未到出口，不能登记回补')
        self.retreat_tool = tool

    def queue_ordinary_recovery(self, tool):
        self._record_retreat(tool)
        self.pending = self.parked.pop(tool, 0.) + self.owner.pickup_retract_len
        self.travel_debt = 0.

    def _check_motion(self):
        if not set('xyz').issubset(self._status('toolhead')['homed_axes']):
            raise self._error('需完成XYZ归零')
        gm = self._status('gcode_move')
        if (not gm['absolute_coordinates'] or
                any(abs(gm['position'][i] - gm['gcode_position'][i] - gm['homing_origin'][i]) > .001
                    for i in range(3))):
            raise self._error('需要G90和无额外G92 XYZ平移的坐标系')
        return gm

    def prepare_pickup(self, tool):
        if not self.applies(tool):
            return None
        self._session()
        self._check_motion()
        return self._plan(tool)

    def _require_hot(self, ready=False, tool=None, cooling=False):
        o = self.owner
        if tool is None:
            tool = o.current_tool
        if tool < 0:
            raise self._error('空载不能送丝')
        name = 'extruder' if tool == 0 else 'extruder%d' % tool
        heater = self.printer.lookup_object(name).get_heater()
        temp, target = heater.get_temp(o.reactor.monotonic())
        minimum = max(self.min_temp, heater.min_extrude_temp)
        required = max(minimum, target - 2.) if ready else minimum
        th = self.printer.lookup_object('toolhead')
        if (th.get_extruder() is not self.printer.lookup_object('extruder') or
                not math.isfinite(temp) or not math.isfinite(target) or (not cooling and target < minimum) or
                not heater.can_extrude or temp < required):
            raise self._error('当前挂载头温度或共享E电机状态不符合送丝条件')

    def _e(self, amount, speed, tool=None, cooling=False):
        if amount:
            self._require_hot(tool=tool, cooling=cooling)
            self._send('G1 E%.6f F%.2f' % (amount, speed * 60.))

    def _isolated_e(self, amount, speed, tool=None, cooling=False):
        if not amount:
            return
        self._send('SAVE_GCODE_STATE NAME=toolchange_e')
        try:
            self._send('M83')
            self._send('M220 S100')
            self._send('M221 S100')
            self._e(amount, speed, tool=tool, cooling=cooling)
        finally:
            self._send('RESTORE_GCODE_STATE NAME=toolchange_e MOVE=0')

    def _move_y(self, y, speed):
        self._send('G0 Y%.3f F%.0f' % (y, speed * 60.))

    def clean(self, plan):
        _, _, end_y, exit_y, return_y = plan
        o = self.owner
        fan = self._fan()
        fan_before = None
        try:
            self._session()
            self._require_hot(ready=True)
            if fan:
                fan_before = fan.get_status(o.reactor.monotonic())['speed'] / fan.max_power
                if not math.isfinite(fan_before) or not 0 <= fan_before <= 1:
                    raise self._error('原风扇速度无法安全恢复')
                fan.set_speed_from_command(self.purge_fan_speed)
            self._send('M83')
            self._send('M220 S100')
            self._send('M221 S100')
            self._send('SET_VELOCITY_LIMIT ACCEL=%.1f' % self.accel)
            # The parked retract belongs to this head, not the one just released.
            self._e(self.parked.pop(o.current_tool, 0.), self.park_recover_speed)
            self._e(self.purge_fast_len, self.purge_fast_speed)
            self._e(self.purge - self.purge_fast_len, self.purge_speed)
            self._e(-o.pickup_retract_len, self.retract_speed)
            # Submit the E reversal before dwell and subsequent model planning can delay it.
            self.th.flush_step_generation()
            if fan:
                fan.set_speed_from_command(self.fan_speed)
            if self.cool_ms:
                self._send('G4 P%d' % self.cool_ms)
            for stroke in range(self.cycles):
                self._move_y(end_y, self.wipe_speed)
                if stroke + 1 < self.cycles:
                    self._move_y(return_y, self.wipe_speed)
            if end_y != exit_y:
                self._move_y(exit_y, self.retreat_speed)
            self._record_retreat(o.current_tool)
            self.pending = o.pickup_retract_len
            self.travel_debt = 0.
            self.cycles_done += 1
        except Exception:
            self.failed = True
            raise
        finally:
            if fan and fan_before is not None:
                try:
                    fan.set_speed_from_command(fan_before)
                except Exception:
                    self.failed = True
                    raise

    def cmd_START_HANDOFF(self, gcmd):
        self._session()
        tool = self.owner.current_tool
        gm = self._check_motion()
        if (not self.managed_retract or tool not in self.last_extrusion or self.pending is not None
                or self.owner.is_changing or gm['absolute_extrude']):
            raise self._error('只有划线末端的相对E回抽可以登记为起印回补')
        if self.retreat_tool != tool:
            raise self._error('当前热端还没有退坞记录，不能登记回补')
        retract = self.last_extrusion[tool] - self.th.get_position()[3]
        if not math.isfinite(retract) or not 0. < retract <= self.th.get_extruder().max_e_dist:
            raise self._error('未找到有效的划线末端回抽')
        self.pending = retract
        self.start_handoff = True
        self.travel_debt = 0.

    def cmd_RECOVER(self, gcmd):
        self._session()
        gm = self._check_motion()
        tool = self.owner.current_tool
        if (self.pending is None or tool < 0 or self.owner.is_changing or gm['absolute_extrude']
                or not (self.managed_retract or tool in self.tools)):
            raise self._error('只有已回到模型起点的M83模式可以回补一次')
        if self.retreat_tool != tool:
            raise self._error('当前热端还没有退坞记录，不能回补')
        direction, entry_y, left, right = self.owner._dock_row_envelope()
        x,y = gm['position'][:2]
        if (y-entry_y)*direction <= 0. and left <= x <= right:
            raise self._error('喷嘴当前位置仍在停靠坞范围内，不能回补')
        if self._is_excluded():
            raise self._error('当前对象已排除，不能消耗回补记录')
        amount = max(self.pending, self.travel_debt) if self.start_handoff else self.pending
        self.in_recover = True
        try:
            self._isolated_e(amount, self.recover_speed)
        finally:
            self.in_recover = False
        self.pending = None
        self.start_handoff = False
        self.travel_debt = 0.




class _PlanningHeater:
    """仅在同步check_move调用期间替代温度标志，实际加热器对象不变。"""
    def __init__(self, original):
        self.original=original
        self.can_extrude=True
    def __getattr__(self,name):return getattr(self.original,name)



class SharedHotendGuard:
    def __init__(self,config,toolchanger):
        self.printer=config.get_printer()
        self.gcode=self.printer.lookup_object('gcode')
        self.minimum=config.getfloat('shared_min_extrude_temp',180.,above=0.)
        self.allow_empty_manual_feed=config.getboolean('allow_empty_manual_feed',False)
        self.tc=toolchanger
        self.root=self.original_check=self.original_status=None
        self.pickup_tool=None
        self.in_check=False
        self.printer.register_event_handler('klippy:connect',self._connect)
        self.gcode.register_command('GET_SHARED_HOTEND_GUARD',self.cmd_STATUS,
                                   desc='查询共享E低温保护：按挂载热端判断，不运动')

    def _connect(self):
        self.root=self.printer.lookup_object('extruder')
        check=self.root.check_move
        # The substitution is deliberately limited to the established native
        # synchronous thermal gate. Unknown replacement implementations stop
        # configuration loading rather than silently bypass another plugin.
        try:source=inspect.getsource(check)
        except (OSError,TypeError):source=''
        if inspect.iscoroutinefunction(check) or 'self.heater.can_extrude' not in source:
            raise self.printer.config_error('共享E温控适配不认识当前extruder.check_move；需人工合并，未绕过保护')
        if not hasattr(self.root,'heater'):
            raise self.printer.config_error('共享E温控适配要求原生extruder.heater接口')
        self.original_check=check
        self.original_status=self.root.get_status
        pickup=self.tc._pickup_tool
        def guarded_pickup(tool):
            if self.pickup_tool is not None:raise self.printer.command_error('共享E抓取温控上下文重复')
            self.pickup_tool=tool
            try:return pickup(tool)
            finally:self.pickup_tool=None
        # The core performs its 0.8mm pickup retract before current_tool is
        # committed. Track only that narrow planning phase, not the whole swap.
        self.tc._pickup_tool=guarded_pickup
        self.root.check_move=self._check_move
        self.root.get_status=self._extruder_status
        # T1–T3 are heater objects with no stepper on this machine. Activating
        # them via Fluidd would send E moves to an unattached motion queue.
        self.gcode.register_command('ACTIVATE_EXTRUDER',None)
        self.gcode.register_command('ACTIVATE_EXTRUDER',self._activate_extruder,
                                   desc='共享E仅允许激活共用电机 extruder')

    def _activate_extruder(self,gcmd):
        if gcmd.get('EXTRUDER')!='extruder':
            raise gcmd.error('本机共用一个挤出电机。请用 T0–T3 换热端，在温度栏单独控制加热。')
        self.root.cmd_ACTIVATE_EXTRUDER(gcmd)

    def _empty_feed_allowed(self):
        if (self.root is None or not self.allow_empty_manual_feed or self.tc is None
                or self.tc.current_tool != -1 or self.pickup_tool is not None
                or self.tc.is_changing):
            return False
        if self.printer.lookup_object('toolhead').get_extruder() is not self.root:
            return False
        stats=self.printer.lookup_object('print_stats',None)
        sd=self.printer.lookup_object('virtual_sdcard',None)
        pause=self.printer.lookup_object('pause_resume',None)
        if stats is None or sd is None or pause is None:
            return False
        return (stats.state in ('standby','complete','cancelled')
                and not sd.is_active() and not pause.is_paused)

    def _selected(self,eventtime):
        if self.tc is None or self.root is None:return -1,False,0.,self.minimum,'未连接'
        tool=self.pickup_tool if self.pickup_tool is not None else self.tc.current_tool
        if not isinstance(tool,int) or not 0<=tool<self.tc.tool_count:
            return -1,False,0.,self.minimum,'空载或工具状态无效'
        if self.printer.lookup_object('toolhead').get_extruder() is not self.root:
            return tool,False,0.,self.minimum,'活动挤出机不是extruder；共享E配置不应ACTIVATE_EXTRUDER'
        allowed,temp,threshold=self.extrusion_allowed(tool,eventtime)
        return tool,allowed,temp,threshold,'' if allowed else '当前热端未达到最低挤出温度'

    def extrusion_allowed(self,tool,eventtime):
        """指定热端当前能否驱动共用挤出电机 (与 _check_move 同一门槛), 供插件在
        规划自己的 E 移动前预判: 返回 (allowed, 当前温度, 最低温度), 不抛错."""
        try:
            name='extruder' if tool==0 else 'extruder%d'%tool
            heater=self.printer.lookup_object(name).get_heater()
            temp,target=heater.get_temp(eventtime)
            native_minimum=heater.min_extrude_temp
            threshold=max(self.minimum,native_minimum)
            if not all(math.isfinite(v) for v in [temp,target,native_minimum,threshold]):
                return False,temp,threshold
            return bool(heater.can_extrude and temp>=threshold),temp,threshold
        except Exception as error:
            logging.exception("stc_toolchanger: 读取 T%d 挤出温度失败: %s",tool,error)
            return False,float('nan'),self.minimum

    def _check_move(self,move,*args,**kwargs):
        if self.in_check:raise self.printer.command_error('共享E温控校验递归，停止挤出')
        tool,allowed,temp,threshold,reason=self._selected(self.printer.get_reactor().monotonic())
        if not allowed and self._empty_feed_allowed():
            allowed=(len(move.axes_d)==4 and not any(move.axes_d[:3])
                     and math.isfinite(move.axes_d[3]))
            if not allowed:
                reason='空载手动穿丝只允许单独移动 E 轴'
        if not allowed:
            raise self.printer.command_error('共享E禁止挤出/回抽：%s；T%d 当前%.1f℃，最低%.1f℃'%(reason,tool,temp,threshold))
        saved=self.root.heater
        self.root.heater=_PlanningHeater(saved)
        self.in_check=True
        try:
            # Preserve native cross-section, distance, velocity and acceleration
            # checks. No pause/yield, heater command, tool selection or offset.
            return self.original_check(move,*args,**kwargs)
        finally:
            self.root.heater=saved
            self.in_check=False

    def _extruder_status(self,eventtime):
        status=dict(self.original_status(eventtime))
        # Temperature/target still describe T0. Only the shared motor's feed
        # availability follows the mounted hotend, so frontend buttons work.
        status['can_extrude']=self._selected(eventtime)[1] or self._empty_feed_allowed()
        return status

    def get_status(self,eventtime):
        try:t,ok,temp,threshold,reason=self._selected(eventtime)
        except Exception as e:t,ok,temp,threshold,reason=-1,False,0.,self.minimum,str(e)
        empty_feed=self._empty_feed_allowed()
        return {'tool':t,'can_extrude':ok or empty_feed,'temperature':temp,'minimum':threshold,
                'empty_manual_feed':empty_feed,
                'pickup_planning':self.pickup_tool is not None,
                'reason':'' if empty_feed else reason,
                'policy':'shared_E_selected_hotend_v1'}

    def cmd_STATUS(self,gcmd):
        s=self.get_status(self.printer.get_reactor().monotonic())
        if s['empty_manual_feed']:
            gcmd.respond_info('[共享E温控] 空载待机，可手动送丝/退丝。')
            return
        gcmd.respond_info('[共享E温控] T%d 当前%.1f℃/最低%.1f℃ 可挤出:%s %s'%(
            s['tool'],s['temperature'],s['minimum'],s['can_extrude'],s['reason']))



class DockEntryFlow:
    """Bounded approach only; no dock push/arm action before this gate returns True."""

    def __init__(self, owner, config, pin):
        self.owner = owner
        self.printer = owner.printer
        self.reactor = owner.reactor
        self.pin = pin
        self.enabled = config.getboolean('dock_continuous_check', False)
        if self.enabled and not pin:
            raise config.error('入口连续模式必须配置dock_arrive_pin')
        self.buffer = config.getfloat('dock_check_buffer_y', 3., above=0.)
        self.reserve = config.getfloat('dock_continuous_reserve_y', .5, above=0.)
        self.approach_distance = config.getfloat('dock_check_approach_y', 3., above=0.)
        self.approach_feed = config.getfloat('dock_check_approach_feed', 6000., above=0.)
        self.buffer_feed = config.getfloat('dock_check_buffer_feed', 600., above=0.)
        if (not all(math.isfinite(v) for v in [self.buffer,self.reserve,self.approach_distance,
                                               self.approach_feed,self.buffer_feed])
                or not 0 < self.reserve < self.buffer):
            raise config.error('入口缓冲/保留段必须有限，且0<保留段<缓冲段')
        if self.enabled:
            self._validate_geometry(config.error)
        self.mcu = None
        self.gate = None
        self.last = None
        self.printer.register_event_handler('klippy:shutdown', self._shutdown)
        self.owner.gcode.register_command(
            'DOCK_CONTINUOUS', self.cmd_DOCK_CONTINUOUS,
            desc='DOCK_CONTINUOUS ENABLE=0/1；关闭仅恢复入口停车检查，不关闭光电保护')

    def cmd_DOCK_CONTINUOUS(self, gcmd):
        if self.owner.is_changing or self.gate is not None:
            raise gcmd.error('换头中不能切换入口检查模式')
        enable = bool(gcmd.get_int('ENABLE', int(self.enabled), minval=0, maxval=1))
        if enable and (not self.pin or not self.owner.dock_arrive_configured):
            raise gcmd.error('没有有效入口光电，不能开启连续模式')
        if enable:
            self._validate_geometry(gcmd.error)
        previous = self.enabled
        try:
            self.enabled = enable
            self.handle_connect()
        except Exception:
            self.enabled = previous
            raise
        gcmd.respond_info('入口检查：%s；光电确认仍在推入/松夹之前'
                          % ('限距缓冲连续检查' if enable else '原停车检查'))

    def _validate_geometry(self, error):
        if (self.buffer >= abs(self.owner.dock_safe_y-self.owner.dock_dodge_y)
                or self.buffer >= abs(self.owner.dock_safe_y)):
            raise error('入口缓冲必须在避让位外，且小于入口到底座的距离')

    def handle_connect(self):
        if self.enabled and self.pin:
            ppins = self.printer.lookup_object('pins')
            # parse_pin只解析归属，不重复申请已被buttons占用的引脚。
            self.mcu = ppins.parse_pin(self.pin, can_invert=True, can_pullup=True)['chip']
            if not callable(getattr(self.mcu, 'estimated_print_time', None)):
                raise self.printer.config_error('入口连续检查需要原生MCU时间接口')

    def _shutdown(self, *args):
        job = self.gate
        if job and not job['completion'].test():
            job['completion'].complete(False)

    def get_status(self):
        return {'enabled': self.enabled, 'buffer_y': self.buffer,
                'reserve_y': self.reserve, 'buffer_feed': self.buffer_feed,
                'active': self.gate is not None, 'last_result': self.last,
                'signal_level': bool(self.owner.dock_arrive_state),
                'policy': 'fresh_edge_buffer_gate_v1'}

    def signal(self, eventtime, state, previous):
        job = self.gate
        if not job or not math.isfinite(eventtime) or eventtime < job['armed']:
            return
        if state and not previous:
            pt = self.mcu.estimated_print_time(eventtime)
            if math.isfinite(pt):
                job['edges'].append((eventtime, pt))
                job['edges'] = job['edges'][-8:]
            if self.owner.verify_settle_ms:
                self.reactor.register_callback(
                    lambda now: self._maybe_complete(job),
                    eventtime + self.owner.verify_settle_ms/1000.)
        if not state:
            job['last_low'] = eventtime
        self._maybe_complete(job)

    def notify_boost(self):
        if self.gate:
            self._maybe_complete(self.gate)

    def _maybe_complete(self, job):
        if job is not self.gate or self.printer.is_shutdown() or job['start'] is None:
            return
        settle = self.owner.verify_settle_ms/1000.
        now = self.reactor.monotonic()
        for wall, pt in job['edges']:
            if pt < job['start']:
                continue
            if job['end'] is not None and pt > job['end'] + self.owner.verify_timeout_ms/1000.:
                continue
            if settle and (not self.owner.dock_arrive_state or wall < job['last_low'] or now-wall < settle):
                continue
            job['light_ok'] = True
            job['signal_time'] = pt
            break
        if (job['light_ok'] and self.owner.motor_current.boost_job is None
                and not job['completion'].test()):
            job['completion'].complete(True)

    def approach(self, tool):
        o = self.owner
        if not self.enabled or not o.enable_dock_check or not o.dock_arrive_configured:
            return None
        th = self.printer.lookup_object('toolhead')
        mq = getattr(th, 'motion_queuing', None)
        needed = [(th,'register_lookahead_callback'),(th,'_process_lookahead'),
                  (getattr(th,'lookahead',None),'get_last'),(mq,'drip_update_time'),
                  (mq,'check_drip_timing'),(mq,'get_kin_flush_delay')]
        if (self.mcu is None or any(not callable(getattr(obj,name,None)) for obj,name in needed)
                or any(not hasattr(mq,name) for name in
                       ['last_flush_time','last_step_gen_time','drip_start_times','flush_timer'])
                or mq.check_drip_timing() is not None):
            self.last = {'tool':tool,'mode':'legacy','reason':'原生低提前量接口不可用'}
            return None
        dock = o.docks[tool]
        x, y = dock['x'], dock['y'] + o.dock_safe_y
        sign = 1. if o.dock_safe_y > 0 else -1.
        p = self.printer.lookup_object('gcode_move').get_status(self.reactor.monotonic())['gcode_position']
        distance = (p[1]-y)*sign
        if distance <= self.approach_distance:
            self.last = {'tool':tool,'mode':'legacy','reason':'从坞内或距离入口过近，保留原停车检查'}
            return None  # 从坞内/过近位置接近时沿用原停车检查，不猜测路径。
        ratio = self.approach_distance/distance
        near = (x + (p[0]-x)*ratio, y + sign*self.approach_distance)
        prefix = y-sign*(self.buffer-self.reserve)
        stop = y-sign*self.buffer
        factor = self.printer.lookup_object('gcode_move').get_status(
            self.reactor.monotonic()).get('speed_factor', 1.)
        if not math.isfinite(factor) or factor<=0:
            raise o.gcode.error('速度倍率无效，未开始入口连续路径')
        # 为低提前量传输、输入整形扫描及信号上报留窗口；该速度是上限。
        # 原生分段最多提前DRIP_TIME+一个分段；结束扫描还会再扩展一次。
        window = .100 + .050 + 2.*mq.get_kin_flush_delay() + .080
        buffer_feed = min(o.feed_fast, self.buffer_feed,
                          (self.buffer-self.reserve)*60./(window*factor))
        # 新点都在原直线及用户确认的缓冲段，仍交给原G-code变换/行程检查。
        job = {'tool':tool, 'armed':self.reactor.monotonic(), 'start':None,
               'entry':None, 'end':None, 'edges':[], 'light_ok':False,
               'signal_time':None, 'last_low':self.reactor.monotonic(),
               'completion':self.reactor.completion()}
        self.gate = job
        def mark(key):
            def callback(pt):
                job[key] = pt
                self._maybe_complete(job)
            return callback
        success = False
        try:
            o._g0(*near, o.feed_fast)
            th.register_lookahead_callback(mark('start'))
            o._g0(x, y, min(o.feed_fast,self.approach_feed))
            th.register_lookahead_callback(mark('entry'))
            o._g0(x, prefix, buffer_feed)
            o._g0(x, stop, buffer_feed)
            th.register_lookahead_callback(mark('end'))
            reserve_move = th.lookahead.get_last()
            # 原生lazy前瞻保留尾段；用低提前量传输已规划的安全前缀。
            # 不调用drip_move、不设置归零、不清trapq，也不预排任何推入动作。
            th._process_lookahead(lazy=True)
            reserved = th.lookahead.get_last() is reserve_move and reserve_move is not None
            if reserved:
                # 已发送时间直接返回await，先停用后台提前量，避免在信号前
                # 把保留段提前规划为终点零速。不会回退已生成的步进时间。
                start_time = mq.last_flush_time
                if mq.last_step_gen_time < th.print_time:
                    try:
                        mq.drip_update_time(start_time, th.print_time, job['completion'])
                    except Exception:
                        # 恢复原生后台调度，但规划异常必须停机，不能继续推入。
                        if start_time in mq.drip_start_times:
                            mq.drip_start_times.remove(start_time)
                        self.reactor.update_timer(mq.flush_timer, self.reactor.NOW)
                        if not self.printer.is_shutdown():
                            self.printer.invoke_shutdown('入口低延迟队列处理失败')
                        raise
            timeout = self.reactor.monotonic()+30.
            while not self.printer.is_shutdown():
                self._maybe_complete(job)
                if job['light_ok']:
                    o.motor_current.ensure_boosted()
                    if self.printer.is_shutdown():
                        break
                    success = True
                    break
                now = self.reactor.monotonic()
                pt = self.mcu.estimated_print_time(now)
                if (not math.isfinite(pt) or now > timeout or
                        job['end'] is not None and pt >= job['end']+o.verify_timeout_ms/1000.):
                    break
                self.reactor.pause(now+max(.005,o.verify_sample_interval_ms/1000.))
            if self.printer.is_shutdown():
                raise o.gcode.error('打印机停机，入口检查中止；没有继续推入')
            if not success:
                o._wait_moves()  # 仅走完已确认安全的缓冲段；不推进/不松夹。
            self.last = {'tool':tool,'confirmed':success,'buffer_stop_y':stop,
                         'mode':'bounded_continuous',
                         'entry_time':job['entry'],'signal_time':job['signal_time'],
                         'safe_end_time':job['end'],'reserve_initially_held':reserved,
                         'continued_before_tail_plan':success and job['end'] is None,
                         'effective_buffer_feed':buffer_feed}
            o.gcode.respond_info('[入口连续检查] T%d %s | 最大缓冲%.3fmm，未确认不推入'
                                 % (tool,'已确认' if success else '未确认，停在缓冲终点',self.buffer))
            return success
        finally:
            self.gate = None



class ToolPresenceCheck:
    """Reuse an existing filament sensor and sample it during queued retreat."""

    def __init__(self, owner, config):
        self.owner = owner
        self.printer = owner.printer
        self.gcode = owner.gcode
        self.reactor = owner.reactor
        self.name = config.get('tool_presence_sensor', '').strip()
        self.runout = config.getboolean('tool_runout_enable', False)
        self.pickup = config.getboolean('tool_pickup_check_enable', False)
        self.delay = config.getfloat('tool_pickup_check_delay_ms', 50., minval=0., maxval=1000.) / 1000.
        self.timeout = config.getfloat('tool_pickup_check_timeout_ms', 300., minval=20., maxval=2000.) / 1000.
        if (self.name and not re.fullmatch(r'[a-zA-Z0-9_]+', self.name)) or not all(
                math.isfinite(v) for v in (self.delay, self.timeout)):
            raise config.error('工具传感器名称或检测时间无效')
        if (self.runout or self.pickup) and not self.name:
            raise config.error('启用断料或抓取检测时必须填写tool_presence_sensor')
        self.sensor = None
        self.job = None
        self.last = None
        self.gcode.register_command('SET_TOOL_SENSOR', self.cmd_SET,
                                    desc='临时开关：RUNOUT=0/1断料，PICKUP=0/1抓取确认')
        self.gcode.register_command('GET_TOOL_SENSOR_STATUS', self.cmd_STATUS,
                                    desc='查询断料与抓取检测开关、传感器状态')
        self.gcode.register_command('VERIFY_TOOL_SENSOR', self.cmd_VERIFY,
                                    desc='恢复打印前确认耗材状态，不移动')
        self.printer.register_event_handler('klippy:shutdown', self.cancel)

    def ready(self):
        if not self.name:
            return
        self.sensor = self.printer.lookup_object('filament_switch_sensor ' + self.name)
        self.mcu = self.printer.lookup_object('mcu')
        self.th = self.printer.lookup_object('toolhead')
        if not callable(getattr(self.th, 'register_lookahead_callback', None)):
            raise self.printer.config_error('当前Klipper缺少抓取检测所需的运动队列回调')
        self.reactor.register_callback(self._initialize)

    def _initialize(self, eventtime):
        with self.gcode.get_mutex():
            self._enable(self.runout and self.owner.current_tool >= 0 and self.detected())

    def detected(self):
        return bool(self.sensor.get_status(self.reactor.monotonic())['filament_detected'])

    def _enable(self, value):
        if self.sensor is not None:
            self.gcode.run_script_from_command('SET_FILAMENT_SENSOR SENSOR=%s ENABLE=%d'
                                               % (self.name, bool(value)))

    def cancel(self, *args):
        job = self.job
        self.job = None
        if job is not None and not job['completion'].test():
            job['completion'].complete(False)

    def begin(self):
        self.cancel()
        self._enable(False)

    def arm(self, tool):
        if not self.pickup or self.sensor is None:
            return
        self.cancel()
        job = self.job = dict(tool=tool, boundary=None, completion=self.reactor.completion())

        def boundary_ready(print_time):
            if job is self.job:
                job['boundary'] = print_time
                self.reactor.register_callback(lambda now: self._sample(job, now))

        self.th.register_lookahead_callback(boundary_ready)

    def _sample(self, job, eventtime):
        if job is not self.job or job['completion'].test():
            return
        if self.printer.is_shutdown():
            job['completion'].complete(False)
            return
        now = self.mcu.estimated_print_time(eventtime)
        first = job['boundary'] + self.delay
        if now < first:
            self.reactor.register_callback(lambda t: self._sample(job, t), eventtime + first - now)
            return
        present = self.detected()
        if present or now >= first + self.timeout:
            self.last = dict(tool=job['tool'], detected=present, boundary=job['boundary'],
                             checked_print_time=now, elapsed_ms=round((now-job['boundary'])*1000., 1))
            job['completion'].complete(present)
            return
        self.reactor.register_callback(lambda t: self._sample(job, t), eventtime + .010)

    def finish(self, tool, changed=True):
        if self.sensor is None:
            return True
        valid = True
        if tool >= 0 and self.pickup:
            if changed:
                job = self.job
                if job is None or job['tool'] != tool:
                    raise self.gcode.error('抓取检测没有匹配的队列标记')
                self.th.get_last_move_time()
                valid = bool(job['completion'].wait())
                self.job = None
            else:
                valid = self.detected()
            if self.printer.is_shutdown():
                raise self.gcode.error('打印机已停机，抓取确认中止')
        self._enable(self.runout and tool >= 0 and valid)
        if not valid:
            self.gcode.respond_info('[抓取检测] 未确认T%d耗材，请检查抓取和送料后再恢复' % tool)
            if self.owner._is_printing():
                self.gcode.run_script_from_command('PAUSE')
        return valid

    def get_status(self):
        return dict(sensor=self.name, runout_enabled=self.runout, pickup_check_enabled=self.pickup,
                    filament_detected=self.detected() if self.sensor is not None else None,
                    pending=self.job is not None and not self.job['completion'].test(), last_result=self.last)

    def cmd_SET(self, gcmd):
        if self.owner.is_changing or self.get_status()['pending']:
            raise gcmd.error('换头或检测进行中，请结束后再改开关')
        if self.sensor is None:
            raise gcmd.error('未配置工具传感器')
        self.runout = bool(gcmd.get_int('RUNOUT', int(self.runout), minval=0, maxval=1))
        self.pickup = bool(gcmd.get_int('PICKUP', int(self.pickup), minval=0, maxval=1))
        self._enable(self.runout and self.owner.current_tool >= 0)
        self.cmd_STATUS(gcmd)

    def cmd_VERIFY(self, gcmd):
        if self.owner.current_tool >= 0 and (self.runout or self.pickup) and not self.detected():
            raise gcmd.error('未检测到当前头耗材，请检查后再恢复')
        self._enable(self.runout and self.owner.current_tool >= 0)

    def cmd_STATUS(self, gcmd):
        status = self.get_status()
        gcmd.respond_info('[工具传感器] %s 断料:%s 抓取:%s 当前:%s' % (
            self.name or '未配置', self.runout, self.pickup, status['filament_detected']))



class NozzleCalibration:
    """Contact calibration for one carriage in the toolhead's machine frame."""

    def __init__(self, owner, config):
        self.owner = owner
        self.printer = owner.printer
        self.gcode = owner.gcode
        self.pending = None
        self.last = None
        self.active = False
        self.switch_triggered = None
        self.progress = None
        self.probe_tool = None
        pin = config.get('calibration_pin', None)
        self.endstops = []
        if pin is None:
            return
        if config.has_section('dual_carriage') or config.has_section('dual_carriage u'):
            raise config.error('接触式校准只支持单滑架')
        self.seed = [config.getfloat('calibration_sensor_' + axis) for axis in 'xy']
        # Accept legacy configuration entries without requiring a fixed XY park.
        config.get('calibration_safe_x', None)
        config.get('calibration_safe_y', None)
        self.safe_z = config.getfloat('calibration_safe_z')
        self.z_top = config.getfloat('calibration_probe_z_top')
        self.z_bottom = config.getfloat('calibration_probe_z_bottom')
        self.spread = config.getfloat('calibration_spread', 4.5, above=0.)
        self.depth = config.getfloat('calibration_side_depth', .6, above=0.)
        self.lift = config.getfloat('calibration_side_lift', 1., above=0.)
        self.retract = config.getfloat('calibration_sample_retract', 2., above=0.)
        self.travel_speed = config.getfloat('calibration_travel_speed', 15., above=0.)
        self.speed = config.getfloat('calibration_probe_speed', 2., above=0.)
        self.z_speed = config.getfloat('calibration_lift_speed', 4., above=0.)
        self.samples = config.getint('calibration_samples', 4, minval=2, maxval=10)
        self.retries = config.getint('calibration_retries', 1, minval=0, maxval=3)
        self.tol = config.getfloat('calibration_sample_tolerance', .1, above=0.)
        self.drift = config.getfloat('calibration_reference_tolerance', .1, above=0.)
        self.width_tol = config.getfloat('calibration_width_tolerance', .75, above=0.)
        self.offset_limit = config.getfloat('calibration_max_offset', 2., above=0.)
        self.max_temp = config.getfloat('calibration_max_nozzle_temp', 60., above=0.)
        values = (self.seed + [self.safe_z, self.z_top, self.z_bottom, self.spread,
                  self.depth, self.lift, self.retract, self.travel_speed, self.speed,
                  self.z_speed, self.tol, self.drift, self.width_tol, self.offset_limit, self.max_temp])
        if (not all(math.isfinite(v) for v in values)
                or not self.z_bottom < self.z_top < self.safe_z
                or self.retract >= self.spread):
            raise config.error('对刀参数无效：核对探测 Z 上下限、安全高度和回撤距离')

        # Reserve the physical pin once. Each axis arms only its native group of
        # steppers (both XY motors on CoreXY), so non-moving axes do not look
        # like an already-triggered probe to HomingMove.
        pins = self.printer.lookup_object('pins')
        pin_params = pins.lookup_pin(pin, can_invert=True, can_pullup=True)
        self.endstops = [pin_params['chip'].setup_pin('endstop', dict(pin_params)) for _ in 'xyz']
        self.printer.register_event_handler('klippy:mcu_identify', self._bind_steppers)
        for event in ('homing:home_rails_begin','stepper_enable:motor_off','klippy:shutdown'):
            self.printer.register_event_handler(event, self._invalidate)
        for name, callback, desc in (
            ('TC_CALIBRATE', self.cmd_CALIBRATE, '接触式 XYZ 对刀：TOOL=编号/ALL、FAST=0/1、APPLY=0/1'),
            ('TC_CALIBRATION_SAVE', self.cmd_SAVE, '一次保存最近一组预览结果，不移动'),
            ('TC_CALIBRATION_STATUS', self.cmd_STATUS, '查看待保存/最近校准结果，不移动'),
            ('TC_CALIBRATION_QUERY_PIN', self.cmd_QUERY, '查询接触式对刀开关，不移动'),
            ('TC_CALIBRATION_REPEAT', self.cmd_REPEAT, '测重复定位：TOOL、ITERATIONS、DROP；不改偏移'),
        ):
            self.gcode.register_command(name, callback, desc=desc)

    def _invalidate(self, *args):
        self.pending = None

    def _bind_steppers(self):
        self.th = self.printer.lookup_object('toolhead')
        steppers = self.th.get_kinematics().get_steppers()
        for axis, endstop in zip('xyz', self.endstops):
            for stepper in steppers:
                if stepper.is_active_axis(axis):
                    endstop.add_stepper(stepper)
            if not endstop.get_steppers():
                raise self.printer.config_error('接触式对刀找不到 %s 轴步进电机' % axis.upper())

    def get_status(self, eventtime):
        return {'configured': bool(self.endstops), 'active': self.active,
                'switch_triggered': self.switch_triggered,
                'progress': self.progress,
                'pending_offsets': None if self.pending is None else self.pending['offsets'],
                'last': self.last}

    def _report(self, message):
        self.progress = message
        self.gcode.respond_info('[对刀] ' + message)

    def _go(self, x=None, y=None, z=None, speed=None):
        point = [x,y,z]
        info = self.th.get_status(self.owner.reactor.monotonic())
        if self.printer.is_shutdown() or not set('xyz').issubset(info['homed_axes']):
            raise self.gcode.error('对刀坐标已失效，请检查实物并重新归零')
        if any(v is not None and (not math.isfinite(v)
               or not info['axis_minimum'][i] <= v <= info['axis_maximum'][i])
               for i,v in enumerate(point)):
            raise self.gcode.error('对刀路径超出机器行程：%s' % point)
        self.th.manual_move(point, self.travel_speed if speed is None else speed)

    def _preflight(self, gcmd):
        now = self.owner.reactor.monotonic()
        if self.active or self.owner.is_changing or self.owner._is_printing():
            raise gcmd.error('打印、暂停或换头时不能校准')
        sd = self.printer.lookup_object('virtual_sdcard', None)
        pause = self.printer.lookup_object('pause_resume',None)
        if (sd is not None and sd.is_active()) or (pause is not None and pause.is_paused):
            raise gcmd.error('请先结束打印或暂停会话')
        if not set('xyz').issubset(self.th.get_status(now)['homed_axes']):
            raise gcmd.error('请先归零 XYZ 再校准')
        mesh = self.printer.lookup_object('bed_mesh',None)
        if mesh is not None:
            status = mesh.get_status(now)
            # A freshly measured, unnamed mesh can still be active.
            if status.get('profile_name') or getattr(mesh,'z_mesh',None) is not None:
                raise gcmd.error('接触式对刀使用机器坐标，请先执行 BED_MESH_CLEAR')
        if self.owner.save_variables is None:
            raise gcmd.error('缺少 [save_variables]')
        for tool in range(self.owner.tool_count):
            label = 'extruder' if tool==0 else 'extruder%d' % tool
            temp,target = self.printer.lookup_object(label).get_heater().get_temp(now)
            if not (math.isfinite(temp) and math.isfinite(target)
                    and target == 0 and temp <= self.max_temp):
                raise gcmd.error('请关掉所有热端加热并冷却到 %.0f°C 以下再对刀' % self.max_temp)
        self._check_sensor_area(self.seed)
        lower,upper=self.th.get_status(now)['axis_minimum'],self.th.get_status(now)['axis_maximum']
        if any(not lower[2]<=v<=upper[2] for v in (self.safe_z,self.z_bottom,self.z_top)):
            raise gcmd.error('对刀安全 Z 或探测范围超出行程')

    def _check_sensor_area(self,center):
        # Short contact strokes stay local; include the largest start offset
        # and subsequent sample retract in the clearance test.
        radius=self.spread+self.retract
        limits=[(v-radius,v+radius) for v in center]
        info=self.th.get_status(self.owner.reactor.monotonic())
        for i,(lo,hi) in enumerate(limits):
            if (not math.isfinite(lo) or not math.isfinite(hi)
                    or not info['axis_minimum'][i]<=lo<=hi<=info['axis_maximum'][i]):
                raise self.gcode.error('对刀四向探测范围超出轴行程')
        direction,entry,dock_left,dock_right=self.owner._dock_row_envelope()
        xlo,xhi=limits[0]
        crosses_dock_y=any((y-entry)*direction<=0. for y in limits[1])
        if crosses_dock_y and xhi>=dock_left and xlo<=dock_right:
            raise self.gcode.error('对刀触碰区域与停靠坞范围重叠，请调整传感器位置或探测范围')

    def _goto_sensor(self,center):
        self._check_sensor_area(center)
        self._lift_clear()
        gm=self.printer.lookup_object('gcode_move').get_status(self.owner.reactor.monotonic())
        relative=not gm['absolute_coordinates']
        send=self.gcode.run_script_from_command
        if relative:
            send('G90')
        try:
            self.owner._move_dock_xy(*center,self.travel_speed*60.)
        finally:
            if relative:
                send('G91')

    def _query(self, axis=2):
        return bool(self.endstops[axis].query_endstop(self.th.get_last_move_time()))

    def _contact(self, axis, limit, speed, count):
        direction = 1 if limit > self.th.get_position()[axis] else -1
        label = '%s %s%s' % (self.probe_tool or '当前喷嘴', 'XYZ'[axis],
                              '+' if direction > 0 else '-')
        self._report('%s 开始探测：%d 次，速度 %.2f mm/s，机器坐标终点 %.3f mm'
                     % (label,count,speed,limit))
        react = self.owner.reactor
        homing = self.printer.lookup_object('homing')
        retries = 0
        samples = []
        while len(samples) < count:
            if self._query(axis):
                raise self.gcode.error('对刀开关已压住或未复位，停止；请检查触点')
            target = self.th.get_position()
            info = self.th.get_status(react.monotonic())
            if (not set('xyz').issubset(info['homed_axes'])
                    or not info['axis_minimum'][axis]<=limit<=info['axis_maximum'][axis]
                    or (limit-target[axis])*direction <= 0.03):
                raise self.gcode.error('对刀触碰范围无效')
            target[axis] = limit
            try:
                hit = homing.probing_move(self.endstops[axis],target,speed)[axis]
            except self.printer.command_error as e:
                raise self.gcode.error('%s 方向在设定行程内未完成触碰：%s'
                                       % ('XYZ'[axis], e))
            if not math.isfinite(hit):
                raise self.gcode.error('对刀返回坐标无效')
            if axis==2 and not self.z_bottom <= hit <= self.z_top:
                raise self.gcode.error('Z 触发 %.4f mm 不在许可高度 [%.3f, %.3f] mm 内'
                                       % (hit,self.z_bottom,self.z_top))
            samples.append(hit)
            spread = max(samples)-min(samples)
            self._report('%s 触发 %d/%d：%s=%.4f mm，当前极差 %.4f mm'
                         % (label,len(samples),count,'XYZ'[axis],hit,spread))
            if spread>self.tol:
                if retries>=self.retries:
                    raise self.gcode.error('%s 方向触碰离散超过 %.3f mm，未保存'
                                           % ('XYZ'[axis],self.tol))
                samples.clear()
                retries += 1
                self._report('%s 极差 %.4f mm 超过容差 %.4f mm，方向重测 %d/%d'
                             % (label,spread,self.tol,retries,self.retries))
            if len(samples)<count:
                retreat=[None,None,None]
                if axis==2:
                    # Same absolute top and bottom on every pass.
                    retreat[2]=min(self.z_top, hit + self.retract)
                else:
                    retreat[axis]=hit-direction*self.retract
                self._go(*retreat,speed=self.z_speed)
        middle = statistics.median(samples)
        if count>1:
            self._report('%s 完成：中位数 %.4f mm，极差 %.4f mm' % (label,middle,spread))
        return middle

    def _xy(self, center, top, count):
        self._check_sensor_area(center)
        if top-self.depth < self.z_bottom:
            raise self.gcode.error('侧向探测高度低于许可 Z 下限')
        contacts = []
        for axis in (0,1):
            for direction in (1,-1):
                self._go(z=min(self.safe_z,top+self.lift),speed=self.z_speed)
                if self._query():
                    raise self.gcode.error('抬起后对刀开关仍触发，停止横移')
                start=list(center)
                start[axis]-=direction*self.spread
                self._go(*start)
                self._go(z=top-self.depth,speed=self.z_speed)
                limit=start[axis]+direction*self.spread*1.8
                contacts.append(self._contact(axis,limit,self.speed,count))
        x1,x2,y1,y2=contacts
        widths=(x2-x1,y2-y1)
        if any(not .15 < w < 2*self.spread for w in widths):
            raise self.gcode.error('对置探测宽度不合理，请检查喷嘴和对刀器')
        return [(x1+x2)*.5,(y1+y2)*.5],widths

    def _z(self, center, speed, count):
        self._check_sensor_area(center)
        self._go(z=max(self.th.get_position()[2],self.z_top),speed=self.z_speed)
        if self._query():
            raise self.gcode.error('抬起后对刀开关仍触发，停止横移')
        self._go(*center)
        return self._contact(2,self.z_bottom,speed,count)

    def _lift_clear(self):
        current=self.th.get_position()
        self._go(z=max(current[2],self.safe_z),speed=self.z_speed)
        if self._query():
            raise self.gcode.error('安全高度处对刀开关仍被压住，停止横移')

    def _mount(self, tool):
        self._lift_clear()
        self.owner._change_tool(tool)
        pause=self.printer.lookup_object('pause_resume',None)
        if (self.owner.current_tool!=tool or self.owner._is_printing()
                or (pause is not None and pause.is_paused)):
            raise self.gcode.error('抓放结果异常，已停止对刀')
        self._lift_clear()

    def _measure(self, seed, fast):
        self._report('%s 前往对刀点 X%.3f Y%.3f，%s'
                     % (self.probe_tool or '当前喷嘴',*seed,'快测' if fast else '完整测量'))
        self._goto_sensor(seed)
        self._report('粗测 Z 顶面')
        rough_z=self._z(seed,self.speed,1)
        center=seed
        if not fast:
            self._report('粗测 X/Y 对置边')
            center,_=self._xy(seed,rough_z,1)
            rough_z=self._z(center,self.speed*.5,1)
        self._report('精测 X/Y 对置边')
        center,widths=self._xy(center,rough_z,self.samples)
        self._report('精测中心 Z')
        fine_z=self._z(center,self.speed*.5,self.samples)
        if abs(fine_z-rough_z)>max(self.depth,self.tol*3):
            raise self.gcode.error('重新对中后的 Z 触发差异异常，停止保存')
        self._lift_clear()
        self._report('%s 测完：中心 X%.4f Y%.4f Z%.4f，X/Y 对置宽度 %.3f / %.3f mm'
                     % (self.probe_tool or '当前喷嘴',*center,fine_z,*widths))
        return center+[fine_z],widths

    def _old_offsets(self):
        values=self.owner.save_variables.allVariables
        return {f't{t}_offset_{a}':values.get(f't{t}_offset_{a}',0.)
                for t in range(self.owner.tool_count) for a in 'xyz'}

    def _offsets(self, points, baseline, old, widths):
        result={}
        for tool,(position,extent) in points.items():
            delta=[p-r for p,r in zip(position,baseline)]
            if any(abs(d)>self.offset_limit for d in delta):
                raise self.gcode.error('T%d 相对 T0 的偏移超过 %.3f mm，未保存'
                                       % (tool,self.offset_limit))
            if any(abs(a-b)>self.width_tol for a,b in zip(extent,widths)):
                raise self.gcode.error('T%d 与 T0 的对置触碰宽度差过大，未保存' % tool)
            result[tool]=[round(old[f't0_offset_{axis}']+d,6) for axis,d in zip('xyz',delta)]
        return result

    def _save(self,gcmd):
        if self.pending is None:
            raise gcmd.error('没有有效的待保存结果，请重新测量')
        self._preflight(gcmd)
        if self.owner.current_tool!=-1 or self.pending['previous']!=self._old_offsets():
            raise gcmd.error('工具仍挂载或原偏移已更改，请重新测量')
        native=self.owner.save_variables
        values=dict(native.allVariables)
        for tool,offset in self.pending['offsets'].items():
            values.update({f't{tool}_offset_{axis}':v for axis,v in zip('xyz',offset)})
        if not self.pending['offsets']:
            raise gcmd.error('本次只测了 T0 基准，没有偏移需要保存')
        try:
            executor=getattr(native,'executor',None)
            if executor is None:
                self._write_offset_file(native.filename,values)
            else:
                executor.submit(self._write_offset_file,native.filename,values)
            native.loadVariables()
        except Exception as e:
            raise gcmd.error('写入喷嘴偏移失败：%s' % e)
        if native.allVariables!=values:
            raise gcmd.error('写入后核对变量失败')
        self.pending=None
        self._report('已一次保存整组 XYZ 偏移，下次真实抓取时应用')

    @staticmethod
    def _write_offset_file(filename,values):
        filename=os.path.realpath(filename)
        table=configparser.ConfigParser()
        table['Variables']={key:repr(value) for key,value in sorted(values.items())}
        path=None
        try:
            with tempfile.NamedTemporaryFile(mode='w',encoding='utf-8',delete=False,
                    prefix='.nozzle-offset-',dir=os.path.dirname(filename)) as f:
                path=f.name
                table.write(f)
                os.chmod(path,os.stat(filename).st_mode & 0o777)
                f.flush()
                os.fsync(f.fileno())
            os.replace(path,filename)
        finally:
            if path is not None and os.path.exists(path):
                os.unlink(path)

    def cmd_CALIBRATE(self,gcmd):
        which=gcmd.get('TOOL').upper()
        if which=='ALL':
            targets=list(range(1,self.owner.tool_count))
        else:
            tool=gcmd.get_int('TOOL',minval=0,maxval=self.owner.tool_count-1)
            targets=[tool] if tool else []
        fast=bool(gcmd.get_int('FAST',0,minval=0,maxval=1))
        verify=bool(gcmd.get_int('VERIFY',int(which=='ALL'),minval=0,maxval=1))
        apply=bool(gcmd.get_int('APPLY',int(bool(targets)),minval=0,maxval=1))
        if apply and not targets:
            raise gcmd.error('T0 测量只建立参考，保留原有 T0 偏移')
        self._preflight(gcmd)
        self.pending=None
        self.last=None
        old=self._old_offsets()
        if not all(isinstance(v,(int,float)) and math.isfinite(v) for v in old.values()):
            raise gcmd.error('已有偏移值无效，先核对变量文件')
        self.active=True
        try:
            self._report('开始%s；先测 T0 基准，再测%s'
                         % ('全部热端校准' if which=='ALL' else '单头校准',
                            '、'.join('T%d'%t for t in targets) or '结束'))
            self.probe_tool='T0 基准'
            self._report('抓取 T0，建立机器坐标基准')
            self._mount(0)
            reference,widths=self._measure(self.seed,False)
            points={}
            for tool in targets:
                self.probe_tool='T%d' % tool
                self._report('抓取 %s，开始与 T0 对比' % self.probe_tool)
                self._mount(tool)
                previous=[old[f't{tool}_offset_{a}']-old[f't0_offset_{a}'] for a in 'xy']
                use_fast=fast and all(abs(d)<self.offset_limit for d in previous)
                seed=([a+b for a,b in zip(reference,previous)] if use_fast else reference[:2])
                points[tool]=self._measure(seed,use_fast)
            if verify and targets:
                self.probe_tool='T0 复测'
                self._report('重新抓取 T0，检查本轮基准漂移')
                self._mount(0)
                again,new_width=self._measure(reference[:2],False)
                self._report('T0 前后差：X%+.4f Y%+.4f Z%+.4f mm，容差 %.4f mm'
                             % (*(b-a for a,b in zip(reference,again)),self.drift))
                if (any(abs(a-b)>self.drift for a,b in zip(reference,again))
                        or any(abs(a-b)>self.width_tol for a,b in zip(widths,new_width))):
                    raise gcmd.error('T0 前后复测不一致，偏移未保存')
                reference=[(a+b)*.5 for a,b in zip(reference,again)]
            offsets=self._offsets(points,reference,old,widths)
            self._report('测量通过，正在归还热端')
            self._mount(-1)
            self.th.wait_moves()
            self.pending={'offsets':offsets,'previous':old} if offsets else None
            self.last={'reference':reference,'offsets':offsets}
            if not offsets:
                self._report('T0 基准测量完成')
            elif not apply:
                self._report('校准完成，待确认保存')
        except self.printer.command_error as error:
            self._report('校准停止，偏移未写入：%s' % error)
            raise
        finally:
            self.active=False
            self.probe_tool=None
        if apply:
            self._report('校准完成，正在自动保存')
            try:
                self._save(gcmd)
            except self.printer.command_error as error:
                self._report('自动保存未完成：%s' % error)
                raise
        self.cmd_STATUS(gcmd)

    def cmd_REPEAT(self,gcmd):
        tool=gcmd.get_int('TOOL',minval=0,maxval=self.owner.tool_count-1)
        count=gcmd.get_int('ITERATIONS',5,minval=2,maxval=30)
        drop=gcmd.get_int('DROP',1,minval=0,maxval=1)
        self._preflight(gcmd)
        self.pending=self.last=None
        self.active=True
        try:
            positions=[]
            for i in range(count):
                self.probe_tool='T%d 重复 %d/%d' % (tool,i+1,count)
                self._report('开始 %s' % self.probe_tool)
                self._mount(tool)
                center,_=self._measure(self.seed,False)
                positions.append(center)
                gcmd.respond_info('[对刀重复] T%d #%d：X%.4f Y%.4f Z%.4f' % (tool,i+1,*center))
                if drop:
                    self._mount(-1)
            if not drop:
                self._mount(-1)
            self.th.wait_moves()
            extents=[max(a)-min(a) for a in zip(*positions)]
            self.last={'repeat_tool':tool,'samples':positions,'range':extents}
            self._report('重复定位测完，T%d 极差：X%.4f Y%.4f Z%.4f mm' % (tool,*extents))
        except self.printer.command_error as error:
            self._report('重复定位测试停止：%s' % error)
            raise
        finally:
            self.active=False
            self.probe_tool=None

    def cmd_SAVE(self,gcmd):
        self._save(gcmd)

    def cmd_STATUS(self,gcmd):
        if not self.last:
            gcmd.respond_info('[对刀] 暂无本次校准结果')
            return
        if 'range' in self.last:
            gcmd.respond_info('[对刀重复] T%d 极差：X%.4f Y%.4f Z%.4f mm'
                              % (self.last['repeat_tool'],*self.last['range']))
            return
        gcmd.respond_info('[对刀] T0 机器参考：X%.4f Y%.4f Z%.4f' % tuple(self.last['reference']))
        for tool,result in self.last['offsets'].items():
            gcmd.respond_info('[对刀] T%d XYZ 偏移：X%.4f Y%.4f Z%.4f' % (tool,*result))
        if self.pending:
            gcmd.respond_info('[对刀] 以上为预览，确认后执行 TC_CALIBRATION_SAVE')

    def cmd_QUERY(self,gcmd):
        self.switch_triggered=self._query()
        gcmd.respond_info('[对刀开关] %s' % ('已触发' if self.switch_triggered else '未触发'))


# =============================================================================
# 前端兼容层 (让定制版 Mainsail "multitool" 前端直接读本插件的数据)
#
# 定制前端 / moonraker 组件按固定对象名订阅 klipper status:
#   - printer.multitool        : 工具状态 / 当前工具 / 换头中 / spool 关联
#   - printer.multitool_stats  : 换头计时统计 (结构已与 multitool_stats 一致)
# 本兼容层把这两个对象名注册到 printer, 字段结构与原 multitool 插件完全相同,
# 因此前端二进制与 moonraker 的 multitool_lane_data.py 都无需改动; 且不需要
# 真正安装 multitool 插件 (避免两套换头互相打架).
#
# OrcaSlicer 耗材同步: 复用 multitool 的 remote method
# 'multitool_lane_data_update' (webhooks.call_remote_method), 由 moonraker 的
# multitool_lane_data 组件接收并写入 lane_data 数据库 + Spoolman 上色.
#
# 每工具料盘 ID (Spoolman) 持久化在 save_variables 的 tool_%d_spool_id,
# 沿用 multitool 旧版命名, 迁移时自动延续.
# =============================================================================
MT_PERSIST_CURRENT_TOOL = 'current_tool'
MT_SPOOL_ID_VAR_TMPL = 'tool_%d_spool_id'


class _MultitoolView:
    """printer.multitool 只读视图: 字段与原 multitool get_status 对齐."""
    def __init__(self, compat):
        self._compat = compat

    def get_status(self, eventtime):
        return self._compat.multitool_status(eventtime)


class _MultitoolStatsView:
    """printer.multitool_stats 只读视图: 结构同 tc_stats, 但把对外的
    "累计换头次数" (tc_total.count) 替换为插件终身累计 total_tool_changes,
    让前端显示真实的历史总次数 (计时统计模块自身的 tc_total_count 只从本版本
    起算, 两者口径不同)."""
    def __init__(self, compat):
        self._compat = compat

    def get_status(self, eventtime):
        status = self._compat.tc.tc_stats.get_status(eventtime)
        total = dict(status.get('tc_total', {}))
        total['count'] = self._compat.tc.total_changes
        status['tc_total'] = total
        return status


class _MultitoolOffsetsView:
    """printer.multitool_offsets 只读视图: 字段与原 multitool_offsets
    get_status 对齐, 让前端显示当前应用的喷头偏移. 本插件的偏移在换头时由
    _apply_tool_offset 应用并记录到 tc.applied_offset."""
    def __init__(self, compat):
        self._compat = compat

    def get_status(self, eventtime):
        off = self._compat.tc.applied_offset
        tool = off.get('tool', -1)
        return {
            'applied_x': off.get('x', 0.),
            'applied_y': off.get('y', 0.),
            'applied_z': off.get('z', 0.),
            'applied_tool': tool,
            'applied_base': tool,
            'adaptive': False,
        }


class MultitoolCompat:
    def __init__(self, tc, config):
        self.tc = tc
        self.printer = tc.printer
        self.gcode = tc.gcode
        self.reactor = tc.reactor

        self.enabled = config.getboolean('frontend_compat', True)
        # 是否向 moonraker 推送 OrcaSlicer lane_data (需装 multitool_lane_data 组件)
        self.sync_orca_lane_data = config.getboolean(
            'frontend_orca_sync', True)
        # 是否同步 Spoolman 当前料盘 (SET_ACTIVE_SPOOL)
        self.sync_active_spool = config.getboolean(
            'frontend_spoolman_sync', True)

        self.tool_count = tc.tool_count
        self._spool_ids = [0] * self.tool_count
        self._orca_warned = False
        self._spoolman_warned = False
        self._orca_last = 'disabled'

        if not self.enabled:
            return

        # 注册前端认得的对象名. multitool_stats 走包装视图: 把 tc_total.count
        # 显示为插件终身累计 total_tool_changes (其余计时字段仍来自 tc_stats).
        self.printer.add_object('multitool', _MultitoolView(self))
        if self.printer.lookup_object('multitool_stats', None) is None:
            self.printer.add_object(
                'multitool_stats', _MultitoolStatsView(self))
        if self.printer.lookup_object('multitool_offsets', None) is None:
            self.printer.add_object(
                'multitool_offsets', _MultitoolOffsetsView(self))

        # 前端 / Spoolman 关联命令 (沿用 multitool 命名, 便于前端直接调用)
        self.gcode.register_command(
            'SET_TOOL_SPOOL_ID', self.cmd_SET_TOOL_SPOOL_ID,
            desc='设置工具通道的 Spoolman 料盘 ID (前端耗材同步)')
        self.gcode.register_command(
            'SYNC_ORCA_LANE_DATA', self.cmd_SYNC_ORCA_LANE_DATA,
            desc='手动刷新 OrcaSlicer lane_data 耗材同步数据')

        # 定制 multitool 前端的"切换工具头"按钮发的是 multitool 命令名
        # (T0..Tn / UNTOOL / CHANGE_TOOL), 这里注册成别名统一转到本插件的换头.
        # 冲突检测放到 connect: 需等所有 [gcode_macro Tn] 加载完才能正确探测.
        self.register_tool_aliases = config.getboolean(
            'frontend_tool_aliases', True)
        self.printer.register_event_handler(
            'klippy:connect', self._register_tool_commands)

        self.printer.register_event_handler('klippy:ready', self._on_ready)

    # ---- 启动 ----

    def _register_tool_commands(self):
        """注册 multitool 前端用的换头命令别名 (T0..Tn / UNTOOL / CHANGE_TOOL),
        统一转到本插件的 _change_tool. 已被 [gcode_macro] 占用的名字跳过并告警,
        避免注册冲突导致启动失败。"""
        if not self.register_tool_aliases:
            return
        existing = self.gcode.gcode_handlers
        skipped = []

        def _try_register(name, func, desc):
            if name in existing:
                skipped.append(name)
                return
            self.gcode.register_command(name, func, desc=desc)

        for i in range(self.tool_count):
            _try_register(
                'T%d' % i, self._make_tool_handler(i), '切换到 T%d' % i)
        _try_register('UNTOOL', self.cmd_UNTOOL_COMPAT, '卸载当前工具头')
        _try_register(
            'CHANGE_TOOL', self.cmd_CHANGE_TOOL_COMPAT,
            'CHANGE_TOOL T=<n>|TOOL=<n> 切换工具头, -1 卸载')
        if skipped:
            self.gcode.respond_info(
                "!! [前端] 以下换头命令已被其他 section 占用, 未注册别名: %s "
                "(前端的切换按钮可能调用不到本插件)" % ', '.join(skipped))

    def _make_tool_handler(self, tool_index):
        def _handler(gcmd):
            self.tc._change_tool(tool_index)
        return _handler

    def cmd_CHANGE_TOOL_COMPAT(self, gcmd):
        # 前端/切片器可能用 T= 或 TOOL=; 都接受, 默认 -1 (卸载)
        tool = gcmd.get_int('T', None)
        if tool is None:
            tool = gcmd.get_int('TOOL', -1)
        self.tc._change_tool(tool)

    def cmd_UNTOOL_COMPAT(self, gcmd):
        self.tc._change_tool(-1)

    def _on_ready(self):
        sv = self.printer.lookup_object('save_variables', None)
        if sv is not None:
            v = getattr(sv, 'allVariables', {}) or {}
            for tool in range(self.tool_count):
                try:
                    self._spool_ids[tool] = int(
                        v.get(MT_SPOOL_ID_VAR_TMPL % tool, 0) or 0)
                except (TypeError, ValueError):
                    self._spool_ids[tool] = 0
        # 开机后推一次, 让前端 / Orca 拿到初始耗材映射
        self.reactor.register_callback(
            lambda e: self.sync_orca_lane_data_now())

    # ---- printer.multitool 的 status (结构与原 multitool 一致) ----

    def multitool_status(self, eventtime):
        tc = self.tc
        return {
            'current_tool': tc.current_tool,
            'base_tool': tc.current_tool,
            'tool_count': self.tool_count,
            'active': tc.is_changing,
            'change_from_tool': tc.change_from_tool,
            'change_to_tool': tc.change_to_tool,
            'tools': ['T%d' % i for i in range(self.tool_count)],
            'spool_ids': list(self._spool_ids),
            'sync_active_spool': self.sync_active_spool,
            'sync_orca_lane_data': self.sync_orca_lane_data,
            'orca_lane_sync_last': self._orca_last,
        }

    def get_spool_ids(self):
        return list(self._spool_ids)

    # ---- Spoolman 料盘关联 ----

    def cmd_SET_TOOL_SPOOL_ID(self, gcmd):
        tool = gcmd.get_int('TOOL', minval=0, maxval=self.tool_count - 1)
        spool_id = gcmd.get_int('SPOOL_ID', minval=0)
        self._spool_ids[tool] = spool_id
        self._persist_spool_id(tool)
        if spool_id:
            gcmd.respond_info(
                "[前端] T%d 已关联 Spoolman ID=%d" % (tool, spool_id))
        else:
            gcmd.respond_info("[前端] T%d 已清除 Spoolman 料盘关联" % tool)
        if tool == self.tc.current_tool:
            self.on_tool_changed(tool)
        self.sync_orca_lane_data_now()

    def cmd_SYNC_ORCA_LANE_DATA(self, gcmd):
        self.sync_orca_lane_data_now(force=True)
        gcmd.respond_info("[前端] 已请求刷新 Orca lane_data。")

    def _persist_spool_id(self, tool):
        if self.printer.lookup_object('save_variables', None) is None:
            return
        self.gcode.run_script_from_command(
            "SAVE_VARIABLE VARIABLE=%s VALUE=%d"
            % (MT_SPOOL_ID_VAR_TMPL % tool, self._spool_ids[tool]))

    # ---- 供换头主流程回调: 当前工具变化时刷新 Spoolman / Orca ----

    def on_tool_changed(self, tool):
        if not self.enabled:
            return
        if self.sync_active_spool:
            spool_id = None
            if 0 <= tool < self.tool_count and self._spool_ids[tool] > 0:
                spool_id = self._spool_ids[tool]
            self._set_spoolman_active_spool(spool_id)
        self.sync_orca_lane_data_now()

    def sync_orca_lane_data_now(self, force=False):
        if not self.enabled:
            return
        if not self.sync_orca_lane_data and not force:
            self._orca_last = 'disabled'
            return
        webhooks = self.printer.lookup_object('webhooks', None)
        if webhooks is None:
            self._orca_last = 'webhooks unavailable'
            return
        try:
            webhooks.call_remote_method(
                'multitool_lane_data_update',
                tool_count=self.tool_count,
                spool_ids=list(self._spool_ids),
                loaded=[None] * self.tool_count,
                current_tool=self.tc.current_tool)
            self._orca_last = 'requested'
        except Exception:
            logging.exception("stc_toolchanger: Orca lane sync failed")
            self._orca_last = 'unavailable'
            if not self._orca_warned:
                self._orca_warned = True
                self.gcode.respond_info(
                    "[前端] 无法刷新 Orca lane_data; 如需 Orca 耗材同步, 请确认 "
                    "Moonraker 已启用 [multitool_lane_data]。")

    def _set_spoolman_active_spool(self, spool_id):
        webhooks = self.printer.lookup_object('webhooks', None)
        if webhooks is None:
            return
        try:
            webhooks.call_remote_method(
                'spoolman_set_active_spool', spool_id=spool_id)
        except Exception:
            logging.exception("stc_toolchanger: set active spool failed")
            if not self._spoolman_warned:
                self._spoolman_warned = True
                self.gcode.respond_info(
                    "[前端] 无法同步 Spoolman 当前料盘; 请确认 Moonraker 已启用 "
                    "[spoolman]。")


# =============================================================================
# 换热端计时统计 (移植自 multitool 插件的 multitool_stats 子模块)
#
# 自动行为 (无需手动入口):
#   1. 换头主流程通过 Python API (tc_begin / stage_begin / stage_end /
#      tc_commit / tc_abort) 在每次换热端时累积 current/print/total 三段统计
#      (成功 commit, 空载/失败 abort).
#   2. 轮询 print_stats.state:
#        - 进入 printing     -> 自动重置本次打印 (print 段)
#        - 离开 printing 进入 complete/cancelled/error -> 自动输出报告
#   3. 启动后若历史累计有数据, 延迟 boot_banner_delay_s 秒后输出一行 banner.
#
# 持久化字段沿用 multitool 旧版命名 (tc_total_*), 保存在 save_variables.
# 配置项读自 [stc_toolchanger] 节 (stats_* 前缀), 全部可选.
# =============================================================================
class ToolchangeStats:
    def __init__(self, tc, config):
        self.tc = tc
        self.printer = tc.printer
        self.gcode = tc.gcode
        self.reactor = tc.reactor

        self.enabled = config.getboolean('stats_enabled', True)
        self.persist_prefix = config.get('stats_persist_prefix', 'tc_total_')
        self.boot_banner_delay_s = config.getfloat(
            'stats_boot_banner_delay', 5.0, minval=0.)
        self.auto_report = config.getboolean('stats_auto_report', True)

        self._persist_keys = {
            'count':     self.persist_prefix + 'count',
            'elapsed':   self.persist_prefix + 'elapsed',
            'release':   self.persist_prefix + 'release',
            'pickup':    self.persist_prefix + 'pickup',
            'heat_wait': self.persist_prefix + 'heat_wait',
            'daily':     self.persist_prefix + 'daily',
        }

        self._reset_current()
        self._print = self._empty_stats()
        self._total = self._empty_stats()
        self._daily = {}
        self._last_print_state = None

    # ---- 数据结构辅助 ----

    def _empty_stats(self):
        return {
            'count': 0,
            'elapsed': 0.0,
            'stages': {s: 0.0 for s in TOOLCHANGE_STAGES},
        }

    def _reset_current(self):
        self._current = {
            'active': False,
            'start': 0.0,
            'elapsed': 0.0,
            'stage_start': {s: 0.0 for s in TOOLCHANGE_STAGES},
            'stages': {s: 0.0 for s in TOOLCHANGE_STAGES},
        }

    def _today(self):
        return date.today()

    def _daily_dates(self):
        today = self._today()
        return [today - timedelta(days=offset)
                for offset in range(STATS_DAILY_HISTORY_DAYS - 1, -1, -1)]

    def _daily_window(self):
        return [
            {
                'date': day.isoformat(),
                'count': self._daily.get(day.isoformat(), 0),
            }
            for day in self._daily_dates()
        ]

    def _load_daily(self, value):
        self._daily = {}
        if not isinstance(value, (list, tuple)):
            return
        valid_dates = {day.isoformat() for day in self._daily_dates()}
        for entry in value:
            if not isinstance(entry, dict):
                continue
            day = entry.get('date')
            count = entry.get('count')
            if day not in valid_dates or isinstance(count, bool):
                continue
            try:
                parsed_count = int(count)
            except (TypeError, ValueError):
                continue
            if parsed_count < 0 or parsed_count != count:
                continue
            self._daily[day] = parsed_count

    def _increment_daily(self):
        valid_dates = {day.isoformat() for day in self._daily_dates()}
        self._daily = {
            day: count for day, count in self._daily.items()
            if day in valid_dates
        }
        today = self._today().isoformat()
        self._daily[today] = self._daily.get(today, 0) + 1

    # ---- 启动加载 / 轮询注册 ----

    def ready(self):
        if not self.enabled:
            return
        sv = self.printer.lookup_object('save_variables', None)
        if sv is not None:
            v = getattr(sv, 'allVariables', {}) or {}
            try:
                self._total['count'] = int(
                    v.get(self._persist_keys['count'], 0))
                self._total['elapsed'] = float(
                    v.get(self._persist_keys['elapsed'], 0.0))
                for s in TOOLCHANGE_STAGES:
                    self._total['stages'][s] = float(
                        v.get(self._persist_keys[s], 0.0))
            except (TypeError, ValueError):
                self._total = self._empty_stats()
            self._load_daily(v.get(self._persist_keys['daily'], []))

        if self._total['count'] > 0 and self.boot_banner_delay_s > 0.:
            self.reactor.register_callback(
                self._delayed_banner,
                self.reactor.monotonic() + self.boot_banner_delay_s)

        # print_stats.state 轮询: 自带定时器 (stc 插件无统一轮询入口)
        self.reactor.register_timer(
            self._poll_print_state,
            self.reactor.monotonic() + STATS_PRINT_STATE_POLL_S)

    def _poll_print_state(self, eventtime):
        try:
            ps = self.printer.lookup_object('print_stats', None)
            if ps is not None:
                cur_state = ps.get_status(eventtime).get('state')
                prev_state = self._last_print_state
                if cur_state != prev_state:
                    self._last_print_state = cur_state
                    self._on_print_state_changed(prev_state, cur_state)
        except Exception:
            logging.exception("stc_toolchanger.stats: poll_print_state error")
        return eventtime + STATS_PRINT_STATE_POLL_S

    def _on_print_state_changed(self, prev, cur):
        # 进入打印态: 清空本次打印统计.
        # 'paused' -> 'printing' 是续打/恢复, 不算新打印开始.
        if (cur in STATS_PRINTING_STATES and prev not in STATS_PRINTING_STATES
                and prev != 'paused'):
            self._print = self._empty_stats()
            self._reset_current()
            self.gcode.respond_info(
                "[换头统计] 检测到打印开始，自动重置本次统计")
        # 离开打印态进入结束态: 输出报告 (paused 不算结束).
        if (self.auto_report and prev in STATS_PRINTING_STATES
                and cur in STATS_ENDED_STATES):
            if self._print['count'] > 0:
                self.gcode.respond_info(
                    "[换头统计] 检测到打印结束 (state=%s)，输出本次统计：" % cur)
                self._report_block('本次打印', self._print)
                self._report_block('历史累计', self._total)

    # ---- 报告输出 ----

    def report(self):
        if not self.enabled:
            self.gcode.respond_info("[换头统计] 未启用 (stats_enabled: False)")
            return
        self._report_block('本次打印', self._print)
        self._report_block('历史累计', self._total)

    def _report_block(self, title, data):
        self.gcode.respond_info('=== 换热端统计 (%s) ===' % title)
        self.gcode.respond_info('换热端次数: %d' % data['count'])
        self.gcode.respond_info('总耗时:   %.3f 秒' % data['elapsed'])
        if data['count'] > 0:
            self.gcode.respond_info(
                '平均耗时: %.3f 秒' % (data['elapsed'] / data['count']))
        for s in TOOLCHANGE_STAGES:
            v = data['stages'][s]
            avg = (v / data['count']) if data['count'] else 0.0
            self.gcode.respond_info(
                '阶段 %-9s: 累计=%.3fs 平均=%.3fs' % (s, v, avg))

    def _delayed_banner(self, _eventtime):
        count = self._total['count']
        elapsed = self._total['elapsed']
        avg = (elapsed / count) if count else 0.0
        self.gcode.respond_info(
            "[换头统计] 历史累计: %d 次换热端, 总耗时 %.1fs, 平均 %.3fs/次"
            % (count, elapsed, avg))
        return self.reactor.NEVER

    def _save_total(self):
        if self.printer.lookup_object('save_variables', None) is None:
            return False
        try:
            keys = self._persist_keys
            cmds = [
                "SAVE_VARIABLE VARIABLE=%s VALUE=%d"
                % (keys['count'], self._total['count']),
                "SAVE_VARIABLE VARIABLE=%s VALUE=%.6f"
                % (keys['elapsed'], self._total['elapsed']),
            ]
            for s in TOOLCHANGE_STAGES:
                cmds.append("SAVE_VARIABLE VARIABLE=%s VALUE=%.6f"
                            % (keys[s], self._total['stages'][s]))
            daily_value = json.dumps(
                self._daily_window(), separators=(',', ':'))
            cmds.append("SAVE_VARIABLE VARIABLE=%s VALUE=%s"
                        % (keys['daily'], shlex.quote(daily_value)))
            for c in cmds:
                self.gcode.run_script_from_command(c)
        except Exception as e:
            logging.exception("stc_toolchanger.stats: failed to persist")
            try:
                self.gcode.respond_info(
                    "[换头统计] 统计保存失败，本次换头继续；"
                    "内存累计将在下次成功保存时补写: %s" % e)
            except Exception:
                logging.exception(
                    "stc_toolchanger.stats: failed to report persist error")
            return False
        return True

    # ---- 暴露给前端的状态 ----

    def _current_status(self, eventtime):
        current = {
            'active': self._current['active'],
            'elapsed': self._current['elapsed'],
            'stages': self._current['stages'].copy(),
            'active_stage': None,
        }
        if not self._current['active']:
            return current
        now = eventtime or monotonic()
        current['elapsed'] = max(0., now - self._current['start'])
        for stage in TOOLCHANGE_STAGES:
            stage_start = self._current['stage_start'][stage]
            if stage_start > 0.:
                current['stages'][stage] = max(0., now - stage_start)
                current['active_stage'] = stage
        return current

    def get_status(self, eventtime):
        return {
            'enabled': self.enabled,
            'tc_current': self._current_status(eventtime),
            'tc_print': {
                'count': self._print['count'],
                'elapsed': self._print['elapsed'],
                'stages': self._print['stages'].copy(),
            },
            'tc_total': {
                'count': self._total['count'],
                'elapsed': self._total['elapsed'],
                'stages': self._total['stages'].copy(),
            },
            'tc_daily': self._daily_window(),
        }

    # ---- 换头主流程调用的计时 API ----

    def tc_begin(self):
        if not self.enabled:
            return
        if self._current['active']:
            self.gcode.respond_info(
                '[换头统计] 警告: 上一次换热端计时未结束，已自动重置')
        self._reset_current()
        self._current['active'] = True
        self._current['start'] = monotonic()

    def stage_begin(self, stage):
        if not self.enabled or stage not in TOOLCHANGE_STAGES:
            return
        if not self._current['active']:
            return
        self._current['stage_start'][stage] = monotonic()

    def stage_end(self, stage):
        if not self.enabled or stage not in TOOLCHANGE_STAGES:
            return
        start = self._current['stage_start'][stage]
        if start <= 0:
            return
        self._current['stages'][stage] = monotonic() - start
        self._current['stage_start'][stage] = 0.0

    def tc_commit(self, old_tool=None, new_tool=None):
        # 换头成功完成时调用: 把本次计时累加进 print/total 并立即落盘.
        if not self.enabled or not self._current['active']:
            return
        now = monotonic()
        for s in TOOLCHANGE_STAGES:
            ss = self._current['stage_start'][s]
            if ss > 0:
                self._current['stages'][s] = now - ss
                self._current['stage_start'][s] = 0.0

        elapsed = now - self._current['start']
        self._current['elapsed'] = elapsed
        self._current['active'] = False
        stages = self._current['stages']

        self._print['count'] += 1
        self._print['elapsed'] += elapsed
        self._total['count'] += 1
        self._total['elapsed'] += elapsed
        for s in TOOLCHANGE_STAGES:
            self._print['stages'][s] += stages[s]
            self._total['stages'][s] += stages[s]

        self._increment_daily()
        # 每次成功换头立即落盘: 异常退出也不丢历史累计.
        self._save_total()

        self.gcode.respond_info(
            "[换头统计] 换热端 #%d 耗时 %.3fs "
            "(释放=%.3fs 抓取=%.3fs 等温=%.3fs)"
            % (self._print['count'], elapsed,
               stages['release'], stages['pickup'], stages['heat_wait']))

    def tc_abort(self):
        # 换头失败 / 空载时调用: 丢弃本次计时, 不污染平均耗时.
        if not self.enabled:
            return
        self._reset_current()


def load_config(config):
    return StcToolchanger(config)