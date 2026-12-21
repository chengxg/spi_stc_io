# 热端功率分配 (主机 spi_stc_io.py 的 _HeaterPowerBudget) 的行为检查
#
# 用法 (仓库根目录):  python -B spi_stc_io/test/test_power_budget.py
#
# heater_power_budget 是所有热端 (含工具头上的) 的总功率上限: 工具头上的热端不受限,
# 它正在加热时占用的功率从总预算里扣除, 不加热时让给坞内热端; 剩余部分分给
# 坞内热端. 这里用最小的替身对象直接驱动 _HeaterPowerBudget (不涉及 SPI / 调制器),
# 模块载入方式与 test_routing 相同.
import logging
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_routing as base  # noqa: E402  (载入被测模块与 Klipper 替身)

MOD = base.MOD
BUDGET = MOD._HeaterPowerBudget


class FakeHeater(object):
    """_HeaterPowerBudget 用到的加热器引脚属性/方法."""

    def __init__(self, ch, pin, duty=0.):
        self._ch, self._pin_num = ch, pin
        self._budget_duty = duty
        self._mod_duty = 1.
        self._mod_last_out = False
        self.writes = []

    def _apply_digital(self, value, print_time):
        self.writes.append(value)
        self._mod_last_out = bool(value)


class FakeExpander(object):
    def __init__(self, common=10):
        self._name = 'test'
        self._common_ch = common
        self._active_ch = None


def make(budget, powers, common=10):
    expander = FakeExpander(common)
    table = ', '.join('P%d.%d=%g' % (ch, pin, watts)
                      for (ch, pin), watts in powers.items())
    config = base.FakeConfig('spi_stc_io test',
                             {'heater_powers': table})
    allocator = BUDGET(expander, budget, config)
    heaters = {(ch, pin): FakeHeater(ch, pin)
               for ch, pin in powers}
    for heater in heaters.values():
        allocator.register(heater)
    return allocator, expander, heaters


def turn_on(heater, allocator, duty=0.):
    """同调制器的申请路径: 申请成功才置为开."""
    heater._budget_duty = duty
    ok = allocator.request(heater, 0.)
    if ok:
        heater._apply_digital(1, 0.)
    return ok


def set_active(allocator, expander, ch):
    """同 set_active_channel 的顺序: 先改活动通道, 再 enforce 纠正."""
    expander._active_ch = ch
    allocator.enforce(0.)


def total_on(allocator, heaters):
    return sum(allocator._powers[key] for key, h in heaters.items()
               if h._mod_last_out)


def check(condition, message):
    if not condition:
        FAILURES.append(message)


FAILURES = []


def test_active_heater_releases_power():
    """总预算 200, 四个 60W 热端. 工具头热端不加热时它的功率归坞内; 加热时占用,
    停止加热后再让出来."""
    allocator, expander, heaters = make(200., {
        (1, 0): 60., (2, 0): 60., (3, 0): 60., (4, 0): 60.})
    h1, h2, h3, h4 = (heaters[(c, 0)] for c in (1, 2, 3, 4))

    # T1 在工具头上但还没加热: 不占用预算, 坞内可用 200 -> 三个 60W 同时开
    set_active(allocator, expander, 1)
    check(allocator.reserved() == 0. and allocator.dock_budget() == 200.,
          'release: 工具头热端未加热时坞内预算应为 200')
    check(turn_on(h2, allocator) and turn_on(h3, allocator)
          and turn_on(h4, allocator), 'release: 坞内三个 60W 应能同时开')
    check(total_on(allocator, heaters) == 180., 'release: 坞内负载应为 180')

    # T1 开始加热 (不受限, 立即开): 它占用 60, 坞内预算变 140, 坞内在开的 180
    # 同一时刻压到 140 以内 (近期在开比例最高的 h2 让出)
    h2._budget_duty = 1.0
    check(turn_on(h1, allocator), 'release: 工具头上的热端应不受限')
    check(allocator.reserved() == 60. and allocator.dock_budget() == 140.,
          'release: 工具头热端加热时坞内预算应为 140')
    check(not h2._mod_last_out and total_on(allocator, heaters) == 180.,
          'release: 工具头热端开启后总负载应 <= 180 (实际 %s, h2 在开=%s)'
          % (total_on(allocator, heaters), h2._mod_last_out))

    # T1 停止加热: 占用归零, 让出的功率由坞内热端在下次申请时补上
    h1._apply_digital(0, 0.)
    check(allocator.reserved() == 0. and allocator.dock_budget() == 200.,
          'release: 工具头热端停止加热后坞内预算应回到 200')
    check(turn_on(h2, allocator, duty=0.) and total_on(allocator, heaters) == 180.,
          'release: 停止加热后坞内应能补回第三个热端')

    status = allocator.get_status(0.)
    check(status['budget_w'] == 200. and status['reserved_w'] == 0.
          and status['dock_budget_w'] == 200. and status['load_w'] == 180.
          and status['total_w'] == 180.,
          'release: 状态字段不对: %r' % status)


def test_enforce_after_switch():
    """换工具后: 原工具头热端回坞仍可能在开, 新工具头热端未加热时不占用预算."""
    allocator, expander, heaters = make(200., {
        (1, 0): 60., (2, 0): 60., (3, 0): 60., (4, 0): 60.})
    h1, h2, h3, h4 = (heaters[(c, 0)] for c in (1, 2, 3, 4))
    check(turn_on(h1, allocator) and turn_on(h2, allocator)
          and turn_on(h3, allocator), 'switch: 无活动工具时三个应能开')
    # T4 上工具头 (未加热): 预算没有变化, 坞内在开的 180 不必动
    set_active(allocator, expander, 4)
    check(total_on(allocator, heaters) == 180.,
          'switch: 新工具头热端未加热时坞内负载应保持 180')
    # T4 开始加热: 坞内预算 140, 在开的压到以内
    check(turn_on(h4, allocator) and total_on(allocator, heaters) <= 200.,
          'switch: T4 加热后总负载应 <= 200 (实际 %s)'
          % total_on(allocator, heaters))


def test_starved():
    """坞内预算容不下一个坞内热端: 不开, 而不是超预算开启; 工具头热端有优先权."""
    allocator, expander, heaters = make(100., {(1, 0): 60., (2, 0): 60.})
    h1, h2 = heaters[(1, 0)], heaters[(2, 0)]
    set_active(allocator, expander, 1)
    # T1 未加热: 坞内可用 100, h2 可开
    check(turn_on(h2, allocator), 'starved: 工具头热端未加热时坞内热端应能开')
    # T1 开始加热: 坞内预算 40 < 60, h2 让出; 总负载 60 <= 100
    check(turn_on(h1, allocator) and not h2._mod_last_out
          and total_on(allocator, heaters) == 60.,
          'starved: 工具头热端加热时应挤掉放不下的坞内热端')
    check(not turn_on(h2, allocator), 'starved: 60W 放不进 40W 坞内预算, 不应开启')
    check((2, 0) in allocator._starved, 'starved: 应记录告警去重状态')
    # T1 停止加热: 预算恢复, 同一热端重新获批
    h1._apply_digital(0, 0.)
    check(turn_on(h2, allocator) and (2, 0) not in allocator._starved,
          'starved: 工具头热端停止加热后应能开启并清除告警状态')


def test_old_name_rejected():
    """配置里仍写旧名 dock_power_budget: 加载时报错提示改名, 不静默忽略."""
    base.MOD.holder.append(base.FakeSPI(base.FakeMaster()))
    try:
        MOD.SPIStcIO(base.FakeConfig('spi_stc_io test', {
            'dock_power_budget': 200.,
            'heater_powers': 'P1.0=60'}))
    except RuntimeError:
        return
    check(False, 'rename: 旧配置名 dock_power_budget 应报错提示改名')


def test_modulator_no_debt_burst():
    """调制器 (真实的 SPIStcIO_pwm) 与功率分配联动: 被限流的 tick 不得累积成欠账.

    2026-12-16 实机: 多个坞内热端同时升温后冲到 170°C 以上 (设 150°C). 原因是被限流
    的每个 tick 都让调制器累加器 +1, 预算松开后 (别的热端到温) 只要累加器 >= 1 就
    连续满功率开通直到欠账抵完, 实际输出远超 PID 此刻要求的功率 (修复前模拟: 5 头
    限流 10s 后 PID 要 20%, 10s 内实际给了 52%)."""
    master = base.FakeMaster()
    powers = ', '.join('P%d.0=%g' % (ch, w) for ch, w in
                       ((1, 60), (2, 60), (3, 60), (4, 48), (5, 60)))
    expander = base.make_expander(
        master, None, common_channel='P10',
        heater_power_budget=200., heater_powers=powers)
    heaters = [expander.setup_pin('pwm', {'pin': 'P%d.0' % ch, 'invert': 0})
               for ch in range(1, 6)]
    last = [None] * 5

    def run(seconds, duty):
        """每 0.1s 让各热端调制一次; 占空比只在变化时经 set_pwm 下发 (Klipper 的
        Heater 在输出变化小于阈值时不重复调用 set_pwm). 返回每 tick 的开关状态."""
        log = []
        for _ in range(int(round(seconds * 10))):
            now = base.PRINTER.reactor.monotonic()
            for i, heater in enumerate(heaters):
                if last[i] != duty:
                    heater.set_pwm(now, duty)
                    last[i] = duty
            state = []
            for heater in heaters:
                heater._modulator_tick(base.PRINTER.reactor.monotonic())
                state.append(1 if heater._mod_last_out else 0)
            log.append(state)
        return log

    limited = run(10., 1.)    # 升温段: 5 个都要满功率, 预算只够 3 个同时开
    granted = [sum(s[i] for s in limited) for i in range(5)]
    check(all(g < 100 for g in granted),
          'debt: 升温段各热端应被限流 (实得 %s / 100 tick)' % granted)
    log = run(10., .2)        # 接近目标: PID 只要 20% 功率
    for i, heater in enumerate(heaters):
        on = [s[i] for s in log]
        longest = cur = 0
        for v in on:
            cur = cur + 1 if v else 0
            longest = max(longest, cur)
        check(abs(sum(on) - 20) <= 5,
              'debt: P%d PID 要 20%%, 10s 内实际开了 %d tick (应约 20)'
              % (i + 1, sum(on)))
        check(longest <= 3,
              'debt: P%d 出现连续 %d tick 满功率 (欠账爆发)' % (i + 1, longest))


def run():
    logging.disable(logging.CRITICAL)
    test_active_heater_releases_power()
    test_enforce_after_switch()
    test_starved()
    test_old_name_rejected()
    test_modulator_no_debt_burst()
    if FAILURES:
        for failure in FAILURES:
            print('FAIL test_power_budget: %s' % failure)
        sys.exit(1)
    print('test_power_budget: ok')


if __name__ == '__main__':
    run()
