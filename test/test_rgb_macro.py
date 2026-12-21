# spi_stc_io.cfg 里热端 WS2812 状态指示宏 (_RGB_*) 的执行检查
#
# 用法 (仓库根目录):  python -B spi_stc_io/test/test_rgb_macro.py
#
# 用 Klipper 同款的 Jinja2 渲染各宏的 gcode 段, printer 对象换成假的热端温度表,
# 检查渲染出的 G-code: 未加热 = 固定色, 升温中 = 红色, 到温 = 彩虹渐变,
# 关闭后不再输出 SET_LED, 循环间隔随开关/加热状态变化. 需要 jinja2:
#   pip install jinja2
import configparser
import os
import sys

try:
    import jinja2
except ImportError:
    print("SKIP test_rgb_macro: jinja2 is not installed")
    sys.exit(0)

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, '..', 'config', 'spi_stc_io.cfg')

parser = configparser.ConfigParser(interpolation=None, strict=False)
parser.optionxform = str
with open(CONFIG, encoding='utf-8') as stream:
    parser.read_file(stream)

# 与 Klipper gcode_macro 完全一致 (klippy/extras/gcode_macro.py): 语句块 {% %}, 变量 { }
env = jinja2.Environment('{%', '%}', '{', '}')
env.globals.update({
    'action_raise_error': lambda msg='': None,
    'action_respond_info': lambda msg='': None,
    'action_emergency_stop': lambda msg='': None,
})

STATE = {'enable': 1, 'bright': 0.1, 'show_temp': 60.0, 'cycle': 0,
         'hot': 0}
HEATERS = {}
# 已配置的灯, 键用 Klipper 对象的完整节名 (与真实 printer 对象表一致):
# SET_LED 的 LED= 参数用短名 T<n>_RGB, 而 'in printer' 查的是完整节名.
LEDS = {}


class Heater(object):
    def __init__(self, temperature=25.0, target=0.0):
        self.temperature = temperature
        self.target = target


class Printer(dict):
    """模仿 Klipper 的 printer 对象表: x in printer / printer[x] 只对已配置的
    加热器 (extruder...) 和灯 (spi_stc_io_led T<n>_RGB) 成立, 其他一律不存在."""

    def __getitem__(self, key):
        if key == 'gcode_macro _RGB_STATE':
            return STATE
        return HEATERS[key]

    def __contains__(self, key):
        return (key == 'gcode_macro _RGB_STATE' or key in HEATERS
                or key in LEDS)


def add_led(short_name):
    LEDS['spi_stc_io_led ' + short_name] = object()


printer = Printer()
NAMES = ['extruder', 'extruder1', 'extruder2', 'extruder3', 'extruder4']
for name in NAMES:
    HEATERS[name] = Heater()
    add_led('T%d_RGB' % NAMES.index(name))

results = []


def check(label, cond):
    results.append((label, bool(cond)))


def render(section, params=None):
    source = parser.get(section, 'gcode', fallback='')
    template = env.from_string(source)
    # Klipper: 变量存进 SET_GCODE_VARIABLE 后即生效, 这里在渲染结果上直接解析并更新状态表
    out = template.render(params=params or {}, printer=printer)
    lines = [l.strip() for l in out.splitlines() if l.strip()]
    for line in lines:
        if line.startswith('SET_GCODE_VARIABLE'):
            parts = dict(p.split('=', 1) for p in line.split()[1:])
            STATE[parts['VARIABLE']] = int(parts['VALUE'])
    return lines


def one(heater, led, hue):
    return render('gcode_macro _RGB_ONE', {
        'HEATER': heater, 'LED': led, 'HUE': hue})


def update():
    """执行 _RGB_UPDATE: 它输出的每个 _RGB_ONE 行再当作宏调用展开, 返回 SET_LED 行."""
    leds = []
    for line in render('gcode_macro _RGB_UPDATE'):
        if line.startswith('_RGB_ONE'):
            args = [p.split('=', 1)[1] for p in line.split()[1:]]
            # 行内参数顺序: HEATER LED HUE
            leds.extend(one(*args))
    return [l for l in leds if l.startswith('SET_LED')]


def rgb(line):
    parts = dict(p.split('=', 1) for p in line.split()[1:])
    return (parts['LED'], tuple(round(float(parts[k]), 3)
                                for k in ('RED', 'GREEN', 'BLUE')))


def loop_duration():
    lines = render('delayed_gcode _RGB_LOOP')
    tail = [l for l in lines if l.startswith('UPDATE_DELAYED_GCODE')][-1]
    return float(tail.split('DURATION=')[1])


# ---- 全部未加热: 全灭 ----
leds = [rgb(l) for l in update()]
check("未加热: 5 个热端各输出一条 SET_LED",
      [l[0] for l in leds] == ['T0_RGB', 'T1_RGB', 'T2_RGB', 'T3_RGB',
                               'T4_RGB'])
check("未加热: 全部熄灭 (0,0,0)", all(l[1] == (0.0, 0.0, 0.0) for l in leds))
check("未加热且开启: 循环间隔 2s", loop_duration() == 2.0)

# ---- 默认 8 个热端, 只启用已配置的 (加热器和灯都要有) ----
HEATERS['extruder5'] = Heater()      # 只有加热器, 没有灯
HEATERS['extruder5'].target = 100.0  # 在加热也没用: 没有灯
add_led('T6_RGB')                      # 只有灯, 没有加热器
check("已配置才启用: 缺灯或缺加热器的热端被跳过",
      [rgb(l)[0] for l in update()] == [l[0] for l in leds])
HEATERS['extruder7'] = Heater()
add_led('T7_RGB')
out = [rgb(l) for l in update()]
check("已配置才启用: 补齐第 8 个热端后输出 6 条",
      [l[0] for l in out] == ['T0_RGB', 'T1_RGB', 'T2_RGB', 'T3_RGB',
                              'T4_RGB', 'T7_RGB'])
check("已配置才启用: T7 未加热 -> 熄灭",
      out[-1][1] == (0.0, 0.0, 0.0))
HEATERS['extruder7'].target = 100.0
HEATERS['extruder7'].temperature = 80.0
check("已配置才启用: T7 升温中红色, 其余熄灭",
      dict(rgb(l) for l in update())['T7_RGB'] == (0.1, 0.0, 0.0))
del HEATERS['extruder5'], HEATERS['extruder7']
del LEDS['spi_stc_io_led T6_RGB'], LEDS['spi_stc_io_led T7_RGB']
check("已配置才启用: 移除后恢复 5 条", len(update()) == 5)

# ---- 升温中: 红色 ----
HEATERS['extruder'].target = 200.0
HEATERS['extruder'].temperature = 120.0
leds = dict(rgb(l) for l in update())
check("升温中: 该热端红色", leds['T0_RGB'] == (0.1, 0.0, 0.0))
check("升温中: 其他未加热的热端熄灭", leds['T1_RGB'] == (0.0, 0.0, 0.0))
check("加热中: 循环间隔 0.2s", loop_duration() == 0.2)

# ---- 60C 以下: 熄灭 (与是否在加热无关); 以上: 红 / 到温彩虹 ----
HEATERS['extruder'].target = 200.0
HEATERS['extruder'].temperature = 59.9
check("低于 60C: 即使在加热也熄灭",
      rgb(update()[0])[1] == (0.0, 0.0, 0.0))
HEATERS['extruder'].temperature = 60.1
check("刚过 60C: 升温中红色", rgb(update()[0])[1] == (0.1, 0.0, 0.0))

# ---- 到温: 彩虹渐变 (每次刷新色相前进一步) ----
HEATERS['extruder'].temperature = 199.0
c0 = rgb(update()[0])[1]
c1 = rgb(update()[0])[1]
check("到温: 进入彩虹色 (不再是纯红)", c0 != (0.1, 0.0, 0.0))
check("到温: 每次刷新颜色变化", c0 != c1)
check("到温: 各分量不超过亮度上限", all(0.0 <= v <= 0.1 for v in c0 + c1))
HEATERS['extruder'].temperature = 197.9
check("到温判定: 低于目标 2C 以上算升温中 (红)",
      rgb(update()[0])[1] == (0.1, 0.0, 0.0))

# ---- 关闭加热后 (目标=0): 60C 以上仍亮 (红色), 降回 60C 以下熄灭 ----
HEATERS['extruder'].target = 0.0
HEATERS['extruder'].temperature = 180.0
check("关闭加热后: 60C 以上仍亮 (红色, 表示还很热)",
      rgb(update()[0])[1] == (0.1, 0.0, 0.0))
check("关闭加热后: 没有热端在加热, 循环间隔 2s", loop_duration() == 2.0)
HEATERS['extruder'].temperature = 60.0
check("关闭加热后: 降回 60C 以下熄灭",
      rgb(update()[0])[1] == (0.0, 0.0, 0.0))
HEATERS['extruder'].target = 200.0

# ---- 关闭: 不再输出 SET_LED ----
STATE['enable'] = 0
check("关闭: _RGB_UPDATE 不输出任何 G-code", update() == [])
check("关闭: 即使有热端在加热, 循环间隔也是 2s", loop_duration() == 2.0)
lines = render('gcode_macro _RGB_ENABLE', {'ENABLE': '1'})
check("开启命令: 写 enable=1 并回显",
      lines[0] == 'SET_GCODE_VARIABLE MACRO=_RGB_STATE VARIABLE=enable VALUE=1'
      and lines[1].startswith('RESPOND MSG=') and '开启' in lines[1]
      and len(lines) == 2)
lines = render('gcode_macro _RGB_ENABLE', {'ENABLE': '0'})
check("关闭命令: 写 enable=0", 'VALUE=0' in lines[0] and '关闭' in lines[1])
STATE['enable'] = 1
check("重新开启: 恢复输出", len(update()) == 5)

failed = [label for label, ok in results if not ok]
print("test_rgb_macro: %d checks, %d failed" % (len(results), len(failed)))
for label in failed:
    print("  FAIL:", label)
sys.exit(1 if failed else 0)
