# 从社区版 my_toolchanger.py 重新导入保留的类, 追加到 stc_toolchanger.py 末尾.
#
# 用法 (仓库根目录):
#   python spi_stc_io/tools/import_community_modules.py [社区版文件路径]
#
# stc_toolchanger.py = 文件头 + 主类 StcToolchanger + DockMeasure (本插件自己维护,
#                      不在本脚本的管理范围内)
#                    + 标记行 RETAINED_COMMUNITY_CLASSES 之后的社区版类
#                      (ToolchangeMotorCurrent / ToolchangeObjectExclusion /
#                       DockWipe / _PlanningHeater + SharedHotendGuard /
#                       DockEntryFlow / ToolPresenceCheck / NozzleCalibration)
#                    + load_config.
# 运行本脚本会替换标记行之后的全部内容; 标记行之前的部分不受影响.
# 各类在社区版文件里按类名定位, 社区版更新后重跑本脚本即可同步.
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_SOURCE = os.path.join(HERE, '..', '..', 'klippy', 'extras',
                               'my_toolchanger.py')
TARGET = os.path.join(HERE, '..', 'klipper', 'stc_toolchanger.py')
MARKER = '# RETAINED_COMMUNITY_CLASSES'
# (类名, 类定义之前的分隔注释行数): 社区版在部分类之前有一段说明注释, 一并保留
# DockEntryFlow / ToolPresenceCheck / NozzleCalibration 只用到主类上已有的接口
# (is_changing / current_tool / docks / _move_dock_xy / _change_tool 等),
# 主类须保留这些接口, 否则重导入后会在运行时报错.
WANTED = [('ToolchangeMotorCurrent', 0), ('ToolchangeObjectExclusion', 0),
          ('DockWipe', 0), ('_PlanningHeater', 1),
          ('SharedHotendGuard', 0), ('DockEntryFlow', 0),
          ('ToolPresenceCheck', 0), ('NozzleCalibration', 0)]


def read_lines(path):
    with open(path, encoding='utf-8') as stream:
        return stream.read().replace('\r\n', '\n').split('\n')


def class_block(lines, name, leading):
    """取出 `class <name>` (及其前方 leading 行说明注释) 到下一个顶层
    class/def 之前的整段."""
    cls = None
    for index, line in enumerate(lines):
        if re.match(r'^class %s\b' % re.escape(name), line):
            cls = index
            break
    if cls is None:
        raise SystemExit('社区版文件里找不到类 %s' % name)
    start = max(0, cls - leading)
    end = len(lines)
    for index in range(cls + 1, len(lines)):
        if re.match(r'^(class |def |@)', lines[index]):
            end = index
            break
    return '\n'.join(lines[start:end]).rstrip()


def main():
    source = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_SOURCE
    lines = read_lines(source)
    blocks = {name: class_block(lines, name, leading)
              for name, leading in WANTED}
    with open(TARGET, encoding='utf-8') as stream:
        head = stream.read().replace('\r\n', '\n')
    if MARKER in head:
        head = head[:head.index(MARKER)].rstrip('\n')
    parts = [head.rstrip('\n'), '', '', MARKER, '']
    parts.append('# 以下类来自社区版 my_toolchanger.py (GPLv3), 内容基本未改 (由')
    parts.append('# tools/import_community_modules.py 按类名导入, 社区版更新后重跑该脚本即可同步):')
    parts.append('# 换头升流 / 对象排除兼容 / 坞内擦嘴 / 共用挤出电机低温保护 /')
    parts.append('# 停靠坞入口光电到位检测 / 工具在位与断料检测 / 接触式 XYZ 对刀.')
    parts.append('# 后三类不配置对应引脚 (dock_arrive_pin / tool_presence_sensor / calibration_pin) 时不生效.')
    parts.append('')
    # _PlanningHeater 是 SharedHotendGuard 的辅助类, 须排在它之前
    for name, leading in WANTED:
        parts.append(blocks[name].replace('my_toolchanger', 'stc_toolchanger'))
        parts.append('')
        parts.append('')
        parts.append('')
    parts.append('def load_config(config):')
    parts.append('    return StcToolchanger(config)')
    with open(TARGET, 'w', encoding='utf-8', newline='\n') as stream:
        stream.write('\n'.join(parts) + '\n')
    print('written %s (%d lines), source %s'
          % (os.path.normpath(TARGET), len('\n'.join(parts).split('\n')),
             os.path.normpath(source)))


if __name__ == '__main__':
    main()
