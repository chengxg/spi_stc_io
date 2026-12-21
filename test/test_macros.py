# stc_toolchanger 配置示例里的 G-code 宏语法检查
#
# 用法 (仓库根目录):  python -B spi_stc_io/test/test_macros.py
#
# 用 Klipper 同款的 Jinja2 模板引擎编译 config/*.cfg 里每个宏的 gcode 段, 只检查
# 模板语法 (括号配对、过滤器名、引号等), 不执行. 需要 jinja2:
#   pip install jinja2
import configparser
import os
import sys

try:
    import jinja2
except ImportError:
    print("SKIP test_macros: jinja2 is not installed")
    sys.exit(0)

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_DIR = os.path.join(HERE, '..', 'config')
FILES = ('stc_toolchanger.cfg', 'stc_toolchanger-test.cfg')

# 与 Klipper gcode_macro 一致: 未定义变量按空字符串处理, 不报错
UNDEFINED = jinja2.Undefined


def read_sections(path):
    parser = configparser.ConfigParser(interpolation=None, strict=False)
    parser.optionxform = str
    with open(path, encoding='utf-8') as stream:
        parser.read_file(stream)
    return parser


env = jinja2.Environment(trim_blocks=True, undefined=UNDEFINED,
                          comment_start_string='{#')
env.globals.update({
    'action_raise_error': lambda msg='': None,
    'action_respond_info': lambda msg='': None,
    'action_emergency_stop': lambda msg='': None,
})

results = []
for name in FILES:
    path = os.path.join(CONFIG_DIR, name)
    parser = read_sections(path)
    macros = 0
    errors = []
    for section in parser.sections():
        if not section.startswith('gcode_macro'):
            continue
        macros += 1
        source = parser.get(section, 'gcode', fallback='')
        if not source.strip():
            continue
        try:
            env.parse(source)
        except jinja2.TemplateSyntaxError as error:
            errors.append('%s line %d: %s' % (section, error.lineno,
                                              error.message))
    results.append((name, macros, errors))

failed = False
for name, macros, errors in results:
    if errors:
        failed = True
        for error in errors:
            print('FAIL', name, error)
    else:
        print('PASS', name, '(%d macros)' % macros)
sys.exit(1 if failed else 0)
