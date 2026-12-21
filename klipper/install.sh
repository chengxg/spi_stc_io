#!/usr/bin/env bash
# spi_stc_io 安装脚本
# 用法: ./install.sh [klipper目录]    (默认 ~/klipper)
#
# 行为:
#   1. 主机端模块安装到 klippy/extras/ (符号链接优先, 复制模式回退; 手动复制的
#      旧文件备份为 *.bak):
#        - spi_stc_io.py       扩展板驱动
#        - stc_toolchanger.py  换头插件 (与扩展板集成, 可选, 依赖 spi_stc_io.py)
#   2. 打印 Moonraker 自动更新配置 (config/moonraker.conf)
#
# 本插件不修改 Klipper 固件: STC32G 主控 / STC8H 小板固件是独立的 51 固件,
# 用仓库根目录的 .hex 自行烧录, 无需重编译 Klipper。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

KLIPPER_DIR="${1:-$HOME/klipper}"
EXTRAS_DIR="$KLIPPER_DIR/klippy/extras"

if [ ! -d "$EXTRAS_DIR" ]; then
    echo "错误: $KLIPPER_DIR 下未找到 klippy/extras 目录"
    echo "用法: $0 [klipper目录]"
    exit 1
fi

# 安装单个文件: 符号链接优先, 不支持链接时复制
# $1=源文件 $2=目标文件 (内容相同则不动, 旧文件备份 *.bak)
install_file() {
    local src="$1" dst="$2"
    if [ ! -f "$src" ]; then
        echo "错误: 仓库中缺少 $src"
        exit 1
    fi
    if [ -f "$dst" ] && [ ! -L "$dst" ] && cmp -s "$src" "$dst"; then
        return 0    # 目标已是相同内容的普通文件, 不动
    fi
    if [ -L "$dst" ]; then
        rm -f "$dst"
    elif [ -e "$dst" ]; then
        mv "$dst" "$dst.bak"
        echo "已备份旧文件: $dst.bak"
    fi
    if ln -sf "$src" "$dst" 2>/dev/null && [ -L "$dst" ]; then
        echo "已安装(链接): $dst"
    else
        cp "$src" "$dst"
        echo "已安装(复制): $dst"
    fi
}

echo "== 主机端模块 =="
install_file "$SCRIPT_DIR/spi_stc_io.py" "$EXTRAS_DIR/spi_stc_io.py"
install_file "$SCRIPT_DIR/stc_toolchanger.py" \
             "$EXTRAS_DIR/stc_toolchanger.py"

echo ""
echo "安装完成。在 printer.cfg 中添加配置后执行 RESTART 生效, 配置示例见"
echo "config/printer.cfg, 全部配置项说明见 README_spi_stc_io.md, 例如:"
echo "  [spi_stc_io exp]"
echo "  cs_pin: PA4"
echo "  #spi_bus / spi_software_*_pin / spi_speed / poll_period / common_channel 等"
echo "  # 引用扩展板引脚: spi_stc_io_exp:P3.7 (格式 spi_stc_io_<配置名>:P<通道>.<引脚号>)"
echo "  # [spi_stc_io_led] / [spi_stc_io_button] / [spi_stc_io_filament_sensor]"
echo "  # 卫星节须放在对应 [spi_stc_io <名称>] 节之后"
echo ""
echo "STC32G 主控与 STC8H 小板固件需用仓库根目录的 .hex 自行烧录"
echo "(本插件不修改 Klipper 固件, 无需重新编译烧录 Klipper)。"
echo ""
echo "重启生效: sudo service klipper restart"
echo "重启后执行 STC_IO_VERSION 确认扩展板驱动已加载。"
echo ""
echo "换头插件 (可选): 在 printer.cfg 中添加 [stc_toolchanger] 配置节和换头宏,"
echo "配置示例见 config/stc_toolchanger.cfg, 说明见 README_stc_toolchanger.md;"
echo "重启后执行 GET_TOOL_STATUS 确认换头插件已加载。"
echo ""
echo "如需 Moonraker 自动更新, 将以下内容追加到 moonraker.conf:"
echo "----------------------------------------------------------------"
cat "$REPO_DIR/config/moonraker.conf"
echo "----------------------------------------------------------------"
