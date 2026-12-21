#!/usr/bin/env bash
# spi_stc_io 卸载脚本
# 用法: ./uninstall.sh [klipper目录]    (默认 ~/klipper)
#
# 行为: 移除 klippy/extras/ 中由 install.sh 安装的文件。
#       只自动移除符号链接; 普通文件 (可能含手动修改) 提示后跳过,
#       需要手动删除。
set -euo pipefail

KLIPPER_DIR="${1:-$HOME/klipper}"
EXTRAS_DIR="$KLIPPER_DIR/klippy/extras"

if [ ! -d "$EXTRAS_DIR" ]; then
    echo "错误: 未找到 $EXTRAS_DIR"
    echo "用法: $0 [klipper目录]"
    exit 1
fi

remove_file() {
    local dst="$1" own="$2"
    if [ -L "$dst" ]; then
        rm -f "$dst"
        echo "已移除: $dst"
    elif [ -e "$dst" ] && [ "$own" = own ]; then
        # 本插件专属文件 (spi_stc_io.py / stc_toolchanger.py), 复制模式安装的也直接移除
        rm -f "$dst"
        echo "已移除: $dst"
    elif [ -e "$dst" ]; then
        echo "跳过: $dst 不是符号链接 (可能是目标自带或手动修改过的文件), 请确认后手动删除"
    fi
}

echo "== 主机端模块 =="
remove_file "$EXTRAS_DIR/spi_stc_io.py" own
remove_file "$EXTRAS_DIR/stc_toolchanger.py" own

echo ""
echo "卸载完成。记得同时:"
echo "  1. 从 printer.cfg 删除 [spi_stc_io ...] 配置节及卫星节"
echo "     ([spi_stc_io_led ...] / [spi_stc_io_button ...] / [spi_stc_io_filament_sensor ...]),"
echo "     以及引用了 spi_stc_io_<名称>:P<通道>.<引脚> 引脚的其他配置"
echo "  2. 从 printer.cfg 删除 [stc_toolchanger] 配置节及 T0..T<n> / UNTOOL 等换头宏"
echo "  2. 从 moonraker.conf 删除 [update_manager spi_stc_io] 配置节"
echo "  3. 重启: sudo service klipper restart"
