#!/usr/bin/env bash
# ============================================================
# build_lsraptor.sh — 一键编译 bringup_tick (CMU910 / lsraptor_evb)
#
# 用法(在 Git Bash 中):
#   bash build_lsraptor.sh    或    ./build_lsraptor.sh
# 也可以直接双击同目录下的 build_lsraptor.bat
#
# 参考: samples/hello_world/build_lsraptor.sh
# ============================================================
set -e

# ---------- 可修改参数 ----------
ZEPHYR_BASE="E:/810-SLT/zephyr_linkedsemi_SLT/zephyr"
SAMPLE_DIR="$ZEPHYR_BASE/samples/boards/linkedsemi/lsraptor_evb/bringup_tick"
TOOLCHAIN_BIN="D:/tools2/Xuantie-900-gcc-elf-newlib-mingw-V3.4.0/bin"
PYTHON_SCRIPTS="D:/Program Files/Python313/Scripts"
BOARD="lsraptor_evb"
BUILD_DIR="build_lsraptor_tick"
# --------------------------------

export ZEPHYR_BASE
export PATH="$PYTHON_SCRIPTS:$TOOLCHAIN_BIN:$PATH"
export ZEPHYR_TOOLCHAIN_VARIANT=cross-compile
export CROSS_COMPILE=riscv64-unknown-elf-

if ! command -v west >/dev/null 2>&1; then
    echo "错误: 找不到 west 命令。请检查 Python Scripts 路径: $PYTHON_SCRIPTS" >&2
    exit 1
fi

cd "$SAMPLE_DIR" || { echo "错误: 目录不存在: $SAMPLE_DIR" >&2; exit 1; }

echo "==> [$BOARD] 清理旧 $BUILD_DIR ..."
rm -rf "$BUILD_DIR"

echo "==> 开始编译 ..."
west build -p auto -b "$BOARD" -d "$BUILD_DIR" -- \
    -DTOOLCHAIN_HOME="$TOOLCHAIN_BIN" ./

ELF="$BUILD_DIR/zephyr/zephyr.elf"
CONF="$BUILD_DIR/zephyr/.config"
echo ""
if [ ! -f "$ELF" ]; then
    echo "==> 编译结束, 但未找到 zephyr.elf" >&2
    exit 1
fi

# ---------- 自检：确认编出来的确实是 raptor，且 timer/CLIC 已就位 ----------
echo "==> 自检"
fail=0
chk() { # chk <标签> <grep 模式>
    if grep -qE "$2" "$CONF" 2>/dev/null; then
        echo "  [OK]   $1"
    else
        echo "  [FAIL] $1   (期望 /$2/)"
        fail=1
    fi
}
chk "board = lsraptor_evb"            '^CONFIG_BOARD="lsraptor_evb"'
chk "soc   = lsraptor_e906"           '^CONFIG_SOC="lsraptor_e906"'
chk "machine timer 已启用"             '^CONFIG_RISCV_MACHINE_TIMER=y'
chk "E906 CLIC 已启用"                 '^CONFIG_XUANTIE_E906_CLIC=y'
chk "系统时钟存在"                     '^CONFIG_SYS_CLOCK_EXISTS=y'

HW=$(grep -E '^CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC=' "$CONF" | cut -d= -f2)
echo "  [info] SYS_CLOCK_HW_CYCLES_PER_SEC = ${HW:-未设置}"

echo ""
echo "==> 编译成功! 产物:"
ls -l "$ELF" "$BUILD_DIR/zephyr/zephyr.bin" 2>/dev/null

echo ""
echo "==> 本次上板记录（请抄进 E:\\CMU910\\bringup\\EXPERIMENTS.md）:"
echo "     zephyr commit : $(git -C "$ZEPHYR_BASE" rev-parse --short HEAD) ($(git -C "$ZEPHYR_BASE" rev-parse --abbrev-ref HEAD))"
if [ -n "$(git -C "$ZEPHYR_BASE" status --porcelain)" ]; then
    echo "     工作区        : 有未提交修改 —— 必须留 patch/源码快照"
else
    echo "     工作区        : 干净"
fi
if command -v sha256sum >/dev/null 2>&1; then
    echo "     elf sha256    : $(sha256sum "$ELF" | cut -d' ' -f1)"
fi
echo "     bitstream     : 待补"
echo "     串口          : UART12 @ 0x9600e000, 115200"
echo ""
echo "==> 上板流程 (GDB 原生 reset；load 会自动把 PC 设成入口 0x500000):"
echo "     target remote 10.10.20.134:1025"
echo "     reset                       # 不是 monitor reset halt（后者不刷新寄存器缓存）"
echo "     load"
echo "     p/x \$pc                    # 确认 = 0x500000"
echo "     hbreak main"
echo "     continue                    # 命中后 delete 断点"
echo "     continue                    # 必须再 continue 一次才有周期输出"
echo ""
echo "     测量期间禁止暂停/单步/挂 watchpoint（硬件断点与 watch 共池，合计 3）"

[ "$fail" -eq 0 ] && exit 0 || { echo "==> 自检未通过" >&2; exit 1; }
