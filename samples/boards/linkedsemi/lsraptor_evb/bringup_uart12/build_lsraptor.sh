#!/usr/bin/env bash
# ============================================================
# build_lsraptor.sh — 一键编译 bringup_uart12 (CMU910 / lsraptor_evb)
#
# 用法(在 Git Bash 中):
#   bash build_lsraptor.sh [poll|irq|loopback]     # 默认 poll
# 也可以直接双击同目录下的 build_lsraptor.bat（默认 poll）
#
# 参考: samples/boards/linkedsemi/lsraptor_evb/bringup_tick/build_lsraptor.sh
# ============================================================
set -e

# ---------- 可修改参数 ----------
ZEPHYR_BASE="E:/810-SLT/zephyr_linkedsemi_SLT/zephyr"
SAMPLE_DIR="$ZEPHYR_BASE/samples/boards/linkedsemi/lsraptor_evb/bringup_uart12"
TOOLCHAIN_BIN="D:/tools2/Xuantie-900-gcc-elf-newlib-mingw-V3.4.0/bin"
PYTHON_SCRIPTS="D:/Program Files/Python313/Scripts"
PYTHON_BIN="D:/Program Files/Python313/python.exe"
BRINGUP_DIR="E:/CMU910/bringup"
BOARD="lsraptor_evb"
# --------------------------------

# ---------- 模式 → EXTRA_CONF_FILE / BUILD_DIR ----------
MODE="${1:-poll}"
case "$MODE" in
    poll)     EXTRA_CONF=""                ;;
    irq)      EXTRA_CONF="prj_irq.conf"    ;;
    loopback) EXTRA_CONF="prj_loopback.conf";;
    *)
        echo "用法: bash build_lsraptor.sh [poll|irq|loopback]" >&2
        exit 2
        ;;
esac
MODE_UPPER=$(echo "$MODE" | tr 'a-z' 'A-Z')
BUILD_DIR="build_lsraptor_$MODE"

export ZEPHYR_BASE
export PATH="$PYTHON_SCRIPTS:$TOOLCHAIN_BIN:$PATH"
export ZEPHYR_TOOLCHAIN_VARIANT=cross-compile
export CROSS_COMPILE=riscv64-unknown-elf-

if ! command -v west >/dev/null 2>&1; then
    echo "错误: 找不到 west 命令。请检查 Python Scripts 路径: $PYTHON_SCRIPTS" >&2
    exit 1
fi

cd "$SAMPLE_DIR" || { echo "错误: 目录不存在: $SAMPLE_DIR" >&2; exit 1; }

echo "==> [$BOARD] 模式=$MODE  清理旧 $BUILD_DIR ..."
rm -rf "$BUILD_DIR"

# 用 EXTRA_CONF_FILE 而非 CONF_FILE：后者按【空格】切分多文件
# (cmake/modules/kconfig.cmake:100)，传多文件依赖 CMake 列表语义，容易踩坑。
# EXTRA_CONF_FILE 天然叠加、单文件无歧义。
# 注意别和禁令里的 EXTRA_CFLAGS 搞混——后者是诊断期编译参数注入（已禁）。
echo "==> 开始编译 (EXTRA_CONF_FILE=${EXTRA_CONF:-无}) ..."
if [ -n "$EXTRA_CONF" ]; then
    west build -p auto -b "$BOARD" -d "$BUILD_DIR" -- \
        -DTOOLCHAIN_HOME="$TOOLCHAIN_BIN" \
        -DEXTRA_CONF_FILE="$EXTRA_CONF" ./
else
    west build -p auto -b "$BOARD" -d "$BUILD_DIR" -- \
        -DTOOLCHAIN_HOME="$TOOLCHAIN_BIN" ./
fi

ELF="$BUILD_DIR/zephyr/zephyr.elf"
CONF="$BUILD_DIR/zephyr/.config"
DTS="$BUILD_DIR/zephyr/zephyr.dts"
CCJ="$BUILD_DIR/compile_commands.json"
echo ""
if [ ! -f "$ELF" ]; then
    echo "==> 编译结束, 但未找到 zephyr.elf" >&2
    exit 1
fi

# ---------- 自检 ----------
echo "==> 自检 (模式=$MODE)"
fail=0

chk() { # chk <标签> <grep 模式> —— 模式【必须】命中
    if grep -qE "$2" "$CONF" 2>/dev/null; then
        echo "  [OK]   $1"
    else
        echo "  [FAIL] $1   (期望 /$2/)"
        fail=1
    fi
}

chk_no() { # chk_no <标签> <grep 模式> —— 模式【必须不】命中
    if grep -qE "$2" "$CONF" 2>/dev/null; then
        echo "  [FAIL] $1   (不该出现 /$2/)"
        fail=1
    else
        echo "  [OK]   $1"
    fi
}

echo "  -- 板级/内核（沿用 bringup_tick 的 5 项）--"
chk "board = lsraptor_evb"            '^CONFIG_BOARD="lsraptor_evb"'
chk "soc   = lsraptor_e906"           '^CONFIG_SOC="lsraptor_e906"'
chk "machine timer 已启用"             '^CONFIG_RISCV_MACHINE_TIMER=y'
chk "E906 CLIC 已启用"                 '^CONFIG_XUANTIE_E906_CLIC=y'
chk "系统时钟存在"                     '^CONFIG_SYS_CLOCK_EXISTS=y'

echo "  -- 本样例新增：必须存在 --"
chk "UART NS16550 驱动"                '^CONFIG_UART_NS16550=y'
chk "串口中断支持"                     '^CONFIG_SERIAL_SUPPORT_INTERRUPT=y'
chk "UART console (TX 通路)"           '^CONFIG_UART_CONSOLE=y'
chk "cbprintf 完整整型 (否则 %llu 打成 ERR)" '^CONFIG_CBPRINTF_FULL_INTEGRAL=y'
chk "INIT_STACKS (否则 stack_out 是垃圾值)"  '^CONFIG_INIT_STACKS=y'
chk "单核 MP_MAX_NUM_CPUS=1"           '^CONFIG_MP_MAX_NUM_CPUS=1'
chk "模式 = $MODE_UPPER"               "^CONFIG_UART12_MODE_${MODE_UPPER}=y"

if [ "$MODE" = "poll" ]; then
    echo "  -- poll 版专属 --"
    chk_no "中断 API 未开（唯一生产者不变式的前提）" '^CONFIG_UART_INTERRUPT_DRIVEN=y'
else
    chk "中断 API 已开"                '^CONFIG_UART_INTERRUPT_DRIVEN=y'
fi

echo "  -- 必须不存在 --"
# 开了 SMP 会走 irq_driver.c 的 #ifdef CONFIG_SMP 分支（affinity/IPI），
# 该路径在 raptor 上从未验证。
chk_no "SMP 未开"                      '^CONFIG_SMP=y'
# ★ 最关键：开了之后 uart_console.c:550-565 会 uart_irq_callback_set(dev,
#   uart_console_isr) 抢走【唯一的回调槽】并自己 uart_irq_rx_enable()，
#   RX 字节进 console 的 fifo——表现为"RX 一直零字节"，
#   和"RX 引脚没接"完全无法区分。
chk_no "CONSOLE_HANDLER 未开（会抢回调槽）" '^CONFIG_CONSOLE_HANDLER=y'
chk_no "PRINTK_SYNC 未开（它只针对 SMP）"   '^CONFIG_PRINTK_SYNC=y'
# 该开关只让【驱动】改用 32 位访问，不改变硬件能力；保留它是为了不与
# M2 基线引入未验证变量。
chk_no "ACCESS_WORD_ONLY 未开"         '^CONFIG_UART_NS16550_ACCESS_WORD_ONLY=y'

echo "  -- 产物级 A/B（比 .config 更强：说的是「目标文件里真有这段代码」）--"
# uart_ns16550_isr 整段被 #if CONFIG_UART_INTERRUPT_DRIVEN 包着
# （:991 / #endif :1360 —— 注意是 #if 不是 #ifdef）。
#
# ⚠️ 必须用【工具链的】nm：PATH 上通常没有裸 nm，裸调用会
#    "command not found" → 输出为空 → 匹配不到 → poll 版【假通过】。
#    一个检测不了任何东西的检查比没有检查更糟，因为它给出的是"通过"。
#    所以这里把"nm 不可用/执行失败"一律判 FAIL，绝不解释成"符号不存在"。
NM_BIN="$TOOLCHAIN_BIN/riscv64-unknown-elf-nm"
[ -x "$NM_BIN" ] || NM_BIN="$TOOLCHAIN_BIN/riscv64-unknown-elf-nm.exe"
HAS_ISR=-1   # -1 = 未能检测
if [ ! -x "$NM_BIN" ]; then
    echo "  [FAIL] nm: 找不到 $NM_BIN —— 无法做产物级检查"
    fail=1
elif SYMS=$("$NM_BIN" "$ELF" 2>/dev/null); then
    if printf '%s\n' "$SYMS" | grep -qE ' [tT] uart_ns16550_isr$'; then
        HAS_ISR=1
    else
        HAS_ISR=0
    fi
else
    echo "  [FAIL] nm: 执行失败 —— 无法做产物级检查（不能把「检测不了」当成「符号不存在」）"
    fail=1
fi
if [ "$HAS_ISR" -eq -1 ]; then
    :   # 已在上面记 FAIL
elif [ "$MODE" = "poll" ]; then
    if [ "$HAS_ISR" -eq 0 ]; then
        echo "  [OK]   nm: poll 版【无】uart_ns16550_isr"
    else
        echo "  [FAIL] nm: poll 版不该有 uart_ns16550_isr"
        fail=1
    fi
else
    if [ "$HAS_ISR" -eq 1 ]; then
        echo "  [OK]   nm: $MODE 版【有】uart_ns16550_isr"
    else
        echo "  [FAIL] nm: $MODE 版应有 uart_ns16550_isr"
        fail=1
    fi
fi

echo "  -- 实际生效的编译参数（不能只查 .config）--"
# CONFIG_INTC_CLIC 由 HAL 的 CMake 用 zephyr_compile_definitions 注入
# (modules/hal/linkedsemi/zephyr/CMakeLists.txt:567，在 :517 的
#  if(CONFIG_SOC_LSRAPTOR_E906) 之内)，【不出现在 .config 里】。
# 缺失时 core_rv32.h 里 9 处 #if CONFIG_INTC_CLIC 全被剔除，
# 使能/禁止/优先级会一起变成静默空操作（含 csi_vic_set_prio）。
if [ ! -f "$CCJ" ]; then
    echo "  [FAIL] 找不到 $CCJ"
    fail=1
elif [ ! -x "$PYTHON_BIN" ] && ! command -v python >/dev/null 2>&1; then
    echo "  [WARN] 找不到 python，跳过 compile_commands 检查"
else
    PY="$PYTHON_BIN"
    [ -x "$PY" ] || PY=python
    CC_RESULT=$("$PY" - "$CCJ" <<'PY'
import json, sys
try:
    db = json.load(open(sys.argv[1], encoding="utf-8"))
except Exception as exc:
    print("PARSE_ERROR:%s" % exc)
    sys.exit(0)
for e in db:
    if e.get("file", "").replace("\\", "/").endswith("irq_driver.c"):
        cmd = e.get("command") or " ".join(e.get("arguments", []))
        print("YES" if "-DCONFIG_INTC_CLIC" in cmd else "NO")
        break
else:
    print("MISSING")
PY
)
    case "$CC_RESULT" in
        YES) echo "  [OK]   compile_commands: irq_driver.c 含 -DCONFIG_INTC_CLIC" ;;
        NO)  echo "  [FAIL] compile_commands: irq_driver.c 缺 -DCONFIG_INTC_CLIC（中断会静默失效）"; fail=1 ;;
        *)   echo "  [FAIL] compile_commands: 未能定位 irq_driver.c ($CC_RESULT)"; fail=1 ;;
    esac
fi

echo ""
echo "  -- [info] --"
info() { # info <标签> <值>  —— 中文标签按字节算宽度会错位，故不做列对齐
    printf "  [info] %s = %s\n" "$1" "${2:-未设置}"
}
info "mode"            "$MODE"
info "BUILD_DIR"       "$BUILD_DIR"
info "EXTRA_CONF_FILE" "${EXTRA_CONF:-（无，取 Kconfig default）}"
info "NUM_IRQS (须>85)"  "$(grep -E '^CONFIG_NUM_IRQS=' "$CONF" | cut -d= -f2)"
info "ISR_STACK_SIZE"    "$(grep -E '^CONFIG_ISR_STACK_SIZE=' "$CONF" | cut -d= -f2)"
info "CBPRINTF_COMPLETE" "$(grep -E '^CONFIG_CBPRINTF_COMPLETE=' "$CONF" | cut -d= -f2)"
info "SYS_CLOCK_HW_CYCLES_PER_SEC" "$(grep -E '^CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC=' "$CONF" | cut -d= -f2)"
if [ -f "$DTS" ]; then
    # 从 zephyr.dts 抽 dwuart12 的 interrupts / reg-shift / clock-frequency 供交叉核对
    UART_LINE=$(awk '/dwuart12:/{f=1} f&&/interrupts|reg-shift|clock-frequency|reg =/{printf "%s ", $0} f&&/};/{exit}' "$DTS" | tr -s ' ')
    info "dts dwuart12" "${UART_LINE:-未找到}"
fi

echo ""
echo "==> 编译成功! 产物:"
ls -l "$ELF" "$BUILD_DIR/zephyr/zephyr.bin" 2>/dev/null

echo ""
echo "==> 本次上板记录（请抄进 E:\\CMU910\\bringup\\EXPERIMENTS.md）:"
echo "     模式          : $MODE"
echo "     zephyr commit : $(git -C "$ZEPHYR_BASE" rev-parse --short HEAD) ($(git -C "$ZEPHYR_BASE" rev-parse --abbrev-ref HEAD))"
if [ -n "$(git -C "$ZEPHYR_BASE" status --porcelain)" ]; then
    echo "     zephyr 工作区 : 有未提交修改 —— 必须留 patch/源码快照"
else
    echo "     zephyr 工作区 : 干净"
fi
echo "     hal commit    : $(git -C "$ZEPHYR_BASE/../modules/hal/linkedsemi" rev-parse --short HEAD 2>/dev/null || echo 待补)"
# 主机脚本改动会改变测试的含义，必须可追溯
if [ -d "$BRINGUP_DIR/.git" ]; then
    HS=$(git -C "$BRINGUP_DIR" log -1 --format=%h -- tools/host_test.py 2>/dev/null)
    echo "     主机脚本 commit: ${HS:-未提交}"
    if [ -n "$(git -C "$BRINGUP_DIR" status --porcelain -- tools/ 2>/dev/null)" ]; then
        echo "     主机脚本工作区: 有未提交修改 —— 结果的含义可能与本记录不符"
    fi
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
echo "     continue                    # 第 1 次：只命中 main，程序还没跑"
echo "     delete                      # 删掉断点（硬件断点与 watch 共池，合计 3）"
echo "                                 # ★ 此时先启动主机脚本开始采集——READY 只打印一次"
echo "     continue                    # 第 2 次：程序才真正跑起来"
echo ""
echo "     测量期间禁止暂停/单步/挂 watchpoint"
echo "     长跑不要挂 GDB：调试服务器不稳，连接一断目标被 halt、串口静默，"
echo "     极易误判成「程序挂了」（脱开方式【未验证】，先做脱离实验再定）"

[ "$fail" -eq 0 ] && exit 0 || { echo "==> 自检未通过" >&2; exit 1; }
