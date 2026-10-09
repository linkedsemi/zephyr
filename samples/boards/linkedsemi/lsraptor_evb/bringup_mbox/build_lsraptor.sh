#!/usr/bin/env bash
# ============================================================
# build_lsraptor.sh — 一键编译 bringup_mbox (CMU910 / lsraptor_evb)
#
# 用法(在 Git Bash 中):
#   bash build_lsraptor.sh [probe|self|echo|regionc] # 默认 probe
# 也可以直接双击同目录下的 build_lsraptor.bat
#
# 模式：
#   probe — 中断寄存器探测。CONFIG_MBOX=n，直连 IRQ118/119 自己数中断。
#   self  — ch0 FIFO 单侧写入自检。CONFIG_MBOX=y。上板前必须先跑 probe。
#   echo  — 按 Mailbox 设计文档 §4.1 的六通道原样回送联调镜像（含 ch2）。
#   regionc — UART12 日志，E906 发起 Region C VUART 往返。
#
# 参考: samples/boards/linkedsemi/lsraptor_evb/bringup_uart12/build_lsraptor.sh
# ============================================================
set -e

# ---------- 可修改参数 ----------
ZEPHYR_BASE="E:/810-SLT/zephyr_linkedsemi_SLT/zephyr"
SAMPLE_DIR="$ZEPHYR_BASE/samples/boards/linkedsemi/lsraptor_evb/bringup_mbox"
TOOLCHAIN_BIN="D:/tools2/Xuantie-900-gcc-elf-newlib-mingw-V3.4.0/bin"
PYTHON_SCRIPTS="D:/Program Files/Python313/Scripts"
BRINGUP_DIR="E:/CMU910/bringup"
BOARD="lsraptor_evb"
# --------------------------------

# ---------- 模式 → EXTRA_CONF_FILE / BUILD_DIR ----------
MODE="${1:-probe}"
DTC_OVERLAY="app.overlay"
case "$MODE" in
    probe) EXTRA_CONF=""               ;;
    self)  EXTRA_CONF="prj_self.conf"  ;;
    echo)  EXTRA_CONF="prj_echo.conf"
           DTC_OVERLAY="echo.overlay"  ;;
    regionc) EXTRA_CONF="prj_regionc.conf"
             DTC_OVERLAY="regionc.overlay" ;;
    *)
        echo "用法: bash build_lsraptor.sh [probe|self|echo|regionc]" >&2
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
# (cmake/modules/kconfig.cmake:100)，传多文件依赖 CMake 列表语义。
echo "==> 开始编译 (EXTRA_CONF_FILE=${EXTRA_CONF:-无}, DTC_OVERLAY_FILE=${DTC_OVERLAY:-无}) ..."
if [ -n "$EXTRA_CONF" ] && [ -n "$DTC_OVERLAY" ]; then
    west build -p auto -b "$BOARD" -d "$BUILD_DIR" -- \
        -DTOOLCHAIN_HOME="$TOOLCHAIN_BIN" \
        -DEXTRA_CONF_FILE="$EXTRA_CONF" \
        -DDTC_OVERLAY_FILE="$DTC_OVERLAY" ./
else
    west build -p auto -b "$BOARD" -d "$BUILD_DIR" -- \
        -DTOOLCHAIN_HOME="$TOOLCHAIN_BIN" \
        -DDTC_OVERLAY_FILE="$DTC_OVERLAY" ./
fi

ELF="$BUILD_DIR/zephyr/zephyr.elf"
CONF="$BUILD_DIR/zephyr/.config"
DTS="$BUILD_DIR/zephyr/zephyr.dts"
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
chk "模式 = $MODE_UPPER"               "^CONFIG_MBOX_MODE_${MODE_UPPER}=y"
# IRQ_CONNECT(118/119) 要求 CLIC 真的管得到这两个号
chk "NUM_IRQS > 119"                   '^CONFIG_NUM_IRQS=(1[2-9][0-9]|[2-9][0-9]{2,})'

echo "  -- 模式专属 --"
if [ "$MODE" = "probe" ]; then
    # ★ 这两条是本模式存在的【前提】。驱动已对 IRQ118 做 IRQ_CONNECT，
    #   同镜像再注册一次是链接期重复注册；而且驱动的业务回调在 RX FIFO
    #   为空时根本不会被调用，靠它计数测不到中断。
    chk_no "MBOX 驱动未加载（否则与 probe 争 IRQ118）" '^CONFIG_MBOX=y'
    chk_no "MBOX_LINKEDSEMI 未启用"                   '^CONFIG_MBOX_LINKEDSEMI=y'
else
    chk "MBOX 子系统已开"              '^CONFIG_MBOX=y'
    chk "MBOX LINKEDSEMI 驱动已开"     '^CONFIG_MBOX_LINKEDSEMI=y'
fi

if [ "$MODE" = "regionc" ]; then
    chk "Region C 模式"                 '^CONFIG_MBOX_MODE_REGIONC=y'
    if grep -q 'zephyr,console = &dwuart12' "$DTS" &&
       grep -q 'dwuart12: dwuart@9600e000' "$DTS"; then
        echo "  [OK]   UART12 是 console"
    else
        echo "  [FAIL] UART12 不是 console"
        fail=1
    fi
fi

echo "  -- 必须不存在 --"
chk_no "SMP 未开"                      '^CONFIG_SMP=y'

echo "  -- 产物级检查（nm）--"
# ⚠️ 必须用【工具链的】nm：PATH 上通常没有裸 nm，裸调用会 "command not found"
#    → 输出为空 → 匹配不到 → 恰好判成"符号不存在"【假通过】。
#    一个检测不了任何东西的检查比没有检查更糟，因为它给出的是"通过"。
#    所以把"nm 不可用/执行失败"一律判 FAIL，绝不解释成"符号不存在"。
NM_BIN="$TOOLCHAIN_BIN/riscv64-unknown-elf-nm"
[ -x "$NM_BIN" ] || NM_BIN="$TOOLCHAIN_BIN/riscv64-unknown-elf-nm.exe"
if [ ! -x "$NM_BIN" ]; then
    echo "  [FAIL] nm: 找不到 $NM_BIN —— 无法做产物级检查"
    fail=1
elif ! SYMS=$("$NM_BIN" "$ELF" 2>/dev/null); then
    echo "  [FAIL] nm: 执行失败 —— 不能把「检测不了」当成「符号不存在」"
    fail=1
else
    HAS_FIFO_SYM=0
    # ⚠️ 符号类型是 W（weak），不是 T！
    #    fifo.c 里 ROM_SYMBOL 在 ROM_CODE/FLASH_PROG_ALGO 未定义时展开成
    #    __attribute__((weak))（HAL soc/compile_flag.h:9-13，而 Zephyr 的 raptor
    #    构建两个宏都没定义），所以 nm 打出来是 "W sw_fifo_full" 而不是 "T"。
    #    只匹配 [tT] 会让 self 版【假 FAIL】、probe 版【假 OK】——实测踩到过。
    printf '%s\n' "$SYMS" | grep -qE ' [tTwWvV] sw_fifo_full$' && HAS_FIFO_SYM=1

    if [ "$MODE" = "probe" ]; then
        if [ "$HAS_FIFO_SYM" -eq 0 ]; then
            echo "  [OK]   nm: probe 版【无】sw_fifo_full（未链接 MBOX 驱动）"
        else
            echo "  [FAIL] nm: probe 版不该有 sw_fifo_full"
            fail=1
        fi
    else
        if [ "$HAS_FIFO_SYM" -eq 1 ]; then
            echo "  [OK]   nm: $MODE 版【有】sw_fifo_full（HAL fifo.c 已参与构建）"
        else
            echo "  [FAIL] nm: $MODE 版应有 sw_fifo_full"
            echo "         —— 检查 modules/hal/linkedsemi/zephyr/CMakeLists.txt 的"
            echo "            raptor 块是否把 ../module/static_buffer/fifo.c 加进了"
            echo "            zephyr_library_sources"
            fail=1
        fi
    fi

    # 版图：MBOX 段必须落在 dts 声明的 0xB0800000，且驱动变量在段内
    SEC_START=$(printf '%s\n' "$SYMS" | awk '$3=="__MBOX_start"{print $1; exit}')
    SEC_END=$(printf '%s\n' "$SYMS"   | awk '$3=="__MBOX_end"{print $1; exit}')
    if [ -z "$SEC_START" ] || [ -z "$SEC_END" ]; then
        echo "  [FAIL] nm: 找不到 __MBOX_start/__MBOX_end —— zephyr,memory-region"
        echo "         没生效（检查 dts 里段名是否与 section(\"MBOX\") 逐字一致，大小写敏感）"
        fail=1
    else
        SEC_START_D=$((16#$SEC_START))
        SEC_END_D=$((16#$SEC_END))
        if [ "$SEC_START_D" -eq $((0xB0800000)) ]; then
            echo "  [OK]   nm: __MBOX_start = 0x$SEC_START （== dts 的 0xB0800000）"
        else
            echo "  [FAIL] nm: __MBOX_start = 0x$SEC_START，期望 0xb0800000"
            fail=1
        fi
        echo "  [info] nm: MBOX 段 0x$SEC_START..0x$SEC_END ($((SEC_END_D-SEC_START_D)) 字节)"
        if [ "$MODE" != "probe" ]; then
            FIFO_A=$(printf '%s\n' "$SYMS" | awk '$3=="mbox_fifo"{print $1; exit}')
            if [ -z "$FIFO_A" ]; then
                echo "  [FAIL] nm: 找不到 mbox_fifo"
                fail=1
            else
                FIFO_D=$((16#$FIFO_A))
                if [ "$FIFO_D" -ge "$SEC_START_D" ] && [ "$FIFO_D" -lt "$SEC_END_D" ]; then
                    echo "  [OK]   nm: mbox_fifo = 0x$FIFO_A 在 MBOX 段内"
                else
                    echo "  [FAIL] nm: mbox_fifo = 0x$FIFO_A 不在 MBOX 段内（掉 orphan 段了）"
                    fail=1
                fi
            fi
        fi
    fi
fi

echo ""
echo "  -- [info] --"
info() { printf "  [info] %s = %s\n" "$1" "${2:-未设置}"; }
info "mode"            "$MODE"
info "BUILD_DIR"       "$BUILD_DIR"
info "EXTRA_CONF_FILE" "${EXTRA_CONF:-（无，取 Kconfig default）}"
info "DTC_OVERLAY_FILE" "${DTC_OVERLAY:-（无）}"
info "NUM_IRQS"        "$(grep -E '^CONFIG_NUM_IRQS=' "$CONF" | cut -d= -f2)"
info "SYS_CLOCK_HW_CYCLES_PER_SEC" "$(grep -E '^CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC=' "$CONF" | cut -d= -f2)"
if [ -f "$DTS" ]; then
    MBOX_LINE=$(awk '/mbox:/{f=1} f&&/interrupts|intr_clr|peer_intr_set|tx_fifo_first|mboxes|reg =/{printf "%s ", $0} f&&/};/{exit}' "$DTS" | tr -s ' ')
    info "dts mbox" "${MBOX_LINE:-未找到}"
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
if [ -n "$(git -C "$ZEPHYR_BASE/../modules/hal/linkedsemi" status --porcelain 2>/dev/null)" ]; then
    echo "     hal 工作区    : 有未提交修改（fifo.c / include 路径修复即在其中）"
fi
if command -v sha256sum >/dev/null 2>&1; then
    echo "     elf sha256    : $(sha256sum "$ELF" | cut -d' ' -f1)"
fi
echo "     bitstream     : 待补（唯一一件现在不拿就永久拿不到的信息）"
if [ "$MODE" = "regionc" ]; then
    echo "     串口          : E906 UART12 @ 0x9600e000, 115200 (仅输出)"
else
    echo "     串口          : UART8 @ 0x42100000, 115200 (GPIO N6 TX / N7 RX)"
fi
echo ""
if [ "$MODE" = "probe" ]; then
cat <<'EOF'
==> 上板流程 (probe —— 先做这个)  【固件自序列，不需要逐步指挥】

   固件启动后自动走完整个探测序列（约 6 秒），全部打串口。
   只要一条命令把它跑起来，然后看串口日志即可。

   一次性命令（在 Git Bash 里，GDB 那段）：
     target remote 10.10.20.134:1025
     reset                       # 不是 monitor reset halt（后者不刷新寄存器缓存）
     load
     continue&                   # 后台续跑（批量下必须带 &）
     shell sleep 15              # 覆盖整个序列 + 余量
     quit                        # ★ 直接退，不要 interrupt/detach

   ⚠️ 为什么是这套又怪又必须的写法（2026-09-16 实测）：
     批量 GDB 下 interrupt 停不住目标——它返回后 info registers 仍报
     "Selected thread is running"（三种 async 配置都试过，detach 也不行）。
     唯一可行的是"跑一会儿 → 直接 quit → 靠断连把目标 halt"。
     所以：必须有 &、必须 sleep 够长、必须 quit 而不是 interrupt。
     这里用自序列固件，就是要让 GDB 只负责"点火"，不再负责"叫停"。

   UART8 串口日志（115200）里按三段读，别把原始值当结论：
     阶段1  不使能，只写寄存器 —— 单看 IP 位动不动
             → IP 不动 = 寄存器/信号本身没工作，别去查中断投递
     阶段2  使能后 IE 读回应为 1；顺带看 ATTR 有没有被改写
             （irq_driver.c 的 clic_irq_set_trigger 是【整字节写】ATTR，
               可能把 MODE 位 bits[7:6] 清掉——这里能实测到）
     阶段3  直接置 CLIC pending 位，绕开 soft 寄存器单验投递
             → 这里进 ISR 而阶段2 不进 = 问题在寄存器，不在投递

   ★ 本模式测不到的（别过度解读）：
     C908 是从【它那边】写 SOFT0_E906 拉铃的，E906 写自己这块语义可能不同。
     阶段2 没进 ISR 【不能判"方向选错"】，还得用 JTAG 从外部写一次：
       set *(unsigned int*)0x013001f8 = 1     # 在 halt 状态下即可，无需"跑一会儿"
     这条不需要 sleep/continue，单次调用就行，没有上面的坑。
EOF
elif [ "$MODE" = "self" ]; then
cat <<'EOF'
==> 上板流程 (self —— probe 通过后再跑)
     target remote 10.10.20.134:1025
     reset
     load
     hbreak main
     continue

   串口输出的 [OK]/[FAIL] 逐条看；failures=0 才记为
     「E906 ch0 初始化及 FIFO 写入验证通过」

   ★ 独立复核（不要只信固件自己的判断）：
     x/48bx 0xb0800000          # 逐字节看 env 与数据区
     p/x *(unsigned int*)0xb0800000        # RX env.buf
     p/x *(unsigned short*)0xb0800004      # RX env.rd_idx
     p/x *(unsigned short*)0xb0800006      # RX env.wr_idx
     p/x *(unsigned short*)0xb0800008      # RX env.length
     p/x *(unsigned short*)0xb080000a      # RX env.item_size
   ⚠️ 偏移按 struct fifo_env 的真实布局（RV32）：
        buf +0(4B) / rd_idx +4 / wr_idx +6 / length +8 / item_size +10
      即 0xB0800000 + 0x0/0x4/0x6/0x8/0xA。
      （曾误写成 +0xC/+0xE —— 那是【数据区】不是索引，2026-09-17 外部评审核正）
   ★ 缓存可见性（non-cache 待确认项，本轮只给"可见性"证据，不关闭该项）：
     - CPU 写 → JTAG 读：固件跑完后从 GDB 读 0xb0800000，看能否看到固件写的内容
     - CPU 先读 → JTAG 改 → CPU 再读：GDB 改一个字节，看固件再读是否看到旧值
     - 记录 MHCR 实际值（构建期 CONFIG_DCACHE=y 不等于运行时已使能）
EOF
elif [ "$MODE" = "regionc" ]; then
cat <<'EOF'
==> 上板流程 (Region C VUART，E906 发起)

   1. E906 加载本镜像，UART12 出现 REGION_C_READY 后 30 秒自动发送。
      UART12 仅用于打印；C908 不可同时驱动同一硬件 UART12。
   2. C908 在发送前启用现场 VUART client：Region C 基址 0xB0800810，
       长度 0x40；mailbox ch1 双向 8B x 3。不要沿用 0xB0800030 占位地址。
   3. C908 从 h2b 读到 45 39 30 36 3a 30 31 0a (E906:01\n)，
      将相同 8 字节写入 b2h，并发 H_RX_AVAIL。E906 收到后发 B_TX_EMPTY。
   4. 两侧保存完整日志与实际镜像/DTS 版本。E906 的 REGION_C_RESULT PASS
      加 C908 原字节记录才可认定本轮 Region C 往返通过。
EOF
else
cat <<'EOF'
==> 上板流程 (echo —— E906 七通道回环)

   1. 在 C908 尚未启动 Mailbox controller/client 时，启动本镜像。
   2. 串口先出现 Zephyr 启动 banner。banner 后至少等待 1 秒，
      再启动 C908 测试 controller/client。之后每 60 秒输出一次 ECHO_STAT
      汇总及七条 ECHO_FIFO 索引快照。
   3. 在 ch0、ch1、ch2、ch3、ch5、ch6 的 C908 TX FIFO 写入一条该通道规定宽度
      的数据并置 soft1_c908；E906 原样写入对应的 C908 RX FIFO 并置
      soft1_e906。通道几何仍为
      4x3 / 8x3 / 8x16 / 4x3 / 0x0 / 8x16 / 64x8；ch4 仅保留布局。

   echo 应用不输出 READY、逐包数据或逐包错误日志。各启用通道的通过条件
   由 C908 逐字节比对确定：发送内容 == 收到回包。ECHO_STAT 仅为每分钟诊断快照；出现
   故障时，可结合 JTAG 读取共享 FIFO 与 soft1 寄存器诊断。
EOF
fi

[ "$fail" -eq 0 ] && exit 0 || { echo "==> 自检未通过" >&2; exit 1; }
