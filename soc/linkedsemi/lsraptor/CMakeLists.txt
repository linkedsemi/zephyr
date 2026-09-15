zephyr_sources(soc.c)
zephyr_include_directories(.)

# e906 公共代码（soc/linkedsemi/common/e906/）无条件 #include "smp/lsqsh_smp.h"，
# 该头文件位于 lsqsh/ 下；raptor 构建不处理 lsqsh 的 CMakeLists，故在此补搜索路径。
# ⚠️ 技术债：共享的 e906 层依赖 lsqsh 专属目录，分层有误，待整改
#    （候选：抽公共 smp.h / 给 raptor 自己的实现 / 给 include 加 guard）。
zephyr_include_directories(../lsqsh)

set(SOC_LINKER_SCRIPT ${ZEPHYR_BASE}/soc/linkedsemi/common/linker.ld CACHE INTERNAL "")
