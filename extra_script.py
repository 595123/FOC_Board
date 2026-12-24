#
#extra_script.py —— PlatformIO 构建设置补充
#--------------------------------------------------------------------------
#1) genericSTM32G431CB 这块 board 的定义里没有带 FPU 参数，而 G431 是 Cortex-M4F、
#   我们必须用硬浮点（FreeRTOS 的 ARM_CM4F 端口、system_stm32g4xx.c 里的 FPU 使能
#   都依赖 -mfloat-abi=hard）。build_flags 只进编译，链接阶段还要单独补一次，
#   否则 ld 会报 "uses VFP register arguments, firmware.elf does not"。
#

from pathlib import Path

Import("env")# pyright: ignore[reportMissingImports]

# build_flags 里已经有这两个参数（进编译），这里只补链接阶段
env.Append(LINKFLAGS=["-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"])# pyright: ignore[reportMissingImports]
env.Append(LINKFLAGS=["-Wl,--print-memory-usage"])# pyright: ignore[reportMissingImports]

# CubeMX 重新生成的段属性 (READONLY) 不被本项目的 GCC 7 工具链接受。
# 仅在构建目录中生成兼容副本，保留源文件中的内存布局和其他设置。
ldscript = Path(env.subst("$PROJECT_DIR")) / env.subst("$LDSCRIPT_PATH")
source = ldscript.read_bytes()
if b"(READONLY)" in source:
    compatible = Path(env.subst("$BUILD_DIR")) / ldscript.name
    content = source.replace(b"(READONLY)", b"")
    if not compatible.exists() or compatible.read_bytes() != content:
        compatible.write_bytes(content)
    env.Replace(LDSCRIPT_PATH=str(compatible))
