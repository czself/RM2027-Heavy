"""让 PlatformIO 使用工程自带的 HAL 和启动文件，避免重复引入框架。"""

from pathlib import Path
from typing import TYPE_CHECKING, Any

# SCons 在运行时注入 Import 和 env；这里只补充静态类型，供编辑器分析。
if TYPE_CHECKING:
    env: Any

    def Import(name: str) -> None: ...

Import("env")

cpu = env.BoardConfig().get("build.cpu")

fpu = "fpv5-d16" if cpu == "cortex-m7" else "fpv4-sp-d16"

machine_flags = ["-mfpu=" + fpu, "-mfloat-abi=hard"]

env.Append(
    ASFLAGS=machine_flags,
    CCFLAGS=machine_flags,
    LINKFLAGS=machine_flags + ["--specs=nano.specs", "--specs=nosys.specs"],
)

# CubeIDE 新版链接脚本使用 READONLY，当前本机 GCC7 的链接器不识别该语法。
# 仅在构建目录生成兼容脚本，保留导入的原文件和全部内存区域配置。
original_script = Path(env.subst("$PROJECT_DIR")) / env.BoardConfig().get("build.ldscript")

script_text = original_script.read_text()

if "(READONLY)" in script_text:
    generated_script = Path(env.subst("$BUILD_DIR")) / "linker_compatible.ld"

    generated_script.parent.mkdir(parents=True, exist_ok=True)

    generated_script.write_text(script_text.replace("(READONLY)", ""))

    env.BoardConfig().update("build.ldscript", str(generated_script))

    env.Replace(LDSCRIPT_PATH=str(generated_script))
