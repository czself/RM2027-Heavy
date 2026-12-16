"""Keep the C board's PlatformIO link compatible with CubeMX and GNU ld 2.29."""
from pathlib import Path
from SCons.Script import COMMAND_LINE_TARGETS

Import("env")

# PlatformIO's bare-metal builder passes build_flags to the C compiler.
# The GCC link driver also needs the ABI flags to select hard-float libraries.
env.AppendUnique(LINKFLAGS=["-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"])

# Old GNU ld cannot parse CubeMX's optional READONLY section attribute.
# Derive the compatible script from the current CubeMX memory map on each build.
project = Path(env.subst("$PROJECT_DIR"))
build = Path(env.subst("$BUILD_DIR"))
source = project / "STM32F407IGHX_FLASH.ld"
target = build / "STM32F407IGHX_FLASH.pio.ld"
script = source.read_text().replace(" (READONLY) :", " :")
# Only the opt-in CAN update targets use partitioned flash.
name = env.subst("$PIOENV")
tags = {"boot_lower": b"BLO2", "boot_upper": b"BUP4", "app_lower": b"CLO1", "app_upper": b"CUP1"}
if name in tags:
    original = "ORIGIN = 0x8000000,   LENGTH = 1024K"
    if script.count(original) != 1:
        raise ValueError("Check F407 flash layout before building CAN update images")
    if any(target.startswith("upload") for target in COMMAND_LINE_TARGETS):
        raise ValueError("Raw upload disabled. Use CanUpdate/can_update.py build and the factory image.")
    if name.startswith("boot_"):
        layout = "ORIGIN = 0x08000000, LENGTH = 64K"
    else:
        limit = "0x1FE00" if name == "app_upper" else "0x6FE00"
        layout = f"ORIGIN = 0x08010200, LENGTH = {limit}"
    tag = int.from_bytes(tags[name], "little")
    extra = ". = 0x1F8; LONG(0x34545541); " if name == "app_upper" else ""
    marker = "KEEP(*(.isr_vector))"
    if script.count(marker) != 1:
        raise ValueError("Missing or ambiguous vector table")
    script = script.replace(original, layout).replace(
        marker, f"{marker}\n    {extra}. = 0x1FC; LONG({tag:#x})")
build.mkdir(parents=True, exist_ok=True)
if not target.exists() or target.read_text() != script:
    target.write_text(script)
env.Replace(LDSCRIPT_PATH=str(target))
env.BoardConfig().update("build.ldscript", str(target))
env.Depends("$BUILD_DIR/${PROGNAME}.elf", str(source))
