#!/usr/bin/env python3
"""Check the linked R5 vector table and payload. No programmer or target access."""
import argparse
from hashlib import sha256
from pathlib import Path
import struct
import subprocess
import tempfile

# Exception indexes and IRQs from Core/Startup/startup_stm32f407ighx.s and stm32f407xx.h.
VECTORS = {
    1: "Reset_Handler", 2: "NMI_Handler", 3: "HardFault_Handler",
    4: "MemManage_Handler", 5: "BusFault_Handler", 6: "UsageFault_Handler",
    11: "SVC_Handler", 14: "PendSV_Handler", 15: "SysTick_Handler",
    16 + 12: "DMA1_Stream1_IRQHandler", 16 + 20: "CAN1_RX0_IRQHandler",
    16 + 23: "EXTI9_5_IRQHandler", 16 + 37: "USART1_IRQHandler",
    16 + 39: "USART3_IRQHandler",
}
REQUIRED = {
    "vTaskStartScheduler", "xPortStartScheduler", "xPortSysTickHandler",
    "xTaskCreateStatic", "xQueueGenericCreateStatic", "xQueueGenericSendFromISR",
    "vApplicationGetIdleTaskMemory", "vApplicationStackOverflowHook",
    "yz_runtime_start", "yz_rx_from_isr", "yz_control_step", "yz_control_commit",
    "yz_motion_tick", "yz_count_rotor", "yz_imu_feed", "yz_imu_yaw",
    "yz_board_imu_read", "yz_runtime_status", "yz_standalone_status",
}
FORBIDDEN = {"xTaskCreate", "pvPortMalloc", "vPortFree", "yz_dap", "yz_keyboard_sample"}


def verify(elf, binary, prefix):
    table = subprocess.check_output([prefix+"nm", "--defined-only", elf], text=True)
    symbols = {}
    for row in table.splitlines():
        fields = row.split()
        if len(fields) == 3:
            address, kind, name = fields
            symbols[name] = (int(address, 16), kind)
    missing = (REQUIRED | set(VECTORS.values()) | {"_estack"}) - symbols.keys()
    extra = FORBIDDEN & symbols.keys()
    if missing or extra:
        raise SystemExit(f"Wrong target or configuration, missing {sorted(missing)}, unexpected {sorted(extra)}")
    data = binary.read_bytes()
    if not 4 * (max(VECTORS)+1) <= len(data) <= 1024*1024:
        raise SystemExit("Invalid image length for STM32F407IGH6")
    with tempfile.TemporaryDirectory() as directory:
        raw = Path(directory) / "from-elf.bin"
        subprocess.run([prefix+"objcopy", "-O", "binary", elf, raw], check=True)
        if raw.read_bytes() != data:
            raise SystemExit("ELF and BIN differ")
    words = struct.unpack_from(f"<{1+max(VECTORS)}I", data)
    if words[0] != symbols["_estack"][0] or words[0] != 0x20020000:
        raise SystemExit("Unexpected initial MSP")
    for index, name in VECTORS.items():
        addr, kind = symbols[name]
        if index != 1 and kind != "T":
            raise SystemExit(f"{name} must be a strong handler")
        if words[index] != (addr | 1) or not 0x08000000 <= addr < 0x08000000 + len(data):
            raise SystemExit(f"Incorrect vector {index} {name}")
    print(f"PASS F407 R5, {len(VECTORS)} handlers, MSP=0x{words[0]:08x}, "
          f"Reset=0x{words[1]:08x}, static RTOS objects, ELF/BIN match")
    print(f"{len(data)} bytes, sha256={sha256(data).hexdigest()}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf", type=Path, nargs="?",
                        default=Path(".pio/build/cboard_yz_rtos/firmware.elf"))
    parser.add_argument("--bin", type=Path, help="Defaults to the ELF path with a .bin extension")
    parser.add_argument("--prefix", default="arm-none-eabi-", help="Binutils path or triplet prefix")
    args = parser.parse_args()
    verify(args.elf, args.bin or args.elf.with_suffix(".bin"), args.prefix)
