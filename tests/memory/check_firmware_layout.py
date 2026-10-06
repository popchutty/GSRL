"""Check the linked firmware and emulate reset memory initialization.

Requires pyelftools and unicorn. This is software validation, not board proof.
Run with a freshly built gimbal ELF; see docs/gimbal_microros.md.
"""

import argparse
from pathlib import Path
import struct

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_MCLASS, UC_MODE_THUMB, UC_HOOK_CODE
from unicorn import UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE


def check(path):
    assert path.is_file(), "Firmware ELF is missing: resolve the link failure first"
    with path.open("rb") as source:
        elf = ELFFile(source)
        symbols = {
            symbol.name: symbol["st_value"]
            for symbol in elf.get_section_by_name(".symtab").iter_symbols()
        }
        data = elf.get_section_by_name(".ccmram")
        bss = elf.get_section_by_name(".ccmbss")
        assert data is not None and data["sh_size"] > 0, "ROS type data is not in CCM"
        assert bss is not None and bss["sh_type"] == "SHT_NOBITS", "CCM BSS must be NOLOAD"
        for name in (".ccmram", ".ccmbss"):
            section = elf.get_section_by_name(name)
            assert 0x10000000 <= section["sh_addr"]
            assert section["sh_addr"] + section["sh_size"] <= 0x10010000
        for name in ("ucHeap", "UserRxBufferFS", "UserTxBufferFS", "custom_sessions"):
            assert 0x20000000 <= symbols[name] < 0x20020000, f"{name} left DMA-capable SRAM"
        assert 0x20000000 <= symbols["_end"]
        assert symbols["_end"] + symbols["_Min_Heap_Size"] <= (
            symbols["_estack"] - symbols["_Min_Stack_Size"]
        ), "Heap/stack reservation overlaps"
        assert symbols["_estack"] == 0x20020000

        cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        for address, size in ((0x08000000, 0x100000), (0x20000000, 0x20000),
                              (0x10000000, 0x10000), (0x40023000, 0x1000),
                              (0xE000E000, 0x1000)):
            cpu.mem_map(address, size)
        cpu.mem_write(0x20000000, b"\xa5" * 0x20000)
        cpu.mem_write(0x10000000, b"\xa5" * 0x10000)
        for segment in elf.iter_segments():
            if segment["p_type"] == "PT_LOAD" and segment["p_filesz"]:
                address = segment["p_paddr"]
                assert 0x08000000 <= address < 0x08100000
                cpu.mem_write(address, segment.data())

    constructors_reached = []

    def before_instruction(emulator, address, size, context):
        if address == (symbols["__libc_init_array"] & ~1):
            constructors_reached.append(True)
            emulator.emu_stop()

    def ccm_access(emulator, access, address, size, value, context):
        clock = struct.unpack("<I", emulator.mem_read(0x40023830, 4))[0]
        assert clock & (1 << 20), "CCM accessed before enabling its clock"

    cpu.hook_add(UC_HOOK_CODE, before_instruction)
    cpu.hook_add(UC_HOOK_MEM_READ | UC_HOOK_MEM_WRITE, ccm_access,
                 begin=0x10000000, end=0x1000FFFF)
    cpu.emu_start(symbols["Reset_Handler"] | 1, 0, count=200000)
    assert constructors_reached, "Reset did not reach static constructors"
    for start, end, load in (("_sdata", "_edata", "_sidata"),
                             ("_sccmram", "_eccmram", "_siccmram")):
        size = symbols[end] - symbols[start]
        assert cpu.mem_read(symbols[start], size) == cpu.mem_read(symbols[load], size), (
            f"Reset did not copy {start} from flash"
        )
    for start, end in (("_sbss", "_ebss"), ("_sccmbss", "_eccmbss")):
        size = symbols[end] - symbols[start]
        assert cpu.mem_read(symbols[start], size) == bytes(size), (
            f"Reset did not zero {start}"
        )
    print(f"PASS memory layout; CCM data={data['sh_size']} B, BSS={bss['sh_size']} B")
    print("PASS reset emulation: clock enabled, data copied, BSS zeroed before constructors")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf", type=Path)
    check(parser.parse_args().elf)
