"""Run board-mock tests with ARM GCC, unicorn 2 and pyelftools."""
import argparse
from pathlib import Path
import subprocess
import tempfile

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn.arm_const import (UC_CPU_ARM_CORTEX_M4, UC_ARM_REG_SP,
                               UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_PC)

root = Path(__file__).resolve().parents[1]
user = root / "simple_motor_driver/Core/User"


def run(elf, case):
    cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
    cpu.mem_map(0x10000, 0x100000)
    for segment in elf.iter_segments():
        if segment["p_type"] == "PT_LOAD":
            cpu.mem_write(segment["p_vaddr"], segment.data())
    sym = elf.get_section_by_name(".symtab")
    addr = sym.get_symbol_by_name("scenario")[0]["st_value"]
    cpu.mem_write(addr, case.to_bytes(4, "little"))
    cpu.reg_write(UC_ARM_REG_SP, 0x110000)
    cpu.reg_write(UC_ARM_REG_LR, 0x100001)
    cpu.emu_start(elf.header.e_entry | 1, 0x100000, count=30000000)
    if cpu.reg_read(UC_ARM_REG_PC) != 0x100000:
        raise RuntimeError("Test exceeded instruction budget")
    return cpu.reg_read(UC_ARM_REG_R0)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--cc", default="arm-none-eabi-gcc")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        output = Path(tmp) / "mock.elf"
        for mode, sign, count, extra in [(6, 1, 7, ["-DFOC_KEY2", "-DFOC_CONTINUOUS", "-DFOC_150RPM", "-DFOC_SMOOTH", "-DFOC_LOW_LATENCY", "-DFOC_RIPPLE", "-DEXPECT_VERSION=11"]),
                                         (6, 1, 7, ["-DFOC_KEY2", "-DFOC_CONTINUOUS", "-DFOC_150RPM", "-DFOC_SMOOTH", "-DFOC_LOW_LATENCY", "-DEXPECT_VERSION=10"]),
                                         (6, 1, 6, ["-DFOC_KEY2", "-DFOC_CONTINUOUS", "-DFOC_150RPM", "-DFOC_SMOOTH", "-DEXPECT_VERSION=9"]),
                                         (6, 1, 6, ["-DFOC_KEY2", "-DFOC_CONTINUOUS", "-DFOC_150RPM"]),
                                         (6, 1, 4, ["-DFOC_KEY2", "-DFOC_CONTINUOUS"]),
                                         (6, 1, 27, ["-DFOC_KEY2"]), (6, 1, 21, []),
                                         (6, -1, 21, []), (4, 1, 6, []), (5, 1, 11, [])]:
            test = "continuous_test.c" if "-DFOC_CONTINUOUS" in extra else "first_spin_test.c"
            subprocess.run([args.cc, "-mcpu=cortex-m4", "-mthumb", "-Os",
                            "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard", "-nostartfiles",
                            "--specs=nano.specs", "--specs=nosys.specs", "-Wl,-Ttext=0x20000,-e,main,--gc-sections",
                            f"-DMOTOR_EXPERIMENT={mode}", f"-DFOC_SIGN={sign}", *extra,
                            "-I.", root / "tests" / test, "App/first_spin.c",
                            "Control/angle_tracker.c", "Control/alignment.c",
                            "Control/svpwm.c", "Control/speed_loop.c", "Control/ripple.c", "Services/justfloat.c", "-lm", "-o", output],
                           cwd=user, check=True)
            with output.open("rb") as stream:
                elf = ELFFile(stream)
                for case in range(count):
                    result = run(elf, case)
                    if result:
                        raise RuntimeError((mode, sign, case, result))
                print(mode, sign, count, "passed")


if __name__ == "__main__":
    main()
