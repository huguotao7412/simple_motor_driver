"""Cross-compile and link the F407 firmware without flashing it."""
import argparse
from pathlib import Path
import subprocess
import shutil
import tempfile

project = Path(__file__).resolve().parents[1] / "simple_motor_driver"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default="arm-none-eabi-gcc")
    parser.add_argument("--hex", type=Path, help="Also export a Release Intel HEX file")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--hand-turn", action="store_true")
    mode.add_argument("--foc", choices=["positive", "negative", "key2", "continuous", "150rpm", "smooth", "smooth-fast",
                                       "smooth-ripple"])
    mode.add_argument("--first-spin", action="store_true", help="Build the KEY0 hold-to-run experiment")
    mode.add_argument("--alignment", action="store_true", help="Build the electrical alignment experiment")
    mode.add_argument("--knob", action="store_true", help="Build the haptic knob experiment")
    args = parser.parse_args()
    sources = sorted(project.glob("Core/**/*.c"))
    sources += sorted(project.glob("Drivers/STM32F4xx_HAL_Driver/Src/*.c"))
    sources += sorted(project.glob("Core/Startup/*.s"))
    flags = [
        "-mcpu=cortex-m4", "-mthumb", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard",
        "-std=gnu11", "-DUSE_HAL_DRIVER", "-DSTM32F407xx",
        "-ICore/Inc", "-IDrivers/STM32F4xx_HAL_Driver/Inc",
        "-IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy",
        "-IDrivers/CMSIS/Device/ST/STM32F4xx/Include", "-IDrivers/CMSIS/Include",
        "-Wall", "-ffunction-sections", "-fdata-sections", "--specs=nano.specs",
        "--specs=nosys.specs", "-TSTM32F407ZGTX_FLASH.ld", "-Wl,--gc-sections",
    ]
    if args.hand_turn:
        flags.append("-DMOTOR_EXPERIMENT=2")
    # Each step builds on the previous one and reports its own I0.
    steps = {"key2": 1, "continuous": 2, "150rpm": 3, "smooth": 4, "smooth-fast": 5,
             "smooth-ripple": 6}
    defines = ["-DFOC_KEY2", "-DFOC_CONTINUOUS", "-DFOC_150RPM", "-DFOC_SMOOTH",
               "-DFOC_LOW_LATENCY", "-DFOC_RIPPLE"]
    if args.foc:
        flags.extend(["-DMOTOR_EXPERIMENT=6", "-DFOC_SIGN=" + ("-1" if args.foc == "negative" else "1")])
        flags.extend(defines[:steps.get(args.foc, 0)])
    if args.first_spin:
        flags.append("-DMOTOR_EXPERIMENT=4")
    if args.knob:
        flags.append("-DMOTOR_EXPERIMENT=7")
    if args.alignment:
        flags.append("-DMOTOR_EXPERIMENT=5")
    with tempfile.TemporaryDirectory() as tmp:
        for mode, options in [("Debug", ["-DDEBUG", "-O0", "-g3"]), ("Release", ["-Os"])]:
            output = Path(tmp) / (mode + ".elf")
            subprocess.run([args.cc, *flags, *options, *[s.relative_to(project) for s in sources],
                            "-lm", "-o", output], cwd=project, check=True)
            print(mode, "linked", len(sources), "sources")
            if args.hex and mode == "Release":
                cc = Path(shutil.which(args.cc))
                objcopy = cc.with_name(cc.name.replace("gcc", "objcopy"))
                args.hex.parent.mkdir(parents=True, exist_ok=True)
                subprocess.run([objcopy, "-O", "ihex", output, args.hex], check=True)


if __name__ == "__main__":
    main()
