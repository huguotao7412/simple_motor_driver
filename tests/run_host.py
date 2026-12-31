"""Run the portable board-mock tests with the host GCC. No ARM tools needed."""
import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
user = root / "simple_motor_driver/Core/User"
spin = ["App/first_spin.c", "Control/angle_tracker.c", "Control/alignment.c",
        "Control/svpwm.c", "Control/speed_loop.c", "Services/justfloat.c"]
steady = ["-DFOC_KEY2", "-DFOC_CONTINUOUS"]
nine = [*steady, "-DFOC_150RPM"]
smooth = [*nine, "-DFOC_SMOOTH"]
fast = [*smooth, "-DFOC_LOW_LATENCY"]

# name, test file, scenario count, experiment, FOC_SIGN, extra defines
suites = [
    ("smooth-fast", "continuous_test.c", 7, 6, 1, [*fast, "-DEXPECT_VERSION=10"]),
    ("smooth", "continuous_test.c", 6, 6, 1, [*smooth, "-DEXPECT_VERSION=9"]),
    ("nine-speed", "continuous_test.c", 6, 6, 1, nine),
    ("continuous", "continuous_test.c", 4, 6, 1, steady),
    ("key2", "first_spin_test.c", 27, 6, 1, ["-DFOC_KEY2"]),
    ("positive", "first_spin_test.c", 21, 6, 1, []),
    ("negative", "first_spin_test.c", 21, 6, -1, []),
    ("first-spin", "first_spin_test.c", 6, 4, 1, []),
    ("alignment", "first_spin_test.c", 11, 5, 1, []),
]
# name, test file, sources. One plain main() each.
units = [
    ("speed-loop", "speed_loop_test.c", ["Control/speed_loop.c"]),
    ("encoder", "encoder_test.c", ["Devices/as5600/as5600.c", "Control/angle_tracker.c",
                                   "Services/justfloat.c"]),
]


def compile_test(cc, output, test, sources, flags):
    subprocess.run([cc, "-std=gnu11", "-O2", "-Wall", "-Werror", "-Wno-unused-function", *flags, "-I.",
                    root / "tests" / test, *sources, "-lm", "-o", output],
                   cwd=user, check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default="gcc")
    args = parser.parse_args()
    failures = 0
    with tempfile.TemporaryDirectory() as tmp:
        output = Path(tmp) / "test"
        for name, test, sources in units:
            compile_test(args.cc, output, test, sources, [])
            code = subprocess.run([output]).returncode
            failures += code != 0
            print(f"{name}: " + ("passed" if not code else f"failed, code {code}"))
        for name, test, count, mode, sign, extra in suites:
            flags = [f"-DMOTOR_EXPERIMENT={mode}", f"-DFOC_SIGN={sign}", *extra,
                     "-Dmain=scenario_main"]
            obj = Path(tmp) / "host_main.o"
            subprocess.run([args.cc, "-c", root / "tests/host_main.c", "-o", obj], check=True)
            compile_test(args.cc, output, test, [*spin, obj], flags)
            bad = {}
            for case in range(count):
                code = subprocess.run([output, str(case)]).returncode
                if code:
                    bad[case] = code
            failures += len(bad)
            print(f"{name}: {count - len(bad)}/{count} passed" +
                  (f", failed {{case: code}} {bad}" if bad else ""))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
