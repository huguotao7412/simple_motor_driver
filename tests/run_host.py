"""Run the portable board-mock tests with the host GCC. No ARM tools needed."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
user = root / "simple_motor_driver/Core/User"
spin = ["App/first_spin.c", "Control/angle_tracker.c", "Control/alignment.c",
        "Control/svpwm.c", "Control/speed_loop.c", "Control/ripple.c",
        "Services/justfloat.c"]
steady = ["-DFOC_KEY2", "-DFOC_CONTINUOUS"]
nine = [*steady, "-DFOC_150RPM"]
smooth = [*nine, "-DFOC_SMOOTH"]
fast = [*smooth, "-DFOC_LOW_LATENCY"]
ripple = [*fast, "-DFOC_RIPPLE"]
knob = ["App/knob.c", "Experiments/HapticKnob/haptic_knob.c", "Control/angle_tracker.c",
        "Control/svpwm.c", "Services/justfloat.c"]

# name, test file, scenario count, experiment, FOC_SIGN, extra defines
suites = [
    # Case times 10, plus 0 to 2 for the simulated rotor inertia.
    ("knob", "knob_test.c", [c * 10 + i for c in range(9) for i in range(3)], 7, 1, []),
    ("smooth-ripple", "continuous_test.c", 7, 6, 1, [*ripple, "-DEXPECT_VERSION=11"]),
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
    ("ripple", "ripple_test.c", ["Control/ripple.c", "Control/speed_loop.c"]),
    ("speed-loop", "speed_loop_test.c", ["Control/speed_loop.c"]),
    ("encoder", "encoder_test.c", ["Devices/as5600/as5600.c", "Control/angle_tracker.c",
                                   "Services/justfloat.c"]),
]


def compile_test(cc, output, test, sources, flags):
    subprocess.run([cc, "-std=gnu11", "-O2", "-Wall", "-Werror", "-Wno-unused-function", *flags, "-I.",
                    root / "tests" / test, *sources, "-lm", "-o", output],
                   cwd=user, check=True)


def run_unit(cc, tmp, name, test, sources):
    output = tmp / f"unit-{name}"
    compile_test(cc, output, test, sources, [])
    code = subprocess.run([output]).returncode
    return not code, f"{name}: " + ("passed" if not code else f"failed, code {code}")


def run_suite(cc, tmp, name, test, count, mode, sign, extra):
    flags = [f"-DMOTOR_EXPERIMENT={mode}", f"-DFOC_SIGN={sign}", *extra,
             "-Dmain=scenario_main"]
    output = tmp / f"suite-{name}"
    compile_test(cc, output, test, [*(knob if mode == 7 else spin), tmp / "host_main.o"], flags)
    cases = count if isinstance(count, list) else range(count)
    codes = {case: subprocess.run([output, str(case)]).returncode for case in cases}
    bad = {case: code for case, code in codes.items() if code}
    return not bad, (f"{name}: {len(cases) - len(bad)}/{len(cases)} passed" +
                     (f", failed {{case: code}} {bad}" if bad else ""))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default="gcc")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as folder, ThreadPoolExecutor(4) as pool:
        tmp = Path(folder)
        subprocess.run([args.cc, "-c", root / "tests/host_main.c", "-o",
                        tmp / "host_main.o"], check=True)
        jobs = [pool.submit(run_unit, args.cc, tmp, *unit) for unit in units]
        jobs += [pool.submit(run_suite, args.cc, tmp, *suite) for suite in suites]
        results = [job.result() for job in jobs]
    for _, line in results:
        print(line)
    return 0 if all(good for good, _ in results) else 1


if __name__ == "__main__":
    sys.exit(main())
