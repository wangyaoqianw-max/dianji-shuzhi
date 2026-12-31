"""Build and run host-only F06 tests. No serial or debugger access."""
from pathlib import Path
import subprocess
import tempfile
import sys

root = Path(__file__).resolve().parents[1]
includes = ["-Itests/host", "-I01_application"]
for folder in ("02_service", "03_platform", "04_implementation"):
    includes += ["-I" + str(p.relative_to(root)) for p in sorted({f.parent for f in (root/folder).rglob("*.h")})]
foc = ["04_implementation/impl_middleware/impl_foc/foc_algorithm/foc_algorithm.c",
       "04_implementation/impl_middleware/impl_foc/foc_control/foc_control.c"]
motor = foc + ["02_service/service_motor/service_motor.c"]
cases = {
    "spi_dma": ["-IDrivers/CMSIS/Include", "-IDrivers/CMSIS/Device/ST/STM32G4xx/Include"],
    "sleep_probe": ["-IDrivers/CMSIS/Include", "-IDrivers/CMSIS/Device/ST/STM32G4xx/Include"],
    "f06_fixed_pulse": ["02_service/service_command/service_command.c"],
    "f06_cal": ["01_application/f06_cal.c"],
    "control_feedback": motor + ["02_service/service_encoder/service_encoder.c",
                                 "04_implementation/impl_mcu/impl_encoder/mt6816.c"],
    "f06_start_still": [],
    "f06_spin": ["01_application/f06_spin.c"],
    "f06_start": ["-DF06_START_HOST_TEST"] + motor + ["01_application/f06_cal.c", "01_application/f06_alignment.c",
                          "01_application/f06_spin.c", "02_service/service_command/service_command.c",
                          "04_implementation/impl_mcu/impl_encoder/mt6816.c",
                          "02_service/service_calibration/service_calibration.c",
                          "02_service/cal00p_diag/cal00p_diag.c"]
}
cases["f06_q_step"] = ["-DF06_Q_STEP_BENCH", *cases["f06_start"]]
with tempfile.TemporaryDirectory() as tmp:
    for name, files in cases.items():
        exe = Path(tmp) / (name + ".exe")
        subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", *includes,
                        "tests/" + name + "_host_test.c", *files, "-lm", "-o", str(exe)],
                       cwd=root, check=True)
        subprocess.run([str(exe)], cwd=root, check=True)
subprocess.run([sys.executable, "-X", "utf8", "tests/test_f06_alignment_replay.py"],
               cwd=root, check=True)
