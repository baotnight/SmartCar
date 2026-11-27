"""Host simulations using real parking/control/protocol code; no car connection."""
from pathlib import Path
import shutil
import subprocess
import tempfile
root = Path(__file__).resolve().parents[1]
compiler = shutil.which("g++")
if not compiler:
    raise SystemExit("g++ is required")
def run(args):
    result = subprocess.run([str(a) for a in args], cwd=root, capture_output=True,
                            text=True, encoding="utf-8", errors="replace")
    if result.returncode:
        print(result.stdout, result.stderr)
        raise SystemExit(result.returncode)
    for line in result.stdout.splitlines():
        if line.startswith("PASS:"): print(line)
    if result.stderr: print(result.stderr)
with tempfile.TemporaryDirectory(prefix="car-parking-") as directory:
    out = Path(directory)
    flags = [compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter", "-pthread",
             "-DROUND2_COMPETITION_MODE=0", "-I", root/"tests/stubs", "-I", root/"app/inc", "-I", root/"driver/inc"]
    run(flags + [root/"app/src/parking.cpp", root/"tests/parking_test.cpp", "-o", out/"parking.exe"])
    run([out/"parking.exe"])
    for enabled in (0, 1):
        definitions = [f"-DPARKING_ENABLE={enabled}", "-DENCODER_ENABLE=0"]
        run(flags+definitions+["-DParking_MonotonicMs=Parking_RealMonotonicMs", "-c",
                               root/"app/src/parking.cpp", "-o", out/"parking.o"])
        for ring, finish in ((0,0),(0,1),(1,0),(1,1)):
            run(flags+definitions+[f"-DPARKING_RING_ENABLE={ring}",f"-DPARKING_FINISH_ENABLE={finish}",
                                   "-fsyntax-only",root/"app/src/control.cpp"])
        run(flags+definitions+[root/"app/src/control.cpp",root/"driver/src/protocol.cpp",
                               root/"tests/control_parking_test.cpp",out/"parking.o","-o",out/"control.exe"])
        run([out/"control.exe"])
        run(flags+definitions+["-DPARKING_DIAGNOSTICS_ENABLE=0","-fsyntax-only",
                               root/"app/src/control.cpp",root/"app/src/parking.cpp"])
    print("PASS: no-encoder macro combinations and diagnostics-off compile")
    for enabled in (0, 1):
        definitions = [f"-DPARKING_ENABLE={enabled}", "-DENCODER_ENABLE=1", "-DMOTOR_CLOSED_LOOP=1",
                       "-DENCODER_LOG_ENABLE=0"]  # 主机测试用假编码器，不编译采样线程
        run(flags+definitions+["-DParking_MonotonicMs=Parking_RealMonotonicMs", "-c",
                               root/"app/src/parking.cpp", "-o", out/"parking.o"])
        run(flags+definitions+[root/"app/src/control.cpp",root/"driver/src/protocol.cpp",
                               root/"tests/encoder_control_test.cpp",out/"parking.o","-o",out/"encoder.exe"])
        run([out/"encoder.exe"])
    run(flags+["-DENCODER_ENABLE=1","-DMOTOR_CLOSED_LOOP=0","-fsyntax-only",root/"app/src/control.cpp"])
    run(flags+["-DCONTROL_ADAPTIVE_SPEED_ENABLE=0","-fsyntax-only",root/"app/src/control.cpp"])
    run(flags+["-DIMAGE_ALGORITHM_ONLY=1","-fsyntax-only",root/"app/src/control.cpp"])
    for closed in (0, 1):
        # 开环默认不再因编码器失败拒绝启动；闭环必须拒绝。两种配置都要验证。
        run(flags+["-DIMAGE_ALGORITHM_ONLY=1",f"-DMOTOR_CLOSED_LOOP={closed}",
                   root/"app/src/init.cpp",root/"driver/src/encoder_driver.cpp",
                   root/"tests/encoder_hardware_test.cpp","-o",out/f"hardware{closed}.exe"])
        run([out/f"hardware{closed}.exe"])
    print("PASS: encoder/open-loop fallback and adaptive-speed-off compile")
