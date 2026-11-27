"""No vehicle connection. Compile real round-two control and vision code."""
from pathlib import Path
import shutil,subprocess,tempfile
root=Path(__file__).resolve().parents[1]
compiler=shutil.which("g++")
if not compiler:raise SystemExit("g++ required")
def run(args,cwd=root):
    result=subprocess.run([str(x) for x in args],cwd=cwd,capture_output=True,text=True,encoding="utf-8",errors="replace",timeout=60)
    if result.returncode:
        print(result.stdout,result.stderr);raise SystemExit(result.returncode)
    for line in result.stdout.splitlines():
        if line.startswith("PASS:"):print(line)
    if result.stderr:print(result.stderr)
with tempfile.TemporaryDirectory(prefix="car-round2-") as temporary:
    out=Path(temporary)
    flags=[compiler,"-std=c++17","-O2","-Wall","-Wextra","-Werror","-Wno-unused-parameter","-pthread",
           "-I",root/"tests/stubs","-I",root/"app/inc","-I",root/"driver/inc"]
    competition=["-DROUND2_COMPETITION_MODE=1","-DROUND2_MODEL_ENABLE=1"]
    run(flags+competition+[root/"app/src/parking.cpp",root/"tests/round2_parking_test.cpp","-o",out/"parking.exe"])
    run([out/"parking.exe"])
    run(flags+competition+["-DParking_MonotonicMs=Parking_RealMonotonicMs","-c",root/"app/src/parking.cpp","-o",out/"parking.o"])
    run(flags+competition+["-DCONTROL_LANE_PREVIEW_ENABLE=0","-DENCODER_LOG_ENABLE=0",root/"app/src/control.cpp",root/"driver/src/protocol.cpp",
               root/"tests/round2_control_test.cpp",out/"parking.o","-o",out/"control.exe"])
    run([out/"control.exe"])
    vision=["-DIMAGE_ALGORITHM_ONLY=1","-DPARKING_ENABLE=0","-DROUND2_MODEL_ENABLE=0"]
    run(flags+vision+[root/"app/src/image.cpp",root/"app/src/crossing.cpp",root/"app/src/obstacle.cpp",
                     root/"tests/obstacle_test.cpp","-o",out/"obstacle.exe"])
    run([out/"obstacle.exe"])
    run(flags+vision+["-DOBSTACLE_AVOID_ENABLE=0","-fsyntax-only",root/"app/src/image.cpp",root/"app/src/obstacle.cpp"])
    mocked=[compiler,"-std=c++17","-O2","-Wall","-Wextra","-Werror","-Wno-unused-parameter","-pthread",
            "-I",root/"tests/round2_stubs","-I",root/"app/inc","-I",root/"driver/inc"]
    run(mocked+competition+[root/"app/src/model.cpp",root/"tests/model_wrapper_test.cpp","-o",out/"model.exe"])
    run([out/"model.exe"],cwd=out)
    run(mocked+competition+[root/"app/src/init.cpp",root/"tests/startup_model_failure_test.cpp","-o",out/"startup.exe"])
    run([out/"startup.exe"],cwd=out)
    source=(root/"app/src/main.cpp").read_text(encoding="utf-8")
    start=source.index("static std::future<ModelResult>")
    end=source.index("#endif",start)
    (out/"round2_async.inc").write_text(source[start:end],encoding="utf-8")
    run(mocked+competition+["-I",out,root/"tests/model_async_test.cpp","-o",out/"async.exe"])
    run([out/"async.exe"])
    run(mocked+competition+["-fsyntax-only",root/"app/src/main.cpp",root/"app/src/init.cpp"])
    run(mocked+["-DROUND2_COMPETITION_MODE=0","-fsyntax-only",root/"app/src/main.cpp",root/"app/src/init.cpp",root/"app/src/model.cpp"])
    print("PASS: competition/debug main and init syntax, obstacle macro fallback")
