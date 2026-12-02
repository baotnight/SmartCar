"""编译真实control.cpp：双轮正向跟随、堵转/反相/可信超速停机与首故障锁存。

只替换时钟及硬件；不认可倒转，不允许在线换极性。START和STOP->START不清故障；
明确复位并修复对象后才重新发车。另只读校验两份历史CSV左+2/右-2的换算。
悬空轻微超速使用12月1日的反馈回放到旧版第一次清零，再切换至合成轮子模型。
模型中段来自13-34/14-03开环SHARP的独立左右220ms稳态窗，非旧混合最大速度模型。
提速场景使用12月1日落地日志中的45、50速度锚点，50以上使用合成外推。
低端死区、起转门槛、惯性、负载变化是合成假设；回放不是实车标定证明。
全部编译产物只写临时目录。
"""
from pathlib import Path
import csv
import math
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
COMPILER = shutil.which("g++")
BASE = ([COMPILER] if COMPILER else []) + [
    "-std=c++17", "-O2", "-Wall", "-Wextra", "-Wno-unused-parameter", "-pthread",
    "-I", str(ROOT / "tests/stubs"), "-I", str(ROOT / "app/inc"), "-I", str(ROOT / "driver/inc")]
COMMON = ["-DENCODER_LOG_ENABLE=0", "-DCONTROL_LANE_PREVIEW_ENABLE=0"]
LEGACY = ["-DENCODER_LEFT_SPEED_SCALE=-2.0", "-DENCODER_RIGHT_SPEED_SCALE=2.0"]


def run(args, timeout=180):
    return subprocess.run([str(x) for x in args], cwd=ROOT, capture_output=True,
                          text=True, encoding="utf-8", errors="replace", timeout=timeout)


def build(directory, extra):
    directory.mkdir()
    parking = directory / "parking.o"
    result = run(BASE + COMMON + extra + ["-DParking_MonotonicMs=Parking_RealMonotonicMs", "-c",
                 ROOT / "app/src/parking.cpp", "-o", parking])
    if result.returncode:
        raise RuntimeError("parking compile failed:\n" + result.stdout + result.stderr)
    exe = directory / "launch_replay.exe"
    result = run(BASE + COMMON + extra + [ROOT / "app/src/control.cpp", ROOT / "driver/src/protocol.cpp",
                 parking, ROOT / "tests/launch_replay.cpp", "-o", exe])
    if result.returncode:
        raise RuntimeError("control replay compile/link failed:\n" + result.stdout + result.stderr)
    return exe


def read_rows(path):
    with path.open(encoding="utf-8-sig", newline="") as handle:
        lines = (line.removeprefix("ENC,") for line in handle if line.strip() and not line.startswith("#"))
        return list(csv.DictReader(lines))


def cpp_round(value):
    return math.floor(value + .5) if value >= 0 else math.ceil(value - .5)


def verify_history():
    paths = [ROOT.parent / "图传上位机-new/encoder_logs" / name for name in (
        "enc_2026-11-27T14-15-00-189Z.csv", "enc_2026-11-27T14-32-37-410Z.csv")]
    for path in paths:
        if not path.is_file():
            raise RuntimeError("历史CSV缺失，不能声称已经校验：" + str(path))
        rows = read_rows(path)
        faults = [r for r in rows if r["fault"] == "encoder_reverse_left"]
        if not faults:
            raise AssertionError(f"{path.name}: missing recorded reverse-left fault")
        for wheel, old_scale, new_scale in (("l", -2, 2), ("r", 2, -2)):
            active = [r for r in rows if int(r["run"]) == 1 and int(r[f"pwm_{wheel}"]) != 0
                      and 3 <= abs(float(r[f"raw_{wheel}"])) <= 60]
            if not active:
                print(f"HISTORY {path.name} {wheel}: no driven nonzero raw; sign not inferred")
                continue
            old_match = sum(abs(int(r[f"speed_{wheel}"]) - cpp_round(float(r[f"raw_{wheel}"])*old_scale)) <= 1
                            for r in active) / len(active)
            corrected_positive = sum(float(r[f"raw_{wheel}"])*new_scale > 0 for r in active) / len(active)
            if old_match < .98 or corrected_positive < .95:
                raise AssertionError(f"{path.name} {wheel}: raw/history conversion inconsistent")
            print(f"HISTORY {path.name} {wheel}: samples={len(active)} old_scale_match={old_match:.3f} "
                  f"corrected_forward={corrected_positive:.3f}")
        # 故障当行PWM已归零，raw尚留前进方向；是历史换算错号的直接证据。
        first = faults[0]
        raw = float(first["raw_l"])
        if not (0 < raw <= 60 and int(first["speed_l"]) < 0 and cpp_round(2*raw) > 0):
            raise AssertionError(f"{path.name}: first fault is not explained by old left scale")
        print(f"HISTORY {path.name}: first fault raw_l={raw}, recorded={first['speed_l']}, "
              f"corrected={cpp_round(2*raw)}; historical fault preserved")


def bench_feedback(path):
    log = ROOT.parent / "图传上位机-new/encoder_logs/enc_2026-12-01T11-30-49-724Z.csv"
    # 第二次发车前一拍至首次双轮PWM清零，包含触发清零的反馈，不包含清零后的反馈。
    samples = [row for row in read_rows(log) if 10091 <= int(row["seq"]) <= 10245]
    if len(samples) != 155 or not all(row["run"] == "1" for row in samples[1:]):
        raise AssertionError(f"{log.name}: incomplete second launch")
    cutoff = samples[-1]
    if (cutoff["speed_l"], cutoff["speed_r"], cutoff["pwm_l"], cutoff["pwm_r"]) != ("22", "34", "0", "0"):
        raise AssertionError(f"{log.name}: second launch cutoff no longer matches measured data")
    with path.open("w", encoding="ascii") as output:
        for previous, row in zip(samples, samples[1:]):
            elapsed = int(row["ts_ms"]) - int(previous["ts_ms"])
            if not 0 < elapsed <= 20:
                raise AssertionError(f"{log.name}: unexpected gap in bench feedback")
            output.write(f"{elapsed} {row['raw_l']} {row['raw_r']}\n")


def main():
    if not COMPILER:
        raise RuntimeError("g++ required")
    verify_history()
    failures = 0
    with tempfile.TemporaryDirectory(prefix="car-launch-") as tmp:
        out = Path(tmp)
        current = build(out / "current", [])
        feedback = out / "bench_feedback.txt"
        bench_feedback(feedback)
        bench = run([current, "bench_overspeed", feedback])
        print(bench.stdout)
        if bench.returncode:
            print(bench.stderr)
            failures += 1
        speed = run([current, "fast_track"])
        print(speed.stdout)
        if speed.returncode:
            print(speed.stderr)
            failures += 1
        cases = [(name, base) for name in ("normal", "light_load", "heavy_load") for base in (25, 35, 40)]
        cases.append(("tight_curve", 20))
        cases += [(name, 35) for name in ("left_blocked", "right_blocked", "blocked", "left_motor",
                  "right_motor", "pair_inverted", "left_encoder", "right_encoder",
                  "overspeed_left", "overspeed_right")]
        for name, base in cases:
            result = run([current, name, "8", base])
            for line in result.stdout.splitlines():
                if line.startswith(("RESULT", "PASS:", "FAIL:")):
                    print(line)
            if result.returncode:
                print(result.stderr)
                print("\n".join(result.stdout.splitlines()[-8:]))
                failures += 1
        # 仅更改静态scale复现旧错号；仍然不允许控制器翻极性后继续跑。
        legacy = build(out / "legacy", LEGACY)
        result = run([legacy, "legacy_scale", "8", "35"])
        for line in result.stdout.splitlines():
            if line.startswith(("RESULT", "PASS:", "FAIL:")):
                print(line)
        if result.returncode:
            print(result.stderr)
            failures += 1
    print("ALL PASS: 23 real-control replays + 2 historical CSV checks" if not failures
          else f"FAILURES: {failures}")
    return bool(failures)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (RuntimeError, AssertionError, subprocess.TimeoutExpired) as exc:
        print(exc, file=sys.stderr)
        sys.exit(1)
