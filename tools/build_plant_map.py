#!/usr/bin/env python3
"""从开环采集的 encoder_log.csv 提取“PWM -> 速度”对象模型，供闭环回放使用。

默认输出兼容旧回放的 pwm,speed CSV。--per-wheel 根据原始编码器数据
输出分轮、分赛道状态的稳态测量和起步观测 JSON。
"""
import argparse
import csv
import json
import math
import statistics
import sys
from collections import defaultdict, namedtuple
from pathlib import Path

FIELDS = ["seq", "ts_ms", "run", "road", "speed_l", "speed_r",
          "raw_l", "raw_r", "pwm_l", "pwm_r", "ref", "servo", "fault"]


def read_rows(path):
    with open(path, "r", encoding="utf-8-sig", newline="") as handle:
        for line in handle:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            if line.startswith("ENC,"):
                line = line[4:]
            cells = next(csv.reader([line]))
            if len(cells) < len(FIELDS) or cells[0] == "seq":
                continue
            yield dict(zip(FIELDS, [c.strip() for c in cells]))


def load(path):
    rows = []
    for row in read_rows(path):
        try:
            rows.append((int(row["run"]), int(row["pwm_l"]), int(row["pwm_r"]),
                         int(row["speed_l"]), int(row["speed_r"])))
        except ValueError:
            continue
    return rows


Sample = namedtuple("Sample", "seq time run road pwm raw reference fault")
WHEELS = ("left", "right")
FORWARD_SCALE = (2.0, -2.0)
# 现有日志中开环 ref 记录 PWM 基准，闭环 ref 记录目标速度。
MIN_OPEN_LOOP_REFERENCE = 1000.0
MAX_SAMPLE_GAP_MS = 25
WINDOW_MS = 220
MIN_STEADY_PWM = 300
MIN_STEADY_SPEED = 1.0
PWM_SPAN = 12
SPEED_SPAN = 8.0
START_SEARCH_MS = 440
START_HOLD_MS = 45
START_SPEED = 5.0
START_SPEED_CHANGE = 4.0
MAX_RAW_SPEED = 60.0


def wheel_samples(path):
    for row in read_rows(path):
        try:
            yield Sample(
                int(row["seq"]), int(row["ts_ms"]), int(row["run"]), row["road"],
                (int(row["pwm_l"]), int(row["pwm_r"])),
                (float(row["raw_l"]), float(row["raw_r"])),
                float(row["ref"]), row["fault"],
            )
        except ValueError:
            continue


def consecutive(previous, sample):
    return (previous is not None and sample.seq == previous.seq + 1
            and 0 < sample.time - previous.time <= MAX_SAMPLE_GAP_MS)


def forward_speed(sample, wheel):
    raw = sample.raw[wheel]
    if not math.isfinite(raw) or abs(raw) >= MAX_RAW_SPEED:
        return None
    return raw * FORWARD_SCALE[wheel]


def add_window(window, buckets, bin_width, source):
    for wheel, name in enumerate(WHEELS):
        pwm = [sample.pwm[wheel] for sample in window]
        speeds = [forward_speed(sample, wheel) for sample in window]
        if min(pwm) <= MIN_STEADY_PWM or max(pwm) - min(pwm) > PWM_SPAN:
            continue
        if any(speed is None or speed < MIN_STEADY_SPEED for speed in speeds):
            continue
        speed_span = max(speeds) - min(speeds)
        if not 0.0 < speed_span <= SPEED_SPAN:
            continue
        median_pwm = statistics.median(pwm)
        key = (window[0].road, name, int(median_pwm // bin_width) * bin_width)
        buckets[key].append((median_pwm, statistics.median(speeds), source))


def observe_start(window, baseline, wheel):
    first_motion = None
    changed_since_first_motion = False
    for sample in window:
        speed = forward_speed(sample, wheel)
        change = abs(sample.raw[wheel] - baseline.raw[wheel]) * abs(FORWARD_SCALE[wheel])
        if (sample.pwm[wheel] <= 0 or speed is None or speed < START_SPEED
                or not math.isfinite(change) or change < START_SPEED_CHANGE):
            first_motion = None
            changed_since_first_motion = False
            continue
        if first_motion is None:
            first_motion = sample
        elif sample.raw[wheel] != first_motion.raw[wheel]:
            changed_since_first_motion = True
        if changed_since_first_motion and sample.time - first_motion.time >= START_HOLD_MS:
            return {"pwm": first_motion.pwm[wheel],
                    "time_ms": first_motion.time - window[0].time}
    return None


def summarize_start(window, baseline):
    return {"timestamp_ms": window[0].time,
            **{name: observe_start(window, baseline, wheel) for wheel, name in enumerate(WHEELS)}}


def measure_file(path, buckets, bin_width):
    starts = []
    steady_window = []
    start_window = []
    start_baseline = None
    previous = None
    source_name = Path(path).name
    source = {"file": str(path), "open_loop_running_rows": 0,
              "other_running_rows": 0, "starts": starts}
    for sample in wheel_samples(path):
        continuous = consecutive(previous, sample)
        open_loop = sample.run == 1 and sample.reference >= MIN_OPEN_LOOP_REFERENCE
        usable = open_loop and sample.fault == "none"
        if sample.run == 1:
            count = "open_loop_running_rows" if open_loop else "other_running_rows"
            source[count] += 1

        if start_window and (not continuous or not usable
                             or sample.time - start_window[0].time > START_SEARCH_MS):
            starts.append(summarize_start(start_window, start_baseline))
            start_window.clear()
        if usable and continuous and previous.run == 0 and max(map(abs, previous.pwm)) == 0:
            start_baseline = previous
            start_window.append(sample)
        elif start_window:
            start_window.append(sample)

        if not usable or not continuous or (steady_window and sample.road != steady_window[0].road):
            steady_window.clear()
        if usable:
            steady_window.append(sample)
            if sample.time - steady_window[0].time >= WINDOW_MS:
                add_window(steady_window, buckets, bin_width, source_name)
                steady_window.clear()
        previous = sample
    if start_window:
        starts.append(summarize_start(start_window, start_baseline))
    return source


def per_wheel_report(args):
    buckets = defaultdict(list)
    files = [measure_file(path, buckets, args.bin) for path in args.path]
    points = []
    for (road, wheel, bucket), measurements in sorted(buckets.items()):
        if len(measurements) < args.min_samples:
            continue
        pwm, speed, sources = zip(*measurements)
        points.append({"road": road, "wheel": wheel, "pwm_bucket": bucket,
                       "pwm": statistics.median(pwm), "speed": round(statistics.median(speed), 2),
                       "windows": len(measurements), "logs": sorted(set(sources))})
    report = {
        "filters": {"min_open_loop_reference": MIN_OPEN_LOOP_REFERENCE,
                    "forward_scale": dict(zip(WHEELS, FORWARD_SCALE)),
                    "steady_window_ms": WINDOW_MS, "max_gap_ms": MAX_SAMPLE_GAP_MS,
                    "min_pwm_exclusive": MIN_STEADY_PWM,
                    "min_speed": MIN_STEADY_SPEED, "max_raw_exclusive": MAX_RAW_SPEED,
                    "max_pwm_span": PWM_SPAN, "max_speed_span": SPEED_SPAN,
                    "reject_constant_raw": True,
                    "start_search_ms": START_SEARCH_MS, "start_hold_ms": START_HOLD_MS,
                    "start_speed": START_SPEED, "start_speed_change": START_SPEED_CHANGE},
        "start_note": "记录首次持续转动时的实际 PWM，逐档静止起步测试才能确定静摩擦门槛。",
        "sources": files,
        "steady_points": points,
    }
    output = json.dumps(report, ensure_ascii=False, indent=2)
    if args.out:
        Path(args.out).write_text(output + "\n", encoding="utf-8")
    else:
        print(output)
    return 0


def steady(rows, hold=30):
    out = []
    stable = 0
    prev = None
    for row in rows:
        if prev is not None and abs(row[1] - prev[1]) <= 2 and abs(row[2] - prev[2]) <= 2:
            stable += 1
        else:
            stable = 0
        if stable >= hold and row[0] == 1:
            out.append(row)
        prev = row
    return out


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("path", nargs="+", help="采集的 encoder_log CSV")
    parser.add_argument("--out", help="输出文件（默认旧模式写 plant.csv，分轮模式写到终端）")
    parser.add_argument("--per-wheel", action="store_true", help="输出分轮稳态数据和起步观测 JSON")
    parser.add_argument("--bin", type=float, default=50.0, help="PWM 分箱宽度")
    parser.add_argument("--min-samples", type=int, help="每箱最少样本数（旧模式默认 10，分轮模式按窗口计，默认 3）")
    parser.add_argument("--percentile", type=float, default=75.0, help="每箱取该分位（75=偏快的那一档）")
    parser.add_argument("--min-pwm", type=float, default=1000.0, help="旧模式不使用低于该 PWM 的样本")
    args = parser.parse_args()

    args.min_samples = args.min_samples if args.min_samples is not None else (3 if args.per_wheel else 10)
    if args.bin <= 0 or not math.isfinite(args.bin) or args.min_samples <= 0:
        parser.error("--bin 和 --min-samples 必须为正数")
    if args.per_wheel:
        return per_wheel_report(args)
    if len(args.path) != 1:
        parser.error("读取多个日志时请使用 --per-wheel")
    args.out = args.out or "plant.csv"
    rows = steady(load(args.path[0]))
    if not rows:
        print("没有稳态样本", file=sys.stderr)
        return 1

    buckets = {}
    for _, pwm_l, pwm_r, speed_l, speed_r in rows:
        pwm = max(abs(pwm_l), abs(pwm_r))
        speed = max(abs(speed_l), abs(speed_r))
        if pwm < args.min_pwm:
            continue
        key = int(pwm // args.bin) * args.bin
        buckets.setdefault(key, []).append(speed)

    points = [(0.0, 0.0), (args.min_pwm - 50.0, 0.0)]
    for pwm in sorted(buckets):
        values = buckets[pwm]
        if len(values) < args.min_samples:
            continue
        ordered = sorted(values)
        index = min(len(ordered) - 1, int(len(ordered) * args.percentile / 100.0))
        points.append((float(pwm), float(ordered[index])))

    # 单调化：低速段不允许出现下滑，否则回放会自激
    monotone = []
    high = 0.0
    for pwm, speed in points:
        high = max(high, speed)
        monotone.append((pwm, high))

    with open(args.out, "w", encoding="utf-8", newline="") as handle:
        handle.write("pwm,speed\n")
        for pwm, speed in monotone:
            handle.write(f"{pwm:.1f},{speed:.1f}\n")

    print(f"稳态样本 {len(rows)} 个，模型点 {len(monotone)} 个 -> {args.out}", file=sys.stderr)
    for pwm, speed in monotone:
        print(f"  pwm={pwm:6.0f}  speed={speed:5.1f}", file=sys.stderr)
    top = monotone[-1]
    print(f"饱和速度约 {top[1]:.1f}（pwm {top[0]:.0f}）", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())

