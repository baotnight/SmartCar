#!/usr/bin/env python3
"""从开环采集的 encoder_log.csv 提取“PWM -> 速度”对象模型，供闭环回放使用。

只使用稳态样本（PWM 连续 150ms 不变）以避开加减速瞬态；
输出两列 CSV：pwm,speed（单调不减，用于线性插值），并在 stderr 打印摘要。
"""
import argparse
import csv
import statistics
import sys

FIELDS = ["seq", "ts_ms", "run", "road", "speed_l", "speed_r",
          "raw_l", "raw_r", "pwm_l", "pwm_r", "ref", "servo", "fault"]


def load(path):
    rows = []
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
            row = dict(zip(FIELDS, [c.strip() for c in cells]))
            try:
                rows.append((int(row["run"]), int(row["pwm_l"]), int(row["pwm_r"]),
                             int(row["speed_l"]), int(row["speed_r"])))
            except ValueError:
                continue
    return rows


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
    parser.add_argument("path", help="开环采集的 encoder_log csv")
    parser.add_argument("--out", default="plant.csv", help="输出的 pwm,speed 表")
    parser.add_argument("--bin", type=float, default=50.0, help="PWM 分箱宽度")
    parser.add_argument("--min-samples", type=int, default=10, help="每箱最少样本数")
    parser.add_argument("--percentile", type=float, default=75.0, help="每箱取该分位（75=偏快的那一档）")
    parser.add_argument("--min-pwm", type=float, default=1000.0, help="低于该 PWM 的样本不建模（死区）")
    args = parser.parse_args()

    rows = steady(load(args.path))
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

