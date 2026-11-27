#!/usr/bin/env python3
"""分析 5ms 编码器采样日志（ENC,...），用于开环标定与闭环参数校核。

数据来源二选一：
  * 上位机：run.js 把车端批量上行的 ENC 行落到 图传上位机-new/encoder_logs/enc_*.csv
  * 车端：  enc_log.csv（ENCODER_LOG_PATH），scp 取回

用法：
    python tools/analyze_encoder_log.py encoder_logs/enc_2026-11-27T12-00-00.csv
    python tools/analyze_encoder_log.py 图传上位机-new/encoder_logs --out report.md
    python tools/analyze_encoder_log.py enc_log.csv --ff-pwm 2500 --start-pwm 5000

输出：终端报告；带 --out 时另外写一份 Markdown。
"""
import argparse
import csv
import math
import statistics
import sys
from pathlib import Path

FIELDS = ["seq", "ts_ms", "run", "road", "speed_l", "speed_r", "raw_l", "raw_r",
          "pwm_l", "pwm_r", "ref", "servo", "fault"]


def parse_row(row):
    # 车端行以 "ENC," 开头；上位机落盘时已去掉前缀，两种都兼容。
    if "ENC" in row and not row.get("seq"):
        return None
    out = {}
    for key in FIELDS:
        value = row.get(key)
        if value is None:
            return None
        value = str(value).strip()
        if key in ("run", "seq"):
            out[key] = int(float(value))
        elif key == "ts_ms":
            out[key] = int(float(value))
        elif key in ("road", "fault"):
            out[key] = value
        else:
            try:
                out[key] = float(value)
            except ValueError:
                return None
    return out


def load(path):
    """按 seq 回绕切分进程会话；同一会话内 seq 重复视为传输重复并丢弃。"""
    samples = []
    seen = set()
    session = 0
    last_seq = None
    last_ts = None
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
            sample = parse_row(row)
            if not sample:
                continue
            ts = sample["ts_ms"]
            # 车端进程重启后 seq 从 0 重新计数，ts 也可能回退：切新会话。
            if last_seq is not None and (sample["seq"] <= last_seq or ts < last_ts):
                session += 1
                seen.clear()
            if sample["seq"] in seen:
                continue
            seen.add(sample["seq"])
            sample["session"] = session
            samples.append(sample)
            last_seq = sample["seq"]
            last_ts = ts
    samples.sort(key=lambda s: s["ts_ms"])
    return samples


def fmt(value, digits=2):
    if value is None or (isinstance(value, float) and (math.isnan(value) or math.isinf(value))):
        return "--"
    return f"{value:.{digits}f}"


def basic(samples):
    ts = [s["ts_ms"] for s in samples]
    dts = [b - a for a, b in zip(ts, ts[1:]) if b > a]
    gaps = [d for d in dts if d > 8]
    return {
        "count": len(samples),
        "sessions": len({s["session"] for s in samples}),
        "duration_s": (ts[-1] - ts[0]) / 1000.0 if len(ts) > 1 else 0.0,
        "dt_median_ms": statistics.median(dts) if dts else None,
        "dt_p95_ms": sorted(dts)[int(len(dts) * 0.95)] if dts else None,
        "gaps": len(gaps),
        "max_gap_ms": max(gaps) if gaps else (max(dts) if dts else None),
    }


def robust_stats(values):
    """中位数 + 稳健标准差（1.4826×MAD），避免上电首拍尖峰污染。"""
    if not values:
        return 0.0, 0.0
    median = statistics.median(values)
    deviations = [abs(v - median) for v in values]
    mad = statistics.median(deviations)
    return median, 1.4826 * mad


def zero_stats(samples, settle_ms=200, sane=200.0):
    """只用“PWM 已经为 0 超过 settle_ms”的样本，排除滑行段与单拍尖峰。"""
    idle = []
    last_change = None
    last_pwm = None
    for s in samples:
        pwm = max(abs(s["pwm_l"]), abs(s["pwm_r"]))
        if last_pwm is None or abs(pwm - last_pwm) > 50:
            last_change = s["ts_ms"]
            last_pwm = pwm
        if s["run"] != 0 or pwm >= 1:
            continue
        if last_change is None or s["ts_ms"] - last_change < settle_ms:
            continue
        if abs(s["speed_l"]) > sane or abs(s["speed_r"]) > sane:
            continue
        idle.append(s)
    if not idle:
        return None

    def stats(key):
        return robust_stats([s[key] for s in idle])

    return {
        "count": len(idle),
        "speed_l": stats("speed_l"),
        "speed_r": stats("speed_r"),
        "raw_l": stats("raw_l"),
        "raw_r": stats("raw_r"),
    }


def steady_samples(samples, hold=30):
    """只保留 PWM 连续 hold 拍（默认 150ms）不变的样本，用于 PWM→速度建模。"""
    out = []
    stable = 0
    prev = None
    for s in samples:
        if prev is not None and abs(s["pwm_l"] - prev["pwm_l"]) <= 2 and abs(s["pwm_r"] - prev["pwm_r"]) <= 2:
            stable += 1
        else:
            stable = 0
        if stable >= hold:
            out.append(s)
        prev = s
    return out


def moving(samples, min_pwm=300.0):
    return [s for s in samples if s["run"] != 0 and (abs(s["pwm_l"]) >= min_pwm or abs(s["pwm_r"]) >= min_pwm)]


def direction(samples):
    drive = moving(samples)
    if not drive:
        return None

    def share(key):
        values = [s[key] for s in drive if abs(s[key]) > 0.5]
        positive = sum(1 for v in values if v > 0)
        return positive, len(values)

    pos_l, total_l = share("speed_l")
    pos_r, total_r = share("speed_r")
    raw_pos_l, _ = share("raw_l")
    raw_pos_r, _ = share("raw_r")
    return {
        "count": len(drive),
        "nonzero_l": total_l,
        "nonzero_r": total_r,
        "speed_pos_ratio_l": pos_l / total_l if total_l else 0.0,
        "speed_pos_ratio_r": pos_r / total_r if total_r else 0.0,
        "raw_pos_ratio_l": raw_pos_l / total_l if total_l else 0.0,
        "raw_pos_ratio_r": raw_pos_r / total_r if total_r else 0.0,
        "mean_speed_l": statistics.fmean(s["speed_l"] for s in drive),
        "mean_speed_r": statistics.fmean(s["speed_r"] for s in drive),
    }


def pwm_bins(samples, step=500.0):
    bins = {}
    for s in samples:
        if s["run"] == 0:
            continue
        pwm = max(abs(s["pwm_l"]), abs(s["pwm_r"]))
        if pwm < 1:
            continue
        key = int(pwm // step) * int(step)
        bins.setdefault(key, []).append(max(abs(s["speed_l"]), abs(s["speed_r"])))
    table = []
    for key in sorted(bins):
        values = bins[key]
        table.append({
            "low": float(key),
            "high": float(key) + step,
            "pwm": key + step / 2.0,
            "count": len(values),
            "median_speed": statistics.median(values),
            "mean_speed": statistics.fmean(values),
        })
    return table


def estimate_deadband(table, min_count=5, min_speed=0.5):
    """第一个“已起转”分箱与上一个分箱之间即死区区间，取中点作为估计值。"""
    previous = None
    for row in table:
        if row["count"] < min_count:
            continue
        if row["median_speed"] >= min_speed:
            low = previous["high"] if previous else max(0.0, row["low"] - 250.0)
            return {
                "estimate": 0.5 * (low + row["low"]),
                "low": low,
                "high": row["low"],
            }
        previous = row
    return None


def fit_gain(table, deadband):
    points = [r for r in table if deadband and r["pwm"] > deadband and r["count"] >= 5]
    if len(points) < 2:
        return None
    xs = [r["pwm"] for r in points]
    ys = [r["mean_speed"] for r in points]
    xm, ym = statistics.fmean(xs), statistics.fmean(ys)
    denom = sum((x - xm) ** 2 for x in xs)
    if denom <= 0:
        return None
    slope = sum((x - xm) * (y - ym) for x, y in zip(xs, ys)) / denom
    intercept = ym - slope * xm
    ss_tot = sum((y - ym) ** 2 for y in ys)
    ss_res = sum((y - (slope * x + intercept)) ** 2 for x, y in zip(xs, ys))
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 0 else 0.0
    return {"slope": slope, "intercept": intercept, "r2": r2, "points": len(points)}


def step_taus(samples, min_step=600.0, settle_ms=120):
    """粗测一阶响应时间常数：阶跃后速度达到稳态增量的 63% 所需时间。"""
    taus = []
    n = len(samples)
    i = 1
    while i < n:
        pwm_prev = max(abs(samples[i - 1]["pwm_l"]), abs(samples[i - 1]["pwm_r"]))
        pwm_now = max(abs(samples[i]["pwm_l"]), abs(samples[i]["pwm_r"]))
        if samples[i]["run"] != 0 and abs(pwm_now - pwm_prev) >= min_step:
            start = i
            target_pwm = pwm_now
            j = i
            while j < n and abs(max(abs(samples[j]["pwm_l"]), abs(samples[j]["pwm_r"])) - target_pwm) < 0.05 * target_pwm:
                j += 1
            if (samples[j - 1]["ts_ms"] - samples[start]["ts_ms"]) >= settle_ms:
                speed0 = max(abs(samples[start - 1]["speed_l"]), abs(samples[start - 1]["speed_r"]))
                tail = samples[max(start, j - 12):j]
                speed_ss = statistics.fmean(max(abs(s["speed_l"]), abs(s["speed_r"])) for s in tail)
                if speed_ss - speed0 > 0.5:
                    goal = speed0 + 0.63 * (speed_ss - speed0)
                    for s in samples[start:j]:
                        if max(abs(s["speed_l"]), abs(s["speed_r"])) >= goal:
                            taus.append((s["ts_ms"] - samples[start]["ts_ms"]) / 1000.0)
                            break
                i = max(j, i + 1)
                continue
        i += 1
    return taus


def report(path, samples, args):
    lines = []
    add = lines.append
    add(f"# 编码器采样分析：{Path(path).name}")
    add("")
    info = basic(samples)
    add("## 1. 采样质量")
    add(f"- 样本数 {info['count']}，时长 {info['duration_s']:.2f}s，"
        f"中位间隔 {fmt(info['dt_median_ms'], 1)}ms，P95 {fmt(info['dt_p95_ms'], 1)}ms")
    if info["sessions"] > 1:
        add(f"- ⚠ 检测到 {info['sessions']} 次车端进程会话（seq 回绕，已按会话去重）；"
            f"跨会话的 ts 不连续，分段统计时按会话切开")
    add(f"- >8ms 的间隔 {info['gaps']} 个（最大 {fmt(info['max_gap_ms'], 1)}ms）"
        + ("，采样有丢点，PWM→速度配对仍有 5ms 粒度但阶跃段会略糙" if info["gaps"] else "，采样连续"))
    add("")

    zero = zero_stats(samples)
    add("## 2. 零点噪声（未发车、PWM=0）")
    if zero:
        add(f"- {zero['count']} 个样本：speed_l {zero['speed_l'][0]:+.2f}±{zero['speed_l'][1]:.2f}，"
            f"speed_r {zero['speed_r'][0]:+.2f}±{zero['speed_r'][1]:.2f}")
        add(f"- 原始值 raw_l {zero['raw_l'][0]:+.3f}±{zero['raw_l'][1]:.3f}，"
            f"raw_r {zero['raw_r'][0]:+.3f}±{zero['raw_r'][1]:.3f}")
        spread = max(zero["speed_l"][1], zero["speed_r"][1])
        add(f"- 建议堵转判定下限不要低于 {max(1.0, 3 * spread):.1f}（3σ），"
            f"当前 `CONTROL_MOTOR_STALL_MIN_SPEED={args.stall_min:.1f}`")
    else:
        add("- 没有未发车样本，跳过")
    add("")

    sessions = sorted({s["session"] for s in samples})
    if len(sessions) > 1:
        add("## 3. 方向与符号（分会话）")
        add("车端进程重启或改接线后，raw 符号会整体翻转；合并统计没有意义，必须分开看。")
        add("")
        add("| 会话 | 样本 | raw_l 中位 | raw_r 中位 | speed_l>0 | speed_r>0 |")
        add("|---|---|---|---|---|---|")
        for sid in sessions:
            part = [s for s in samples if s["session"] == sid]
            info_d = direction(part)
            moving_part = [s for s in part if s["run"] != 0 and max(abs(s["pwm_l"]), abs(s["pwm_r"])) >= 300]
            moving_part = moving_part or part
            raw_l = statistics.median(s["raw_l"] for s in moving_part)
            raw_r = statistics.median(s["raw_r"] for s in moving_part)
            if info_d and info_d["nonzero_l"] >= 10 and info_d["nonzero_r"] >= 10:
                add(f"| {sid} | {len(part)} | {raw_l:+.1f} | {raw_r:+.1f} | "
                    f"{info_d['speed_pos_ratio_l']:.0%} | {info_d['speed_pos_ratio_r']:.0%} |")
            else:
                add(f"| {sid} | {len(part)} | {raw_l:+.1f} | {raw_r:+.1f} | -- | -- |")
        add("")
        add("判读：**两路 raw 符号必然相反**（镜像安装）；“向前”那一路应满足 speed_l>0 且 speed_r>0。")
        add("某一会话里刻意反向驱动/被手推反向时，符号也会整体反过来，这不是接线错误。")
        add("")
        direction_info = None
    else:
        direction_info = direction(samples)
        add("## 3. 方向与符号")
    if direction_info:
        add(f"- 行驶样本 {direction_info['count']} 个，其中非零反馈 L/R = "
            f"{direction_info['nonzero_l']}/{direction_info['nonzero_r']} 个")
        add(f"- 非零反馈里 speed_l 为正的比例 {direction_info['speed_pos_ratio_l']:.1%}，"
            f"speed_r 为正的比例 {direction_info['speed_pos_ratio_r']:.1%}")
        add(f"- 非零反馈里 raw_l 为正的比例 {direction_info['raw_pos_ratio_l']:.1%}，"
            f"raw_r 为正的比例 {direction_info['raw_pos_ratio_r']:.1%}")
        add(f"- 平均速度 L/R = {direction_info['mean_speed_l']:+.2f} / {direction_info['mean_speed_r']:+.2f}")
        both_negative = (direction_info["nonzero_l"] >= 10 and direction_info["speed_pos_ratio_l"] < 0.2 and
                         direction_info["nonzero_r"] >= 10 and direction_info["speed_pos_ratio_r"] < 0.2)
        one_negative = ((direction_info["speed_pos_ratio_l"] < 0.2) !=
                        (direction_info["speed_pos_ratio_r"] < 0.2))
        if both_negative:
            add("- 两侧同时为负 → 整体反相：闭环的 `CONTROL_MOTOR_SIGN_AUTOCAL` 会自动翻转一次，"
                "也可以把两个 scale 一起取反")
        elif one_negative:
            add("- ⚠ 只有一侧为负 → 该侧接线/scale 错，必须改对应 `ENCODER_*_SPEED_SCALE` 或查线序"
                "（整体自校准救不了单侧）")
        elif direction_info["nonzero_l"] < 10 and direction_info["nonzero_r"] < 10:
            add("- 非零反馈太少，方向无法判定（先让轮子真正转起来再采）")
        else:
            add("- 向前驱动时两轮反馈为正，符号正确")
        ratio = (direction_info["mean_speed_l"] / direction_info["mean_speed_r"]
                 if abs(direction_info["mean_speed_r"]) > 0.1 else None)
        if ratio:
            add(f"- 左右平均速度比 {ratio:.3f}（接近 1.0 说明两轮标定一致；差异大要查编码器分辨率/轮胎打滑）")
    elif len(sessions) == 1:
        add("- 没有行驶样本，跳过")
    add("")

    table = pwm_bins(steady_samples(samples))
    add("## 4. PWM → 速度")
    if table:
        add("| PWM 中值 | 样本 | 速度中位数 |")
        add("|---|---|---|")
        for row in table:
            if row["count"] >= 3:
                add(f"| {row['pwm']:.0f} | {row['count']} | {row['median_speed']:.2f} |")
        deadband_info = estimate_deadband(table)
        add("")
        if deadband_info:
            deadband = deadband_info["estimate"]
            add(f"- 起转发生在 **{deadband_info['low']:.0f}~{deadband_info['high']:.0f} PWM** 之间，"
                f"死区估计取中点 **{deadband:.0f}**")
            fit = fit_gain(table, deadband)
            if fit:
                add(f"- 线性段 speed ≈ {fit['slope']:.4f}×(PWM−{deadband:.0f}) + {fit['intercept']:.2f}"
                    f"（R²={fit['r2']:.3f}，{fit['points']} 个分箱）")
                add(f"- 即每 1000 PWM 约 {fit['slope'] * 1000:.1f} 个速度单位；"
                    f"当前前馈基线 `CONTROL_MOTOR_FF_BASE_PWM={args.ff_base:.0f}`（目标越高前馈越大）")
                if deadband > args.ff_base:
                    add(f"- ⚠ 死区 {deadband:.0f} 高于前馈 {args.ff_base:.0f}：前馈压不住摩擦，"
                        f"建议 `CONTROL_MOTOR_FF_BASE_PWM` 提到 {deadband * 1.1:.0f} 左右")
                elif deadband < args.ff_base * 0.5:
                    add(f"- 死区明显低于前馈：前馈 {args.ff_base:.0f} 可能让低速车“窜”，可下调")
                if deadband >= args.start_pwm:
                    add(f"- ⚠ 死区 {deadband:.0f} ≥ 起转 PWM {args.start_pwm:.0f}：起转补偿打不开轮子，必须提高 `CONTROL_MOTOR_START_PWM`")
            else:
                add("- 死区以上的分箱不足 2 个，无法给出线性段斜率："
                    "采集时请把 PWM 从死区以上再分 2~3 档（例如 +500/+1000/+2000）")
        else:
            add("- 没有足够的行驶样本估计死区（需要 PWM 从 0 逐级加大的数据）")
    else:
        add("- 没有 PWM>0 且发车的样本")
    add("")

    taus = step_taus(samples)
    add("## 5. 动态响应")
    if taus:
        tau = statistics.median(taus)
        add(f"- 检出 {len(taus)} 个 PWM 阶跃，时间常数 τ 中位数 ≈ **{tau * 1000:.0f} ms**"
            f"（范围 {min(taus) * 1000:.0f}~{max(taus) * 1000:.0f} ms）")
        deadband_info = estimate_deadband(table)
        if table and deadband_info:
            fit = fit_gain(table, deadband_info["estimate"])
            if fit and fit["slope"] > 0 and fit["points"] >= 3 and fit["r2"] > 0.5:
                # 一阶对象 + P 控制：闭环时间常数 ≈ τ/(1+a*kp)，取 3 倍加速
                kp = 2.0 / fit["slope"]
                add(f"- 若目标闭环时间常数 ≈ τ/3，按一阶对象粗估 `CONTROL_MOTOR_KP ≈ {kp:.1f}`"
                    f"（当前 25.0）")
                add(f"- 积分时间取 2τ 时 `CONTROL_MOTOR_KI ≈ KP/(2τ) ≈ {kp / (2 * tau):.1f}`（当前 15.0）")
                add("- 这只是线性化估算：实际还要看死区、量化和差速，先按 0.5~1 倍试")
            elif fit:
                add("- 分档太少或线性度差（R² 低），不给增益建议；先按 PWM 分段（死区以上再分 2~3 档）补采")
    else:
        add("- 没有可用的 PWM 阶跃（建议单独做“0→低→中→高”的分段标定）")
    add("")

    add("## 6. 闭环逻辑校核清单")
    add("- 反馈方向：向前驱动时 speed 应为正（见第 3 节）")
    add("- 死区/前馈：`CONTROL_MOTOR_FF_BASE_PWM` 应不低于死区（见第 4 节）")
    add("- 起转补偿：`CONTROL_MOTOR_START_PWM` 必须高于死区，否则 `encoder_no_motion` 会先触发")
    add("- 堵转保护：`CONTROL_MOTOR_STALL_TIMEOUT_MS` 要大于“起转 PWM 爬升时间 + τ”")
    add("- 超速保护：阈值 max(目标+5, 3×目标)；若实测高速段远超目标，说明增益或前馈过大")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description="分析 5ms 编码器采样日志")
    parser.add_argument("path", help="CSV 文件或包含 CSV 的目录")
    parser.add_argument("--out", help="额外写一份 Markdown 报告到该文件")
    parser.add_argument("--ff-base", type=float, default=1150.0, help="当前 CONTROL_MOTOR_FF_BASE_PWM")
    parser.add_argument("--stall-min", type=float, default=3.0, help="当前 CONTROL_MOTOR_STALL_MIN_SPEED")
    parser.add_argument("--start-pwm", type=float, default=1800.0, help="当前 CONTROL_MOTOR_START_PWM")
    args = parser.parse_args()

    path = Path(args.path)
    files = sorted(path.glob("*.csv")) if path.is_dir() else [path]
    if not files:
        sys.exit(f"没有找到 CSV：{path}")

    for file in files:
        samples = load(file)
        if not samples:
            print(f"[skip] {file.name}: 没有有效样本")
            continue
        text = report(file, samples, args)
        print(text)
        if args.out:
            Path(args.out).write_text(text, encoding="utf-8")
            print(f"[written] {args.out}")


if __name__ == "__main__":
    main()









