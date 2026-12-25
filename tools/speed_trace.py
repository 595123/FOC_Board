"""读取 USART2 日志中的 foc trace 数据。只依赖 Python 标准库。"""
import argparse
import csv
import math
import re
import sys
from pathlib import Path
from statistics import fmean

TURN = 1 << 21
FIELDS = ("run", "mode", "n", "t_ms", "dt_us", "angle21", "deg", "target_rpm",
          "rpm", "fast_rpm", "iq_ref_A", "iq_before_A", "p_est_A", "i_est_A")


def parse(text):
    """每次导出必须有完整首尾、逐行连续序号。允许终端行前时间戳和交错的普通遥测。"""
    header = None
    for line_no, line in enumerate(text.splitlines(), 1):
        _, tag, data = line.partition("SPDT ")
        if not tag:
            continue
        data = data.strip()
        if data.startswith("begin "):
            if header is not None:
                raise ValueError(f"第 {line_no} 行前的记录缺少结束行")
            header = dict(pair.split("=", 1) for pair in data.split()[1:])
            rows = []
        elif header is None:
            raise ValueError(f"第 {line_no} 行前缺少 SPDT begin")
        elif data.startswith("end "):
            if not rows or data != f"end n={len(rows)}" or len(rows) != int(header["n"]):
                raise ValueError(f"第 {line_no} 行前后点数不一致")
            yield header, rows
            header = None
        elif data.startswith("abort"):
            raise ValueError(f"第 {line_no} 行导出中止")
        else:
            n, delta, us, fast, ref, iq = map(int, data.split(","))
            if n != len(rows) + 1 or not 500 <= us <= 1500:
                raise ValueError(f"第 {line_no} 行序号或时间异常，期望 n={len(rows)+1}，收到 {data}")
            rows.append((n, delta, us, fast, ref, iq))
    if header is not None:
        raise ValueError("末次记录不完整，缺少 SPDT end")


def decode(index, h, rows):
    angle, sign = int(h["a0"]), int(h["sign"])
    target, ramp, kp = int(h["target_crpm"]) / 100, int(h["ramp"]), int(h["kp_n"]) / 1e9
    if not (0 <= angle < TURN and sign in (-1, 1) and ramp > 0 and target > 0):
        raise ValueError("轨迹头中的角度、方向或目标异常")
    time_us = 0
    for n, delta, us, fast, ref, iq in rows:
        time_us += us
        angle = (angle + delta) % TURN
        speed = sign * delta * 60e6 / (TURN * us)
        sp = target * min(1, n / ramp)
        p = kp * (sp - speed)
        # 仅在未限幅时能由给定和比例项反算积分，时间四舍五入到 us。
        integral = ref / 1e5 - p if abs(ref) < 8000 else None
        yield dict(zip(FIELDS, (index, h["mode"], n, time_us / 1000, us, angle,
                                angle * 360 / TURN, sp, speed, fast / 100,
                                ref / 1e5, iq / 1e4, p, integral)))


def rms(values):
    return math.sqrt(fmean(x * x for x in values))


def fit(times, rpm, freq):
    # 去均值后最小二乘拟合常数 + 正弦 + 余弦，返回该单频解释的方差比例。
    def center(x):
        mean = fmean(x)
        return [v - mean for v in x]

    def dot(x, y):
        return sum(a * b for a, b in zip(x, y))

    phase = [math.tau * freq * t for t in times]
    x = center([math.cos(p) for p in phase])
    y = center([math.sin(p) for p in phase])
    z = center(rpm)
    xx, yy, xy = dot(x, x), dot(y, y), dot(x, y)
    xz, yz = dot(x, z), dot(y, z)
    det = xx * yy - xy * xy
    denom = det * dot(z, z)
    return (yy * xz*xz + xx * yz*yz - 2 * xy * xz * yz) / denom if denom > 0 else 0


def report(index, h, samples):
    target = int(h["target_crpm"]) / 100
    print(f"\n第 {index} 次导出  {h['mode']}  目标 {target:g} rpm  "
          f"Kp={int(h['kp_n'])/1e9:.7f}  Ki={int(h['ki_n'])/1e9:.7f}  {len(samples)} 点")
    hold = samples[int(h["ramp"]):]
    if len(hold) != 700:
        print("  保持段不足或已改变试验时序，仅保留诊断数据。")
        return False
    speed = [r["rpm"] for r in hold]
    fast = [r["fast_rpm"] for r in hold]
    times = [r["t_ms"] / 1000 for r in hold]
    dts = [r["dt_us"] for r in samples]
    # iq_before 是新给定下发前的样本，只与上一拍给定作粗略跟踪对比。
    iq_rms = rms(r["iq_before_A"] - samples[r["n"]-2]["iq_ref_A"] for r in hold)
    peak = max(hold, key=lambda r: r["rpm"])
    peak_fast = max(hold, key=lambda r: r["fast_rpm"])
    print(f"  保持段均速 {fmean(speed):.3f}，误差 RMS {rms(v-target for v in speed):.3f}，"
          f"范围 {min(speed):.2f}～{max(speed):.2f} rpm，最高点 n={peak['n']}，机械角 {peak['deg']:.2f}°")
    print(f"  短窗快照 RMS {rms(v-target for v in fast):.3f}，"
          f"范围 {min(fast):.2f}～{max(fast):.2f} rpm，最高点 n={peak_fast['n']}，"
          f"同拍整窗 {peak_fast['rpm']:.2f} rpm")
    print(f"  全程采样间隔 {min(dts)}～{max(dts)} µs，保持段 Iq 与上一拍给定差值 RMS {iq_rms*1000:.2f} mA")
    parts = (speed[:200], speed[200:400], speed[400:])
    print("  前中后误差 RMS（rpm）  " + " / ".join(f"{rms(v-target for v in part):.2f}" for part in parts))
    score, freq = max((fit(times, speed, k / 20), k / 20) for k in range(40, 161))
    if score > 0.1 and fmean(speed) > 1:
        print(f"  2～8 Hz 扫描主分量约 {freq:.2f} Hz，解释 {score:.0%} 的波动，"
              f"折合约 {freq*60/fmean(speed):.1f} 次/机械圈。700 ms 短窗只能作线索。")
    else:
        print("  未得到足够明显的 2～8 Hz 单频线索。")
    if any(abs(r["iq_ref_A"]) >= 0.08 for r in samples):
        print("  给定到达或接近 ±0.08 A，核对 lim_cyc，限幅点不反推积分。")
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--csv", type=Path, help="另存逐拍明细，不覆盖已有文件")
    args = parser.parse_args()
    try:
        text = args.log.read_text(encoding="utf-8-sig", errors="replace")
        for line in text.splitlines():
            if re.search(r"FOC_SPD (start|obs|hold|iqref|done|stop|blocked|failed|cancelled)|zero retry", line):
                print(line)
        traces = list(parse(text))
        if not traces:
            raise ValueError("没有找到 SPDT 数据。停机后发送 foc trace，保存至 SPDT end。")
        decoded = []
        complete = True
        for i, (header, rows) in enumerate(traces, 1):
            samples = list(decode(i, header, rows))
            complete &= report(i, header, samples)
            decoded.extend(samples)
        if args.csv:
            with args.csv.open("x", encoding="utf-8-sig", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=FIELDS)
                writer.writeheader()
                writer.writerows(decoded)
        print("\n每次导出单独分析。重复导出同一缓存不算复测。请同时核对固件摘要、限幅、保护与停机状态。")
        return 0 if complete else 1
    except (ValueError, KeyError, OSError) as exc:
        print(f"无法完整分析  {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.exit(main())
