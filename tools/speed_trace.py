"""读取 USART2 日志中的 foc trace 数据。只依赖 Python 标准库。"""
import argparse
import csv
import math
import re
import sys
from collections import defaultdict
from pathlib import Path
from statistics import fmean

TURN = 1 << 21
ANGLE_BINS = 600  # 0.6°，10 rpm 时约 10 ms。每段只用完整穿过的角区间。
PI_PRESETS = ("cfg", "i75", "i125", "p90", "p90i75", "p90i125")
FIELDS = ("run", "mode", "n", "t_ms", "dt_us", "angle21", "deg", "target_rpm",
          "rpm", "fast_rpm", "iq_ref_A", "iq_before_A", "p_est_A", "i_est_A",
          "peak_fast_rpm", "boost_est_A", "rpm_10_samples", "preset", "phase")


def motion_timing(h):
    ramp, hold, zero, stride = (int(h[k]) for k in ("ramp", "hold", "zero", "stride"))
    if (h["mode"] != "motion" or h["preset"] not in PI_PRESETS or h["ctrl_ok"] not in ("0", "1")
            or min(ramp, hold, zero, stride, int(h["lim_ua"])) <= 0
            or any(t % stride for t in (ramp, hold, zero))):
        raise ValueError("运动轨迹头中的档位、阶段长度或合并拍数异常")
    leg = 2*ramp + hold + zero
    if int(h["n"])*stride > 2*leg:
        raise ValueError("运动轨迹超出计划时长")
    return ramp, hold, leg, stride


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
            version = int(header.get("v", 1))
            if version not in (1, 2, 3):
                raise ValueError(f"第 {line_no} 行未知轨迹版本 {version}")
            if (header["mode"] == "motion") != (version == 3):
                raise ValueError(f"第 {line_no} 行运动模式与轨迹版本不匹配")
            stride = motion_timing(header)[3] if version == 3 else 1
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
            row = tuple(map(int, data.split(",")))
            if len(row) != (7 if version >= 2 else 6):
                raise ValueError(f"第 {line_no} 行列数与轨迹版本不符")
            n, delta, us, fast, ref, iq = row[:6]
            if n != len(rows) + 1 or not 500*stride <= us <= 1500*stride:
                raise ValueError(f"第 {line_no} 行序号或时间异常，期望 n={len(rows)+1}，收到 {data}")
            if version >= 2 and abs(row[6]) < abs(fast):
                raise ValueError(f"第 {line_no} 行短窗峰值小于末窗幅值")
            rows.append(row)
    if header is not None:
        raise ValueError("末次记录不完整，缺少 SPDT end")


def decode(index, h, rows):
    angle, sign = int(h["a0"]), int(h["sign"])
    target, ramp, kp = int(h["target_crpm"]) / 100, int(h["ramp"]), int(h["kp_n"]) / 1e9
    if not (0 <= angle < TURN and sign in (-1, 1) and ramp > 0 and target > 0):
        raise ValueError("轨迹头中的角度、方向或目标异常")
    if int(h.get("v", 1)) == 3:
        yield from decode_motion(index, h, rows, angle, sign, target)
        return
    boost_kp, tau_us, cap, limit = 0.0, 1, 0.0, 0.08
    if int(h.get("v", 1)) == 2:
        boost_kp = int(h["boost_n"]) / 1e9
        tau_us, cap, limit = int(h["tau_us"]), int(h["cap_ua"]) / 1e6, int(h["lim_ua"]) / 1e6
        if not (tau_us > 0 and 0 < cap < limit and boost_kp >= 0):
            raise ValueError("轨迹头中的低通支路或电流限幅参数异常")
    time_us = window_us = counts = 0
    boost = 0.0
    for row in rows:
        n, delta, us, fast, ref, iq = row[:6]
        peak = row[6] / 100 if len(row) == 7 else None
        time_us += us
        angle = (angle + delta) % TURN
        speed = sign * delta * 60e6 / (TURN * us)
        sp = target * min(1, n / ramp)
        if n > ramp:
            boost += us / (tau_us + us) * (boost_kp * (sp - speed) - boost)
            boost = max(-cap, min(cap, boost))
        p = kp * (sp - speed) + boost
        # 用总位移和总时间做独立的十拍统计，斜坡数据不跨入保持段。
        if n == ramp + 1:
            window_us = counts = 0
        window_us += us
        counts += delta
        window_rpm = None
        if (n if n <= ramp else n - ramp) % 10 == 0:
            window_rpm = sign * counts * 60e6 / (TURN * window_us)
            window_us = counts = 0
        # 仅在未限幅时能由给定和比例项反算积分，时间四舍五入到 us。
        integral = ref / 1e5 - p if abs(ref / 1e5) < limit else None
        yield dict(zip(FIELDS, (index, h["mode"], n, time_us / 1000, us, angle,
                                angle * 360 / TURN, sp, speed, fast / 100,
                                ref / 1e5, iq / 1e4, p, integral, peak, boost, window_rpm,
                                h["mode"], "ramp" if n <= ramp else "hold")))


def decode_motion(index, h, rows, angle, sign, target):
    """v3 的转速是整组均速，给定和电流是组末快照，无法反算 1 ms 的 P、I。"""
    ramp, hold, leg, stride = motion_timing(h)
    time_us = 0
    for n, delta, us, fast, ref, iq, peak in rows:
        time_us += us
        angle = (angle + delta) % TURN
        direction, offset = divmod(n * stride - 1, leg)
        step = offset + 1
        sp = -target if direction else target
        if step <= ramp:
            phase = "rev_up" if direction else "fwd_up"
            sp *= step / ramp
        elif step <= ramp + hold:
            phase = "rev" if direction else "fwd"
        elif step <= 2*ramp + hold:
            phase = "rev_down" if direction else "fwd_down"
            sp *= (2*ramp + hold - step) / ramp
        else:
            phase = "zero2" if direction else "zero1"
            sp = 0.0
        rpm = sign * delta * 60e6 / (TURN * us)
        yield dict(zip(FIELDS, (index, h["mode"], n, time_us / 1000, us, angle, angle*360/TURN,
                                sp, rpm, fast / 100, ref / 1e5, iq / 1e4, None, None,
                                peak / 100, None, None, h["preset"], phase)))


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


def report_motion(h, samples):
    _, _, leg, stride = motion_timing(h)
    print(f"  运动档 {h['preset']}，每 {stride} 拍合并。速度为区间平均，电流与目标为区间末拍。")
    if h["ctrl_ok"] != "1" or len(samples)*stride != 2*leg:
        print("  运动或退出阶段未完成，仅保留诊断数据。")
        return None
    for phase in ("fwd", "zero1", "rev", "zero2"):
        block = [r for r in samples if r["phase"] == phase]
        start = samples[block[0]["n"]-2]["angle21"]
        counts = (block[-1]["angle21"] - start + TURN//2) % TURN - TURN//2
        travel = int(h["sign"]) * counts * 360 / TURN
        print(f"  {phase:5s}  均速 {fmean(r['rpm'] for r in block):+.3f} rpm  "
              f"误差 RMS {rms(r['rpm']-r['target_rpm'] for r in block):.3f} rpm  "
              f"有向位移 {travel:+.3f}°  末拍给定均值 {fmean(r['iq_ref_A'] for r in block)*1000:+.2f} mA")
    extreme = max(samples, key=lambda r: abs(r["peak_fast_rpm"]))
    print(f"  有源段短窗绝对峰值 {extreme['peak_fast_rpm']:+.2f} rpm，阶段 {extreme['phase']}。"
          "逐拍误差、零速末段和撤销 PI 后的保护以 FOC_MOV 为准。")
    return True


def report(index, h, samples):
    target = int(h["target_crpm"]) / 100
    print(f"\n第 {index} 次导出  {h['mode']}  目标 {target:g} rpm  "
          f"Kp={int(h['kp_n'])/1e9:.7f}  Ki={int(h['ki_n'])/1e9:.7f}  {len(samples)} 点  "
          f"起始角 {int(h['a0'])*360/TURN:.2f}°")
    if h["mode"] == "motion":
        return report_motion(h, samples)
    hold = samples[int(h["ramp"]):]
    if len(hold) != 700:
        print("  保持段不足或已改变试验时序，仅保留诊断数据。")
        return None
    if h.get("ctrl_ok", "1") != "1":
        print("  控制或回零阶段异常，仅保留诊断数据，不计入汇总。")
        return None
    speed = [r["rpm"] for r in hold]
    fast = [r["fast_rpm"] for r in hold]
    times = [r["t_ms"] / 1000 for r in hold]
    dts = [r["dt_us"] for r in samples]
    # iq_before 是新给定下发前的样本，只与上一拍给定作粗略跟踪对比。
    iq_error = [r["iq_before_A"] - samples[r["n"]-2]["iq_ref_A"] for r in hold]
    iq_rms = rms(iq_error)
    worst = max(range(len(hold)), key=lambda i: abs(iq_error[i]))
    step_ma = 1000 * rms(r["iq_ref_A"] - samples[r["n"]-2]["iq_ref_A"] for r in hold)
    rms_1 = rms(v-target for v in speed)
    rms_10 = rms(r["rpm_10_samples"]-target for r in hold if r["rpm_10_samples"] is not None)
    tail = rms(v-target for v in speed[-300:])
    peak = max(hold, key=lambda r: r["rpm"])
    peak_fast = max(hold, key=lambda r: r["fast_rpm"])
    print(f"  保持段均速 {fmean(speed):.3f}，误差 RMS {rms_1:.3f}，"
          f"范围 {min(speed):.2f}～{max(speed):.2f} rpm，最高点 n={peak['n']}，机械角 {peak['deg']:.2f}°")
    print(f"  短窗快照 RMS {rms(v-target for v in fast):.3f}，"
          f"范围 {min(fast):.2f}～{max(fast):.2f} rpm，最高点 n={peak_fast['n']}，"
          f"同拍整窗 {peak_fast['rpm']:.2f} rpm")
    print(f"  全程采样间隔 {min(dts)}～{max(dts)} µs，保持段 Iq 与上一拍给定差值 RMS {iq_rms*1000:.2f} mA")
    print(f"  最大单帧 Iq 偏差 {iq_error[worst]*1000:+.2f} mA，n={hold[worst]['n']}，"
          "每毫秒只保留一个内环样本")
    print(f"  保持段每十拍位移测速 RMS 误差 {rms_10:.3f} rpm，逐拍给定变化 RMS {step_ma:.2f} mA")
    if hold[0]["peak_fast_rpm"] is not None:
        extreme = max(hold, key=lambda r: abs(r["peak_fast_rpm"]))
        print(f"  保持段全部短窗绝对峰值 {extreme['peak_fast_rpm']:.2f} rpm，n={extreme['n']}，"
              f"该拍末窗 {extreme['fast_rpm']:.2f}，整窗 {extreme['rpm']:.2f} rpm")
    if int(h.get("boost_n", 0)):
        print(f"  保持段低通比例项估计峰值 {1000*max(abs(r['boost_est_A']) for r in hold):.2f} mA")
    parts = (speed[:200], speed[200:400], speed[400:])
    print("  前中后误差 RMS（rpm）  " + " / ".join(f"{rms(v-target for v in part):.2f}" for part in parts))
    score, freq = max((fit(times, speed, k / 20), k / 20) for k in range(40, 161))
    if score > 0.1 and fmean(speed) > 1:
        print(f"  2～8 Hz 扫描主分量约 {freq:.2f} Hz，解释 {score:.0%} 的波动，"
              f"折合约 {freq*60/fmean(speed):.1f} 次/机械圈。700 ms 短窗只能作线索。")
    else:
        print("  未得到足够明显的 2～8 Hz 单频线索。")
    if any(r["i_est_A"] is None for r in samples):
        print("  给定接近或到达限幅，核对 lim_cyc，限幅点不反推积分。")
    return rms_1, rms_10, tail, step_ma, max(speed)


def angle_bins(hold, sign):
    """按机械角分段，用穿过每个完整区间的实测时间换算转速。仅用于单向、不满一圈的保持段。"""
    if len(hold) < 2 or sign not in (-1, 1):
        return {}
    # 沿正转方向展开，用整数定位 0.6° 边界，跨零时两侧共用同一套编号。
    start = pos = sign * hold[0]["angle21"] * ANGLE_BINS
    edge = -(-start // TURN)
    last_crossing = None
    bins = {}
    for a, b in zip(hold, hold[1:]):
        counts = (b["angle21"] - a["angle21"] + TURN//2) % TURN - TURN//2
        step = sign * counts * ANGLE_BINS
        if step <= 0 or pos + step - start >= TURN * ANGLE_BINS:
            return {}
        while edge * TURN <= pos + step:
            fraction = (edge * TURN - pos) / step
            crossing = a["t_ms"] + fraction * (b["t_ms"] - a["t_ms"])
            if last_crossing is not None:
                # key 指向该角区间较小的机械角，两个方向均为 0…599。
                key = (edge - 1 if sign == 1 else -edge) % ANGLE_BINS
                bins[key] = (60000 / ANGLE_BINS) / (crossing - last_crossing)
            last_crossing = crossing
            edge += 1
        pos += step
    return bins


def correlation(left, right):
    u, v = fmean(left), fmean(right)
    denom = rms(t-u for t in left) * rms(t-v for t in right)
    return (fmean((l-u)*(r-v) for l, r in zip(left, right))/denom
            if denom > 1e-12 else None)


def angle_pairs(traces):
    """一次只改变一个因素。cfg/boost 比较支路，base/slow 比较目标转速。"""
    for i, a, x, tx in traces:
        for j, b, y, ty in traces:
            if any(a.get(k) != b.get(k) for k in ("sign", "ramp", "lim_ua")):
                continue
            sp_a = int(a["target_crpm"]) / 100
            sp_b = int(b["target_crpm"]) / 100
            partner = b["mode"]
            changes = sum(a[k] != b[k] for k in ("kp_n", "ki_n"))
            extra = int(a.get("boost_n", 0)) or int(b.get("boost_n", 0))
            if a["mode"] == "cfg" and partner == "boost":
                if changes or sp_a != sp_b:
                    continue
            elif a["mode"] == "base" and partner == "slow":
                if changes or sp_a <= sp_b or extra:
                    continue
            elif a["mode"] in PI_PRESETS and partner in PI_PRESETS:
                if i >= j or changes != 1 or sp_a != sp_b or extra:
                    continue
            else:
                continue
            keys = sorted(x.keys() & y.keys())
            if len(keys) < 10:
                continue
            # 不同速度必须分别扣除各自的目标；只比较重合区间，不外推。
            left = [x[k] - sp_a for k in keys]
            right = [y[k] - sp_b for k in keys]
            yield (f"{a['mode']} #{i} / {partner} #{j}", left, right, correlation(tx, ty))


def compare_angles(traces):
    def label(value):
        return "无变化" if value is None else f"{value:.3f}"

    print("\n按机械角对齐 cfg/boost、base/slow 和只改变一项增益的 PI 档（同一装配，0.6° 一段）")
    pairs = 0
    for name, left, right, by_sample in angle_pairs(traces):
        print(f"  {name}  共 {len(left)*360/ANGLE_BINS:.1f}°  "
              f"角区间速度误差 RMS {rms(left):.3f} / {rms(right):.3f} rpm  "
              f"误差之差 RMS {rms(x-y for x, y in zip(left, right)):.3f} rpm")
        print(f"    相关系数  按共同角区间 {label(correlation(left, right))}  "
              f"按保持段十拍序号 {label(by_sample)}")
        pairs += 1
    if not pairs:
        print("  未找到匹配的单向轨迹。要求保持段单调且不足一圈，公共区间至少 6°。")
    else:
        print("  角区间等权，各减各自目标。十拍序号对照使用整个保持段。短区间趋势也会影响相关性。")


def compare(groups):
    if not groups:
        return
    print("\n同参数完整有源段汇总（去掉完全重复的导出，速度单位 rpm）")
    print("档位  目标  次数  RMS均值/最坏  十拍RMS均值  末300ms RMS均值  给定变化RMS均值(mA)  最高速度")
    for params, runs in groups.items():
        mode, target, kp, ki, *_ = params
        short, long, tail, step, peak = zip(*runs)
        print(f"{mode:5} {int(target)/100:4g}   {len(runs):2}    {fmean(short):.3f}/{max(short):.3f}"
              f"       {fmean(long):.3f}         {fmean(tail):.3f}             {fmean(step):.2f}"
              f"                {max(peak):.2f}  Kp={int(kp)/1e9:.6f} Ki={int(ki)/1e9:.6f}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--csv", type=Path, help="另存逐拍明细，不覆盖已有文件")
    parser.add_argument("--angles", action="store_true", help="按机械角比较同一装配下只改变一个参数的单向试验")
    args = parser.parse_args()
    try:
        text = args.log.read_text(encoding="utf-8-sig", errors="replace")
        for line in text.splitlines():
            if re.search(r"FOC_MOV |FOC_SPD (start|boost|obs|hold|iqref|done|stop|blocked|failed|cancelled)|zero retry", line):
                print(line)
        traces = list(parse(text))
        if not traces:
            raise ValueError("没有找到 SPDT 数据。停机后发送 foc trace，保存至 SPDT end。")
        decoded = []
        complete = True
        seen = set()
        groups = defaultdict(list)
        angle_traces = []
        for i, (header, rows) in enumerate(traces, 1):
            samples = list(decode(i, header, rows))
            result = report(i, header, samples)
            signature = (tuple(sorted(header.items())), tuple(rows))
            if result is None:
                complete = False
            elif signature in seen:
                print("  与此前缓存完全相同，不计入汇总。")
            elif header["mode"] == "motion":
                seen.add(signature)  # 正反转和零速的分段统计单独输出
            else:
                seen.add(signature)
                params = tuple(header.get(k) for k in ("mode", "target_crpm", "kp_n", "ki_n",
                               "boost_n", "tau_us", "cap_ua", "lim_ua", "sign", "ramp"))
                groups[params].append(result)
                if args.angles:
                    hold = samples[int(header["ramp"]):]
                    by_ten = [r["rpm_10_samples"] for r in hold if r["rpm_10_samples"] is not None]
                    angle_traces.append((i, header, angle_bins(hold, int(header["sign"])), by_ten))
            decoded.extend(samples)
        compare(groups)
        if args.angles and angle_traces:
            compare_angles(angle_traces)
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
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8", errors="replace")
    sys.exit(main())
