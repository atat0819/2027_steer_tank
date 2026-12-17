"""Compare the two captures using the current 34-channel telemetry mapping."""
from pathlib import Path
import hashlib
import json

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

OUT = Path(__file__).resolve().parent
frames = {}
metrics = {}
for tag in ("22", "24", "30"):
    source = Path(f"E:/bmi数据{tag}.csv")
    frame = pd.read_csv(source)
    assert list(frame.columns) == [f"I{i}" for i in range(34)]
    assert np.isfinite(frame.to_numpy()).all()
    cuts = np.flatnonzero((np.diff(frame.I12) < 0) |
                          (np.diff(frame.I20) < 0)) + 1
    capture = {
        "source": str(source),
        "sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
        "rows": len(frame),
        "reset_row_indices_zero_based": cuts.tolist(),
        "epochs": [],
    }
    for epoch, (start, end) in enumerate(
            zip(np.r_[0, cuts], np.r_[cuts, len(frame)]), 1):
        part = frame.iloc[start:end]
        valid = part[(part.I11 == 1) & (part.I12 > 0) & (part.I13 > 0)]
        times = valid.I12.to_numpy()
        relative = times - times[0]
        duration = float(relative[-1])
        frames[(tag, epoch)] = valid
        hi = valid[["I30", "I31", "I32", "I33"]].to_numpy()
        values = {
            "epoch": epoch,
            "row_start_zero_based": int(start),
            "row_end_exclusive": int(end),
            "online_rows": len(valid),
            "online_span_s": duration,
            "gyro_hz": float((valid.I20.iloc[-1] - valid.I20.iloc[0]) /
                             (valid.I12.iloc[-1] - valid.I12.iloc[0])),
            "accel_hz": float((valid.I21.iloc[-1] - valid.I21.iloc[0]) /
                              (valid.I13.iloc[-1] - valid.I13.iloc[0])),
            "csv_frames_per_s": float((len(valid) - 1) / duration),
            "error_counter_ranges": {
                channel: [float(valid[channel].min()),
                          float(valid[channel].max())]
                for channel in ("I22", "I23", "I24", "I25")
            },
            "calculation_us_percentiles": dict(zip(
                ("p50", "p95", "p99", "max"),
                np.quantile(valid.I26, [.5, .95, .99, 1]).tolist())),
            "temperature_c_range": [float(valid.I9.min()), float(valid.I9.max())],
            "supply_v_range": [float(valid.I10.min()), float(valid.I10.max())],
            "hi12_frozen_all_channels": bool(np.all(hi == hi[0])),
            "gyro_z_correlation_with_hi12": float(np.corrcoef(
                valid.I5.to_numpy(), valid.I33.to_numpy())[0, 1])
                if np.ptp(hi[:, 3]) > 0 else None,
            "one_second_rates": [],
        }
        for second in range(int(duration)):
            indices = np.flatnonzero((relative >= second) &
                                     (relative < second + 1))
            if len(indices) < 2:
                continue
            a, b = indices[0], indices[-1]
            values["one_second_rates"].append([
                second + .5,
                float((valid.I20.iloc[b] - valid.I20.iloc[a]) /
                      (valid.I12.iloc[b] - valid.I12.iloc[a])),
                float((valid.I21.iloc[b] - valid.I21.iloc[a]) /
                      (valid.I13.iloc[b] - valid.I13.iloc[a])),
            ])
        capture["epochs"].append(values)
    metrics[tag] = capture

def fit_gyro_delay(frame):
    frame = frame.drop_duplicates("I12", keep="last")
    times = frame.I12.to_numpy() - frame.I12.iloc[0]
    grid = np.arange(.05, times[-1] - .05, .001)
    bg = np.interp(grid, times, frame.I5)
    hg = np.interp(grid, times, frame.I33)
    active = (abs(bg) > 10) | (abs(hg) > 10)
    fits = []
    for delay in np.arange(-.03, .030001, .00025):
        hi = np.interp(grid[active] + delay, times, frame.I33)
        design = np.c_[hi, np.ones(len(hi))]
        gain, offset = np.linalg.lstsq(design, bg[active], rcond=None)[0]
        residual = bg[active] - (gain * hi + offset)
        fits.append([float(np.mean(residual ** 2)), float(delay),
                     float(gain), float(offset),
                     float(np.corrcoef(bg[active], hi)[0, 1])])
    return min(fits)


for tag in ("22", "30"):
    best = fit_gyro_delay(frames[(tag, 1)])
    metrics[f"data{tag}_dynamic_alignment"] = {
        "method": "Interpolate to 1 ms, use rotation above 10 deg/s, fit relative delay and affine gyro gain.",
        "hi12_lag_relative_to_bmi_ms": best[1] * 1000,
        "lag_search_step_ms": .25,
        "bmi_raw_gyro_per_hi12_gyro_gain": best[2],
        "gyro_fit_rmse_deg_s": float(np.sqrt(best[0])),
        "aligned_gyro_correlation": best[4],
        "limits": "Relative telemetry delay only. There is no HI12 sample timestamp or MCU interrupt edge trace.",
    }
metrics["data30_dynamic_alignment"]["physical_context"] = (
    "User confirmed both IMUs mounted together in data30.")
new = frames[("30", 1)].drop_duplicates("I12", keep="last")
t = new.I12.to_numpy() - new.I12.iloc[0]
metrics["comparison_limits"] = [
    "Data24 has a timestamp/count reset and must be split into epochs.",
    "Data24 epoch1 has frozen HI12 telemetry and an abnormal supply-voltage reading.",
    "Data24 epoch2 and data30 have different motions and thermal histories.",
    "The logs do not identify the flashed firmware revision or measure DRDY edge latency.",
    "The counters count decoded samples, not an independent count of all hardware DRDY edges.",
    "No zero-bias or stationary-drift calibration was performed in this analysis.",
]
(OUT / "metrics.json").write_text(
    json.dumps(metrics, ensure_ascii=False, indent=2), encoding="utf-8")

plt.rcParams.update({"font.sans-serif": ["Microsoft YaHei", "SimHei", "DejaVu Sans"],
                     "axes.unicode_minus": False, "font.size": 10})
fig, axes = plt.subplots(2, 2, figsize=(13, 8), constrained_layout=True)
old_stats = metrics["24"]["epochs"][1]
new_stats = metrics["30"]["epochs"][0]
for ax, column, label, nominal in [
        (axes[0, 0], 1, "陀螺仪实际采样率 (Hz)", 2000),
        (axes[1, 0], 2, "加速度计实际采样率 (Hz)", 1600)]:
    for stats, name, color in [(old_stats, "数据24 重启后在线段", "#d97706"),
                               (new_stats, "数据30", "#2563eb")]:
        rates = np.asarray(stats["one_second_rates"])
        ax.plot(rates[:, 0], rates[:, column], lw=1.3, label=name, color=color)
    ax.axhline(nominal, color="#64748b", ls="--", lw=.8, label="标称采样率")
    ax.set_ylabel(label)
    ax.set_xlabel("各段分别从 0 开始的时间 (s)")
    ax.legend(fontsize=8)

bmi_yaw = np.rad2deg(np.unwrap(np.deg2rad(new.I0.to_numpy())))
hi_yaw = np.rad2deg(np.unwrap(np.deg2rad(new.I30.to_numpy())))
axes[0, 1].plot(t, bmi_yaw - bmi_yaw[0], label="BMI088", color="#2563eb", lw=1.2)
axes[0, 1].plot(t, hi_yaw - hi_yaw[0], label="HI12", color="#d97706", lw=1.0)
axes[0, 1].set_title("数据30 同步转动的 Yaw 曲线")
axes[0, 1].set_ylabel("相对首帧的 Yaw (°)")
axes[0, 1].set_xlabel("CSV 内相对时间 (s)")
axes[0, 1].legend(fontsize=9)
axes[1, 1].plot(t, new.I5, label="BMI088 原始 Z 角速度", color="#2563eb", lw=.9)
axes[1, 1].plot(t, new.I33, label="HI12 Z 角速度", color="#d97706", lw=.9, alpha=.8)
axes[1, 1].set_title(f"数据30 角速度波形  HI12 相对滞后约 {best[1]*1000:.1f} ms")
axes[1, 1].set_ylabel("角速度 (°/s)")
axes[1, 1].set_xlabel("CSV 内相对时间 (s)")
axes[1, 1].legend(fontsize=9)
for ax in axes.flat:
    ax.grid(alpha=.2)
fig.suptitle("BMI088 中断改动前后对比\n采样率由累计计数与传感器时间戳计算  两次动作未对齐", fontsize=14)
fig.savefig(OUT / "comparison.png", dpi=160)
plt.close(fig)

report = f"""# BMI088 中断改动前后比较

按用户给定的改动顺序，将数据24作为改前记录、数据30作为改后记录。
数据30中两颗 IMU 固定在一起同步运动，已由用户确认。
采用底盘工程当前 34 通道定义，并由 I12/I13 与 I20/I21 计算各自采样率。
数据24在零基行14614出现时间戳和计数重置，前后分别处理。
主比较采用重启后的在线记录，已排除启动等待。

| 指标 | 数据24重启后在线段 | 数据30 |
|---|---|---|
| 在线记录时长 | {old_stats['online_span_s']:.3f} s | {new_stats['online_span_s']:.3f} s |
| 陀螺仪采样率 | {old_stats['gyro_hz']:.3f} Hz | {new_stats['gyro_hz']:.3f} Hz |
| 加速度计采样率 | {old_stats['accel_hz']:.3f} Hz | {new_stats['accel_hz']:.3f} Hz |
| CSV可见帧率 | {old_stats['csv_frames_per_s']:.3f} 帧/s | {new_stats['csv_frames_per_s']:.3f} 帧/s |
| 传输错误、覆盖/溢出、过期样本、初始化失败 | 均为0 | 均为0 |
| 最近一次处理耗时中位数 | {old_stats['calculation_us_percentiles']['p50']:.0f} µs | {new_stats['calculation_us_percentiles']['p50']:.0f} µs |
| 最近一次处理耗时P95 | {old_stats['calculation_us_percentiles']['p95']:.0f} µs | {new_stats['calculation_us_percentiles']['p95']:.0f} µs |
| 最近一次处理耗时P99 | {old_stats['calculation_us_percentiles']['p99']:.0f} µs | {new_stats['calculation_us_percentiles']['p99']:.0f} µs |
| 最近一次处理耗时最大值 | {old_stats['calculation_us_percentiles']['max']:.0f} µs | {new_stats['calculation_us_percentiles']['max']:.0f} µs |

两份数据都显示接近标称的采样率，且软件诊断计数未报错。
这些指标没有显示改动后采集连续性明显改善，也没有显示明显恶化。
CSV帧率是电脑收到的快照频率，不能当作传感器采样率或中断频率。
I26是每次发送时看到的最近处理耗时，不能当作全部板内执行的无遗漏统计。

数据24第一段HI12四个通道全程不变。第二段与BMI088的Z角速度相关系数约
{old_stats['gyro_z_correlation_with_hi12']:.3f}，无法用两路差异构造可靠的改前动态精度基准。
此前采集上下文也记载数据24两颗传感器分开。
数据30两路Z角速度相关系数约{new_stats['gyro_z_correlation_with_hi12']:.3f}，波形能对应。
对动态段做相对时间对齐，HI12相对BMI088滞后约{best[1]*1000:.1f} ms。
这项结果包含采样、内部滤波、通信与快照时序，不代表BMI088中断延迟。

当前两工程GPIO源码配置为GPIO_MODE_IT_FALLING，属于下降沿触发。
软件记录未包含DRDY物理边沿、ISR进入时刻及SPI开始时刻，
因此无法从两份CSV独立验证中断相位是否更准确。
也无法单凭软件无错误计数证明物理DRDY脉冲一个未漏。

结论是改动后采集可正常工作，现有记录不足以认定它比之前明显更好。
此次没有计算零偏或静止零漂，没有修改固件或原始CSV。
"""
(OUT / "report.md").write_text(report, encoding="utf-8")

fig, axes = plt.subplots(2, 2, figsize=(13, 8), constrained_layout=True)
for col, tag in enumerate(("22", "30")):
    frame = frames[(tag, 1)].drop_duplicates("I12", keep="last")
    times = frame.I12.to_numpy() - frame.I12.iloc[0]
    alignment = metrics[f"data{tag}_dynamic_alignment"]
    lag = alignment["hi12_lag_relative_to_bmi_ms"] / 1000
    axes[0, col].plot(times, frame.I5, color="#2563eb", lw=.8,
                      label="BMI088 原始 Z 角速度")
    axes[0, col].plot(times, frame.I33, color="#d97706", lw=.8,
                      alpha=.8, label="HI12 Z 角速度")
    axes[0, col].set_title(f"数据{tag} 全程  两路相对延迟约 {lag*1000:.1f} ms")
    axes[0, col].set_xlabel("各自记录内的相对时间 (s)")
    axes[0, col].set_ylabel("角速度 (°/s)")
    axes[0, col].legend(fontsize=8)
    peak = int(np.argmax(np.abs(frame.I5.to_numpy())))
    center = times[peak]
    selection = (times >= center - .18) & (times <= center + .18)
    axes[1, col].plot(times[selection], frame.I5.to_numpy()[selection],
                      color="#2563eb", lw=1.2, label="BMI088")
    axes[1, col].plot(times[selection], frame.I33.to_numpy()[selection],
                      color="#d97706", lw=1.0, label="HI12 原时间")
    shifted = np.interp(times[selection] + lag, times, frame.I33)
    axes[1, col].plot(times[selection], shifted, color="#16a34a",
                      lw=1.0, ls="--", label="HI12 按估计延迟前移")
    axes[1, col].set_title("最大角速度附近局部放大")
    axes[1, col].set_xlabel("各自记录内的相对时间 (s)")
    axes[1, col].set_ylabel("角速度 (°/s)")
    axes[1, col].legend(fontsize=8)
for ax in axes.flat:
    ax.grid(alpha=.2)
fig.suptitle("数据22与数据30动态波形比较\n两次动作不同  延迟均采用相同方法估计", fontsize=14)
fig.savefig(OUT / "comparison_22_vs_30.png", dpi=160)
plt.close(fig)

old22 = metrics["22"]["epochs"][0]
delay22 = metrics["data22_dynamic_alignment"]
delay30 = metrics["data30_dynamic_alignment"]
report22 = f"""# 数据22与数据30的中断改动比较

数据22共{metrics['22']['rows']}行，持续{old22['online_span_s']:.3f}秒。
数据30共{metrics['30']['rows']}行，持续{new_stats['online_span_s']:.3f}秒。
两份均无时间戳或样本计数重置，全程在线，所有数值有限。
沿用底盘工程当前34通道定义，没有计算零偏或静止漂移。

| 指标 | 数据22 | 数据30 |
|---|---|---|
| 陀螺仪采样率 | {old22['gyro_hz']:.3f} Hz | {new_stats['gyro_hz']:.3f} Hz |
| 加速度计采样率 | {old22['accel_hz']:.3f} Hz | {new_stats['accel_hz']:.3f} Hz |
| USB/CSV可见帧率 | {old22['csv_frames_per_s']:.3f} 帧/s | {new_stats['csv_frames_per_s']:.3f} 帧/s |
| SPI错误、采样溢出、过期样本、初始化失败 | 均为0 | 均为0 |
| 最近一次处理耗时中位数 | {old22['calculation_us_percentiles']['p50']:.0f} µs | {new_stats['calculation_us_percentiles']['p50']:.0f} µs |
| 最近一次处理耗时P95 | {old22['calculation_us_percentiles']['p95']:.0f} µs | {new_stats['calculation_us_percentiles']['p95']:.0f} µs |
| 最近一次处理耗时P99 | {old22['calculation_us_percentiles']['p99']:.1f} µs | {new_stats['calculation_us_percentiles']['p99']:.1f} µs |
| HI12角速度相对BMI088的估计滞后 | {delay22['hi12_lag_relative_to_bmi_ms']:.1f} ms | {delay30['hi12_lag_relative_to_bmi_ms']:.1f} ms |
| 延迟对齐后的动态Z角速度相关系数 | {delay22['aligned_gyro_correlation']:.6f} | {delay30['aligned_gyro_correlation']:.6f} |

动态对齐使用完全相同的方法。先对I12去除重复时间戳，按1ms网格插值，
选取任一路Z角速度绝对值大于10°/s的转动区间，搜索±30ms内的相对延迟，
并拟合角速度增益和常量偏置以减少幅值差的干扰。搜索间隔0.25ms。
0.5ms的两次拟合差异不能当作中断响应变慢的证明。
两份CSV可见间隔约2至3ms，数据未记录HI12样本时间戳，
所得延迟包含传感器采样、滤波、通信与快照时序。

数据22的角速度峰值约247°/s，Pitch约-24至11°，Roll约-29至6°。
数据30的角速度峰值约150°/s，Pitch约0至2°，Roll约-1至3°。
动作强度与倾斜程度不同，原始相关系数和姿态误差不能直接作为极性改动的优劣指标。
I26是发送时看到的最近一次处理耗时，统计百分位不能代替全部板内执行的完整记录。

数据22和数据30都显示正常采样与动态跟随，未见改动后明显减少采样异常或相对延迟。
现有记录支持改后运行正常，尚不足以认定中断改动使解算精度或中断响应明显改善。
没有修改固件或原始CSV。
"""
(OUT / "report_22_vs_30.md").write_text(report22, encoding="utf-8")
print(json.dumps({"old_online": old_stats,
                  "new_online": new_stats,
                  "data30_dynamic_alignment": metrics["data30_dynamic_alignment"]},
                 ensure_ascii=False, indent=2))
