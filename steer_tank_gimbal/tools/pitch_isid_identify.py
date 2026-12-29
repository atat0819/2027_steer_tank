#!/usr/bin/env python3
"""Joint ISID identification for Pitch axis from VOFA+ 15-channel CSV.

By default indexes the piecewise-linear static-load table L(theta) by barrel IMU angle CH7
([-31 deg, -12 deg], 1 deg step, 20 nodes -> 23 joint params [J, B, Fc, L0..L19]), avoiding
motor-to-barrel backlash/compliance. Use --angle-source enc for the raw motor encoder CH5.

Usage:
    python tools/pitch_isid_identify.py "E:\\pitch辨识3.csv"
    python tools/pitch_isid_identify.py "E:\\pitch辨识3.csv" --angle-source enc
    python tools/pitch_isid_identify.py "E:\\pitch辨识3.csv" --sweep-lag
"""

from __future__ import annotations

import argparse
import numpy as np


def trapezoid(y: np.ndarray, x: np.ndarray, axis: int = -1) -> np.ndarray:
    """Compatibility wrapper for NumPy 1.x (trapz) and NumPy 2.x (trapezoid)."""
    if hasattr(np, "trapezoid"):
        return np.trapezoid(y, x, axis=axis)
    return np.trapz(y, x, axis=axis)  # type: ignore[attr-defined]


def best_lag(a: np.ndarray, b: np.ndarray, max_lag: int) -> tuple[int, float, float]:
    """Return (lag_samples, corr, slope) maximizing corr(a[t + lag], b[t])."""
    best_l = 0
    best_c = -2.0
    for lag in range(-max_lag, max_lag + 1):
        x = a[lag:] if lag >= 0 else a[: len(a) + lag]
        y = b[: len(b) - lag] if lag >= 0 else b[-lag:]
        if len(x) < 10 or np.std(x) == 0.0 or np.std(y) == 0.0:
            continue
        c = float(np.corrcoef(x, y)[0, 1])
        if c > best_c:
            best_c = c
            best_l = lag
    x = a[best_l:] if best_l >= 0 else a[: len(a) + best_l]
    y = b[: len(b) - best_l] if best_l >= 0 else b[-best_l:]
    slope = float(np.dot(x, y) / np.dot(y, y)) if np.dot(y, y) > 0.0 else 0.0
    return best_l, best_c, slope


def build_hat_basis(theta_rad: np.ndarray, nodes_rad: np.ndarray) -> np.ndarray:
    """Build 1D piecewise-linear hat basis psi(theta) of shape (M, N)."""
    n_nodes = len(nodes_rad)
    psi = np.zeros((len(theta_rad), n_nodes), dtype=np.float64)
    th_c = np.clip(theta_rad, nodes_rad[0], nodes_rad[-1])
    for i in range(n_nodes):
        if i > 0:
            left, mid = nodes_rad[i - 1], nodes_rad[i]
            mask = (th_c >= left) & (th_c <= mid)
            psi[mask, i] = (th_c[mask] - left) / (mid - left)
        if i < n_nodes - 1:
            mid, right = nodes_rad[i], nodes_rad[i + 1]
            mask = (th_c > mid) & (th_c <= right)
            psi[mask, i] = (right - th_c[mask]) / (right - mid)
        if i == 0:
            psi[th_c <= nodes_rad[0], 0] = 1.0
        if i == n_nodes - 1:
            psi[th_c >= nodes_rad[-1], n_nodes - 1] = 1.0
    return psi


def run_isid(
    t: np.ndarray,
    st: np.ndarray,
    theta_rad: np.ndarray,
    nodes_rad: np.ndarray,
    omega: np.ndarray,
    tau: np.ndarray,
    lag_ms: int,
    shift_theta: bool,
    win_ms: int,
    min_v: float,
    reg_lam: float,
) -> dict[str, object]:
    """Run joint [J, B, Fc, L0..L{N-1}] ISID regression on st in {3,4}, validate on st==5."""
    n_nodes = len(nodes_rad)
    om = np.roll(omega, -lag_ms) if lag_ms != 0 else omega
    th = np.roll(theta_rad, -lag_ms) if (shift_theta and lag_ms != 0) else theta_rad
    psi = build_hat_basis(th, nodes_rad)

    def build_windows(states: list[int]) -> tuple[np.ndarray, np.ndarray]:
        rows_x = []
        rows_y = []
        step = max(1, win_ms // 2)
        pad = abs(lag_ms)
        for s_val in states:
            idx = np.where(st == s_val)[0]
            if len(idx) < win_ms + 2 * pad + 1:
                continue
            for k in range(pad, len(idx) - win_ms - pad, step):
                a, b = int(idx[k]), int(idx[k + win_ms])
                if b - a != win_ms:
                    continue
                sl = slice(a, b + 1)
                ws = om[sl]
                if min_v > 0.0 and not (np.all(ws > min_v) or np.all(ws < -min_v)):
                    continue
                ts = t[sl]
                int_tau = float(trapezoid(tau[sl], ts))
                d_w = float(ws[-1] - ws[0])
                int_w = float(trapezoid(ws, ts))
                int_sgn = float(trapezoid(np.tanh(ws / 0.05), ts))
                int_psi = trapezoid(psi[sl, :], ts, axis=0)
                rows_x.append(np.concatenate(([d_w, int_w, int_sgn], int_psi)))
                rows_y.append(int_tau)
        return np.asarray(rows_x, dtype=np.float64), np.asarray(rows_y, dtype=np.float64)

    x_tr, y_tr = build_windows([3, 4])
    x_val, y_val = build_windows([5])
    if len(y_tr) == 0:
        raise RuntimeError("No valid moving windows found in training states {3, 4}.")

    _, singular_vals, _ = np.linalg.svd(x_tr, full_matrices=False)
    cond = float(singular_vals[0] / singular_vals[-1]) if singular_vals[-1] > 0.0 else float("inf")

    if reg_lam > 0.0 and n_nodes >= 3:
        d2 = np.zeros((n_nodes - 2, 3 + n_nodes), dtype=np.float64)
        for i in range(n_nodes - 2):
            d2[i, 3 + i] = 1.0
            d2[i, 3 + i + 1] = -2.0
            d2[i, 3 + i + 2] = 1.0
        x_solve = np.vstack([x_tr, np.sqrt(reg_lam) * d2])
        y_solve = np.concatenate([y_tr, np.zeros(n_nodes - 2, dtype=np.float64)])
    else:
        x_solve, y_solve = x_tr, y_tr

    params, _, _, _ = np.linalg.lstsq(x_solve, y_solve, rcond=None)
    win_s = win_ms * 0.001

    def metrics(x: np.ndarray, y: np.ndarray) -> tuple[float, float]:
        if len(y) == 0:
            return float("nan"), float("nan")
        y_hat = x @ params
        denom = float(np.sum((y - np.mean(y)) ** 2))
        r2 = 1.0 - float(np.sum((y - y_hat) ** 2)) / denom if denom > 0.0 else float("nan")
        rmse = float(np.sqrt(np.mean(((y - y_hat) / win_s) ** 2)))
        return r2, rmse

    tr_r2, tr_rmse = metrics(x_tr, y_tr)
    val_r2, val_rmse = metrics(x_val, y_val)
    return {
        "J": float(params[0]),
        "B": float(params[1]),
        "Fc": float(params[2]),
        "L": params[3:],
        "n_tr": len(y_tr),
        "n_val": len(y_val),
        "cond": cond,
        "tr_r2": tr_r2,
        "tr_rmse": tr_rmse,
        "val_r2": val_r2,
        "val_rmse": val_rmse,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Joint Pitch ISID identification")
    parser.add_argument("csv_path", help="Path to VOFA+ 15-channel CSV file")
    parser.add_argument(
        "--angle-source",
        choices=("imu", "enc"),
        default="imu",
        help="Angle frame for L(theta) nodes: 'imu' (CH7, default) or 'enc' (CH5)",
    )
    parser.add_argument("--reg", type=float, default=0.002, help="2nd-difference smoothness weight (default: 0.002)")
    parser.add_argument("--win-ms", type=int, default=50, help="Integral window length in ms (default: 50)")
    parser.add_argument("--min-v", type=float, default=0.05, help="Minimum |omega| inside moving windows (rad/s)")
    parser.add_argument("--lag-cmd", type=int, default=25, help="IMU lag relative to t_cmd in ms (default: 25)")
    parser.add_argument("--lag-fb", type=int, default=15, help="IMU lag relative to t_fb in ms (default: 15)")
    parser.add_argument("--min-deg", type=float, default=None, help="Minimum node angle in deg")
    parser.add_argument("--max-deg", type=float, default=None, help="Maximum node angle in deg")
    parser.add_argument("--step-deg", type=float, default=1.0, help="Node spacing in deg (default: 1)")
    parser.add_argument("--sweep-lag", action="store_true", help="Print lag sweep table for t_cmd and t_fb")
    args = parser.parse_args()

    if args.min_deg is None:
        args.min_deg = -31.0 if args.angle_source == "imu" else -96.0
    if args.max_deg is None:
        args.max_deg = -12.0 if args.angle_source == "imu" else -72.0

    data = np.loadtxt(args.csv_path, delimiter=",", skiprows=1)
    if data.ndim != 2 or data.shape[1] < 15:
        raise ValueError(f"Expected 15-column VOFA+ CSV, got shape {data.shape}")

    t = data[:, 0]
    t_cmd, t_fb = data[:, 3], data[:, 4]
    enc_rad, enc_vel = data[:, 5], data[:, 6]
    imu_rad, imu_vel = data[:, 7], data[:, 8]
    st = np.round(data[:, 14]).astype(int)
    enc_deg = np.rad2deg(enc_rad)
    imu_deg = np.rad2deg(imu_rad)

    dt = np.diff(t)
    print(f"=== DATA HEALTH: {args.csv_path} ===")
    print(f"Rows: {len(data)}, span: {t[0]:.3f} -> {t[-1]:.3f} s ({t[-1] - t[0]:.3f} s)")
    print(f"dt(ms): median={np.median(dt)*1000:.3f}, min={np.min(dt)*1000:.3f}, max={np.max(dt)*1000:.3f}, >2.5ms={int(np.sum(dt > 0.0025))}")
    act = (st >= 1) & (st <= 6)
    if np.any(act):
        print(f"enc_deg active: [{enc_deg[act].min():.2f}, {enc_deg[act].max():.2f}] deg")
        print(f"imu_deg active: [{imu_deg[act].min():.2f}, {imu_deg[act].max():.2f}] deg")
        print(f"t_cmd active  : [{t_cmd[act].min():.2f}, {t_cmd[act].max():.2f}] N*m (sat>=26.9: {int(np.sum(np.abs(t_cmd[act]) >= 26.9))})")

    m0 = st == 0
    m4 = st == 4
    bias0 = float(np.mean(imu_vel[m0])) if np.any(m0) else 0.0
    std0 = float(np.std(imu_vel[m0])) if np.any(m0) else 0.0
    imu_vel_c = imu_vel - bias0

    print("\n=== HI12 GYRO (CH8) VERIFICATION ===")
    print(f"st=0 zero-bias: {bias0:+.6f} rad/s ({np.rad2deg(bias0):+.4f} deg/s), std={std0:.5f} rad/s")
    if np.sum(m4) > 100:
        t4, i4, iv4, ev4 = t[m4], imu_rad[m4], imu_vel_c[m4], enc_vel[m4]
        k = 10
        di4 = (i4[2 * k :] - i4[: -2 * k]) / (t4[2 * k :] - t4[: -2 * k])
        l_di, c_di, s_di = best_lag(iv4[k:-k], di4, 60)
        l_ev, c_ev, s_ev = best_lag(iv4[k:-k], ev4[k:-k], 60)
        l_tf, c_tf, s_tf = best_lag(t_fb[m4], t_cmd[m4], 20)
        print(f"CH8 vs d(CH7)/dt: lag={l_di:+d} ms, corr={c_di:+.5f}, slope={s_di:+.4f}")
        print(f"CH8 vs CH6      : lag={l_ev:+d} ms, corr={c_ev:+.5f}, slope={s_ev:+.4f}")
        print(f"t_fb vs t_cmd   : lag={l_tf:+d} ms, corr={c_tf:+.5f}, slope={s_tf:+.4f}")

    nodes_deg = np.arange(args.min_deg, args.max_deg + 0.5 * args.step_deg, args.step_deg)
    nodes_rad = np.deg2rad(nodes_deg)
    theta_rad = imu_rad if args.angle_source == "imu" else enc_rad
    shift_theta = args.angle_source == "imu"

    if args.sweep_lag:
        print("\n=== LAG SWEEP (t_cmd & t_fb) ===")
        for label, tau in (("t_cmd", t_cmd), ("t_fb", t_fb)):
            for lag in (0, 5, 10, 15, 20, 25, 30, 35):
                res = run_isid(t, st, theta_rad, nodes_rad, imu_vel_c, tau, lag, shift_theta, args.win_ms, args.min_v, args.reg)
                print(
                    f"  {label:5s} lag={lag:2d}ms: J={res['J']:.5f}, B={res['B']:+.4f}, Fc={res['Fc']:.4f} "
                    f"| Tr R2={res['tr_r2']:.4f} ({res['tr_rmse']:.3f}) | Val R2={res['val_r2']:.4f} ({res['val_rmse']:.3f})"
                )

    res_cmd = run_isid(t, st, theta_rad, nodes_rad, imu_vel_c, t_cmd, args.lag_cmd, shift_theta, args.win_ms, args.min_v, args.reg)
    res_fb = run_isid(t, st, theta_rad, nodes_rad, imu_vel_c, t_fb, args.lag_fb, shift_theta, args.win_ms, args.min_v, args.reg)

    frame_label = "IMU CH7" if args.angle_source == "imu" else "ENC CH5"
    print(f"\n=== JOINT ISID [{frame_label}] ({3 + len(nodes_deg)} PARAMS: J, B, Fc + {len(nodes_deg)} NODES) ===")
    for name, lag, res in (("t_cmd", args.lag_cmd, res_cmd), ("t_fb ", args.lag_fb, res_fb)):
        print(
            f"{name} (lag={lag:2d}ms, n_tr={res['n_tr']}, n_val={res['n_val']}, cond={res['cond']:.1f}): "
            f"J={res['J']:.5f} kg*m^2, B={res['B']:+.5f} N*m*s/rad, Fc={res['Fc']:.4f} N*m | "
            f"Tr R2={res['tr_r2']:.4f} (RMSE={res['tr_rmse']:.3f}) | "
            f"Val R2={res['val_r2']:.4f} (RMSE={res['val_rmse']:.3f})"
        )

    l_cmd = res_cmd["L"]
    l_fb = res_fb["L"]
    assert isinstance(l_cmd, np.ndarray) and isinstance(l_fb, np.ndarray)
    ang_col = "ImuDeg" if args.angle_source == "imu" else "EncDeg"
    print(f"\n{'Node':>4} {ang_col:>7} {'Rad':>8} {'L_cmd':>9} {'L_fb':>9}")
    for i, deg in enumerate(nodes_deg):
        print(f"L{i:<3} {deg:7.1f} {np.deg2rad(deg):8.4f} {l_cmd[i]:+9.3f} {l_fb[i]:+9.3f}")

    print("\n=== C++ SNIPPET (t_cmd aligned) ===")
    print("static constexpr float kNodeTorqueNm[kNodeCount] = {")
    for row_start in range(0, len(nodes_deg), 5):
        chunk = l_cmd[row_start : row_start + 5]
        vals = ", ".join(f"{v:+.3f}f" for v in chunk)
        comma = "," if row_start + 5 < len(nodes_deg) else ""
        deg_lo = nodes_deg[row_start]
        deg_hi = nodes_deg[min(row_start + 4, len(nodes_deg) - 1)]
        print(f"    {vals}{comma} // {deg_lo:.0f}° .. {deg_hi:.0f}°")
    print("};")
    print(f"// LQR cfg: J={res_cmd['J']:.4f}f, B={res_cmd['B']:.4f}f, Fc={res_cmd['Fc']:.4f}f")


if __name__ == "__main__":
    main()
