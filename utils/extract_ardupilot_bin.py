"""Extract ATT, CTUN/BARO, RCOU PWM, and VIBE data from an ArduPilot DataFlash .bin log.

Generates clean CSV files and publication-style 300-DPI PNG figures matching the
Tricopter thesis formatting (`utils/apply_thesis_style.m` palette and Times New Roman).
"""

import argparse
import csv
import os
import struct
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

# ArduPilot DataFlash binary FMT character -> (struct format, scale factor)
FMT_MAP = {
    "a": ("32h", None),
    "b": ("b", 1.0),
    "B": ("B", 1.0),
    "h": ("h", 1.0),
    "H": ("H", 1.0),
    "i": ("i", 1.0),
    "I": ("I", 1.0),
    "f": ("f", 1.0),
    "d": ("d", 1.0),
    "n": ("4s", None),
    "N": ("16s", None),
    "Z": ("64s", None),
    "c": ("h", 0.01),
    "C": ("H", 0.01),
    "e": ("i", 0.01),
    "E": ("I", 0.01),
    "L": ("i", 1e-7),
    "M": ("B", 1.0),
    "q": ("q", 1.0),
    "Q": ("Q", 1.0),
}

# Okabe-Ito inspired palette matching utils/apply_thesis_style.m
PALETTE = {
    "blue":   "#0052AD",
    "red":    "#D12929",
    "green":  "#008F57",
    "orange": "#D97305",
    "purple": "#7A3DA3",
    "gray":   "#595959",
    "black":  "#1A1A1A",
}


def parse_bin(bin_path, t_start, t_end):
    """Parse ATT, CTUN, BARO(I=0), RCOU, VIBE(IMU=0) and SERVO*_FUNCTION PARMs."""
    with open(bin_path, "rb") as f:
        data = f.read()

    n = len(data)
    i = 0
    fmts = {}
    servo_fn = {}
    att, ctun, baro, rcou, vibe = [], [], [], [], []
    wanted = {"PARM", "ATT", "CTUN", "BARO", "RCOU", "VIBE"}

    while i + 3 <= n:
        if data[i] != 0xA3 or data[i + 1] != 0x95:
            i += 1
            continue
        mt = data[i + 2]
        if mt == 0x80:
            if i + 89 > n:
                break
            ft_t, ft_l, ft_n, ft_f, ft_c = struct.unpack_from("<BB4s16s64s", data, i + 3)
            nm = ft_n.split(b"\x00", 1)[0].decode("ascii", "ignore")
            fs = ft_f.split(b"\x00", 1)[0].decode("ascii", "ignore")
            cs = ft_c.split(b"\x00", 1)[0].decode("ascii", "ignore").split(",")
            pf, scs, ok = "<", [], True
            for ch in fs:
                if ch not in FMT_MAP:
                    ok = False
                    break
                pf += FMT_MAP[ch][0]
                scs.append(FMT_MAP[ch][1])
            fmts[ft_t] = (nm, ft_l, cs, struct.Struct(pf) if ok else None, scs)
            i += 89
            continue

        if mt not in fmts:
            i += 1
            continue
        nm, ml, cs, st, scs = fmts[mt]
        if i + ml > n:
            break

        if st is not None and (3 + st.size == ml) and nm in wanted:
            raw = st.unpack_from(data, i + 3)
            if len(raw) == len(cs):
                d = {}
                for k, v, sc in zip(cs, raw, scs):
                    if isinstance(v, bytes):
                        d[k] = v.split(b"\x00", 1)[0].decode("ascii", "ignore")
                    elif sc is not None and sc != 1.0:
                        d[k] = v * sc
                    else:
                        d[k] = v

                if nm == "PARM":
                    p_name = d.get("Name", "")
                    if p_name.startswith("SERVO") and p_name.endswith("_FUNCTION"):
                        servo_fn[p_name] = int(round(d["Value"]))
                else:
                    t = d["TimeUS"] / 1e6
                    if t_start <= t <= t_end:
                        if nm == "ATT":
                            att.append((t, d["DesRoll"], d["Roll"], d["DesPitch"], d["Pitch"], d["DesYaw"], d["Yaw"]))
                        elif nm == "CTUN":
                            ctun.append((t, d["DAlt"], d["Alt"], d["ThO"]))
                        elif nm == "BARO" and d.get("I", 0) == 0:
                            baro.append((t, d["Alt"]))
                        elif nm == "RCOU":
                            rcou.append((t, d["C1"], d["C2"], d["C4"], d["C7"]))
                        elif nm == "VIBE" and d.get("IMU", 0) == 0:
                            vibe.append((t, d["VibeX"], d["VibeY"], d["VibeZ"], d.get("Clip", 0)))
        i += ml

    return {
        "servo_fn": servo_fn,
        "att":  np.array(att, dtype=float),
        "ctun": np.array(ctun, dtype=float),
        "baro": np.array(baro, dtype=float),
        "rcou": np.array(rcou, dtype=float),
        "vibe": np.array(vibe, dtype=float),
    }


def export_csvs(parsed, t_start, out_dir):
    """Write extracted CSV tables with relative time t_rel (s) and raw log time t_log (s)."""
    os.makedirs(out_dir, exist_ok=True)

    specs = [
        ("att.csv",  parsed["att"],  ["t_log_s", "t_rel_s", "DesRoll_deg", "Roll_deg", "DesPitch_deg", "Pitch_deg", "DesYaw_deg", "Yaw_deg"]),
        ("alt.csv",  parsed["ctun"], ["t_log_s", "t_rel_s", "DAlt_m", "Alt_m", "ThO_norm"]),
        ("rcou.csv", parsed["rcou"], ["t_log_s", "t_rel_s", "C1_PWM_us", "C2_PWM_us", "C4_PWM_us", "C7_Servo_PWM_us"]),
        ("vibe.csv", parsed["vibe"], ["t_log_s", "t_rel_s", "VibeX_mps2", "VibeY_mps2", "VibeZ_mps2", "Clip"]),
    ]
    for fname, arr, header in specs:
        fp = os.path.join(out_dir, fname)
        with open(fp, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(header)
            for row in arr:
                t_log = row[0]
                t_rel = t_log - t_start
                w.writerow([f"{t_log:.4f}", f"{t_rel:.4f}"] + [f"{v:.4f}" if isinstance(v, float) else str(v) for v in row[1:]])


def compute_metrics(parsed, t_start, t_end, hover_start):
    """Compute quantitative metrics for full [t_start, t_end] and steady hover [hover_start, t_end]."""
    def stats_window(w0, w1):
        att  = parsed["att"]
        ctun = parsed["ctun"]
        rcou = parsed["rcou"]
        vibe = parsed["vibe"]

        ma = (att[:, 0] >= w0) & (att[:, 0] <= w1)
        mc = (ctun[:, 0] >= w0) & (ctun[:, 0] <= w1)
        mr = (rcou[:, 0] >= w0) & (rcou[:, 0] <= w1)
        mv = (vibe[:, 0] >= w0) & (vibe[:, 0] <= w1)

        er = att[ma, 1] - att[ma, 2]
        ep = att[ma, 3] - att[ma, 4]
        ey = (att[ma, 5] - att[ma, 6] + 180.0) % 360.0 - 180.0

        alt_err = ctun[mc, 1] - ctun[mc, 2]

        return {
            "t0_rel": w0 - t_start,
            "t1_rel": w1 - t_start,
            "roll_rmse":  float(np.sqrt(np.mean(er ** 2))),
            "roll_peak":  float(np.max(np.abs(er))),
            "pitch_rmse": float(np.sqrt(np.mean(ep ** 2))),
            "pitch_peak": float(np.max(np.abs(ep))),
            "yaw_rmse":   float(np.sqrt(np.mean(ey ** 2))),
            "yaw_peak":   float(np.max(np.abs(ey))),
            "dalt_mean":  float(np.mean(ctun[mc, 1])),
            "alt_mean":   float(np.mean(ctun[mc, 2])),
            "alt_std":    float(np.std(ctun[mc, 2])),
            "alt_rmse":   float(np.sqrt(np.mean(alt_err ** 2))),
            "tho_mean":   float(np.mean(ctun[mc, 3])),
            "c1_mean": float(np.mean(rcou[mr, 1])), "c1_min": float(np.min(rcou[mr, 1])), "c1_max": float(np.max(rcou[mr, 1])),
            "c2_mean": float(np.mean(rcou[mr, 2])), "c2_min": float(np.min(rcou[mr, 2])), "c2_max": float(np.max(rcou[mr, 2])),
            "c4_mean": float(np.mean(rcou[mr, 3])), "c4_min": float(np.min(rcou[mr, 3])), "c4_max": float(np.max(rcou[mr, 3])),
            "c7_mean": float(np.mean(rcou[mr, 4])), "c7_min": float(np.min(rcou[mr, 4])), "c7_max": float(np.max(rcou[mr, 4])),
            "vibe_x": float(np.mean(vibe[mv, 1])),
            "vibe_y": float(np.mean(vibe[mv, 2])),
            "vibe_z": float(np.mean(vibe[mv, 3])),
            "clip_delta": int(round(vibe[mv, 4][-1] - vibe[mv, 4][0])) if mv.any() else 0,
        }

    return {
        "full":  stats_window(t_start, t_end),
        "hover": stats_window(hover_start, t_end),
    }


def setup_mpl_thesis_style():
    plt.rcParams.update({
        "font.family": "serif",
        "font.serif": ["Times New Roman", "DejaVu Serif"],
        "font.size": 10.5,
        "axes.edgecolor": "#1A1A1A",
        "axes.linewidth": 0.85,
        "axes.labelsize": 10.5,
        "axes.titlesize": 11.0,
        "xtick.direction": "in",
        "ytick.direction": "in",
        "xtick.color": "#1A1A1A",
        "ytick.color": "#1A1A1A",
        "legend.fontsize": 9.2,
        "legend.frameon": True,
        "legend.facecolor": "white",
        "legend.edgecolor": "#B8B8B8",
        "legend.framealpha": 0.95,
    })


def plot_attitude(parsed, t_start, t_end, hover_start, out_png):
    setup_mpl_thesis_style()
    att = parsed["att"]
    t_rel = att[:, 0] - t_start
    t_hov = hover_start - t_start
    t_dur = t_end - t_start

    fig, axes = plt.subplots(3, 1, figsize=(16.0 / 2.54, 10.6 / 2.54), dpi=300, sharex=True)
    fig.patch.set_facecolor("white")

    panels = [
        (axes[0], att[:, 1], att[:, 2], "Roll (°)",  PALETTE["blue"],  "Đặt (DesRoll)",  "Thực tế (Roll)"),
        (axes[1], att[:, 3], att[:, 4], "Pitch (°)", PALETTE["red"],   "Đặt (DesPitch)", "Thực tế (Pitch)"),
        (axes[2], att[:, 5], att[:, 6], "Yaw (°)",   PALETTE["green"], "Đặt (DesYaw)",   "Thực tế (Yaw)"),
    ]

    for ax, y_des, y_act, ylabel, col, lbl_des, lbl_act in panels:
        ax.set_facecolor("white")
        ax.plot(t_rel, y_act, color=col, linewidth=1.45, label=lbl_act, zorder=3)
        ax.plot(t_rel, y_des, color=PALETTE["black"], linestyle="--", linewidth=1.2, label=lbl_des, zorder=4)
        ax.axvline(t_hov, color=PALETTE["gray"], linestyle=":", linewidth=1.1, zorder=2)
        ax.set_ylabel(ylabel)
        ax.set_xlim(0, t_dur)
        ax.grid(True, alpha=0.25, color="#595959", linewidth=0.6)
        ax.legend(loc="upper right", ncol=2, borderpad=0.35, columnspacing=1.0, handlelength=2.0)

    # Set clean ylim headroom so legends and phase labels never touch curves
    # Roll [-9.5, 11.2], Pitch [-7.5, 9.5], Yaw [218, 348]
    axes[0].set_ylim(-5.5, 11.2)
    axes[1].set_ylim(-7.5, 9.2)
    axes[2].set_ylim(218, 348)

    y_top = axes[0].get_ylim()[1]
    axes[0].text(t_hov * 0.5, y_top - 0.65, "Cất cánh", ha="center", va="top",
                 fontsize=9.2, fontstyle="italic", color="#404040")
    axes[0].text(t_hov + 2.0, y_top - 0.65, "Bay treo ổn định", ha="left", va="top",
                 fontsize=9.2, fontstyle="italic", color="#404040")

    axes[2].set_xlabel("Thời gian (s)")
    fig.tight_layout(h_pad=0.6)
    os.makedirs(os.path.dirname(out_png), exist_ok=True)
    fig.savefig(out_png, dpi=300, bbox_inches="tight", pad_inches=0.06, facecolor="white")
    plt.close(fig)


def plot_pwm_alt(parsed, t_start, t_end, hover_start, out_png):
    setup_mpl_thesis_style()
    ctun = parsed["ctun"]
    rcou = parsed["rcou"]
    tc_rel = ctun[:, 0] - t_start
    tr_rel = rcou[:, 0] - t_start
    t_hov = hover_start - t_start
    t_dur = t_end - t_start

    fig, axes = plt.subplots(3, 1, figsize=(16.0 / 2.54, 11.4 / 2.54), dpi=300, sharex=True)
    fig.patch.set_facecolor("white")

    # Panel 1: Altitude DAlt vs Alt
    ax1 = axes[0]
    ax1.set_facecolor("white")
    ax1.plot(tc_rel, ctun[:, 2], color=PALETTE["blue"], linewidth=1.6, label="Độ cao thực tế (Alt)")
    ax1.plot(tc_rel, ctun[:, 1], color=PALETTE["black"], linestyle="--", linewidth=1.25, label="Độ cao đặt (DAlt)")
    ax1.axvline(t_hov, color=PALETTE["gray"], linestyle=":", linewidth=1.1)
    ax1.set_ylabel("Độ cao (m)")
    ax1.set_ylim(0.0, max(ctun[:, 2].max(), ctun[:, 1].max()) + 1.05)
    ax1.grid(True, alpha=0.25, color="#595959", linewidth=0.6)
    ax1.legend(loc="lower right", ncol=2, borderpad=0.35, columnspacing=1.0)
    y_top = ax1.get_ylim()[1]
    ax1.text(t_hov * 0.5, y_top - 0.20, "Cất cánh", ha="center", va="top",
             fontsize=9.2, fontstyle="italic", color="#404040")
    ax1.text(t_hov + 2.0, y_top - 0.20, "Bay treo ổn định", ha="left", va="top",
             fontsize=9.2, fontstyle="italic", color="#404040")

    # Panel 2: Three BLDC motor PWM signals (distinct color + linestyle)
    ax2 = axes[1]
    ax2.set_facecolor("white")
    ax2.plot(tr_rel, rcou[:, 1], color=PALETTE["blue"],  linestyle="-",  linewidth=1.35, label="C1 (Động cơ 1)")
    ax2.plot(tr_rel, rcou[:, 2], color=PALETTE["red"],   linestyle="--", linewidth=1.25, label="C2 (Động cơ 2)")
    ax2.plot(tr_rel, rcou[:, 3], color=PALETTE["green"], linestyle="-.", linewidth=1.25, label="C4 (Động cơ đuôi)")
    ax2.axvline(t_hov, color=PALETTE["gray"], linestyle=":", linewidth=1.1)
    ax2.set_ylabel("PWM động cơ (µs)")
    ax2.set_ylim(1040, 1940)
    ax2.grid(True, alpha=0.25, color="#595959", linewidth=0.6)
    ax2.legend(loc="lower right", ncol=3, borderpad=0.35, columnspacing=0.9, handlelength=2.1)

    # Panel 3: Tail servo PWM vs 1500 us neutral
    ax3 = axes[2]
    ax3.set_facecolor("white")
    ax3.axhline(1500.0, color=PALETTE["black"], linestyle="--", linewidth=1.15, label="Vị trí trung tâm (1500 µs)")
    ax3.plot(tr_rel, rcou[:, 4], color=PALETTE["orange"], linewidth=1.45, label="C7 (Servo nghiêng đuôi)")
    ax3.axvline(t_hov, color=PALETTE["gray"], linestyle=":", linewidth=1.1)
    ax3.set_ylabel("PWM servo (µs)")
    ax3.set_xlabel("Thời gian (s)")
    ax3.set_xlim(0, t_dur)
    ax3.set_ylim(1335, 1565)
    ax3.grid(True, alpha=0.25, color="#595959", linewidth=0.6)
    ax3.legend(loc="upper right", ncol=2, borderpad=0.35, columnspacing=1.0)

    fig.tight_layout(h_pad=0.6)
    os.makedirs(os.path.dirname(out_png), exist_ok=True)
    fig.savefig(out_png, dpi=300, bbox_inches="tight", pad_inches=0.06, facecolor="white")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description="Extract ArduPilot .bin flight data and plot hover figures.")
    parser.add_argument("--bin",         default=r"FLYDAY_7/2026-12-01 14-07-40.bin")
    parser.add_argument("--t-start",     type=float, default=496.0)
    parser.add_argument("--t-end",       type=float, default=586.0)
    parser.add_argument("--hover-start", type=float, default=514.0)
    parser.add_argument("--out-csv-dir", default=r"FLYDAY_7/extracted")
    parser.add_argument("--fig-att",     default=r"figures/Fig_7_2_Hover_Attitude.png")
    parser.add_argument("--fig-pwm-alt", default=r"figures/Fig_7_3_Hover_PWM_Alt.png")
    args = parser.parse_args()

    parsed = parse_bin(args.bin, args.t_start, args.t_end)
    export_csvs(parsed, args.t_start, args.out_csv_dir)
    metrics = compute_metrics(parsed, args.t_start, args.t_end, args.hover_start)

    plot_attitude(parsed, args.t_start, args.t_end, args.hover_start, args.fig_att)
    plot_pwm_alt(parsed, args.t_start, args.t_end, args.hover_start, args.fig_pwm_alt)

    print("SERVO_FUNCTION:", {k: parsed["servo_fn"][k] for k in sorted(parsed["servo_fn"]) if parsed["servo_fn"][k] > 0})
    for phase in ("full", "hover"):
        m = metrics[phase]
        print(f"\n=== METRICS [{phase.upper()}]: t_rel=[{m['t0_rel']:.1f}, {m['t1_rel']:.1f}] s ===")
        print(f"  Roll : RMSE = {m['roll_rmse']:.2f} deg, peak |e| = {m['roll_peak']:.2f} deg")
        print(f"  Pitch: RMSE = {m['pitch_rmse']:.2f} deg, peak |e| = {m['pitch_peak']:.2f} deg")
        print(f"  Yaw  : RMSE = {m['yaw_rmse']:.2f} deg, peak |e| = {m['yaw_peak']:.2f} deg")
        print(f"  Alt  : mean = {m['alt_mean']:.2f} +- {m['alt_std']:.2f} m (DAlt mean = {m['dalt_mean']:.2f} m, RMSE = {m['alt_rmse']:.2f} m)")
        print(f"  ThO  : mean = {m['tho_mean']*100:.1f} %")
        print(f"  RCOU C1: {m['c1_mean']:.0f} us [{m['c1_min']:.0f}..{m['c1_max']:.0f}]")
        print(f"  RCOU C2: {m['c2_mean']:.0f} us [{m['c2_min']:.0f}..{m['c2_max']:.0f}]")
        print(f"  RCOU C4: {m['c4_mean']:.0f} us [{m['c4_min']:.0f}..{m['c4_max']:.0f}]")
        print(f"  RCOU C7: {m['c7_mean']:.0f} us [{m['c7_min']:.0f}..{m['c7_max']:.0f}] (offset from 1500 = {m['c7_mean']-1500:+.0f} us)")
        print(f"  VIBE : ({m['vibe_x']:.2f}, {m['vibe_y']:.2f}, {m['vibe_z']:.2f}) m/s^2, Clip delta = {m['clip_delta']}")


if __name__ == "__main__":
    main()
