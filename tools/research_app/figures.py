"""Export plots from samples, without UI chrome or screenshots."""
from datetime import datetime, timezone
import csv
from pathlib import Path

from matplotlib import rc_context
from matplotlib.figure import Figure
from matplotlib.ticker import MaxNLocator, MultipleLocator


METRICS = (
    ("angle", "angle_target", "Angle (deg)"),
    ("rpm", "speed_target", "Output speed (rpm)"),
    ("torque", "torque_target", "Drive torque (N·m)"),
)
INK = ("#292723", "#87473b", "#526348", "#6d6048", "#636263", "#725152", "#43494a", "#877749")
DASH = ("-", "--", "-.", (0, (6, 3, 2, 3)), (0, (5, 1)), (0, (3, 1, 1, 1)), (0, (8, 2)), (0, (2, 2)))
STYLE = {"font.family": "serif", "font.serif": ["Times New Roman", "DejaVu Serif"],
         "font.size": 8, "axes.linewidth": .7, "pdf.fonttype": 42, "svg.fonttype": "none",
         "axes.unicode_minus": True, "savefig.facecolor": "white"}
CSV_FIELDS = ("node", "source", "t_s", "utc_iso", "tick", "angle", "angle_target",
              "rpm", "speed_target", "torque", "torque_target", "current")
CSV_HEADERS = ("node", "source", "elapsed_s", "host_time_utc", "stm32_torque_rx_ms",
               "output_angle_deg", "target_angle_deg", "output_speed_rpm", "target_speed_rpm",
               "drive_torque_nm", "target_torque_nm", "current_command_ma")
CSV_FIELDS += ("pitch", "roll", "yaw", "joint_angle", "imu_age_ms", "imu_axis", "imu_zero_deg", "imu_sign",
               "gyro_x", "gyro_y", "gyro_z", "accel_x", "accel_y", "accel_z")
CSV_HEADERS += ("imu_pitch_deg", "imu_roll_deg", "imu_yaw_deg", "arm_relative_deg", "imu_euler_age_ms",
                "imu_reference_axis", "imu_zero_deg", "imu_reference_sign",
                "gyro_x_rad_s", "gyro_y_rad_s", "gyro_z_rad_s", "accel_x_m_s2", "accel_y_m_s2", "accel_z_m_s2")
CSV_FIELDS += ("force_fresh", "force_seq", "force_tick", "fx", "fy", "fz", "mx", "my", "mz")
CSV_HEADERS += ("force6d_fresh", "force6d_seq", "stm32_force_rx_ms",
                "force_fx_n", "force_fy_n", "force_fz_n", "force_mx_nm", "force_my_nm", "force_mz_nm")
CSV_FIELDS += ("cable_fresh", "cable_seq", "cable_tick", "cable_left_g", "cable_right_g",
               "cable_left_n", "cable_right_n")
CSV_HEADERS += ("cable_fresh", "cable_seq", "stm32_cable_rx_ms", "cable_ch1_raw_g", "cable_ch2_raw_g",
                "cable_left_tension_n", "cable_right_tension_n")
CSV_FIELDS += ("disp_fresh", "disp_seq", "disp_tick", "disp_zero", "disp_left_raw", "disp_right_raw",
               "disp_left_mm", "disp_right_mm")
CSV_HEADERS += ("spring_disp_fresh", "spring_disp_seq", "stm32_disp_sample_ms", "spring_disp_zero_set",
                "spring_left_adc", "spring_right_adc", "spring_left_compression_mm", "spring_right_compression_mm")
IMU_METRIC = ("pitch", None, "IMU attitude (deg)")
FORCE_METRICS = (("fx", None, "Sensor force (N)"), ("mx", None, "Sensor moment (N·m)"))
CABLE_METRIC = ("cable_left_n", None, "Cable tension (N)")
DISP_METRIC = ("disp_left_mm", None, "Spring displacement (mm)")
DISP_ADC_METRIC = ("disp_left_raw", None, "Displacement ADC (counts)")
PAIRED_SIGNALS = {
    CABLE_METRIC[0]: ("cable_fresh", "cable_left_n", "cable_right_n", "Left cable (CH1)", "Right cable (CH2)"),
    DISP_METRIC[0]: ("disp_fresh", "disp_left_mm", "disp_right_mm", "Left spring", "Right spring"),
    DISP_ADC_METRIC[0]: ("disp_fresh", "disp_left_raw", "disp_right_raw", "Left ADC", "Right ADC"),
}
LIVE_WINDOW_S = 30
LIVE_TICK_S = 5


def time_window(elapsed, oldest=0., requested=None):
    """Return a fixed-width viewport clamped to the retained recording."""
    latest_start = max(oldest, elapsed - LIVE_WINDOW_S)
    start = latest_start if requested is None else min(latest_start, max(oldest, requested))
    return start, start + LIVE_WINDOW_S


def draw(fig: Figure, rows, selected, limits=None, metrics=METRICS, time_step=None):
    """Each panel labels its own time axis and uses the same viewing interval."""
    fig.clear()
    fig.set_facecolor("white")
    timeline = fig.subplots(len(metrics), 1, squeeze=False)[:, 0]
    fig.subplots_adjust(left=.145, right=.97, top=.95, bottom=.105, hspace=.56 if time_step else .76)
    if limits is None and rows:
        first, last = min(row["t_s"] for row in rows), max(row["t_s"] for row in rows)
        padding = max(.05, (last - first) * .025)
        limits = (max(0, first - padding), last + padding)
    selected = sorted(selected)
    by_node = {i: [r for r in rows if r["node"] == i] for i in selected}
    for ax, (measured, target, label) in zip(timeline, metrics):
        ax.set_ylabel(label)
        ax.set_xlabel("Elapsed time (s)", labelpad=2)
        ax.spines[["top", "right"]].set_visible(False)
        ax.yaxis.set_major_locator(MaxNLocator(4))
        ax.xaxis.set_major_locator(MultipleLocator(time_step) if time_step else MaxNLocator(6))
        ax.ticklabel_format(axis="x", style="plain", useOffset=False)
        ax.tick_params(direction="out", length=3, width=.65)
        ax.grid(axis="y", color="#dfddd8", linewidth=.45)
        paired = PAIRED_SIGNALS.get(measured)
        if paired or measured in ("angle", "pitch", "fx", "mx"):
            if measured == "angle":
                channels = (("joint_angle", "Arm relative (IMU)", "#526348"),)
            elif measured == "pitch":
                channels = tuple((key.lower(), key, color) for key, color in zip(("Pitch", "Roll", "Yaw"), INK))
            elif paired:
                _, left, right, left_label, right_label = paired
                channels = ((left, left_label, INK[0]), (right, right_label, INK[1]))
            else:
                channels = tuple((measured[0] + axis, measured[0].upper() + axis, color)
                                 for axis, color in zip("xyz", INK))
            freshness = paired[0] if paired else "force_fresh" if measured in ("fx", "mx") else None
            gap = .35 if freshness else 1.3
            for key, title, color in channels:
                t, y = [], []
                ref = None
                for row in rows:
                    is_gap = freshness is not None and row.get(freshness) == 0
                    if row["node"] is not None or (key not in row and not is_gap):
                        continue
                    stamp, value = row["t_s"], row.get(key)
                    current = tuple(row.get(field) for field in ("imu_axis", "imu_zero_deg", "imu_sign"))
                    if t and (stamp - t[-1] > gap or (key == "joint_angle" and ref != current)):
                        t.append(stamp)
                        y.append(float("nan"))
                    t.append(stamp)
                    y.append(value if value is not None else float("nan"))
                    ref = current
                if any(value == value for value in y):
                    ax.plot(t, y, color=color, linestyle="--" if paired and key == paired[2] else "-",
                            linewidth=1.15, label=title,
                            marker="." if len(t) == 1 else None)
        for n, i in enumerate(selected if target else ()):
            color, dash = INK[n % len(INK)], DASH[n % len(DASH)]
            for key in (measured, target):
                xy = [(row["t_s"], row[key]) for row in by_node[i] if row.get(key) is not None]
                if not xy:
                    continue
                t, y = [], []
                for time, value in xy:
                    if t and time - t[-1] > 2.6:
                        t.append(time); y.append(float("nan"))
                    t.append(time); y.append(value)
                setpoint = key == target
                ax.plot(t, y, color=color, linestyle=":" if setpoint else dash,
                        linewidth=.9 if setpoint else 1.25, alpha=.68 if setpoint else 1,
                        drawstyle="steps-post" if setpoint and measured != "torque" else "default",
                        marker="." if len(t) == 1 else None,
                        label=f"{i:02d} {'target' if setpoint else 'feedback'}")
        if ax.lines:
            ax.legend(loc="best", frameon=False, fontsize=7, ncols=min(4, len(ax.lines)))
        if limits:
            ax.set_xlim(*limits)
    return timeline


def export_figure(path, rows, selected):
    path = Path(path)
    if path.suffix.lower() not in {".svg", ".pdf", ".png"}:
        raise ValueError("请选择 SVG、PDF 或 PNG")
    metrics = [metric for metric in METRICS if any(r["node"] in selected and r.get(metric[0]) is not None for r in rows)]
    if METRICS[0] not in metrics and any(r.get("joint_angle") is not None for r in rows):
        metrics.insert(0, METRICS[0])
    if any(r.get("pitch") is not None for r in rows):
        metrics.append(IMU_METRIC)
    if any(r.get("force_fresh") == 1 for r in rows):
        metrics.extend(FORCE_METRICS)
    if any(r.get("cable_fresh") == 1 for r in rows):
        metrics.append(CABLE_METRIC)
    if any(r.get(key) is not None for r in rows for key in ("disp_left_mm", "disp_right_mm")):
        metrics.append(DISP_METRIC)
    elif any(r.get("disp_fresh") == 1 for r in rows):
        metrics.append(DISP_ADC_METRIC)
    if not metrics:
        raise ValueError("没有可导出的电机或传感器测量数据")
    with rc_context(STYLE):
        fig = Figure(figsize=(6.9, max(2.45, 1.65 * len(metrics) + .4)), dpi=120)
        draw(fig, rows, selected, metrics=metrics)
        if rows and rows[0]["source"] == "simulation":
            fig.text(.5, .982, "Simulated data", ha="center", fontsize=8)
        fig.savefig(path, dpi=600, bbox_inches="tight", pad_inches=.06)


def export_csv(path, rows):
    with open(path, "w", encoding="utf-8-sig", newline="") as stream:
        out = csv.writer(stream)
        out.writerow(CSV_HEADERS)
        for row in rows:
            record = {**row, "utc_iso": datetime.fromtimestamp(row["wall"], timezone.utc).isoformat()}
            out.writerow([record.get(key) for key in CSV_FIELDS])
