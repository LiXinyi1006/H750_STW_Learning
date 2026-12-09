"""Acquisition controls and plot selection for the workbench."""
import tkinter as tk
from tkinter import ttk

from figures import CABLE_METRIC, DISP_ADC_METRIC, DISP_METRIC, FORCE_METRICS, IMU_METRIC, METRICS


VIEW_METRICS = {
    "运动": METRICS,
    "IMU": (IMU_METRIC,),
    "六维力": FORCE_METRICS,
    "绳索拉力": (CABLE_METRIC,),
    "弹簧位移": (DISP_METRIC,),
    "拉力与位移": (CABLE_METRIC, DISP_METRIC),
    "位移 ADC": (DISP_ADC_METRIC,),
}


def measurement(value, digits=2):
    return "—" if value is None else f"{value:.{digits}f}"


class SignalPane:
    def __init__(self, parent, app):
        self.app = app
        self.view = tk.StringVar(value="运动")
        self.overlay_angle = tk.BooleanVar()
        self.axis = tk.StringVar(value="Pitch")
        self.reverse = tk.BooleanVar()
        self.buttons = {}
        self.details = ttk.Frame(parent, style="Card.TFrame", padding=(9, 6))
        header = ttk.Frame(parent)
        header.pack(fill="x")
        ttk.Label(header, text="实时信号", style="Subhead.TLabel").pack(side="left")
        self.csv_button = ttk.Button(header, text="导出 CSV", command=app.save_csv)
        self.csv_button.pack(side="right", padx=(5, 0))
        self.figure_button = ttk.Button(header, text="导出图", command=app.save_figure)
        self.figure_button.pack(side="right")

        controls = ttk.LabelFrame(parent, text="采集", style="Panel.TLabelframe", padding=(7, 4))
        controls.pack(fill="x", pady=(7, 5))
        channels = (
            ("电机力矩", "运动", app.toggle_stream),
            ("IMU", "IMU", lambda: app.run("toggle_imu")),
            ("六维力", "六维力", lambda: app.run("toggle_force")),
            ("绳索拉力", "绳索拉力", lambda: app.run("toggle_cable")),
            ("弹簧位移", "弹簧位移", lambda: app.run("toggle_displacement")),
        )
        for col, (label, view, command) in enumerate(channels):
            controls.columnconfigure(col, weight=1)
            button = ttk.Button(controls, text=f"开启{label}", style="Compact.TButton",
                                command=lambda name=label, dest=view, action=command: self.toggle(name, dest, action))
            button.grid(row=0, column=col, sticky="ew", padx=2)
            self.buttons[label] = button

        viewbar = ttk.Frame(parent)
        viewbar.pack(fill="x", pady=(1, 5))
        ttk.Label(viewbar, text="曲线视图").pack(side="left")
        view_box = ttk.Combobox(viewbar, values=tuple(VIEW_METRICS), width=12, state="readonly", textvariable=self.view)
        view_box.pack(side="left", padx=6)
        view_box.bind("<<ComboboxSelected>>", lambda _: self.change_view())
        self.overlay = ttk.Checkbutton(viewbar, text="对照卷轮 / 摆臂角", variable=self.overlay_angle,
                                       command=self.app.mark_plot_dirty)
        self.overlay.pack(side="left")
        self.details.pack(fill="x")

        self.imu_values = tk.StringVar()
        self.force_values = tk.StringVar()
        self.cable_values = tk.StringVar()
        self.disp_values = tk.StringVar()
        self.calibration_notice = tk.StringVar()
        self.imu_detail = ttk.Frame(self.details, style="Card.TFrame")
        row = ttk.Frame(self.imu_detail, style="Card.TFrame")
        row.pack(fill="x")
        self.axis_box = ttk.Combobox(row, values=("Pitch", "Roll", "Yaw"), width=6,
                                     state="readonly", textvariable=self.axis)
        self.axis_box.pack(side="left")
        self.axis_box.bind("<<ComboboxSelected>>", lambda _: self.set_imu_axis())
        self.sign = ttk.Checkbutton(row, text="反向", variable=self.reverse, command=self.set_imu_axis)
        self.sign.pack(side="left", padx=5)
        self.imu_zero = ttk.Button(row, text="设摆臂零点", style="Compact.TButton",
                                   command=lambda: app.run("imu_zero"))
        self.imu_zero.pack(side="left")
        ttk.Label(self.imu_detail, textvariable=self.imu_values, style="Readout.TLabel",
                  justify="left").pack(anchor="w", pady=(4, 0))
        self.force_detail = ttk.Label(self.details, textvariable=self.force_values, style="Readout.TLabel")
        self.cable_detail = ttk.Label(self.details, textvariable=self.cable_values, style="Readout.TLabel")
        self.disp_detail = ttk.Frame(self.details, style="Card.TFrame")
        ttk.Label(self.disp_detail, textvariable=self.disp_values, style="Readout.TLabel").pack(side="left", anchor="w")
        self.calibration = ttk.Button(self.disp_detail, text="零点 / 标定", command=self.open_calibration,
                                      style="Compact.TButton")
        self.calibration.pack(side="right", padx=(6, 0))
        self.detail_widgets = (self.imu_detail, self.force_detail, self.cable_detail, self.disp_detail)
        self.calibration_window = None
        self.calibration_controls = ()
        self.change_view()

    def toggle(self, name, view, command):
        starting = not self.buttons[name].cget("text").startswith("关闭")
        if command() and starting:
            self.view.set(view)
            self.change_view()

    def set_imu_axis(self):
        if self.app.session:
            self.app.run("imu_axis", self.axis.get().lower(), -1 if self.reverse.get() else 1)

    def change_view(self):
        view = self.view.get()
        for widget in self.detail_widgets:
            widget.pack_forget()
        widgets = {
            "IMU": (self.imu_detail,), "六维力": (self.force_detail,),
            "绳索拉力": (self.cable_detail,), "弹簧位移": (self.disp_detail,),
            "拉力与位移": (self.cable_detail, self.disp_detail), "位移 ADC": (self.disp_detail,),
        }.get(view, ())
        for widget in widgets:
            widget.pack(fill="x", anchor="w", pady=1)
        if widgets:
            if not self.details.winfo_manager():
                self.details.pack(fill="x", after=self.overlay.master)
        else:
            self.details.pack_forget()
        self.app._enable(self.overlay, view != "运动")
        self.app.mark_plot_dirty()

    def metrics(self, rows, nodes):
        view = self.view.get()
        if view == "运动":
            return METRICS + (IMU_METRIC,) if any(row.get("pitch") is not None for row in rows) else METRICS

        metrics = VIEW_METRICS[view]
        if DISP_METRIC in metrics and not any(
                row.get(key) is not None for row in rows for key in ("disp_left_mm", "disp_right_mm")):
            metrics = tuple(DISP_ADC_METRIC if metric == DISP_METRIC else metric for metric in metrics)
        if self.overlay_angle.get() and any(
                row.get("joint_angle") is not None or
                (row["node"] in nodes and (row.get("angle") is not None or row.get("angle_target") is not None))
                for row in rows):
            return (METRICS[0], *metrics)
        return metrics

    def open_calibration(self):
        if self.calibration_window and self.calibration_window.winfo_exists():
            self.calibration_window.lift()
            return
        window = self.calibration_window = tk.Toplevel(self.app.root)
        window.title("左右弹簧位移标定")
        window.transient(self.app.root)
        body = ttk.Frame(window, padding=15)
        body.pack(fill="both", expand=True)
        ttk.Label(body, text="在机械参考位置对左右一起设零。将一侧压缩已知距离并保持，"
                  "输入该侧相对零点的毫米数，再点对应标定按钮。", wraplength=360,
                  justify="left").grid(row=0, column=0, columnspan=3, sticky="w", pady=(0, 9))
        zero = ttk.Button(body, text="设置左右零点",
                          command=lambda: self.app.run("set_displacement_reference"))
        zero.grid(row=1, column=0, columnspan=3, sticky="w")
        controls = [zero]
        for row, (side, label) in enumerate((("LEFT", "左侧"), ("RIGHT", "右侧")), start=2):
            value = tk.StringVar(window)
            ttk.Label(body, text=f"{label}已知压缩 (mm)").grid(row=row, column=0, sticky="w", pady=3)
            ttk.Entry(body, textvariable=value, width=9).grid(row=row, column=1, padx=6)
            button = ttk.Button(body, text=f"标定{label}", command=lambda axis=side, val=value:
                                self.app.run("set_displacement_reference", axis, val.get()))
            button.grid(row=row, column=2, pady=3, sticky="ew")
            controls.append(button)
        ttk.Label(body, textvariable=self.disp_values, wraplength=360).grid(
            row=4, column=0, columnspan=3, sticky="w", pady=(7, 1))
        ttk.Label(body, textvariable=self.calibration_notice, wraplength=360).grid(
            row=5, column=0, columnspan=3, sticky="w")
        ttk.Label(body, text="压缩方向输入正值。零点和标定在 STM32 重启后需重新设置。",
                  wraplength=360).grid(row=6, column=0, columnspan=3, sticky="w", pady=(6, 0))
        self.calibration_controls = controls
        self.app.render()

    def render(self, session, linked, experiment, device, online):
        s = session
        enabled = linked and not s.paused and not self.app.shutdown_at
        states = (
            ("电机力矩", enabled and (s.stream is not None or online and device.kind == "STW"),
             linked and s.stream is not None),
            ("IMU", enabled and not experiment, linked and s.imu_stream),
            ("六维力", enabled and not experiment, linked and s.force_stream),
            ("绳索拉力", enabled and not experiment, linked and s.cable_stream),
            ("弹簧位移", enabled and not experiment, linked and s.displacement_stream),
        )
        for name, available, active in states:
            button = self.buttons[name]
            label = f"{s.stream:02d} 力矩" if name == "电机力矩" and active else name
            button.configure(text=f"{'关闭' if active else '开启'}{label}",
                             style="Active.TButton" if active else "Compact.TButton")
            self.app._enable(button, available)
        self.app._enable(self.figure_button, bool(s and s.rows))
        self.app._enable(self.csv_button, bool(s and s.rows))
        self.app._enable(self.axis_box, enabled and not experiment)
        self.app._enable(self.sign, enabled and not experiment)
        self.app._enable(self.imu_zero, enabled and not experiment and s.imu_is_fresh())

        imu = s.imu if linked and s.imu_is_fresh() else {}
        motion = s.imu_motion if imu and s.clock() - s.imu_motion.get("at", 0) < 1.3 else {}
        imu_text = "    ".join(f"{label} {measurement(imu.get(key))}°" for key, label in (
            ("pitch", "Pitch"), ("roll", "Roll"), ("yaw", "Yaw"), ("joint_angle", "摆臂相对角")))
        if motion:
            imu_text += "\n" + "    ".join(f"{label} " + " / ".join(
                measurement(motion.get(f"{key}_{axis}")) for axis in "xyz")
                for key, label in (("gyro", "角速度 rad/s"), ("accel", "加速度 m/s²")))
        self.imu_values.set(imu_text)
        force = s.force if linked and s.force_is_fresh() else {}
        self.force_values.set("    ".join(f"{key.upper()} {measurement(force.get(key))}" for key in
                                        ("fx", "fy", "fz", "mx", "my", "mz")) + "   ·   N / N·m")
        cable = s.cable if linked and s.cable_is_fresh() else {}
        self.cable_values.set(f"左绳 CH1  {measurement(cable.get('cable_left_n'))} N     "
                              f"右绳 CH2  {measurement(cable.get('cable_right_n'))} N")
        disp = s.displacement if linked and s.displacement_is_fresh() else {}
        values = []
        for side, label in (("left", "左"), ("right", "右")):
            raw, mm = disp.get(f"disp_{side}_raw"), disp.get(f"disp_{side}_mm")
            values.append(f"{label}  {measurement(mm, 3)} mm" if mm is not None else
                          f"{label}  ADC {raw}" if raw is not None else f"{label}  —")
        suffix = "  ·  待标定" if disp and any(disp.get(f"disp_{side}_mm") is None
                                           for side in ("left", "right")) else ""
        if linked and s.displacement_stream and not disp:
            status = {"STALE": "数据失鲜", "ADC_CAL_FAILED": "ADC 初始化失败",
                      "ADC_PAIR_ERROR": "ADC 双路采样异常"}.get(s.displacement_state, "等待有效数据")
            suffix = f"  ·  {status}"
        self.disp_values.set("     ".join(values) + suffix)
        self.app._enable(self.calibration, enabled and not experiment)
        self.calibration_notice.set(s.displacement_notice if linked else "未连接 STM32")
        if self.calibration_window and self.calibration_window.winfo_exists():
            can_set = bool(enabled and not experiment and disp and not (s.used or s.pending or s.must_stop))
            for index, button in enumerate(self.calibration_controls):
                self.app._enable(button, can_set and (index == 0 or disp.get("disp_zero") == 1))
