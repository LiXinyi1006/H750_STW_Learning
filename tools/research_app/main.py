"""H750 research workbench. Start s/w controls only after a firmware handshake."""
from pathlib import Path
import sys
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from serial import Serial, SerialException
from serial.tools import list_ports

from demo import Demo
from figures import LIVE_TICK_S, LIVE_WINDOW_S, STYLE, draw, export_csv, export_figure, time_window
from protocol import LineReader, default_devices, finite
from recipe_pane import RecipePane
from session import M2006_JOG_MAX_S, M2006_JOG_MIN_S, Session
from signal_pane import SignalPane


class SerialLink:
    def __init__(self, port):
        self.port = Serial(port, 115200, bytesize=8, parity="N", stopbits=1,
                           timeout=0, write_timeout=.15, rtscts=False, dsrdtr=False)
        self.reader = LineReader()

    def write(self, command):
        data = (command + "\r\n").encode("ascii")
        if self.port.write(data) != len(data):
            raise SerialException("串口未写完一条命令")

    def lines(self):
        return self.reader.feed(self.port.read(min(8192, self.port.in_waiting)))

    def close(self):
        self.port.close()


def number(x):
    return "—" if x is None else f"{x:.3g}"


class Workbench:
    def __init__(self, root):
        self.root = root
        root.title("H750 电机实验工作台")
        root.geometry("1350x880")
        root.minsize(1030, 750)
        self.link = None
        self.session = None
        self.selected = 8
        self.chart_nodes = {4, 8}
        self.software_enabled = set()
        self.plot_due = 0
        self.plot_limits = None
        self.plot_dirty = True
        self.history_start = None
        self.history_text = tk.StringVar(value=f"实时 · 0–{LIVE_WINDOW_S} s")
        self.shutdown_at = 0
        self.exit_on_close = False
        self.devices_presented = ()
        self.notice = tk.StringVar(value="选择调试 COM 口，或启动模拟实验。")
        self.mode = tk.StringVar(value="位置")
        self.port = tk.StringVar()
        self.value = tk.StringVar()
        self.position_speed = tk.StringVar(value="22.5")
        self.position_settings = {}
        self.speed = tk.StringVar(value="2")
        self.angle_scale_value = tk.DoubleVar()
        self.angle_previewed = False
        self.speed_scale_value = tk.DoubleVar()
        self.step_deg = tk.StringVar(value="1")
        self.duration = tk.StringVar(value="0.5")
        self.torque = tk.StringVar(value="0.05")
        self.ms = tk.StringVar(value="500")
        self.current = tk.StringVar(value="0.5")
        self.device_title = tk.StringVar(value="08  STW")
        self.feedback = tk.StringVar(value="尚无反馈")
        self.link_text = tk.StringVar(value="未连接")
        self.control_note = tk.StringVar()
        self.devices_open = tk.BooleanVar(value=False)
        self.device_summary = tk.StringVar()
        self.device_toggle = tk.StringVar(value="展开设备列表")
        style = ttk.Style(root)
        style.theme_use("clam")
        root.configure(bg="#f4f2ed")
        style.configure(".", font=("Microsoft YaHei UI", 10))
        style.configure("TFrame", background="#f4f2ed")
        style.configure("TLabel", background="#f4f2ed", foreground="#292622")
        style.configure("Headline.TLabel", font=("Microsoft YaHei UI", 18, "bold"))
        style.configure("Subhead.TLabel", font=("Microsoft YaHei UI", 12, "bold"))
        style.configure("TButton", padding=(9, 5), background="#e6e1d7", foreground="#302820")
        style.map("TButton", background=[("active", "#dbd4c6")])
        style.configure("Stop.TButton", foreground="#742820")
        style.configure("Compact.TButton", padding=(6, 3))
        style.configure("Active.TButton", padding=(6, 3), background="#d7dfcf", foreground="#263b2d")
        style.map("Active.TButton", background=[("active", "#c5d2bc")])
        style.configure("Primary.TButton", background="#36453b", foreground="#fffef8")
        style.map("Primary.TButton", background=[("active", "#495c50"), ("disabled", "#e6e1d7")],
                  foreground=[("disabled", "#777268")])
        style.configure("Card.TFrame", background="#ebe8df")
        style.configure("Readout.TLabel", background="#ebe8df", font=("Microsoft YaHei UI", 9))
        style.configure("Panel.TLabelframe", background="#f4f2ed", bordercolor="#d2cdc0")
        style.configure("Panel.TLabelframe.Label", background="#f4f2ed", foreground="#3f473e")
        style.configure("Horizontal.TProgressbar", background="#526348", troughcolor="#ded8cc")
        style.configure("TNotebook", background="#f4f2ed", bordercolor="#d2cdc0")
        style.map("TNotebook.Tab", background=[("selected", "#f9f7f1")])
        style.configure("Treeview", rowheight=26, background="#fbfaf7", fieldbackground="#fbfaf7", foreground="#2a2825")
        style.map("Treeview", background=[("selected", "#ded8cc")], foreground=[("selected", "#211f19")])
        style.configure("Treeview.Heading", background="#e7e2d8", foreground="#302b25")
        self._widgets()
        self.refresh_ports()
        self.sync_devices()
        self.render()
        root.bind("<Configure>", self.resize_device_list)
        self.root.protocol("WM_DELETE_WINDOW", lambda: self.disconnect(exit_app=True))
        self.root.after(35, self.tick)

    def _widgets(self):
        outer = ttk.Frame(self.root, padding=(14, 12))
        outer.pack(fill="both", expand=True)
        top = ttk.Frame(outer)
        top.pack(fill="x", pady=(0, 10))
        ttk.Label(top, text="电机实验工作台", style="Headline.TLabel").pack(side="left")
        ttk.Label(top, textvariable=self.link_text, padding=(14, 0)).pack(side="left")
        self.port_box = ttk.Combobox(top, textvariable=self.port, state="readonly", width=9)
        self.port_box.pack(side="left", padx=3)
        ttk.Button(top, text="刷新", command=self.refresh_ports).pack(side="left", padx=3)
        self.connect_btn = ttk.Button(top, text="连接", command=self.connect)
        self.connect_btn.pack(side="left", padx=3)
        self.demo_btn = ttk.Button(top, text="模拟实验", command=lambda: self.connect(True))
        self.demo_btn.pack(side="left", padx=3)
        self.all_stop = ttk.Button(top, text="全部停止", style="Stop.TButton", command=lambda: self.run("stop_all"))
        self.all_stop.pack(side="right", padx=3)
        self.arm = ttk.Button(top, text="启用操作", command=self.toggle_arm)
        self.arm.pack(side="right")
        ttk.Label(outer, textvariable=self.notice).pack(anchor="w", fill="x", pady=(0, 8))

        body = ttk.Frame(outer)
        body.pack(expand=True, fill="both")
        left = ttk.Frame(body, width=405)
        left.pack(side="left", fill="y", padx=(0, 12))
        left.pack_propagate(False)
        device_heading = ttk.Frame(left)
        device_heading.pack(fill="x", pady=(0, 6))
        ttk.Label(device_heading, textvariable=self.device_summary, style="Subhead.TLabel").pack(side="left")
        ttk.Button(device_heading, textvariable=self.device_toggle, command=self.toggle_devices,
                   style="Compact.TButton").pack(side="right", padx=(8, 0))
        self.device_list = ttk.Frame(left)
        self.device_controls = left
        device_table = ttk.Frame(self.device_list)
        device_table.pack(fill="x")
        self.tree = ttk.Treeview(device_table, columns=("plot", "type", "bus", "status"), height=5, selectmode="browse")
        for col, label, width in (("#0", "编号", 51), ("plot", "绘图", 52), ("type", "类型", 77),
                                  ("bus", "总线", 58), ("status", "状态", 119)):
            self.tree.heading(col, text=label)
            self.tree.column(col, width=width, minwidth=width, stretch=col == "status", anchor="center")
        device_scroll = ttk.Scrollbar(device_table, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=device_scroll.set)
        device_scroll.pack(side="right", fill="y")
        self.tree.pack(side="left", fill="x", expand=True)
        self.tree.bind("<Button-1>", self.click_plot)
        self.tree.bind("<<TreeviewSelect>>", self.choose)
        ttk.Label(self.device_list, text="点行切换电机，点「绘图」选择曲线。").pack(anchor="w", pady=(2, 5))
        self.tabs = ttk.Notebook(left)
        self.tabs.pack(fill="both", expand=True)
        manual = ttk.Frame(self.tabs, padding=8)
        self.tabs.add(manual, text="手动调试")
        self.recipes = RecipePane(self.tabs, self)
        self.tabs.add(self.recipes.frame, text="实验预设")
        self.tabs.bind("<<NotebookTabChanged>>", lambda _: self.resize_device_list())
        left = manual
        ttk.Label(left, textvariable=self.device_title, style="Subhead.TLabel").pack(anchor="w")
        ttk.Label(left, textvariable=self.feedback, wraplength=360, justify="left").pack(anchor="w", pady=(4, 6))
        selector = ttk.Frame(left)
        selector.pack(fill="x", pady=3)
        ttk.Label(selector, text="控制模式").pack(side="left")
        self.mode_box = ttk.Combobox(selector, state="readonly", textvariable=self.mode, width=13)
        self.mode_box.pack(side="right")
        self.mode_box.bind("<<ComboboxSelected>>", lambda _: self.mode_changed())
        self.form = ttk.Frame(left)
        self.form.pack(fill="x", pady=(4, 3))
        self.fields = {
            "angle": (self.value, "目标角度 (°)"),
            "position_speed": (self.position_speed, "位置速度 (°/s)"),
            "speed": (self.speed, "速度幅值"),
            "duration": (self.duration, f"运行时长 ({M2006_JOG_MIN_S:g}–{M2006_JOG_MAX_S:g} s)"),
            "torque": (self.torque, "目标力矩 (N·m)"),
            "ms": (self.ms, "施加时长 (ms)"),
            "current": (self.current, "电流上限 (A)")
        }
        self.field_widgets = {}
        for name, (variable, title) in self.fields.items():
            frame = ttk.Frame(self.form)
            label = ttk.Label(frame, text=title)
            label.pack(side="left")
            entry = ttk.Entry(frame, textvariable=variable, width=13, justify="right")
            if name == "position_speed":
                self.position_max_btn = ttk.Button(frame, text="用上限", width=6, command=self.use_position_limit)
                self.position_max_btn.pack(side="right", padx=(4, 0))
                self.position_speed_entry = entry
            entry.pack(side="right")
            self.field_widgets[name] = (frame, label)
        self.prepare = ttk.Button(left, text="使能", command=self.prepare_axis)
        self.zero = ttk.Button(left, text="设软件零点", command=lambda: self.run("command", self.selected, "zero"))
        self.apply = ttk.Button(left, text="应用目标", command=self.apply_target)
        self.direction = ttk.Frame(left)
        self.forward = ttk.Button(self.direction, text="正向 / 应用速度", command=lambda: self.apply_speed(1))
        self.reverse = ttk.Button(self.direction, text="反向 / 应用速度", command=lambda: self.apply_speed(-1))
        self.forward.pack(side="left", fill="x", expand=True, padx=(0, 3))
        self.reverse.pack(side="left", fill="x", expand=True)
        self.speed_scale = ttk.Scale(left, variable=self.speed_scale_value, command=self.slide_speed)
        self.angle_scale = ttk.Scale(left, variable=self.angle_scale_value, command=self.preview_angle)
        self.angle_scale.bind("<ButtonPress-1>", self.begin_angle_preview)
        self.angle_scale.bind("<ButtonRelease-1>", self.commit_angle_preview)
        self.angle_ruler = tk.Canvas(left, height=23, width=1, background="#f4f2ed", highlightthickness=0)
        self.angle_ruler.bind("<Configure>", lambda _: self.draw_angle_ruler())
        self.nudge = ttk.Frame(left)
        ttk.Button(self.nudge, text="− 步进", command=lambda: self.nudge_angle(-1)).pack(side="left")
        ttk.Entry(self.nudge, textvariable=self.step_deg, justify="center", width=6).pack(side="left", padx=4)
        ttk.Label(self.nudge, text="° / 步").pack(side="left")
        ttk.Button(self.nudge, text="+ 步进", command=lambda: self.nudge_angle(1)).pack(side="right")
        ttk.Label(left, textvariable=self.control_note, wraplength=350, justify="left").pack(side="bottom", anchor="w")
        stop_row = ttk.Frame(left)
        stop_row.pack(side="bottom", fill="x", pady=5)
        self.axis_stop = ttk.Button(stop_row, text="暂停 / 停止所选", style="Stop.TButton", command=self.stop_axis)
        self.axis_stop.pack(side="left", expand=True, fill="x")
        right = ttk.Frame(body)
        right.pack(side="left", fill="both", expand=True)
        self.signals = SignalPane(right, self)
        matplotlib.rcParams.update(STYLE)
        self.figure = Figure(figsize=(7.8, 5.5), dpi=95)
        self.canvas = FigureCanvasTkAgg(self.figure, master=right)
        footer = ttk.Frame(right)
        footer.pack(side="bottom", fill="x")
        history = ttk.Frame(footer)
        history.pack(fill="x")
        ttk.Label(history, textvariable=self.history_text, width=25).pack(side="left")
        self.history_bar = ttk.Scrollbar(history, orient="horizontal", command=self.scroll_history)
        self.history_bar.pack(side="left", fill="x", expand=True, padx=6)
        self.live_btn = ttk.Button(history, text="回到实时", command=self.follow_live)
        self.live_btn.pack(side="right")
        self.log_button = ttk.Button(history, text="展开日志", style="Compact.TButton", command=self.toggle_log)
        self.log_button.pack(side="right", padx=(0, 4))
        self.log = tk.Listbox(footer, height=3, font=("Consolas", 9), bg="#fbfaf7", fg="#3d3932",
                              highlightthickness=1, highlightbackground="#d4cfc5", borderwidth=0)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, pady=(4, 7))
        self.last_log = ()
        self.mode_changed()

    def refresh_ports(self):
        ports = [p.device for p in list_ports.comports()]
        self.port_box.configure(values=ports)
        if ports and self.port.get() not in ports:
            self.port.set(ports[0])

    def toggle_devices(self):
        opened = not self.devices_open.get()
        self.devices_open.set(opened)
        self.device_toggle.set("收起设备列表" if opened else "展开设备列表")
        if opened:
            if self.tabs.winfo_manager():
                self.device_list.pack(fill="x", before=self.tabs)
            else:
                self.device_list.pack(fill="x")
            self.resize_device_list()
            self.tree.see(str(self.selected))
        else:
            self.device_list.pack_forget()
            self.resize_device_list()

    def resize_device_list(self, event=None):
        if event is not None and event.widget is not self.root:
            return
        visible = max(2, min(8, len(self.tree.get_children())))
        if int(self.tree.cget("height")) != visible:
            self.tree.configure(height=visible)
        active_panel = self.tabs.nametowidget(self.tabs.select())
        available = self.device_controls.winfo_height()
        show_tabs = not self.devices_open.get() or available >= active_panel.winfo_reqheight() + 26 * visible + 125
        if show_tabs and not self.tabs.winfo_manager():
            self.tabs.pack(fill="both", expand=True)
        elif not show_tabs and self.tabs.winfo_manager():
            self.tabs.pack_forget()

    def toggle_log(self):
        if self.log.winfo_manager():
            self.log.pack_forget()
            self.log_button.configure(text="展开日志")
        else:
            self.log.pack(fill="x", pady=(5, 0))
            self.log_button.configure(text="收起日志")

    def connect(self, simulation=False):
        if self.link:
            self.disconnect()
            return
        port = self.port.get()
        if not simulation and not port:
            self.notice.set("未选择 COM 口")
            return
        try:
            self.link = Demo() if simulation else SerialLink(port)
            self.session = Session(self.link.write, simulation=simulation)
        except (SerialException, OSError) as error:
            self.lost(error)
            return
        self.software_enabled.clear()
        self.history_start = None
        self.plot_dirty = True
        self.position_settings.clear()
        self.sync_devices()
        self.position_speed.set(f"{self.device().default_position_speed:.6g}")
        self.signals.set_imu_axis()
        self.link_text.set("模拟数据" if simulation else f"{port} · 115200 8N1")
        self.render()

    def disconnect(self, exit_app=False):
        if not self.link:
            if exit_app:
                self.root.destroy()
            return
        self.exit_on_close = exit_app
        if self.session.source == "serial" and (self.session.armed or self.session.used or self.session.must_stop):
            self.run("stop_all")
            if self.link:
                self.shutdown_at = time.monotonic() + 3.2
        else:
            self.finish_close()

    def finish_close(self):
        if self.link and not self.session.paused:
            try:
                if self.session.stream is not None:
                    self.link.write("TSTREAM OFF")
                if self.session.imu_stream:
                    self.link.write("IMU STREAM OFF")
                if self.session.force_stream:
                    self.link.write("FORCE STREAM OFF")
                if self.session.cable_stream:
                    self.link.write("RING STREAM OFF")
                if self.session.displacement_stream:
                    self.link.write("DISP STREAM OFF")
            except (SerialException, OSError):
                pass
        self.lost(None)
        if self.exit_on_close:
            self.root.destroy()

    def lost(self, error):
        link, self.link = self.link, None
        if link:
            try:
                link.close()
            except (SerialException, OSError):
                pass
            self.plot_dirty = True
        self.shutdown_at = 0
        self.software_enabled.clear()
        if self.session:
            self.session.armed = False
            self.session.invalidate_cable()
            self.session.cable_stream = False
            self.session.invalidate_displacement()
            self.session.displacement_stream = False
            if self.session.experiment_active():
                self.session.experiment.finish(self.session, "unconfirmed", "连接已断开，无法确认实验停机")
            self.recipes.write_result(self.session)
        self.link_text.set("未连接")
        self.notice.set(f"串口已断开：{error}" if error else "已断开。")

    def run(self, method, *args):
        if not self.link or self.shutdown_at:
            return
        try:
            getattr(self.session, method)(*args)
        except ValueError as error:
            self.session.info(str(error))
        except (SerialException, OSError) as error:
            self.lost(error)
        else:
            self.render()
            return True
        self.render()
        return False

    def toggle_arm(self):
        if not self.link:
            return
        if self.session.armed:
            self.software_enabled.clear()
            self.run("stop_all")
        else:
            self.run("enable")

    def click_plot(self, event):
        item = self.tree.identify_row(event.y)
        if item and self.tree.identify_column(event.x) == "#1":
            i = int(item)
            self.chart_nodes.symmetric_difference_update({i})
            self.plot_dirty = True
            self.plot_due = 0
            self.render()
            return "break"

    def choose(self, _event):
        nodes = self.tree.selection()
        if not nodes:
            return
        old = self.selected
        self.selected = int(nodes[0])
        if old != self.selected:
            if self.session:
                self.session.live_speed.pop(old, None)
            self.mode.set("速度" if self.device().kind == "M2006" else "位置")
            self.value.set("")
            self.speed.set("5" if self.device().kind == "M2006" else "2")
            self.position_speed.set(f"{self.position_settings.get(self.selected, self.device().default_position_speed):.6g}")
            self.mode_changed()
        self.render()

    def device(self):
        return (self.session.devices if self.session else default_devices())[self.selected]

    def mode_changed(self):
        if self.session:
            self.session.live_speed.pop(self.selected, None)
        for widget in (self.zero, self.prepare, self.apply, self.direction, self.nudge,
                       self.angle_scale, self.angle_ruler, self.speed_scale):
            widget.pack_forget()
        for frame, _ in self.field_widgets.values():
            frame.pack_forget()
        d = self.device()
        self.mode_box.configure(values=("速度",) if d.kind == "M2006" else ("位置", "速度", "限时力矩"))
        if d.kind == "M2006":
            self.mode.set("速度")
        mode = self.mode.get()
        self.field_widgets["speed"][1].configure(text="速度 (输出轴 RPM)")
        limit = d.speed_limit if d.kind == "M2006" else d.speed_limit * 60 / d.ratio
        self.speed_scale.configure(from_=-limit, to=limit)
        self.speed_scale_value.set(0)
        self.configure_angle_range(d)
        fields = ("angle", "position_speed") if mode == "位置" else ("torque", "ms", "current") if mode == "限时力矩" else (
            ("speed", "duration") if d.kind == "M2006" else ("speed",))
        for name in fields:
            self.field_widgets[name][0].pack(fill="x", pady=2)
        if d.kind == "STW":
            self.zero.pack(fill="x", pady=2)
        self.prepare.configure(text="软件使能" if d.kind == "M2006" else
                               "速度使能 · 零速" if mode == "速度" else "使能 · 位置保持")
        self.prepare.pack(fill="x", pady=2)
        self.apply.configure(text="执行限时力矩实验" if mode == "限时力矩" else "转到目标")
        if mode == "位置":
            self.angle_scale.pack(fill="x", pady=(4, 0))
            self.angle_ruler.pack(fill="x")
            self.nudge.pack(fill="x", pady=3)
        if mode == "速度":
            self.speed_scale.pack(fill="x", pady=4)
        (self.direction if mode == "速度" else self.apply).pack(fill="x", pady=2)
        self.control_note.set(
            "先使能并启动限时点动。滑条调速不延长时长，滑到零请求零电流。"
            if d.kind == "M2006" else "位置速度在使能时应用，重新设定前先停到 IDLE。"
            if mode == "位置" else "调速滑条中间为零，换模式先停止。" if mode == "速度" else
            "台架实验。切入力矩时会解除位置保持，到期由固件撤销。")
        self.render()

    def configure_angle_range(self, device):
        self.angle_scale.configure(from_=device.minimum, to=device.maximum)
        self.angle_scale_value.set(max(device.minimum, min(device.maximum, finite(self.value.get()) or 0)))
        self.draw_angle_ruler()

    def draw_angle_ruler(self):
        canvas = self.angle_ruler
        canvas.delete("all")
        width = canvas.winfo_width()
        if width <= 24:
            return
        d = self.device()
        for n in range(9):
            x = 9 + (width - 18) * n / 8
            canvas.create_line(x, 1, x, 7 if n % 2 == 0 else 4, fill="#777064")
            if n % 2 == 0:
                degrees = d.minimum + (d.maximum - d.minimum) * n / 8
                canvas.create_text(x, 8, text=f"{degrees:.5g}°", fill="#4d473c",
                                   font=("Microsoft YaHei UI", 8),
                                   anchor="nw" if n == 0 else "ne" if n == 8 else "n")

    def use_position_limit(self):
        if self.link and (limit := self.device().position_limit) is not None:
            self.position_speed.set(f"{limit:g}")

    def prepare_axis(self):
        if not self.link:
            return
        if self.device().kind == "M2006":
            if self.session.ready(self.selected):
                self.software_enabled.add(self.selected)
                self.session.info("04  上位机操作已允许，等待速度指令")
                self.render()
            return
        if self.mode.get() == "速度":
            self.run("command", self.selected, "enable_speed")
        elif self.mode.get() == "位置":
            value = finite(self.position_speed.get())
            if value is None or value <= 0:
                self.session.info("请输入大于 0 的位置速度，单位 °/s")
                self.render()
                return
            d = self.device()
            # P is understood by old firmware and preserves its existing default.
            request = 0. if abs(value - d.default_position_speed) < .00001 else value
            if self.run("command", self.selected, "position", request):
                self.position_settings[self.selected] = value
        else:
            self.run("command", self.selected, "position")

    def apply_target(self):
        if not self.link:
            return
        if self.mode.get() == "限时力矩":
            values = [finite(var.get()) for var in (self.torque, self.ms, self.current)]
            if None in values:
                self.session.info("请填写有效力矩、时长和电流上限")
                return
            if messagebox.askokcancel("限时力矩实验", "切换时会短暂解除位置保持。请先固定台架，并支撑负载。继续执行？"):
                self.run("command", self.selected, "torque", *values)
        else:
            value = finite(self.value.get())
            if value is not None:
                self.run("command", self.selected, "target", value)
            else:
                self.session.info("请输入有效角度")

    def apply_speed(self, direction):
        if not self.link:
            return
        value = finite(self.speed.get())
        duration = finite(self.duration.get()) if self.device().kind == "M2006" else 0
        if value is None or duration is None:
            self.session.info("请填写有效转速和运行时长")
        elif self.device().kind != "M2006" or self.selected in self.software_enabled:
            rpm = abs(value) * direction
            limit = self.device().speed_limit
            if self.device().kind == "M2006" and self.selected not in self.session.jog:
                if abs(rpm) <= limit:
                    self.speed_scale_value.set(rpm)
                self.run("command", self.selected, "speed", rpm, duration)
            else:
                if self.run("queue_speed", self.selected, rpm):
                    self.speed_scale_value.set(rpm)

    def slide_speed(self, value):
        rpm = round(float(value), 2)
        if abs(rpm) < .12:
            rpm = 0.
        self.speed.set(f"{rpm:g}")
        if self.link and not self.shutdown_at:
            d = self.device()
            limit = d.speed_limit if d.kind == "M2006" else d.speed_limit * 60 / d.ratio
            try:
                self.session.queue_speed(self.selected, max(-limit, min(limit, rpm)))
            except ValueError as error:
                self.session.info(str(error))

    def preview_angle(self, value):
        self.value.set(f"{float(value):.2f}")
        self.angle_previewed = True

    def begin_angle_preview(self, _):
        self.angle_previewed = False

    def commit_angle_preview(self, _):
        if self.angle_previewed and self.angle_scale.instate(("!disabled",)):
            self.apply_target()
        self.angle_previewed = False

    def nudge_angle(self, sign):
        if not self.link or self.apply.instate(("disabled",)):
            return
        i = self.selected
        step = finite(self.step_deg.get())
        angle = self.session.status.get(i, {}).get("angle")
        if step is None or step <= 0 or angle is None:
            self.session.info("点动需要有效正步长和实测角度")
            return
        target = round(angle + step * sign, 2)
        if self.run("command", i, "target", target):
            self.value.set(f"{target:g}")
            self.angle_scale_value.set(target)

    def stop_axis(self):
        self.software_enabled.discard(self.selected)
        self.run("stop_one", self.selected)

    def toggle_stream(self):
        if self.link:
            return self.run("torque_stream", None if self.session.stream is not None else self.selected)

    def mark_plot_dirty(self):
        self.plot_dirty = True
        self.plot_due = 0

    def save_figure(self):
        file = filedialog.asksaveasfilename(defaultextension=".pdf", filetypes=[
            ("PDF vector", "*.pdf"), ("SVG vector", "*.svg"), ("PNG 600 dpi", "*.png")])
        if file:
            try:
                export_figure(file, list(self.session.rows), self.chart_nodes)
                self.notice.set(f"已导出 {Path(file).name}")
            except (ValueError, OSError) as error:
                messagebox.showerror("导出图", str(error))

    def save_csv(self):
        file = filedialog.asksaveasfilename(defaultextension=".csv", filetypes=[("CSV", "*.csv")])
        if file:
            try:
                export_csv(file, self.session.rows)
                self.notice.set(f"已导出 {Path(file).name}")
            except OSError as error:
                messagebox.showerror("导出数据", str(error))

    def sync_devices(self):
        devices = self.session.devices if self.session else default_devices()
        key = tuple(devices.values())
        if key == self.devices_presented:
            return
        self.devices_presented = key
        if self.selected not in devices:
            self.selected = next(iter(devices))
        self.tree.delete(*self.tree.get_children())
        for i in sorted(devices):
            self.tree.insert("", "end", iid=str(i), text=f"{i:02d}")
        self.tree.selection_set(str(self.selected))
        self.configure_angle_range(devices[self.selected])

    def render(self):
        s, linked = self.session, bool(self.link)
        self.sync_devices()
        d = self.device()
        devices = s.devices if s else default_devices()
        online_count = sum(s.fresh(i) for i in devices) if linked else 0
        self.device_summary.set(f"设备  {online_count} / {len(devices)} 在线")
        self.device_title.set(f"{d.id:02d}  {d.kind}  ·  CAN{d.bus}")
        for i, device in devices.items():
            current = s.status.get(i) if s else None
            status = "在线" if linked and s.fresh(i) else "离线 / 失鲜" if linked and current else "待反馈"
            self.tree.item(str(i), values=("✓" if i in self.chart_nodes else "□", device.kind, f"CAN{device.bus}", status))
        data = s.status.get(d.id, {}) if s else {}
        online = linked and s.fresh(d.id)
        axis = {1: "IDLE", 8: "闭环"}.get(data.get("state"), "—") if online else "—"
        operation = ("待停机确认" if data.get("stopping") else "速度运行" if data.get("running") else
                     "零电流" if data.get("current") == 0 else "待反馈") if online else "待反馈"
        self.feedback.set(
            (f"角度 {number(data.get('angle') if online else None)} °    " if d.kind == "STW" else "") +
            f"输出轴 {number(data.get('rpm') if online else None)} RPM\n" +
            (f"{axis}   {'已设零' if data.get('zero') else '未设零'}  {data.get('error') or ''}"
             if d.kind == "STW" else f"{operation}   电流指令 {number(data.get('current') if online else None)} mA"))
        experiment = linked and s.experiment_active()
        ready = linked and not self.shutdown_at and not experiment and s.ready(d.id)
        idle = data.get("state") == 1
        mode = self.mode.get()
        confirm = s.confirmed.get(d.id) if s else None
        self._enable(self.arm, linked and (s.armed or not s.arming and not s.paused and s.estop is False and not s.must_stop))
        self.arm.configure(text="结束操作" if linked and s.armed else "启用操作")
        self.connect_btn.configure(text="断开" if linked else "连接")
        self._enable(self.demo_btn, not linked)
        self._enable(self.all_stop, linked and not self.shutdown_at)
        self._enable(self.axis_stop, linked and not self.shutdown_at)
        self._enable(self.zero, ready and d.kind == "STW" and idle)
        self._enable(self.prepare, ready and (d.kind == "M2006" or idle and data.get("zero") and
                     (mode != "速度" or s.negotiated)))
        self._enable(self.apply, ready and confirm == "position" and data.get("state") == 8)
        speed_ready = ready and (d.id in self.software_enabled if d.kind == "M2006" else
                                 s.negotiated and confirm == "speed" and data.get("state") == 8)
        self._enable(self.forward, speed_ready)
        self._enable(self.reverse, speed_ready)
        self._enable(self.speed_scale, bool(linked and not experiment and not self.shutdown_at and s.armed and online
                     and not s.must_stop and (d.id in s.jog if d.kind == "M2006" else confirm == "speed" and axis == "闭环")))
        self._enable(self.angle_scale, mode == "位置" and self.apply.instate(("!disabled",)))
        edit_position_speed = not experiment and (not online or idle) and (not s or d.id not in s.pending)
        self._enable(self.position_speed_entry, edit_position_speed)
        self._enable(self.position_max_btn, linked and edit_position_speed and d.position_limit is not None)
        speed_hint = s.position_speed_hint(d) if linked else "°/s"
        self.field_widgets["position_speed"][1].configure(text=f"位置速度 · {speed_hint}")
        self.signals.render(s, linked, experiment, d, online)
        self.recipes.render(s, linked, devices)
        if linked:
            self.notice.set(s.notice)
        lines = tuple(s.log)[-3:] if s else ()
        if lines != self.last_log:
            self.log.delete(0, "end")
            for stamp, msg in lines:
                self.log.insert("end", f"{stamp}  {msg}")
            self.last_log = lines

    @staticmethod
    def _enable(widget, enabled):
        widget.state(("!disabled",) if enabled else ("disabled",))

    def history_extent(self):
        if self.session is None:
            return 0., 0.
        rows = self.session.rows
        elapsed = max(0., self.session.clock() - self.session.start) if self.link else (rows[-1]["t_s"] if rows else 0.)
        first = rows[0]["t_s"] if len(rows) == rows.maxlen else 0.
        return first, elapsed

    def scroll_history(self, action, offset, amount=None):
        first, elapsed = self.history_extent()
        if elapsed - first <= LIVE_WINDOW_S:
            return
        if action == "moveto":
            requested = first + float(offset) * (elapsed - first)
        else:
            visible, _ = time_window(elapsed, first, self.history_start)
            requested = visible + int(offset) * (LIVE_WINDOW_S if amount == "pages" else LIVE_TICK_S)
        self.history_start = time_window(elapsed, first, requested)[0]
        self.plot_dirty = True

    def follow_live(self):
        self.history_start = None
        self.plot_dirty = True

    def refresh_plot(self):
        first, elapsed = self.history_extent()
        limits = time_window(elapsed, first, self.history_start)
        start, end = limits
        span = max(LIVE_WINDOW_S, elapsed - first)
        self.history_bar.set((start - first) / span, min(1., (end - first) / span))
        live = self.history_start is None
        self._enable(self.history_bar, elapsed - first > LIVE_WINDOW_S)
        self._enable(self.live_btn, not live)
        self.history_text.set(f"{'实时' if live else '回看'} · {start:.1f}–{end:.1f} s")
        if not self.plot_dirty and not (live and self.link) and self.plot_limits == limits:
            return
        rows = []
        if self.session:
            for row in reversed(self.session.rows):
                stamp = row["t_s"]
                if stamp < start:
                    break
                if stamp <= end:
                    rows.append(row)
        metrics = self.signals.metrics(rows, self.chart_nodes)
        draw(self.figure, rows[::-1], self.chart_nodes, limits, metrics, time_step=LIVE_TICK_S)
        self.canvas.draw_idle()
        self.plot_limits = limits
        self.plot_dirty = False

    def tick(self):
        now = time.monotonic()
        if self.link:
            try:
                for line in self.link.lines():
                    self.session.receive(line)
                self.session.poll(self.selected)
                self.recipes.write_result(self.session)
            except (SerialException, OSError) as error:
                self.lost(error)
            if self.shutdown_at and (not self.session.must_stop or now >= self.shutdown_at):
                self.finish_close()
                if self.exit_on_close:
                    return
        if now >= self.plot_due:
            self.plot_due = now + .4
            self.refresh_plot()
            self.render()
        self.root.after(35, self.tick)


if __name__ == "__main__":
    root = tk.Tk()
    smoke = "--smoke" in sys.argv
    if smoke:
        root.withdraw()
    app = Workbench(root)
    if smoke:
        app.connect(True)
        app.signals.buttons["弹簧位移"].invoke()
        root.after(1400, lambda: (app.finish_close(), root.destroy()))
    root.mainloop()
