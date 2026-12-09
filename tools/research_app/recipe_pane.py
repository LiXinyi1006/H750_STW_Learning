"""Position sequence editor. The session owns all motion and timing decisions."""
from dataclasses import asdict
from datetime import datetime
import json
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from experiment import EXPERIMENT_MODE_LABELS, EXPERIMENT_RUNNERS, Recipe
from figures import export_csv, export_figure


class RecipePane:
    def __init__(self, parent, app):
        self.app = app
        self.output = None
        self.saved = None
        self.frame = ttk.Frame(parent, padding=8)
        header = ttk.Frame(self.frame)
        header.pack(fill="x", pady=(0, 5))
        ttk.Label(header, text="实验模式", style="Subhead.TLabel").pack(side="left")
        self.load_btn = ttk.Button(header, text="打开预设", style="Compact.TButton", command=self.load)
        self.load_btn.pack(side="right", padx=(4, 0))
        self.save_btn = ttk.Button(header, text="保存预设", style="Compact.TButton", command=self.save)
        self.save_btn.pack(side="right")
        self.mode_labels = {label: key for key, label in EXPERIMENT_MODE_LABELS.items()}
        self.mode = tk.StringVar(value=EXPERIMENT_MODE_LABELS["position"])
        self.mode_box = ttk.Combobox(self.frame, values=tuple(self.mode_labels), state="readonly", textvariable=self.mode)
        self.mode_box.pack(fill="x", pady=(0, 4))
        self.mode_box.bind("<<ComboboxSelected>>", lambda _: self.change_mode())
        self.mode_note = ttk.Label(self.frame, wraplength=325, justify="left")
        self.editors = []
        self.setup = ttk.LabelFrame(self.frame, text="运行条件", padding=5, style="Panel.TLabelframe")
        form = ttk.Frame(self.setup)
        form.pack(fill="x")
        self.data = {}
        for n, (key, title, initial) in enumerate((
                ("node", "节点", "8"), ("speed", "速度上限 °/s", "5"),
                ("repeats", "重复", "1"), ("tolerance", "到位误差 °", "0.5"))):
            r, c = divmod(n, 2)
            label = ttk.Label(form, text=title)
            label.grid(row=r, column=2*c, sticky="w", padx=3, pady=2)
            variable = self.data[key] = tk.StringVar(value=initial)
            if key == "node":
                self.nodes = ttk.Combobox(form, textvariable=variable, width=4, state="readonly")
                self.nodes.grid(row=r, column=2*c+1, padx=3)
                self.editors.append(self.nodes)
            elif key == "speed":
                self.speed_label = label
                controls = ttk.Frame(form)
                controls.grid(row=r, column=2*c+1, padx=3)
                speed = ttk.Entry(controls, textvariable=variable, width=6)
                speed.pack(side="left")
                self.editors.append(speed)
                self.speed_max_btn = ttk.Button(controls, text="用上限", width=6, style="Compact.TButton",
                                                command=self.use_speed_limit)
                self.speed_max_btn.pack(side="left", padx=(4, 0))
            else:
                entry = ttk.Entry(form, textvariable=variable, width=6)
                entry.grid(row=r, column=2*c+1, padx=3, sticky="w")
                self.editors.append(entry)
        self.data["preload"] = tk.StringVar()
        ttk.Label(form, text="预紧备注").grid(row=2, column=0, padx=3, sticky="w")
        preload = ttk.Entry(form, textvariable=self.data["preload"], width=20)
        preload.grid(row=2, column=1, columnspan=3, sticky="ew")
        self.editors.append(preload)
        self.require = tk.BooleanVar()
        require_imu = ttk.Checkbutton(self.setup, text="需有效 IMU 摆臂角度", variable=self.require)
        require_imu.pack(anchor="w", pady=(4, 0))
        self.editors.append(require_imu)
        self.sequence = ttk.LabelFrame(self.frame, text="位置步骤", padding=5, style="Panel.TLabelframe")
        table = ttk.Frame(self.sequence)
        table.pack(fill="x")
        self.steps = ttk.Treeview(table, columns=("angle", "dwell", "timeout"), height=4, selectmode="browse")
        self.steps.heading("#0", text="步")
        self.steps.column("#0", width=39, minwidth=33, stretch=False, anchor="center")
        for key, title in zip(self.steps["columns"], ("目标 °", "保持 s", "到位超时 s")):
            self.steps.heading(key, text=title)
            self.steps.column(key, width=89, anchor="center")
        scroll = ttk.Scrollbar(table, orient="vertical", command=self.steps.yview)
        self.steps.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.steps.pack(side="left", fill="x", expand=True)
        self.steps.bind("<<TreeviewSelect>>", self.select_step)
        fields = ttk.Frame(self.sequence)
        fields.pack(fill="x", pady=(5, 3))
        self.step_values = [tk.StringVar(value=x) for x in ("5", "1", "10")]
        for col, (var, label) in enumerate(zip(self.step_values, ("目标角度 °", "保持 s", "到位超时 s"))):
            fields.columnconfigure(col, weight=1, uniform="values")
            ttk.Label(fields, text=label).grid(row=0, column=col, padx=2)
            entry = ttk.Entry(fields, textvariable=var, width=8, justify="center")
            entry.grid(row=1, column=col, sticky="ew", padx=2)
            self.editors.append(entry)
        row = ttk.Frame(self.sequence)
        row.pack(fill="x")
        for label, fn in (("添加", self.add_step), ("更新", self.update_step),
                          ("上移", lambda: self.move(-1)), ("下移", lambda: self.move(1)), ("删除", self.delete)):
            button = ttk.Button(row, text=label, command=fn, width=5, style="Compact.TButton")
            button.pack(side="left", expand=True, fill="x", padx=1)
            self.editors.append(button)
        self.footer = ttk.Frame(self.frame)
        self.footer.pack(side="bottom", fill="x", pady=(5, 0))
        self.hint = tk.StringVar()
        self.progress = ttk.Progressbar(self.footer, mode="determinate")
        self.progress.pack(fill="x", pady=(0, 4))
        ttk.Label(self.footer, textvariable=self.hint, wraplength=335, justify="left").pack(anchor="w")
        actions = ttk.Frame(self.footer)
        actions.pack(fill="x", pady=(5, 0))
        self.start_btn = ttk.Button(actions, text="开始实验", command=self.start, style="Primary.TButton")
        self.start_btn.pack(side="left")
        self.stop_btn = ttk.Button(actions, text="停止实验", style="Stop.TButton", command=self.stop)
        self.stop_btn.pack(side="left", padx=4)
        self.export_btn = ttk.Button(actions, text="导出本轮图", command=self.figure)
        self.export_btn.pack(side="right")
        for angle in (5, -5, 0):
            self.steps.insert("", "end", values=(angle, 1, 10))
        self.number_steps()
        self.change_mode()

    def change_mode(self):
        if self.mode_labels[self.mode.get()] == "position":
            self.mode_note.pack_forget()
            self.setup.pack(side="top", fill="x", pady=(0, 5))
            self.sequence.pack(side="top", fill="x")
        else:
            self.setup.pack_forget()
            self.sequence.pack_forget()
            self.mode_note.configure(text=f"{self.mode.get()}等待固件与序列执行器接入。")
            self.mode_note.pack(side="top", anchor="w", pady=(7, 0))
        if hasattr(self.app, "recipes"):
            self.app.render()
            self.app.root.after_idle(self.app.resize_device_list)

    def number_steps(self):
        items = self.steps.get_children()
        for index, item in enumerate(items, start=1):
            self.steps.item(item, text=str(index))
        self.sequence.configure(text=f"位置步骤 · {len(items)} / 24")

    def select_step(self, _):
        if selection := self.steps.selection():
            for var, value in zip(self.step_values, self.steps.item(selection[0], "values")):
                var.set(value)

    def add_step(self):
        if len(self.steps.get_children()) < 24:
            item = self.steps.insert("", "end", values=[v.get() for v in self.step_values])
            self.steps.selection_set(item)
            self.steps.see(item)
            self.number_steps()

    def update_step(self):
        if selection := self.steps.selection():
            self.steps.item(selection[0], values=[v.get() for v in self.step_values])

    def delete(self):
        if selection := self.steps.selection():
            self.steps.delete(*selection)
            self.number_steps()

    def move(self, direction):
        if selection := self.steps.selection():
            item = selection[0]
            self.steps.move(item, "", max(0, self.steps.index(item) + direction))
            self.steps.see(item)
            self.number_steps()

    def recipe(self):
        data = {key: var.get() for key, var in self.data.items()}
        steps = [dict(zip(self.steps["columns"], self.steps.item(item, "values"))) for item in self.steps.get_children()]
        mode = self.mode_labels[self.mode.get()]
        return Recipe.read({**data, "steps": steps, "version": 1, "mode": mode, "require_imu": self.require.get()})

    @staticmethod
    def document(recipe):
        return {"version": 1, **asdict(recipe)}

    def save(self):
        try:
            recipe = self.recipe()
            path = filedialog.asksaveasfilename(defaultextension=".json", filetypes=[("实验预设", "*.json")])
            if path:
                self.write_json(Path(path), self.document(recipe))
        except (OSError, ValueError) as error:
            messagebox.showerror("保存预设", str(error))

    def load(self):
        path = filedialog.askopenfilename(filetypes=[("实验预设", "*.json")])
        if not path:
            return
        try:
            recipe = Recipe.read(json.loads(Path(path).read_text(encoding="utf-8")))
        except (OSError, ValueError) as error:
            messagebox.showerror("打开预设", str(error))
            return
        for key, variable in self.data.items():
            variable.set(getattr(recipe, key))
        self.mode.set(EXPERIMENT_MODE_LABELS[recipe.mode])
        self.require.set(recipe.require_imu)
        self.steps.delete(*self.steps.get_children())
        for step in recipe.steps:
            self.steps.insert("", "end", values=(step.angle, step.dwell, step.timeout))
        self.number_steps()
        self.change_mode()

    def start(self):
        try:
            recipe = self.recipe()
            self.app.session.validate_experiment(recipe)
            directory = filedialog.askdirectory(title="选择实验记录存放目录")
            if not directory or not self.app.link:
                return
            self.app.session.validate_experiment(recipe)
            output = Path(directory) / datetime.now().strftime("run-%Y%m%d-%H%M%S-%f")
            output.mkdir(exist_ok=False)
            self.write_json(output / "recipe.json", self.document(recipe))
            self.output = output
            if self.app.run("start_experiment", recipe):
                self.app.chart_nodes.add(recipe.node)
                self.saved = None
        except (OSError, ValueError) as error:
            messagebox.showerror("开始实验", str(error))

    def stop(self):
        run = self.app.session.experiment
        if run and run.active:
            self.app.run("stop_one", run.recipe.node)

    def use_speed_limit(self):
        node = self.data["node"].get()
        if self.app.link and node.isdigit():
            device = self.app.session.devices.get(int(node))
            if device and device.position_limit is not None:
                self.data["speed"].set(f"{device.position_limit:g}")

    def render(self, session, linked, devices):
        nodes = tuple(str(i) for i, d in devices.items() if d.kind == "STW")
        self.nodes.configure(values=nodes)
        run = session.experiment if session else None
        active = bool(run and run.active)
        runnable = self.mode_labels[self.mode.get()] in EXPERIMENT_RUNNERS
        node = self.data["node"].get()
        device = devices.get(int(node)) if node.isdigit() else None
        speed_hint = session.position_speed_hint(device) if linked and device and device.kind == "STW" else "°/s"
        self.speed_label.configure(text=f"速度 · {speed_hint}")
        self.speed_max_btn.state(("!disabled",) if linked and not active and device and
                                 device.position_limit is not None else ("disabled",))
        for widget in (*self.editors, self.mode_box, self.load_btn):
            self.app._enable(widget, not active)
        self.app._enable(self.save_btn, runnable and not active)
        self.start_btn.state(("!disabled",) if linked and session.armed and not active and runnable else ("disabled",))
        self.stop_btn.state(("!disabled",) if linked and active else ("disabled",))
        self.export_btn.state(("!disabled",) if run and run.rows and not active else ("disabled",))
        if run and active:
            phase = {"starting": "准备闭环", "target": "等待目标回报", "move": "等待到位",
                     "stopping": "等待停机"}.get(run.phase, run.phase)
            if run.phase == "move" and run.within_since is not None:
                phase = "保持中"
            self.progress.configure(maximum=run.recipe.repeats * len(run.recipe.steps),
                                    value=run.cycle * len(run.recipe.steps) + run.index)
            self.hint.set(f"{phase} · 节点 {run.recipe.node:02d} · "
                          f"第 {run.cycle + 1}/{run.recipe.repeats} 轮 · 步骤 {run.index + 1}/{len(run.recipe.steps)}")
        elif run and run is self.saved:
            if self.output:
                if run.result == "completed":
                    self.progress.configure(value=self.progress.cget("maximum"))
                self.hint.set(f"{run.reason}\n已保存 {self.output.name}")
        elif not run:
            self.progress.configure(value=0)
            self.hint.set("核对节点和机械零点，开启需要记录的传感器。" if runnable else "当前可运行位置序列。")

    @staticmethod
    def write_json(path, value):
        path.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding="utf-8")

    def write_result(self, session):
        run = session.experiment if session else None
        if not run or run.active or self.saved is run or self.output is None:
            return
        self.saved = run
        try:
            export_csv(self.output / "samples.csv", run.rows)
            self.write_json(self.output / "run.json", {"recipe": self.document(run.recipe),
                            "source": session.source, "result": run.result, "reason": run.reason,
                            "imu_reference": run.imu_reference, "events": run.events})
        except OSError as error:
            self.output = None
            self.hint.set(f"记录保存失败，可手动导出当前数据\n{error}")

    def figure(self):
        run = self.app.session.experiment
        path = filedialog.asksaveasfilename(defaultextension=".pdf", filetypes=[
            ("PDF 矢量", "*.pdf"), ("SVG 矢量", "*.svg"), ("PNG 600 dpi", "*.png")])
        if path:
            try:
                export_figure(path, run.rows, {run.recipe.node})
            except (OSError, ValueError) as error:
                messagebox.showerror("导出本轮图", str(error))
