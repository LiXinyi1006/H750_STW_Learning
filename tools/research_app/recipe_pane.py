"""Position sequence editor. The session owns all motion and timing decisions."""
from dataclasses import asdict
from datetime import datetime
import json
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from experiment import Recipe
from figures import export_csv, export_figure


class RecipePane:
    def __init__(self, parent, app):
        self.app = app
        self.output = None
        self.saved = None
        self.frame = ttk.Frame(parent, padding=6)
        form = ttk.Frame(self.frame)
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
            elif key == "speed":
                self.speed_label = label
                controls = ttk.Frame(form)
                controls.grid(row=r, column=2*c+1, padx=3)
                ttk.Entry(controls, textvariable=variable, width=6).pack(side="left")
                self.speed_max_btn = ttk.Button(controls, text="用上限", width=6, command=self.use_speed_limit)
                self.speed_max_btn.pack(side="left", padx=(4, 0))
            else:
                ttk.Entry(form, textvariable=variable, width=6).grid(row=r, column=2*c+1, padx=3)
        self.data["preload"] = tk.StringVar()
        ttk.Label(form, text="预紧备注").grid(row=2, column=0, padx=3, sticky="w")
        ttk.Entry(form, textvariable=self.data["preload"], width=20).grid(row=2, column=1, columnspan=3, sticky="ew")
        self.require = tk.BooleanVar()
        ttk.Checkbutton(self.frame, text="需有效 IMU 摆臂角度", variable=self.require).pack(anchor="w", pady=3)
        self.steps = ttk.Treeview(self.frame, columns=("angle", "dwell", "timeout"), show="headings", height=4)
        for key, title in zip(self.steps["columns"], ("目标 °", "保持 s", "到位超时 s")):
            self.steps.heading(key, text=title)
            self.steps.column(key, width=110, anchor="center")
        self.steps.pack(fill="x")
        self.steps.bind("<<TreeviewSelect>>", self.select_step)
        fields = ttk.Frame(self.frame)
        fields.pack(fill="x", pady=2)
        self.step_values = [tk.StringVar(value=x) for x in ("5", "1", "10")]
        for col, var in enumerate(self.step_values):
            fields.columnconfigure(col, weight=1, uniform="values")
            ttk.Entry(fields, textvariable=var, width=8, justify="center").grid(row=0, column=col, sticky="ew", padx=2)
        row = ttk.Frame(self.frame)
        row.pack(fill="x")
        for label, fn in (("添加", self.add_step), ("更新", self.update_step), ("上移", self.move), ("删除", self.delete)):
            ttk.Button(row, text=label, command=fn).pack(side="left", padx=1)
        bottom = ttk.Frame(self.frame)
        bottom.pack(fill="x", pady=(4, 0))
        for label, fn in (("打开预设", self.load), ("保存预设", self.save)):
            ttk.Button(bottom, text=label, command=fn).pack(side="left", padx=1)
        self.start_btn = ttk.Button(bottom, text="开始实验", command=self.start)
        self.start_btn.pack(side="right")
        last = ttk.Frame(self.frame)
        last.pack(fill="x", pady=3)
        self.stop_btn = ttk.Button(last, text="停止实验", style="Stop.TButton", command=self.stop)
        self.stop_btn.pack(side="right")
        self.export_btn = ttk.Button(last, text="导出本轮图", command=self.figure)
        self.export_btn.pack(side="left")
        self.hint = tk.StringVar(value="选定机械零点后，核对每一步的目标。")
        ttk.Label(self.frame, textvariable=self.hint, wraplength=335).pack(anchor="w")
        for angle in (5, -5, 0):
            self.steps.insert("", "end", values=(angle, 1, 10))

    def select_step(self, _):
        if selection := self.steps.selection():
            for var, value in zip(self.step_values, self.steps.item(selection[0], "values")):
                var.set(value)

    def add_step(self):
        if len(self.steps.get_children()) < 24:
            item = self.steps.insert("", "end", values=[v.get() for v in self.step_values])
            self.steps.see(item)

    def update_step(self):
        if selection := self.steps.selection():
            self.steps.item(selection[0], values=[v.get() for v in self.step_values])

    def delete(self):
        if selection := self.steps.selection():
            self.steps.delete(*selection)

    def move(self):
        if selection := self.steps.selection():
            item = selection[0]
            self.steps.move(item, "", max(0, self.steps.index(item)-1))

    def recipe(self):
        data = {key: var.get() for key, var in self.data.items()}
        steps = [dict(zip(self.steps["columns"], self.steps.item(item, "values"))) for item in self.steps.get_children()]
        return Recipe.read({**data, "steps": steps, "version": 1, "require_imu": self.require.get()})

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
        self.require.set(recipe.require_imu)
        self.steps.delete(*self.steps.get_children())
        for step in recipe.steps:
            self.steps.insert("", "end", values=(step.angle, step.dwell, step.timeout))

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
        node = self.data["node"].get()
        device = devices.get(int(node)) if node.isdigit() else None
        speed_hint = session.position_speed_hint(device) if linked and device and device.kind == "STW" else "°/s"
        self.speed_label.configure(text=f"速度 · {speed_hint}")
        self.speed_max_btn.state(("!disabled",) if linked and not active and device and
                                 device.position_limit is not None else ("disabled",))
        self.start_btn.state(("!disabled",) if linked and session.armed and not active else ("disabled",))
        self.stop_btn.state(("!disabled",) if linked and active else ("disabled",))
        self.export_btn.state(("!disabled",) if run and run.rows and not active else ("disabled",))
        if run and active:
            self.hint.set(f"运行中 · {run.recipe.node:02d} · 第 {min(run.cycle+1, run.recipe.repeats)} 轮 · 步骤 {run.index+1}")
        elif run and run is self.saved and self.output:
            self.hint.set(f"{run.reason}\n已保存 {self.output.name}")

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
