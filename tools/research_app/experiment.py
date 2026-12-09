"""Saved position recipes and nonblocking execution from fresh encoder feedback."""
from dataclasses import dataclass

from protocol import finite

EXPERIMENT_MODE_LABELS = {
    "position": "位置序列",
    "torque": "力矩序列",
    "mit": "MIT 阻抗",
}


@dataclass(frozen=True)
class Step:
    angle: float
    dwell: float
    timeout: float


@dataclass(frozen=True)
class Recipe:
    node: int
    speed: float
    tolerance: float
    repeats: int
    steps: tuple[Step, ...]
    preload: str = ""
    require_imu: bool = False
    mode: str = "position"

    @classmethod
    def read(cls, data):
        if not isinstance(data, dict) or data.get("version") != 1:
            raise ValueError("请选择版本 1 的实验预设")
        return experiment_runner(data.get("mode", "position")).read_recipe(data)

    @classmethod
    def read_position(cls, data):
        if not isinstance(data.get("steps"), (list, tuple)) or not 1 <= len(data["steps"]) <= 24:
            raise ValueError("添加 1–24 个位置步骤")

        def number(value, label, low, high):
            result = finite(value)
            if result is None or not low <= result <= high:
                raise ValueError(f"{label}须在 {low:g} 到 {high:g} 之间")
            return result

        steps = []
        for row in data["steps"]:
            if not isinstance(row, dict):
                raise ValueError("实验步骤格式错误")
            steps.append(Step(number(row.get("angle"), "目标角度", -3600, 3600),
                              number(row.get("dwell"), "保持时间", 0, 120),
                              number(row.get("timeout"), "单步超时", 1, 180)))
        node = number(data.get("node"), "节点", 0, 63)
        repeats = number(data.get("repeats"), "重复次数", 1, 50)
        if node != int(node) or repeats != int(repeats):
            raise ValueError("节点与重复次数须为整数")
        if repeats * sum(step.timeout + step.dwell for step in steps) > 3600:
            raise ValueError("所有步骤的超时与保持时间总和须在一小时以内")
        return cls(int(node), number(data.get("speed"), "输出轴速度 (°/s)", .1, 180),
                   number(data.get("tolerance"), "到位容差 (°)", .1, 5), int(repeats),
                   tuple(steps), str(data.get("preload", ""))[:200], data.get("require_imu") is True)


class Experiment:
    read_recipe = Recipe.read_position

    @staticmethod
    def validate(session, recipe):
        i = recipe.node
        if session.experiment_active() or session.used or not session.ready(i):
            raise ValueError("启动实验前停止手动运行，并等待在线和操作使能")
        device, state = session.devices[i], session.status[i]
        if device.kind != "STW" or state["state"] != 1 or not state["zero"] or state["rpm"] is None:
            raise ValueError("实验使用已设软件零点、有速度反馈的 IDLE STW")
        if any(not device.minimum <= step.angle <= device.maximum for step in recipe.steps):
            raise ValueError(f"步骤角度超过节点 {i} 的范围 [{device.minimum:g}, {device.maximum:g}]°")
        session._check_position_speed(device, recipe.speed)
        if recipe.require_imu and (not session.imu_is_fresh() or session.imu_reference["zero"] is None):
            raise ValueError("先打开 IMU 采集，选择安装轴并设摆臂零点")

    def __init__(self, recipe, now, imu_reference):
        self.recipe = recipe
        self.imu_reference = dict(imu_reference)
        self.phase = "starting"
        self.result = None
        self.reason = None
        self.index = 0
        self.cycle = 0
        self.deadline = now + 5
        self.rows = []
        self.events = []
        self.target = None
        self.acked_after = None
        self.arrival_deadline = 0
        self.within_since = None
        self.stop_result = "stopped"
        self.stop_deadline = 0

    @property
    def active(self):
        return self.result is None

    def log(self, session, text):
        self.events.append(dict(t_s=round(session.clock() - session.start, 4), text=text))
        session.info(text)

    def start(self, session):
        self.log(session, f"开始位置实验 · 节点 {self.recipe.node} · 轨迹上限 {self.recipe.speed:g} °/s")
        session.command(self.recipe.node, "position", self.recipe.speed, experiment=True)

    def request_end(self, session, result, reason):
        if not self.active or self.phase == "stopping":
            return
        self.phase = "stopping"
        self.stop_result, self.reason = result, reason
        self.stop_deadline = session.clock() + 3.2
        self.log(session, f"{reason}，等待 IDLE 确认")

    def finish(self, session, result, reason):
        self.phase = "finished"
        self.result, self.reason = result, reason
        self.log(session, reason)

    def poll(self, session):
        if not self.active:
            return
        i = self.recipe.node
        now = session.clock()
        if self.phase == "stopping":
            if i not in session.must_stop and i not in session.used:
                self.finish(session, self.stop_result, f"{self.reason}，IDLE 已确认")
            elif now >= self.stop_deadline:
                self.finish(session, "unconfirmed", f"{self.reason}，IDLE 未确认")
            return

        s = session.status.get(i, {})
        if (not session.armed or not session.fresh(i) or not s.get("fresh") or
                s.get("error") != "0x00000000" or s.get("stopping")):
            session.stop_one(i, "实验终止：电机状态失效", result="failed")
            return
        if self.recipe.require_imu and not session.imu_is_fresh():
            session.stop_one(i, "实验终止：IMU 数据失效", result="failed")
            return
        if self.phase == "starting":
            if session.confirmed.get(i) == "position" and s.get("state") == 8:
                self._send_target(session, now)
            elif now >= self.deadline or (i not in session.pending and i not in session.confirmed):
                session.stop_one(i, "实验终止：位置模式启动未确认", result="failed")
            return

        if session.confirmed.get(i) != "position" or s.get("state") != 8:
            session.stop_one(i, "实验终止：退出位置闭环", result="failed")
            return
        if now >= self.deadline or (self.within_since is None and now >= self.arrival_deadline):
            session.stop_one(i, "实验终止：到位或保持超时", result="failed")
            return
        if self.phase == "target":
            ack = session.target_acks.get(i)
            if ack and ack[1] >= self.acked_after and abs(ack[0] - self.target) <= .0051:
                self.phase = "move"
                self.acked_after = ack[1]
            elif i not in session.pending:
                session.stop_one(i, "实验终止：目标下发未确认", result="failed")
            return

        step = self.recipe.steps[self.index]
        angle, rpm = s.get("angle"), s.get("rpm")
        if s["at"] <= self.acked_after or angle is None or rpm is None:
            return
        self.acked_after = s["at"]
        within = abs(angle - step.angle) <= self.recipe.tolerance and abs(rpm) <= 0.5
        if not within:
            self.within_since = None
            return
        if self.within_since is None:
            self.within_since = now
            self.log(session, f"第 {self.cycle + 1} 轮 · 步骤 {self.index + 1} 到位，开始保持")
        # 至少两条新反馈；偏离目标会重计保持时间。
        if now - self.within_since < max(.18, step.dwell):
            return
        self.index += 1
        if self.index == len(self.recipe.steps):
            self.index = 0
            self.cycle += 1
        if self.cycle == self.recipe.repeats:
            self.finish(session, "completed", "实验完成，保持最后位置")
        else:
            self._send_target(session, now)

    def _send_target(self, session, now):
        step = self.recipe.steps[self.index]
        self.phase = "target"
        self.target = step.angle
        self.acked_after = now
        self.within_since = None
        self.arrival_deadline = now + step.timeout
        self.deadline = now + step.timeout + step.dwell
        session.target_acks.pop(self.recipe.node, None)
        try:
            session.command(self.recipe.node, "target", step.angle, experiment=True)
        except ValueError:
            session.stop_one(self.recipe.node, "实验终止：目标被操作门控拒绝", result="failed")
            return
        self.log(session, f"第 {self.cycle + 1} 轮 · 步骤 {self.index + 1} 目标 {step.angle:g}°")


# 仅注册已实现并具备固件门控的序列。新增模式需提供自己的校验、启动及轮询。
EXPERIMENT_RUNNERS = {"position": Experiment}


def experiment_runner(mode):
    if isinstance(mode, str) and mode in EXPERIMENT_RUNNERS:
        return EXPERIMENT_RUNNERS[mode]
    label = EXPERIMENT_MODE_LABELS.get(mode, mode) if isinstance(mode, str) else mode
    raise ValueError(f"当前无法运行此实验模式：{label}")
