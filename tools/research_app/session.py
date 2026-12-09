"""Serial session and command interlocks, independent of the desktop widgets."""
from collections import deque
import math
import re
import time

from protocol import DISPLACEMENT_CHANNEL, default_devices, decode, finite
from experiment import experiment_runner


M2006_JOG_MIN_S = .2
M2006_JOG_MAX_S = 10


class Session:
    WD_MS = 2000

    def __init__(self, send, *, simulation=False, clock=time.monotonic):
        self.send = send
        self.clock = clock
        self.source = "simulation" if simulation else "serial"
        self.start = clock()
        self.devices = default_devices()
        self.discovery = {}
        self.negotiated = False
        self.discovery_retry = self.start + 2.2
        self.status = {}
        self.confirmed = {}
        self.pending = {}
        self.speed_requested = {}
        self.speed_accepted = {}
        self.live_speed = {}
        self.reversal_wait = {}
        self.speed_due = 0
        self.target_acks = {}
        self.imu = {}
        self.imu_motion = {}
        self.imu_stream = False
        self.force = {}
        self.force_stream = False
        self.cable = {}
        self.cable_stream = False
        self.displacement = {}
        self.displacement_stream = False
        self.displacement_state = ""
        self.displacement_notice = ""
        self.imu_reference = {"axis": "pitch", "zero": None, "sign": 1}
        self.experiment = None
        self.used = set()
        self.rows = deque(maxlen=120000)
        self.log = deque(maxlen=160)
        self.notice = "正在读取固件与电机状态"
        self.arming = 0
        self.armed = False
        self.estop = None
        self.watchdog = None
        self.stream = None
        self.stream_requested = None
        self.must_stop = {}
        self.stop_deadline = 0
        self.paused = False
        self.jog = {}
        self.next_poll = self.start
        self.aux_poll = 0
        self.background = 0
        self.device_index = 0
        self.line("NODES")
        self.line("WD")
        self.line("ESTOP")

    def line(self, command):
        self.send(command)

    def info(self, text):
        self.notice = text
        self.log.append((time.strftime("%H:%M:%S"), text))

    def fresh(self, i):
        s = self.status.get(i)
        return bool(s and s["online"] and self.clock() - s["at"] < 3.5)

    def position_speed_hint(self, device):
        if device.position_limit is not None:
            return f"上限 {device.position_limit:g} °/s"
        if not self.negotiated and self.discovery_retry:
            return "读取固件上限…"
        return f"兼容 {device.default_position_speed:g} °/s"

    def _save(self, i, data):
        row = dict(node=i, source=self.source, t_s=round(self.clock() - self.start, 4),
                   wall=time.time(), **data)
        self.rows.append(row)
        if self.experiment_active() and i in (None, self.experiment.recipe.node):
            self.experiment.rows.append(row)

    def experiment_active(self):
        return self.experiment is not None and self.experiment.active

    def validate_experiment(self, recipe):
        runner = experiment_runner(recipe.mode)
        runner.validate(self, recipe)
        return runner

    def start_experiment(self, recipe):
        runner = self.validate_experiment(recipe)
        self.experiment = runner(recipe, self.clock(), self.imu_reference)
        self.experiment.start(self)

    def imu_is_fresh(self):
        return (self.imu_stream and self.clock() - self.imu.get("at", -math.inf) < 1.3
                and all(self.imu.get(axis) is not None for axis in ("pitch", "roll", "yaw")))

    def toggle_imu(self):
        if self.paused or self.experiment_active():
            raise ValueError("实验或暂停通信时保持采集设置")
        self.line("IMU STREAM OFF" if self.imu_stream else "IMU STREAM ON")

    def toggle_force(self):
        if self.paused or self.experiment_active():
            raise ValueError("实验或暂停通信时保持采集设置")
        self.line("FORCE STREAM OFF" if self.force_stream else "FORCE STREAM ON")

    def force_is_fresh(self):
        return (self.force_stream and self.force.get("force_fresh") == 1
                and self.clock() - self.force["at"] < .5)

    def toggle_cable(self):
        if self.paused or self.experiment_active():
            raise ValueError("实验或暂停通信时保持采集设置")
        self.line("RING STREAM OFF" if self.cable_stream else "RING STREAM ON")

    def cable_is_fresh(self):
        return (self.cable_stream and self.cable.get("cable_fresh") == 1
                and self.clock() - self.cable["at"] < .5)

    def invalidate_cable(self):
        if self.cable.get("cable_fresh") == 1:
            self._save(None, {"cable_fresh": 0})
        self.cable = {}

    def toggle_displacement(self):
        if self.paused or self.experiment_active():
            raise ValueError("实验或暂停通信时保持采集设置")
        self.displacement_state = ""
        self.line("DISP STREAM OFF" if self.displacement_stream else "DISP STREAM ON")

    def displacement_is_fresh(self):
        return bool(self.displacement_stream and self.displacement
                    and self.clock() - self.displacement["at"] < .5)

    def invalidate_displacement(self, state=""):
        if self.displacement:
            self._save(None, {"disp_fresh": 0})
        self.displacement = {}
        self.displacement_state = state

    def set_displacement_reference(self, side=None, mm=None):
        if self.experiment_active() or self.paused or self.used or self.pending or self.must_stop:
            raise ValueError("停止电机及实验后再标定位移")
        if not self.displacement_is_fresh():
            raise ValueError("开启弹簧位移采集，等待新鲜的 ADC 读数")
        if side is None:
            self.line("DISP ZERO")
        else:
            delta = finite(mm)
            channel = DISPLACEMENT_CHANNEL.get(side)
            if channel is None or delta is None or not .5 <= abs(delta) <= 50:
                raise ValueError("请输入已知的位移量，绝对值 0.5–50 mm")
            if not self.displacement["disp_zero"]:
                raise ValueError("先在机械参考状态设置左右零点")
            self.line(f"DISP CAL {channel} {delta:.7g}")

    def imu_axis(self, axis, sign):
        if not self.experiment_active() and (axis, sign) != (self.imu_reference["axis"], self.imu_reference["sign"]):
            self.imu_reference = {"axis": axis, "zero": None, "sign": sign}

    def imu_zero(self):
        if not self.imu_is_fresh() or self.experiment_active():
            raise ValueError("需要新鲜的 IMU 姿态，并在实验开始前设零")
        self.imu_reference["zero"] = self.imu[self.imu_reference["axis"]]
        self.info("摆臂 IMU 零点已记录")

    def receive(self, line):
        kind, i, data = decode(line)
        if kind == "device":
            self.discovery[i] = data
        elif kind == "device_end":
            if self.discovery and len(self.discovery) == data:
                self.devices = dict(sorted(self.discovery.items()))
                self.negotiated = True
                self.discovery_retry = 0
            self.discovery.clear()
        elif kind == "status":
            self.status[i] = {**data, "at": self.clock()}
            values = {name: data.get(name) for name in ("angle", "rpm", "speed_target", "current")}
            if data["state"] == 8 and self.confirmed.get(i) == "speed":
                values["speed_target"] = self.speed_accepted.get(i)
            if data["online"] and any(value is not None for value in values.values()):
                self._save(i, values)
            if data["state"] == 1 and self.pending.get(i, ("",))[0] not in {"position", "speed", "torque"}:
                self.confirmed.pop(i, None)
            if (self.must_stop.get(i) == "zero_pending" and data["online"] and
                    not data["running"] and not data["stopping"] and data.get("current") == 0):
                self._stop_confirmed(i, "已反馈零电流，核对实测转速")
        elif kind == "sample":
            self._save(i, data)
            self.stream = i
        elif kind == "imu":
            ref = self.imu_reference
            relative = data[ref["axis"]]
            if ref["zero"] is not None and relative is not None:
                relative = ref["sign"] * ((relative - ref["zero"] + 180) % 360 - 180)
            else:
                relative = None
            data.update(joint_angle=relative, imu_axis=ref["axis"], imu_zero_deg=ref["zero"], imu_sign=ref["sign"])
            self.imu = {**data, "at": self.clock()}
            self.imu_stream = True
            self._save(None, data)
        elif kind == "imu_motion":
            self.imu_motion = {**data, "at": self.clock()}
            self._save(None, data)
        elif kind == "force":
            previous = self.force
            if data["force_fresh"] == 1 and previous.get("force_seq") == data["force_seq"]:
                return
            self.force_stream = True
            self.force = {**data, "at": self.clock()}
            if data["force_fresh"] == 1 or previous.get("force_fresh") == 1:
                self._save(None, data)
        elif kind == "force_stream":
            if not data and self.force.get("force_fresh") == 1:
                self._save(None, {"force_fresh": 0})
            self.force_stream = data
            self.force = {}
        elif kind == "cable" and self.cable_stream:
            if data["cable_fresh"] == 0:
                self.invalidate_cable()
            elif (self.cable.get("cable_seq"), self.cable.get("cable_tick")) != (
                    data["cable_seq"], data["cable_tick"]):
                self.cable = {**data, "at": self.clock()}
                self._save(None, data)
        elif kind == "cable_stream":
            if not data:
                self.invalidate_cable()
            self.cable_stream = data
        elif kind == "disp_stream":
            if not data:
                self.invalidate_displacement()
            self.displacement_stream = data
        elif kind == "disp" and self.displacement_stream:
            if data["disp_fresh"] == 0:
                self.invalidate_displacement(data["disp_state"])
            elif data.pop("disp_stream") and (self.displacement.get("disp_seq"),
                    self.displacement.get("disp_tick")) != (data["disp_seq"], data["disp_tick"]):
                self.displacement = {**data, "at": self.clock()}
                self.displacement_state = ""
                self._save(None, data)
        elif kind == "target" and data["angle_target"] is not None and self.confirmed.get(i) == "position":
            self._save(i, {"angle_target": data["angle_target"]})
        elif kind == "watchdog":
            self.watchdog = data[0]
            if self.arming and data == (self.WD_MS, True) and self.estop is False:
                self.armed = True
                self.arming = 0
                self.info("已启用操作权限，固件确认主机失联保护 2 s")
        elif kind == "estop":
            self.estop = data
            if data:
                self.armed = False
                self.arming = 0
                self.pending.clear()
                self.confirmed.clear()
                self.jog.clear()
                self.live_speed.clear()
                self.reversal_wait.clear()
                if self.used and not self.must_stop:
                    self.stop_all()
                self.info("固件软件急停已锁存")
        elif kind == "event":
            self._event(i, data)

    def _event(self, i, line):
        payload = line.partition(" ")[2] if i is not None else line
        planned = self.pending.get(i, ("",))[0]
        modes = {"POSITION READY": "position", "MOTOR FORWARD": "speed", "MOTOR REVERSE": "speed"}
        if payload in modes and planned == modes[payload] and self.armed and i not in self.must_stop:
            self.confirmed[i] = modes[payload]
            if planned == "speed":
                self.speed_accepted[i] = 0
            self.pending.pop(i, None)
        elif payload.startswith("TORQUE MODE APPLIED") and planned == "torque":
            self.confirmed[i] = "torque"
            self.pending.pop(i, None)
        elif payload.startswith("TORQUE MODE ENDED"):
            self.confirmed.pop(i, None)
            self.pending.pop(i, None)
        elif payload in {"ZERO SET", "MOTOR SPEED UPDATED"} or payload.startswith("TARGET SENT="):
            if payload == "MOTOR SPEED UPDATED" and planned == "speed_update":
                self.speed_accepted[i] = self.speed_requested.pop(i, None)
            if payload.startswith("TARGET SENT=") and planned == "target":
                value = finite(payload.split("=", 1)[1].partition(" ")[0])
                if value is not None:
                    self.target_acks[i] = (value, self.clock())
                    self._save(i, {"angle_target": value})
            self.pending.pop(i, None)
        elif payload == "IDLE CONFIRMED":
            self.confirmed.pop(i, None)
            self.pending.pop(i, None)
            if i in self.must_stop:
                self._stop_confirmed(i, "已反馈 IDLE")
            else:
                self.used.discard(i)
        elif line.startswith("M2006 ZERO CURRENT REQUESTED"):
            for node, condition in list(self.must_stop.items()):
                if condition == "zero_request":
                    self.must_stop[node] = "zero_pending"
        elif line.startswith("M2006 SPEED ACCEPTED"):
            for node in self.devices.values():
                if node.kind == "M2006" and self.pending.get(node.id, ("",))[0] == "m_speed":
                    self.speed_accepted[node.id] = self.speed_requested.pop(node.id, None)
                    self.pending.pop(node.id, None)
        elif line.startswith("M2006 REJECTED:"):
            for node in self.devices.values():
                if node.kind == "M2006":
                    self.stop_one(node.id)
        elif line.startswith("IMU STREAM ON"):
            self.imu_stream = True
        elif line.startswith("IMU STREAM OFF"):
            self.imu_stream = False
            self.imu.clear()
            self.imu_motion.clear()
        elif payload.startswith("TSTREAM ON"):
            self.stream = i
            self.stream_requested = None
        elif line == "TSTREAM OFF":
            self.stream = None
            self.stream_requested = None
        elif payload.startswith(("RUN RELEASED", "NODE OFFLINE", "HOST LINK LOST", "STOP UNCONFIRMED")) or line.startswith("M2006 FAULT:"):
            self.confirmed.pop(i, None)
            if self.armed and self.used and not self.must_stop:
                self.stop_all()
        elif line.startswith(("DISP ZERO ", "DISP CAL ")):
            labels = {"DISP ZERO OK": "已记录左右零点",
                      f"DISP CAL {DISPLACEMENT_CHANNEL['LEFT']} OK": "左侧标定成功",
                      f"DISP CAL {DISPLACEMENT_CHANNEL['RIGHT']} OK": "右侧标定成功",
                      "DISP CAL REJECTED: ADC CHANGE TOO SMALL": "位移产生的 ADC 变化太小",
                      "DISP CAL REJECTED: ZERO AND FRESH ADC SAMPLE REQUIRED": "需要先设零并获得新鲜采样",
                      "DISP ZERO REJECTED: FRESH ADC SAMPLE REQUIRED": "没有可用于设零的新鲜采样"}
            if line.endswith(" OK"):
                self.invalidate_displacement()
            self.displacement_notice = labels.get(line, line)
            self.info(self.displacement_notice)
        elif line.startswith("BUILD "):
            self.invalidate_cable()
            self.cable_stream = False
            self.invalidate_displacement()
            self.displacement_stream = False
            self.displacement_notice = "固件已重启，位移零点和标定已清除"
            if self.experiment_active():
                self.experiment.finish(self, "unconfirmed", "设备复位，无法确认实验停机")
            self.armed = False
            self.negotiated = False
            self.discovery_retry = self.clock() + .4
            self.arming = 0
            self.estop = None
            self.watchdog = None
            self.status.clear()
            self.confirmed.clear()
            self.pending.clear()
            self.used.clear()
            self.must_stop.clear()
            self.jog.clear()
            self.live_speed.clear()
            self.reversal_wait.clear()
            self.imu.clear()
            self.imu_motion.clear()
            self.imu_stream = False
            self.imu_reference["zero"] = None
            self.stream = None
            self.stream_requested = None
        elif i in self.pending and re.search(r"REJECT|FAIL|ABORT|TIMEOUT|^NEED|^SEND X|^NO |OVER CONFIG|OCCUPIED", payload):
            self.live_speed.pop(i, None)
            self.pending.pop(i, None)
        if (i is not None or line.startswith(("M2006 ", "TSTREAM ", "BUILD ", "RX OVERFLOW", "TX OVERFLOW", "UNKNOWN COMMAND"))) and not line.startswith("M2006 bad_frames"):
            self.info(line)

    def _stop_confirmed(self, i, text):
        self.must_stop.pop(i, None)
        self.used.discard(i)
        self.info(f"{i:02d}  {text}" + ("（仍有停止请求待确认）" if self.must_stop else ""))

    def enable(self):
        if self.paused or self.estop is not False or self.must_stop or self.arming:
            raise ValueError("等待固件状态或完成停止确认")
        self.arming = self.clock() + 1.5
        self.line(f"WD {self.WD_MS}")
        self.info("等待控制授权回报")

    def ready(self, i):
        s = self.status.get(i, {})
        return (i in self.devices and self.armed and not self.paused and self.estop is False and self.fresh(i)
                and not self.must_stop and i not in self.pending and not s["stopping"]
                and (self.devices[i].kind != "STW" or s["fresh"] and s["error"] == "0x00000000"))

    @staticmethod
    def _check_position_speed(device, value):
        limit = device.max_position_speed
        if not math.isfinite(value) or not 0 < value <= limit:
            if math.isfinite(value) and value > limit and device.position_limit is None:
                raise ValueError(f"未收到固件位置速度上限，当前兼容值为 {limit:.6g} °/s。请更新 Debug 固件并重连")
            raise ValueError(f"位置速度须大于 0 且不超过 {limit:.6g} °/s")

    def command(self, i, operation, value=0, duration=0, current=0, *, experiment=False):
        if self.experiment_active() and not experiment:
            raise ValueError("实验正在控制电机，可先停止实验")
        if not self.ready(i):
            raise ValueError("需要操作权限和新鲜、无故障的电机反馈")
        d, s = self.devices[i], self.status[i]
        mode = self.confirmed.get(i)
        if operation in ("zero", "position", "enable_speed"):
            if d.kind != "STW" or s["state"] != 1:
                raise ValueError("先停止 STW 并等待 IDLE")
            if operation != "zero" and not s["zero"]:
                raise ValueError("请先设软件零点")
            if operation == "enable_speed" and not self.negotiated:
                raise ValueError("零速使能需要新版固件")
            line = {"zero": f"Z {i}", "position": f"P {i}", "enable_speed": f"VEL {i} 0"}[operation]
            if operation == "position" and value:
                self._check_position_speed(d, value)
                line = f"PVEL {i} {value:.9g}"
            planned = "speed" if operation == "enable_speed" else operation
        elif operation == "target":
            if d.kind != "STW" or mode != "position" or not s["zero"] or s["state"] != 8:
                raise ValueError("先进入已确认的位置保持")
            if not math.isfinite(value) or not d.minimum <= value <= d.maximum:
                raise ValueError(f"固件角度范围 {d.minimum:g} 到 {d.maximum:g} °")
            line, planned = f"POS {i} {value:g}", "target"
        elif operation == "speed":
            if not math.isfinite(value) or abs(value) > d.speed_limit:
                raise ValueError(f"速度幅值应在 0 到 {d.speed_limit:g} 之间")
            if d.kind == "STW":
                if not self.negotiated:
                    raise ValueError("自定义 STW 转速需要新版固件")
                if mode != "speed" or s["state"] != 8 or not s["zero"]:
                    raise ValueError("请先零速使能并等待速度闭环确认")
                line, planned = f"VEL {i} {value:g}", "speed_update"
                self.speed_requested[i] = value * 60 / d.ratio
            else:
                if value == 0:
                    self.stop_one(i)
                    return
                if i not in self.jog and (
                        not math.isfinite(duration) or not M2006_JOG_MIN_S <= duration <= M2006_JOG_MAX_S):
                    raise ValueError(f"预紧驱动运行时间为 {M2006_JOG_MIN_S:g}–{M2006_JOG_MAX_S:g} s")
                line, planned = f"M2006 SPEED {value:g}", "m_speed"
                self.jog.setdefault(i, self.clock() + duration)
                self.speed_requested[i] = value
        elif operation == "torque":
            if d.kind != "STW" or mode != "position" or s["state"] != 8 or not s["zero"]:
                raise ValueError("力矩实验从已确认的位置保持进入")
            if not all(map(math.isfinite, (value, duration, current))) or not (
                    .01 <= abs(value) <= 2 and 50 <= duration <= 10000 and .5 <= current <= 5):
                raise ValueError("力矩幅值 0.01–2 N·m、保持 50–10000 ms、电流上限 0.5–5 A")
            line, planned = f"TQ {i} {value:g} {int(duration)} {current:g}", "torque"
        else:
            raise ValueError("未知操作")
        self.pending[i] = (planned, self.clock() + 3.5)
        if operation != "zero":
            self.used.add(i)
        self.line(line)
        self.info(f"{i:02d}  已请求，等待固件回报")

    def torque_stream(self, i):
        if self.paused:
            raise ValueError("暂停通信期间无法开始采集")
        if self.stream == i or i is None:
            self.line("TSTREAM OFF")
        elif self.devices[i].kind == "STW" and self.fresh(i):
            self.stream_requested = i
            self.line(f"TSTREAM {i}")
        else:
            raise ValueError("选择在线 STW")

    def queue_speed(self, i, rpm):
        if self.experiment_active() or i not in self.devices or not self.armed:
            return
        d = self.devices[i]
        limit = d.speed_limit if d.kind == "M2006" else d.speed_limit * 60 / d.ratio
        if not math.isfinite(rpm) or abs(rpm) > limit + .00001:
            raise ValueError(f"输出轴转速上限 {limit:g} RPM")
        if (d.kind == "M2006" and i not in self.jog or
                d.kind == "STW" and self.confirmed.get(i) != "speed"):
            return
        self.live_speed[i] = max(-limit, min(limit, rpm))

    def _poll_speed(self, now):
        if self.experiment_active() or now < self.speed_due:
            return
        for i, rpm in list(self.live_speed.items()):
            if not self.ready(i):
                continue
            d, s = self.devices[i], self.status[i]
            current = self.speed_accepted.get(i) or 0
            measured = s.get("rpm")
            if measured is None:
                continue
            waiting_at = self.reversal_wait.get(i)
            if waiting_at is not None:
                if rpm != 0 and (s["at"] <= waiting_at or abs(measured) > .5):
                    if now - waiting_at >= 3:
                        self.reversal_wait.pop(i)
                        self.live_speed.pop(i)
                        self.info(f"{i:02d}  零速反馈未确认，取消换向")
                    continue
                self.reversal_wait.pop(i)
            if d.kind == "STW" and rpm * current < 0:
                self.reversal_wait[i] = now
                target = 0
            elif d.kind == "STW" and rpm * measured < 0 and abs(measured) > .5:
                continue
            else:
                self.live_speed.pop(i)
                target = rpm
            if abs(target - current) > .001 or (d.kind == "M2006" and target == 0):
                try:
                    value = target if d.kind == "M2006" else target * d.ratio / 60
                    self.command(i, "speed", value)
                except ValueError as error:
                    self.live_speed.pop(i, None)
                    self.info(str(error))
                self.speed_due = now + .12
                break

    def stop_one(self, i, reason="实验已请求停止", *, result="stopped"):
        if self.experiment_active() and self.experiment.recipe.node == i:
            self.experiment.request_end(self, result, reason)
        self.jog.pop(i, None)
        self.live_speed.pop(i, None)
        self.reversal_wait.pop(i, None)
        self.speed_accepted.pop(i, None)
        self.pending.pop(i, None)
        device = self.devices[i]
        m = device.kind == "M2006"
        self.must_stop[i] = "zero_request" if m else "idle"
        self.stop_deadline = self.clock() + 3
        self.paused = False
        self.line("M2006 STOP" if m else f"X {i}")
        self.info(f"{i:02d}  已发停止请求")

    def stop_all(self):
        if self.experiment_active():
            self.experiment.request_end(self, "stopped", "实验已请求全部停止")
        self.armed = False
        self.arming = 0
        self.jog.clear()
        self.live_speed.clear()
        self.reversal_wait.clear()
        self.speed_accepted.clear()
        self.pending.clear()
        self.confirmed.clear()
        watched = self.used | {i for i in self.devices if self.fresh(i)}
        self.must_stop = {i: "zero_request" if self.devices[i].kind == "M2006" else "idle"
                          for i in watched if i in self.devices}
        self.stop_deadline = self.clock() + 3
        self.paused = False
        self.line("STOP ALL")
        self.info("已请求全部停止" + ("，等待设备回报" if watched else "，设备状态未知"))

    def poll(self, selected):
        now = self.clock()
        if self.cable and not self.cable_is_fresh():
            self.invalidate_cable()
        if self.displacement and not self.displacement_is_fresh():
            self.invalidate_displacement("STALE")
        if self.arming and now >= self.arming:
            self.arming = 0
            self.info("未收到固件失联保护回报，操作权限保持关闭")
        for i, (_, deadline) in list(self.pending.items()):
            if now >= deadline:
                self.stop_one(i, "实验终止：指令回报超时", result="failed")
                self.info(f"{i:02d}  操作未确认，已请求停止")
        for i, deadline in list(self.jog.items()):
            if now >= deadline:
                self.stop_one(i)
        if self.must_stop and now >= self.stop_deadline:
            self.must_stop.clear()
            self.armed = False
            self.paused = True
            self.info("停止未确认，暂停轮询。请检查台架和固件回报")
        if self.armed and self.used and not self.must_stop and any(not self.fresh(i) for i in self.used):
            if self.experiment_active():
                self.experiment.request_end(self, "failed", "实验终止：反馈失效")
            self.stop_all()
        if self.experiment_active():
            self.experiment.poll(self)
        self._poll_speed(now)
        if self.paused or now < self.next_poll:
            return
        self.next_poll = now + .15
        devices = list(self.devices)
        # 启用操作后仍可补查上限，等当前轴停止且没有待确认指令时再查询。
        if self.discovery_retry and now >= self.discovery_retry and not (self.used or self.pending or self.must_stop):
            self.discovery_retry = 0
            self.discovery.clear()
            self.line("NODES")
        elif now >= self.aux_poll:
            self.aux_poll = now + 1.2
            self.line("ESTOP")
        elif devices:
            self.background += 1
            focus = self.experiment.recipe.node if self.experiment_active() else selected
            poll_focus = self.background % 4 != 0 if self.experiment_active() else self.background % 3 == 1
            if poll_focus and focus in self.devices:
                i = focus
            else:
                i = devices[self.device_index % len(devices)]
                self.device_index += 1
            self.line(f"STATUS {i}")
