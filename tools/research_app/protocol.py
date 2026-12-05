"""H750 serial messages. Values remain in their documented units."""
from dataclasses import dataclass
import math
import re

FORCE_AXES = ("fx", "fy", "fz", "mx", "my", "mz")


@dataclass(frozen=True)
class Device:
    id: int
    kind: str
    bus: int
    speed_limit: float
    minimum: float = -45
    maximum: float = 45
    ratio: float = 8
    position_limit: float | None = None

    @property
    def default_position_speed(self):
        return min(.5, self.speed_limit) * 360 / self.ratio

    @property
    def max_position_speed(self):
        return self.position_limit if self.position_limit is not None else self.default_position_speed


def default_devices():
    return {
        i: Device(i, "M2006", 1, 100) if i == 4 else
        Device(i, "STW", 1 if i < 4 else 2, 3, -360 if i == 8 else -45, 360 if i == 8 else 45)
        for i in range(1, 9)
    }


def finite(value):
    try:
        result = float(value)
        return result if math.isfinite(result) else None
    except (TypeError, ValueError):
        return None


def fields(line):
    return dict(re.findall(r"\b(\w+)=([^\s]+)", line))


def decode(line):
    f = fields(line)
    if line.startswith("FORCE fresh="):
        axes = {key: finite(f.get(key)) for key in FORCE_AXES}
        seq, tick = f.get("seq", ""), f.get("t_ms", "")
        if f.get("fresh") == "1" and seq.isdecimal() and tick.isdecimal() and all(
            value is not None for value in axes.values()
        ):
            return ("force", None, {**axes, "force_seq": int(seq), "force_tick": int(tick), "force_fresh": 1})
        return ("force", None, {"force_fresh": 0})
    if line in ("FORCE STREAM ON", "FORCE STREAM OFF"):
        return ("force_stream", None, line.endswith("ON"))
    if line.startswith("IMU fresh="):
        angles = {axis: finite(f.get(axis)) if f.get("fresh") == "1" else None
                  for axis in ("pitch", "roll", "yaw")}
        return ("imu", None, {**angles, "imu_age_ms": finite(f.get("age", "").removesuffix("ms"))})
    if line.startswith("GYRO(rad/s)="):
        data = {}
        for label, prefix in (("GYRO(rad/s)", "gyro"), ("ACC(m/s2)", "accel")):
            match = re.search(re.escape(label) + r"=([^ ]+)", line)
            values = match[1].split(",") if match else []
            data.update({f"{prefix}_{axis}": finite(value) for axis, value in zip("xyz", values)})
        return ("imu_motion", None, data)
    if (m := re.match(r"^DEVICE (STW|M2006) id=(\d+) bus=([12]) ", line)):
        kind, i, bus = m.groups()
        if not 0 <= int(i) <= 63:
            return ("event", None, line)
        if kind == "M2006" and (limit := finite(f.get("max_rpm"))) and limit > 0:
            return ("device", int(i), Device(int(i), kind, int(bus), limit))
        limits = [finite(f.get(key)) for key in ("max_rev_s", "min_deg", "max_deg", "ratio")]
        if kind == "STW" and all(v is not None for v in limits) and limits[0] > 0 and limits[3] > 0:
            position_limit = finite(f.get("pos_max_deg_s"))
            return ("device", int(i), Device(int(i), kind, int(bus), *limits,
                                           position_limit if position_limit and position_limit > 0 else None))
    if (m := re.match(r"^DEVICE LIST DONE count=(\d+)$", line)):
        return ("device_end", None, int(m[1]))
    if (m := re.match(r"^ID=(\d+) (ONLINE|OFFLINE) (?:fresh=|NO POSITION )", line)):
        online = m[2] == "ONLINE"
        fresh = online and f.get("fresh") == "1"
        zero = f.get("zero") == "1"
        return ("status", int(m[1]), dict(online=online, fresh=fresh, zero=zero,
                state=finite(f.get("state")), error=f.get("error"),
                angle=finite(f.get("ANGLE")) if fresh and zero else None,
                rpm=finite(f.get("vel_rpm")) if fresh else None,
                running=f.get("run") == "1", stopping=f.get("stop") == "1"))
    if (m := re.match(r"^M2006 ID=(\d+) CAN[12] (ONLINE|OFFLINE) ", line)):
        online = m[2] == "ONLINE"
        return ("status", int(m[1]), dict(online=online, fresh=online, zero=False, state=None, error=None,
                rpm=finite(f.get("output_rpm")) if online else None, speed_target=finite(f.get("target")),
                current=finite(f.get("cmd_mA")), running=f.get("run") == "1",
                stopping=f.get("stop_pending") == "1", reason=line.partition("reason=")[2]))
    if (m := re.match(r"^stw(\d+)_drive_torque_nm=", line)):
        i = int(m[1])
        return ("sample", i, dict(torque=finite(f.get(f"stw{i}_drive_torque_nm")),
                torque_target=finite(f.get(f"stw{i}_torque_target_nm")),
                angle=finite(f.get(f"stw{i}_angle_deg")),
                tick=finite(m_tick[1]) if (m_tick := re.search(r"\[t_ms:(\d+)\]", line)) else None))
    if (m := re.match(r"^ID=(\d+) TARGET=", line)):
        return ("target", int(m[1]), dict(angle_target=finite(f.get("TARGET")), arrived=line.endswith("AT TARGET")))
    if (m := re.match(r"^HOST WATCHDOG( ON)?: (\d+) MS$", line)):
        return ("watchdog", None, (int(m[2]), bool(m[1])))
    if line.startswith(("HOST WATCHDOG: OFF", "HOST WATCHDOG OFF")):
        return ("watchdog", None, (0, False))
    if line == "EMERGENCY STOP: NOT LATCHED":
        return ("estop", None, False)
    if line.startswith(("EMERGENCY STOP LATCHED", "EMERGENCY STOP: LATCHED")):
        return ("estop", None, True)
    m = re.match(r"^ID=(\d+) ", line)
    return ("event", int(m[1]) if m else None, line)


class LineReader:
    """Bounded buffer, ignores blank CRLF halves and discards an overlong line."""
    def __init__(self):
        self.partial = bytearray()
        self.dropping = False

    def feed(self, data):
        for byte in data:
            if byte in (10, 13):
                if not self.dropping and self.partial:
                    yield self.partial.decode("ascii", errors="replace").strip()
                self.partial.clear()
                self.dropping = False
            elif not self.dropping:
                if len(self.partial) == 1024:
                    self.dropping = True
                    self.partial.clear()
                else:
                    self.partial.append(byte)
