from dataclasses import dataclass
import math
import time

from protocol import default_devices, finite


@dataclass
class Axis:
    angle: float = 0
    target_angle: float = 0
    rpm: float = 0
    target_rpm: float = 0
    zero: bool = False
    mode: str = "idle"
    torque: float = 0
    torque_end: float = 0
    position_rpm: float = 3.75


class Demo:
    """Simulated data only. Same line protocol as the H750."""
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.devices = default_devices()
        self.axes = {i: Axis() for i in self.devices}
        self.inbox = []
        self.stream = None
        self.last = clock()
        self.last_sample = self.last
        self.imu_stream = False
        self.last_imu = self.last
        self.force_stream = False
        self.last_force = self.last
        self.force_seq = 0
        self.cable_stream = False
        self.last_cable = self.last
        self.cable_seq = 0
        self.disp_stream = False
        self.last_disp = self.last
        self.disp_started = self.last
        self.disp_seq = 0
        self.disp_raw = [2100, 2050]
        self.disp_zero = None
        self.disp_scale = [None, None]
        self.arm_angle = 0.
        self.wd = 0

    def write(self, line):
        parts = line.split()
        cmd = parts[0]
        if cmd == "NODES":
            for i, d in self.devices.items():
                detail = f"max_rpm={d.speed_limit:g}" if d.kind == "M2006" else (
                    f"ratio={d.ratio:g} min_deg={d.minimum:g} max_deg={d.maximum:g} max_rev_s={d.speed_limit:g} "
                    f"pos_max_deg_s={min(1, d.speed_limit)*360/d.ratio:.9g}")
                self.inbox.append(f"DEVICE {d.kind} id={i} bus={d.bus} {detail}")
            self.inbox.append(f"DEVICE LIST DONE count={len(self.devices)}")
        elif cmd == "WD":
            if len(parts) == 2:
                self.wd = int(parts[1])
                self.inbox.append(f"HOST WATCHDOG ON: {self.wd} MS")
            else:
                self.inbox.append(f"HOST WATCHDOG: {self.wd} MS" if self.wd else "HOST WATCHDOG: OFF")
        elif cmd == "ESTOP":
            self.inbox.append("EMERGENCY STOP: NOT LATCHED")
        elif cmd == "TSTREAM":
            self.stream = None if parts[1] == "OFF" else int(parts[1])
            self.inbox.append("TSTREAM OFF" if self.stream is None else f"ID={self.stream} TSTREAM ON")
        elif cmd == "IMU":
            self.imu_stream = parts[-1] == "ON"
            self.inbox.append("IMU STREAM ON (5Hz)" if self.imu_stream else "IMU STREAM OFF")
        elif cmd == "FORCE":
            self.force_stream = parts[-1] == "ON"
            self.inbox.append("FORCE STREAM ON" if self.force_stream else "FORCE STREAM OFF")
        elif cmd == "RING":
            self.cable_stream = parts[-1] == "ON"
            self.inbox.append("RING STREAM ON" if self.cable_stream else "RING STREAM OFF")
        elif cmd == "DISP":
            if parts[1] == "STREAM":
                self.disp_stream = parts[2] == "ON"
                self.inbox.append(f"DISP STREAM {parts[2]}")
            elif parts[1] == "ZERO":
                self.disp_zero = self.disp_raw.copy()
                self.inbox.append("DISP ZERO OK")
            elif parts[1] == "CAL" and self.disp_zero is not None:
                side = int(parts[2] == "RIGHT")
                delta = self.disp_raw[side] - self.disp_zero[side]
                mm = finite(parts[3])
                if mm is not None and .5 <= abs(mm) <= 50 and abs(delta) >= 16:
                    self.disp_scale[side] = mm / delta
                    self.inbox.append(f"DISP CAL {parts[2]} OK")
                else:
                    self.inbox.append("DISP CAL REJECTED: ADC CHANGE TOO SMALL")
        elif cmd == "STOP":
            for i in self.axes:
                self._stop(i)
        elif cmd == "M2006":
            if parts[1] == "STOP":
                self._stop(4)
            else:
                self.axes[4].target_rpm = float(parts[2])
                self.axes[4].mode = "speed"
                self.inbox.append("M2006 SPEED ACCEPTED")
        else:
            i = int(parts[1])
            a = self.axes[i]
            prefix = f"ID={i} "
            if cmd == "STATUS":
                if i == 4:
                    self.inbox.append(f"M2006 ID=4 CAN1 ONLINE run={int(a.mode == 'speed')} stop_pending=0 "
                                      f"target={a.target_rpm:g} output_rpm={a.rpm:.3f} cmd_mA={150 if a.mode == 'speed' else 0} reason=DEMO")
                else:
                    self.inbox.append(prefix + f"ONLINE fresh=1 zero={int(a.zero)} ANGLE={a.angle:.3f} deg "
                                      f"state={1 if a.mode == 'idle' else 8} error=0x00000000 vel_rpm={a.rpm:.3f} run={int(a.mode != 'idle')} stop=0")
                    if a.mode == "position":
                        self.inbox.append(prefix + f"TARGET={a.target_angle:g} err={a.angle-a.target_angle:.3f} deg "
                                          + ("AT TARGET" if abs(a.angle - a.target_angle) < .5 else "MOVING"))
            elif cmd == "Z":
                a.zero = True
                a.angle = 0
                self.inbox.append(prefix + "ZERO SET")
            elif cmd in {"P", "PVEL"}:
                a.mode = "position"
                a.target_angle = a.angle
                a.position_rpm = float(parts[2]) / 6 if cmd == "PVEL" else 30 / self.devices[i].ratio
                self.inbox.append(prefix + "POSITION READY")
            elif cmd == "POS":
                a.target_angle = float(parts[2])
                self.inbox.append(prefix + f"TARGET SENT={a.target_angle:g} deg")
            elif cmd == "VEL":
                rpm = float(parts[2]) * 60 / self.devices[i].ratio
                self.inbox.append(prefix + ("MOTOR SPEED UPDATED" if a.mode == "speed" else
                                            "MOTOR FORWARD" if rpm >= 0 else "MOTOR REVERSE"))
                a.mode, a.target_rpm = "speed", rpm
            elif cmd == "X":
                self._stop(i)
            elif cmd == "TQ":
                a.mode, a.torque = "torque", float(parts[2])
                a.torque_end = self.clock() + float(parts[3]) / 1000
                self.inbox.append(prefix + f"TORQUE MODE APPLIED: {a.torque:g} N.m")

    def _stop(self, i):
        a = self.axes[i]
        a.mode, a.torque, a.target_rpm = "idle", 0, 0
        self.inbox.append("M2006 ZERO CURRENT REQUESTED" if i == 4 else f"ID={i} IDLE CONFIRMED")

    def lines(self):
        now = self.clock()
        dt = min(.1, now - self.last)
        self.last = now
        for i, a in self.axes.items():
            if a.mode == "torque" and now >= a.torque_end:
                self.inbox.append(f"ID={i} TORQUE MODE ENDED")
                self._stop(i)
            desired = a.target_rpm
            if a.mode == "position":
                desired = max(-a.position_rpm, min(a.position_rpm, (a.target_angle - a.angle) / 2))
            a.rpm += (desired - a.rpm) * min(1, dt * 8)
            if i != 4:
                a.angle += 6 * a.rpm * dt
        self.arm_angle += (.85 * self.axes[8].angle - self.arm_angle) * min(1, dt * 5)
        if self.imu_stream and now - self.last_imu >= .2:
            self.last_imu = now
            self.inbox.append(f"IMU fresh=1 roll=0.25 pitch={self.arm_angle:.2f} yaw=0.15 age=4ms")
            self.inbox.append("GYRO(rad/s)=0.000,0.100,0.000 age=4ms  ACC(m/s2)=0.00,0.00,9.81 age=4ms")
        if self.force_stream and now - self.last_force >= .05:
            self.last_force = now
            self.force_seq += 1
            load = math.sin(now * 2)
            self.inbox.append(f"FORCE fresh=1 seq={self.force_seq} t_ms={int(now * 1000)} "
                              f"fx={load:.4f} fy={load / 3:.4f} fz={2 * load:.4f} "
                              f"mx={load / 10:.4f} my={load / 20:.4f} mz={load / 5:.4f}")
        if self.cable_stream and now - self.last_cable >= .1:
            self.last_cable = now
            self.cable_seq += 1
            load_g = int(240 * math.sin(now * 2))
            self.inbox.append(f"RING fresh=1 seq={self.cable_seq} t_ms={int(now * 1000) & 0xFFFFFFFF} "
                              f"ch1_raw={1200 + load_g} ch2_raw={1000 - load_g}")
        if self.disp_stream and now - self.last_disp >= .05:
            self.last_disp = now
            self.disp_seq += 1
            shift = round(120 * math.sin(now - self.disp_started))
            self.disp_raw[:] = (2100 + shift, 2050 - shift)
            values = ["NA", "NA"]
            if self.disp_zero is not None:
                for i, scale in enumerate(self.disp_scale):
                    if scale is not None:
                        values[i] = f"{(self.disp_raw[i] - self.disp_zero[i]) * scale:.3f}"
            self.inbox.append(f"DISP fresh=1 seq={self.disp_seq} t_ms={int(now * 1000) & 0xFFFFFFFF} "
                              f"left_raw={self.disp_raw[0]} right_raw={self.disp_raw[1]} "
                              f"left_mm={values[0]} right_mm={values[1]} zero={int(self.disp_zero is not None)} "
                              "errors=0 stream=ON")
        if self.stream is not None and now - self.last_sample >= .1:
            self.last_sample = now
            i = self.stream
            a = self.axes[i]
            torque = a.torque if a.mode == "torque" else (
                .12 * math.sin(now * 1.7) + .04 * (a.target_angle - a.angle) if a.mode == "position" else .02 * a.rpm)
            self.inbox.append(f"stw{i}_drive_torque_nm={torque:.4f} stw{i}_torque_target_nm={torque:.4f}"
                              + (f" stw{i}_angle_deg={a.angle:.3f}" if a.zero else ""))
        lines, self.inbox = self.inbox, []
        return lines

    def close(self):
        pass
