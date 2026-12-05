function fields(line) {
  return Object.fromEntries([...line.matchAll(/\b([\w]+)=([^\s]+)/g)].map(([, name, value]) => [name, value]));
}

function number(value) {
  return value !== undefined && value !== "" && Number.isFinite(Number(value)) ? Number(value) : null;
}

export function decode(line) {
  const v = fields(line);
  if (/^ID=8 (?:ONLINE|OFFLINE) (?:fresh=|NO POSITION )/.test(line)) {
    const online = line.startsWith("ID=8 ONLINE ");
    const fresh = online && v.fresh === "1";
    const zero = v.zero === "1";
    return { type: "stw", online, fresh, zero, angle: fresh && zero ? number(v.ANGLE) : null,
      axis: number(v.state), error: v.error ?? "" };
  }
  if (line.startsWith("ID=8 TARGET=")) {
    return { type: "target", value: number(v.TARGET), arrived: line.endsWith("AT TARGET") };
  }
  if (line.startsWith("M2006 ID=4 CAN1 ")) {
    const online = line.startsWith("M2006 ID=4 CAN1 ONLINE ");
    return { type: "m2006", online, running: v.run === "1", stopping: v.stop_pending === "1",
      rpm: online ? number(v.output_rpm) : null, target: number(v.target),
      current: number(v.cmd_mA), reason: line.split(" reason=")[1] ?? "" };
  }
  if (line.startsWith("stw8_drive_torque_nm=")) {
    return { type: "torque", torque: number(v.stw8_drive_torque_nm),
      target: number(v.stw8_torque_target_nm), angle: number(v.stw8_angle_deg),
      tick: number(line.match(/\[t_ms:(\d+)\]/)?.[1]) };
  }
  const wd = line.match(/^HOST WATCHDOG(?: ON)?: (\d+) MS$/);
  if (wd) return { type: "watchdog", period: Number(wd[1]), acknowledgement: line.startsWith("HOST WATCHDOG ON:") };
  if (/^HOST WATCHDOG(?::)? OFF/.test(line)) return { type: "watchdog", period: 0 };
  if (line === "EMERGENCY STOP: NOT LATCHED") return { type: "estop", latched: false };
  if (/^EMERGENCY STOP(?: LATCHED|: LATCHED)/.test(line)) return { type: "estop", latched: true };
  if (line.startsWith("BUILD ")) return { type: "boot" };
  return { type: "event" };
}

// Serial reads can split a line anywhere, including between CR and LF.
export function lineReader(onLine) {
  const decoder = new TextDecoder();
  let partial = "", dropping = false;
  return (chunk) => {
    for (const ch of decoder.decode(chunk, { stream: true })) {
      if (ch === "\n" || ch === "\r") {
        if (!dropping && partial.trim()) onLine(partial.trim());
        partial = "";
        dropping = false;
      } else if (!dropping) {
        if (partial.length < 1024) partial += ch;
        else { partial = ""; dropping = true; }
      }
    }
  };
}
