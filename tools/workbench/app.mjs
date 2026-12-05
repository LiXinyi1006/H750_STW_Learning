import { decode, lineReader } from "./protocol.mjs";
import { demoLink } from "./demo.mjs";

const el = (id) => document.getElementById(id);
const WD_MS = 2000, FRESH_MS = 1600, STOP_MS = 2700, JOG_MS = 500;
const PLOTS = {
  angle: [["angle", "#68b7ff"], ["angleTarget", "#a0aebf", true]],
  torque: [["torque", "#58dec0"], ["torqueTarget", "#a0aebf"]],
  rpm: [["rpm", "#f2b669"], ["rpmTarget", "#a0aebf", true]]
};
const CSV_KEYS = ["angle", "angleTarget", "torque", "torqueTarget", "rpm", "rpmTarget", "current"];
const rows = [];
let link = null, mode = null, writing = null, opening = false;
let epoch = 0, runStart = Date.now(), pollIndex = 0;
let state = emptyState();

function emptyState() {
  return {
    stw: null, m: null, estop: null, wd: null, armed: false, armUntil: 0,
    holding: false, stwPending: null, mPending: 0, jogUntil: 0, usedStw: false, usedM: false,
    stopped: null, paused: false, target: null, stream: false, streamPending: 0,
    lastTorque: 0, torqueMissing: false
  };
}

function notice(text, warning = false) {
  el("notice").textContent = text;
  el("notice").dataset.tone = warning ? "warn" : "";
}

function event(text) {
  const row = document.createElement("li");
  const time = document.createElement("time");
  const value = document.createElement("span");
  time.textContent = new Date().toLocaleTimeString("zh-CN", { hour12: false });
  value.textContent = text;
  row.append(time, value);
  const feed = el("events");
  feed.prepend(row);
  while (feed.children.length > 80) feed.lastElementChild.remove();
}

function record(source, values, tick = null) {
  rows.push({ epoch, mode, time: Date.now(), source, tick, ...values });
  if (rows.length > 30000) rows.splice(0, 1000);
}

// At most one normal write is in flight. An explicit stop may queue behind it.
function transmit(command, urgent = false) {
  const current = link, prior = writing;
  if (!current || (prior && !urgent)) return null;
  const job = (async () => {
    let deadline;
    try {
      if (prior) await prior;
      if (link !== current) return false;
      await Promise.race([
        current.send(command),
        new Promise((_, reject) => {
          deadline = setTimeout(() => reject(new Error("发送超时")), 1200);
        })
      ]);
      return true;
    } catch (error) {
      if (link === current) closeLink(`串口通信失败 · ${error.message}`, true);
      return false;
    } finally {
      clearTimeout(deadline);
    }
  })();
  writing = job;
  void job.finally(() => { if (writing === job) writing = null; });
  return job;
}

function fresh(device) {
  return Boolean(link && device?.online && Date.now() - device.at < FRESH_MS);
}

function goodStw() {
  return fresh(state.stw) && /^0x0+$/i.test(state.stw.error);
}

function activate(connection, kind) {
  link = connection;
  mode = kind;
  state = emptyState();
  epoch++;
  pollIndex = 0;
  runStart = Date.now();
  el("events").replaceChildren();
  notice(kind === "demo" ? "模拟演示 · 可操作所有按钮，曲线来自模拟数据。" : "串口已连接，正在读取电机状态。");
  event(kind === "demo" ? "模拟会话开始" : "已打开 H750 调试串口");
  transmit("WD");
  render();
}

async function closeLink(message, warning = false) {
  const current = link;
  link = null;
  writing = null;
  state = emptyState();
  notice(message, warning);
  event(message);
  render();
  try { await current?.close(); } catch { /* The port may already be gone. */ }
}

async function openSerial() {
  if (!navigator.serial) {
    notice("请通过本地地址用 Chrome 或 Edge 打开，当前环境无法访问串口。", true);
    return;
  }
  opening = true;
  render();
  let port, reader, writer, connection;
  try {
    port = await navigator.serial.requestPort();
    await port.open({ baudRate: 115200, dataBits: 8, stopBits: 1, parity: "none", flowControl: "none" });
    reader = port.readable.getReader();
    writer = port.writable.getWriter();
    const encoder = new TextEncoder();
    const accept = lineReader((line) => { if (link === connection) receive(line); });
    let reading;
    connection = {
      async send(command) { await writer.write(encoder.encode(command + "\r\n")); },
      async close() {
        try { await reader.cancel(); } catch {}
        try { await reading; } catch {}
        try { await writer.abort(); } catch {}
        writer.releaseLock();
        await port.close();
      }
    };
    activate(connection, "serial");
    reading = (async () => {
      try {
        while (link === connection) {
          const { done, value } = await reader.read();
          if (done) break;
          accept(value);
        }
      } catch (error) {
        if (link === connection) event(error.message);
      } finally {
        reader.releaseLock();
        if (link === connection) void closeLink("串口已断开，需要重新连接并核对电机状态。", true);
      }
    })();
  } catch (error) {
    try { reader?.releaseLock(); writer?.releaseLock(); } catch {}
    try { await port?.close(); } catch {}
    notice(error.name === "NotFoundError" ? "未选择串口。" : `连接失败。检查该 COM 口是否被串口助手占用。 · ${error.message}`, true);
  } finally {
    opening = false;
    render();
  }
}

function receive(line) {
  const data = decode(line), now = Date.now();
  switch (data.type) {
    case "stw":
      state.stw = { ...data, at: now };
      if (!goodStw() || data.axis !== 8) { state.holding = false; state.target = null; }
      if (data.angle !== null) record("stw_status", { angle: data.angle });
      break;
    case "m2006":
      state.m = { ...data, at: now };
      if (data.rpm !== null) record("m2006_status", { rpm: data.rpm, rpmTarget: data.target, current: data.current });
      break;
    case "torque":
      if (!state.streamPending) state.stream = true;
      state.lastTorque = now;
      state.torqueMissing = false;
      record("stw_torque", { torque: data.torque, torqueTarget: data.target, angle: data.angle }, data.tick);
      break;
    case "target":
      state.target = state.holding && data.value !== null ? data : null;
      if (state.target) record("stw_target", { angleTarget: data.value });
      break;
    case "watchdog":
      state.wd = data.period;
      if (state.armUntil >= now && data.acknowledgement && data.period === WD_MS &&
          state.estop === false && !document.hidden && !state.stopped) {
        state.armed = true;
        state.armUntil = 0;
        notice("台架控制已启用 · 切换到后台会请求停止。");
        event("固件已确认主机失联保护 2 秒");
      } else if (state.armed && data.period !== WD_MS) {
        requestStop("all", "失联保护配置变化，已请求全部停止。");
      }
      break;
    case "estop":
      state.estop = data.latched;
      if (data.latched) {
        state.armed = false;
        state.armUntil = 0;
        state.holding = false;
        state.stwPending = null;
        state.mPending = 0;
        state.jogUntil = 0;
        notice("板载软件急停已锁存，请检查台架。", true);
        if (line.startsWith("EMERGENCY STOP LATCHED")) event(line);
      }
      break;
    case "boot":
      state = emptyState();
      epoch++;
      runStart = now;
      event(line);
      notice("检测到固件重启，等待新的电机状态。");
      break;
    default:
      handleEvent(line);
  }
  checkStop(now);
  render();
}

function handleEvent(line) {
  if (line.startsWith("ID=8 TSTREAM ON")) {
    state.stream = true; state.streamPending = 0; state.lastTorque = 0; state.torqueMissing = false;
    notice("力矩采集请求已受理，等待驱动器回包。");
  } else if (line === "TSTREAM OFF") {
    state.stream = false; state.streamPending = 0; state.torqueMissing = false;
    notice("力矩采集已关闭。");
  } else if (/^ID=8 TSTREAM (?:NO FRESH|WAITING:)/.test(line)) {
    state.torqueMissing = true;
    notice("尚未收到有效力矩反馈，请检查 8 号在线状态和驱动器版本。", true);
  } else if (line === "ID=8 POSITION READY" && state.armed && state.stwPending?.kind === "hold") {
    state.holding = true; state.stwPending = null;
    notice("8 号位置保持已就绪。");
  } else if (line === "ID=8 ZERO SET") {
    state.stwPending = null;
    notice("软件零点已设置。");
  } else if (line.startsWith("ID=8 TARGET SENT=")) {
    state.stwPending = null;
    state.target = null;
    notice("目标已入队，等待角度反馈确认到位。");
  } else if (line.startsWith("ID=8 IDLE CONFIRMED")) {
    state.holding = false;
    if (state.stopped?.stw) state.stopped.stwConfirmed = true;
  } else if (line.startsWith("M2006 ZERO CURRENT REQUESTED") && state.stopped?.m) {
    state.stopped.mAcceptedAt = Date.now();
  } else if (line.startsWith("M2006 SPEED ACCEPTED")) {
    state.mPending = 0;
    notice("4 号目标转速已受理，请看实测转速。");
  } else if (/^ID=8 (?:RUN RELEASED|NODE OFFLINE|AXIS ERROR|HOST LINK LOST|STOP UNCONFIRMED)/.test(line) ||
             line.startsWith("M2006 FAULT:")) {
    state.holding = false;
    if (state.armed && !state.stopped) requestStop("all", "检测到电机异常，已请求全部停止。");
    else notice(line, true);
  } else if (line === "UNKNOWN COMMAND" && state.streamPending) {
    state.streamPending = 0;
    notice("固件未识别力矩采集指令，请刷入支持 TSTREAM 的版本。", true);
  } else if (state.stwPending && /^ID=8 (?:.*(?:FAIL|REJECT|ABORT|TIMEOUT)|NEED|NO |SEND X|WAIT MOTOR)/.test(line)) {
    state.stwPending = null;
    notice(line, true);
  } else if (state.mPending && line.startsWith("M2006 REJECTED:")) {
    state.mPending = 0;
    state.jogUntil = 0;
    notice(line, true);
  }
  if (/^(?:ID=8 |M2006 |EMERGENCY |TSTREAM |UNKNOWN COMMAND|RX OVERFLOW|TX OVERFLOW)/.test(line) &&
      !line.startsWith("M2006 bad_frames=")) event(line);
}

function checkStop(now) {
  const stop = state.stopped;
  if (!stop || !stop.sent) return;
  const stwOk = !stop.stw || stop.stwConfirmed;
  const mOk = !stop.m || (stop.mAcceptedAt && fresh(state.m) && state.m.at > stop.mAcceptedAt &&
    !state.m.running && !state.m.stopping && state.m.current === 0);
  if (stwOk && mOk) {
    state.stopped = null;
    if (stop.stw) state.usedStw = false;
    if (stop.m) state.usedM = false;
    notice([stop.stw ? "8 号已反馈 IDLE" : "", stop.m ? "4 号已反馈零电流，请核对 RPM" : ""].filter(Boolean).join(" · "));
  } else if (now >= stop.until) {
    state.stopped = null;
    state.armed = false;
    state.paused = true;
    notice("停止反馈未确认，已暂停自动查询。请现场核对电机状态。", true);
    event("停止状态未确认，暂停串口轮询");
  }
}

function requestStop(channel, message) {
  if (!link || (state.stopped && channel !== "all")) return null;
  if (state.stopped?.all) return null;
  const all = channel === "all", stw = all || channel === "stw", m = all || channel === "m";
  const now = Date.now();
  if (all) { state.armed = false; state.armUntil = 0; }
  if (stw) { state.stwPending = null; state.holding = false; state.target = null; }
  if (m) { state.mPending = 0; state.jogUntil = 0; }
  const stop = { all, stw, m, until: now + STOP_MS, sent: false, stwConfirmed: false, mAcceptedAt: 0 };
  state.stopped = stop;
  state.paused = false;
  notice(message ?? "已请求停止，正在等待设备反馈。");
  const job = transmit(all ? "STOP ALL" : stw ? "X 8" : "M2006 STOP", true);
  void job?.then((ok) => { if (state.stopped === stop) stop.sent = ok; });
  render();
  return job;
}

function enableControl() {
  if (state.armed) { requestStop("all"); return; }
  if (el("arm").disabled) return;
  const job = transmit(`WD ${WD_MS}`);
  if (!job) { notice("串口正在发送，请再点一次。"); return; }
  state.armUntil = Date.now() + 1500;
  notice("等待固件确认主机失联保护。");
  render();
}

function action(button, command, label, kind, device) {
  if (el(button).disabled) return;
  const job = transmit(command);
  if (!job) { notice("串口正在发送，请再点一次。"); return; }
  const until = Date.now() + (kind === "hold" ? 3600 : 1700);
  if (device === "stw") {
    state.stwPending = { kind, until };
    if (kind === "hold") state.usedStw = true;
  } else {
    state.mPending = until;
    state.jogUntil = Date.now() + JOG_MS;
    state.usedM = true;
  }
  notice(label + " · 等待固件回报。");
  render();
}

function inputNumber(id) {
  const input = el(id);
  return input.checkValidity() && Number.isFinite(input.valueAsNumber) ? input.valueAsNumber : null;
}

function speed(direction) {
  const rpm = inputNumber("rpm-input");
  if (rpm === null) { notice("请输入 0.1–100 RPM 的转速幅值。", true); return; }
  action(direction > 0 ? "forward" : "reverse", `M2006 SPEED ${direction * rpm}`,
    direction > 0 ? "预紧电机正转请求" : "预紧电机反转请求", "speed", "m");
}

function toggleTorque() {
  if (el("torque").disabled) return;
  const job = transmit(state.stream ? "TSTREAM OFF" : "TSTREAM 8");
  if (!job) { notice("串口正在发送，请再点一次。"); return; }
  state.streamPending = Date.now() + 1500;
  render();
}

async function closeClicked() {
  const current = link;
  if (!current) return;
  if (mode === "serial" && (state.armed || state.usedStw || state.usedM || state.stopped)) {
    await requestStop("all");
    if (link !== current) return;
  }
  if (state.stream) await transmit("TSTREAM OFF", true);
  if (link === current) closeLink(mode === "demo" ? "模拟演示已结束。" : "串口已断开，现场停机状态以设备反馈为准。");
}

function render() {
  const linked = Boolean(link), s = state.stw, m = state.m;
  const sOnline = fresh(s), mOnline = fresh(m);
  const controls = linked && state.armed && state.estop === false && !state.stopped && !state.paused;
  const stwControl = controls && goodStw() && !state.stwPending;
  el("link").textContent = linked ? (mode === "demo" ? "模拟演示" : "串口已连接") : "未连接";
  el("link").dataset.tone = linked ? (mode === "demo" ? "warn" : "ok") : "";
  el("connect").textContent = linked && mode === "serial" ? "断开串口" : "连接串口";
  el("connect").disabled = opening || (linked && mode === "demo");
  el("demo").textContent = linked && mode === "demo" ? "结束模拟" : "模拟演示";
  el("demo").disabled = opening || (linked && mode === "serial");
  el("stop-all").disabled = !linked || Boolean(state.stopped?.all);
  el("wd").textContent = state.wd === null ? "失联保护待查询" : !state.wd ? "失联保护未启用" : `失联保护 ${state.wd} ms`;
  el("arm").textContent = state.armed ? "结束控制" : state.armUntil ? "等待保护确认…" : "启用台架控制";
  el("arm").disabled = !linked || Boolean(state.stopped || state.paused || state.armUntil) ||
                        (!state.armed && (state.estop !== false || (!goodStw() && !mOnline)));
  el("zero").disabled = !(stwControl && s.axis === 1 && s.fresh);
  el("hold").disabled = !(stwControl && s.axis === 1 && s.fresh && s.zero);
  el("move").disabled = !(stwControl && s.axis === 8 && s.fresh && s.zero && state.holding);
  el("release").disabled = !linked || Boolean(state.stopped);
  el("forward").disabled = el("reverse").disabled =
    !(controls && mOnline && Number.isFinite(m.rpm) && Number.isFinite(m.current) &&
      !m.stopping && !m.running && !state.mPending && !state.jogUntil);
  el("m-stop").disabled = !linked || Boolean(state.stopped);
  el("torque").textContent = state.streamPending ? "等待采集确认…" : state.stream ? "关闭力矩采集" : "开启力矩采集";
  el("torque").disabled = !linked || state.paused || Boolean(state.streamPending) || (!state.stream && !sOnline);
  el("export").disabled = !rows.length;
  applyBadge("stw-link", s, sOnline);
  applyBadge("m-link", m, mOnline);
  el("angle").textContent = sOnline && s.angle !== null ? s.angle.toFixed(2) : "—";
  el("rpm").textContent = mOnline && m.rpm !== null ? m.rpm.toFixed(2) : "—";
  el("stw-state").textContent = !sOnline ? "等待状态" : !goodStw() ? s.error || "轴故障" :
    state.stwPending?.kind === "hold" ? "位置启动中" : state.holding && s.axis === 8 ?
      (state.target?.arrived ? "已到位" : "位置保持") : s.axis === 1 ? (s.zero ? "IDLE · 已设零" : "IDLE · 待设零") : "闭环状态待确认";
  el("m-state").textContent = !mOnline ? "等待状态" : m.stopping ? "零电流请求中" : m.running ? "点动中" :
    m.current === 0 ? "零电流" : "状态待确认";
  el("torque-note").textContent = state.torqueMissing || (state.stream && state.lastTorque && Date.now() - state.lastTorque > FRESH_MS)
    ? "力矩反馈缺失 · 保留历史曲线" : "驱动器报告值 · 远端关节外力矩需独立测量";
}

function applyBadge(id, device, online) {
  const badge = el(id);
  badge.textContent = online ? "在线" : device ? "离线 / 失鲜" : "待反馈";
  badge.dataset.tone = online ? "ok" : device ? "warn" : "";
}

const polls = ["STATUS 8", "STATUS 4", "ESTOP", "STATUS 8", "STATUS 4"];
setInterval(() => {
  const now = Date.now();
  if (state.jogUntil && now >= state.jogUntil) {
    state.jogUntil = 0;
    requestStop(state.stopped?.stw ? "all" : "m", "点动结束，已请求零电流。");
  }
  if (state.armUntil && now >= state.armUntil) {
    state.armUntil = 0;
    notice("未收到失联保护确认，控制保持禁用。", true);
  }
  if (state.stwPending && now >= state.stwPending.until) {
    state.stwPending = null; notice("8 号操作未收到确认，请核对反馈。", true);
  }
  if (state.mPending && now >= state.mPending) {
    state.mPending = 0; notice("4 号操作未收到确认，请核对转速。", true);
  }
  if (state.streamPending && now >= state.streamPending) {
    state.streamPending = 0; notice("采集未收到确认，请核对固件是否支持 TSTREAM。", true);
  }
  checkStop(now);
  if (link && state.armed && !state.stopped &&
      ((state.usedStw && !goodStw()) || (state.usedM && !fresh(state.m)))) {
    requestStop("all", "设备反馈中断，已请求全部停止。");
  }
  if (link && !document.hidden && !state.paused && transmit(polls[pollIndex])) {
    pollIndex = (pollIndex + 1) % polls.length;
  }
  render();
  drawPlots(now);
}, 150);

document.addEventListener("visibilitychange", () => {
  if (document.hidden && (state.armed || state.armUntil)) requestStop("all", "页面进入后台，已请求全部停止。");
});

el("connect").onclick = () => link ? closeClicked() : openSerial();
el("demo").onclick = () => {
  if (link) closeClicked();
  else {
    let demo;
    demo = demoLink((line) => { if (link === demo) receive(line); });
    activate(demo, "demo");
  }
};
el("arm").onclick = enableControl;
el("stop-all").onclick = () => requestStop("all");
el("release").onclick = () => requestStop("stw");
el("m-stop").onclick = () => requestStop("m");
el("zero").onclick = () => action("zero", "Z 8", "软件零点设置请求", "zero", "stw");
el("hold").onclick = () => action("hold", "P 8", "位置保持请求", "hold", "stw");
el("move").onclick = () => {
  const angle = inputNumber("angle-input");
  if (angle === null) { notice("请输入固件角度范围内的数值。", true); return; }
  action("move", `POS 8 ${angle}`, "角度目标请求", "target", "stw");
};
el("forward").onclick = () => speed(1);
el("reverse").onclick = () => speed(-1);
el("torque").onclick = toggleTorque;
el("export").onclick = () => {
  const header = ["session", "mode", "host_time_iso", "source", "stm32_torque_rx_ms",
    "stw8_angle_deg", "stw8_angle_target_deg", "stw8_drive_torque_nm", "stw8_torque_target_nm",
    "m2006_output_rpm", "m2006_target_rpm", "m2006_current_cmd_ma"];
  const csv = [header.join(","), ...rows.map((row) => [
    row.epoch, row.mode, new Date(row.time).toISOString(), row.source, row.tick ?? "",
    ...CSV_KEYS.map((key) => row[key] ?? "")
  ].join(","))].join("\r\n");
  const url = URL.createObjectURL(new Blob([csv], { type: "text/csv;charset=utf-8" }));
  const a = document.createElement("a");
  a.href = url;
  a.download = `h750-telemetry-${new Date().toISOString().replace(/[:.]/g, "-")}.csv`;
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
};

function drawPlots(now) {
  const end = Math.max(runStart + 5000, now);
  const start = Math.max(runStart, end - 30000);
  const visible = [];
  for (let i = rows.length - 1; i >= 0 && rows[i].time >= start; i--) {
    if (rows[i].epoch === epoch) visible.push(rows[i]);
  }
  visible.reverse();
  for (const [name, channels] of Object.entries(PLOTS)) {
    drawPlot(el(name + "-chart"), el(name + "-empty"), visible, channels, start, end);
  }
}

function drawPlot(canvas, empty, samples, channels, start, end) {
  const width = canvas.clientWidth, height = canvas.clientHeight;
  if (width < 90 || height < 50) return;
  const scale = window.devicePixelRatio || 1;
  if (canvas.width !== Math.round(width * scale) || canvas.height !== Math.round(height * scale)) {
    canvas.width = Math.round(width * scale); canvas.height = Math.round(height * scale);
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(scale, 0, 0, scale, 0, 0);
  ctx.clearRect(0, 0, width, height);
  const series = channels.map(([key, color, step]) => ({
    color, step, points: samples.filter((row) => Number.isFinite(row[key])).map((row) => [row.time, row[key]])
  }));
  const values = series.flatMap(({ points }) => points.map(([, value]) => value));
  empty.hidden = values.length > 0;
  const min = Math.min(0, ...values), max = Math.max(0, ...values);
  const margin = Math.max((max - min) * .09, .025);
  const low = values.length ? min - margin : -1, high = values.length ? max + margin : 1;
  const left = 53, right = width - 10, top = 9, bottom = height - 22;
  const x = (time) => left + (time - start) / (end - start) * (right - left);
  const y = (value) => bottom - (value - low) / (high - low) * (bottom - top);
  ctx.font = "11px Segoe UI, sans-serif";
  ctx.strokeStyle = "#26394d";
  ctx.fillStyle = "#94a9be";
  ctx.lineWidth = 1;
  for (let i = 0; i <= 4; i++) {
    const v = low + (high - low) * i / 4, py = y(v);
    ctx.beginPath(); ctx.moveTo(left, py); ctx.lineTo(right, py); ctx.stroke();
    ctx.textAlign = "right"; ctx.fillText(Number(v.toPrecision(3)).toString(), left - 6, py + 4);
    const t = start + (end - start) * i / 4, px = x(t);
    ctx.beginPath(); ctx.moveTo(px, top); ctx.lineTo(px, bottom); ctx.stroke();
    ctx.textAlign = i === 4 ? "right" : "center";
    ctx.fillText(((t - runStart) / 1000).toFixed(1) + "s", px, bottom + 15);
  }
  series.forEach(({ points, color, step }, index) => {
    if (!points.length) return;
    ctx.strokeStyle = ctx.fillStyle = color;
    ctx.lineWidth = index ? 1.5 : 2;
    ctx.setLineDash(index ? [5, 4] : []);
    ctx.beginPath();
    points.forEach(([time, value], i) => {
      const disconnected = i === 0 || time - points[i - 1][0] > FRESH_MS;
      if (disconnected) ctx.moveTo(x(time), y(value));
      else {
        if (step) ctx.lineTo(x(time), y(points[i - 1][1]));
        ctx.lineTo(x(time), y(value));
      }
    });
    ctx.stroke();
    const [time, value] = points.at(-1);
    ctx.beginPath(); ctx.arc(x(time), y(value), 2.5, 0, 2 * Math.PI); ctx.fill();
  });
  ctx.setLineDash([]);
}

render();
drawPlots(Date.now());
