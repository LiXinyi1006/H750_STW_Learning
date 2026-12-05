// 模拟界面复用真实回包解析。此模块没有串口或硬件句柄。
export function demoLink(emit) {
  let active = true, holding = false, zero = false, streaming = false;
  let angle = 0, goal = 0, rpm = 0, target = 0, wd = 0;
  const timeouts = new Set();
  const start = performance.now();
  let lastCommand = start;
  function later(cb) {
    const id = setTimeout(() => { timeouts.delete(id); if (active) cb(); }, 35);
    timeouts.add(id);
  }
  const timer = setInterval(() => {
    if (wd && performance.now() - lastCommand > wd && (holding || target !== 0)) {
      holding = false;
      target = 0;
      emit("ID=8 HOST LINK LOST: AUTO STOP SCHEDULED");
    }
    if (holding) angle += (goal - angle) * 0.18;
    rpm += (target - rpm) * 0.17;
    if (streaming) {
      const torque = holding ? 0.27 + 0.08 * Math.sin(performance.now() / 480) + 0.05 * (goal - angle) : 0;
      emit(`stw8_drive_torque_nm=${torque.toFixed(3)} stw8_torque_target_nm=${(torque * 1.03).toFixed(3)}${zero ? ` stw8_angle_deg=${angle.toFixed(2)}` : ""} [t_ms:${Math.round(performance.now() - start)}]`);
    }
  }, 100);
  return {
    async send(command) {
      lastCommand = performance.now();
      later(() => {
        if (command === "STATUS 8") {
          emit(`ID=8 ONLINE fresh=1 zero=${+zero} ANGLE=${angle.toFixed(2)} deg pos_raw=0.000 state=${holding ? 8 : 1} error=0x00000000`);
          if (holding) emit(`ID=8 TARGET=${goal.toFixed(2)} err=${(angle - goal).toFixed(2)} deg ${Math.abs(angle - goal) < 0.5 ? "AT TARGET" : "MOVING"}`);
        } else if (command === "STATUS 4") {
          emit(`M2006 ID=4 CAN1 ONLINE run=${+(target !== 0)} stop_pending=0 target=${target} ramp=${target} output_rpm=${rpm.toFixed(2)} rotor_rpm=0 cmd_mA=${target ? 200 : 0} frames=20 age=4ms reason=${target ? "RUNNING" : "IDLE"}`);
        } else if (command === "ESTOP") emit("EMERGENCY STOP: NOT LATCHED");
        else if (command === "WD") emit(wd ? `HOST WATCHDOG: ${wd} MS` : "HOST WATCHDOG: OFF");
        else if (command.startsWith("WD ")) {
          wd = Number(command.split(" ")[1]);
          emit(`HOST WATCHDOG ON: ${wd} MS`);
        } else if (command === "Z 8") {
          angle = 0; zero = true;
          emit("ID=8 ZERO SET");
        } else if (command === "P 8") {
          goal = angle; holding = true;
          emit("ID=8 POSITION READY");
        } else if (command.startsWith("POS 8 ")) {
          goal = Number(command.split(" ")[2]);
          emit(`ID=8 TARGET SENT=${goal.toFixed(2)} deg`);
        } else if (command.startsWith("M2006 SPEED ")) {
          target = Number(command.split(" ")[2]);
          emit("M2006 SPEED ACCEPTED (OUTPUT SHAFT RPM; CHECK STATUS)");
        } else if (command === "STOP ALL" || command === "X 8" || command === "M2006 STOP") {
          if (command !== "M2006 STOP") { holding = false; emit("ID=8 IDLE CONFIRMED"); }
          if (command !== "X 8") { target = 0; emit("M2006 ZERO CURRENT REQUESTED"); }
        } else if (command.startsWith("TSTREAM ")) {
          streaming = command === "TSTREAM 8";
          emit(streaming ? "ID=8 TSTREAM ON, UP TO 10Hz, WAITING FOR DRIVE TORQUE" : "TSTREAM OFF");
        }
      });
    },
    async close() {
      active = false;
      clearInterval(timer);
      for (const id of timeouts) clearTimeout(id);
    }
  };
}
