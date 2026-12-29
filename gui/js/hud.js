// The overlay: status line, buttons, numbers, sticks and a small artificial horizon.

import { STICK_MODES } from "./input.js";

const $ = (id) => document.getElementById(id);

// The firmware's arming blockers, in a pilot's words.
const BLOCKERS = {
  NOGYRO: "no gyro", FAILSAFE: "failsafe: no radio signal", RXLOSS: "no radio signal", BOXFAILSAFE: "failsafe switch",
  THROTTLE: "close the throttle (S)", ANGLE: "finding out which way is up", GPS: "no GPS fix yet", BOOTGRACE: "starting up",
  CALIB: "calibrating, keep still", CLI: "the CLI is open", MSP: "the Configurator blocks arming (motor or setup tab)",
  RESCUE_SW: "rescue switch is on", REBOOT_REQD: "reboot needed after a settings change",
  NO_ACC_CAL: "accelerometer not calibrated", ARMSWITCH: "turn the arm switch off first (1)", BST: "starting up",
};

export class Hud {
  constructor() {
    this.values = Object.fromEntries(["air", "kmh", "height", "distance", "climb", "rpm", "throttle", "battery", "volts", "ground", "current", "load", "wind", "extra"]
      .map((name) => [name, $(`v-${name}`)]));
    this.horizon = $("horizon").getContext("2d");
    this.sticks = $("sticks").getContext("2d");
    this.nextUpdate = 0;
  }

  describe(config) {
    this.config = config;
    this.setButton("hangar", { label: config.name });
    $("extra-name").textContent = config.watch ? "" : config.extra.name;
    $("extra-row").hidden = config.watch;
    document.body.classList.toggle("watch", config.watch);
  }

  buildWind(levels, onSelect) {
    this.wind = levels.map((level) => {
      const button = document.createElement("button");
      button.textContent = level;
      button.addEventListener("click", () => {
        onSelect(level);
        button.blur();
      });
      $("wind").append(button);
      return { level, button };
    });
  }

  setDevice(pad) {
    if (pad) this.toast(`Flying with ${pad.id.replace(/\s*\(.*\)$/, "") || pad.id}`);
    document.body.classList.toggle("has-radio", Boolean(pad));
  }

  // What stands between the pilot and flying, most basic first.
  showStatus(state, live, input) {
    if (!live) return this.setStatus("error", `Connection to the simulator lost. Is ${this.config.watch ? "the bridge" : "fly.py"} still running?`);
    if (state.fc === "error") return this.setStatus("error", "The firmware did not start. See fly.py's console");
    if (state.fc === "boot") return this.setStatus("wait", "The flight controller is starting…");
    if (this.config.watch) return state.fc === "ok" ? this.setStatus("ok", "Watching. The sticks come from another program") : this.setStatus("wait", "No flight controller connected");
    if (input.replaced) return this.setStatus("error", "Another window has the sticks. Reload this one to take them back");
    if (!input.socket) return this.setStatus("wait", "Connecting the sticks…");
    if (input.radioSilent) return this.setStatus("error", "Radio lost. Switch it on again, or disconnect the dongle under Controller");
    if (input.busy || input.learning) return this.setStatus("wait", "Setting up the controller: the aircraft doesn't get your sticks meanwhile");
    if (state.crash) return this.setStatus("error", `Crashed: ${state.crash}`);
    if (state.paused) return this.setStatus("wait", "Paused (P)");
    if (state.rearming && !state.armed && !state.blockers?.length) return this.setStatus("wait", "Arming again…");
    if (input.armOffFirst || (state.disarmFirst && input.switches.arm && !state.rearming)) return this.setStatus("wait", "Turn the arm switch off, then on again");
    if (state.armed) {
      if (state.throttleFirst) return this.setStatus("wait", `Armed again. ${this.config.bidir ? "Centre" : "Close"} the throttle once, then take off`);
      if (state.speed < 0.95) return this.setStatus("wait", `Armed – slow motion: this computer only manages ${Math.round(100 * state.speed)} % of real time`);
      const off = Math.abs(state.thr) < 0.03;
      return this.setStatus("ok", off ? `Armed. ${input.device ? "Throttle up" : "W opens the throttle"} to take off` : "Armed");
    }
    if (state.blockers === null) return this.setStatus("wait", "The flight controller is starting…");
    if (state.blockers.length) {
      return this.setStatus("wait", `Not ready to arm: ${state.blockers.map((b) => BLOCKERS[b] ?? b).join(", ")}`);
    }
    return this.setStatus("ok", input.bindings.arm && input.bindings.arm.kind !== "toggle" ? "Ready. Arm with your switch" : "Ready. Press 1 to arm");
  }

  setStatus(state, text) {
    if (this.statusText === text) return;
    this.statusText = text;
    $("status").dataset.state = state;
    $("status-text").textContent = text;
  }

  setButton(id, { pressed, label }) {
    const button = $(id);
    if (pressed !== undefined) button.setAttribute("aria-pressed", String(pressed));
    if (label) button.querySelector(".label").textContent = label;
  }

  toast(text) {
    const box = $("toast");
    box.textContent = text;
    box.classList.add("show");
    clearTimeout(this.toastTimer);
    this.toastTimer = setTimeout(() => box.classList.remove("show"), 2600);
  }

  fatal(text) {
    $("fatal").textContent = text;
    $("fatal").hidden = false;
  }

  update(state, distance, input, now) {
    this.drawHorizon(state);
    this.drawSticks(input.sticks, STICK_MODES[input.mode]);
    if (now < this.nextUpdate) return;   // digits at 10 Hz stay readable
    this.nextUpdate = now + 0.1;
    const v = this.values;
    v.air.textContent = state.air.toFixed(1);
    v.kmh.textContent = `${(3.6 * state.air).toFixed(0)} km/h`;
    v.ground.textContent = Math.hypot(state.vel[0], state.vel[1]).toFixed(1);
    v.height.textContent = Math.max(0, state.pos[2]).toFixed(1);
    v.distance.textContent = distance.toFixed(0);
    v.climb.textContent = (state.vel[2] + 0).toFixed(1).replace("-0.0", "0.0");
    v.rpm.textContent = `${Math.round(Math.abs(state.rpm) / 100) * 100} rpm`;
    v.throttle.textContent = (100 * state.thr).toFixed(0);
    v.load.textContent = state.g.toFixed(1);
    if (state.soc !== null) {
      v.battery.textContent = (100 * state.soc).toFixed(0);
      v.volts.textContent = `${state.volts.toFixed(1)} V`;
    }
    v.battery.closest("div").classList.toggle("low", state.soc !== null && state.soc < 0.2);
    $("battery-bar").style.width = `${100 * Math.min(1, Math.max(0, state.soc ?? 0))}%`;
    $("rpm-bar").style.width = `${Math.min(100, 100 * Math.abs(state.rpm) / this.config.rpmRef)}%`;
    v.current.textContent = state.amps.toFixed(0);
    v.wind.textContent = Math.hypot(...state.wind).toFixed(1);
    for (const { level, button } of this.wind) button.setAttribute("aria-pressed", String(level === state.windLevel));
    this.setButton("pause", { pressed: Boolean(state.paused), label: state.paused ? "Resume" : "Pause" });
    if (this.config.watch) return;
    const { arm, mode, extra, auto } = input.switches;
    const { modes, extra: { name, positions } } = this.config;
    this.setButton("arm", { pressed: Boolean(arm) });
    this.setButton("mode", { label: `Mode: ${modes[mode].toLowerCase()}` });
    this.setButton("extra", { label: `${name}: ${positions[extra].toLowerCase()}` });
    v.extra.textContent = positions[extra].toLowerCase();
    this.setButton("auto", { pressed: Boolean(auto) });
  }

  drawSticks(sticks, [leftX, leftY, rightX, rightY]) {
    const c = this.sticks;
    const size = c.canvas.height;
    const middle = size / 2;
    c.clearRect(0, 0, c.canvas.width, size);
    [[0, leftX, leftY], [c.canvas.width - size, rightX, rightY]].forEach(([left, nameX, nameY]) => {
      const r = middle - 20;
      const x = middle + sticks[nameX] * r;
      const y = middle - sticks[nameY] * r;
      c.save();
      c.translate(left, 0);
      c.beginPath();
      c.roundRect(2, 2, size - 4, size - 4, 22);
      c.fillStyle = "rgba(0,0,0,.28)";
      c.fill();
      c.strokeStyle = "rgba(255,255,255,.22)";
      c.lineWidth = 2;
      c.stroke();
      c.strokeStyle = "rgba(255,255,255,.16)";
      c.beginPath();
      c.moveTo(middle, 14); c.lineTo(middle, size - 14);
      c.moveTo(14, middle); c.lineTo(size - 14, middle);
      c.stroke();
      c.strokeStyle = "rgba(255,210,31,.55)";
      c.lineWidth = 5;
      c.lineCap = "round";
      c.beginPath();
      c.moveTo(middle, middle); c.lineTo(x, y);
      c.stroke();
      c.fillStyle = "#ffd21f";
      c.beginPath();
      c.arc(x, y, 12, 0, 2 * Math.PI);
      c.fill();
      c.restore();
    });
  }

  drawHorizon({ att: [roll, pitch] }) {
    const c = this.horizon;
    const r = c.canvas.width / 2;
    const face = r - 16;                       // inside of the bezel with the bank marks
    const perDegree = face * 1.6 / 90;
    const drop = pitch * 180 / Math.PI * perDegree;
    c.clearRect(0, 0, 2 * r, 2 * r);
    c.save();
    c.translate(r, r);
    c.fillStyle = "#0b1319";
    c.beginPath();
    c.arc(0, 0, r - 1, 0, 2 * Math.PI);
    c.fill();

    c.save();
    c.beginPath();
    c.arc(0, 0, face, 0, 2 * Math.PI);
    c.clip();
    c.rotate(-roll);
    c.fillStyle = "#3a8fca";
    c.fillRect(-2 * r, -4 * r, 4 * r, 4 * r + drop);
    c.fillStyle = "#7d5f38";
    c.fillRect(-2 * r, drop, 4 * r, 4 * r);
    c.fillStyle = "#fff";
    c.fillRect(-2 * r, drop - 1.5, 4 * r, 3);
    c.fillStyle = "rgba(255,255,255,.75)";
    for (let mark = 10; mark <= 80; mark += 10) {       // pitch ladder, every 10 degrees
      const half = mark % 30 ? 10 : 24;
      c.fillRect(-half, drop - mark * perDegree - 1, 2 * half, 2);
      c.fillRect(-half, drop + mark * perDegree - 1, 2 * half, 2);
    }
    c.restore();

    c.strokeStyle = "rgba(255,255,255,.7)";
    c.lineWidth = 3;
    c.beginPath();
    for (const bank of [-90, -60, -30, 0, 30, 60, 90]) {
      const [x, y] = [Math.sin(bank * Math.PI / 180), -Math.cos(bank * Math.PI / 180)];
      c.moveTo(x * (face + 4), y * (face + 4)); c.lineTo(x * (r - 4), y * (r - 4));
    }
    c.stroke();
    c.save();                                  // the pointer stays with the sky
    c.rotate(-roll);
    c.fillStyle = "#ffd21f";
    c.beginPath();
    c.moveTo(0, 1 - face); c.lineTo(8, 15 - face); c.lineTo(-8, 15 - face);
    c.fill();
    c.restore();

    c.strokeStyle = "#ffd21f";
    c.lineWidth = 6;
    c.lineCap = "round";
    c.lineJoin = "round";
    c.beginPath();
    c.moveTo(-58, 0); c.lineTo(-24, 0); c.lineTo(-24, 9);
    c.moveTo(58, 0); c.lineTo(24, 0); c.lineTo(24, 9);
    c.moveTo(0, -1); c.lineTo(0, 1);
    c.stroke();
    c.restore();
  }
}
