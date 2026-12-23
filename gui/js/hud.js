// The overlay: status line, buttons, numbers and a small artificial horizon.

const $ = (id) => document.getElementById(id);

export class Hud {
  constructor() {
    this.values = Object.fromEntries(["speed", "height", "distance", "climb", "load", "throttle", "rpm", "battery", "wind"]
      .map((name) => [name, $(`v-${name}`)]));
    this.horizon = $("horizon").getContext("2d");
    this.nextUpdate = 0;
  }

  buildWind(levels, onSelect) {
    this.wind = levels.map((level) => {
      const button = document.createElement("button");
      button.textContent = level;
      button.addEventListener("click", () => onSelect(level));
      $("wind").append(button);
      return { level, button };
    });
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
    if (label) button.firstChild.textContent = `${label} `;
  }

  toast(text) {
    const box = $("toast");
    box.textContent = text;
    box.classList.add("show");
    clearTimeout(this.toastTimer);
    this.toastTimer = setTimeout(() => box.classList.remove("show"), 2200);
  }

  fatal(text) {
    $("fatal").textContent = text;
    $("fatal").hidden = false;
  }

  update(state, distance, now) {
    this.drawHorizon(state);
    if (now < this.nextUpdate) return;   // digits at 10 Hz stay readable
    this.nextUpdate = now + 0.1;
    const v = this.values;
    const speed = Math.hypot(...state.vel);
    v.speed.textContent = speed.toFixed(1);
    v.height.textContent = state.pos[2].toFixed(1);
    v.distance.textContent = distance.toFixed(0);
    v.climb.textContent = state.vel[2].toFixed(1);
    v.load.textContent = state.g.toFixed(1);
    v.throttle.textContent = (100 * state.thr).toFixed(0);
    v.rpm.textContent = Math.abs(state.rpm);
    v.wind.textContent = Math.hypot(...state.wind).toFixed(1);
    const battery = state.volts !== null;
    v.battery.textContent = battery ? (100 * state.soc).toFixed(0) : "–";
    $("v-battery-unit").textContent = battery ? `% ${state.volts.toFixed(1)} V` : "";
    v.battery.classList.toggle("low", battery && state.soc < 0.2);
    for (const { level, button } of this.wind) {
      button.setAttribute("aria-pressed", String(level === state.windLevel));
    }
  }

  drawHorizon({ att: [roll, pitch] }) {
    const c = this.horizon;
    const r = c.canvas.width / 2;
    c.save();
    c.clearRect(0, 0, 2 * r, 2 * r);
    c.beginPath();
    c.arc(r, r, r - 2, 0, 2 * Math.PI);
    c.clip();
    c.translate(r, r);
    c.rotate(-roll);
    const drop = pitch / (Math.PI / 2) * r * 1.6;
    c.fillStyle = "#3f8fc4";
    c.fillRect(-2 * r, -4 * r, 4 * r, 4 * r + drop);
    c.fillStyle = "#8a6a3c";
    c.fillRect(-2 * r, drop, 4 * r, 4 * r);
    c.fillStyle = "#fff";
    c.fillRect(-2 * r, drop - 1.5, 4 * r, 3);
    c.restore();
    c.strokeStyle = "#ffd34d";
    c.lineWidth = 5;
    c.beginPath();
    c.moveTo(r - 44, r); c.lineTo(r - 16, r);
    c.moveTo(r + 16, r); c.lineTo(r + 44, r);
    c.moveTo(r, r - 3); c.lineTo(r, r + 3);
    c.stroke();
  }
}
