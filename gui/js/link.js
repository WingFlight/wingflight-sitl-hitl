// The connection to the bridge: states in over Server-Sent Events, commands out.
//
// The bridge sends one state per 120 Hz cycle, the screen draws at its own rate.
// Drawing "the newest state" would beat between the two, so states are kept with
// their simulation time and drawn slightly in the past, interpolated between two.

const DELAY_S = 0.012;       // just over one bridge cycle
const HISTORY_S = 0.5;
const CLOCK_WINDOW_S = 2;    // how long an early arrival defines the clock

const lerp = (a, b, k) => a + (b - a) * k;
const lerpAngle = (a, b, k) => a + Math.atan2(Math.sin(b - a), Math.cos(b - a)) * k;
const lerpAll = (a, b, k, f = lerp) => a.map((v, i) => f(v, b[i], k));

export class StateBuffer {
  constructor() {
    this.clear();
  }

  clear() {
    this.states = [];
    this.arrivals = [];
  }

  // `now` in seconds on any steady clock.
  push(state, now) {
    const last = this.states.at(-1);
    // A reset jumps to the start point: never interpolate across it.
    if (last && (state.resets !== last.resets || state.t <= last.t)) this.clear();
    this.states.push(state);
    while (this.states[0].t < state.t - HISTORY_S) this.states.shift();
    // The least delayed message of the last seconds sets the clock offset, so
    // network and scheduling hiccups don't move the aircraft.
    this.arrivals.push({ now, offset: now - state.t });
    while (this.arrivals[0].now < now - CLOCK_WINDOW_S) this.arrivals.shift();
  }

  get latest() {
    return this.states.at(-1);
  }

  sample(now) {
    const s = this.states;
    if (!s.length) return null;
    const offset = this.arrivals.reduce((m, a) => Math.min(m, a.offset), Infinity);
    const t = now - offset - DELAY_S;
    let i = s.length - 1;
    while (i > 0 && s[i].t > t) i--;
    const a = s[i];
    const b = s[i + 1];
    if (!b || t <= a.t) return a;
    const k = (t - a.t) / (b.t - a.t);
    return {
      ...b,
      t,
      pos: lerpAll(a.pos, b.pos, k),
      vel: lerpAll(a.vel, b.vel, k),
      surf: lerpAll(a.surf, b.surf, k),
      // Interpolated as rotations by the caller: Euler angles jump at +-90 deg pitch.
      attFrom: a.att,
      attTo: b.att,
      attMix: k,
    };
  }
}

export class SimLink {
  constructor() {
    this.buffer = new StateBuffer();
    this.connected = false;
    this.lastArrival = -Infinity;
  }

  async loadConfig() {
    const reply = await fetch("/config");
    if (!reply.ok) throw new Error(`The simulator answered ${reply.status}`);
    return reply.json();
  }

  open() {
    const source = new EventSource("/stream");
    source.onopen = () => { this.connected = true; };
    source.onerror = () => { this.connected = false; };   // it reconnects by itself
    source.onmessage = (event) => {
      this.lastArrival = performance.now() / 1000;
      this.buffer.push(JSON.parse(event.data), this.lastArrival);
    };
  }

  get live() {
    return this.connected && performance.now() / 1000 - this.lastArrival < 1;
  }

  async send(cmd, value) {
    try {
      const reply = await fetch("/cmd", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ cmd, value }),
      });
      return reply.ok;
    } catch {
      return false;
    }
  }
}

export { lerpAngle };
