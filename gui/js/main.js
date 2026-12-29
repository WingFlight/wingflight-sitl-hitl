import * as THREE from "three";
import { drawAircraft } from "./aircraft.js";
import { Cameras } from "./cameras.js";
import { Field } from "./field.js";
import { Hud } from "./hud.js";
import { Input } from "./input.js";
import { SimLink } from "./link.js";
import { Panels, showAircraft, showBench } from "./panels.js";
import { RadioLink } from "./radio.js";
import { ControllerSetup } from "./setup.js";
import { Sound } from "./sound.js";

const hud = new Hud();
const link = new SimLink();
const input = new Input();
const sound = new Sound();
const askAgain = (button) => {
  delete button.dataset.sure;
  button.textContent = "Restore original settings";
};
const seconds = () => performance.now() / 1000;

async function configWhenReady() {
  for (;;) {
    try {
      return await link.loadConfig();
    } catch {
      hud.setStatus("wait", "Waiting for the simulator…");
      await new Promise((done) => setTimeout(done, 1000));
    }
  }
}

function createRenderer(canvas) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, powerPreference: "high-performance" });
  renderer.shadowMap.enabled = true;
  renderer.toneMapping = THREE.NeutralToneMapping;
  renderer.toneMappingExposure = 0.95;
  return renderer;
}

// flown.plane is the 3D model of the moment: another one takes its place when the aircraft changes.
function bindControls(cameras, panels, flown) {
  const flip = (name) => {
    if (!input.toggle(name)) hud.toast("That switch is on your radio");
  };
  const tell = async (command, value) => {
    const ok = await link.send(command, value);
    if (!ok) hud.toast("No connection to the simulator");
    return ok;
  };
  input.onReset = () => tell("reset");
  const actions = {
    arm: () => flip("arm"),
    mode: () => flip("mode"),
    extra: () => flip("extra"),
    auto: () => input.toggleAuto(),
    cut: () => input.cut(),
    reset: () => tell("reset"),
    pause: () => link.send("pause"),
    camera: () => {
      cameras.toggleMode();
      hud.setButton("camera", { label: `View: ${cameras.mode}` });
    },
    zoom: () => {
      cameras.autoZoom = !cameras.autoZoom;
      hud.setButton("zoom", { pressed: cameras.autoZoom });
    },
    sound: async () => hud.setButton("sound", { pressed: await sound.toggle() }),
    fullscreen: () => (document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen()),
    radio: () => panels.toggle("radio"),
    hangar: () => panels.toggle("hangar"),
    bench: () => panels.toggle("bench"),
    defaults: async () => {           // asks by its label: the second press does it
      const button = document.getElementById("defaults");
      if (button.dataset.sure) {
        askAgain(button);
        flown.restore = flown.config.aircraft;
        if (await tell("defaults", flown.restore)) panels.toggle("bench");
        else flown.restore = null;
        return;
      }
      button.dataset.sure = "yes";
      button.textContent = "Press again to throw away all changes";
    },
    hide: () => {
      if (document.body.classList.toggle("hidden-hud")) hud.toast("Press H to show the overlay again");
    },
  };
  const keys = {
    1: "arm", 2: "mode", 3: "extra", 4: "auto", " ": "cut", r: "reset", p: "pause", v: "camera", z: "zoom",
    m: "sound", f: "fullscreen", c: "radio", h: "hide",
  };
  const elsewhere = ["arm", "mode", "extra", "auto", "cut", "pause", "radio"];      // not of a page that watches

  for (const [id, action] of Object.entries(actions)) {
    const button = document.getElementById(id);
    button.addEventListener("click", () => {
      action();
      button.blur();             // or the space bar would press it again in flight
    });
  }
  window.addEventListener("keydown", (event) => {
    if (event.ctrlKey || event.altKey || event.metaKey || event.target.closest?.(".dialog")) return;   // a panel's own keys
    const key = event.key.toLowerCase();
    if (!input.key(key, true)) {
      if (event.repeat || !keys[key] || (flown.config.watch && elsewhere.includes(keys[key]))) return;
      actions[keys[key]]();
      if (key !== " ") return;
    }
    event.preventDefault();      // the arrows and the space bar would scroll or press a button
  });
  window.addEventListener("keyup", (event) => {
    input.key(event.key.toLowerCase(), false);
  });
}

// A graphics card that can't keep up gets fewer pixels to draw, in steps, down to a good half
// in each direction. If even that doesn't help, the pixels are not what holds it up: back to
// all of them. (One step may show nothing: a screen only shows full, half, a third of its rate.)
class Sharpness {
  constructor() {
    this.share = 1;
    this.frames = [];
    this.first = 0;                   // the typical frame time at full resolution, s
  }

  // Returns whether the share of the full resolution has changed.
  frame(dt) {
    if (this.settled || dt >= 0.1) return false;       // 0.1: the page was in the background
    this.frames.push(dt);
    if (this.frames.length < 150) return false;
    const typical = this.frames.sort((a, b) => a - b)[75];
    this.frames = [];
    if (typical < 1 / 48) return false;
    if (this.share === 1) this.first = typical;
    if (this.share > 0.6) {
      this.share *= 0.8;
      return true;
    }
    this.settled = true;
    if (typical < 0.93 * this.first) return false;
    this.share = 1;
    return true;
  }
}

async function main() {
  const canvas = document.getElementById("view");
  let renderer;
  try {
    renderer = createRenderer(canvas);
  } catch {
    hud.fatal("This browser can't show 3D graphics (WebGL 2). Turn on hardware acceleration, or use another browser.");
    return;
  }

  const config = await configWhenReady();
  const scene = new THREE.Scene();
  let field;
  try {
    field = await Field.load(scene, renderer);
  } catch (error) {
    console.error(error);
    hud.fatal("The pictures of the flying field did not load. Restart the simulator, then reload this page.");
    return;
  }
  const cameras = new Cameras(canvas);
  const setup = new ControllerSetup(input);
  if (!config.watch) new RadioLink(input, (text) => hud.toast(text));
  const panels = new Panels({
    hangar: { panel: "aircraft-panel" },
    bench: { panel: "bench-panel", onClose: () => askAgain(document.getElementById("defaults")) },
    radio: { panel: "controller", onClose: () => setup.closed() },
  });
  const flown = { config: null, plane: null, loading: null, restore: null };

  // The aircraft that the simulator flies: at the start, and whenever it changes to another one.
  const show = (next) => {
    flown.config = next;
    if (flown.plane) {
      scene.remove(flown.plane.object);
      flown.plane.dispose();
    }
    flown.plane = drawAircraft(next);
    scene.add(flown.plane.object);
    field.setAircraft(flown.plane.radius, flown.plane.rotorDisks);
    cameras.setAircraft(next.pilot, flown.plane.radius, next.span);
    document.title = `${next.name} – Wingflight Simulator`;
    hud.describe(next);
    if (next.watch) return;
    input.setAircraft(next);
    showBench(next);
    showAircraft(next, async (id) => {
      panels.toggle("hangar");
      if (id !== flown.config.aircraft && !await link.send("aircraft", id)) hud.toast("No connection to the simulator");
    });
  };
  const change = async () => {
    try {
      show(await link.loadConfig());
    } catch { /* the simulator is gone for a moment: the next state asks again */ }
    flown.loading = null;
  };
  show(config);
  hud.buildWind(config.windLevels, (level) => link.send("wind", level));
  bindControls(cameras, panels, flown);
  input.onDevice = (pad) => hud.setDevice(pad);

  const sharpness = new Sharpness();
  const resize = () => {
    renderer.setPixelRatio(Math.min(2, window.devicePixelRatio) * sharpness.share);
    renderer.setSize(window.innerWidth, window.innerHeight, false);
    cameras.resize(window.innerWidth, window.innerHeight);
  };
  window.addEventListener("resize", resize);
  resize();
  link.open();
  if (!config.watch) input.open();

  const velocity = new THREE.Vector3();
  const toPilot = new THREE.Vector3();
  let resets = null;
  let crash = null;
  let restoring = false;
  let last = seconds();
  renderer.setAnimationLoop(() => {
    const now = seconds();
    const dt = Math.min(0.1, now - last);
    last = now;
    if (sharpness.frame(dt)) resize();
    const state = link.buffer.sample(now);
    if (!state) return;
    if (state.craft !== flown.config.aircraft) {
      if (flown.restore) hud.toast("The aircraft was changed meanwhile: no settings were restored");
      flown.restore = null;
      flown.loading ??= change();
      return;
    }
    const { plane, config } = flown;

    if (resets !== null && state.resets !== resets) {
      cameras.snap = true;
      if (state.again) input.cut();
      else if (!config.watch) input.allOff();
      if (state.why === "user") hud.toast("Back at the start");
      restoring = state.why === "defaults";
      if (restoring) flown.restore = null;
      if (state.why === "reboot") hud.toast("The flight controller rebooted in the air. Back at the start");
    }
    resets = state.resets;
    if (restoring && state.fc === "ok" && state.blockers) {        // the firmware runs on them
      restoring = false;
      hud.toast("Original settings restored");
    }
    if (state.crash && !crash) hud.toast(state.crash);
    crash = state.crash;

    plane.update(state, state.paused ? 0 : dt);
    const position = plane.object.position;
    const [along, right, up] = state.vel;
    velocity.set(right, up, -along);
    cameras.update(position, velocity, dt);
    field.update(state, position, dt, cameras.camera.position);

    toPilot.copy(cameras.camera.position).sub(position);
    const listener = toPilot.length();
    sound.update({
      rpm: state.crash || state.paused ? 0 : Math.abs(state.rpm), rpmRef: config.rpmRef, voice: plane.voice,
      airspeed: state.paused ? 0 : state.air, distance: listener,
      closing: cameras.mode === "pilot" ? velocity.dot(toPilot) / Math.max(1, listener) : 0,
    });
    hud.showStatus(state, link.live, input);
    hud.update(state, position.distanceTo(cameras.pilotEye), input, now);
    renderer.render(scene, cameras.camera);
  });
}

main();
