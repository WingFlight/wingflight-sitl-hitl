import * as THREE from "three";
import { Aircraft } from "./aircraft.js";
import { Cameras } from "./cameras.js";
import { Field } from "./field.js";
import { Hud } from "./hud.js";
import { SimLink } from "./link.js";
import { Sound } from "./sound.js";

const hud = new Hud();
const link = new SimLink();
const sound = new Sound();
const seconds = () => performance.now() / 1000;

async function configWhenReady() {
  for (;;) {
    try {
      return await link.loadConfig();
    } catch {
      hud.setStatus("wait", "Waiting for the simulator bridge…");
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

function bindControls(cameras) {
  const reset = async () => {
    if (!await link.send("reset")) hud.toast("Reset failed: no connection to the simulator");
  };
  const camera = () => {
    cameras.toggleMode();
    hud.setButton("camera", { label: `View: ${cameras.mode}` });
  };
  const zoom = () => {
    cameras.autoZoom = !cameras.autoZoom;
    hud.setButton("zoom", { pressed: cameras.autoZoom });
  };
  const toggleSound = async () => hud.setButton("sound", { pressed: await sound.toggle() });
  const fullscreen = () => (document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen());
  const hide = () => {
    if (document.body.classList.toggle("hidden-hud")) hud.toast("Press H to show the overlay again");
  };
  const actions = { reset, camera, zoom, sound: toggleSound, fullscreen, hide };
  const keys = { r: "reset", v: "camera", z: "zoom", m: "sound", f: "fullscreen", h: "hide" };

  for (const [id, action] of Object.entries(actions)) {
    const button = document.getElementById(id);
    button.addEventListener("click", () => {
      action();
      button.blur();    // or the space bar would press it again in flight
    });
  }
  window.addEventListener("keydown", (event) => {
    if (event.repeat || event.ctrlKey || event.altKey || event.metaKey) return;
    actions[keys[event.key.toLowerCase()]]?.();
  });
}

function showStatus(state) {
  if (!link.live) hud.setStatus("error", "Connection to the simulator lost. Is the bridge still running?");
  else if (!state.fc) hud.setStatus("wait", "The simulator runs, but no flight controller is answering");
  else hud.setStatus("ok", "Flight controller connected");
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
  const field = new Field(scene, renderer.capabilities.getMaxAnisotropy());
  const aircraft = new Aircraft(config.spanM);
  scene.add(aircraft.object);
  const cameras = new Cameras(config.pilot);
  hud.buildWind(config.windLevels, (level) => link.send("wind", level));
  bindControls(cameras);
  if (config.aircraft !== "wingflight_3d_2m") hud.toast(`${config.aircraft} has no model of its own yet: showing the 3D plane at its size`);

  const resize = () => {
    renderer.setPixelRatio(Math.min(2, window.devicePixelRatio));
    renderer.setSize(window.innerWidth, window.innerHeight, false);
    cameras.resize(window.innerWidth, window.innerHeight);
  };
  window.addEventListener("resize", resize);
  resize();
  link.open();

  const velocity = new THREE.Vector3();
  const toPilot = new THREE.Vector3();
  let resets = null;
  let last = seconds();
  renderer.setAnimationLoop(() => {
    const now = seconds();
    const dt = Math.min(0.1, now - last);
    last = now;
    const state = link.buffer.sample(now);
    if (!state) return;

    if (resets !== null && state.resets !== resets) {
      cameras.snap = true;
      hud.toast(state.why === "user" ? "Back at the start" : "Crashed. Back at the start");
    }
    resets = state.resets;

    aircraft.update(state, dt);
    const position = aircraft.object.position;
    const [along, right, up] = state.vel;
    velocity.set(right, up, -along);
    field.update(state, position, config.spanM, dt);
    cameras.update(position, velocity, dt);

    toPilot.copy(cameras.camera.position).sub(position);
    const listener = toPilot.length();
    sound.update({
      rpm: Math.abs(state.rpm), rpmRef: config.rpmRef, airspeed: state.ias, distance: listener,
      closing: cameras.mode === "pilot" ? velocity.dot(toPilot) / Math.max(1, listener) : 0,
    });
    showStatus(state);
    hud.update(state, position.distanceTo(cameras.pilotEye), now);
    renderer.render(scene, cameras.camera);
  });
}

main();
