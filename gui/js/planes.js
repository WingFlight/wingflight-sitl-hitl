// The propeller aircraft, each on the dimensions of its model in models/jsbsim/aircraft: span,
// chords, tail arm, wheels and propeller are that model's, so what touches the ground on the
// screen is what touches it in JSBSim.
import * as THREE from "three";
import { Airframe, Propeller, axes, body, bothSides, control, materials, painted, panel, plain, rod, wheel } from "./airframe.js";
import { V, box, canvasTexture, mesh, plate } from "./shapes.js";

const [RED, WHITE, NAVY, YELLOW] = ["#cf2027", "#f7f7f4", "#14254d", "#ffc91f"];
const pair = (draw, w = 1024, h = 512) => [true, false].map((top) => painted({ map: canvasTexture(w, h, (c, w, h) => draw(c, w, h, top)) }));

// Top and bottom are as different as possible: which side you see is what tells an RC pilot how
// the aircraft is banked.
function sunburst(c, w, h, top) {
  c.fillStyle = top ? WHITE : NAVY;
  c.fillRect(0, 0, w, h);
  if (top) {
    c.fillStyle = RED;
    for (let i = 0; i < 4; i++) {
      const a = 0.42 + i * 0.16;
      c.beginPath();
      c.moveTo(w * (a - 0.25), h); c.lineTo(w * a, 0); c.lineTo(w * (a + 0.09), 0); c.lineTo(w * (a - 0.06), h);
      c.fill();
    }
    c.fillRect(w * 0.93, 0, w, h);
    c.fillStyle = NAVY;
    c.fillRect(0, 0, w, h * 0.045);
  } else {
    c.fillStyle = YELLOW;
    c.fillRect(w * 0.42, 0, w * 0.17, h);
    c.fillRect(w * 0.76, 0, w * 0.17, h);
  }
}

function tricolour(c, w, h) {
  c.fillStyle = RED;
  c.fillRect(0, 0, w, h);
  c.fillStyle = WHITE;
  c.fillRect(w * 0.55, 0, w * 0.14, h);
  c.fillRect(w * 0.76, 0, w * 0.06, h);
}

class Plane extends Airframe {
  constructor(radius) {
    super(radius);
    this.voice = { fan: false, blades: 2 };
    this.elevators = [];
    this.ailerons = {};
  }

  propeller(position, radius, chord, options, parent = this.object) {
    this.prop = new Propeller(position, radius, chord, options);
    parent.add(this.prop.object);
    this.rotorDisks = [this.prop.disk];
  }

  update(state, dt) {
    super.update(state, dt);
    const [left, right, elevator, rudder] = state.surf;
    this.ailerons.left.userData.deflect(left);
    this.ailerons.right.userData.deflect(right);
    for (const half of this.elevators) half.userData.deflect(elevator);
    this.rudder.userData.deflect(rudder);
    this.tailWheel.rotation.y = -this.steer * rudder;   // linked to the rudder
    this.prop.update(state.rpm, dt);
  }
}

// ---------------------------------------------------------------- 2 m, for aerobatics

const EDGE = [
  [0.055, 0.060, -0.060, 0.060], [0.075, 0.090, -0.090, 0.085], [0.140, 0.112, -0.118, 0.105], [0.300, 0.118, -0.135, 0.118],
  [0.480, 0.115, -0.140, 0.125], [0.750, 0.108, -0.135, 0.120], [1.000, 0.092, -0.118, 0.108], [1.250, 0.070, -0.095, 0.088],
  [1.500, 0.045, -0.070, 0.066], [1.720, 0.014, -0.048, 0.045]];
const EDGE_CANOPY = [
  [0.530, 0.006, 0.090, 0.112], [0.600, 0.052, 0.090, 0.165], [0.720, 0.076, 0.085, 0.205], [0.860, 0.074, 0.080, 0.202], [1.000, 0.050, 0.070, 0.168], [1.140, 0.008, 0.070, 0.104]];

export class Aerobat extends Plane {
  constructor() {
    super(1.45);
    this.steer = 0.45;
    const at = axes(0.60);
    const m = materials();
    const wing = pair(sunburst);
    const tail = painted({ map: canvasTexture(512, 256, tricolour) });
    const skin = painted({ map: canvasTexture(2048, 1024, (c, w, h) => bothSides(c, w, h, (c, w, h, text) => {
      c.fillStyle = WHITE;
      c.fillRect(0, 0, w, h);
      c.fillStyle = NAVY;
      c.fillRect(0, h * 0.72, w, h);
      c.fillStyle = RED;
      c.beginPath();
      c.moveTo(0, 0); c.lineTo(w * 0.16, 0); c.quadraticCurveTo(w * 0.3, h * 0.45, w, h * 0.42); c.lineTo(w, h * 0.68); c.lineTo(0, h * 0.68);
      c.fill();
      c.strokeStyle = "rgba(20,24,32,.35)";              // the cowling
      c.lineWidth = 3;
      c.beginPath(); c.moveTo(w * 0.145, 0); c.lineTo(w * 0.145, h); c.stroke();
      text("WINGFLIGHT", w * 0.36, h * 0.565, 74, WHITE);
    })) });

    this.add(mesh(body(at, EDGE, { corner: 0.72 }), skin));
    const face = this.add(mesh(new THREE.CircleGeometry(0.062, 32), m.carbon, at(0.0555, 0, 0)));
    face.rotation.y = Math.PI;
    for (const side of [1, -1]) {
      const inlet = this.add(mesh(new THREE.CircleGeometry(1, 32), m.dark, at(0.074, side * 0.058, 0.012)));
      inlet.scale.set(0.022, 0.034, 1);
      inlet.rotation.y = Math.PI;
    }
    this.add(mesh(body(at, EDGE_CANOPY, { lengthwise: 40 }), m.glass));

    // Wing: 0.95 m^2, quarter chord at the CG
    for (const [name, side] of [["right", 1], ["left", -1]]) {
      const root = { le: [0.455, 0, -0.01], chord: 0.58, thick: 0.14 };
      const tip = { le: [0.515, side, 0], chord: 0.37, thick: 0.12 };
      this.add(mesh(panel(at, root, tip, { c1: 0.70 }).geometry, wing));
      this.add(mesh(panel(at, root, tip, { c0: 0.70, s1: 0.14 }).geometry, wing));
      this.ailerons[name] = this.add(control(at, root, tip, { c0: 0.70, s0: 0.145 }, wing));
      const generator = this.add(mesh(plate([[-0.21, -0.055], [0.16, -0.055], [0.20, 0.055], [-0.12, 0.075]], [], 0.004), tail, at(0.69, side * 1.002, 0.005)));
      generator.rotation.y = -Math.PI / 2;               // side plates at the tips, for knife edge
      // Tailplane: 0.22 m^2, 0.95 m behind the CG
      const [tailRoot, tailTip] = [{ le: [1.455, 0, 0.01], chord: 0.33, thick: 0.08 }, { le: [1.525, side * 0.40, 0.01], chord: 0.22, thick: 0.08 }];
      this.add(mesh(panel(at, tailRoot, tailTip, { c1: 0.5 }).geometry, wing));
      this.elevators.push(this.add(control(at, tailRoot, tailTip, { c0: 0.5, s0: 0.09 }, wing)));
      // Gear: contact points from the model's <ground_reactions>
      const axle = at(0.45, side * 0.20, -0.225);
      this.add(rod(at(0.46, side * 0.06, -0.12), axle, 0.011, m.carbon, 0.5));
      this.wheels.push(this.add(wheel(axle, 0.055, 0.030, m)));
      this.add(mesh(body(at, [[0.375, 0.004, -0.235, -0.222], [0.41, 0.022, -0.258, -0.196], [0.45, 0.026, -0.262, -0.180], [0.51, 0.019, -0.250, -0.196], [0.575, 0.003, -0.226, -0.214]],
        { y: side * 0.20, lengthwise: 24, around: 28 }), tail));
    }

    const [finRoot, finTip] = [{ le: [1.42, 0, -0.07], chord: 0.50, thick: 0.07 }, { le: [1.63, 0, 0.30], chord: 0.24, thick: 0.07 }];
    this.add(mesh(panel(at, finRoot, finTip, { c1: 0.52, vertical: true }).geometry, [tail, tail]));
    this.rudder = this.add(control(at, finRoot, finTip, { c0: 0.52, vertical: true }, [tail, tail]));
    this.tailWheel = this.add(wheel(at(1.75, 0, -0.082), 0.018, 0.012, m));
    this.add(rod(at(1.66, 0, -0.045), at(1.75, 0, -0.082), 0.004, m.carbon));

    this.propeller(at(0.035, 0, 0), 0.279, 0.034, { spinner: { radius: 0.055, material: painted({ color: YELLOW }) }, blade: m.carbon });
    this.finish();
  }
}

// ---------------------------------------------------------------- the bush plane with flaps

const CABIN = [
  [0.000, 0.040, -0.040, 0.030], [0.030, 0.058, -0.060, 0.042], [0.120, 0.066, -0.076, 0.050], [0.220, 0.070, -0.084, 0.058], [0.330, 0.072, -0.086, 0.094],
  [0.480, 0.071, -0.084, 0.094], [0.620, 0.060, -0.074, 0.076], [0.800, 0.042, -0.054, 0.052], [1.000, 0.022, -0.036, 0.034], [1.090, 0.008, -0.024, 0.026]];

export class Bush extends Plane {
  constructor() {
    super(1.05);
    this.steer = 1;
    const at = axes(0.42);
    const m = materials();
    const wing = pair((c, w, h, top) => {
      c.fillStyle = top ? YELLOW : WHITE;
      c.fillRect(0, 0, w, h);
      c.fillStyle = top ? "#1d2b22" : RED;
      if (top) { c.fillRect(w * 0.80, 0, w * 0.05, h); c.fillRect(w * 0.87, 0, w * 0.13, h); } else {
        c.fillRect(w * 0.50, 0, w * 0.12, h);
        c.fillRect(w * 0.84, 0, w * 0.16, h);
      }
      c.strokeStyle = "rgba(30,30,20,.16)";                // ribs under the covering
      c.lineWidth = 2;
      for (let i = 1; i < 16; i++) { c.beginPath(); c.moveTo(w * i / 16, 0); c.lineTo(w * i / 16, h); c.stroke(); }
    });
    const tail = painted({ map: canvasTexture(512, 256, (c, w, h) => {
      c.fillStyle = YELLOW;
      c.fillRect(0, 0, w, h);
      c.fillStyle = "#1d2b22";
      c.fillRect(w * 0.62, 0, w * 0.10, h);
      c.fillRect(w * 0.78, 0, w * 0.22, h);
    }) });
    const skin = painted({ map: canvasTexture(2048, 1024, (c, w, h) => bothSides(c, w, h, (c, w, h, text) => {
      c.fillStyle = YELLOW;
      c.fillRect(0, 0, w, h);
      c.fillStyle = "#1d2b22";
      c.beginPath();
      c.moveTo(0, h * 0.42); c.lineTo(w * 0.30, h * 0.46); c.lineTo(w, h * 0.36); c.lineTo(w, h * 0.50); c.lineTo(w * 0.30, h * 0.66); c.lineTo(0, h * 0.62);
      c.fill();
      c.fillStyle = "#15222f";                             // the cabin's glass
      c.strokeStyle = "#1d2b22";
      c.lineWidth = 10;
      c.lineJoin = "round";
      for (const points of [[[0.205, 0.06], [0.285, 0.0], [0.285, 0.40], [0.222, 0.40]], [[0.297, 0.17], [0.405, 0.17], [0.405, 0.42], [0.297, 0.42]], [[0.417, 0.17], [0.52, 0.19], [0.49, 0.40], [0.417, 0.42]]]) {
        c.beginPath();
        points.forEach(([x, y], i) => c[i ? "lineTo" : "moveTo"](w * x, h * y));
        c.closePath();
        c.stroke();
        c.fill();
      }
      text("WF-STOL", w * 0.70, h * 0.445, 66, WHITE);
    })) });

    this.add(mesh(body(at, CABIN, { corner: 0.62 }), skin));
    const face = this.add(mesh(new THREE.CircleGeometry(1, 32), m.dark, at(-0.0005, 0, -0.005)));
    face.scale.set(0.038, 0.032, 1);
    face.rotation.y = Math.PI;

    // Wing: 0.48 m^2, constant chord, on struts. Slotted flaps inside, ailerons outside
    this.flaps = [];
    for (const [name, side] of [["right", 1], ["left", -1]]) {
      const root = { le: [0.345, 0, 0.098], chord: 0.30, thick: 0.13 };
      const tip = { le: [0.345, side * 0.80, 0.108], chord: 0.30, thick: 0.13 };
      this.add(mesh(panel(at, root, tip, { c1: 0.70 }).geometry, wing));
      this.add(mesh(panel(at, root, tip, { c0: 0.70, s1: 0.085 }).geometry, wing));
      this.flaps.push(this.add(control(at, root, tip, { c0: 0.70, s0: 0.09, s1: 0.575 }, wing)));
      this.ailerons[name] = this.add(control(at, root, tip, { c0: 0.70, s0: 0.58, s1: 0.985 }, wing));
      // Fixed slat ahead of the leading edge
      this.add(mesh(panel(at, { le: [0.316, side * 0.10, 0.090], chord: 0.048, thick: 0.16 }, { le: [0.316, side * 0.78, 0.099], chord: 0.048, thick: 0.16 }, {}).geometry, wing));
      this.add(rod(at(0.36, side * 0.066, -0.070), at(0.40, side * 0.46, 0.090), 0.006, m.carbon, 0.5));
      this.add(rod(at(0.44, side * 0.066, -0.070), at(0.52, side * 0.46, 0.092), 0.005, m.carbon, 0.5));
      // Tailplane: 0.105 m^2 on an arm of 0.62 m
      const [tailRoot, tailTip] = [{ le: [0.955, 0, 0.012], chord: 0.215, thick: 0.07 }, { le: [0.985, side * 0.29, 0.012], chord: 0.165, thick: 0.07 }];
      this.add(mesh(panel(at, tailRoot, tailTip, { c1: 0.5 }).geometry, wing));
      this.elevators.push(this.add(control(at, tailRoot, tailTip, { c0: 0.5, s0: 0.05 }, wing)));
      // Tall gear with tundra tyres
      const axle = at(0.33, side * 0.19, -0.165);
      this.add(rod(at(0.30, side * 0.060, -0.070), axle, 0.007, m.metal));
      this.add(rod(at(0.42, side * 0.060, -0.074), axle, 0.005, m.metal));
      this.add(rod(at(0.33, side * 0.068, -0.020), at(0.33, side * 0.165, -0.150), 0.006, m.carbon));
      this.wheels.push(this.add(wheel(axle, 0.055, 0.044, m)));
    }

    const [finRoot, finTip] = [{ le: [0.90, 0, 0.0], chord: 0.27, thick: 0.07 }, { le: [1.01, 0, 0.26], chord: 0.17, thick: 0.07 }];
    this.add(mesh(panel(at, finRoot, finTip, { c1: 0.52, vertical: true }).geometry, [tail, tail]));
    this.rudder = this.add(control(at, finRoot, finTip, { c0: 0.52, vertical: true }, [tail, tail]));
    this.tailWheel = this.add(wheel(at(1.05, 0, -0.042), 0.018, 0.012, m));
    this.add(rod(at(1.00, 0, -0.028), at(1.05, 0, -0.042), 0.004, m.carbon));

    this.propeller(at(-0.030, 0, 0), 0.165, 0.024, { spinner: { radius: 0.030, material: painted({ color: RED }) }, blade: m.carbon });
    this.finish();
  }

  update(state, dt) {
    super.update(state, dt);
    for (const flap of this.flaps) flap.userData.deflect(state.flap ?? 0);
  }
}

// ---------------------------------------------------------------- flat foam, the motor on a gimbal

export class Shockflyer extends Plane {
  constructor() {
    super(0.75);
    this.steer = 1;
    const at = axes(0.26);
    const m = materials();
    const foam = (draw) => new THREE.MeshStandardMaterial({ roughness: 0.92, side: THREE.DoubleSide, map: canvasTexture(1024, 512, draw) });
    const wing = [true, false].map((top) => foam((c, w, h) => {
      c.fillStyle = top ? "#fdfdfb" : "#22252b";
      c.fillRect(0, 0, w, h);
      c.fillStyle = top ? "#ff5a1f" : "#b6f22a";
      for (let i = 0; i < 5; i++) {
        c.beginPath();
        c.moveTo(w * (0.16 + i * 0.18), 0); c.lineTo(w * (0.27 + i * 0.18), 0); c.lineTo(w * (0.18 + i * 0.18), h); c.lineTo(w * (0.07 + i * 0.18), h);
        c.fill();
      }
      c.fillStyle = "rgba(255,255,255,.75)";               // the hinge is a strip of tape
      c.fillRect(0, h * 0.48, w, h * 0.03);
    }));
    const side = foam((c, w, h) => {
      c.fillStyle = "#ff5a1f";
      c.fillRect(0, 0, w, h);
      c.fillStyle = "#fdfdfb";
      c.fillRect(w * 0.3, 0, w * 0.1, h);
      c.fillRect(w * 0.5, 0, w * 0.05, h);
    });
    const profile = plain("#ff5a1f", 0.92);

    // The fuselage is two crossed plates: seen from the side, and from above
    const upright = this.add(mesh(plate([[-0.06, -0.022], [-0.06, 0.028], [-0.13, 0.055], [-0.22, 0.092], [-0.34, 0.088], [-0.52, 0.045], [-0.72, 0.028], [-0.72, -0.028], [-0.40, -0.052], [-0.16, -0.060]], [], 0.006), profile));
    upright.rotation.y = Math.PI / 2;
    upright.position.copy(at(0, 0, 0));
    const lying = this.add(mesh(plate([[-0.026, 0.06], [0.026, 0.06], [0.044, 0.16], [0.044, 0.48], [0.022, 0.74], [-0.022, 0.74], [-0.044, 0.48], [-0.044, 0.16]], [], 0.006), profile));
    lying.rotation.x = Math.PI / 2;
    lying.position.copy(at(0, 0, 0));
    const glass = this.add(mesh(plate([[-0.150, 0.057], [-0.22, 0.084], [-0.33, 0.081], [-0.40, 0.066], [-0.40, 0.050], [-0.15, 0.040]], [], 0.0075), m.glass));
    glass.rotation.y = Math.PI / 2;
    glass.position.copy(at(0, 0, 0));

    for (const [name, s] of [["right", 1], ["left", -1]]) {
      const [root, tip] = [{ le: [0.190, 0, 0], chord: 0.28, thick: 0.021 }, { le: [0.225, s * 0.50, 0], chord: 0.16, thick: 0.037 }];
      this.add(mesh(panel(at, root, tip, { c1: 0.5, flat: true }).geometry, wing));
      this.ailerons[name] = this.add(control(at, root, tip, { c0: 0.5, s0: 0.10, flat: true }, wing));
      const [tailRoot, tailTip] = [{ le: [0.700, 0, 0], chord: 0.24, thick: 0.025 }, { le: [0.720, s * 0.21, 0], chord: 0.20, thick: 0.030 }];
      this.add(mesh(panel(at, tailRoot, tailTip, { c1: 0.42, flat: true }).geometry, wing));
      this.elevators.push(this.add(control(at, tailRoot, tailTip, { c0: 0.42, s0: 0.10, flat: true }, wing)));
      // Wire gear, and carbon rods that keep the wing flat
      const axle = at(0.21, s * 0.12, -0.105);
      this.add(rod(at(0.19, s * 0.008, -0.045), axle, 0.0013, m.carbon));
      this.wheels.push(this.add(wheel(axle, 0.015, 0.006, m)));
      this.add(rod(at(0.24, 0, -0.050), at(0.30, s * 0.30, -0.002), 0.0008, m.carbon));
      this.add(rod(at(0.34, 0, -0.050), at(0.30, s * 0.30, -0.002), 0.0008, m.carbon));
    }
    const [finRoot, finTip] = [{ le: [0.720, 0, -0.040], chord: 0.22, thick: 0.027 }, { le: [0.780, 0, 0.200], chord: 0.16, thick: 0.037 }];
    this.add(mesh(panel(at, finRoot, finTip, { c1: 0.36, vertical: true, flat: true }).geometry, [side, side]));
    this.rudder = this.add(control(at, finRoot, finTip, { c0: 0.36, vertical: true, flat: true }, [side, side]));
    this.tailWheel = this.add(wheel(at(0.93, 0, -0.022), 0.008, 0.004, m));
    this.add(rod(at(0.88, 0, -0.012), at(0.93, 0, -0.022), 0.0012, m.carbon));

    // The gimbal: a ring on the fuselage, and the motor that swings in it by up to 20 deg
    this.add(mesh(new THREE.TorusGeometry(0.024, 0.0028, 10, 36), m.carbon, at(0.062, 0, 0)));
    this.gimbal = new THREE.Group();
    this.gimbal.position.copy(at(0.062, 0, 0));
    mesh(new THREE.TorusGeometry(0.0185, 0.0022, 10, 32), m.metal, null, this.gimbal);
    mesh(new THREE.CylinderGeometry(0.0125, 0.0125, 0.021, 28).rotateX(Math.PI / 2), m.metal, V(0, 0, -0.012), this.gimbal);
    mesh(new THREE.CylinderGeometry(0.0128, 0.0128, 0.006, 28).rotateX(Math.PI / 2), painted({ color: RED }), V(0, 0, -0.014), this.gimbal);
    this.add(this.gimbal);
    this.propeller(V(0, 0, -0.032), 0.114, 0.018, { spinner: { radius: 0.007, material: m.metal }, blade: m.carbon }, this.gimbal);
    for (const x of [-0.016, 0.016]) this.add(mesh(box(0.012, 0.020, 0.022), m.dark, at(0.105, x, 0.010)));    // its servos
    this.finish();
  }

  update(state, dt) {
    super.update(state, dt);
    const [pitch, yaw] = state.gimbal ?? [0, 0];           // + is the thrust axis up / right
    this.gimbal.rotation.set(pitch, -yaw, 0);
  }
}
