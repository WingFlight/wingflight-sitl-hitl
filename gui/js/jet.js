// The EDF jet with a thrust-vectoring nozzle, on the dimensions of
// models/jsbsim/aircraft/wingflight_edf_jet: 1.15 m span, 1.5 m long, a 90 mm fan. The nozzle
// swings with the state's angles, about where the model's thrust turns.
import * as THREE from "three";
import { Airframe, axes, body, bothSides, control, materials, painted, panel, plain, rod, wheel } from "./airframe.js";
import { V, box, canvasTexture, loft, mesh } from "./shapes.js";

const TAU = 2 * Math.PI;
const at = axes(0.75);
const [WHITE, RED, INK, YELLOW] = ["#f3f4f3", "#cf2027", "#182235", "#ffc71f"];

// x, half width, bottom, top. The fan's tube sets the size of the rear.
const FUSELAGE = [
  [0.000, 0.003, -0.043, -0.037], [0.030, 0.016, -0.055, -0.021], [0.100, 0.036, -0.066, 0.004], [0.200, 0.055, -0.073, 0.028],
  [0.320, 0.067, -0.077, 0.046], [0.450, 0.074, -0.079, 0.058], [0.620, 0.080, -0.079, 0.066], [0.850, 0.080, -0.076, 0.068],
  [1.050, 0.075, -0.071, 0.067], [1.220, 0.068, -0.065, 0.065], [1.360, 0.060, -0.060, 0.060]];
const INTAKE = [
  [0.400, 0.030, -0.052, 0.036], [0.450, 0.033, -0.056, 0.040], [0.600, 0.036, -0.060, 0.042], [0.800, 0.034, -0.058, 0.040], [1.000, 0.020, -0.045, 0.030], [1.120, 0.003, -0.020, 0.012]];
const CANOPY = [
  [0.200, 0.004, 0.018, 0.024], [0.235, 0.026, 0.018, 0.052], [0.300, 0.040, 0.020, 0.083], [0.380, 0.045, 0.026, 0.100], [0.460, 0.042, 0.036, 0.099], [0.560, 0.029, 0.046, 0.086], [0.660, 0.006, 0.058, 0.068]];

function fuselagePaint() {
  return canvasTexture(2048, 1024, (c, w, h) => bothSides(c, w, h, (c, w, h, text) => {
    c.fillStyle = WHITE;
    c.fillRect(0, 0, w, h);
    c.fillStyle = INK;                                 // belly
    c.beginPath();
    c.moveTo(0, h * 0.62); c.bezierCurveTo(w * 0.2, h * 0.66, w * 0.5, h * 0.80, w, h * 0.70); c.lineTo(w, h); c.lineTo(0, h);
    c.fill();
    c.fillStyle = RED;                                 // from the nose along the side, up to the fin
    c.beginPath();
    c.moveTo(0, 0); c.lineTo(w * 0.085, 0); c.bezierCurveTo(w * 0.15, h * 0.42, w * 0.55, h * 0.56, w * 0.80, 0);
    c.lineTo(w, 0); c.lineTo(w, h * 0.66); c.bezierCurveTo(w * 0.5, h * 0.76, w * 0.2, h * 0.62, 0, h * 0.58);
    c.fill();
    c.fillStyle = "#1c1f25";                           // no glare in front of the canopy
    c.beginPath();
    c.moveTo(w * 0.02, 0); c.lineTo(w * 0.02, h * 0.10); c.lineTo(w * 0.17, h * 0.17); c.lineTo(w * 0.19, 0);
    c.fill();
    c.strokeStyle = "rgba(20,24,32,.30)";              // panels
    c.lineWidth = 2;
    for (const x of [0.10, 0.20, 0.46, 0.60, 0.74, 0.88]) { c.beginPath(); c.moveTo(w * x, 0); c.lineTo(w * x, h); c.stroke(); }
    c.strokeRect(w * 0.49, h * 0.20, w * 0.08, h * 0.12);
    text("TVC 90", w * 0.90, h * 0.36, 58, WHITE);
  }));
}

function wingPaint(top) {
  return canvasTexture(1024, 512, (c, w, h) => {
    c.fillStyle = top ? WHITE : INK;
    c.fillRect(0, 0, w, h);
    if (top) {
      c.fillStyle = RED;
      c.beginPath();
      c.moveTo(0, 0); c.lineTo(w, 0); c.lineTo(w, h * 0.30); c.lineTo(w * 0.30, h * 0.20); c.lineTo(0, h * 0.46);
      c.fill();
      c.fillRect(w * 0.93, 0, w * 0.07, h);
      c.fillStyle = INK;
      c.fillRect(w * 0.905, 0, w * 0.018, h);
    } else {
      c.fillStyle = YELLOW;                            // which side you see tells how it is banked
      c.fillRect(w * 0.40, 0, w * 0.16, h);
      c.fillRect(w * 0.78, 0, w * 0.22, h);
    }
    c.strokeStyle = "rgba(20,24,32,.32)";
    c.lineWidth = 3;
    c.beginPath();
    c.moveTo(0, h * 0.70); c.lineTo(w, h * 0.70);
    c.moveTo(w * 0.50, h * 0.70); c.lineTo(w * 0.50, h);
    c.stroke();
  });
}

function finPaint() {
  return canvasTexture(512, 512, (c, w, h) => {        // x from root to tip, y from front to back
    c.fillStyle = RED;
    c.fillRect(0, 0, w, h);
    c.fillStyle = WHITE;
    c.beginPath();
    c.moveTo(w * 0.52, 0); c.lineTo(w * 0.66, 0); c.lineTo(w * 0.52, h); c.lineTo(w * 0.38, h);
    c.fill();
    c.fillStyle = INK;
    c.fillRect(w * 0.88, 0, w * 0.12, h);
  });
}

// Petals around the jet, narrowing to the back, in a ring that the servos tilt.
function nozzle(m) {
  const group = new THREE.Group();
  group.position.copy(at(1.352, 0, 0));
  const steel = plain("#6d6a68", 0.38, 0.85);
  const burnt = plain("#8a7462", 0.42, 0.8);
  const petals = 14;
  const [length, front, back] = [0.135, 0.0575, 0.0455];
  for (let i = 0; i < petals; i++) {
    const [a0, a1] = [(i + 0.04) / petals * TAU, (i + 0.96) / petals * TAU];
    const rows = Array.from({ length: 7 }, (_, k) => {
      const s = k / 6;
      const r = front + (back - front) * s ** 1.5 + (i % 2 ? 0.0012 : 0);
      return Array.from({ length: 5 }, (_, j) => {
        const a = a0 + (a1 - a0) * j / 4;
        return V(Math.sin(a) * r, Math.cos(a) * r, 0.006 + s * (length - (i % 2 ? 0.004 : 0)));
      });
    });
    mesh(loft(rows), i % 2 ? burnt : steel, null, group);
  }
  mesh(new THREE.TorusGeometry(front + 0.001, 0.0045, 12, 48), m.carbon, V(0, 0, 0.006), group);
  mesh(new THREE.TorusGeometry((front + back) / 2 + 0.0015, 0.0022, 10, 48), m.metal, V(0, 0, 0.075), group);
  // Inside: the dark tube and the cone behind the motor
  mesh(new THREE.CylinderGeometry(back - 0.002, front - 0.004, length, 40, 1, true).rotateX(Math.PI / 2), m.dark, V(0, 0, length / 2 + 0.004), group);
  mesh(new THREE.CircleGeometry(front - 0.003, 40), m.dark, V(0, 0, 0.004), group);
  mesh(new THREE.ConeGeometry(0.019, 0.085, 28).rotateX(Math.PI / 2), m.metal, V(0, 0, 0.045), group);
  return group;
}

export class Jet extends Airframe {
  constructor() {
    super(0.80);
    this.voice = { fan: true, blades: 12 };
    const m = materials();
    const skin = painted({ map: fuselagePaint() });
    const [top, below] = [true, false].map((side) => painted({ map: wingPaint(side) }));
    const [red, fin] = [painted({ color: RED }), painted({ map: finPaint() })];

    this.add(mesh(body(at, FUSELAGE, { corner: 0.86 }), skin));
    // The skin around the hinge of the nozzle, dark inside
    this.add(mesh(new THREE.CylinderGeometry(0.0595, 0.061, 0.030, 48, 1, true).rotateX(Math.PI / 2), m.carbon, at(1.368, 0, 0)));

    this.add(mesh(body(at, CANOPY, { lengthwise: 40 }), m.glass));

    for (const side of [1, -1]) {
      this.add(mesh(body(at, INTAKE, { corner: 0.72, y: side * 0.078, lengthwise: 32 }), red));
      const mouth = this.add(mesh(new THREE.CircleGeometry(1, 40), m.dark, at(0.3985, side * 0.078, -0.008)));
      mouth.scale.set(0.027, 0.041, 1);
      const lip = this.add(mesh(new THREE.TorusGeometry(1, 0.10, 10, 48), m.metal, at(0.401, side * 0.078, -0.008)));
      lip.scale.set(0.0285, 0.0425, 0.03);
    }

    // Wing: 0.33 m^2, quarter chord at the CG. Tips where JSBSim's touch the ground.
    this.ailerons = {};
    for (const [name, side] of [["right", 1], ["left", -1]]) {
      const root = { le: [0.575, 0, -0.022], chord: 0.42, thick: 0.10 };
      const tip = { le: [0.775, side * 0.575, 0], chord: 0.155, thick: 0.08 };
      const hinge = 0.72;
      this.add(mesh(panel(at, root, tip, { c1: hinge }).geometry, [top, below]));
      this.add(mesh(panel(at, root, tip, { c0: hinge, s1: 0.495 }).geometry, [top, below]));
      this.add(mesh(panel(at, root, tip, { c0: hinge, s0: 0.96 }).geometry, [top, below]));
      this.ailerons[name] = this.add(control(at, root, tip, { c0: hinge, s0: 0.50, s1: 0.955 }, [top, below]));
      // Rails at the tips
      this.add(mesh(new THREE.CapsuleGeometry(0.0065, 0.20, 6, 14).rotateX(Math.PI / 2), m.carbon, at(0.845, side * 0.578, 0)));
      // Navigation lights: red left, green right
      const light = new THREE.MeshStandardMaterial({ color: "#111", emissive: side > 0 ? "#19d25a" : "#ff2a22", emissiveIntensity: 2.5 });
      this.add(mesh(new THREE.SphereGeometry(0.006, 12, 8), light, at(0.742, side * 0.579, 0)));
    }

    // Tailplane: each half turns as a whole. 0.07 m^2 on an arm of 0.62 m
    this.elevators = [1, -1].map((side) => this.add(control(at,
      { le: [1.235, side * 0.066, 0.004], chord: 0.215, thick: 0.07 }, { le: [1.385, side * 0.285, 0.004], chord: 0.095, thick: 0.07 },
      { pivot: 0.55 }, [top, below])));

    const finRoot = { le: [1.020, 0, 0.048], chord: 0.345, thick: 0.08 };
    const finTip = { le: [1.270, 0, 0.280], chord: 0.130, thick: 0.07 };
    this.add(mesh(panel(at, finRoot, finTip, { c1: 0.68, vertical: true }).geometry, [fin, fin]));
    this.add(mesh(panel(at, finRoot, finTip, { c0: 0.68, s1: 0.12, vertical: true }).geometry, [fin, fin]));
    this.rudder = this.add(control(at, finRoot, finTip, { c0: 0.68, s0: 0.125, s1: 0.93, vertical: true }, [fin, fin]));
    this.add(mesh(panel(at, finRoot, finTip, { c0: 0.68, s0: 0.935, vertical: true }).geometry, [fin, fin]));
    for (const side of [1, -1]) {                      // strakes under the tail
      const strake = this.add(mesh(panel(at, { le: [1.06, 0, 0], chord: 0.20, thick: 0.03 }, { le: [1.13, 0, -0.052], chord: 0.11, thick: 0.03 },
        { vertical: true }).geometry, [red, red], at(0.75, side * 0.042, -0.052)));
      strake.rotation.z = side * 0.55;
    }

    this.nozzle = this.add(nozzle(m));

    // Gear: contact points from the model's <ground_reactions>
    const radius = 0.030;
    this.noseLeg = new THREE.Group();
    this.noseLeg.position.copy(at(0.32, 0, -0.070));
    const front = wheel(V(0, radius - 0.090, 0), radius * 0.85, 0.016, m);
    front.position.y = -0.090 + radius * 0.85;
    this.noseLeg.add(rod(V(0, 0.01, 0), V(0, -0.040, 0), 0.0052, m.metal), front);
    for (const x of [-0.012, 0.012]) this.noseLeg.add(rod(V(x, -0.038, 0), V(x, -0.066, 0), 0.0025, m.metal));
    mesh(box(0.026, 0.004, 0.012), m.metal, V(0, -0.038, 0), this.noseLeg);
    this.add(this.noseLeg);
    this.wheels.push(front);
    for (const side of [1, -1]) {
      const axle = at(0.83, side * 0.22, -0.16 + radius);
      this.add(rod(at(0.83, side * 0.205, -0.020), at(0.83, side * 0.205, -0.075), 0.0062, m.metal));
      this.add(rod(at(0.83, side * 0.205, -0.072), at(0.845, side * 0.205, -0.125), 0.0042, m.metal));
      this.add(rod(at(0.845, side * 0.203, -0.128), axle, 0.0035, m.metal));
      this.wheels.push(this.add(wheel(axle, radius, 0.019, m)));
      const door = this.add(mesh(box(0.0025, 0.058, 0.070), red, at(0.835, side * 0.192, -0.058)));
      door.rotation.z = side * 0.06;
    }
    this.finish();
  }

  update(state, dt) {
    super.update(state, dt);
    const [left, right, elevator, rudder] = state.surf;
    this.ailerons.left.userData.deflect(left);
    this.ailerons.right.userData.deflect(right);
    for (const half of this.elevators) half.userData.deflect(elevator);
    this.rudder.userData.deflect(rudder);
    this.noseLeg.rotation.y = rudder;                  // linked to the rudder, 25 deg each way
    const [pitch, yaw] = state.nozzle ?? [0, 0];
    this.nozzle.rotation.set(pitch, -yaw, 0);
  }
}
