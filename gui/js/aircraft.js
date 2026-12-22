// The 2 m 3D aerobatic plane, built in code from the geometry of
// models/jsbsim/aircraft/wingflight_3d_2m: span, chords, tail arm, wheel
// contact points and prop diameter are that model's, so what touches the ground
// on screen is what touches it in JSBSim.
//
// Dimensions are JSBSim structural ones: x aft from the spinner, y right, z up,
// in metres. at() turns them into three.js model axes with the origin at the
// centre of gravity: nose along -Z, right wing along +X, up +Y.
import * as THREE from "three";

const CG_X = 0.60;
const SPAN_M = 2.0;
const at = (x, y, z) => new THREE.Vector3(y, z, x - CG_X);

const RED = "#d4212b";
const WHITE = "#f7f7f4";
const NAVY = "#14254d";
const YELLOW = "#ffc91f";

function canvasTexture(width, height, draw) {
  const canvas = document.createElement("canvas");
  canvas.width = width;
  canvas.height = height;
  draw(canvas.getContext("2d"), width, height);
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = 8;
  return texture;
}

const skin = (options) => new THREE.MeshStandardMaterial({
  roughness: 0.38, metalness: 0, side: THREE.DoubleSide, ...options,
});

// Canvas x runs root to tip, y leading to trailing edge. Top and bottom are as
// different as possible: which side you see is what tells an RC pilot how the
// aircraft is banked.
function topScheme(c, w, h) {
  c.fillStyle = WHITE;
  c.fillRect(0, 0, w, h);
  c.fillStyle = RED;
  for (let i = 0; i < 4; i++) {
    const a = 0.42 + i * 0.16;
    c.beginPath();
    c.moveTo(w * (a - 0.25), h);
    c.lineTo(w * a, 0);
    c.lineTo(w * (a + 0.09), 0);
    c.lineTo(w * (a - 0.06), h);
    c.fill();
  }
  c.fillRect(w * 0.93, 0, w, h);
  c.fillStyle = NAVY;
  c.fillRect(0, 0, w, h * 0.045);
}

function bottomScheme(c, w, h) {
  c.fillStyle = NAVY;
  c.fillRect(0, 0, w, h);
  c.fillStyle = YELLOW;
  c.fillRect(w * 0.42, 0, w * 0.17, h);
  c.fillRect(w * 0.76, 0, w * 0.17, h);
}

function finScheme(c, w, h) {
  c.fillStyle = RED;
  c.fillRect(0, 0, w, h);
  c.fillStyle = WHITE;
  c.fillRect(w * 0.55, 0, w * 0.14, h);
  c.fillRect(w * 0.76, 0, w * 0.06, h);
}

// Half thickness of a NACA 00xx section at chord fraction c, for a thickness of 1.
const halfThickness = (c) =>
  5 * (0.2969 * Math.sqrt(c) - 0.126 * c - 0.3516 * c ** 2 + 0.2843 * c ** 3 - 0.1036 * c ** 4);

// Part of a tapered flying surface between chord fractions c0 and c1 and span
// fractions s0 and s1. root/tip: { le: [x, y, z], chord, thick }.
function panel(root, tip, { s0 = 0, s1 = 1, c0 = 0, c1 = 1, vertical = false }) {
  const mix = (a, b, s) => a + (b - a) * s;
  const point = (s, c, side) => {
    const chord = mix(root.chord, tip.chord, s);
    const t = side * chord * mix(root.thick, tip.thick, s) * halfThickness(c);
    const [x, y, z] = root.le.map((v, i) => mix(v, tip.le[i], s));
    return vertical ? at(x + c * chord, y + t, z) : at(x + c * chord, y, z + t);
  };
  const chordwise = 12;
  const chords = Array.from({ length: chordwise + 1 }, (_, i) => {
    const k = i / chordwise;
    return c0 + (c1 - c0) * (c0 === 0 ? k * k : k);   // finer at the round leading edge
  });
  const position = [];
  const uv = [];
  const index = [];
  const groups = [];

  const sheet = (rows, material) => {   // rows of { p, u, v }
    const base = position.length / 3;
    const first = index.length;
    for (const row of rows) for (const { p, u, v } of row) { position.push(p.x, p.y, p.z); uv.push(u, 1 - v); }
    const n = rows[0].length;
    for (let r = 0; r + 1 < rows.length; r++) {
      for (let i = 0; i + 1 < n; i++) {
        const a = base + r * n + i;
        index.push(a, a + 1, a + n, a + 1, a + n + 1, a + n);
      }
    }
    groups.push({ start: first, count: index.length - first, material });
  };
  const vertex = (s, c, side) => ({ p: point(s, c, side), u: s, v: c });

  const spans = [s0, (s0 + s1) / 2, s1];
  sheet(spans.map((s) => chords.map((c) => vertex(s, c, 1))), 0);
  sheet(spans.map((s) => chords.map((c) => vertex(s, c, -1))), 1);
  for (const s of [s0, s1]) sheet([1, -1].map((side) => chords.map((c) => vertex(s, c, side))), 0);
  for (const c of [c0, c1]) sheet([1, -1].map((side) => spans.map((s) => vertex(s, c, side))), 0);

  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(position, 3));
  geometry.setAttribute("uv", new THREE.Float32BufferAttribute(uv, 2));
  geometry.setIndex(index);
  for (const g of groups) geometry.addGroup(g.start, g.count, g.material);
  geometry.computeVertexNormals();
  return { geometry, hinge: [s0, s1].map((s) => point(s, c0, 0)) };
}

// A movable surface: its own object, turning about the line through its front edge.
function control(root, tip, part, materials) {
  const { geometry, hinge: [a, b] } = panel(root, tip, part);
  geometry.translate(-a.x, -a.y, -a.z);
  const mesh = new THREE.Mesh(geometry, materials);
  mesh.position.copy(a);
  const axis = b.clone().sub(a).normalize();
  if ((part.vertical ? axis.y : axis.x) < 0) axis.negate();
  mesh.userData.deflect = (angle) => mesh.quaternion.setFromAxisAngle(axis, angle);
  return mesh;
}

// Rounded-box cross sections along the fuselage: [x, half width, bottom z, top z].
const FUSELAGE = [
  [0.055, 0.060, -0.060, 0.060], [0.075, 0.090, -0.090, 0.085], [0.14, 0.112, -0.118, 0.105],
  [0.30, 0.118, -0.135, 0.118], [0.48, 0.115, -0.140, 0.125], [0.75, 0.108, -0.135, 0.120],
  [1.00, 0.092, -0.118, 0.108], [1.25, 0.070, -0.095, 0.088], [1.50, 0.045, -0.070, 0.066],
  [1.72, 0.014, -0.048, 0.045],
];

function fuselageGeometry() {
  const around = 28;
  const position = [];
  const uv = [];
  const index = [];
  for (const [x, w, bottom, top] of FUSELAGE) {
    for (let i = 0; i <= around; i++) {
      const a = i / around * 2 * Math.PI;    // 0 = top, clockwise from behind
      const round = (v) => Math.sign(v) * Math.abs(v) ** 0.72;
      const z = (top + bottom) / 2 + round(Math.cos(a)) * (top - bottom) / 2;
      const p = at(x, round(Math.sin(a)) * w, z);
      position.push(p.x, p.y, p.z);
      uv.push((x - FUSELAGE[0][0]) / (FUSELAGE.at(-1)[0] - FUSELAGE[0][0]), (Math.cos(a) + 1) / 2);
    }
  }
  const n = around + 1;
  for (let r = 0; r + 1 < FUSELAGE.length; r++) {
    for (let i = 0; i < around; i++) {
      const a = r * n + i;
      index.push(a, a + n, a + 1, a + 1, a + n, a + n + 1);
    }
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(position, 3));
  geometry.setAttribute("uv", new THREE.Float32BufferAttribute(uv, 2));
  geometry.setIndex(index);
  geometry.computeVertexNormals();
  return geometry;
}

// v runs from the belly (canvas bottom) to the spine (canvas top).
function fuselageScheme(c, w, h) {
  c.fillStyle = WHITE;
  c.fillRect(0, 0, w, h);
  c.fillStyle = NAVY;
  c.fillRect(0, h * 0.72, w, h);
  c.fillStyle = RED;
  c.beginPath();
  c.moveTo(0, 0);
  c.lineTo(w * 0.16, 0);
  c.quadraticCurveTo(w * 0.3, h * 0.45, w, h * 0.52);
  c.lineTo(w, h * 0.7);
  c.lineTo(0, h * 0.7);
  c.fill();
}

function rod(from, to, radius, material) {
  const length = from.distanceTo(to);
  const mesh = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, length, 8), material);
  mesh.position.copy(from).lerp(to, 0.5);
  mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), to.clone().sub(from).normalize());
  return mesh;
}

function wheel(center, radius, width, materials) {
  const group = new THREE.Group();
  for (const [r, w, material] of [[radius, width, materials.rubber], [radius * 0.5, width * 1.1, materials.metal]]) {
    const mesh = new THREE.Mesh(new THREE.CylinderGeometry(r, r, w, 20), material);
    mesh.rotation.z = Math.PI / 2;
    group.add(mesh);
  }
  group.position.copy(center);
  return group;
}

function propeller(materials) {
  const group = new THREE.Group();
  group.position.copy(at(0.0, 0, 0));
  const spinner = new THREE.Mesh(new THREE.SphereGeometry(0.052, 20, 14), materials.spinner);
  spinner.scale.z = 1.5;
  group.add(spinner);
  const blades = new THREE.Group();
  for (const side of [1, -1]) {
    const blade = new THREE.Mesh(new THREE.BoxGeometry(0.235, 0.034, 0.006), materials.rubber);
    blade.position.x = side * 0.16;
    blade.rotation.x = side * 0.35;
    blades.add(blade);
  }
  group.add(blades);
  const blur = new THREE.Mesh(
    new THREE.CircleGeometry(0.2794, 48),    // 22 in propeller
    new THREE.MeshBasicMaterial({
      transparent: true, depthWrite: false, side: THREE.DoubleSide, opacity: 0,
      map: canvasTexture(256, 256, (c) => {
        const g = c.createRadialGradient(128, 128, 20, 128, 128, 128);
        g.addColorStop(0, "rgba(30,30,34,.55)");
        g.addColorStop(0.9, "rgba(60,60,66,.32)");
        g.addColorStop(0.92, "rgba(255,214,90,.6)");
        g.addColorStop(1, "rgba(255,214,90,.6)");
        c.fillStyle = g;
        c.fillRect(0, 0, 256, 256);
      }),
    }));
  group.add(blur);
  return { group, blades, blur };
}

export class Aircraft {
  constructor(spanM) {
    this.object = new THREE.Group();
    // Other aircraft have no model of their own yet and borrow this one, at their span.
    this.object.scale.setScalar(spanM / SPAN_M);
    this.build();
    this.object.traverse((o) => {
      if (o.isMesh && !o.material.transparent) o.castShadow = o.receiveShadow = true;
    });
  }

  build() {
    const top = skin({ map: canvasTexture(1024, 512, topScheme) });
    const bottom = skin({ map: canvasTexture(1024, 512, bottomScheme) });
    const fin = skin({ map: canvasTexture(512, 256, finScheme) });
    const plain = {
      rubber: skin({ color: "#1b1c1f", roughness: 0.8 }),
      metal: skin({ color: "#c8ccd0", roughness: 0.3, metalness: 0.7 }),
      spinner: skin({ color: YELLOW, roughness: 0.25 }),
      carbon: skin({ color: "#2a2c30", roughness: 0.5 }),
      glass: skin({ color: "#0d1b2c", roughness: 0.08, metalness: 0.4 }),
    };
    const add = (mesh) => { this.object.add(mesh); return mesh; };

    add(new THREE.Mesh(fuselageGeometry(), skin({ map: canvasTexture(1024, 256, fuselageScheme) })));
    const cowlFace = add(new THREE.Mesh(new THREE.CircleGeometry(0.066, 24), plain.carbon));
    cowlFace.position.copy(at(0.06, 0, 0));
    const canopy = add(new THREE.Mesh(new THREE.SphereGeometry(1, 28, 18), plain.glass));
    canopy.scale.set(0.075, 0.085, 0.27);
    canopy.position.copy(at(0.80, 0, 0.108));

    // Wing: 2.0 m span, 0.95 m^2, quarter chord at the CG.
    this.ailerons = {};
    for (const [name, side] of [["right", 1], ["left", -1]]) {
      const root = { le: [0.455, 0, -0.01], chord: 0.58, thick: 0.14 };
      const tip = { le: [0.515, side * SPAN_M / 2, 0], chord: 0.37, thick: 0.12 };
      const hinge = 0.70;
      add(new THREE.Mesh(panel(root, tip, { c1: hinge }).geometry, [top, bottom]));
      add(new THREE.Mesh(panel(root, tip, { c0: hinge, s1: 0.14 }).geometry, [top, bottom]));
      this.ailerons[name] = add(control(root, tip, { c0: hinge, s0: 0.145, s1: 1 }, [top, bottom]));
    }

    // Horizontal tail: 0.22 m^2, 0.95 m behind the CG.
    this.elevators = [];
    for (const side of [1, -1]) {
      const root = { le: [1.455, 0, 0.01], chord: 0.33, thick: 0.08 };
      const tip = { le: [1.525, side * 0.40, 0.01], chord: 0.22, thick: 0.08 };
      add(new THREE.Mesh(panel(root, tip, { c1: 0.5 }).geometry, [top, bottom]));
      this.elevators.push(add(control(root, tip, { c0: 0.5, s0: 0.09 }, [top, bottom])));
    }

    // Fin and rudder; the fin top is JSBSim's FIN_TOP contact (1.85, 0, 0.30).
    const finRoot = { le: [1.42, 0, -0.07], chord: 0.50, thick: 0.07 };
    const finTip = { le: [1.63, 0, 0.30], chord: 0.24, thick: 0.07 };
    add(new THREE.Mesh(panel(finRoot, finTip, { c1: 0.52, vertical: true }).geometry, [fin, fin]));
    this.rudder = add(control(finRoot, finTip, { c0: 0.52, vertical: true }, [fin, fin]));

    // Gear: contact points from the model's <ground_reactions>.
    for (const side of [1, -1]) {
      const axle = at(0.45, side * 0.20, -0.225);
      add(rod(at(0.45, side * 0.06, -0.12), axle, 0.009, plain.carbon));
      add(wheel(axle, 0.055, 0.028, plain));
    }
    this.tailWheel = add(wheel(at(1.75, 0, -0.082), 0.018, 0.012, plain));
    add(rod(at(1.70, 0, -0.045), at(1.75, 0, -0.082), 0.004, plain.carbon));

    this.prop = propeller(plain);
    add(this.prop.group);
  }

  static orientation([roll, pitch, yaw], target) {
    // Aerospace yaw-pitch-roll about down, right and forward, in three.js axes.
    const q = new THREE.Quaternion();
    target.setFromAxisAngle(new THREE.Vector3(0, -1, 0), yaw);
    target.multiply(q.setFromAxisAngle(new THREE.Vector3(1, 0, 0), pitch));
    return target.multiply(q.setFromAxisAngle(new THREE.Vector3(0, 0, -1), roll));
  }

  update(state, dt) {
    const [along, right, up] = state.pos;
    this.object.position.set(right, up, -along);
    Aircraft.orientation(state.attFrom ?? state.att, this.object.quaternion);
    if (state.attFrom) {
      this.object.quaternion.slerp(Aircraft.orientation(state.attTo, new THREE.Quaternion()), state.attMix);
    }

    const [left, rightAileron, elevator, rudder] = state.surf;
    this.ailerons.left.userData.deflect(left);
    this.ailerons.right.userData.deflect(rightAileron);
    for (const half of this.elevators) half.userData.deflect(elevator);
    this.rudder.userData.deflect(-rudder);
    this.tailWheel.rotation.y = -rudder * 0.45;    // 20 deg at full rudder

    // Clockwise seen from behind. Beyond about 700 rpm the eye sees a disc.
    this.prop.blades.rotation.z -= Math.min(Math.abs(state.rpm), 1400) / 60 * 2 * Math.PI * dt;
    const blur = Math.min(1, Math.max(0, (Math.abs(state.rpm) - 300) / 900));
    this.prop.blur.material.opacity = blur * 0.75;
    this.prop.blades.visible = blur < 0.8;
  }
}
