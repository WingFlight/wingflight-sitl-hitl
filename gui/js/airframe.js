// What the aircraft drawings share: skins and flying surfaces built from a few dimensions,
// wheels, struts, a propeller, and the placing of the whole aircraft in the world.
//
// Dimensions are the JSBSim models' own (models/jsbsim/aircraft): x aft, y right, z up, in
// metres. axes(cg) turns them into three.js model axes with the origin at the centre of
// gravity: nose along -Z, right wing along +X, up +Y.
import * as THREE from "three";
import { RotorDisk } from "./rotor.js";
import { V, canvasTexture, loft, mesh } from "./shapes.js";

const TAU = 2 * Math.PI;

export const axes = (cg) => (x, y, z) => V(y, z, x - cg);

export const painted = (options) => new THREE.MeshPhysicalMaterial({
  roughness: 0.34, clearcoat: 0.8, clearcoatRoughness: 0.12, side: THREE.DoubleSide, ...options,
});
export const plain = (color, roughness = 0.6, metalness = 0) =>
  new THREE.MeshStandardMaterial({ color, roughness, metalness, side: THREE.DoubleSide });

export const materials = () => ({
  rubber: plain("#1b1c1f", 0.85), metal: plain("#c3c8cd", 0.32, 0.8), carbon: plain("#26282c", 0.45),
  dark: plain("#101215", 0.9),
  glass: new THREE.MeshPhysicalMaterial({ color: "#101f30", roughness: 0.06, metalness: 0.2, clearcoat: 1, clearcoatRoughness: 0.03, side: THREE.DoubleSide }),
});

// Smooth through column k of rows that begin with their x.
export function curve(rows, k) {
  const slope = (i) => {
    const [a, b] = [rows[Math.max(0, i - 1)], rows[Math.min(rows.length - 1, i + 1)]];
    return (b[k] - a[k]) / (b[0] - a[0]);
  };
  return (x) => {
    const beyond = rows.findIndex((r) => r[0] >= x);
    const i = beyond < 0 ? rows.length - 1 : Math.max(1, beyond);
    const [p, q] = [rows[i - 1], rows[i]];
    const h = q[0] - p[0];
    const t = Math.min(1, Math.max(0, (x - p[0]) / h));
    return (2 * t ** 3 - 3 * t ** 2 + 1) * p[k] + (t ** 3 - 2 * t ** 2 + t) * h * slope(i - 1)
      + (3 * t ** 2 - 2 * t ** 3) * q[k] + (t ** 3 - t ** 2) * h * slope(i);
  };
}

// A body over sections [x, half width, bottom z, top z]. corner: 1 an ellipse, less is boxier.
// Its texture: canvas x from nose to tail, canvas y once around: 0 the spine, a quarter the
// right side, half the belly.
export function body(at, rows, { corner = 1, lengthwise = 60, around = 48, y = 0 } = {}) {
  const [width, bottom, top] = [1, 2, 3].map((k) => curve(rows, k));
  const [front, length] = [rows[0][0], rows.at(-1)[0] - rows[0][0]];
  const round = (v) => Math.sign(v) * Math.abs(v) ** corner;
  const geometry = loft(Array.from({ length: lengthwise + 1 }, (_, r) => {
    const x = front + (r / lengthwise) ** 1.3 * length;       // finer at the nose
    const [b, t] = [bottom(x), top(x)];
    return Array.from({ length: around + 1 }, (_, i) => {
      const a = i / around * TAU;
      return at(x, y + round(Math.sin(a)) * width(x), (b + t) / 2 + round(Math.cos(a)) * (t - b) / 2);
    });
  }));
  const uv = geometry.attributes.uv;
  for (let i = 0; i < uv.count; i++) uv.setXY(i, (1 - (1 - uv.getY(i)) ) ** 1.3, 1 - uv.getX(i));
  return geometry;
}

// Draws on both sides of a body's texture: draw(c) works in a frame with x aft and y down from
// the spine, in canvas pixels; text(...) reads the right way round on either side.
export function bothSides(c, w, h, draw) {
  for (const side of [1, -1]) {
    c.save();
    if (side < 0) { c.translate(0, h); c.scale(1, -1); }
    draw(c, w, h / 2, (string, x, y, size, color, weight = "bold") => {
      c.save();
      c.translate(x, y);
      if (side > 0) c.scale(-1, 1);
      c.fillStyle = color;
      c.font = `${weight} ${size}px Bahnschrift, "Segoe UI", sans-serif`;
      c.textAlign = "center";
      c.textBaseline = "middle";
      c.fillText(string, 0, 0);
      c.restore();
    });
    c.restore();
  }
}

// Half thickness of a NACA 00xx section at chord fraction c, for a thickness of 1.
const halfThickness = (c) =>
  5 * (0.2969 * Math.sqrt(c) - 0.126 * c - 0.3516 * c ** 2 + 0.2843 * c ** 3 - 0.1036 * c ** 4);

// Part of a tapered flying surface between chord fractions c0 and c1 and span fractions s0 and
// s1. root/tip: { le: [x, y, z], chord, thick }. Its texture: canvas x from root to tip, y from
// leading to trailing edge; material 0 on top, 1 below.
export function panel(at, root, tip, { s0 = 0, s1 = 1, c0 = 0, c1 = 1, vertical = false, flat = false }) {
  const mix = (a, b, s) => a + (b - a) * s;
  const section = flat ? (c) => 0.5 * Math.min(1, 12 * c, 12 * (1 - c)) : halfThickness;
  const point = (s, c, side) => {
    const chord = mix(root.chord, tip.chord, s);
    const t = side * chord * mix(root.thick, tip.thick, s) * section(c);
    const [x, y, z] = root.le.map((v, i) => mix(v, tip.le[i], s));
    return vertical ? at(x + c * chord, y + t, z) : at(x + c * chord, y, z + t);
  };
  const chordwise = 16;
  const chords = Array.from({ length: chordwise + 1 }, (_, i) => {
    const k = i / chordwise;
    return c0 + (c1 - c0) * (c0 === 0 ? k * k : k);   // finer at the round leading edge
  });
  const position = [];
  const uv = [];
  const index = [];
  const groups = [];
  const sheet = (rows, material) => {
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
  return { geometry, line: (c) => [s0, s1].map((s) => point(s, c, 0)) };
}

// A movable surface: turns about the line at its front edge, or at chord fraction `pivot`.
// deflect(angle): + is the trailing edge down, on a vertical one to the left (as in the state).
export function control(at, root, tip, part, skins) {
  const { geometry, line } = panel(at, root, tip, part);
  const [a, b] = line(part.pivot ?? part.c0);
  geometry.translate(-a.x, -a.y, -a.z);
  const m = new THREE.Mesh(geometry, skins);
  m.position.copy(a);
  const axis = b.clone().sub(a).normalize();
  if ((part.vertical ? axis.y : axis.x) < 0) axis.negate();
  m.userData.deflect = (angle) => m.quaternion.setFromAxisAngle(axis, part.vertical ? -angle : angle);
  return m;
}

export function rod(from, to, radius, material, flat = 1) {
  const m = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, from.distanceTo(to), 12), material);
  m.position.copy(from).lerp(to, 0.5);
  m.quaternion.setFromUnitVectors(V(0, 1, 0), to.clone().sub(from).normalize());
  m.scale.x = flat;
  return m;
}

// A tyre with its rim. spin: turned by the rolling.
export function wheel(center, radius, width, { rubber, metal }) {
  const group = new THREE.Group();
  const tyre = new THREE.TorusGeometry(radius - width / 2, width / 2, 14, 32).rotateY(Math.PI / 2);
  mesh(tyre, rubber, null, group);
  mesh(new THREE.CylinderGeometry(radius - width * 0.75, radius - width * 0.75, width * 0.5, 24).rotateZ(Math.PI / 2), metal, null, group);
  for (let i = 0; i < 5; i++) {            // holes: they show it turning
    const a = i / 5 * TAU;
    const r = (radius - width) * 0.6;
    mesh(new THREE.CylinderGeometry(r * 0.3, r * 0.3, width * 0.56, 10).rotateZ(Math.PI / 2), rubber, V(0, Math.cos(a) * r, Math.sin(a) * r), group);
  }
  group.position.copy(center);
  group.userData.radius = radius;
  return group;
}

// A two-blade propeller that turns clockwise seen from behind.
export class Propeller {
  constructor(position, radius, chord, { spinner, blade }) {
    this.object = new THREE.Group();
    this.object.position.copy(position);
    // The disk of rotor.js turns about +y, its blade along -z towards +x: laid forward.
    const plane = new THREE.Group();
    plane.rotation.x = -Math.PI / 2;
    this.object.add(plane);
    const paint = canvasTexture(8, 256, (c, w, h) => {          // canvas top = the tip
      c.fillStyle = "#1c1d21";
      c.fillRect(0, 0, w, h);
      c.fillStyle = "#f4c21f";
      c.fillRect(0, 0, w, h * 0.09);
    });
    this.disk = new RotorDisk({ radius, root: radius * 0.16, chord }, 2, paint);
    plane.add(this.disk.mesh);
    this.blades = new THREE.Group();
    const steps = 14;
    for (const side of [1, -1]) {                               // twisted, widest at 40 %
      const rows = Array.from({ length: steps + 1 }, (_, i) => {
        const s = i / steps;
        const r = radius * (0.05 + 0.95 * s);
        const c = chord * 1.15 * (0.42 + 1.55 * s - 1.55 * s * s) * (s > 0.97 ? 0.6 : 1);
        const twist = Math.atan2(0.17 * radius, r);
        return [-0.5, -0.2, 0.2, 0.5, 0.2, -0.2, -0.5].map((k, j) => {
          const up = (j > 0 && j < 3 ? 1 : j > 3 && j < 6 ? -1 : 0) * 0.055 * c;
          return V(side * r, side * (k * c * Math.cos(twist) - up * Math.sin(twist)), k * c * Math.sin(twist) + up * Math.cos(twist));
        });
      });
      mesh(loft(rows), blade, null, this.blades);
    }
    this.object.add(this.blades);
    if (spinner) {
      const points = [[0, -2.0], [0.35, -1.8], [0.66, -1.2], [0.9, -0.5], [1, 0], [1, 0.12]].map(([r, z]) => new THREE.Vector2(r * spinner.radius, z * spinner.radius));
      mesh(new THREE.LatheGeometry(points, 32).rotateX(Math.PI / 2), spinner.material, null, this.object);
    }
    this.angle = 0;
  }

  update(rpm, dt) {
    this.angle += rpm / 60 * TAU * dt;
    const still = this.disk.update(Math.abs(rpm), this.angle);
    this.blades.visible = still > 0.02;
    this.blades.rotation.z = -this.angle;
  }
}

export class Airframe {
  // radius: of a ball around the centre of gravity that holds the whole aircraft.
  constructor(radius) {
    this.object = new THREE.Group();
    this.radius = radius;
    this.rotorDisks = [];
    this.wheels = [];
    this.turn = new THREE.Quaternion();
  }

  add(...objects) {
    this.object.add(...objects);
    return objects[0];
  }

  // After the last part.
  finish() {
    this.object.traverse((o) => {
      if (o.isMesh && !o.material.transparent) o.castShadow = o.receiveShadow = true;
    });
  }

  place(state) {
    const [along, right, up] = state.pos;
    this.object.position.set(right, up, -along);
    // Body axes (forward, right, down) over the field's (along, right, down) in three.js axes.
    const set = (target, [w, x, y, z]) => target.set(y, -z, -x, w);
    set(this.object.quaternion, state.qFrom ?? state.q);
    if (state.qFrom) this.object.quaternion.slerp(set(this.turn, state.qTo), state.mix);
  }

  update(state, dt) {
    this.place(state);
    if (state.wheels) this.rolling = Math.hypot(state.vel[0], state.vel[1]);
    else this.rolling = (this.rolling ?? 0) * Math.exp(-dt * 0.8);        // in the air they run down
    for (const w of this.wheels) w.rotation.x -= this.rolling / w.userData.radius * dt;
  }

  dispose() {
    const textures = new Set();
    this.object.traverse((o) => {
      o.geometry?.dispose();
      for (const m of o.material ? [o.material].flat() : []) {
        if (m.map) textures.add(m.map);
        m.dispose();
      }
    });
    for (const t of textures) t.dispose();
  }
}
