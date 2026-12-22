import * as THREE from "three";
import { NORMAL_FOV_DEG, autoZoomFov } from "./zoom.js";

const EYE_HEIGHT_M = 1.7;
const DEG = Math.PI / 180;

// The RC pilot's eye (fixed on the field, turning after the aircraft) and a
// chase camera that follows the flight path.
export class Cameras {
  constructor(pilot) {
    this.camera = new THREE.PerspectiveCamera(40, 1, 0.1, 9000);
    this.pilotEye = new THREE.Vector3(pilot.side, EYE_HEIGHT_M, -pilot.along);
    this.mode = "pilot";
    this.autoZoom = true;
    this.fov = NORMAL_FOV_DEG;
    this.heading = new THREE.Vector3(0, 0, -1);
    this.snap = true;
  }

  toggleMode() {
    this.mode = this.mode === "pilot" ? "chase" : "pilot";
    this.snap = true;
  }

  // position, velocity: THREE.Vector3 in world axes.
  update(position, velocity, dt) {
    let fov = NORMAL_FOV_DEG;
    if (this.mode === "pilot") {
      this.camera.position.copy(this.pilotEye);
      if (this.autoZoom) fov = autoZoomFov(position.distanceTo(this.pilotEye));
      this.camera.lookAt(position);
    } else {
      // Behind the flight path rather than the tail: in a hover or a tumble the
      // tail points anywhere, and the view should not.
      const flat = new THREE.Vector3(velocity.x, 0, velocity.z);
      if (flat.length() > 3) {
        const blend = this.snap ? 1 : 1 - Math.exp(-dt * 2.5);
        this.heading.lerp(flat.normalize(), blend);
        if (this.heading.lengthSq() < 0.01) this.heading.copy(flat);
        this.heading.normalize();
      }
      this.camera.position.copy(position).addScaledVector(this.heading, -5);
      this.camera.position.y = Math.max(0.4, position.y + 1.4);
      this.camera.lookAt(position.x, position.y + 0.3, position.z);
    }
    this.fov = this.snap ? fov : this.fov + (fov - this.fov) * (1 - Math.exp(-dt * 2));
    this.snap = false;
    // three.js wants the vertical field of view.
    this.camera.fov = 2 * Math.atan(Math.tan(this.fov * DEG / 2) / this.camera.aspect) / DEG;
    this.camera.updateProjectionMatrix();
  }

  resize(width, height) {
    this.camera.aspect = width / height;
  }
}
