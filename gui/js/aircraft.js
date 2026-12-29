// The drawing of each aircraft that the simulator flies.
import { Jet } from "./jet.js";
import { Aerobat, Bush, Shockflyer } from "./planes.js";

const DRAWINGS = {
  wingflight_edf_jet: Jet, wingflight_3d_2m: Aerobat, wingflight_stol_1m6: Bush, wingflight_4d_shock: Shockflyer,
};

export function drawAircraft({ aircraft, span }) {
  const Drawing = DRAWINGS[aircraft];
  if (Drawing) return new Drawing();
  // Others, which only jsbsim_bridge.py flies, borrow the aerobatic plane at their span.
  const borrowed = new Aerobat();
  borrowed.object.scale.setScalar(span / 2);
  borrowed.radius *= span / 2;
  return borrowed;
}
