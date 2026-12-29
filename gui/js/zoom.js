// How far to zoom in on an aircraft at `distance` metres: a horizontal field of
// view in degrees. The same law as sitl/flightgear/autozoom.xml, but from nearer on for a
// smaller aircraft.
//
// Up close it is the normal 55 deg view. Further out the view narrows, but more
// slowly than the aircraft shrinks, so it still gets smaller with distance - an
// RC pilot needs that cue.

export const NORMAL_FOV_DEG = 55;
const NEAR_SPANS = 12.5;       // 25 m for a span of 2 m
const EXPONENT = 0.7;
const MIN_FOV_DEG = 12;

export function autoZoomFov(distance, span = 2) {
  const near = NEAR_SPANS * span;
  if (distance <= near) return NORMAL_FOV_DEG;
  return Math.max(MIN_FOV_DEG, NORMAL_FOV_DEG * (near / distance) ** EXPONENT);
}
