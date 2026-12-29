"""What the flight simulator's page (gui/) is told about the aircraft: fly.py and
jsbsim_bridge.py --gui send the same picture of the model. The web server is gui_server.py."""
import math

import jsbsim_bridge as jb

FT_TO_M = 0.3048


class FieldFrame:
    """Turns JSBSim's position and heading into the GUI's flying field: metres
    along the start heading and to its right, from the start point.

    Flat-earth, which is exact enough at the distances an RC model is visible.
    """

    def __init__(self, lat_deg, lon_deg, heading_deg):
        self.lat_deg = lat_deg
        self.lon_deg = lon_deg
        self.heading = math.radians(heading_deg)
        self.cos = math.cos(self.heading)
        self.sin = math.sin(self.heading)
        # WGS-84 radii of curvature at the start point.
        a, e2 = 6378137.0, 6.69437999014e-3
        lat = math.radians(lat_deg)
        w = math.sqrt(1.0 - e2 * math.sin(lat) ** 2)
        self.m_per_rad_north = a * (1.0 - e2) / w ** 3
        self.m_per_rad_east = a / w * math.cos(lat)

    def rotate(self, north, east):
        """A north/east vector as (along, right)."""
        return north * self.cos + east * self.sin, east * self.cos - north * self.sin

    def position(self, lat_deg, lon_deg):
        return self.rotate(math.radians(lat_deg - self.lat_deg) * self.m_per_rad_north,
                           math.radians(lon_deg - self.lon_deg) * self.m_per_rad_east)


def model_config(aircraft, fdm):
    """What the page needs to draw the aircraft and does not change during a flight."""
    return {
        "aircraft": aircraft,
        "span": round(fdm.get_property_value("metrics/bw-ft") * FT_TO_M, 3),
        "cells": jb.profile(aircraft, "cells"),
        "rpmRef": jb.profile(aircraft, "rpm_ref"),
        "bidir": jb.profile(aircraft, "bidir"),
        "windLevels": list(jb.WIND_LEVELS),
    }


def model_state(fdm, frame, environment, throttle, cfg):
    """The aircraft as it is now, for the page. Rounded: JSON digits cost more than they add.
    cfg: jsbsim_bridge.parse_args()."""
    get = fdm.get_property_value
    along, right = frame.position(get("position/lat-geod-deg"), get("position/long-gc-deg"))
    v_along, v_right = frame.rotate(get("velocities/v-north-fps"), get("velocities/v-east-fps"))
    w_along, w_right = frame.rotate(get("atmosphere/wind-north-fps"), get("atmosphere/wind-east-fps"))
    roll, pitch, yaw = get("attitude/phi-rad"), get("attitude/theta-rad"), get("attitude/psi-rad") - frame.heading
    battery = environment.battery
    height = round(get("position/h-agl-ft") * FT_TO_M, 4)
    state = {
        # Along the runway, right of it, up from the ground (CG height).
        "pos": [round(along, 4), round(right, 4), height],
        "vel": [round(v_along * FT_TO_M, 3), round(v_right * FT_TO_M, 3),
                round(-get("velocities/v-down-fps") * FT_TO_M, 3)],
        # Body axes (forward, right, down) -> along, right, down; and as roll, pitch, yaw from
        # the runway heading, rad.
        "q": [round(x, 5) for x in jb.euler_to_quat(roll, pitch, yaw)],
        "att": [round(x, 4) for x in (roll, pitch, math.remainder(yaw, 2.0 * math.pi))],
        "wind": [round(w_along * FT_TO_M, 2), round(w_right * FT_TO_M, 2)],
        "windLevel": environment.wind_level,
        "air": round(get("velocities/vc-kts") * 0.514444, 2),
        "g": round(-get("accelerations/n-pilot-z-norm"), 2),
        "thr": round(throttle, 3),
        "rpm": round(get("fcs/prop-rpm-signed") if cfg.bidir else get("propulsion/engine/propeller-rpm")),
        "amps": round(max(0.0, get("propulsion/engine/current-amperes")), 1),
        "volts": None if battery is None else round(battery.open_circuit_v(), 2),
        "soc": None if battery is None else round(battery.soc, 3),
        # Surface angles, rad: + is trailing edge down, rudder + is trailing edge left.
        "surf": [round(get("fcs/left-aileron-pos-rad"), 3), round(get("fcs/right-aileron-pos-rad"), 3),
                 round(get("fcs/elevator-pos-rad"), 3), round(get("fcs/rudder-pos-rad"), 3)],
        "wheels": any(get(f"gear/unit[{i}]/WOW") for i in range(3)),
    }
    if cfg.gimbal:       # the motor's tilt, rad: + is the thrust axis up / right
        state["gimbal"] = [round(get("fcs/gimbal-pitch-rad"), 3), round(get("fcs/gimbal-yaw-rad"), 3)]
    elif cfg.tvc:        # the nozzle's, rad: + is its open end down / left, as elevator and rudder
        state["nozzle"] = [round(get("propulsion/engine/pitch-angle-rad"), 3),
                           round(get("propulsion/engine/yaw-angle-rad"), 3)]
    if cfg.flaps:
        state["flap"] = round(math.radians(get("fcs/flap-pos-deg")), 3)
    return state
