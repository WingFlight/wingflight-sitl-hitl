# Flight simulator GUI

An RC flying field in the browser: you stand beside the runway and fly the real
Wingflight firmware. It is the default viewer; FlightGear stays as an option
(`.\fly.ps1 -FlightGear`). The physics are the same, JSBSim in
`sitl/jsbsim_bridge.py`, and both can run side by side.

```powershell
.\fly.ps1                                             # SITL, bridge, joystick, Configurator and the GUI
.\fly.ps1 -NoConfigurator -Wind off
.\fly.ps1 -Gui -FlightGear                            # both viewers, to compare them
.\sitl\launch.ps1 -Trim -Joystick -Gui -StopOnExit    # the same with launch.ps1
```

The launcher opens <http://127.0.0.1:5770/> in the default browser. It needs a
browser with WebGL 2 and nothing else: no FlightGear, no downloads, no build step.

## Controls

The sticks come from the joystick as before ([joystick-rc.md](joystick-rc.md)).
The GUI itself has buttons and keys:

| Key | Does |
|---|---|
| `R` | Back to the start point, with a full battery |
| `V` | Pilot view / chase view |
| `Z` | Auto-zoom on / off (pilot view) |
| `M` | Sound on / off. Off at first: browsers only allow sound after a click or key press |
| `F` | Fullscreen |
| `H` | Hide / show the overlay |

The wind buttons change the wind in flight, with the same levels as `-Wind`.

- **Pilot view** stands 15 m to the right of the start point at 1.7 m eye height.
  `-PilotAlongM` / `-PilotSideM` move it, as they do FlightGear's Tower view.
- **Auto-zoom** keeps the normal 55° view up to 25 m, then narrows it with
  distance, to 21° at 100 m and 12° at most. The aircraft still gets smaller as
  it flies away, only more slowly.
- **Chase view** follows the flight path, not the nose, so it stays calm in a
  hover or a tumble.

The status line at the top left tells whether a flight controller is answering.
If it isn't, SITL isn't running. The GUI can't see whether the FC is armed or gets
RC; the Configurator shows that.

A reset only moves the aircraft. The FC keeps running, and an armed one keeps its
throttle, so close the throttle first.

## Limits

- **One aircraft model.** Only `wingflight_3d_2m` has its own visual. The others
  fly with their own physics but borrow the 3D plane's look, at their span.
- **Flat ground, no collisions.** JSBSim knows one flat plane. Trees, fences and
  the hut are scenery to fly through.
- **No blackbox replay yet.** `-ReplayLog` still shows in FlightGear only.
- **SITL only.** HITL isn't there yet.

## How it works

```
JSBSim (480 Hz) -> bridge loop (120 Hz) -> sim_gui.py -> browser (screen rate)
                        ^ reset, wind  <- POST /cmd  <-
```

| File | Content |
|---|---|
| `sitl/sim_gui.py` | Web server inside the bridge, standard library only: `/config`, `/stream` (Server-Sent Events, one JSON state per bridge cycle), `/cmd` |
| `gui/js/link.js` | Receives the states and interpolates between them |
| `gui/js/aircraft.js` | The 3D plane, built from the JSBSim model's dimensions |
| `gui/js/field.js` | Flying field, generated in code |
| `gui/js/cameras.js`, `zoom.js` | Views and auto-zoom |
| `gui/js/sound.js` | Propeller, motor and airflow, synthesised from RPM and airspeed |
| `gui/js/hud.js`, `main.js` | Overlay, keys, main loop |
| `gui/vendor/three` | three.js, unmodified |

- **Smoothness:** the bridge sends 120 states/s and the screen draws at its own
  rate. Drawing the newest state would beat between the two, so the GUI draws
  12 ms in the past and interpolates.
- **Isolation:** the web server runs on its own threads and never touches JSBSim.
  Commands are queued, and the bridge loop applies them.
- **Security:** the server listens on 127.0.0.1 only and refuses requests from
  other sites' pages (`Host` and `Origin` headers).

The bridge serves the files as they are, so after an edit in `gui/` reloading the
page is enough. Test with:

```powershell
work\venv\Scripts\python.exe tests\gui_check.py
```
