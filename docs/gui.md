# Flying by hand: the flight simulator in the browser

You stand beside the runway of an RC field and fly the real Wingflight firmware, with your own
radio, a gamepad or the keyboard. The physics are JSBSim's, with the models, battery, wind and
sensor noise of the bridge.

```powershell
.\fly.ps1                                # the EDF jet
.\fly.ps1 -Aircraft stol -Wind light     # jet, 3d, stol or 4d
.\fly.ps1 -Fresh                         # with the aircraft's original settings
```

It opens <http://127.0.0.1:5770/> in the default browser and needs one with WebGL 2, nothing else.
Without PowerShell: `work\venv\Scripts\python.exe sitl\fly.py --help`. Ctrl-C ends it all.

It is the counterpart of
[Rotorflight's simulator](https://github.com/rotorflight/rotorflight-sim), whose page and radio
link it takes over.

## Aircraft

The button with the aircraft's name changes it, without a restart. Each one keeps its own settings,
in `work/fly/<aircraft>/`.

| | | Third switch |
|---|---|---|
| **EDF jet**, 1.15 m | 90 mm fan, 6S, a nozzle that swings 15° each way. No air over the rudders until it moves: at low speed the nozzle is what steers | Nozzle: fixed / vector / vector + hold |
| **3D plane**, 2 m | 12S, hovers on its propeller. Big and steady, a good one to start with | Gyro on / off |
| **STOL bush plane**, 1.6 m | slotted flaps, slow, good-natured | Flaps: up / half / full |
| **4D shockflyer**, 1 m | motor on a gimbal, in both directions. Throttle in the middle is off | Gyro on / off |

## Flying

1. Close the throttle, arm (`1`), open the throttle.
2. Lift the nose gently once it is fast enough: the jet at about 16 m/s, the others at half of that.
3. **Mode** (`2`) starts in **Level**: sticks centred, it flies level. In **Damped**,
   the firmware's base mode, the sticks move the control surfaces and the gyro only steadies.
   **Hold** keeps the attitude you leave it in.

| Key | Does |
|---|---|
| `W` `S` / `A` `D` | Throttle / rudder |
| Arrows | Elevator and ailerons |
| `Space` | Throttle to idle |
| `1` `2` `3` `4` | Arm, mode, third switch, auto-arm |
| `R` / `P` | Back to the start with a full battery / pause |
| `V` / `Z` | View: pilot, chase, inspect / auto-zoom |
| `M` / `F` / `H` | Sound / fullscreen / hide the overlay |
| `C` | Controller setup |

- **A crash** is a hard landing, or any other part than the wheels hitting the ground. The aircraft
  is back at the start after two seconds. It arms again once the arm switch was off.
- **Auto-arm** does that for you: after a crash or a reset it is armed again at once. The motor
  waits until you closed the throttle.
- **Nobody at the sticks** (the page hidden or closed, the radio lost): in the air the clock stops,
  on the ground it disarms.
- One page flies. A second one takes the sticks over, and the first says so.

## Controller

`C` opens the setup. A radio on USB in joystick mode or a gamepad appears by itself once one of its
controls was moved. *Set up step by step* asks for one stick after the other; switches can stay on
the page and the keyboard. The page keeps the setup for each device.

### Telemetry on your radio

Under **Controller**, a wireless simulator dongle or a receiver on a USB-UART adapter connects the
radio both ways: the sticks fly the aircraft, and its battery, motor speed, altitude, GPS and the
rest arrive on the radio as from a real one, as CRSF or as S.Port sensors. The radio's Wingflight
scripts reach the simulated flight controller as well. The interface, for those who build dongles,
is [RADIO_LINK.md](../RADIO_LINK.md).

- It needs a browser with WebHID or Web Serial: Chrome, Edge or Opera.
- It needs a SITL with the CRSF receiver
  ([firmware pull request 302](https://github.com/WingFlight/wingflight-firmware/pull/302)). With
  another one the page says so, and the dongle still brings the sticks.
- The first time, the firmware restarts once to set the telemetry up: on the ground, disarmed.
  Going back to a SITL without the receiver afterwards needs `.\fly.ps1 -Fresh` once.
- **Use a model of its own on the radio, and keep real aircraft without power.** They follow the
  same radio.

## Configurator

The **Configurator** button opens it in a tab of its own, connected to the simulated flight
controller. *Save and Reboot* works, and what you save stays with the aircraft until you restore
its original settings there. The page loads the Configurator from its site and keeps a copy for
later without internet. An installed one connects to `tcp://127.0.0.1:5763`.

## As a viewer of the bridge

`launch.ps1` still runs `jsbsim_bridge.py`, for FlightGear, log replay and start conditions of your
choice. With `-Gui` the same page watches that flight. It then has no sticks, switches or setup:
those come from the joystick tool ([joystick-rc.md](joystick-rc.md)).

```powershell
.\fly.ps1 -Gui -FlightGear                            # both viewers, to compare them
.\sitl\launch.ps1 -Trim -Joystick -Gui -StopOnExit
```

## Limits

- **Flat ground.** Trees, fences and the hut are scenery to fly through.
- **The firmware runs on.** It has no way to stop its clock, so while the simulator is paused it sees an
  aircraft that hangs still, with the gyro's hands off the controls.
- **One simulator at a time:** the SITL's ports are fixed. `fly.py` says which one is taken.
- **No blackbox replay:** `-ReplayLog` shows in FlightGear only.

## How it works

```
sticks ---- WebSocket /rc ----> fly.py --- MSP, or CRSF with a radio ---> SITL
page   <--- /stream, 120/s ----   |   <--- servos, motor (UDP 9002) -----
dongle <--- WebSocket /radio -->  |   ---- sensors (UDP 9003) ---------->
                               JSBSim, 480 Hz
```

| File | Content |
|---|---|
| `sitl/fly.py` | The simulator: real-time loop, aircraft, crashes, resets, auto-arm |
| `sitl/firmware.py` | The SITL process: first configuration, reboots, its MSP and CRSF ports |
| `sitl/gui_server.py` | Web server, standard library only: page, state stream, sticks, dongle, commands |
| `sitl/radio_link.py` | The radio link's protocol, and the translation to S.Port |
| `sitl/web_configurator.py` | Serves the Configurator and its serial port |
| `sitl/sim_gui.py` | The state that the page gets, for `fly.py` and the bridge |
| `gui/js/main.js`, `link.js` | Main loop; receives the states and interpolates between them |
| `gui/js/input.js`, `setup.js`, `radio.js` | Sticks and switches, their setup, the dongle |
| `gui/js/jet.js`, `planes.js` | The aircraft, on the dimensions of their JSBSim models |
| `gui/js/airframe.js`, `rotor.js`, `shapes.js` | What they are built of |
| `gui/js/field.js`, `backdrop.js`, `plants.js` | The flying field |
| `gui/js/cameras.js`, `zoom.js`, `sound.js`, `hud.js`, `panels.js` | Views, sound, overlay |
| `gui/assets`, `gui/vendor/three` | Pictures ([sources](../gui/assets/README.md)); three.js, unmodified |

- **Smoothness:** the page draws 12 ms in the past and interpolates between the states.
- **Security:** the servers listen on 127.0.0.1 only and refuse requests from other sites' pages
  (`Host` and `Origin` headers).

**Another aircraft** needs its JSBSim model, an entry in `AIRCRAFT` in `sitl/fly.py`, a drawing in
`gui/js/aircraft.js` and an outline `#outline-<name>` in `gui/index.html`.

The files are served as they are: after an edit in `gui/`, reloading the page is enough. Tests:

```powershell
work\venv\Scripts\python.exe tests\fly_check.py             # with a real SITL, about four minutes
work\venv\Scripts\python.exe tests\test_fly.py              # these three: seconds, without one
work\venv\Scripts\python.exe tests\test_radio_link.py
work\venv\Scripts\python.exe tests\test_web_configurator.py
work\venv\Scripts\python.exe tests\gui_check.py             # the page as the bridge's viewer
```
