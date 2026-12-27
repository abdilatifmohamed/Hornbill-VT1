# Hornbill VT-1: quad-plane VTOL survey UAV (concept)

An original concept for a 7 kg aerial-mapping drone. It takes off and lands vertically
on four lift rotors and cruises on its wing with a pusher propeller. The design is driven
by Python: one package sizes the aircraft, checks stability, simulates a full survey
mission and the hover dynamics, and the FreeCAD model and Blender animation are built
from the same numbers.

![Hero view](images/hero.png)

## Concept
- 4 lift rotors (15 in, counter-rotating pairs, motors canted 7° for yaw control) and a
  13 in pusher propeller; the autopilot weathervanes into the wind in hover
- High wing, 2.2 m span, NACA 2412; twin carbon booms; inverted-V tail (NACA 0010)
  with ruddervators; ailerons
- Payload: 24 MP APS-C mapping camera with a 20 mm lens, looking straight down through a
  belly window; RTK/PPK GNSS antenna on the spine for centimetre-level photo positions
- 6S5P Li-ion battery (540 Wh), take-off mass 7.0 kg
- Wing-tip navigation lights, pitot-static probe, telemetry blade antenna

## Results (`python -m hornbill`)

**Design**

| Item | Value |
|---|---|
| Wing area / aspect ratio | 0.616 m² / 7.86 |
| Wing loading | 11.4 kg/m² |
| Cruise | 20 m/s, C_L 0.46, stall 12.3 m/s |
| Tail volume (horizontal / vertical) | 0.52 / 0.027 |
| Neutral point / CG | x = 524 / 488 mm, static margin 12.5 % |
| Lift motors | x = 42 and 934 mm, rotor centroid on the CG |
| Hover | 1024 W; 1.75 kg needed of 3.15 kg per rotor |
| Endurance (estimate) | about 90 min (cruise 264 W) |
| Ground sampling distance | 2.4 cm/px at 120 m, swath 141 m |

**Mission.** Vertical take-off to 40 m, transition, climb to 120 m, survey of a
1.0 km × 1.5 km area (25 lines, 41 km), descent, back-transition and vertical landing:
**37 min, 181 Wh, 66 % battery left** (20 % reserve required).

![Mission](images/mission.png)

**Hover (6-DOF).** Take-off to 5 m, an 8 m/s crosswind gust with random turbulence
(0.5 m/s rms), a 5 m move and a landing. The path is a minimum-jerk trajectory with
velocity and acceleration feedforward; the position loop has an integral term for
steady wind. In a crosswind the inverted-V tail pushes the nose into the wind; rotor
torque alone gives only 1.7 N m of yaw control, so the lift motors are canted 7°
(4.7 N m, 0.7 % lift loss), and the autopilot weathervanes (turns the nose into the
wind) as quad-plane autopilots do. Result: peak rotor thrust 80 % of maximum, drift
0.6 m, heading error 5°, touchdown 0.4 m/s. Strongest gust passing every check: 9 m/s
from the side; with the nose into the wind an 11 m/s wind needs only 63 % of rotor thrust.

`python -m hornbill live` plays the same flight in a window: the aircraft in 3D with
rotors coloured by thrust, its shadow, trail and the wind, next to live plots of
attitude, position against reference, rotor thrust and wind.

![Live hover view](images/hover_live.gif)

![Hover](images/hover.png)

## Validation against measurements
`python -m hornbill validate` compares the models with published test data:

| Check | Reference | Model error |
|---|---|---|
| V1 hover power, momentum theory with FM and motor efficiency | KDE Direct KDE4215XF-465 static test, 15.5x5.3 prop on 6S, 1.1-3.1 kg thrust | -9.1 % to +3.7 % |
| V2 propeller figure of merit 0.73 | UIUC Propeller Database static tests of 14-15 in props (Brandt and Selig 2011), mean 0.77 | -5.2 % |
| V3 thrust and torque coefficients C_T 0.078, C_Q 0.00379 | KDE test data (rpm, thrust, torque) | -0.1 % / +0.7 % |

The lift-propeller coefficients and motor efficiency in `config.py` come from these data.
Test density is taken from the sea-level column of the KDE sheet.

Sources: J. B. Brandt and M. S. Selig, "Propeller Performance Data at Low Reynolds
Numbers", AIAA 2011-1255; [UIUC Propeller Data Site](https://m-selig.ae.illinois.edu/props/propDB.html);
[KDE Direct KDE4215XF-465 test sheet](https://cdn.shopify.com/s/files/1/0496/8205/files/KDE4215-465kV.pdf).

## How close is it to real aircraft?
Published specifications of electric VTOL mapping drones in the same class:

| | Hornbill VT-1 (concept) | Quantum Systems Trinity Pro | DeltaQuad Evo | JOUAV CW-15 |
|---|---|---|---|---|
| Wingspan | 2.2 m | 2.39 m | 2.69 m | 3.54 m |
| Take-off mass | 7.0 kg | 5.75 kg | 10 kg | about 8 kg (review) |
| Wing loading | 11.4 kg/m² | n/a | 11.9 kg/m² (10 kg / 0.84 m²) | n/a |
| Cruise speed | 20 m/s | 17 m/s | 16.5 m/s | 17 m/s (61 km/h) |
| Flight time | about 90 min (estimate) | 90 min | up to 272 min (two batteries) | 180 min |
| Hover wind | 9 m/s side gust, 11 m/s headwind | 11 m/s | n/a | 12 m/s (review) |

Size, mass, wing loading and endurance sit inside this group. Two differences: real
aircraft cruise slower (16.5-17 m/s), nearer the speed for best endurance, and the
long-endurance designs use cleaner layouts (flying wing, tilt rotors) than a quad-plane
with fixed booms, whose stopped rotors and booms cost drag. The battery assumes
high-energy 21700 Li-ion cells (245 Wh/kg at pack level); hover draws about 9.6 A per
cell, so the cells must be a high-discharge type.

Sources: [Trinity Pro tech sheet](https://quantum-systems.com/wp-content/uploads/2023/12/QS_TPro_TechSheet_A4_BS3mm_231211_Screen.pdf),
[DeltaQuad Evo specifications](https://docs.deltaquad.com/evo/vehicle-specifications),
[JOUAV CW-15](https://www.jouav.com/product/cw-15.html),
[CW-15 review (gnss.ae)](https://gnss.ae/jouav-cw-15-review-a-compact-vtol-drone-for-professional-surveying-and-mapping/).

## Renders (Blender)
Take-off, transition, cruise, back-transition and landing, flown along the simulated
mission trajectory. Movie: [render/hornbill_flight.mp4](render/hornbill_flight.mp4) (51 s, 1080p).

| | |
|---|---|
| ![](render/hero_pad.png) | ![](render/takeoff.png) |
| ![](render/transition.png) | ![](render/cruise.png) |
| ![](render/back_transition.png) | ![](render/landing.png) |

## Views (FreeCAD)
| | |
|---|---|
| ![](images/iso.png) | ![](images/top.png) |
| ![](images/side.png) | ![](images/bottom.png) |

## Project layout
```
hornbill/            Python package (no CAD needed)
  config.py          all design inputs
  aero.py            lift slope, drag polar, rotor momentum theory
  design.py          planform, stability, motor placement, mass budget, inertia
  mission.py         point-mass survey-mission simulation
  hover.py           6-DOF hover dynamics, cascaded control, motor mixer
  trajectory.py      minimum-jerk waypoint paths
  viz.py             real-time 3D view and live plots of the hover simulation
  validation.py      comparison with propeller and motor test data, class aircraft
  report.py          text tables and plots
cad/build_freecad.py FreeCAD model built from the package -> cad/*.FCStd, *.step
blender/animate.py   Blender scene and flight animation from the simulation
render/              rendered stills and the flight movie
tests/               pytest suite
FLIGHT_TEST_GUIDE.md ground checks and a staged flight-test plan
```

## Run
```
pip install -r requirements.txt
python -m hornbill            # design, mission, hover and validation checks + plots
python -m hornbill live       # watch the hover flight in real time
python -m hornbill animate    # same view saved as images/hover_live.gif
python -m pytest              # tests
"C:\Program Files\FreeCAD 26.3\bin\freecad.exe" cad/build_freecad.py
"C:\Program Files\Blender Foundation\Blender 5.3\blender.exe" -b -P blender/animate.py -- --frames   (then --encode)
```
The Blender script downloads a CC0 sky and ground texture from
[Poly Haven](https://polyhaven.com) on first use.

## Methods
- Raymer, *Aircraft Design: A Conceptual Approach*, 6th ed. (2018): lift-curve slope,
  mean aerodynamic chord, tail volume coefficients, neutral point.
- Leishman, *Principles of Helicopter Aerodynamics*, 2nd ed. (2006): momentum theory,
  figure of merit, forward-flight inflow.
- Rigid-body equations of motion with ZYX Euler angles (Stevens, Lewis and Johnson,
  *Aircraft Control and Simulation*, 3rd ed., 2016).
- Minimum-jerk trajectories (Flash and Hogan, J. Neuroscience 5(7), 1985).
- Ideas for the live view and the controller structure came from open quadrotor teaching
  codes: AE450 lecture 10 (KAIST), PythonRobotics drone_3d, Quadcopter_SimCon and
  yrlu/quadrotor. No code was copied; everything here is written for this aircraft.

## Limits
Conceptual design: handbook aerodynamics, a point-mass mission model, hover dynamics
without rotor or wing aerodynamics in wind (so headwind limits above about 11 m/s are
not trustworthy), no structural sizing. Before building or flying
anything, read `FLIGHT_TEST_GUIDE.md`.

## License
MIT, see [LICENSE](LICENSE). Code, CAD model, renders and documents by
Abdilatif Mohamednor Mohamed.
