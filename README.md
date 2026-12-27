# Hornbill VT-1

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.25677282.svg)](https://doi.org/10.5281/zenodo.25677282)

A 7 kg VTOL mapping drone I designed as a concept. It takes off like a quadcopter,
then flies on its wing with a pusher prop. Everything comes from one Python package:
the sizing, the stability checks, the mission and the hover simulation. The CAD model
and the Blender movie are built from the same numbers.

![Hornbill VT-1 on the pad](render/hero_pad.png)

▶ [Watch the flight (51 s)](render/hornbill_flight.mp4)

## The aircraft
- 2.2 m wing, twin booms, inverted-V tail
- Four 15 in lift rotors plus a 13 in pusher
- 24 MP mapping camera looking down, RTK GNSS for accurate photo positions
- 540 Wh Li-ion pack, 7.0 kg take-off mass

## What the numbers say
| | |
|---|---|
| Cruise | 20 m/s, stall 12.3 m/s |
| Static margin | 12.5 % |
| Hover power | about 1 kW |
| Endurance | about 90 min |
| Photo resolution | 2.4 cm per pixel at 120 m |

A full survey of a 1 × 1.5 km field takes 37 minutes and leaves 66 % of the battery.

![Mission](images/mission.png)

## Hover in wind
The hover simulation is full 6-DOF with a cascaded PID autopilot. In a crosswind the
tail tries to swing the nose around, and rotor torque alone can't hold it. So I tilted
the lift motors 7° and let the autopilot turn into the wind, the way real quad-planes
do. It now holds a 9 m/s side gust.

Run `python -m hornbill live` to watch it fly:

![Live hover view](images/hover_live.gif)

## Checked against real data
| Check | Compared with | Error |
|---|---|---|
| Hover power | KDE Direct motor test sheet | −9 % to +4 % |
| Propeller efficiency | UIUC propeller database | −5 % |
| Thrust and torque | KDE test sheet | under 1 % |

It also sits close to real drones in this class (Trinity Pro, DeltaQuad Evo,
JOUAV CW-15) in size, weight and endurance. They cruise a bit slower, around 17 m/s.

Sources: Brandt and Selig, AIAA 2011-1255
([UIUC data](https://m-selig.ae.illinois.edu/props/propDB.html));
[KDE test sheet](https://cdn.shopify.com/s/files/1/0496/8205/files/KDE4215-465kV.pdf);
[Trinity Pro](https://quantum-systems.com/wp-content/uploads/2023/12/QS_TPro_TechSheet_A4_BS3mm_231211_Screen.pdf),
[DeltaQuad Evo](https://docs.deltaquad.com/evo/vehicle-specifications),
[JOUAV CW-15](https://www.jouav.com/product/cw-15.html).

## Renders
| | |
|---|---|
| ![](render/takeoff.png) | ![](render/transition.png) |
| ![](render/cruise.png) | ![](render/landing.png) |
| ![](images/iso.png) | ![](images/top.png) |

## Run it
```
pip install -r requirements.txt
python -m hornbill          # all checks and plots
python -m hornbill live     # live hover view
python -m pytest            # tests
```
The CAD model is built with `cad/build_freecad.py` in FreeCAD, and the movie with
`blender/animate.py` in Blender.

## Good to know
This is a concept, not a tested aircraft. The aerodynamics are handbook level and there
is no structural sizing. If you ever build one, read
[FLIGHT_TEST_GUIDE.md](FLIGHT_TEST_GUIDE.md) first.

Main references: Raymer, *Aircraft Design* (2018); Leishman, *Principles of Helicopter
Aerodynamics* (2006); Stevens, Lewis and Johnson, *Aircraft Control and Simulation*
(2016). The live view was inspired by open quadrotor course codes (AE450,
PythonRobotics). All code here is my own.

## License
MIT. Made by Abdilatif Mohamednor Mohamed.
