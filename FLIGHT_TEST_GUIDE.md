# Hornbill VT-1: flight-test guide (if it is ever built)

This is a concept design. The numbers come from the `hornbill` package: conceptual
sizing (`design.py`), a point-mass mission simulation (`mission.py`) and a 6-DOF hover
simulation (`hover.py`). A real aircraft needs the checks below before and during flight
testing. Go step by step, and never skip a stage.

## 0. Rules (India)
- Drone Rules 2021: a 7 kg aircraft is a *small* drone (2-25 kg). It needs registration
  (UIN) on the Digital Sky platform and a remote pilot certificate (RPC) from a
  DGCA-authorised training organisation; fly in green zones only, below 120 m (400 ft),
  in line of sight. Check the current rules on digitalsky.dgca.gov.in before any flight;
  research use by an institute may follow separate provisions.
- Fly at a club field or an approved test site, with a second person as safety observer.

## 1. Ground checks (before every flight)
1. **Mass and CG:** weigh the aircraft (target 7.0 kg). Lift it at the CG mark
   (x = 488 mm from the nose tip, on the boom centre line): it must balance level. Move
   the battery fore and aft to adjust; never fly with the CG behind 500 mm (static
   margin below 8 %).
2. **Rotor centroid:** the CG must also sit midway between the front and rear lift
   motors (x = 42 and 934 mm). If not, hover needs unequal thrust and control margin is lost.
3. **Motor directions and cant:** diagonal pairs spin the same way (front-right and
   rear-left counter-clockwise from above, the other pair clockwise), each with its own
   CW or CCW propeller; check the leading edges lead. Each lift motor is tilted 7°
   sideways (tangential), so its thrust adds to the yaw moment of its spin direction:
   check the tilt direction on all four mounts with an angle gauge. A motor canted the
   wrong way removes yaw control.
4. **Control surfaces:** ailerons and ruddervators move the correct way in every flight
   mode, with no free play; hinges and servo arms tight.
5. **Battery:** fully charged, balanced, no swelling; voltage logged.
6. **Failsafes:** radio loss -> return to launch / land; low battery -> land at 30 %.
7. **Range check** of the radio with motors running.

## 2. Test sequence (one new thing per flight)
| Stage | What | Pass when |
|---|---|---|
| A | Bench: motors and ESCs on a thrust stand | each lift unit reaches >= 3.0 kg; temperatures OK after 60 s at hover thrust |
| B | Tethered hover, 1 m | steady hover, no oscillation; hover current about 48 A (sim) |
| C | Free hover, 5-10 m, 2 min | holds position in light wind; tune attitude PID if it wobbles (sim: tilt < 15°, peak rotor thrust 80 % in an 8 m/s crosswind gust with turbulence) |
| D | Hover climb/descent, yaw | climbs at 2 m/s, descends at 1 m/s without wobble |
| E | Low-speed forward flight in quad mode | 5-8 m/s, pusher off |
| F | Transition at 40 m, into wind | reaches 20 m/s in about 15 s; lift motors stop above 16 m/s |
| G | Fixed-wing circuits | trim, stall check at height (expected about 12 m/s), autopilot tuning |
| H | Back-transition and landing | decelerates in about 15 s, vertical landing at 1 m/s |
| I | Full survey mission | battery >= 30 % at landing (sim: 66 % left after 37 min) |

Abort to quad mode (hover) if anything is unexpected during a transition. Take off and
land with the nose into the wind and enable the autopilot's weathervane function: the
tail turns the aircraft into a crosswind, and the yaw control (4.7 N m with the canted
motors) is saturated by crosswind gusts above about 9 m/s (simulation). Do not hover in
crosswind gusts above 8 m/s (keep a margin to the simulated limit).

## 3. What to log and compare with the simulation
Hover current, cruise current at 20 m/s, transition time, battery percentage per minute.
If cruise power is much above 264 W (simulation), drag is higher than assumed: lower
`ld_cruise` in `hornbill/config.py` and rerun `python -m hornbill` to get the real
endurance. Compare the hover log (attitude, motor outputs) with `images/hover.png`.

## 4. Known limits of the analysis
- Mission: point-mass longitudinal model, no wind. Hover: 6-DOF rigid body with
  quadratic drag and the tail side force, but no rotor aerodynamics in wind (blade
  flapping, inflow changes) and no sensor noise or delay.
- Neutral point from handbook relations (Raymer); a vortex-lattice or CFD check of the
  static margin is recommended before building.
- Structural sizing (wing spar, booms, motor mounts) is not done.
