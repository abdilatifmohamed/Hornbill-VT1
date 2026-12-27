# Flight-test guide

Hornbill VT-1 is a concept and has never flown. If you build one, go through these
steps in order and don't skip any.

## Rules (India)
At 7 kg it counts as a *small* drone under the Drone Rules 2021. You need a UIN on
Digital Sky and a remote pilot certificate. Fly in green zones only, below 120 m and
in line of sight. Check the current rules on digitalsky.dgca.gov.in first. Always fly
at an approved field with a second person watching.

## Before every flight
1. **Weight and balance.** It should weigh about 7.0 kg and balance level at
   488 mm from the nose. Move the battery to adjust. Never fly with the CG behind 500 mm.
2. **Motor spacing.** The CG must sit midway between the front and rear lift motors
   (42 and 934 mm from the nose).
3. **Motor direction and tilt.** Front-right and rear-left spin counter-clockwise
   (seen from above), the other two clockwise. Each lift motor is tilted 7° so it
   helps yaw in its own spin direction. Check all four with an angle gauge. A motor
   tilted the wrong way takes away yaw control.
4. **Control surfaces** move the right way in every mode, with no play.
5. **Battery** charged, balanced, not swollen.
6. **Failsafes:** radio loss → return and land; battery at 30 % → land.
7. **Range check** with the motors running.

## Test steps (one new thing per flight)
| Step | Test | Pass when |
|---|---|---|
| A | Motors on a thrust stand | each lift unit gives at least 3.0 kg and stays cool for 60 s at hover thrust |
| B | Tethered hover at 1 m | steady, no wobble, about 48 A |
| C | Free hover at 5–10 m | holds position in light wind |
| D | Climb, descend, yaw | climbs at 2 m/s, descends at 1 m/s |
| E | Slow forward flight as a quad | 5–8 m/s, pusher off |
| F | Transition at 40 m, into wind | reaches 20 m/s in about 15 s |
| G | Wing-borne circuits | trims; stall check at height (about 12 m/s) |
| H | Back-transition and landing | lands vertically at 1 m/s |
| I | Full survey | at least 30 % battery left on landing |

If anything looks wrong during a transition, switch back to hover.

**Wind.** Take off and land nose into the wind, with the autopilot's weathervane mode
on. The tail swings the nose into a crosswind, and the simulation runs out of yaw
control in side gusts above about 9 m/s. Don't hover in side gusts above 8 m/s.

## Compare with the simulation
Log hover current, cruise current at 20 m/s, transition time and battery use per
minute. If cruise power is well above 264 W, the drag is higher than I assumed. Lower
`ld_cruise` in `hornbill/config.py` and run `python -m hornbill` again for the real endurance.

## What the analysis doesn't cover
- The mission model has no wind. The hover model has no detailed rotor aerodynamics
  and no sensor noise.
- The neutral point comes from handbook formulas. Check it with a vortex-lattice or
  CFD tool before building.
- The structure (spar, booms, motor mounts) is not sized.
