# AvenLab Physics

A Rust vehicle-dynamics library built on Rapier. It supplies tire and suspension
models, steering, drivetrain response, and wheel diagnostics for games and
headless simulations.

## Try the tire lab

From this crate directory, run:

```sh
cargo test
cargo run --example tire_lab
```

The example puts a raycast wheel on a flat road at a prescribed chassis pose and
speed. It prints wheel load, load-bar fraction, tire temperature, gauge pressure,
traction-control activity, and the solved contact impulse.

## Package boundaries

| Owner | Responsibility |
| --- | --- |
| **`avenlab-physics`** | Chassis mass and ride geometry. Raycast suspension, spring and damper forces, anti-roll load transfer, Ackermann steering, combined-slip tires, ABS, traction control, and tire heat and pressure. Drivetrain gearing, torque, resistance, fuel, heat, and mechanical wear. Tracked drive and six-point displacement hulls. |
| **AvenLab server** | Rapier world and tick scheduling, map and vehicle presets, collision policy, spawning and respawning, driver input routing, multiplayer, abilities, damage and repair rules, refueling and boost reserves, and the wire format. Passes effective commands and modifiers to the models and applies their forces once per substep. |
| **Game UI and research tools** | Draw load bars, tire temperatures, pressure, skid marks and other readouts. Research owns telemetry capture, replay, and calibration against measurements. |

A road simulation samples contacts, updates each wheel's thermal state, resolves
axle loads, and then calls the tire solver. It applies the returned impulses at
their contact points before stepping Rapier. The server uses the final
post-anti-roll normal load for both the friction budget and the load bar. A
caller can read that load in newtons and choose a visual full-scale load. Colors,
geometry, UI labels, and telemetry transport are application decisions.

## Wheel contacts on slopes and loose ground

Version 0.1.1 measures damping along the road normal and projects tire forces
onto the contact plane. A wheel traveling steadily up a smooth incline keeps
its steering load. Moving toward or away from that incline still changes the
damper force.

Version 0.1.2 adds `suspension::build_suspension_contact_with_collider`.
It takes the same arguments as `build_suspension_contact` and returns
`Option<(ColliderHandle, SuspensionContact)>`. The handle identifies the
support selected by the existing wheel ray. Callers that need only contact
geometry and load can keep using `build_suspension_contact`.

For material-dependent handling, look up each wheel's supporting collider in
the Rapier `ColliderSet`. Avensky reads its surface tag, then uses the vehicle's
tire fitment to scale longitudinal and lateral grip after anti-roll load
transfer. It also applies rolling resistance along the wheel's road tangent.
This lets two wheels run on pavement while the other two run on sand. The
game owns the sand and mud coefficients and the factory tire choices.

Run `cargo test --test slope_contact` to check uphill and banked contact,
combined grip, and selection of the supporting collider beneath a sensor.
The [Avensky integration PR](https://github.com/Avensky/Avensky/pull/276)
records the four-second launch comparisons on pavement, sand, and mud.

## Displacement hulls

Version 0.1.3 adds `watercraft::displacement_forces` for displacement boats. Supply a Rapier body, rated mass/thrust/speed, half-beam, half-length, design draft and the local waterline. The hull's bow points along +Z. The callback returns water height and world-space water velocity at each sample. Return `None` outside authored water.

Six keel samples share displacement across port and starboard at the bow, midships and stern. At design draft in level, still water the total lift balances the configured weight. Each wet sample uses its velocity relative to the water for damping and drag. The immersed stern samples supply propulsive force and a flow-dependent rudder. Positive helm turns to port while moving ahead and reverses in sternway. Brake adds surge drag.

Pass the magnitude of downward gravity in m/s². Apply the returned world force and moment about the body's center of mass as impulses multiplied by the substep duration exactly once. Rapier supplies gravity and resolves contact with the bottom and quay. The older `apply_hull_forces` entry point remains available to single-surface callers. Run `cargo test --test displacement_hull` for equilibrium, partial immersion, restoring moments, current and helm coverage.

## Model and units

- Distance is in meters, mass in kilograms, time in seconds, force in newtons,
  and impulse in newton-seconds. The Rapier adapter uses +Y up and +Z forward.
- The spring rate is static wheel load divided by static sag. Damping uses the
  quarter-car estimate `c = 2ζ√(k m)`. Contact support is bounded before anti-roll
  transfer. The tire solver limits combined demand with a friction ellipse.
- Road contacts use the measured surface normal. Strut travel accounts for the
  tire radius on a tilted plane, and damping measures road-normal motion rather
  than vertical climbing speed. Steering, drive, braking, ABS, TCS and the shared
  friction budget all use that same three-dimensional tangent frame. This is a
  raycast wheel model; it does not simulate a deforming tire or moving-platform
  relative suspension motion.
- Each tire heats with speed, scrub, and braking under load and cools toward
  ambient temperature. At constant modeled volume, absolute pressure scales with
  Kelvin temperature. The model reports degrees Celsius and gauge PSI, with a
  reference fill of 32 PSI at 25 °C. Temperature and pressure scale tire grip.
- Version 0.1.4 adds optional driven-wheel inertia. Pass the four radii and
  persistent `tire::rotation::Rotor` values to `tire::solve::solve_rotating`.
  Add each rotor's signed slip speed to road speed before dividing by radius.
  Excess drive impulse accumulates after the combined friction limit and can
  return through that same limit on lift. This simplified model uses a 12 kg
  equivalent rotating mass. To approximate torque falloff above rolling RPM,
  available drive halves at 8 m/s of excess tread speed. Excess speed caps
  at 35 m/s. Contact loss,
  braking and active TCS mode discard stored excess. ABS and TCS still use
  force demand. The original `solve_step` retains its rolling constraint.
  Callers using this entry point retain independent wheel behavior.

## Axle coupling (0.1.5)

Use `tire::solve::solve_axle` with the same rotor array, radii and contacts.
`Differential::Open` uses mean excess shaft speed for drive falloff and
requests equal torque at both wheels. `LimitedSlip { preload_nm, power_lock }`
can transfer up to the preload plus a fraction of per-side drive torque
when one tire reaches its contact budget and the other has grip left.
The bound applies in reverse too. Normal cornering speed differences alone
never trigger transfer. The final combined friction ellipse still applies.

This is a simplified powered differential for matched radii on each axle.
Missing or lightly loaded partners, braking and handbrake inputs use the
independent path. There is no coast lock, airborne traction assist
or clutch wear. Per-wheel TCS still limits delivered force.
Use `cargo test --offline axle_bias` after fetching dependencies to reproduce
the split-grip, contact ordering, reverse and cornering checks.

## First release scope

Start with the documented model APIs and the repeatable tire lab. Keep the
existing game behavior as the integration baseline while refining the public
API. A standalone vehicle builder, measured tire-compound calibration, and
flight dynamics are separate additions.

Before publishing, choose a license for the engine source, add the public
repository and author credit, and inspect the exact files with
`cargo package --list`.

## All-wheel drive (0.1.6)

Use `Differential::AllWheel` with four driven wheels of equal radius. The center
starts at 50/50. A center_lock of 0.5 permits up to 25/75 in either direction
under power when both tires on one axle lack grip and both opposite tires
have capacity. Shaft overspeed can still reduce delivered drive. Each axle
then applies its own limited slip. This is passive torque bias, with no rigid
speed lock. Run `cargo test center_bias` for the transfer limits.

### Road transmissions (0.1.7)

Use `advance_with_road` with `Some(RoadDrive)` for a fixed final drive.
Supply signed driven tire surface speed in m/s (including rotor slip), the
forward unit tangent's vertical component (positive uphill), transfer case
reduction (1 in high range) and shift time in seconds. Keep chassis speed in
Demand for direction changes. The automatic schedules on load and slope,
with a torque interruption, kickdown protection and a rev limiter.
Engine force remains calibrated at first gear in high range. Call
`solve_axle_with_drag` with total coast force in newtons for driven-wheel
engine braking inside the friction ellipse. Existing entry points retain
the speed-calibrated transmission and zero engine drag.
