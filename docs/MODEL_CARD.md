# Model card: Twin-V Guide Lab

## Purpose and status

This project explores a proposed variable-stance robot with two inverted-V assemblies, eight SSPS-105 positioning servos, and four independently driven electric wheels. It provides a runnable, deterministic environment for investigating geometry, electrical demand, synthetic radio sensing, stop logic, and hypothetical mobility maneuvers.

It is **not a calibrated 1:1 simulation**, a full multibody/contact solver, a real Wi-Fi receiver, or validation of a device for guiding a blind person. No physical robot or person is controlled. The procedural retail scene is not a surveyed Walmart or any other real store.

Its outputs are predictions of the implemented assumptions. In particular, a collision-free synthetic trial cannot establish detection of every real object, sufficient stopping clearance with a person, or suitability for autonomous operation in public space.

## What is implemented

### Geometry and motion

The engine uses a 120 Hz fixed integration step. The application updates world/perception orchestration at 60 Hz, and the CSI model generates observations at its own slower rate. Rendering and recording run on browser time; simulation rate can be adjusted independently.

For a symmetric stance angle `theta` measured from vertical, the core geometry uses:

```text
track = hingeSpacing + 2 × armLength × sin(theta)
width = track + tireWidth
bridgeHeight = tireRadius + armLength × cos(theta) + bridgeOffset
```

Eight positioning channels represent splay and fore/aft swing at each arm. The reduced-order chassis height is derived primarily from the mean splay angle; it is not a full inverse-kinematics solution of all eight coordinates. Planar translation and yaw follow aggregate forces from four independently modeled wheel motors. Wheel contact is assumed on level ground, with scalar rolling resistance and acceleration limits.

Unmodeled effects include wheel slip identification, detailed omniwheel roller contacts, joint backlash, structural flex, fastener loads, collision impulses against shelves, and arbitrary terrain support. The renderer's detailed geometry does not increase the physical fidelity of the underlying model.

### Reference data and provisional parameters

The values below identify the starting configuration, not a selected production design. The interface or exported configuration may override some values.

| Parameter | Core default | Provenance / limitation |
| --- | ---: | --- |
| SSPS-105 hinge channels | 8 | User-requested architecture: two per wheel arm. |
| Independent wheel motors | 4 | User-requested addition; no specific motor has been selected. |
| Servo supply | 12 V | Selected reference variant; exact purchased model is unknown. |
| Servo start/max torque | 37.3 N m | Conversion of the manufacturer's listed 380 kgf cm; **not continuous torque**. |
| Servo listed maximum current | 9 A | Manufacturer reference figure, not a measured current curve. |
| Servo no-load speed | 90° / 0.95 s | Manufacturer reference figure. |
| Servo continuous design threshold | 6 N m | Explicit research assumption used to flag overload; not a manufacturer rating. |
| Total mass | 20 kg | Assumed; no measured mass distribution. |
| Wheelbase | 1.12 m | Assumed. |
| Arm length | 0.50 m | Assumed. |
| Tire radius | 0.12 m | Assumed. |
| Hinge spacing | 0.16 m | Assumed. |
| Wheel motor effective output constants | Kt = 0.68 N m/A; Ke = 0.68 V/(rad/s) | Assumed geared-output equivalents. |
| Wheel motor resistance/current limit | 1.30 ohm / 12 A | Assumed. |
| Pack | Nominal 24 V, 12 Ah | Assumed pack and chemistry-independent voltage curve. |
| Pack series resistance/current limit | 0.085 ohm / 55 A | Assumed scalar equivalent circuit. |
| Servo regulator efficiency | 90% | Assumed. |
| Braking deceleration | 0.85 m/s² | Assumed; not a measured stopping bound. |
| Stop margin / control latency | 0.70 m / 0.14 s | Research settings; observation age is added separately. |
| Abstract spring cap | 160 J stored | Hypothetical mechanism limit. |
| Spring charging/release efficiency | 70% / 58% | Assumed. |

The application initially requests a 35-degree stance and 0.55 m/s cruise speed; the standalone engine defaults differ slightly. Export the actual running parameter set when comparing trials.

### Electrical and thermal model

The wheel motors use an effective DC equation with back EMF, winding resistance, current clipping, and output torque proportional to current. Servo position is rate-limited and derated by modeled voltage, load, and temperature. Servo current is interpolated from assumed torque/velocity relationships; it is not reconstructed from an identified motor, gearbox, or firmware model.

The pack model solves an equivalent-circuit demand using open-circuit voltage and series resistance, then applies a scalar current limit. A 12 V regulator supplies the servo model. Pack current is integrated for Ah use and electrical power for Wh use. Motor power with a negative sign is treated as dissipated: **regenerative charging is not modeled**.

Each actuator has a lumped thermal capacity and a linear cooling term. Winding heat is proportional to `I²R`. Brownout and thermal cutoffs can hold motion. These are approximate state models, not SPICE circuits, protection-device coordination, identified torque-speed maps, or a verified power-limited drivetrain. Pack/current saturation and mechanical loads require measurement before they can support a hardware design decision.

The current design can exceed the assumed 6 N m continuous threshold while holding a stance. The interface exposes that uncertainty rather than equating the manufacturer's maximum torque with sustainable operation.

## Sensing and autonomy boundary

The information paths are intentionally separated:

1. A supplied static shelf map enters the A* route planner.
2. Unknown scene objects enter the **synthetic RF forward model**.
3. The estimator receives complex channel samples, known anchors, and assumed exact receiver pose. It receives no unknown-object list or true nearest clearance.
4. The controller receives the estimator's observation and the prior-map route.
5. A separate ground-truth evaluator scores footprint overlap for display and reports. It does not silently stop the robot.

The CSI defaults use four infrastructure anchors, 64 subcarriers across 80 MHz at 5.18 GHz, observations at 5 Hz, and 120 ms nominal latency. Direct paths, simplified shelf reflections, single-bounce point scatterers, noise, and packet loss are synthesized. An ideal empty-store background is subtracted at the exact robot pose.

That exact background and pose knowledge are strong assumptions. The estimator is a single-scatter dictionary search with heuristic uncertainty and confidence. Grid spacing is not physical localization accuracy. A quiet channel does not establish an empty path, and the conservative range surrogate is not a proven clearance bound. See [CSI_MODEL.md](CSI_MODEL.md) for the complete radio model and crossing-motion assumptions.

In **strict** mode, observations do not certify free space and guidance remains held. In **calibrated-synthetic** mode, movement depends on an explicit assumed observability envelope. The compatibility property `freeSpaceCertified:true` in that mode is a software gate for this assumption; it is **not a safety certificate**. `safetyQualified:false` remains present.

The guide's nominal stopping envelope is:

```text
distance = speed² / (2 × brakeDeceleration)
         + |speed| × (controlLatency + observationAge)
         + clearanceMargin
```

Low confidence, insufficient links, stale data, noncertifying observations, estimated hazards, emergency stop, and electrical/thermal faults hold or brake the guide. Resuming requires stable clear observations and hysteresis. Live unknown objects are handled by this stop policy; the current system does not provide a general dynamic obstacle-replanning or person-avoidance guarantee.

The independent evaluator uses a conservative disc enclosing the robot footprint and geometric box distances. An overlap is an evaluation event, not a solved collision response. A stopped robot may also be struck by a moving object.

## Mobility lab: what the animations mean

### Hops and rebounds

The hypothetical spring is charged from the modeled electrical budget. After the selected release efficiency, the remaining energy sets takeoff speed through `E = 0.5 × mass × speed²`. The launch angle partitions that speed into vertical and forward components. Gravity drives vertical flight; a small assumed drag reduces horizontal motion. Airborne wheel forces are zero, and flight direction follows takeoff yaw rather than body yaw.

The default hop angle is 90 degrees. The forward-hop interface requests 55 degrees, while the engine accepts 15–90 degrees. Those settings prescribe an abstract impulse direction; the physical mechanism to create it has not been designed. Landing force is estimated from momentum change over an assumed contact time. Rebounds use a scalar restitution factor. There is no validated suspension, tire, structure, or human-contact model.

At the default 20 kg mass and 58% release efficiency, the 160 J cap implies an ideal maximum horizontal range of approximately 0.95 m before drag. The nominal footprint is 1.36 m long. Consequently, these defaults do **not** demonstrate full-body clearance over a plinth from an ordinary standing approach. Any rendered obstacle-crossing study must be evaluated explicitly; movement through an object must never be reported as successful clearance.

### Two-wheel study

The two-wheel feature uses a damped attitude model with **virtual support torque** to explore the pose. Rear-hub height is geometrically adjusted to retain the intended contact elevation. This is not a validated wheel-torque balance controller or proof that the specified actuators can lift and stabilize the robot. `lab.virtualSupport` and the associated assumption text make that distinction available to the UI and exports.

Hop, bounce, and two-wheel commands are disabled in aisle-guidance mode. The lab has no modeled assisted person. The guide's follower avatar is only a positional visualization; handle tension, user reaction time, gait, orientation, and fall risk are not simulated.

## Evidence included with the project

The Node tests exercise software invariants and selected scenarios. They do not validate physical parameters. Scenario JSON/CSV files record settings, state transitions, estimated gaps, electrical use, and independently scored overlap.

The baseline cart-crossing failure is retained. The revised estimator expands the inferred corridor using an explicit lateral-motion allowance, improving the provided crossing scenario without reading true target velocity. The weak-target scenario deliberately retains a false negative and geometric overlap. These failure cases are part of the result, not omissions to hide behind a successful demonstration.

## Measurements needed for calibration

| Area | Required measurements or identification work |
| --- | --- |
| Mechanical geometry | Measured joint axes, link lengths, bearing offsets, wheel geometry, travel limits, backlash, and a consistent CAD assembly. |
| Mass properties | Total mass, component masses, center of mass over stance range, and relevant inertias. |
| Hinge actuation | Exact SSPS-105 suffix/voltage/travel variant; loaded speed, torque/current curves, position response, limits, duty cycle, and stall behavior. |
| Thermal behavior | Winding/case temperature response, thermal resistance and capacity, cooling variation, and independently chosen cutoff behavior. |
| Wheel drivetrain | Selected motor and gearbox, resistance, effective torque/back-EMF constants, inertia, efficiency, controller limits, braking, and any regeneration. |
| Power system | Pack chemistry, measured open-circuit/SOC curve, internal resistance versus temperature/SOC, regulator efficiency, wiring losses, protection behavior, and bus transients. |
| Contact and braking | Tire/roller traction and slip across relevant floors, load transfer, measured stopping distances with payload, and response under faults. |
| Hopping hardware | Actual elastic force–displacement curve, preload/release path, losses, impact limits, landing compliance, and force/time measurements. |
| Two-wheel dynamics | Contact geometry, attainable torque, balance sensing/latency, identified body dynamics, and demonstrated stabilization without virtual support. |
| RF system | Selected radios and antennas, synchronized raw I/Q/CSI data, bandwidth, sample rate, packet timing, antenna patterns, and surveyed infrastructure. |
| Localization/calibration | Pose uncertainty, changing background, ego-motion effects, synchronization error, and calibration drift. |
| Obstacle sensing | Labeled data across low, static, weak, transparent, occluded and multiple targets; moving people/carts; clutter; missed detection and false-alarm rates. |
| Assistive interaction | Handle/contact forces, user response and gait, accessible cues, route interpretation, and independently evaluated failure handling with relevant experts and users. |

A credible digital-twin process would identify these parameters, compare predictions against separate measured trials, retain discrepancies, and report validity ranges. A broader claim about use as a blind person's mobility aid requires independent engineering and human-interaction validation beyond this simulator.

## Primary references

- [Tomo Electro / SSPS-105 specifications](https://www.tomo-ele.co.jp/tomoSSPS/product02.html)
- [Espressif CSI programming guide](https://documentation.espressif.com/esp-csi/master/README.md)
- [Espressif ESP-CSI repository and setup notes](https://github.com/espressif/esp-csi)
- [Three.js documentation](https://threejs.org/manual/pages/installation.html)

The servo source supports the listed reference specifications. The radio sources describe CSI and its setup dependencies. None of these sources endorses this robot architecture, validates this estimator, or establishes safe assistive operation.
