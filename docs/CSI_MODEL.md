# Synthetic Wi-Fi CSI model

This is a research simulation, not a Wi-Fi receiver, a validated obstacle detector or a mobility aid. It does not capture packets or connect to a real store network.

## Information boundary

`world.js` creates a procedural 24 × 30 metre store. x/y are horizontal and z is up. Unknown objects are available to rendering, the synthetic RF forward model and independent evaluation. `evaluateClearance()` must not be used as a navigation sensor.

`synthesizeCSI()` creates complex channel samples from that scene. `estimateCSI()` receives only samples, anchor locations and receiver pose. It receives no unknown-object positions, labels, dimensions, true clearance or raycast hit. A test changes source-world objects after acquisition and verifies unchanged estimator output.

## Channel model

Each complex subcarrier is a sum of phasors for direct propagation, static shelf reflections and single-bounce point scatterers, plus receiver noise. Defaults: 5.18 GHz carrier, 80 MHz bandwidth, 64 subcarriers, four infrastructure anchors, 5 Hz observations, 120 ms delivery latency and an 800 ms stale cutoff. Shelf attenuation and reflectivity are illustrative coefficients, not material electromagnetics.

The simulation subtracts an ideal empty-store baseline at the exact receiver pose. The anchors are surveyed and receiver pose is assumed known. Real CSI would require synchronization, calibration, ego-motion compensation and localization, none of which this software validates. Antenna patterns, diffuse multipath and a Maxwell field solution are not modeled.

The estimator measures residual-channel energy and searches a dictionary of hypothesized single-scatter locations. Per-link correlation magnitudes determine an approximate location; the spread of similar candidates gives a heuristic uncertainty radius. The reported forward range subtracts this uncertainty and an assumed target extent. It is not a proven lower bound, and confidence is not a calibrated probability.

A 0.4 metre dictionary grid is not 0.4 metre physical accuracy. At 80 MHz, c/B is about 3.75 metres of path-length delay resolution. Exact background subtraction and single-target assumptions are substantial simplifications. Multiple, weak, static, low or occluded targets can be missed or misplaced.

## Crossing correction and retained failure

The initial integrated test used only the target's instantaneous estimated corridor occupancy. The robot reacted too late to a cart crossing sideways and stopped where the cart subsequently overlapped its footprint. That failure is preserved in `reports/scenario-validation-baseline.json` and its CSV.

The correction extends each inferred target's lateral occupancy by a **declared maximum lateral-motion assumption of 1.5 m/s over a 1.0 second horizon**, in addition to position uncertainty and assumed target extent. Forward projected distance, rather than Euclidean slant distance, is used for a potential crossing. This does not use the world's true target position or velocity. These are explicit motion assumptions, not measured target velocity and not a real safety guarantee.

This deliberately causes conservative early stops and false positives. The cart demonstration now stops well before the cart crosses, waits through ambiguous measurements, then resumes when usable synthetic observations return. The correction does not solve unobserved weak targets, targets outside the assumed motion envelope, incorrect localization, or safety around people. None of the scene timing, reflectivity or object trajectories were changed to obtain the corrected stop.

## Modes

- `strict`: CSI does not certify a free corridor. `freeSpaceCertified:false` keeps guidance held.
- `calibrated-synthetic`: an explicitly assumed observability envelope permits demonstration motion. `assumedCoverage:true` and `safetyQualified:false` remain present. The compatibility field `freeSpaceCertified:true` means only that this simulation assumption permits motion; it is not real safety certification.

Loss of sufficient links, stale delivery or ambiguous inversion invalidates observations. The weak-target case deliberately exposes a false negative. A fully stopped robot can still be struck by an independently moving object; a stopping policy alone is not collision immunity.

## Interfaces

```js
const world = createWorld({scenario: 'aisle'});
const sensor = new CSISensor({mode: 'calibrated-synthetic'});
engine.command('pose', world.start);
engine.command('route', world.route);
updateWorld(world, engine.time, world.scenario);
const o = sensor.update({robot: engine.robot, world, t: engine.time, dt});
engine.setPerception(o);
engine.step(dt);
const evaluation = evaluateClearance(world, engine.robot); // score/display only
```

Observations contain aliases `range`/`nearestDistance`, `hazard`/`obstacleAhead`, `rangeReference:'center'`, validity, confidence, age, reason, received-link diagnostics, 64-bin amplitude/phase/residual spectra and inferred obstacle candidates. The engine subtracts its own front extent before applying its stopping margin.

`configure()` supports `noiseStd`, `packetLoss`, `multipath`, `bandwidthMHz`, `latency`, `assumedMaxLateralSpeedMps` and `predictionHorizonSeconds`. `setMode()` selects the assumption mode; `reset()` restarts deterministic sampling.

## Scenarios and validation

`aisle` supplies a crossing cart, `clear` removes unknown targets, `blocked` adds a stationary box, `pedestrian` supplies a person, `dropout` erases packets at t=7–16 seconds, `weak` adds a deliberately poorly reflecting floor target, `multipath` increases interference, and `single-anchor` makes location unobservable. Mobility-lab scenarios default to no retail obstacles. Additional synthetic targets can be placed in `world.manualObstacles`.

`node scripts/validate-scenarios.mjs` runs deterministic 45-second trials at 60 Hz with a requested cruise speed of 0.55 m/s. Truth is scored after every integration step and is never fed into control. The evaluator uses a conservative disc enclosing the robot footprint; overlap is a geometric test, not contact-resolved physics. JSON contains assumptions, settings, transitions, outcomes and samples. CSV summarizes the results. The baseline was run at the core's original default 0.60 m/s; the final report records all configurations explicitly.

## Background references

- Espressif CSI guide: https://documentation.espressif.com/esp-csi/master/README.md
- Espressif CSI examples and assumptions: https://github.com/espressif/esp-csi

These references explain CSI; they do not validate this simulator or estimator.
