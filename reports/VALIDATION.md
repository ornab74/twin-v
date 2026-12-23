# Twin-V simulator — validation report

## Result and scope

**33 aggregate Node tests passed** in the project's verified test run: 16 model tests, 9 CSI/world tests, 5 integrated scenario tests and 3 planner tests. This report summarizes those checks and the existing deterministic scenario reports; no tests were rerun to prepare it.

These results validate specified software behavior under stated assumptions. They do **not** establish a calibrated 1:1 robot model, reliable real-world obstacle sensing, safe human guidance, a physically proven jumping mechanism or certified two-wheel balance.

## Corrected guidance scenarios

Each stored trial runs for **45 simulated seconds** at a **1/60-second integration interval**, with a requested cruise speed of **0.55 m/s**. Calibrated-synthetic mode explicitly assumes an observable corridor; strict mode makes no such clearance claim.

| Scenario | Recorded outcome | Distance travelled | Minimum evaluation clearance | Overlap steps |
|---|---|---:|---:|---:|
| Clear aisle, calibrated synthetic | Arrived at destination | 18.0982 m | 0.4162 m | 0 |
| Crossing cart, calibrated synthetic | Stopped before overlap, then resumed | 8.2646 m | 0.4162 m | 0 |
| Packet dropout, calibrated synthetic | Held during outage, then resumed | 8.2646 m | 0.4162 m | 0 |
| Weak floor target, calibrated synthetic | **Target missed; limitation exposed** | 18.0982 m | −1.0143 m | 226 |
| Clear aisle, strict CSI | Held stationary | 0 m | 2.7912 m | 0 |

The cart trial entered `OBSTACLE_STOP` at **3.1167 s**, with **3.4157 m** of independently evaluated clearance and **0.0140 m/s** residual speed. It subsequently stopped fully, waited through ambiguous observations and resumed `GUIDING` at **30.45 s**. The cart and dropout trials reached **45.41%** of their route by the end of the trial; they had not yet arrived.

The dropout trial held during the programmed t=7–16 s outage. Maximum speed after braking in the scored outage window was **0 m/s**. It resumed when observations and the stable-clearance hold permitted movement.

## Crossing failure retained, then corrected

The original instantaneous-corridor logic reacted too late to the cart moving sideways. The baseline first flagged the cart at **6.55 s**. Evaluation overlap began at **7.0833 s**, before the robot entered its final stopped state. The baseline recorded **730 overlap steps** and a minimum evaluation clearance of **−0.6509 m**. These results remain in the baseline JSON and CSV.

The correction expands the **channel-inferred** target's possible lateral occupancy using an explicit assumption of **1.5 m/s maximum lateral motion over a 1.0 s horizon**, in addition to its estimated position uncertainty and assumed extent. Potential crossings use projected forward range. Neither the world's target velocity nor its true position is supplied to this decision.

This is intentionally conservative and produces early stops, false positives and long waits. It is not a proof that every moving object is covered by the assumed bound.

A comparison separates the correction from the cruise-speed change:

| Comparison | Outcome | Overlap steps |
|---|---|---:|
| Corrected envelope at the original 0.60 m/s speed | Stop and resume; no overlap | 0 |
| Motion envelope disabled at 0.55 m/s | Crossing failure remains | 720 |

## Weak-target failure remains visible

The low-reflectivity floor target was not declared a hazard. The independent evaluator first reported overlap at **7.3667 s**, when the robot travelled at **0.5398 m/s** and its synthetic perception remained marked valid. It continued to the destination.

**A passing weak-target regression test confirms that this known failure is exposed; it does not mean the obstacle was avoided.** The simulated system cannot support the claim that Wi-Fi CSI detects every object or that the robot always stops before contact.

## Perception and evaluation are separate

The synthetic forward radio model reads scene objects to generate complex channel samples. The estimator receives those samples, receiver pose and anchor locations—not unknown-object coordinates, target velocities, nearest true clearance or raycast hits. Navigation consumes only the resulting observations. The planner uses the supplied static shelf map.

Ground truth is scored independently **after** each integration step. It is not injected into the controller to make the demonstration appear successful. Tests check that changing scene truth after channel acquisition leaves that acquisition's inference unchanged.

The evaluator uses a conservative circular footprint enclosing the robot rectangle. **Overlap steps are sampled timesteps, not separate collisions.** At 60 Hz, 226 steps represent about **3.77 seconds** of accumulated geometric overlap; they do not represent 226 impacts. This disc metric is not a contact-force solver and can flag overlap before the underlying rectangular geometry would touch.

## What the tests cover—and leave unresolved

The software checks cover fail-closed perception, latency and dropout, stopping envelopes, interlocks separating guidance from hopping/balance, servo rate limits, electrical accounting and voltage sag, independent wheel commands, deterministic integration, simplified spring flight, declared virtual support in two-wheel studies, and prior-map route clearance.

The CSI model assumes surveyed anchors, exact pose-conditioned background subtraction, simplified point scattering and a coarse matched-filter dictionary. Its confidence is heuristic, not a calibrated probability; a fine dictionary grid is not a measured sensing accuracy. Weak, static, low, occluded or multipath-confounded objects can remain unobserved.

Robot dimensions, inertia, traction, electrical and thermal constants, spring transmission and landing response are largely assumed. Two-wheel balance uses explicitly declared virtual support. No hardware-in-the-loop testing, structural validation, measured RF calibration, human handle-force model or assistive-device safety assessment is represented by these tests.

## Evidence files

- `scenario-validation.json` — corrected configurations, outcomes, transitions and sampled telemetry.
- `scenario-summary.csv` — corrected scenario summary.
- `scenario-validation-baseline.json` and `scenario-summary-baseline.csv` — retained original crossing failure.
- `scenario-correction-comparison.json` — corrected versus disabled-envelope comparison.
- `../tests/model.test.mjs`, `../tests/csi.test.mjs`, `../tests/integration.test.mjs`, `../tests/planner.test.mjs` — aggregate test definitions.
- `../docs/CSI_MODEL.md` — sensing assumptions and integration boundary.
