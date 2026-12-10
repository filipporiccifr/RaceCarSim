# RaceCarSim – Modular Simulink model of a Formula Student car

A vehicle dynamics model built step by step in MATLAB/Simulink, from a point mass to a car with powertrain, load transfer, aerodynamics, brakes and lateral dynamics. **Every module is validated against an independent analytical solution before the next one is added.**

Reference vehicle: generic Formula Student car, 280 kg with driver, restricted KTM 690 single-cylinder engine.

## Key results

| | Result | Validation |
|---|---|---|
| **Acceleration** | 0–100 km/h in 3.75 s, FS 75 m event in 4.19 s | Simulated wheel force lies on the analytical tractive force envelope |
| **Braking** | 100–0 km/h in 23.9 m (65 % front bias) → **20.3 m with the optimal 76 % bias (−15 %)** | Within 1.3 % of the ideal brake distribution lower bound |
| **Handling** | Mild understeer (0.24 deg/g), characteristic speed 215 km/h | Step steer matches the exact analytical solution at 5 speeds |

![Model architecture](docs/architecture.png)

*Top level of `RaceCar.slx`: driver, tyre grip, powertrain and brakes produce the total longitudinal force acting on the vehicle; the speed is fed back to every module.*

### Skills demonstrated

- Physical modelling in Simulink with a modular, interface-driven architecture (one subsystem per physical domain)
- Closed-form solutions to avoid algebraic loops (load-transfer-dependent traction and braking limits)
- Hybrid continuous/discrete modelling: discrete-time logic for driver and gearbox, zero-crossing handling at the rev limiter
- Verification against analytical references: tractive force diagram, ideal brake distribution, matrix-exponential step response, eigenvalue analysis
- Parameter studies driven by scripts (brake bias sweep) and reproducible figures
- Version control with Git and MATLAB Projects

## Repository structure

```
RaceCarSim/
├── models/        RaceCar.slx – longitudinal vehicle model
│                  Lateral_Harness.slx – test harness for the lateral dynamics
├── params/        params_base.m – all vehicle parameters (SI units)
├── scripts/       run_acceleration.m      – standing start, KPIs, tractive force diagram
│                  run_braking.m           – braking 100-0 km/h, KPIs, axle loads
│                  run_brake_bias_sweep.m  – braking distance vs brake bias
│                  run_step_steer.m        – step steer at several speeds (lateral model)
├── docs/          figures and documentation
└── RaceCarSim.prj – MATLAB project (open this first)
```

## How to run

1. Open `RaceCarSim.prj` in MATLAB (tested with R2025b).
2. Run one of the scripts in `scripts/`, e.g. `run_acceleration` or `run_braking`.

Each script loads `params_base.m`, sets the scenario (e.g. `drv.v_brake = Inf` for a pure acceleration run) and runs the model. No numeric values are hard-coded in the blocks; the model's `InitFcn` callback loads the parameters only if they are not already in the workspace, so scripts can override them before simulating.

## Model architecture

| Subsystem | Inputs | Outputs | Content |
|---|---|---|---|
| `Driver` | `v` | `throttle`, `brake` | Scenario logic: full throttle up to a target speed, then full braking to a stop (latched) |
| `Tyre_Grip` | `v` | `F_grip` | Max tractive force at the rear axle, with longitudinal load transfer and downforce |
| `Powertrain` | `v`, `F_grip`, `throttle` | `F_drive` | Gear shift logic, engine speed, torque map, rev limiter, wheel force, traction limit |
| `Brakes` | `brake`, `v` | `F_brake`, `Fz_f`, `Fz_r`, `lim_axle` | Threshold braking with fixed brake bias, axle loads, limiting axle |
| `Vehicle_Longitudinal` | `F_x = F_drive − F_brake` | `v` | Newton's second law, aerodynamic drag, rolling resistance |
| `Vehicle_Lateral` | `delta`, `vx` | `vy`, `r`, `ay` | Linear single-track (bicycle) model: lateral and yaw equilibrium, with a separate linear tyre block (`TyreLateral`) that can be replaced by a non-linear tyre model |

The lateral subsystem is developed and validated in its own test harness (`Lateral_Harness.slx`) before being integrated into the full vehicle model. The tyre model is kept in a separate block, so the linear tyre can later be replaced by a non-linear one without changing the equations of motion.

![Vehicle_Lateral subsystem](docs/vehicle_lateral.png)

## Development levels

- [x] **Level 0** – Longitudinal point-mass model with constant traction force. Validated against the analytical top speed.
- [x] **Level 1** – Powertrain: KTM 690 torque map, 6-speed gearbox, shift logic with hysteresis, rev limiter, static traction limit. Validated against an analytical tractive force diagram.
- [x] **Level 2** – Longitudinal load transfer, aerodynamic downforce, braking with brake bias. Validated against closed-form grip limits and the ideal brake distribution.
- [x] **Level 3** – Lateral dynamics: linear single-track (bicycle) model. Validated against the exact analytical step response, steady-state yaw gain and eigenvalues.
- [ ] **Level 4** – Integrated longitudinal and lateral model with a driver model.

## Validation

Each level is checked against an analytical reference computed independently from the same parameters before the next module is added.

### Level 0 – Point mass with constant force

With a constant traction force the top speed has a closed-form solution, reached when the traction force equals the sum of aerodynamic drag and rolling resistance:

```
F_drive = ½·ρ·CdA·v_max² + Crr·m·g
```

The simulated speed converges asymptotically to this value.

### Level 1 – Powertrain and static traction limit

Standing start at full throttle (`run_acceleration.m`), traction limited by the static rear axle load:

| KPI | Result |
|---|---|
| 0–100 km/h | 4.32 s |
| 75 m (FS Acceleration event) | 4.58 s, 103.0 km/h at the line |
| Top speed – simulated | 132.3 km/h |
| Top speed – analytical | 132.3 km/h |
| Static traction limit (rear axle) | 2266 N |

The analytical reference is a tractive force diagram built directly from the torque map, gear ratios and tyre grip. The simulated wheel force (red) lies on the envelope at every speed: on the traction limit in 1st and 2nd gear, then on the force curve of the engaged gear, jumping between curves at each upshift.

![Tractive force diagram – Level 1](docs/level1_force_diagram.png)

Speed, gear and engine speed during the run. Upshifts occur at 8800 rpm; after each upshift the engine speed drops by the ratio between consecutive gears, and the car finally settles on the rev limiter in 6th gear.

![Time histories – Level 1](docs/level1_time_histories.png)

**Observations**

- **The car is traction-limited up to about 64 km/h.** In 1st and 2nd gear the engine could deliver more force than the rear tyres can transmit on their static load.
- **Top speed is set by the rev limiter, not by drag.** In 6th gear at 9000 rpm the available force still exceeds the resistance. Since both the analytical and simulated top speeds are fixed by the limiter, their agreement is expected; the force diagram is the stronger check of the model.
- **An upshift (4th → 5th) happens about 0.03 s before the 75 m line.** In a real car each shift costs time, so the final drive ratio could be tuned to finish the Acceleration event in 4th gear.

### Level 2 – Load transfer, downforce and braking

#### Traction limit

Under acceleration the rear axle load grows with load transfer, `Fz_r = W_r + D_r + (h/L)·m·a`, which in turn raises the traction limit. Instead of breaking this algebraic loop with a delay, the limit is solved in closed form from `F = μ·Fz_r` and `m·a = F − F_res`:

```
F_grip = μ·(W_r + D_r − (h/L)·F_res) / (1 − μ·h/L)
```

The `1 − μ·h/L` term captures the "cascade" effect: more drive force loads the rear axle, which allows more drive force.

| KPI | Level 1 | Level 2 |
|---|---|---|
| 0–100 km/h | 4.32 s | **3.75 s** |
| 75 m (FS Acceleration event) | 4.58 s | **4.19 s**, 104.9 km/h at the line |
| Traction limit at standstill | 2266 N | **3193 N** |
| Top speed | 132.3 km/h | 132.3 km/h (rev limiter) |

![Tractive force diagram – Level 2](docs/level2_force_diagram.png)

#### Braking from 100 km/h

The driver brakes at the threshold of the first axle reaching its grip limit (threshold braking, no ABS in Formula Student) with a fixed brake bias. Load transfer moves load to the front axle; the axle limits are again solved in closed form:

```
front axle limiting:  F = μ·(Fz_f0 + (h/L)·F_res) / (bias − μ·h/L)
rear axle limiting:   F = μ·(Fz_r0 − (h/L)·F_res) / (1 − bias + μ·h/L)
```

The analytical lower bound is the braking distance with an ideal (variable) brake distribution, where both axles are at their limit at all times and `m·d = μ·(m·g + D) + F_res`.

| KPI (bias 65 % front, `run_braking.m`) | Result |
|---|---|
| Braking distance 100–0 km/h | 23.90 m |
| Ideal-bias lower bound | 20.02 m (+19.4 %) |
| Braking time | 1.86 s |
| Peak deceleration | 2.06 g |
| Limiting axle | rear, 100 % of braking time |

Deceleration drops from 2.06 g to about 1.3 g as speed and downforce decrease; the front axle load grows and the rear axle load drops accordingly.

![Braking from 100 km/h](docs/level2_braking.png)

#### Optimal brake bias

`run_brake_bias_sweep.m` repeats the manoeuvre for a front brake bias between 60 % and 85 %:

| Result | Value |
|---|---|
| Optimal front bias | 76 % |
| Shortest braking distance | 20.27 m |
| Ideal-bias lower bound | 20.02 m (+1.3 %) |

![Brake bias sweep](docs/level2_bias_sweep.png)

**Observations**

- **Load transfer and downforce improve the launch by 0.57 s on 0–100 km/h.** The traction limit at standstill rises by about 40 %, so the car is now traction-limited only in 1st gear, between about 18 and 45 km/h; from 2nd gear onwards it is engine-limited.
- **Below about 18 km/h the launch is limited by the engine, not by grip.** At low engine speed the torque map (held at 40 Nm below 2500 rpm to represent clutch slip) gives less force than the tyres could transmit. A higher launch rpm, i.e. a launch control strategy, would be the next improvement.
- **A 65 % front bias is far from optimal for this car.** The rear axle locks first during the whole stop; moving the bias to 76 % front shortens the braking distance by 3.6 m (−15 %).
- **The V-shaped curve shows which axle limits the stop.** Below the optimum the rear axle is limiting, above it the front axle.
- **A fixed bias cannot reach the ideal distribution.** The ideal front share changes with speed: downforce loads mostly the rear axle at high speed, while the strong deceleration moves load forwards. The best fixed bias stays 1.3 % above the ideal bound; this is why race cars have a driver-adjustable brake balance.

### Level 3 – Lateral dynamics (single-track model)

The bicycle model has two states, lateral velocity `vy` and yaw rate `r`:

```
m·(v̇y + vx·r) = Fyf + Fyr            αf = δ − (vy + a·r)/vx
Iz·ṙ          = a·Fyf − b·Fyr        αr =   − (vy − b·r)/vx
Fy = Cα·α  (linear tyre)
```

`run_step_steer.m` applies a 0.5° road-wheel steer step at constant speed in `Lateral_Harness.slx` and compares the simulation with three analytical references: the exact transient solution `x(t) = A⁻¹(e^{At} − I)·B·δ` (matrix exponential), the steady-state yaw gain `r/δ = vx / (L + K·vx²)`, and the natural frequency and damping from the eigenvalues of `A`.

| vx [km/h] | r steady state, sim [deg/s] | r steady state, analytical [deg/s] | max transient error | ωn [rad/s] | ζ [-] |
|---|---|---|---|---|---|
| 36 | 3.178 | 3.178 | < 0.001 % | 50.1 | 1.02 |
| 54 | 4.610 | 4.610 | < 0.001 % | 34.0 | 1.00 |
| 72 | 5.874 | 5.874 | < 0.001 % | 26.1 | 0.98 |
| 90 | 6.947 | 6.947 | < 0.001 % | 21.5 | 0.95 |
| 108 | 7.822 | 7.822 | < 0.001 % | 18.5 | 0.92 |

Understeer gradient: **0.24 deg/g**; characteristic speed: **215 km/h**.

![Step steer response](docs/level3_step_response.png)

![Yaw rate gain vs speed](docs/level3_yaw_gain.png)

**Observations**

- **The car is a mild understeerer.** Its yaw gain lies below the neutral-steer line `v/L` and the gap grows with speed.
- **The characteristic speed (215 km/h) is well above the top speed (132 km/h).** Across the whole operating range the yaw response keeps increasing with speed, so the car stays responsive and predictable; the maximum yaw gain is never reached on track.
- **Damping decreases with speed.** The response is overdamped at 36 km/h (ζ = 1.02) and shows a small overshoot at 108 km/h (ζ = 0.92), the classic behaviour of the single-track model.
- **The simulation matches the exact solution of the linear model.** The remaining difference comes only from the solver tolerance, which confirms that the block diagram implements the equations of motion correctly.

## Assumptions and limitations

- Point-mass vehicle: no pitch dynamics and no suspension. Longitudinal load transfer is quasi-static (Level 2).
- Aerodynamic drag acts at the centre of gravity; downforce is split between axles with a constant aero balance.
- Rolling resistance does not increase with downforce.
- Constant tyre friction coefficient, independent of vertical load; no tyre slip dynamics.
- Representative engine torque curve, scaled to published Formula Student data for a restricted KTM 690; not measured dyno data.
- Below the lowest breakpoint of the torque map (2500 rpm) the torque is held constant, as a simple representation of clutch slip at launch.
- Instantaneous gear shifts, with no torque interruption. Constant driveline efficiency.
- Rev limiter modelled as a hard on/off torque cut; zero-crossing detection is disabled on the limiter Switch block to avoid chattering, with a maximum solver step size of 1 ms.
- Threshold braking: the driver modulates the pedal so that the first axle is exactly at its grip limit; wheel lock-up and the drop from static to sliding friction are not modelled.
- Lateral model (Level 3): constant forward speed, linear tyres (valid only for small slip angles), no lateral load transfer, no roll, no aerodynamic effects on the lateral dynamics. Yaw inertia and cornering stiffnesses are representative values, not measured data.
- Driver and gear-shift logic run as discrete-time logic at 1 kHz (zero-order hold on their inputs), as in a real ECU. Evaluating them in continuous time caused the variable-step solver to stall at the braking threshold.

## Roadmap

- Integration of the lateral model into `RaceCar.slx` (combined longitudinal and lateral dynamics)
- Automated regression tests with the MATLAB unit test framework
- Launch control strategy (the launch below 18 km/h is engine-limited)
- Pacejka tyre model with wheel rotational dynamics and longitudinal slip
- Four-wheel model with lateral load transfer
- Suspension (quarter-car, then 7-DOF ride model)
- Track and path following for lap time simulation
- Driver-in-the-loop with a physical steering wheel and pedals

## Author

Filippo Ricci – M.Sc. Mechanical Engineering (Aarhus University), former Head of Cockpit at Scuderia Tor Vergata (Formula Student).