# RaceCarSim

A modular Simulink model of a Formula Student race car, built step by step from a simple point-mass model towards a more complete vehicle dynamics simulation. Each level adds one physical module and is validated against an analytical reference before moving on.

The reference vehicle is a generic Formula Student car powered by a restricted KTM 690 single-cylinder engine.

## Repository structure

```
RaceCarSim/
├── models/        RaceCar.slx – Simulink model
├── params/        params_base.m – all vehicle parameters (SI units)
├── scripts/       run_acceleration.m – runs the simulation, KPIs and plots
├── tests/         automated validation checks
├── docs/          figures and documentation
└── RaceCarSim.prj – MATLAB project (open this first)
```

## How to run

1. Open `RaceCarSim.prj` in MATLAB (tested with R2025b).
2. Run `run_acceleration` in the Command Window.

Parameters are loaded automatically by the model's `InitFcn` callback; no numeric values are hard-coded in the blocks.

## Model architecture

| Subsystem | Inputs | Outputs | Content |
|---|---|---|---|
| `Powertrain` | `v` | `F_drive` | Gear shift logic, engine speed, torque map, rev limiter, wheel force, traction limit |
| `Vehicle_Longitudinal` | `F_drive` | `v` | Newton's second law, aerodynamic drag, rolling resistance |

## Development levels

- [x] **Level 0** – Longitudinal point-mass model with constant traction force. Validated against the analytical top speed.
- [x] **Level 1** – Powertrain: KTM 690 torque map, 6-speed gearbox, shift logic with hysteresis, rev limiter, static traction limit. Validated against an analytical tractive force diagram.
- [ ] **Level 2** – Longitudinal load transfer, aerodynamic downforce, braking with brake bias.
- [ ] **Level 3** – Lateral dynamics: linear single-track (bicycle) model.
- [ ] **Level 4** – Integrated model with a driver model.

## Validation

Each level is checked against an analytical reference computed independently from the same parameters before the next module is added.

### Level 0 – Point mass with constant force

With a constant traction force the top speed has a closed-form solution, reached when the traction force equals the sum of aerodynamic drag and rolling resistance:

```
F_drive = ½·ρ·CdA·v_max² + Crr·m·g
```

The simulated speed converges asymptotically to this value.

### Level 1 – Powertrain and traction limit

Standing start at full throttle (`run_acceleration.m`):

| KPI | Result |
|---|---|
| 0–100 km/h | 4.32 s |
| 75 m (FS Acceleration event) | 4.58 s, 103.0 km/h at the line |
| Top speed – simulated | 132.3 km/h |
| Top speed – analytical | 132.3 km/h |
| Static traction limit (rear axle) | 2266 N |

The analytical reference is a tractive force diagram built directly from the torque map, gear ratios and tyre grip. The simulated wheel force (red) lies on the envelope at every speed: on the traction limit in 1st and 2nd gear, then on the force curve of the engaged gear, jumping between curves at each upshift.

![Tractive force diagram](docs/level1_force_diagram.png)

Speed, gear and engine speed during the run. Upshifts occur at 8800 rpm; after each upshift the engine speed drops by the ratio between consecutive gears, and the car finally settles on the rev limiter in 6th gear.

![Time histories](docs/level1_time_histories.png)

### Engineering observations

- **The car is traction-limited up to about 64 km/h.** In 1st and 2nd gear the engine could deliver more force than the rear tyres can transmit, so lower ratios would not improve the launch; grip and rear load (Level 2) matter more.
- **Top speed is set by the rev limiter, not by drag.** In 6th gear at 9000 rpm the available force still exceeds the resistance. Since both the analytical and simulated top speeds are fixed by the limiter, their agreement is expected; the force diagram is the stronger check of the model.
- **An upshift (4th → 5th) happens about 0.03 s before the 75 m line.** In a real car each shift costs time, so the final drive ratio could be tuned to finish the Acceleration event in 4th gear.

## Assumptions and limitations

- Point-mass vehicle: no pitch, no suspension, no load transfer (Level 1).
- Traction limit based on the static rear axle load only.
- Representative engine torque curve, scaled to published Formula Student data for a restricted KTM 690; not measured dyno data.
- Below the lowest breakpoint of the torque map (2500 rpm) the torque is held constant, as a simple representation of clutch slip at launch.
- Instantaneous gear shifts, with no torque interruption.
- Constant driveline efficiency.
- Rev limiter modelled as a hard on/off torque cut; zero-crossing detection is disabled on the limiter Switch block to avoid chattering, with a maximum solver step size of 1 ms.

## Roadmap

- Pacejka tyre model with wheel rotational dynamics and longitudinal slip
- Four-wheel model with lateral load transfer
- Suspension (quarter-car, then 7-DOF ride model)
- Track and path following for lap time simulation
- Driver-in-the-loop with a physical steering wheel and pedals