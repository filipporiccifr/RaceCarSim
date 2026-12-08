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

<!-- Add here the results printed by run_acceleration and the two figures from docs/ -->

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
