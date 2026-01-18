# 1D Rocket Apogee Control Simulator (Python)

This project is a 1-D vertical rocket flight simulator with an air-brake apogee controller, written in Python. It models a sounding-rocket–class vehicle targeting a 30,000 ft apogee and includes noisy sensors, and Monte Carlo analysis under parameter uncertainty.

## Features

- 1-D vertical dynamics with:
  - variable mass (propellant burn-off),
  - thrust curve,
  - drag with baseline body Cd and deployable air-brake contribution,
  - atmosphere model (density vs altitude), gravity.
- RK4 integrator for the equations of motion.
- Apogee control:
  - PI controller on **predicted apogee**,
  - onboard apogee prediction via a small RK4 forward simulation (assuming future coast with no air brake extension, and can be configured to assuem future coast in current configuration),
  - optional noisy altitude/velocity measurements to mimic sensors.
- Robustness analysis:
  - correlated uncertainties in thrust, burn time, mass, Cd, and air density,
  - Monte Carlo runs with distribution of achieved apogees,
  - visualization of mean / median / spread vs 30k ft target.

## Project structure

```text
rocket-flight-sim/
├─ main_single.py          # single deterministic flight, time histories
├─ main_monte_carlo.py     # Monte Carlo apogee distribution
├─ rocket_sim/
│  ├─ params.py            # vehicle + environment parameters
│  ├─ dynamics.py          # 1D equations of motion
│  ├─ sim_runner.py        # RK4 time stepping, measurement noise
│  ├─ controller.py        # apogee PI controller and policy factory
│  ├─ predictor.py         # RK-based apogee predictor for controller
│  └─ analysis.py          # Monte Carlo utilities
└─ figures/                # example plots
