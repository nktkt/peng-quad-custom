# Peng Quad Custom - Quadrotor PID Simulation with Hot-Reload

A customized quadrotor simulation built on top of [Peng](https://github.com/makeecat/Peng), featuring PID gain hot-reloading, wind disturbance modeling, and real-time 3D visualization via [rerun.io](https://rerun.io).

## Features

- **Hover & Waypoint Navigation** - Pre-configured flight plan: takeoff to (0, 0, 1m), stable hover, square waypoint pattern, return, and landing
- **PID Hot-Reload** - Edit YAML config during simulation to tune PID gains in real-time (checked every 0.5s)
- **Wind Disturbance** - Constant base wind + sinusoidal gusts applied as external forces to test controller robustness
- **3D Visualization** - Real-time drone trajectory, attitude, and sensor data via rerun.io
- **RK4 Integration** - 4th-order Runge-Kutta for accurate dynamics simulation
- **ESP32-Ready Architecture** - Core control logic designed for embedded target portability (`thumbv7em-none-eabihf`)

## Performance Targets

| Metric | Target |
|--------|--------|
| Hover stabilization | < 5 seconds |
| Attitude error | < 3 degrees |
| Control frequency | 200 Hz |
| Simulation frequency | 1000 Hz |

## Prerequisites

- Rust 1.88+
- [rerun-cli](https://www.rerun.io/docs/getting-started/installing-viewer) (same major version as the `rerun` crate dependency)

```bash
rustup target add thumbv7em-none-eabihf
cargo install rerun-cli
```

## Quick Start

```bash
# Run with custom hover config (opens rerun viewer automatically)
cargo run --release -- config/custom_hover.yaml

# Run with default Peng config
cargo run --release
```

## PID Hot-Reload

While the simulation is running, edit the `pid_controller` section in your config YAML:

```yaml
pid_controller:
  pos_gains:
    kp: [10.0, 10.0, 15.0]   # Position proportional
    kd: [5.0, 5.0, 8.0]      # Position derivative
    ki: [0.5, 0.5, 1.0]      # Position integral
  att_gains:
    kp: [2.0, 2.0, 1.5]      # Attitude proportional
    kd: [0.2, 0.2, 0.15]     # Attitude derivative
    ki: [0.1, 0.1, 0.05]     # Attitude integral
```

Save the file and the simulator will detect changes within 0.5 seconds, logging:

```
[HOT-RELOAD] PID gains updated at t=5.50s | pos_kp=[10.0, 10.0, 15.0] att_kp=[2.0, 2.0, 1.5]
```

## Wind Disturbance Model

The simulation applies continuous wind disturbance to test PID robustness:

- **Base wind**: 0.5 m/s in X-axis (constant)
- **Gusts**: Sinusoidal perturbations (0.3 m/s amplitude, 0.2 Hz) on all axes with phase offsets

## Flight Plan (`config/custom_hover.yaml`)

| Phase | Time | Maneuver |
|-------|------|----------|
| 1 | 0.5s | Takeoff to (0, 0, 1m) via minimum jerk trajectory |
| 2 | 5.0s | Hover hold at target altitude |
| 3 | 10.0s | Square waypoint pattern at ~1m altitude |
| 4 | 25.0s | Return to origin hover |
| 5 | 28.0s | Landing |

## Project Structure

```
config/
  quad.yaml             # Default Peng configuration
  custom_hover.yaml     # Custom hover + waypoint + wind config
src/
  main.rs               # Entry point with hot-reload & wind disturbance
  lib.rs                # Core quadrotor dynamics, PID, planners (from Peng)
  config.rs             # YAML config deserialization
```

## Acknowledgments

Based on [Peng](https://github.com/makeecat/Peng) by Yang Zhou - a minimal quadrotor autonomy framework. Licensed under MIT / Apache-2.0.
