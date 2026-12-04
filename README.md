# UAV Obstacle Avoidance & Optical Flow Navigation

A modular **MATLAB** simulation framework for bio-inspired **optical flow** balance navigation, **time-to-collision (TTC)** estimation, and reactive obstacle avoidance for UAVs in cluttered environments.

## Features

- **Optical Flow & TTC Estimator** (`src/optical_flow_ttc.m`) — Simulates left/right/front compound-eye optical flow from range & ego-velocity
- **Reactive Avoidance Controller** (`src/reactive_avoidance.m`) — Combines goal-seeking velocity with optical-flow centering and TTC emergency braking
- **Cluttered Forest & Corridor Demo** (`scripts/run_optical_flow_demo.m`) — Visualizes UAV trajectory, obstacle field, and lateral flow balance

## Getting Started

```matlab
run('scripts/run_optical_flow_demo.m')
```

## Author

- **Sailaja Kolluru** ([@sailajasyam](https://github.com/sailajasyam))

## License

MIT License — see [LICENSE](LICENSE).
