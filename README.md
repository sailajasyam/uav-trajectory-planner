# UAV 3D Trajectory Planning & Minimum-Snap Generation

A modular **MATLAB** framework for 3D UAV path planning and smooth dynamically feasible trajectory generation.

## Features

- **3D RRT\* Path Planner** (`src/rrt_star_3d.m`) — Sampling-based obstacle-free 3D waypoint planning with rewiring
- **Minimum-Snap Trajectory Generator** (`src/min_snap_trajectory.m`) — Piecewise 7th-order polynomial trajectory generation with continuous position, velocity, acceleration, and jerk
- **3D Visualization** (`scripts/run_planner_demo.m`) — Plots 3D obstacles, planned waypoints, smooth trajectory, and velocity/acceleration profiles

## Getting Started

```matlab
run('scripts/run_planner_demo.m')
```

## Author

- **Sailaja Kolluru** ([@sailajasyam](https://github.com/sailajasyam))

## License

MIT License — see [LICENSE](LICENSE).
