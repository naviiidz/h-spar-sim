# H-SPAR Simulation

![H-SPAR front/back](docs/assets/h-spar-front-back.gif)

A ROS2-based hydrodynamic simulation environment for autonomous surface vehicles (ASVs) using Gazebo and the Virtual RobotX (VRX) framework.

![Survey with and without the current acting on the vehicle](docs/assets/hspar-sampling.gif)

*The same survey in Gazebo, in the same time-varying current and particle field: without the current acting on the vehicle (left, VRX baseline) and with it (right, H-SPAR). With it, the vehicle crabs into the current, drifts off its lanes and takes longer; particles within the 5 m sampling radius turn orange.*

## Overview

This project simulates an autonomous surface vehicle in a water environment with:
- **Gazebo simulation** - Physics-based 3D environment
- **VRX framework** - Marine robotics simulation
- **Water current modeling** - Hydrodynamic damping relative to the local current from velocity field data
- **Lagrangian particles** - Particles carried by the same velocity field, and a pump-based sampling model
- **ROS2 integration** - Full ROS2 middleware support for sensors, actuators, and control

| Folder | Contents |
|---|---|
| [`ros2_ws/src`](ros2_ws/src) | ROS2 packages: current, vehicle control, local planner, particle sampling |
| [`tools/flow_generator`](tools/flow_generator/README.md) | UI that computes a velocity field for a region of a Gazebo world (Thetis/Firedrake) |
| [`tools/particle_simulator`](tools/particle_simulator/README.md) | UI that releases particles in a velocity field and crops the spin-up |
| [`lagrangian_sim`](lagrangian_sim/README.md) | Command-line particle simulation |
| [`rrt-star-planners`](rrt-star-planners/README.md) | Global planners: RRT\*, VF-RRT\* and SVF-RRT\* |
| [`tools/post_processing`](tools/post_processing/README.md) | Trajectory plots and metrics |
| [`data`](data/README.md) | Planned paths, USV trajectories, metrics and sampling results of the paper |

## Prerequisites

- **ROS2 Jazzy** (or compatible version)
- **Gazebo** (installed via VRX)
- **Python 3.10+**
- **colcon** build system
- **numpy**, **matplotlib** (with Tk)
- **Firedrake, Thetis and gmsh** - Only to compute new velocity fields

## Installation

### 1. Clone the Repository

```bash
git clone https://github.com/naviiidz/h-spar-sim.git
cd h-spar-sim
```

The ROS2 nodes find the repository from their install folder or the working directory. If the workspace is installed elsewhere, set `HSPAR_ROOT`:

```bash
export HSPAR_ROOT=/path/to/h-spar-sim
```

### 2. Install VRX Simulator

Follow the official VRX installation guide:
https://github.com/osrf/vrx

H-SPAR needs a patched VRX in which the WAM-V hydrodynamic damping acts on
the velocity relative to the water current. Clone it from the fork into the
workspace:

```bash
git clone -b hspar-current https://github.com/naviiidz/vrx.git ros2_ws/src/vrx
```

### 3. Build the Workspace

```bash
cd ros2_ws
colcon build --merge-install
source install/setup.bash
cd ..
```

Source `ros2_ws/install/setup.bash` in every new terminal. Run the commands below from the repository root.

## Architecture

### Main Components

**1. Gazebo/VRX** - Physics simulation environment
- Simulates the ASV in water
- Applies forces and torques to the vehicle
- Publishes sensor data and pose information

**2. drag_query Service** - Water current lookup
- Reads the velocity field (VTU snapshots in `velocity_fields/<field>/raw`)
- Interpolates linearly within each triangle and in time, as for the particles
- Returns the current velocity at the vehicle position (world frame)
- Provides the current via ROS2 service interface

**3. Current Bridge** - Current input to Gazebo
- Bridges `/wamv/water_current` from ROS2 to Gazebo
- The patched VRX hydrodynamics plugin applies damping to the velocity relative to the water

**4. USV Bringup** - Vehicle initialization
- Publishes vehicle pose in Gazebo coordinates
- Initializes actuators and sensors

## Usage Workflow

### Step 0: Prepare a Velocity Field and Particles

Velocity fields and particle trajectories are not stored in the repository. Create them once. The meshes and solver settings of the paper's fields are in `meshes/` (see [`data/README.md`](data/README.md)).

1. Compute a velocity field with the [flow generator](tools/flow_generator/README.md): `tools/flow_generator/launch.sh`. It is written to `velocity_fields/<name>/`.
2. Open the field in the [particle simulator](tools/particle_simulator/README.md): `python3 tools/particle_simulator/app.py`. **Crop the spin-up** writes `velocity_fields/<name>_from<T>s`, which starts after the spin-up.
3. Load the cropped field and release particles. The trajectories are written to `lagrangian_sim/outputs/<field>/<name>.csv`.

The field and the particles must cover the start offset (1200 s by default) plus the mission time.

### Step 1: Start the Gazebo Simulation

```bash
ros2 launch vrx_gz competition.launch.py world:=sydney_regatta
```

This launches:
- Gazebo with the Sydney Regatta environment
- VRX plugins and simulation world

The vehicle starts at (−170, 192), the first waypoint of the `survey` preset. Set another start with `spawn_x`, `spawn_y` and `spawn_yaw`, for example `spawn_x:=-400.0 spawn_y:=200.0` for the global planners.

### Step 2: Bridge Front- and Back-end 

```bash
ros2 launch h_spar_experiments experiment1.launch.py field:=<field>
```

| Argument | Meaning | Default |
|---|---|---|
| `field` | folder in `velocity_fields/` | `sydney_regatta_roi_from1326s` |
| `field_time_offset_s` | field time when the Gazebo clock reads 0 | 1200 |
| `current_enabled` | `false`: no current on the vehicle (VRX baseline) | `true` |

This launch file starts:
- `ros_gz_bridge` to forward the water current into Gazebo
- `drag_query_server` to provide the current velocity
- `usv_bringup.launch.py` from `usv_control` for vehicle bringup
- `drag_force_node` to query the current and publish it on `/wamv/water_current`

### Step 3: Launch DWA planner

```bash
ros2 launch usv_planners dwa_planner.launch.py
```

This launch file starts the `simple_dwa_planner` node and a `path_visualizer` node, with simulation time enabled by default. The planner runs at 50 Hz, receives goals on `/goal_pose` and publishes velocity commands on `/wamv/cmd_vel`.

### Step 4: Bridge Global and Local Planners

```bash
ros2 run usv_planners sequential_goal_sender --preset survey
```

This script sends a preset sequence of navigation goals to the planner. Survey patrol presets are available at 0 degrees (`survey`), 45 degrees (`survey_45`), and 90 degrees (`survey_90`).

To follow a path from the [global planners](rrt-star-planners/README.md), pass its waypoint file:

```bash
ros2 run usv_planners sequential_goal_sender --preset astar_wp_file \
  rrt-star-planners/lookup_tables/<map>/output/<planner>_waypoints_seed<N>.csv
```

The presets `rrt`, `vf-rrt` and `svf-rrt` are fixed example paths from an earlier version of the planners.

### Step 5: Run Particle Sampling Mechanism

```bash
ros2 run particle_sampling particle_sampling_node --ros-args \
  -p csv_path:=lagrangian_sim/outputs/<field>/<name>.csv \
  -p probabilistic_sampling:=true -p seed:=1 -p particle_time_offset_s:=1200.0
```

Particle sampling parameters:

- `probabilistic_sampling`: `true` captures each particle within `sampling_radius` of the USV with probability 1 − exp(−λΔt) per step, with λ = Q / (π r_s² h); `false` (default) samples every particle within `sampling_radius`. Each particle is sampled at most once.
- `sampling_radius`: radius r_s of the sampling region, in meters (default 5).
- `pump_flow_m3h`, `intake_layer_m`: pump flow rate Q (default 25 m³/h) and intake layer thickness h (default 0.1 m).
- `seed`: seed of the capture draws; record it with the results.
- `particle_time_offset_s`: particle (CSV) time when the Gazebo clock reads 0, so that particles have spread before the mission starts (default 1200 s). Use the same value as `field_time_offset_s` of `drag_query_server` when the particles were generated on that field from its start.

On shutdown the node writes, next to `report_path`, the first-sampled particles (`.csv`), a summary with the encountered, sampled and expected sampled counts (`_summary.json`), and a 1 s time series of the particles in the sampling region and the running counts (`_timeseries.csv`).

## References

- [VRX GitHub](https://github.com/osrf/vrx)
- [ROS2 Documentation](https://docs.ros.org/)
- [Gazebo Documentation](https://gazebosim.org/)

## License

This project is licensed under the [MIT License](LICENSE).
