# Simulation Data

Data behind the results of the H-SPAR paper. All positions are in the Gazebo world frame, in meters. Folders named `inflow_<U>` are for a mean inflow velocity of U m/s.

The velocity fields and the particle trajectories are not included because of their size (several GB). The meshes and solver settings are in `meshes/`, so they can be recomputed (see below).

```text
experiment1/
  inflow_<U>/planned/          # waypoints of each planner and seed
  inflow_<U>/executed/         # recorded USV trajectory of each run
  inflow_<U>/metrics.csv       # path length, upstream cost, mission time and deviation per run
  planner_stats.csv            # planning time and tree size per run
experiment2/
  executed/no_current/         # USV trajectories without current (VRX baseline)
  executed/inflow_<U>_<field>/ # USV trajectories with current, for sweeps at 0, 45 and 90 degrees
  sampling.csv                 # encountered and expected sampled particles of every configuration
```

`<field>` is `uniform` (constant in space and time), `steady` (time average of the H-SPAR field) or `hspar` (full time-varying field).

## Trajectory Columns

- `sim_time_sec`: Gazebo time. The field time is 1200 s + Gazebo time.
- `mission_time_sec`: time since the start of the mission.
- `x_ned`, `y_ned`, `z_ned`: USV position. Despite the column names, these are world-frame coordinates.
- `yaw_rad`, `yaw_deg`: heading.

## Recomputing a Velocity Field

| Mean inflow | Mesh and settings | Crop the spin-up at |
|---|---|---|
| 0.25 m/s | `meshes/sydney_regatta_roi_u025` | 1926 s |
| 0.5 m/s | `meshes/sydney_regatta_roi` | 1326 s |
| 1 m/s | `meshes/sydney_regatta_roi_u100` | 1326 s |

```bash
python tools/flow_generator/run_flow.py meshes/sydney_regatta_roi/region.json   # Firedrake Python
```

Then crop the spin-up with the [particle simulator](../tools/particle_simulator/README.md).
