# H-SPAR Experiments Package

Experiment nodes and launch files for the H-SPAR autonomous surface vehicle platform.

## Purpose

This package contains:
- `drag_force_node`: queries the current at the vehicle from `drag_query` and publishes it on `/wamv/water_current` at 10 Hz
- `experiment1.launch.py`: starts the current service, the bridge to Gazebo, the vehicle bringup and `drag_force_node`. It is used for both experiments of the H-SPAR paper
