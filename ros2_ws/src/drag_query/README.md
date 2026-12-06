# drag_query

A ROS2 service that returns the water current velocity at the vehicle.

The drag itself is not computed here. The current is sent to Gazebo, where the patched VRX `SimpleHydrodynamics` plugin applies the hull damping to the velocity relative to the water. The service keeps its original name, `get_drag_force`.

## Service Definition

**Service**: `get_drag_force` (`drag_query/srv/GetDragForce`)

**Request**:
- `float64 timestamp` - Gazebo time (s)
- `float64 x`, `float64 y` - Vehicle position, world frame (m)
- `float64 theta` - Vehicle heading (rad), not used

**Response**:
- `float64 vx`, `float64 vy` - Current velocity, world frame (m/s)

The velocity is interpolated linearly within each triangle of the mesh and linearly in time, with the same reader as the particles (`tools/particle_simulator/engine.py`). It is zero outside the mesh. After the end of the field, the last snapshot is held.

## Parameters

| Parameter | Meaning | Default |
|---|---|---|
| `field` | folder in `velocity_fields/` | `sydney_regatta_roi_from1326s` |
| `field_time_offset_s` | field time when the Gazebo clock reads 0 | 1200 |
| `current_enabled` | `false`: return zero velocity (VRX baseline) | `true` |
| `repo_root` | repository folder | `$HSPAR_ROOT`, else found from the install folder or the working directory |

## Running

```bash
# Start the server
ros2 run drag_query drag_query_server.py --ros-args -p field:=<field>

# Call the service (in another terminal)
ros2 service call /get_drag_force drag_query/srv/GetDragForce "{timestamp: 200.0, x: -160.0, y: 210.0, theta: 0.0}"
```
