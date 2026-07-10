# palp_trajectory_planning

Perception-aware full body trajectory planning for ground based robots. See the
[repository README](../README.md) for the algorithm, the paper and the runtime
interface.

## Libraries

| Target | Content |
|---|---|
| `palp_trajectory_planning_core` | Pure algorithm: trajectory generators (`FullBodyTrajectoryGenerator`, `simple_trajectory_generator`), the trajectory search (`FullBodyTrajectorySearch`, `simple_scored_sampling_planner`, `DWAPlanner`, `PATrajectoryPlanner`), cost functions (obstacle, goal/path via `map_grid`, oscillation, twirling, `POI…`/`CoVisibility…FullBodyTrajectoryCostFunction`), the cost map model (`costmap_2d/`) and the 3D feature map (`FeatureMap3D`, `RobotCentricIntensityOcTree`). No ROS runtime dependency — only ROS message types and logging. |
| `palp_trajectory_planning_ros` | ROS runtime layer: the `*ROS` wrappers in the `ros/` include subdirectories (`PATrajectoryPlannerROS`, `DWAPlannerROS`, `Costmap2DROS`, `FeatureMap3DROS`, `LocalPlannerUtilROS`, odometry helpers, visualizers, `PathSubscriber`) that subscribe to inputs, handle parameters (rosparam_handler / dynamic_reconfigure, declared in `cfg/*.params`) and publish results. |

The `costmap_2d` model and the `base_local_planner`/`dwa_local_planner`-derived
parts originate from the [ROS navigation stack](https://github.com/ros-planning/navigation)
and were refactored to separate the ROS runtime from the implementation; those
files keep their BSD license headers.

## Nodes

| Node | Purpose |
|---|---|
| `pa_trajectory_planner` | The perception-aware planner: `follow_path` action server, publishes `cmd_vel` + `pan_tilt_cmd`. |
| `trajectory_planner` | Baseline body-only DWA planner: `follow_path` action server, publishes `cmd_vel`. |
| `occupancy_feature_map_3D` | Builds and publishes the robot-centric 3D feature map from camera corner detections. |
| `full_body_path_visualizer` | Publishes a `MarkerArray` visualizing the driven full body path. |
| `nav_to_imu_publisher` | tf utility that republishes the transform between navigation and IMU/camera frames. |

## Tests

```bash
catkin test palp_trajectory_planning
```

- `test_trajectory_planning` contains unit and regression tests for the cost
  functions, the trajectory generator/search and the full planner, including
  regression scenarios on a cost map recorded on Mt. Etna and an L-shaped
  feature wall. It consumes the fixtures committed in `test/data/` and writes
  its results (trajectories, explored candidates, feature maps) as bagfiles to
  `test/data/output/`, which the downstream
  [`palp_visualization`](../palp_visualization/) package renders into plots.
- `helpers_test_write_data` is **not a registered test** but a fixture
  generator: it regenerates the committed maps/bags in `test/data/` (grid
  maps, feature maps, footprint yaml). Run it manually after changing the
  fixture generation, from the package root:

  ```bash
  cd palp_trajectory_planning
  <devel_space>/lib/palp_trajectory_planning/helpers_test_write_data
  ```

Tests run with the package source directory as working directory; all data
paths are relative to it.
