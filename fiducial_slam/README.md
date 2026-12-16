## fiducial_slam fiducial_slam_node.py

This node performs 3D Simultaneous Localization and Mapping (SLAM) from the 
fiducial transforms. For the mapping part, pairs of transforms are combined
to determine the position of fiducials based on existing observations.
For the localization part, fiducial transforms are combined with fiducial poses
to estimate the camera pose (and hence the robot pose).

Documentation is [on the ROS wiki](http://wiki.ros.org/fiducial_slam).

## Nodes

### fiducial_slam

`fiducial_slam` receives fiducial poses from
[aruco_detect](../aruco_detect/README.md) and combines them to build a
map of fiducial locations and estimate the robot's pose.

#### Subscribed Topics

- `/fiducial_transforms` (`fiducial_msgs/FiducialTransformArray`):
  Poses of observed fiducials relative to the camera.
- `/tf` (`tf2_msgs/TFMessage`):
  Transforms between `base_frame`, `odom_frame`, and the camera frame.

#### Published Topics

- `/fiducial_pose` (`geometry_msgs/PoseWithCovarianceStamped`):
  Robot's estimated pose in the map, with covariance.
- `/fiducial_slam/camera_pose` (`geometry_msgs/PoseWithCovarianceStamped`):
  Camera's estimated pose in the map, with covariance.
- `/fiducials` (`visualization_msgs/Marker`):
  Markers showing the map for visualization in RViz.
- `/fiducial_map` (`fiducial_msgs/FiducialMapEntryArray`):
  The current state of the fiducial map.
- `/tf` (`tf2_msgs/TFMessage`):
  Published `map` → `odom` (or `map` → `base_frame`) transform.

#### Services

- `clear_map` (`std_srvs/Empty`):
  Clears the map and enables auto-initialization.
- `add_fiducial` (`fiducial_slam/AddFiducial`):
  Requests adding a specific fiducial ID to the map.

#### Parameters

- `map_file` (`string`, default: `$HOME/.ros/slam/map.txt`): Path to the
  file containing the generated map.
- `initial_map_file` (`string`, default: `""`): Optional path to an
  initial map file.
- `odom_frame` (`string`, default: `"odom"`): If set to a non-empty
  string, localization is published as a correction to odometry (`map` →
  `odom`), rather than directly as `map` → `base_frame`.
- `map_frame` (`string`, default: `"map"`): The name of the map (world)
  frame.
- `base_frame` (`string`, default: `"base_footprint"`): The child frame
  for the robot pose estimate.
- `publish_tf` (`bool`, default: `true`): Whether to publish the TF
  transform.
- `future_date_transforms` (`double`, default: `0.1`): Time (in seconds)
  by which to post-date published transforms so they remain valid into the
  near future.
- `publish_6dof_pose` (`bool`, default: `false`): If `true`, unmodified
  6DOF poses are published; otherwise poses are constrained to zero `z`
  translation and yaw-only rotation.
- `read_only_map` (`bool`, default: `false`): If `true`, the map is not
  modified and only localization is performed.
- `tf_publish_interval` (`float`, default: `1.0`): Interval (in seconds)
  at which transforms are republished even if no fiducials are observed.
- `systematic_error` (`double`, default: `0.01`): Systematic error term
  used in observation variance calculation.
- `use_fiducial_area_as_weight` (`bool`, default: `false`): Use marker
  pixel area instead of reprojection error for observation weighting.
- `weighting_scale` (`double`, default: `1e9`): Scale factor applied to
  observation weights.
- `pose_publish_rate` (`int`, default: `20`): Publish rate (Hz) for
  `/fiducial_pose`.

#### File Formats

The map file is a text file with one line per fiducial ID:

`id x y z pan tilt roll variance numObservations links`

`x`, `y`, and `z` specify the translation of the fiducial from the
origin in meters, and `pan`, `tilt`, and `roll` specify its orientation
in degrees. `variance` and `numObservations` represent the pose
estimate uncertainty and observation count. `links` is a list of the IDs
of fiducials that have been observed at the same time as the current
fiducial. The coordinate frame used is the `map` frame (relative to the
floor), so ceiling-mounted markers will appear rotated accordingly. By
default, the map is saved to `~/.ros/slam/map.txt`.
