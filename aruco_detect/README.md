# aruco_detect (ROS 2 Jazzy)

`aruco_detect` detects ArUco markers in an incoming camera image stream,
publishes their 2D image vertices, and estimates 3D camera-to-fiducial
transforms using OpenCV's ArUco detector and `cv::SOLVEPNP_IPPE_SQUARE`.

> **Note:** For new ROS 2 Jazzy / Nav2 deployments, also see
> [fiducial_detect](../fiducial_detect/package.xml), which provides
> zero-copy composable components (`ArucoDetectComponent`,
> `StagDetectComponent`) backed by `fiducial_core`.

## Quick Start

```bash
ros2 launch aruco_detect aruco_detect.launch.py \
  camera:=/camera image:=image_raw transport:=compressed fiducial_len:=0.14
```

## Node: `aruco_detect`

### Subscribed Topics

- `camera/image_raw` (`sensor_msgs/msg/Image` / `sensor_msgs/msg/CompressedImage` via `image_transport`):
  Input camera image stream (transport selected by `image_transport`).
- `camera_info` (`sensor_msgs/msg/CameraInfo`):
  Camera intrinsic matrix and distortion coefficients.
- `fiducial_vertices` (`fiducial_msgs/msg/FiducialArray`):
  Internal/re-usable vertex stream used for pose estimation.
- `ignore_fiducials` (`std_msgs/msg/String`):
  Comma-separated list of fiducial IDs or ranges to ignore at runtime.

### Published Topics

- `fiducial_vertices` (`fiducial_msgs/msg/FiducialArray`):
  Detected 2D image vertices of markers.
- `fiducial_transforms` (`fiducial_msgs/msg/FiducialTransformArray`, or `vision_msgs/msg/Detection2DArray` when `vis_msgs` is `true`):
  Estimated 3D camera-to-marker poses.
- `fiducial_images` (`sensor_msgs/msg/Image` via `image_transport`):
  Annotated debug image with detected markers and axes drawn (when `publish_images` is `true`).
- `/tf` (`tf2_msgs/msg/TFMessage`):
  Broadcasts `fiducial_<id>` transforms when `publish_fiducial_tf` is `true`.

### Services

- `enable_detections` (`std_srvs/srv/SetBool`):
  Enables or disables marker detection at runtime.

### Parameters

#### General Parameters

- `dictionary` (`int`, default: `7` (`DICT_5X5_1000`)): Predefined ArUco
  dictionary ID (`0`–`16`, e.g., `0`=`DICT_4X4_50`, `7`=`DICT_5X5_1000`,
  `16`=`DICT_ARUCO_ORIGINAL`).
- `fiducial_len` (`double`, default: `0.14`): Default side length of a
  marker in meters.
- `fiducial_len_override` (`string`, default: `""`): Comma-separated
  per-ID or range length overrides (e.g., `"1-10: 0.05, 12: 0.06"` or
  `"0.05: 1-10, 0.06: 12"`).
- `ignore_fiducials` (`string`, default: `""`): Comma-separated IDs or
  ranges to ignore (e.g., `"1-10, 12"`).
- `image_transport` (`string`, default: `"raw"`): `image_transport` hint
  for `camera/image_raw` (e.g., `"raw"` or `"compressed"`; launch file
  defaults `transport:=compressed`).
- `publish_images` (`bool`, default: `false`): Publish annotated debug
  images on `fiducial_images`.
- `do_pose_estimation` (`bool`, default: `true`): Estimate 3D marker
  poses from detected corners.
- `publish_fiducial_tf` (`bool`, default: `true`): Broadcast TF frames
  for detected fiducials.
- `vis_msgs` (`bool`, default: `false`): Publish
  `vision_msgs/msg/Detection2DArray` instead of
  `fiducial_msgs/msg/FiducialTransformArray` on `fiducial_transforms`.
- `verbose` (`bool`, default: `false`): Enable verbose pose logging.

#### OpenCV Detection Parameters

- `adaptiveThreshConstant` (`double`, default: `7.0`): Constant
  subtracted from mean during adaptive thresholding.
- `adaptiveThreshWinSizeMax` (`int`, default: `53`): Maximum window size
  for adaptive thresholding.
- `adaptiveThreshWinSizeMin` (`int`, default: `3`): Minimum window size
  for adaptive thresholding.
- `adaptiveThreshWinSizeStep` (`int`, default: `4`): Step size from
  `adaptiveThreshWinSizeMin` to `adaptiveThreshWinSizeMax`.
- `cornerRefinementMaxIterations` (`int`, default: `30`): Maximum
  iterations for corner refinement.
- `cornerRefinementMinAccuracy` (`double`, default: `0.01`): Stop
  accuracy for corner refinement.
- `cornerRefinementWinSize` (`int`, default: `5`): Window size (in
  pixels) for corner refinement.
- `doCornerRefinement` (`bool`, default: `true`): Enable corner
  refinement.
- `cornerRefinementSubPix` (`bool`, default: `true`): Use subpixel
  refinement (when `false`, uses contour refinement).
- `errorCorrectionRate` (`double`, default: `0.6`): Error correction
  rate relative to the dictionary maximum.
- `minCornerDistanceRate` (`double`, default: `0.05`): Minimum distance
  between corners relative to marker perimeter.
- `markerBorderBits` (`int`, default: `1`): Marker border width in bits.
- `maxErroneousBitsInBorderRate` (`double`, default: `0.04`): Maximum
  fraction of erroneous bits allowed in the marker border.
- `minDistanceToBorder` (`int`, default: `3`): Minimum corner distance to
  the image border in pixels.
- `minMarkerDistanceRate` (`double`, default: `0.05`): Minimum mean
  corner distance between two markers (relative to the smaller
  perimeter) before discarding the smaller candidate.
- `minMarkerPerimeterRate` (`double`, default: `0.1`): Minimum marker
  perimeter relative to the maximum image dimension.
- `maxMarkerPerimeterRate` (`double`, default: `4.0`): Maximum marker
  perimeter relative to the maximum image dimension.
- `minOtsuStdDev` (`double`, default: `5.0`): Minimum pixel standard
  deviation required to apply Otsu thresholding during bit decoding.
- `perspectiveRemoveIgnoredMarginPerCell` (`double`, default: `0.13`):
  Margin ratio ignored per cell during bit sampling.
- `perspectiveRemovePixelPerCell` (`int`, default: `8`): Pixels sampled
  per cell dimension when unwarping candidate markers.
- `polygonalApproxAccuracyRate` (`double`, default: `0.01`): Minimum
  polygonal approximation accuracy relative to contour perimeter.
