## aruco_detect aruco_detect

This node finds aruco markers in images stream and publishes their vertices
(corner points) and estimates 3D transforms from the camera to the fiducials.
It is based on the [Aruco](http://docs.opencv.org/trunk/d5/dae/tutorial_aruco_detection.html)
contributed module to OpenCV. It is an alternative to fiducial_detect

Documentation is in [the ROS wiki page](http://wiki.ros.org/aruco_detect).

## Nodes

### aruco_detect

`aruco_detect` detects the pose of
[ArUco markers](https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html).

#### Subscribed Topics

- `camera` (`sensor_msgs/Image` / `sensor_msgs/CompressedImage` via `image_transport`):
  The input camera image stream (typically remapped from `/camera/compressed`).
- `camera_info` (`sensor_msgs/CameraInfo`):
  The intrinsic parameters of the camera used to acquire the images.
- `fiducial_vertices` (`fiducial_msgs/FiducialArray`):
  Detected fiducial vertices used for 3D pose estimation.
- `ignore_fiducials` (`std_msgs/String`):
  Comma-separated list of fiducial IDs or ranges to ignore at runtime.

#### Published Topics

- `fiducial_vertices` (`fiducial_msgs/FiducialArray`):
  The 2D image vertices of detected fiducials.
- `fiducial_transforms` (`fiducial_msgs/FiducialTransformArray`, or `vision_msgs/Detection2DArray` when `~vis_msgs` is `true`):
  The transforms showing the pose of the fiducials relative to the camera.
- `/fiducial_images` (`sensor_msgs/Image` via `image_transport`):
  Annotated debug image with detected markers drawn (published when `~publish_images` is `true`).

#### Services

- `enable_detections` (`std_srvs/SetBool`):
  Enables or disables ArUco detection dynamically.

#### Parameters

There are two categories of ROS parameters that can be used to configure
the `aruco_detect` node: general and detection.

##### General parameters

- `~dictionary` (`int`, default: `7` (`DICT_5X5_1000`)): The ArUco
  dictionary to use. Possible values: `0` (`DICT_4X4_50`), `1` (`DICT_4X4_100`),
  `2` (`DICT_4X4_250`), `3` (`DICT_4X4_1000`), `4` (`DICT_5X5_50`), `5`
  (`DICT_5X5_100`), `6` (`DICT_5X5_250`), `7` (`DICT_5X5_1000`), `8` (`DICT_6X6_50`),
  `9` (`DICT_6X6_100`), `10` (`DICT_6X6_250`), `11` (`DICT_6X6_1000`), `12`
  (`DICT_7X7_50`), `13` (`DICT_7X7_100`), `14` (`DICT_7X7_250`), `15`
  (`DICT_7X7_1000`), `16` (`DICT_ARUCO_ORIGINAL`).
- `~fiducial_len` (`double`, default: `0.14`): The length of one side of
  a fiducial in meters, used by pose estimation.
- `~fiducial_len_override` (`string`, default: `""`): A string expressing
  exceptions to `fiducial_len`. This can contain individual fiducial IDs
  or ranges of them. Example: `"1-10: 0.05, 12: 0.06"` sets the length of
  fiducials 1 to 10 to 5 cm and fiducial 12 to 6 cm.
- `~ignore_fiducials` (`string`, default: `""`): A string expressing
  fiducials to be ignored. This can contain individual fiducial IDs or
  ranges of them. Example: `"1-10, 12"` ignores fiducials 1 to 10 and 12.
- `~publish_images` (`bool`, default: `false`): If set, images will be
  published with the detected markers shown.
- `~do_pose_estimation` (`bool`, default: `true`): Whether to estimate 3D
  poses from detected vertices.
- `~publish_fiducial_tf` (`bool`, default: `true`): Whether to broadcast TF
  transforms for detected fiducials.
- `~vis_msgs` (`bool`, default: `false`): Publish `vision_msgs/Detection2DArray`
  instead of `fiducial_msgs/FiducialTransformArray` on `fiducial_transforms`.
- `~verbose` (`bool`, default: `false`): Enable verbose logging of detected
  poses.

##### Detection parameters

The OpenCV `cv::aruco::DetectorParameters` used in the library are
parameters of the `aruco_detect` node. They can also be adjusted at
runtime via `dynamic_reconfigure`.

- `~adaptiveThreshConstant` (`double`, default: `7.0`): Constant for
  adaptive thresholding before finding contours.
- `~adaptiveThreshWinSizeMax` (`int`, default: `53`): Maximum window size
  for adaptive thresholding before finding contours.
- `~adaptiveThreshWinSizeMin` (`int`, default: `3`): Minimum window size
  for adaptive thresholding before finding contours.
- `~adaptiveThreshWinSizeStep` (`int`, default: `4`): Increments from
  `adaptiveThreshWinSizeMin` to `adaptiveThreshWinSizeMax` during
  thresholding.
- `~cornerRefinementMaxIterations` (`int`, default: `30`): Maximum
  number of iterations for stop criteria of the corner refinement
  process.
- `~cornerRefinementMinAccuracy` (`double`, default: `0.01`): Minimum
  error for the stop criteria of the corner refinement process.
- `~cornerRefinementWinSize` (`int`, default: `5`): Window size (in
  pixels) for the corner refinement process.
- `~doCornerRefinement` (`bool`, default: `true`): Whether to perform
  corner refinement.
- `~cornerRefinementSubPix` (`bool`, default: `true`): When
  `doCornerRefinement` is enabled, use subpixel corner refinement
  instead of contour refinement.
- `~errorCorrectionRate` (`double`, default: `0.6`): Error correction
  rate with respect to the maximum error correction capability for each
  dictionary.
- `~minCornerDistanceRate` (`double`, default: `0.05`): Minimum distance
  between corners for detected markers relative to their perimeter.
- `~markerBorderBits` (`int`, default: `1`): Number of bits of the
  marker border (marker border width).
- `~maxErroneousBitsInBorderRate` (`double`, default: `0.04`): Maximum
  rate of accepted erroneous bits in the border (allowed white bits in
  the border).
- `~minDistanceToBorder` (`int`, default: `3`): Minimum distance of any
  corner to the image border for detected markers (in pixels).
- `~minMarkerDistanceRate` (`double`, default: `0.05`): Minimum mean
  distance between two marker corners to be considered similar, so that
  the smaller one is removed (relative to the smaller marker perimeter).
- `~minMarkerPerimeterRate` (`double`, default: `0.1`): Minimum perimeter
  for a marker contour to be detected, relative to the maximum dimension
  of the input image.
- `~maxMarkerPerimeterRate` (`double`, default: `4.0`): Maximum perimeter
  for a marker contour to be detected, relative to the maximum dimension
  of the input image.
- `~minOtsuStdDev` (`double`, default: `5.0`): Minimum standard
  deviation in pixel values during the decoding step to apply Otsu
  thresholding (otherwise all bits are set to 0 or 1 depending on whether
  the mean is greater than 128).
- `~perspectiveRemoveIgnoredMarginPerCell` (`double`, default: `0.13`):
  Width of the margin on each cell ignored when determining the cell bit,
  as a ratio of the total cell size.
- `~perspectiveRemovePixelPerCell` (`int`, default: `8`): Number of pixels
  (per dimension) sampled for each cell of the marker when removing
  perspective.
- `~polygonalApproxAccuracyRate` (`double`, default: `0.01`): Minimum
  accuracy during polygonal approximation to determine candidate squares,
  relative to contour perimeter.
