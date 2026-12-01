# MuJoCo example

A simulation of what this package does, runnable without ROS and without a camera.

`sensing_node` runs the ALVAR marker detector on the images of a USB camera and
offers two services: `sensing_node/cameraStatus` switches the detection on and
off, and `sensing_node/LocateObjects` returns the poses of the detected markers
in the camera frame. `ar_sensing_node` is the client: it switches the camera on,
asks for the poses, switches the camera off and transforms the poses to the
robot world frame, using the pose of the robot tool and the fixed transform
from the tool to the camera mounted on it.

`run.py` does the same in MuJoCo with a UFACTORY xArm7:

1. Builds a scene with the xArm7 and its gripper, a table and three 6 cm
   cubes. Each cube has a 4.4 cm fiducial marker on its top face (4.4 cm is the
   `marker_size` of the launch file). The camera `usb_cam` is mounted on the
   gripper, 7.5 cm beside the gripper axis, and looks along the fingers.
2. Moves the arm to a scan pose with the gripper pointing straight down, so
   that the hand camera sees the table from about 0.5 m.
3. Renders the hand camera offscreen (1280x960) and detects the markers.
4. Estimates the 6D pose of each marker in the camera frame. The camera matrix
   is computed from the MuJoCo camera (`fovy` and image size), which replaces
   the `camera_info` topic.
5. Returns the poses through a `LocateObjects` response and transforms them to
   the world frame: gripper pose from the forward kinematics of the arm at the
   measured joint angles, times the constant gripper-to-camera transform.
6. Compares the result with the MuJoCo ground truth.
7. Moves the gripper above one located cube, grasps it and lifts it. The
   motion uses only the estimated pose.

![annotated hand camera frame](detections.png)

`demo.mp4` shows a full run: overview on the left, the hand camera on the right.

## Run

```
pip install -r requirements.txt
python run.py
```

The run is headless and takes a few seconds. It prints `RESULT: PASS` and exits
with code 0 if all checks hold, otherwise `RESULT: FAIL` and exit code 1.

Options:

| option | effect |
| --- | --- |
| `--record out.mp4` | also write a video (needs `imageio` and `imageio-ffmpeg`) |
| `--view` | show the pick motion in the MuJoCo viewer. On macOS start it with `mjpython run.py --view` |
| `--target-id N` | marker id of the cube to pick (0, 1 or 2; default 2) |
| `--no-edge-fit` | use only OpenCV's sub-pixel corner refinement |
| `--detections FILE` | where to write the annotated camera frame (default `detections.png`) |

The xArm7 model (`xarm7.xml`, arm with gripper) comes from the
`robot_descriptions` package (MuJoCo Menagerie). It is downloaded on first use.

## Expected output

```
== Sensing ==
cameraStatus(enable=True)  -> CameraStatusResponse(status=True)
hand camera at (+0.490, -0.000, +0.559) m in the world (from forward kinematics), max joint speed 2.2e-04 rad/s
processed 8 images of 1280x960, fx=fy=1158.8 px, cx=639.5, cy=479.5
LocateObjects() -> status=True, 3 poses (camera frame):
  id 0: position=(-0.2001, -0.0161, +0.4995) orientation=(+0.8191, +0.5735, -0.0077, +0.0112)
  id 1: position=(+0.0302, +0.0939, +0.4963) orientation=(+0.7070, +0.7071, -0.0088, +0.0097)
  id 2: position=(+0.2104, -0.0561, +0.5006) orientation=(+0.4617, +0.8869, -0.0122, +0.0061)
cameraStatus(enable=False) -> CameraStatusResponse(status=True)
saved mujoco_example/detections.png

== Estimated marker poses in the world frame vs MuJoCo ground truth ==
  id   estimated xyz [m]            ground truth xyz [m]         pos err [mm]  rot err [deg]
   0   (+0.4599, -0.2002, +0.0602)   (+0.4600, -0.2000, +0.0609)       0.71        0.02
   1   (+0.5700, +0.0301, +0.0604)   (+0.5700, +0.0300, +0.0609)       0.48        0.10
   2   (+0.4199, +0.2104, +0.0602)   (+0.4200, +0.2100, +0.0609)       0.77        0.02

== Pick of the cube with marker id 2, using the estimated pose ==
  TCP above cube: horizontal offset to the true cube centre = 10.69 mm
  after correcting the tracking error of the arm           = 0.54 mm
  cube height change after lift = 185.0 mm (required > 80 mm)

== Checks ==
  markers detected : 3/3  ok
  position error   : max 0.77 mm (tolerance 10 mm)  ok
  orientation error: max 0.10 deg (tolerance 5 deg)  ok
  pick             : cube lifted 185.0 mm (minimum 80 mm)  ok
  run time         : 0.5 s

RESULT: PASS
```

These numbers were measured on macOS with Python 3.11, mujoco 4.0.1 and
opencv-contrib-python 5.1.0. They can differ slightly with other versions or
another OpenGL renderer.

## Checks

| check | tolerance |
| --- | --- |
| all three markers detected, no other id | - |
| position of each marker centre against ground truth | 10 mm |
| orientation of each marker against ground truth | 5 deg |
| the picked cube rises after the grasp | at least 80 mm |

## How it maps to the ROS package

| ROS package | `run.py` |
| --- | --- |
| `usb_cam` node, `/usb_cam/image_color` | camera `usb_cam` on the gripper, rendered with `mujoco.Renderer` |
| `/usb_cam/camera_info` | `camera_intrinsics()` |
| `getCapCallback()` in `sensing_node.cpp` | `SensingNode.image_callback()` |
| service `sensing_node/cameraStatus` (`bool enable` / `bool status`) | `SensingNode.camera_status()` |
| service `sensing_node/LocateObjects` (`geometry_msgs/Pose[] ObjPoses`, `bool status`) | `SensingNode.locate_objects()` |
| `DetectPoses()` in `ar_sensing_node.cpp` | section 2 of `main()`: enable, wait, locate, disable |
| `ComputeObjectPoseinWorldFrame()` in `ar_sensing_node.cpp`: `T_tcp * T_tcp_camera * T_cam_obj` | `camera_world_transform()` (gripper pose from forward kinematics times `T_GRIPPER_CAM`) and `pose_to_matrix()` |
| `marker_size` (4.4 cm), `max_frequency` (8 Hz) | `MARKER_SIZE_CM`, `MAX_FREQUENCY` |

As in the node, the poses in the service response are in the camera optical
frame, position in metres, orientation as an x, y, z, w quaternion, and a
detection whose marker z axis points away from the camera is discarded.

## Limits

- **ArUco instead of ALVAR.** ALVAR has no Python binding, so the markers are
  OpenCV ArUco markers (`DICT_4X4_50`) and the detector is `cv2.aruco`. The
  processing steps are the same (find the marker square, decode the id,
  compute the pose from the four corners and the marker size), but this is not
  the ALVAR code. ALVAR parameters such as `max_new_marker_error` and
  `max_track_error` have no counterpart here, and there is no tracking between
  frames.
- **No ROS.** The services are plain Python methods and the messages are
  dataclasses with the same field names. Topics, tf and RViz markers are not
  reproduced. The C++ nodes of this package are not built or run by this
  example.
- **Extra field.** The response has an `ids` list next to `ObjPoses` and
  `status`. `LocateObjects.srv` has no such field. It is used to match each
  pose with its ground truth and to choose the cube to pick.
- **Different robot and mount.** The robot, its kinematics and the
  gripper-to-camera transform are those of this simulated xArm7, not the
  values hard-coded in `ar_sensing_node.cpp`.
- **Exact kinematics and hand-eye transform.** The joint angles are read from
  the simulator without encoder error and the camera mount is known exactly.
  On a real robot the hand-eye calibration and the kinematic accuracy add to
  the error.
- **Ideal camera.** The rendered image has no lens distortion, no noise and no
  motion blur, and the intrinsics are exact. The arm stands still while the
  images are taken. The image is 1280x960, not the 640x480 of the launch
  file. Errors with a real USB camera will be larger.
- **Accuracy.** The measured position error is below 1 mm at 0.5 m with the
  edge line fit in `refine_corners_by_edge_fit()`, and 1.0 to 1.5 mm with
  OpenCV's sub-pixel corner refinement alone (`--no-edge-fit`). The scene
  lighting is kept below saturation on purpose, because overexposed marker
  whites shift the detected edges and bias the estimated distance.
- **Robot motion.** The pick is a scripted top-down grasp with damped
  least-squares inverse kinematics and the position actuators of the Menagerie
  xArm7 model. There is no motion planning and no collision checking. These
  actuators sag under gravity by about 1 cm at the tool, so the script measures
  the tool position by forward kinematics above the cube and shifts the
  following targets by the measured error.
- **Viewer.** `--view` opens the passive MuJoCo viewer after the sensing step,
  so it shows the pick but not the move to the scan pose. It has not been
  tested.
