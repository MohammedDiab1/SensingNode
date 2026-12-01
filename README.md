# SensingNode

Vision-based sensing node for the `ar_track_alvar` library. It is a ROS 1 C++ package that locates objects in a robot workspace from AR markers attached to them, seen by a USB camera, and offers the marker poses to other nodes through ROS services. It is intended for people who need object poses for robot manipulation and work with ROS 1 and `ar_track_alvar`.

## Quick start

The directory [mujoco_example](mujoco_example) contains a simulation of the node that runs without ROS and without a camera. It uses a UFACTORY xArm7 with its gripper and a camera mounted on the gripper, simulated in MuJoCo.

From a fresh clone:

```
python3 -m venv .venv
source .venv/bin/activate
pip install -r mujoco_example/requirements.txt
python mujoco_example/run.py
```

The script moves the arm to a look-down scan pose, renders the hand camera, detects the markers on three cubes, returns their poses in the structure of `LocateObjects.srv`, transforms them to the world frame through the forward kinematics of the arm, compares them with the ground truth of the simulator and picks one of the located cubes. It prints the poses, the errors and a final verdict, and exits with a non-zero code on failure:

```
== Checks ==
  markers detected : 3/3  ok
  position error   : max 0.77 mm (tolerance 10 mm)  ok
  orientation error: max 0.10 deg (tolerance 5 deg)  ok
  pick             : cube lifted 185.0 mm (minimum 80 mm)  ok
  run time         : 0.5 s

RESULT: PASS
```

A recorded run is in [mujoco_example/demo.mp4](mujoco_example/demo.mp4). The options, the full expected output and the limits of the example are described in [mujoco_example/README.md](mujoco_example/README.md).

The example uses OpenCV ArUco markers in place of ALVAR markers, because ALVAR is not available in Python.

## Overview

The package `sensing_node` is used to locate the poses of the objects in the robot workspace. Each object carries an AR marker. A USB camera observes the scene, the ALVAR marker detector finds the markers in the image and computes the pose of each marker relative to the camera, and the result is made available as ROS services.

The main components are:

| Component | Source | Role |
| --- | --- | --- |
| `sensing_node` | `sensing_node/src/sensing_node.cpp` | Runs the ALVAR marker detector on the camera images, in the manner of the `individualMarkersNoKinect` node of `ar_track_alvar`. It publishes the marker poses, tf frames and RViz markers, stores the latest marker poses in the camera frame, and advertises the two services below. |
| `ar_sensing_node` | `sensing_node/src/ar_sensing_node.cpp` | Client. It switches the detection on, waits two seconds, requests the object poses, switches the detection off, converts each pose into a 4x4 transform and computes the object pose in the robot world frame from the robot tool pose and the tool-to-camera transform. The results are printed. |
| `DisplayImage` | `sensing_node/src/DisplayImage.cpp` | Stand-alone OpenCV program that reads the webcam, thresholds the image in HSV colour space and displays the result. |
| Launch file | `sensing_node/launch/usbcam_track_alvar_single.launch` | Starts the camera driver, image processing, the ALVAR detector, both nodes of this package, a static transform and RViz. |

Services advertised by `sensing_node`:

| Service | Request | Response | Purpose |
| --- | --- | --- | --- |
| `sensing_node/cameraStatus` | `bool enable` | `bool status` | Switches the marker detection on or off by subscribing to or unsubscribing from the camera image topic. |
| `sensing_node/LocateObjects` | none | `geometry_msgs/Pose[] ObjPoses`, `bool status` | Returns the poses of the markers detected in the latest image, in the camera frame, with positions in metres. |

Topics used by `sensing_node`:

| Topic | Type | Direction |
| --- | --- | --- |
| `camera_image` (remapped to `/usb_cam/image_color` in the launch file) | `sensor_msgs/Image` | subscribed |
| `camera_info` (remapped to `/usb_cam/camera_info` in the launch file) | `sensor_msgs/CameraInfo` | subscribed |
| `~enable_detection` | `std_msgs/Bool` | subscribed |
| `ar_pose_marker` | `ar_track_alvar_msgs/AlvarMarkers` | published |
| `visualization_marker` | `visualization_msgs/Marker` | published |

A tf frame `ar_marker_<id>` is broadcast for each detected marker.

Parameters of `sensing_node`:

| Parameter | Default in the source | Value in the launch file |
| --- | --- | --- |
| `marker_size` (cm) | 10.0 | 4.4 |
| `max_new_marker_error` | 0.08 | 0.08 |
| `max_track_error` | 0.2 | 0.2 |
| `max_frequency` (Hz) | 8.0 | not set |
| `marker_resolution` | 5 | not set |
| `marker_margin` | 2 | not set |
| `output_frame` | none, must be set | `/usb_cam` |

## Repository layout

```
SensingNode/
├── README.md
├── mujoco_example/                  MuJoCo simulation of the node (no ROS needed)
│   ├── README.md                    description, expected output and limits of the example
│   ├── run.py                       the example script
│   ├── requirements.txt             Python dependencies of the example
│   ├── detections.png               annotated hand camera frame from a run
│   └── demo.mp4                     recorded run
└── sensing_node/                    the ROS 1 (catkin) package
    ├── CMakeLists.txt               build file
    ├── CMakeLists.txt.user          Qt Creator project settings
    ├── package.xmll                 package manifest (see "Status and limitations")
    ├── package_old.xml              earlier manifest, without the OpenCV dependency
    ├── launch/
    │   ├── usbcam_track_alvar_single.launch    launch file of the whole system
    │   └── usbcam_track_alvar_single.launch~   editor backup of an earlier version
    ├── srv/
    │   ├── LocateObjects.srv        service returning the object poses
    │   └── cameraStatus.srv         service switching the detection on and off
    └── src/
        ├── sensing_node.cpp         marker detection node and service server
        ├── ar_sensing_node.cpp      client, computes the object poses in the world frame
        ├── DisplayImage.cpp         webcam colour-threshold viewer
        ├── DisplayImage-test.cpp    variant of the viewer, not built by CMakeLists.txt
        └── sensinng_node.cpp~       editor backup of a node skeleton
```

## Original system

### Requirements

The following is what the files of the package show. The ROS distribution is not stated anywhere in the repository.

- ROS 1 with catkin (`CMakeLists.txt` uses `find_package(catkin ...)`, the manifest uses `<buildtool_depend>catkin</buildtool_depend>`).
- Packages listed in the manifest: `cmake_modules`, `geometry_msgs`, `roscpp`, `std_msgs`, `tf`, `tf2`, `ar_track_alvar`, `ar_track_alvar_msgs`, OpenCV. `CMakeLists.txt` also requires `message_generation`.
- Headers included by the sources from further packages: `cv_bridge`, `dynamic_reconfigure`, `sensor_msgs`, `visualization_msgs`, Eigen 3. `sensing_node.cpp` also uses `image_transport`.
- Packages started by the launch file: `ar_track_alvar`, `usb_cam`, `image_proc`, `tf`, `rviz`.
- Hardware: a USB camera at `/dev/video0` (640x480, `yuyv`), with a camera calibration so that `usb_cam` publishes a valid `camera_info`, and printed ALVAR markers. The launch file sets the marker size to 4.4 cm.

### Build

Place the directory `sensing_node` in the `src` directory of a catkin workspace and build the workspace with catkin. catkin looks for a manifest named `package.xml`; in this repository the manifest is stored as `package.xmll`, so it has to be copied or renamed to `package.xml` first.

`CMakeLists.txt` generates the two services and builds three executables: `sensing_node`, `ar_sensing_node` and `DisplayImage`.

### Run

Run the launch file `usbcam_track_alvar_single.launch`:

```
$ roslaunch usbcam_track_alvar_single.launch
```

This form is run from the directory `sensing_node/launch`. With the workspace sourced, the launch file can also be addressed through the package: `roslaunch sensing_node usbcam_track_alvar_single.launch`.

Then you can visualize the markers labelled in the scene in RViz.

The launch file starts:

| Node | Package | Notes |
| --- | --- | --- |
| `ar_track_alvar` | `ar_track_alvar` (`individualMarkersNoKinect`) | ALVAR detector |
| `sensing_node` | `sensing_node` | detector with the two services |
| `ar_sensing_node` | `sensing_node` | client, runs once at start-up |
| `usbcam_broadcaster` | `tf` (`static_transform_publisher`) | identity transform from `/map` to `/usb_cam` |
| `usb_cam` | `usb_cam` | camera driver for `/dev/video0` |
| `image_proc` | `image_proc` | started in the namespace `usb_cam` |
| `rviz` | `rviz` | loads `$(find usb_cam)/usbcam_alvar.rviz` |

The services can also be called by hand once `sensing_node` is running, for example with `rosservice call sensing_node/LocateObjects`.

## Status and limitations

- The MuJoCo example was verified on 1 December 2026 from a fresh clone in a clean virtual environment (macOS arm64, Python 3.11, mujoco 4.1.0, installed from `mujoco_example/requirements.txt`): the headless run and the `--record` run both pass. With the viewer (`mjpython mujoco_example/run.py --view`) the pick was shown and the cube lifted as in the headless run; the script then waits for the viewer window to be closed by hand before it prints the result.
- This is research code written for ROS 1. In this environment ROS is not installed, so the C++ package was not built and the launch file was not run. Only the MuJoCo example was run; its output is shown above.
- The package manifest is on disk as `sensing_node/package.xmll` and must be available as `package.xml` for catkin to recognise the package.
- The RViz configuration `usbcam_alvar.rviz` that the launch file loads from the `usb_cam` package is not part of this repository. Without it, remove the `-d` argument or supply your own configuration.
- The camera device (`/dev/video0`), image size and pixel format are fixed in the launch file and must match your camera.
- `ar_sensing_node.cpp` contains fixed values for one robot set-up: the joint configuration, the link transforms of the kinematic chain, the transform from the robot world frame to the arm, and the tool-to-camera transform (`T_tcp_camera`). The commit history refers to the world frame being in the base link of a YuMi robot. These values must be replaced for another robot or camera mount.
- `LocateObjects.srv` returns poses without marker ids, in the order in which the detector reports the markers.
- The MuJoCo example reproduces the processing chain with a different detector (OpenCV ArUco instead of ALVAR) and an ideal simulated camera. It does not exercise the C++ code. See [mujoco_example/README.md](mujoco_example/README.md) for its limits.

## License

No license is specified. There is no LICENSE file, and the license field of the package manifest is set to `TODO`.

## Author

[Mohammed Diab](https://github.com/MohammedDiab1)

The package manifest lists Mohammed Diab and Muhayyuddin as maintainers.
