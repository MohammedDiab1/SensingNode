#!/usr/bin/env python
"""MuJoCo example for the sensing node.

Reproduces what sensing_node does, in simulation and without ROS:

  camera image -> fiducial marker detection -> marker pose in the camera frame
  -> LocateObjects service response -> client transforms the poses to the
  world frame through the forward kinematics of the robot -> the robot uses
  them.

Scene: UFACTORY xArm7 with its gripper, a camera mounted on the gripper, a
table and three cubes, each carrying a fiducial marker on its top face. ArUco
markers (OpenCV) stand in for ALVAR markers, because ALVAR has no Python
binding.

The arm moves to a look-down scan pose, the markers are located from the hand
camera, the estimated poses are checked against MuJoCo ground truth, and the
arm picks one cube using only the estimated pose. The script prints PASS or
FAIL and exits non-zero on failure.

    python run.py                    # headless
    python run.py --record out.mp4   # headless, also writes a video
    mjpython run.py --view           # interactive viewer (macOS needs mjpython)
"""
from __future__ import annotations

import argparse
import os
import sys
import time
from dataclasses import dataclass, field
from typing import List

import cv2
import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))

# ----------------------------------------------------------------------------
# Parameters
# ----------------------------------------------------------------------------
MARKER_SIZE_CM = 4.4          # same default as usbcam_track_alvar_single.launch
MARKER_SIZE = MARKER_SIZE_CM / 100.0
CUBE_SIZE = 0.06              # cube edge [m]; the marker sits on the top face
MAX_FREQUENCY = 8.0           # detection rate [Hz], default of the node
CAM_W, CAM_H = 1280, 960      # sensing camera resolution
CAM_FOVY = 45.0               # sensing camera vertical field of view [deg]

# Camera mount on the gripper (frame of body xarm_gripper_base_link, whose +Z
# axis points along the fingers and whose Y axis is the closing direction).
# The camera sits beside the gripper and looks along the fingers.
CAM_MOUNT_POS = np.array([-0.075, 0.0, 0.02])
# Orientation of the MuJoCo camera frame (+X right, +Y up, looking along -Z).
CAM_MOUNT_R_MJ = np.array([[0.0, 1.0, 0.0],
                           [1.0, 0.0, 0.0],
                           [0.0, 0.0, -1.0]])
# Same camera in the OpenCV optical convention (+X right, +Y down, looking
# along +Z): the two frames differ by a 180 degree rotation about X.
# This is the constant gripper-to-camera transform, the counterpart of
# T_tcp_camera in ar_sensing_node.cpp.
T_GRIPPER_CAM = np.eye(4)
T_GRIPPER_CAM[:3, :3] = CAM_MOUNT_R_MJ @ np.diag([1.0, -1.0, -1.0])
T_GRIPPER_CAM[:3, 3] = CAM_MOUNT_POS

# Scan pose: tool centre point position [m], gripper pointing straight down.
SCAN_TCP_POS = np.array([0.415, 0.0, 0.42])
ARUCO_DICT = cv2.aruco.DICT_4X4_50

# name, marker id, xy position on the table, yaw [deg], colour
OBJECTS = [
    ("object_0", 0, (0.46, -0.20), 20.0, (0.80, 0.25, 0.20, 1.0)),
    ("object_1", 1, (0.57, 0.03), 0.0, (0.20, 0.55, 0.25, 1.0)),
    ("object_2", 2, (0.42, 0.21), -35.0, (0.20, 0.35, 0.80, 1.0)),
]

POS_TOL = 0.010               # [m] allowed position error of each marker
ROT_TOL_DEG = 5.0             # [deg] allowed orientation error of each marker
LIFT_MIN = 0.08               # [m] the picked cube must rise at least this much

HOME_Q = np.array([0.0, -0.247, 0.0, 0.909, 0.0, 1.15644, 0.0])   # "home" keyframe of the model
GRIPPER_OPEN, GRIPPER_CLOSED = 0.0, 255.0
GRIPPER_BODY = "xarm_gripper_base_link"
TCP_SITE = "link_tcp"         # tool centre point of the model, at the finger tips
GRASP_TCP_BELOW_CENTRE = 0.018  # the finger pads sit about 2-4 cm behind the tips [m]


# ----------------------------------------------------------------------------
# Message / service types (plain Python mirrors of the ROS definitions)
# ----------------------------------------------------------------------------
@dataclass
class Point:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


@dataclass
class Quaternion:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    w: float = 1.0


@dataclass
class Pose:
    """geometry_msgs/Pose"""
    position: Point = field(default_factory=Point)
    orientation: Quaternion = field(default_factory=Quaternion)


@dataclass
class CameraStatusRequest:
    """sensing_node/cameraStatus request"""
    enable: bool = True


@dataclass
class CameraStatusResponse:
    """sensing_node/cameraStatus response"""
    status: bool = False


@dataclass
class LocateObjectsResponse:
    """sensing_node/LocateObjects response.

    ObjPoses and status are the fields of LocateObjects.srv. The poses are in
    the camera (optical) frame, as in the node. `ids` is an addition of this
    example (the .srv has no id field); it is only used to match each pose
    with its ground truth.
    """
    ObjPoses: List[Pose] = field(default_factory=list)
    status: bool = False
    ids: List[int] = field(default_factory=list)


# ----------------------------------------------------------------------------
# Small math helpers
# ----------------------------------------------------------------------------
def rot_to_quat_xyzw(R: np.ndarray) -> np.ndarray:
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.ascontiguousarray(R, dtype=np.float64).ravel())
    return np.array([q[1], q[2], q[3], q[0]])


def quat_xyzw_to_rot(q) -> np.ndarray:
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, np.array([q[3], q[0], q[1], q[2]], dtype=np.float64))
    return R.reshape(3, 3)


def pose_to_matrix(p: Pose) -> np.ndarray:
    """Same conversion as ar_sensing_node.cpp (quaternion -> 4x4 transform)."""
    T = np.eye(4)
    o = p.orientation
    T[:3, :3] = quat_xyzw_to_rot([o.x, o.y, o.z, o.w])
    T[:3, 3] = [p.position.x, p.position.y, p.position.z]
    return T


def rot_angle_deg(Ra: np.ndarray, Rb: np.ndarray) -> float:
    c = (np.trace(Ra.T @ Rb) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


def look_at_quat(pos, target, up=(0.0, 0.0, 1.0)) -> np.ndarray:
    """Quaternion (w, x, y, z) of a MuJoCo camera at pos looking at target.
    A MuJoCo camera looks along its -Z axis, with +Y up and +X right."""
    z = np.asarray(pos, float) - np.asarray(target, float)
    z /= np.linalg.norm(z)
    x = np.cross(up, z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.column_stack([x, y, z]).ravel())
    return q


# ----------------------------------------------------------------------------
# Scene
# ----------------------------------------------------------------------------
def marker_texture(marker_id: int, px: int = 512) -> np.ndarray:
    """Top-face image of a cube: white square with the marker in the centre.
    Returns an RGB uint8 array of shape (px, px, 3)."""
    dictionary = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
    side = int(round(px * MARKER_SIZE / CUBE_SIZE))
    marker = cv2.aruco.generateImageMarker(dictionary, marker_id, side)
    img = np.full((px, px), 255, np.uint8)
    o = (px - side) // 2
    img[o:o + side, o:o + side] = marker
    return np.repeat(img[:, :, None], 3, axis=2)


def build_model():
    from robot_descriptions import xarm7_mj_description

    # xarm7.xml is the arm with its gripper (xarm7_nohand.xml is the bare arm).
    spec = mujoco.MjSpec.from_file(xarm7_mj_description.MJCF_PATH)
    # The stock "home" keyframe no longer matches once free bodies are added.
    for key in list(spec.keys):
        spec.delete(key)

    spec.visual.global_.offwidth = CAM_W
    spec.visual.global_.offheight = CAM_H
    # Keep the exposure below saturation. If the white of a marker clips at
    # 255, its black/white edges shift towards the black side in the image and
    # the marker is estimated too far away (about 15 mm at 0.8 m in a test
    # with a brighter scene).
    spec.visual.headlight.ambient = [0.30, 0.30, 0.30]
    spec.visual.headlight.diffuse = [0.25, 0.25, 0.25]
    spec.visual.headlight.specular = [0.0, 0.0, 0.0]

    wb = spec.worldbody
    G = mujoco.mjtGeom

    # Floor, table (top surface at z = 0, where the robot base is mounted).
    wb.add_geom(name="floor", type=G.mjGEOM_PLANE, size=[3, 3, 0.1],
                pos=[0, 0, -0.6], rgba=[0.35, 0.37, 0.40, 1])
    wb.add_geom(name="table", type=G.mjGEOM_BOX, size=[0.60, 0.50, 0.02],
                pos=[0.40, 0.0, -0.02], rgba=[0.62, 0.50, 0.36, 1],
                friction=[1.0, 0.005, 0.0001])
    for i, (lx, ly) in enumerate([(-0.15, -0.45), (-0.15, 0.45), (0.95, -0.45), (0.95, 0.45)]):
        wb.add_geom(name=f"table_leg_{i}", type=G.mjGEOM_BOX, size=[0.025, 0.025, 0.28],
                    pos=[lx, ly, -0.32], rgba=[0.3, 0.3, 0.3, 1], contype=0, conaffinity=0)

    wb.add_light(name="top", pos=[0.4, 0.0, 1.6], dir=[0, 0, -1], diffuse=[0.35, 0.35, 0.35],
                 specular=[0.0, 0.0, 0.0], castshadow=False)

    # Sensing camera (the "usb_cam" of the launch file), mounted on the gripper.
    gripper = spec.body(GRIPPER_BODY)
    mount_quat = np.zeros(4)
    mujoco.mju_mat2Quat(mount_quat, CAM_MOUNT_R_MJ.ravel())
    gripper.add_camera(name="usb_cam", pos=CAM_MOUNT_POS, quat=mount_quat, fovy=CAM_FOVY)
    gripper.add_geom(name="usb_cam_body", type=G.mjGEOM_BOX, size=[0.012, 0.03, 0.012],
                     pos=CAM_MOUNT_POS + np.array([0.0, 0.0, -0.014]), rgba=[0.1, 0.1, 0.1, 1],
                     contype=0, conaffinity=0, mass=0.0)

    # Overview camera, only used for the video.
    ov_pos = np.array([1.45, -1.0, 0.95])
    wb.add_camera(name="overview", pos=ov_pos, quat=look_at_quat(ov_pos, [0.40, 0.0, 0.20]),
                  fovy=45.0)

    # Cubes with a marker on the top face.
    half = CUBE_SIZE / 2.0
    for name, mid, (x, y), yaw_deg, rgba in OBJECTS:
        tex = spec.add_texture(name=f"marker_tex_{mid}", type=mujoco.mjtTexture.mjTEXTURE_2D,
                               width=512, height=512, nchannel=3)
        # MuJoCo stores textures bottom row first; flip so that the image's
        # "up" is the +Y axis of the cube and "right" is its +X axis.
        tex.data = np.ascontiguousarray(marker_texture(mid)).tobytes()
        mat = spec.add_material(name=f"marker_mat_{mid}")
        mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = f"marker_tex_{mid}"
        mat.specular = 0.0
        mat.shininess = 0.0

        yaw = np.radians(yaw_deg)
        body = wb.add_body(name=name, pos=[x, y, half + 0.001],
                           quat=[np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])
        body.add_freejoint(name=f"{name}_joint")
        body.add_geom(name=f"{name}_geom", type=G.mjGEOM_BOX, size=[half, half, half],
                      rgba=rgba, mass=0.08, friction=[1.2, 0.01, 0.0005], condim=4)
        body.add_geom(name=f"{name}_marker", type=G.mjGEOM_BOX, size=[half, half, 0.0005],
                      pos=[0, 0, half + 0.0005], material=f"marker_mat_{mid}",
                      contype=0, conaffinity=0, mass=0.0)
        # Ground-truth marker frame: centre of the top face, z out of the marker.
        body.add_site(name=f"{name}_marker_gt", pos=[0, 0, half + 0.001], size=[0.002, 0.002, 0.002],
                      rgba=[0, 0, 0, 0])

    model = spec.compile()
    data = mujoco.MjData(model)
    return model, data


# ----------------------------------------------------------------------------
# Camera model
# ----------------------------------------------------------------------------
def camera_intrinsics(model, cam_id: int, width: int, height: int) -> np.ndarray:
    """Pinhole matrix of a MuJoCo camera (the camera_info of the node).
    MuJoCo cameras have square pixels and no distortion."""
    fovy = np.radians(model.cam_fovy[cam_id])
    f = 0.5 * height / np.tan(0.5 * fovy)
    return np.array([[f, 0.0, (width - 1) / 2.0],
                     [0.0, f, (height - 1) / 2.0],
                     [0.0, 0.0, 1.0]])


def camera_world_transform(model, data) -> np.ndarray:
    """4x4 transform world <- camera optical frame (OpenCV convention).

    Counterpart of ComputeObjectPoseinWorldFrame() in ar_sensing_node.cpp:
    the gripper pose comes from the forward kinematics of the arm at the
    measured joint angles (MuJoCo has already evaluated it in data.xpos and
    data.xmat), and the camera is attached to the gripper by the constant
    transform T_GRIPPER_CAM."""
    bid = model.body(GRIPPER_BODY).id
    T_world_gripper = np.eye(4)
    T_world_gripper[:3, :3] = data.xmat[bid].reshape(3, 3)
    T_world_gripper[:3, 3] = data.xpos[bid]
    return T_world_gripper @ T_GRIPPER_CAM


# ----------------------------------------------------------------------------
# Corner refinement
# ----------------------------------------------------------------------------
def refine_corners_by_edge_fit(gray: np.ndarray, corners: np.ndarray,
                               half_width: float = 4.0, step: float = 0.25,
                               samples: int = 24, iterations: int = 2) -> np.ndarray:
    """Refine the four corners of a marker by fitting a line to each side.

    Along every side of the quadrilateral the black/white edge is located with
    sub-pixel resolution on short intensity profiles taken across the side
    (centroid of the gradient). A line is fitted to these edge points and the
    corners are the intersections of neighbouring lines. This uses the whole
    side instead of the neighbourhood of the corner, where image blur rounds
    the corner off."""
    g = gray.astype(np.float32)
    c = corners.astype(np.float64).reshape(4, 2).copy()
    offs = np.arange(-half_width, half_width + 1e-9, step)
    mid = offs[:-1] + step / 2.0
    for _ in range(iterations):
        lines = []
        for i in range(4):
            a, b = c[i], c[(i + 1) % 4]
            d = (b - a) / np.linalg.norm(b - a)
            normal = np.array([d[1], -d[0]])
            pts = []
            for t in np.linspace(0.15, 0.85, samples):
                p = a + t * (b - a)
                xy = (p[None, :] + offs[:, None] * normal[None, :]).astype(np.float32)
                prof = cv2.remap(g, xy[:, 0].reshape(1, -1), xy[:, 1].reshape(1, -1),
                                 cv2.INTER_LINEAR).ravel()
                w = np.abs(np.diff(prof))
                if w.sum() < 1e-6:
                    continue
                pts.append(p + float((w * mid).sum() / w.sum()) * normal)
            if len(pts) < 4:
                return corners.reshape(4, 2).astype(np.float64)
            pts = np.array(pts)
            m = pts.mean(axis=0)
            lines.append((m, np.linalg.svd(pts - m)[2][0]))
        new = []
        for i in range(4):
            (m1, d1), (m2, d2) = lines[(i - 1) % 4], lines[i]
            k = np.linalg.solve(np.column_stack([d1, -d2]), m2 - m1)
            new.append(m1 + k[0] * d1)
        c = np.array(new)
    return c


# ----------------------------------------------------------------------------
# The sensing node
# ----------------------------------------------------------------------------
class SensingNode:
    """Python counterpart of sensing_node.cpp.

    image_callback()  <-> getCapCallback(): detect markers in one image and
                          store their poses in the camera frame.
    camera_status()   <-> service sensing_node/cameraStatus
    locate_objects()  <-> service sensing_node/LocateObjects
    """

    def __init__(self, K: np.ndarray, marker_size_cm: float = MARKER_SIZE_CM,
                 edge_fit: bool = True):
        self.K = K
        self.edge_fit = edge_fit
        self.dist = np.zeros(5)
        self.marker_size = marker_size_cm / 100.0   # the node also converts cm -> m
        self.enabled = False
        self.poses: List[Pose] = []
        self.ids: List[int] = []
        self.last_corners = []
        self.last_rvecs = []
        self.last_tvecs = []
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(ARUCO_DICT), params)
        s = self.marker_size / 2.0
        # Marker frame: x right, y up (in the printed marker), z out of it.
        self.obj_pts = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float64)

    def image_callback(self, bgr: np.ndarray) -> None:
        if not self.enabled:
            return
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)
        poses, out_ids, out_corners, rvecs, tvecs = [], [], [], [], []
        if ids is not None:
            order = np.argsort(ids.ravel())
            for i in order:
                quad = corners[i].reshape(4, 2).astype(np.float64)
                if self.edge_fit:
                    quad = refine_corners_by_edge_fit(gray, quad)
                    corners[i][:] = quad.reshape(1, 4, 2)
                ok, rvec, tvec = cv2.solvePnP(self.obj_pts, quad,
                                              self.K, self.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if not ok:
                    continue
                R, _ = cv2.Rodrigues(rvec)
                # Same test as the node: a marker whose z axis points away from
                # the camera cannot be seen, so it is a false detection.
                if R[2, 2] > 0:
                    continue
                q = rot_to_quat_xyzw(R)
                t = tvec.ravel()
                poses.append(Pose(Point(*map(float, t)), Quaternion(*map(float, q))))
                out_ids.append(int(ids.ravel()[i]))
                out_corners.append(corners[i])
                rvecs.append(rvec)
                tvecs.append(tvec)
        self.poses, self.ids = poses, out_ids
        self.last_corners, self.last_rvecs, self.last_tvecs = out_corners, rvecs, tvecs

    def annotate(self, bgr: np.ndarray) -> np.ndarray:
        out = bgr.copy()
        if self.last_corners:
            cv2.aruco.drawDetectedMarkers(out, self.last_corners, np.array(self.ids).reshape(-1, 1))
            for rvec, tvec in zip(self.last_rvecs, self.last_tvecs):
                cv2.drawFrameAxes(out, self.K, self.dist, rvec, tvec, self.marker_size * 0.75, 3)
        return out

    # -- services -------------------------------------------------------------
    def camera_status(self, req: CameraStatusRequest) -> CameraStatusResponse:
        self.enabled = bool(req.enable)
        return CameraStatusResponse(status=True)

    def locate_objects(self) -> LocateObjectsResponse:
        return LocateObjectsResponse(ObjPoses=list(self.poses), status=True, ids=list(self.ids))


# ----------------------------------------------------------------------------
# Robot control
# ----------------------------------------------------------------------------
class ArmController:
    """Cartesian motion of the xArm7 through damped least-squares IK.
    The joint targets are sent to the position actuators of the model."""

    def __init__(self, model, data):
        self.model, self.data = model, data
        self.ik_data = mujoco.MjData(model)
        self.site = model.site(TCP_SITE).id
        self.qadr = np.array([model.joint(f"joint{i}").qposadr[0] for i in range(1, 8)])
        self.dadr = np.array([model.joint(f"joint{i}").dofadr[0] for i in range(1, 8)])
        self.lo = np.array([model.joint(f"joint{i}").range[0] for i in range(1, 8)])
        self.hi = np.array([model.joint(f"joint{i}").range[1] for i in range(1, 8)])
        self.q_cmd = HOME_Q.copy()
        self.grip = GRIPPER_OPEN

    def reset_home(self):
        self.data.qpos[self.qadr] = HOME_Q
        self.q_cmd = HOME_Q.copy()
        self.apply()
        mujoco.mj_forward(self.model, self.data)

    def apply(self):
        self.data.ctrl[:7] = self.q_cmd
        self.data.ctrl[7] = self.grip

    def tcp_pose(self, data=None):
        d = self.data if data is None else data
        return d.site_xpos[self.site].copy(), d.site_xmat[self.site].reshape(3, 3).copy()

    def fk(self, q):
        self.ik_data.qpos[:] = self.data.qpos
        self.ik_data.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.model, self.ik_data)
        mujoco.mj_comPos(self.model, self.ik_data)
        return self.tcp_pose(self.ik_data)

    def ik(self, pos, R, iters=4, damping=0.05):
        """Update the commanded joint angles towards the Cartesian target."""
        q = self.q_cmd.copy()
        jacp = np.zeros((3, self.model.nv))
        jacr = np.zeros((3, self.model.nv))
        qt, qc, qn, qe = np.zeros(4), np.zeros(4), np.zeros(4), np.zeros(4)
        mujoco.mju_mat2Quat(qt, np.ascontiguousarray(R).ravel())
        for _ in range(iters):
            p_cur, R_cur = self.fk(q)
            err = np.zeros(6)
            err[:3] = pos - p_cur
            mujoco.mju_mat2Quat(qc, np.ascontiguousarray(R_cur).ravel())
            mujoco.mju_negQuat(qn, qc)
            mujoco.mju_mulQuat(qe, qt, qn)
            mujoco.mju_quat2Vel(err[3:], qe, 1.0)
            mujoco.mj_jacSite(self.model, self.ik_data, jacp, jacr, self.site)
            J = np.vstack([jacp[:, self.dadr], jacr[:, self.dadr]])
            dq = J.T @ np.linalg.solve(J @ J.T + damping ** 2 * np.eye(6), err)
            q = np.clip(q + dq, self.lo, self.hi)
        self.q_cmd = q


def top_down_rotation(yaw: float) -> np.ndarray:
    """Gripper pointing straight down, fingers closing along the yawed Y axis."""
    c, s = np.cos(yaw), np.sin(yaw)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    return Rz @ np.diag([1.0, -1.0, -1.0])


def smoothstep(a: float) -> float:
    a = min(max(a, 0.0), 1.0)
    return a * a * (3.0 - 2.0 * a)


# ----------------------------------------------------------------------------
# Main
# ----------------------------------------------------------------------------
def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--view", action="store_true",
                    help="show the pick motion in the interactive viewer (macOS: run with mjpython)")
    ap.add_argument("--record", metavar="OUT.mp4", help="write a video of the run")
    ap.add_argument("--target-id", type=int, default=2, help="marker id of the cube to pick (default 2)")
    ap.add_argument("--no-edge-fit", action="store_true",
                    help="use only OpenCV's sub-pixel corner refinement (less accurate)")
    ap.add_argument("--detections", default=os.path.join(HERE, "detections.png"),
                    help="where to save the annotated camera frame")
    args = ap.parse_args()
    if args.view and args.record:
        ap.error("--view and --record cannot be combined")

    t_start = time.time()
    model, data = build_model()
    robot = ArmController(model, data)
    robot.reset_home()
    dt = model.opt.timestep

    cam_id = model.camera("usb_cam").id
    K = camera_intrinsics(model, cam_id, CAM_W, CAM_H)
    node = SensingNode(K, edge_fit=not args.no_edge_fit)

    renderer = mujoco.Renderer(model, height=CAM_H, width=CAM_W)
    video, ov_renderer, frames_written = None, None, 0
    fps = 20
    if args.record:
        import imageio.v2 as imageio
        ov_renderer = mujoco.Renderer(model, height=480, width=640)
        video = imageio.get_writer(args.record, fps=fps, codec="libx264", quality=None,
                                   macro_block_size=None, pixelformat="yuv420p",
                                   output_params=["-crf", "30", "-preset", "slow"])

    def grab_camera() -> np.ndarray:
        renderer.update_scene(data, camera="usb_cam")
        return cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)

    status_text = [""]
    show_detections = [False]

    def record_frame():
        nonlocal frames_written
        if video is None:
            return
        ov_renderer.update_scene(data, camera="overview")
        left = cv2.cvtColor(ov_renderer.render(), cv2.COLOR_RGB2BGR)
        cam = grab_camera()
        if show_detections[0]:
            node.image_callback(cam)
            cam = node.annotate(cam)
        right = cv2.resize(cam, (640, 480), interpolation=cv2.INTER_AREA)
        cv2.putText(left, status_text[0], (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        cam_label = "usb_cam: detecting" if show_detections[0] else "usb_cam: detection disabled"
        cv2.putText(right, cam_label, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        video.append_data(cv2.cvtColor(np.hstack([left, right]), cv2.COLOR_BGR2RGB))
        frames_written += 1

    viewer = None
    next_frame_t = [0.0]

    def step(n: int = 1):
        for _ in range(n):
            robot.apply()
            mujoco.mj_step(model, data)
            if video is not None and data.time >= next_frame_t[0]:
                record_frame()
                next_frame_t[0] += 1.0 / fps
            if viewer is not None:
                if not viewer.is_running():
                    raise KeyboardInterrupt
                if int(round(data.time / dt)) % 8 == 0:
                    viewer.sync()
                    time.sleep(8 * dt)

    def move(p_from, p_to, yaw_from, yaw_to, duration, label):
        status_text[0] = label
        n = int(duration / dt)
        for k in range(n):
            a = smoothstep((k + 1) / n)
            if k % 5 == 0 or k == n - 1:
                robot.ik(p_from + a * (p_to - p_from),
                         top_down_rotation(yaw_from + a * (yaw_to - yaw_from)))
            step()

    def hold(duration, label):
        status_text[0] = label
        step(int(duration / dt))

    def commanded_tcp():
        p, R = robot.fk(robot.q_cmd)
        return p, float(np.arctan2(R[1, 0], R[0, 0]))

    # ---- 1. move the hand camera to the scan pose ---------------------------
    hold(0.3, "start")
    p0, yaw0 = commanded_tcp()
    move(p0, SCAN_TCP_POS, yaw0, yaw0, 2.0, "move to the scan pose")
    hold(0.7, "scan pose reached")

    # ---- 2. sensing: the client sequence of ar_sensing_node.cpp ------------
    print("== Sensing ==")
    status_text[0] = "cameraStatus(enable=true), detecting markers"
    print("cameraStatus(enable=True)  ->", node.camera_status(CameraStatusRequest(True)))
    show_detections[0] = True
    n_images = 0
    for _ in range(int(MAX_FREQUENCY * 1.0)):          # about one second of images
        step(int(1.0 / MAX_FREQUENCY / dt))
        image = grab_camera()
        node.image_callback(image)
        n_images += 1
    response = node.locate_objects()
    annotated = node.annotate(image)
    cv2.imwrite(args.detections, annotated)
    T_world_cam = camera_world_transform(model, data)
    joint_speed = float(np.abs(data.qvel[robot.dadr]).max())
    print(f"hand camera at ({T_world_cam[0, 3]:+.3f}, {T_world_cam[1, 3]:+.3f}, {T_world_cam[2, 3]:+.3f}) m "
          f"in the world (from forward kinematics), max joint speed {joint_speed:.1e} rad/s")
    print(f"processed {n_images} images of {CAM_W}x{CAM_H}, "
          f"fx=fy={K[0, 0]:.1f} px, cx={K[0, 2]:.1f}, cy={K[1, 2]:.1f}")
    print(f"LocateObjects() -> status={response.status}, {len(response.ObjPoses)} poses (camera frame):")
    for mid, p in zip(response.ids, response.ObjPoses):
        print(f"  id {mid}: position=({p.position.x:+.4f}, {p.position.y:+.4f}, {p.position.z:+.4f}) "
              f"orientation=({p.orientation.x:+.4f}, {p.orientation.y:+.4f}, "
              f"{p.orientation.z:+.4f}, {p.orientation.w:+.4f})")
    print("cameraStatus(enable=False) ->", node.camera_status(CameraStatusRequest(False)))
    show_detections[0] = False
    print("saved", os.path.relpath(args.detections))

    # ---- 3. client side: poses in the world frame, compared to ground truth -
    T_world_obj = {mid: T_world_cam @ pose_to_matrix(p)
                   for mid, p in zip(response.ids, response.ObjPoses)}

    print("\n== Estimated marker poses in the world frame vs MuJoCo ground truth ==")
    print("  id   estimated xyz [m]            ground truth xyz [m]         pos err [mm]  rot err [deg]")
    ok_detect, ok_pos, ok_rot = True, True, True
    max_pos, max_rot = 0.0, 0.0
    for name, mid, _, _, _ in OBJECTS:
        sid = model.site(f"{name}_marker_gt").id
        gt_p = data.site_xpos[sid]
        gt_R = data.site_xmat[sid].reshape(3, 3)
        if mid not in T_world_obj:
            print(f"  {mid:2d}   NOT DETECTED")
            ok_detect = False
            continue
        T = T_world_obj[mid]
        e_pos = float(np.linalg.norm(T[:3, 3] - gt_p))
        e_rot = rot_angle_deg(T[:3, :3], gt_R)
        max_pos, max_rot = max(max_pos, e_pos), max(max_rot, e_rot)
        ok_pos &= e_pos < POS_TOL
        ok_rot &= e_rot < ROT_TOL_DEG
        print(f"  {mid:2d}   ({T[0, 3]:+.4f}, {T[1, 3]:+.4f}, {T[2, 3]:+.4f})   "
              f"({gt_p[0]:+.4f}, {gt_p[1]:+.4f}, {gt_p[2]:+.4f})   {e_pos * 1000:8.2f}      {e_rot:6.2f}")
    unexpected = sorted(set(response.ids) - {o[1] for o in OBJECTS})
    if unexpected:
        print("  unexpected marker ids:", unexpected)
        ok_detect = False

    # ---- 4. the robot uses the estimated pose -------------------------------
    print(f"\n== Pick of the cube with marker id {args.target_id}, using the estimated pose ==")
    ok_pick, lift = False, 0.0
    target = next((o for o in OBJECTS if o[1] == args.target_id), None)
    if target is None or args.target_id not in T_world_obj:
        print("  target not located, no motion")
    else:
        renderer_closed = False
        if args.view:
            renderer.close()
            renderer_closed = True
            from mujoco import viewer as mj_viewer
            viewer = mj_viewer.launch_passive(model, data)
        try:
            T = T_world_obj[args.target_id]
            # Cube centre: half a cube below the marker, along the marker normal.
            centre = T[:3, 3] - T[:3, 2] * (CUBE_SIZE / 2.0)
            # Yaw of the cube; a cube looks the same every 90 degrees, so take
            # the equivalent yaw closest to the current gripper yaw.
            p0, yaw0 = commanded_tcp()
            yaw = np.arctan2(T[1, 0], T[0, 0])
            yaw = yaw0 + (yaw - yaw0 + np.pi / 4) % (np.pi / 2) - np.pi / 4
            # The finger pads are behind the finger tips, so the tool centre
            # point goes slightly below the cube centre.
            grasp = centre - np.array([0.0, 0.0, GRASP_TCP_BELOW_CENTRE])
            above = centre + np.array([0.0, 0.0, 0.12])
            obj_body = model.body(target[0]).id
            z_before = float(data.xpos[obj_body][2])

            move(p0, above, yaw0, yaw, 2.5, "move above the located cube")
            hold(0.4, "move above the located cube")
            gt_centre = data.xpos[obj_body].copy()
            p_tcp, _ = robot.tcp_pose()
            print(f"  TCP above cube: horizontal offset to the true cube centre = "
                  f"{np.linalg.norm(p_tcp[:2] - gt_centre[:2]) * 1000:.2f} mm")
            # The position actuators of the model sag under gravity. The tool
            # position from forward kinematics gives the steady-state error,
            # which is added to the following targets.
            bias = above - p_tcp
            move(above, above + bias, yaw, yaw, 0.5, "correct the tracking error")
            hold(0.4, "correct the tracking error")
            p_tcp, _ = robot.tcp_pose()
            print(f"  after correcting the tracking error of the arm           = "
                  f"{np.linalg.norm(p_tcp[:2] - gt_centre[:2]) * 1000:.2f} mm")
            move(above + bias, grasp + bias, yaw, yaw, 1.5, "descend")
            hold(0.2, "descend")
            robot.grip = GRIPPER_CLOSED
            hold(0.8, "close gripper")
            move(grasp + bias, above + bias + np.array([0, 0, 0.05]), yaw, yaw, 1.5, "lift")
            hold(0.7, "hold")
            lift = float(data.xpos[obj_body][2]) - z_before
            ok_pick = lift > LIFT_MIN
            print(f"  cube height change after lift = {lift * 1000:.1f} mm (required > {LIFT_MIN * 1000:.0f} mm)")
            if viewer is not None:
                print("  close the viewer window to finish")
                while viewer.is_running():
                    viewer.sync()
                    time.sleep(0.02)
        except KeyboardInterrupt:
            print("  viewer closed before the motion finished")
        finally:
            if viewer is not None:
                viewer.close()
            if not renderer_closed:
                renderer.close()

    if video is not None:
        video.close()
        ov_renderer.close()
        print(f"saved {args.record} ({frames_written} frames, "
              f"{os.path.getsize(args.record) / 1e6:.2f} MB)")

    # ---- 5. verdict ----------------------------------------------------------
    n_det = len([m for m in response.ids if m in {o[1] for o in OBJECTS}])
    print("\n== Checks ==")
    print(f"  markers detected : {n_det}/{len(OBJECTS)}  {'ok' if ok_detect else 'FAILED'}")
    print(f"  position error   : max {max_pos * 1000:.2f} mm (tolerance {POS_TOL * 1000:.0f} mm)  "
          f"{'ok' if ok_pos and ok_detect else 'FAILED'}")
    print(f"  orientation error: max {max_rot:.2f} deg (tolerance {ROT_TOL_DEG:.0f} deg)  "
          f"{'ok' if ok_rot and ok_detect else 'FAILED'}")
    print(f"  pick             : cube lifted {lift * 1000:.1f} mm (minimum {LIFT_MIN * 1000:.0f} mm)  "
          f"{'ok' if ok_pick else 'FAILED'}")
    passed = ok_detect and ok_pos and ok_rot and ok_pick
    print(f"  run time         : {time.time() - t_start:.1f} s")
    print("\nRESULT: " + ("PASS" if passed else "FAIL"))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
