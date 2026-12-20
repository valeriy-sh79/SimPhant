# -*- coding: utf-8 -*-
# =============================================================================
#  SimPhant® — Multibody Dynamics Simulation Software
#  Version: 2026.12.1
#  Module: unit_robotics.py
#  Description:
#      Universal serial-chain discovery, Forward Kinematics (FK), analytical
#      Geometric Jacobian, 6-DOF Damped Least-Squares Inverse Kinematics (IK)
#      solver with box-constraint joint limits, and the RoboticsWindow UI.
#
#  Copyright (C) 2026  Valeriy Shapovalov
#  GitHub: https://github.com/valeriy-sh79

#  This file is part of SimPhant.
#
#  SimPhant is free software: you can redistribute it and/or modify
#  it under the terms of the GNU General Public License as published by
#  the Free Software Foundation, either version 3 of the License, or
#  (at your option) any later version.
#
#  SimPhant is distributed in the hope that it will be useful,
#  but WITHOUT ANY WARRANTY; without even the implied warranty of
#  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#  GNU General Public License for more details.
#
#  You should have received a copy of the GNU General Public License
#  along with SimPhant.  If not, see <https://www.gnu.org/licenses/>.
# =============================================================================

from dataclasses import dataclass, field
from collections import deque
from time import perf_counter
import ctypes
from ctypes import wintypes
import gc
import os
import re
import sys
import numpy as np
import pyvista as pv
import pyqtgraph as pg
from scipy.interpolate import BPoly, CubicSpline
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation, Slerp

from PySide6.QtWidgets import (
    QApplication, QDialog, QVBoxLayout, QHBoxLayout, QGridLayout, QGroupBox,
    QLabel, QComboBox, QPushButton, QCheckBox, QTableWidget,
    QTableWidgetItem, QHeaderView, QSlider, QDoubleSpinBox,
    QSpinBox, QTabWidget, QWidget, QMessageBox, QFrame, QSplitter,
    QTreeWidgetItem, QDockWidget, QAbstractItemView, QSizePolicy,
    QListWidget, QListWidgetItem,
)
from PySide6.QtCore import Qt, QTimer, QEvent, QAbstractNativeEventFilter
from PySide6.QtGui import QColor, QFont, QPalette, QAccessible

from unit_joints import JointType
from unit_kinematics import RFrame, MMtoM
from unit_motions import JointMotion, MotionControlMode
from unit_spline import format_spline_expression
from math_kernels import (
    matrix_to_pos_angles_deg_numba,
    pos_angles_deg_to_matrix_numba,
    so3_rotvec_numba,
    forward_kinematics_chain_numba,
    compute_geometric_jacobian_numba,
    compute_pose_error_numba,
    solve_ik_dls_numba,
)


# =============================================================================
#  WINDOWS UI AUTOMATION (WM_GETOBJECT) SHIELD
# =============================================================================
_WM_GETOBJECT = 0x003D
_WIN_MSG_ID_OFFSET = wintypes.MSG.message.offset if sys.platform == "win32" else 8
_GLOBAL_UIA_SHIELD = None


class WinUiaNativeEventFilter(QAbstractNativeEventFilter):
    """
    Prevents Windows 11 background UI Automation clients (WM_GETOBJECT = 0x003D) from
    attaching synchronous COM property-change hooks onto QTableWidget / QSlider / QDoubleSpinBox,
    which otherwise stall Qt's Win32 message loop for 125-260 ms during live slider drags.
    """
    def __init__(self):
        super().__init__()
        self.enabled = True
        self.blocked_wm_getobject = 0

    def nativeEventFilter(self, eventType, message):
        if sys.platform != "win32" or eventType != b"windows_generic_MSG":
            return False, 0

        msg_id = ctypes.c_uint.from_address(int(message) + _WIN_MSG_ID_OFFSET).value
        if self.enabled and msg_id == _WM_GETOBJECT:
            self.blocked_wm_getobject += 1
            if QAccessible.isActive():
                QAccessible.setActive(False)
            return True, 0

        return False, 0


def install_win_uia_shield():
    """Installs the singleton Win32 WM_GETOBJECT shield on QApplication (idempotent)."""
    global _GLOBAL_UIA_SHIELD
    if sys.platform != "win32":
        return None
    app_qt = QApplication.instance()
    if app_qt is None:
        return None
    if _GLOBAL_UIA_SHIELD is None:
        _GLOBAL_UIA_SHIELD = WinUiaNativeEventFilter()
        app_qt.installNativeEventFilter(_GLOBAL_UIA_SHIELD)
    if QAccessible.isActive():
        QAccessible.setActive(False)
    return _GLOBAL_UIA_SHIELD


def is_dark_ui_theme(widget=None) -> bool:
    """Detects whether the active Qt or Windows color scheme is dark (matches main.py)."""
    app = QApplication.instance()
    if app is not None:
        style_hints = app.styleHints()
        if style_hints is not None and hasattr(style_hints, "colorScheme"):
            try:
                color_scheme = style_hints.colorScheme()
                if color_scheme == Qt.ColorScheme.Dark:
                    return True
                if color_scheme == Qt.ColorScheme.Light:
                    return False
            except Exception:
                pass

    palette = widget.palette() if widget is not None else (app.palette() if app is not None else None)
    if palette is not None:
        return palette.color(QPalette.Window).lightness() < 128

    return False


class RoboticsChainError(ValueError):
    """Raised when a valid serial kinematic chain cannot be constructed between two bodies."""


def matrix_to_pos_angles_deg(rot_matrix):
    """
    Converts a 3x3 rotation matrix to SimPhant's [Yaw(Z), Pitch(Y), Roll(X)] Euler array in degrees
    (extrinsic 'xyz' convention matching RigidBody.pos_angles and RFrame.orientation).
    """
    return matrix_to_pos_angles_deg_numba(np.ascontiguousarray(rot_matrix, dtype=np.float64))


def pos_angles_deg_to_matrix(orientation_zyx_deg):
    """
    Converts SimPhant's [Yaw(Z), Pitch(Y), Roll(X)] array in degrees to a 3x3 rotation matrix.
    """
    return pos_angles_deg_to_matrix_numba(np.ascontiguousarray(orientation_zyx_deg, dtype=np.float64))


def _rot_z(theta):
    """3x3 elemental rotation matrix about local Z axis by angle `theta` (radians)."""
    c = float(np.cos(theta))
    s = float(np.sin(theta))
    return np.array([
        [c, -s, 0.0],
        [s,  c, 0.0],
        [0.0, 0.0, 1.0],
    ], dtype=float)


def _joint_triad_i(joint):
    """Returns the 3x3 orthonormal joint triad [a_i, b_i, axis_i] in body_i's local frame."""
    return np.column_stack((joint.local_a_i, joint.local_b_i, joint.local_axis_i))


def _joint_triad_j(joint):
    """Returns the 3x3 orthonormal joint triad [a_j, b_j, axis_j] in body_j's local frame."""
    return np.column_stack((joint.local_a_j, joint.local_b_j, joint.local_axis_j))


def measure_joint_coordinate_si(joint):
    """
    Measures the intrinsic joint coordinate q (`joint.body_i` -> `joint.body_j`) in SI units
    (`rad` for Revolute, `m` for Prismatic) directly from the current global poses of
    `joint.body_i` and `joint.body_j`.
    Matches `MBSolver.initialize_motions()`, `MBSolver.evaluate_derivatives()`, and
    `forward_kinematics_chain_numba` (which already applies `step.direction_sign` internally).
    """
    A_i = joint.body_i.principal_axes
    A_j = joint.body_j.principal_axes
    v_glob_i = A_i @ joint.local_axis_i

    if joint.joint_type == JointType.REVOLUTE:
        ref_i_glob = A_i @ joint.local_a_i
        ref_j_glob = A_j @ joint.local_a_j
        y_axis = np.cross(v_glob_i, ref_i_glob)
        proj_j = ref_j_glob - np.dot(ref_j_glob, v_glob_i) * v_glob_i
        norm_p = np.linalg.norm(proj_j)
        if norm_p > 1e-8:
            proj_j = proj_j / norm_p
        return float(np.arctan2(np.dot(y_axis, proj_j), np.dot(ref_i_glob, proj_j)))

    if joint.joint_type == JointType.PRISMATIC:
        s_i_glob = A_i @ joint.local_pos_i
        s_j_glob = A_j @ joint.local_pos_j
        d = (joint.body_j.cog + s_j_glob) - (joint.body_i.cog + s_i_glob)
        return float(np.dot(d, v_glob_i))

    return 0.0


@dataclass
class ChainStep:
    """One directed joint step from `parent_body` to `child_body` along a kinematic chain."""
    joint: object
    parent_body: object
    child_body: object
    direction_sign: int       # +1 if parent == joint.body_i and child == joint.body_j, else -1
    dof_index: int | None     # 0..N_dof-1 for REVOLUTE/PRISMATIC, None for FIXED
    F_i: np.ndarray = field(repr=False, default=None)
    F_j: np.ndarray = field(repr=False, default=None)


@dataclass
class FKState:
    """Result of a pure Forward Kinematics evaluation for a vector `q`."""
    q: np.ndarray
    body_poses: dict          # body_name -> (pos_m (3,), rot_3x3 (3,3))
    tcp_pos: np.ndarray       # (3,) global TCP position in meters
    tcp_rot: np.ndarray       # (3,3) global TCP rotation matrix
    joint_anchors: list       # list of (3,) global anchor positions for each active DOF
    joint_axes: list          # list of (3,) global signed unit axis vectors for each active DOF


@dataclass
class IKResult:
    """Result of an Inverse Kinematics solve."""
    success: bool
    q: np.ndarray
    iterations: int
    pos_error_mm: float
    rot_error_deg: float
    tcp_pos: np.ndarray
    tcp_rot: np.ndarray
    saturated_joints: list
    message: str


@dataclass
class TrajectoryWaypoint:
    """One timestamped Cartesian / Joint-Space waypoint for Step 3 trajectory planning."""
    time_s: float
    pos_m: np.ndarray
    rot_mat: np.ndarray
    segment_type: str = "MOVEL"   # "MOVEL" (Cartesian Linear + SLERP) or "MOVEJ" (Joint-Space)
    label: str = ""


@dataclass
class TrajectoryResult:
    """Complete solved joint-space and task-space trajectory ready for preview & spline export."""
    success: bool
    times: np.ndarray                # (N,) timestamps in seconds starting at 0.0
    q_traj: np.ndarray               # (N, N_dof) unwrapped SI joint positions (rad or m)
    qd_traj: np.ndarray              # (N, N_dof) SI joint velocities (rad/s or m/s)
    qdd_traj: np.ndarray             # (N, N_dof) SI joint accelerations (rad/s^2 or m/s^2)
    tcp_pos_traj: np.ndarray         # (N, 3) achieved global TCP positions in meters
    target_pos_traj: np.ndarray      # (N, 3) reference Cartesian positions in meters
    pos_err_mm_traj: np.ndarray      # (N,) Cartesian tracking error in mm
    waypoint_indices: list           # sample index for each user waypoint
    waypoint_converged: list         # bool per user waypoint
    waypoint_errors_mm: list         # pos error (mm) at each user waypoint
    waypoint_rot_errors_deg: list    # rot error (deg) at each user waypoint
    failed_samples: int
    max_pos_error_mm: float
    max_rot_error_deg: float
    saturated_joints: list
    message: str
    co_q_traj: np.ndarray | None = None
    co_qd_traj: np.ndarray | None = None
    co_qdd_traj: np.ndarray | None = None
    co_pos_err_mm_traj: np.ndarray | None = None
    co_max_pos_error_mm: float = 0.0
    co_failed_samples: int = 0


@dataclass
class ZMPStabilityResult:
    """Complete Step 4 Whole-Body CoM, Angular Momentum, ZMP & Support Polygon analysis."""
    source_label: str                # e.g. "Dynamic Simulation (MBSolver)" or "Kinematic Trajectory Preview"
    times: np.ndarray                # (N,) timestamps in seconds
    total_mass_kg: float
    support_feet_mass_kg: float
    support_feet_names: list[str]
    support_mode_desc: str           # e.g. "Floor Contacts (2 pairs)" or "Fixed-to-Ground Feet"
    floor_h0_m: float                # ground elevation along upward normal n_hat (meters)
    n_hat: np.ndarray                # (3,) upward unit normal (-g / ||g||)
    e1_hat: np.ndarray               # (3,) primary horizontal axis on floor plane
    e2_hat: np.ndarray               # (3,) secondary horizontal axis on floor plane
    axis_labels: tuple[str, str, str]  # e.g. ("X", "Y", "Z")
    com_3d_m: np.ndarray             # (N, 3) whole-body 3D CoM in global meters
    com_2d_mm: np.ndarray            # (N, 2) projected CoM on (e1, e2) in mm
    zmp_3d_m: np.ndarray             # (N, 3) 3D ZMP point on floor plane (NaN during flight)
    zmp_2d_mm: np.ndarray            # (N, 2) 2D ZMP on (e1, e2) in mm (NaN during flight)
    zmp_lipm_2d_mm: np.ndarray       # (N, 2) point-mass LIPM ZMP (without dL/dt) in mm
    fn_total_N: np.ndarray           # (N,) net upward vertical ground reaction force M*(a_com - g).n_hat [N]
    flight_mask: np.ndarray          # (N,) bool True when unloaded / in flight (fn_total <= threshold)
    zmp_margin_mm: np.ndarray        # (N,) signed distance inside support polygon (+ inside, - outside/tipping)
    com_margin_mm: np.ndarray        # (N,) signed distance of static CoM projection inside support polygon
    support_polygons_2d_mm: list     # length N list of (K_i, 2) CCW convex polygon vertices in mm (or None)
    foot_outlines_t0_mm: dict        # foot_name -> (M_f, 2) CCW sole outline at t=0 in mm
    foot_normal_forces_N: dict       # foot_name -> (N,) contact normal force [N] if contact pairs exist
    is_stable: bool
    min_zmp_margin_mm: float
    min_zmp_time_s: float
    min_com_margin_mm: float
    unstable_frames: int
    flight_frames: int
    summary_message: str
    cop_2d_mm: np.ndarray | None = None  # (N, 2) Measured Contact CoP on floor in mm (when Mode A contacts exist)


def _quintic_step(tau: float) -> float:
    """Minimum-jerk quintic time-scaling s(tau) = 10*tau^3 - 15*tau^4 + 6*tau^5 on [0, 1]."""
    u = float(np.clip(tau, 0.0, 1.0))
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def _build_c2_clamped_bpoly(t_knots: np.ndarray, y_knots: np.ndarray) -> BPoly:
    """
    Constructs a C2-continuous piecewise quintic BPoly through `(t_knots, y_knots)`
    with exact zero velocity and zero acceleration at `t_knots[0]` and `t_knots[-1]`.
    `y_knots` has shape `(M, D)`.
    """
    m = len(t_knots)
    if m == 2:
        derivs = [
            [y_knots[0], np.zeros_like(y_knots[0]), np.zeros_like(y_knots[0])],
            [y_knots[1], np.zeros_like(y_knots[1]), np.zeros_like(y_knots[1])],
        ]
        return BPoly.from_derivatives(t_knots, derivs)

    cs = CubicSpline(t_knots, y_knots, axis=0, bc_type="clamped")
    v_int = cs(t_knots, 1)
    a_int = cs(t_knots, 2)
    derivs = [[y_knots[0], np.zeros_like(y_knots[0]), np.zeros_like(y_knots[0])]]
    for idx in range(1, m - 1):
        derivs.append([y_knots[idx], v_int[idx], a_int[idx]])
    derivs.append([y_knots[-1], np.zeros_like(y_knots[-1]), np.zeros_like(y_knots[-1])])
    return BPoly.from_derivatives(t_knots, derivs)


class KinematicChain:
    """
    Robot-agnostic kinematic chain discovered directly from SimPhant `RigidBody`, `Joint`,
    and `RFrame` objects. Supports arbitrary serial chains of REVOLUTE, PRISMATIC, and FIXED
    joints, plus automatic rigid propagation to side-branch subtrees and attached RFrames.
    """
    SUPPORTED_JOINT_TYPES = (JointType.REVOLUTE, JointType.PRISMATIC, JointType.FIXED)
    ACTIVE_JOINT_TYPES = (JointType.REVOLUTE, JointType.PRISMATIC)

    def __init__(self, physics_bodies, joints_list, base_body_name, ee_body_name,
                 tcp_rf=None, rframes_list=None, co_support_body_name=None,
                 _stop_body_names=None, _exclude_ee_side_branches=False):
        self.physics_bodies = physics_bodies
        self.joints_list = joints_list
        self.rframes_list = rframes_list if rframes_list is not None else []

        if base_body_name not in physics_bodies:
            raise RoboticsChainError(f"Base body '{base_body_name}' not found in scene.")
        if ee_body_name not in physics_bodies:
            raise RoboticsChainError(f"End-Effector body '{ee_body_name}' not found in scene.")
        if base_body_name == ee_body_name:
            raise RoboticsChainError("Base Body and End-Effector Body must be different bodies.")

        self.base_body = physics_bodies[base_body_name]
        self.ee_body = physics_bodies[ee_body_name]
        self.tcp_rf = tcp_rf

        self.chain_steps: list[ChainStep] = []
        self.active_joints: list = []
        self.active_steps: list[ChainStep] = []
        self.chain_bodies: list = []
        self.side_branch_bodies: dict[str, list] = {}  # chain_body_name -> list of side-branch RigidBody objects
        self.co_support_chain: KinematicChain | None = None
        self.co_junction_body = None
        self.co_enforce_limits: bool = True

        self._discover_chain()
        if co_support_body_name and co_support_body_name not in ("", "__NONE__", base_body_name):
            self._discover_co_support_chain(co_support_body_name)
        self._discover_side_branches(
            stop_body_names=_stop_body_names,
            exclude_ee_side_branches=_exclude_ee_side_branches,
        )
        self._capture_tcp_offset()
        self._capture_initial_snapshot()
        self._pack_numba_arrays()
        self._cache_moved_scene_elements()

        self.current_q = self.initial_q.copy()

    @property
    def num_dof(self) -> int:
        return len(self.active_joints)

    @staticmethod
    def is_body_fixed_to_ground(body, joints_list) -> bool:
        """
        Returns True if `body` is rigidly constrained to `Ground` via one or more
        enabled `JointType.FIXED` joints (or if `body` itself is `Ground`).
        """
        if body is None:
            return False
        if getattr(body, 'is_ground', False):
            return True
        if not getattr(body, 'enabled', True):
            return False

        fixed_adj = {}
        for joint in (joints_list or ()):
            if not getattr(joint, 'enabled', True) or joint.joint_type != JointType.FIXED:
                continue
            b_i = joint.body_i
            b_j = joint.body_j
            if b_i is None or b_j is None:
                continue
            if not getattr(b_i, 'enabled', True) or not getattr(b_j, 'enabled', True):
                continue
            fixed_adj.setdefault(b_i.name, []).append(b_j)
            fixed_adj.setdefault(b_j.name, []).append(b_i)

        visited = {body.name}
        queue = deque([body])
        while queue:
            curr = queue.popleft()
            if getattr(curr, 'is_ground', False):
                return True
            for nbr in fixed_adj.get(curr.name, ()):
                if nbr.name not in visited:
                    visited.add(nbr.name)
                    queue.append(nbr)
        return False

    def is_base_fixed_to_ground(self, joints_list=None) -> bool:
        """
        Returns True if `self.base_body` is rigidly constrained to `Ground` via one or more
        enabled `JointType.FIXED` joints (or if `self.base_body` itself is `Ground`).
        """
        joints = joints_list if joints_list is not None else self.joints_list
        return self.is_body_fixed_to_ground(self.base_body, joints)

    # ------------------------------------------------------------------
    # Graph Discovery & Subtree Bookkeeping
    # ------------------------------------------------------------------
    def _discover_chain(self):
        """Finds the kinematic path of enabled joints from `base_body` to `ee_body` via BFS."""
        adj = {}
        for joint in self.joints_list:
            if not getattr(joint, 'enabled', True):
                continue
            b_i = joint.body_i
            b_j = joint.body_j
            if b_i is None or b_j is None:
                continue
            if not getattr(b_i, 'enabled', True) or not getattr(b_j, 'enabled', True):
                continue
            # Do not traverse through Ground unless Ground was explicitly chosen as Base Body
            if b_i.is_ground and b_i.name != self.base_body.name:
                continue
            if b_j.is_ground and b_j.name != self.base_body.name:
                continue
            adj.setdefault(b_i.name, []).append((b_j.name, joint, +1))
            adj.setdefault(b_j.name, []).append((b_i.name, joint, -1))

        queue = deque([self.base_body.name])
        prev = {self.base_body.name: None}

        while queue:
            curr_name = queue.popleft()
            if curr_name == self.ee_body.name:
                break
            for nbr_name, joint, sign in adj.get(curr_name, []):
                if nbr_name not in prev:
                    prev[nbr_name] = (curr_name, joint, sign)
                    queue.append(nbr_name)

        if self.ee_body.name not in prev:
            raise RoboticsChainError(
                f"No connected path of enabled joints found between "
                f"'{self.base_body.name}' and '{self.ee_body.name}'."
            )

        # Reconstruct path from base_body -> ee_body
        raw_edges = []
        cursor = self.ee_body.name
        while prev[cursor] is not None:
            parent_name, joint, sign = prev[cursor]
            raw_edges.append((parent_name, cursor, joint, sign))
            cursor = parent_name
        raw_edges.reverse()

        self.chain_bodies = [self.base_body]
        dof_counter = 0
        for parent_name, child_name, joint, sign in raw_edges:
            if joint.joint_type not in self.SUPPORTED_JOINT_TYPES:
                raise RoboticsChainError(
                    f"Joint '{joint.name}' on the path has type '{joint.joint_type.name}', "
                    f"which is not supported in a serial kinematic chain (use REVOLUTE, PRISMATIC, or FIXED)."
                )
            parent_body = self.physics_bodies[parent_name]
            child_body = self.physics_bodies[child_name]

            if joint.joint_type in self.ACTIVE_JOINT_TYPES:
                dof_idx = dof_counter
                dof_counter += 1
            else:
                dof_idx = None

            step = ChainStep(
                joint=joint,
                parent_body=parent_body,
                child_body=child_body,
                direction_sign=sign,
                dof_index=dof_idx,
                F_i=_joint_triad_i(joint),
                F_j=_joint_triad_j(joint),
            )
            self.chain_steps.append(step)
            self.chain_bodies.append(child_body)
            if dof_idx is not None:
                self.active_joints.append(joint)
                self.active_steps.append(step)

        if self.num_dof == 0:
            raise RoboticsChainError(
                f"Path from '{self.base_body.name}' to '{self.ee_body.name}' contains "
                f"no movable (Revolute or Prismatic) joints."
            )

    def _discover_co_support_chain(self, co_support_body_name: str):
        """
        Discovers an optional secondary anchored support chain (e.g. `right_ankle_roll_link -> pelvis`
        when the primary chain is `left_ankle_roll_link -> pelvis` or `left_ankle_roll_link -> torso_link`).
        Finds the first moving primary-chain body (`co_junction_body`) reached from `co_support_body_name`.
        """
        if co_support_body_name not in self.physics_bodies:
            raise RoboticsChainError(f"Pinned Co-Support body '{co_support_body_name}' not found in scene.")
        if any(b.name == co_support_body_name for b in self.chain_bodies):
            raise RoboticsChainError(
                f"Pinned Co-Support body '{co_support_body_name}' already lies directly on the primary chain."
            )

        adj = {}
        for joint in self.joints_list:
            if not getattr(joint, 'enabled', True):
                continue
            if joint.joint_type not in self.SUPPORTED_JOINT_TYPES:
                continue
            b_i, b_j = joint.body_i, joint.body_j
            if b_i is None or b_j is None or b_i.is_ground or b_j.is_ground:
                continue
            if not getattr(b_i, 'enabled', True) or not getattr(b_j, 'enabled', True):
                continue
            adj.setdefault(b_i.name, []).append(b_j.name)
            adj.setdefault(b_j.name, []).append(b_i.name)

        moving_primary_names = {b.name for b in self.chain_bodies[1:]}
        visited = {co_support_body_name, self.base_body.name}
        queue = deque([co_support_body_name])
        junction_name = None

        while queue:
            curr = queue.popleft()
            if curr in moving_primary_names:
                junction_name = curr
                break
            for nbr in adj.get(curr, ()):
                if nbr not in visited:
                    visited.add(nbr)
                    queue.append(nbr)

        if junction_name is None:
            raise RoboticsChainError(
                f"No supported joint path connects Pinned Co-Support '{co_support_body_name}' "
                f"to the moving bodies of '{self.base_body.name} → {self.ee_body.name}'."
            )

        primary_set = {b.name for b in self.chain_bodies}
        self.co_junction_body = self.physics_bodies[junction_name]
        self.co_support_chain = KinematicChain(
            physics_bodies=self.physics_bodies,
            joints_list=self.joints_list,
            base_body_name=co_support_body_name,
            ee_body_name=junction_name,
            tcp_rf=None,  # Track the junction body's exact 6D CoG frame
            rframes_list=self.rframes_list,
            co_support_body_name=None,
            _stop_body_names=primary_set,
            _exclude_ee_side_branches=True,
        )

    def _discover_side_branches(self, stop_body_names=None, exclude_ee_side_branches=False):
        """
        For each moving body in the chain, finds any downstream side-branch bodies
        (e.g. a second arm on a torso, or gripper fingers on a wrist) so they ride
        along rigidly whenever that chain body moves.
        """
        chain_body_names = {b.name for b in self.chain_bodies}
        adj = {}
        for joint in self.joints_list:
            if not getattr(joint, 'enabled', True):
                continue
            b_i, b_j = joint.body_i, joint.body_j
            if b_i is None or b_j is None or b_i.is_ground or b_j.is_ground:
                continue
            if not getattr(b_i, 'enabled', True) or not getattr(b_j, 'enabled', True):
                continue
            adj.setdefault(b_i.name, []).append(b_j.name)
            adj.setdefault(b_j.name, []).append(b_i.name)

        visited_global = set(chain_body_names)
        if stop_body_names:
            visited_global.update(stop_body_names)

        # Also protect stationary bodies rigidly behind `base_body` (e.g. `Box_Foot_L` fixed to `left_ankle_roll_link`)
        q_base = deque([self.base_body.name])
        while q_base:
            curr_b = q_base.popleft()
            for nbr in adj.get(curr_b, ()):
                if nbr not in visited_global:
                    visited_global.add(nbr)
                    q_base.append(nbr)

        # Exclude all bodies owned by `co_support_chain` (including its stationary foot/pad)
        if self.co_support_chain is not None:
            for b in self.co_support_chain.chain_bodies[:-1]:
                visited_global.add(b.name)
            for b_list in self.co_support_chain.side_branch_bodies.values():
                for b in b_list:
                    visited_global.add(b.name)
            q_co_base = deque([self.co_support_chain.base_body.name])
            while q_co_base:
                curr_cb = q_co_base.popleft()
                for nbr in adj.get(curr_cb, ()):
                    if nbr not in visited_global:
                        visited_global.add(nbr)
                        q_co_base.append(nbr)

        moving_bodies_slice = self.chain_bodies[1:-1] if exclude_ee_side_branches else self.chain_bodies[1:]
        if exclude_ee_side_branches and len(self.chain_bodies) >= 2:
            self.side_branch_bodies[self.chain_bodies[-1].name] = []

        # Skip base_body (index 0) because base_body stays stationary in chain FK
        for chain_body in moving_bodies_slice:
            branch_list = []
            queue = deque([chain_body.name])
            while queue:
                curr = queue.popleft()
                for nbr in adj.get(curr, []):
                    if nbr not in visited_global:
                        visited_global.add(nbr)
                        nbr_body = self.physics_bodies.get(nbr)
                        if nbr_body is not None and not nbr_body.is_ground:
                            branch_list.append(nbr_body)
                            queue.append(nbr)
            self.side_branch_bodies[chain_body.name] = branch_list

    def _capture_tcp_offset(self):
        """Captures the constant local offset of the TCP relative to `ee_body`."""
        A_ee = self.ee_body.principal_axes
        r_ee = self.ee_body.cog

        if self.tcp_rf is not None:
            if getattr(self.tcp_rf, 'parent_body', None) is self.ee_body and hasattr(self.tcp_rf, 'local_position'):
                self.tcp_local_pos = self.tcp_rf.local_position.copy()
                self.tcp_local_rot = self.tcp_rf.local_rotation.copy()
            else:
                self.tcp_local_pos = A_ee.T @ (self.tcp_rf.position - r_ee)
                self.tcp_local_rot = A_ee.T @ self.tcp_rf.transform_matrix
        else:
            self.tcp_local_pos = np.zeros(3, dtype=float)
            self.tcp_local_rot = np.eye(3, dtype=float)

    def _capture_initial_snapshot(self):
        """Stores the initial scene state so 'Reset to Initial Pose' is exact."""
        self.initial_q = self.read_current_q_from_bodies()

        self.initial_body_states = {}
        for name, body in self.physics_bodies.items():
            if body.is_ground:
                continue
            self.initial_body_states[name] = (
                body.cog.copy(),
                body.principal_axes.copy(),
                body.pos_angles.copy(),
                body.I_check.copy() if getattr(body, 'I_check', None) is not None else None,
            )

        self.initial_rframe_states = {}
        self.rframe_body_attachments = []  # [(rf, parent_body, p_local, R_local)]
        for rf in self.rframes_list:
            if rf.name == "Global_RF":
                continue
            self.initial_rframe_states[rf.name] = (
                rf.position.copy(),
                rf.orientation.copy(),
                rf.transform_matrix.copy(),
            )
            if getattr(rf, 'is_cog', False):
                continue
            # Attach non-CoG RFrame to its parent_body (or to ee_body if it is explicitly chosen as tcp_rf)
            parent = getattr(rf, 'parent_body', None)
            if (parent is None or getattr(parent, 'is_ground', False)) and rf is self.tcp_rf:
                parent = self.ee_body
            if parent is not None and not getattr(parent, 'is_ground', False):
                if getattr(rf, 'parent_body', None) is parent and hasattr(rf, 'local_position'):
                    p_loc = rf.local_position.copy()
                    R_loc = rf.local_rotation.copy()
                else:
                    p_loc = parent.principal_axes.T @ (rf.position - parent.cog)
                    R_loc = parent.principal_axes.T @ rf.transform_matrix
                self.rframe_body_attachments.append((rf, parent, p_loc, R_loc))

    def _pack_numba_arrays(self):
        """Pre-packs contiguous float64/int32 arrays for Numba JIT FK, Jacobian, and DLS IK."""
        n_steps = len(self.chain_steps)
        self._nb_step_types = np.empty(n_steps, dtype=np.int32)
        self._nb_step_signs = np.empty(n_steps, dtype=np.float64)
        self._nb_step_dof_idx = np.empty(n_steps, dtype=np.int32)
        self._nb_p_parent = np.empty((n_steps, 3), dtype=np.float64)
        self._nb_p_child = np.empty((n_steps, 3), dtype=np.float64)
        self._nb_F_parent = np.empty((n_steps, 3, 3), dtype=np.float64)
        self._nb_F_child_T = np.empty((n_steps, 3, 3), dtype=np.float64)
        self._nb_axis_parent = np.empty((n_steps, 3), dtype=np.float64)

        for s, step in enumerate(self.chain_steps):
            joint = step.joint
            if joint.joint_type == JointType.REVOLUTE:
                self._nb_step_types[s] = 1
            elif joint.joint_type == JointType.PRISMATIC:
                self._nb_step_types[s] = 2
            else:
                self._nb_step_types[s] = 0

            self._nb_step_signs[s] = float(step.direction_sign)
            self._nb_step_dof_idx[s] = step.dof_index if step.dof_index is not None else -1

            if step.direction_sign == 1:
                self._nb_p_parent[s] = joint.local_pos_i
                self._nb_p_child[s] = joint.local_pos_j
                self._nb_F_parent[s] = step.F_i
                self._nb_F_child_T[s] = step.F_j.T
                self._nb_axis_parent[s] = joint.local_axis_i
            else:
                self._nb_p_parent[s] = joint.local_pos_j
                self._nb_p_child[s] = joint.local_pos_i
                self._nb_F_parent[s] = step.F_j
                self._nb_F_child_T[s] = step.F_i.T
                self._nb_axis_parent[s] = joint.local_axis_j

        self._nb_dof_types = np.empty(self.num_dof, dtype=np.int32)
        for k, joint in enumerate(self.active_joints):
            self._nb_dof_types[k] = 1 if joint.joint_type == JointType.REVOLUTE else 2

        self._nb_tcp_local_pos = np.ascontiguousarray(self.tcp_local_pos, dtype=np.float64)
        self._nb_tcp_local_rot = np.ascontiguousarray(self.tcp_local_rot, dtype=np.float64)

    def _cache_moved_scene_elements(self):
        """Caches only the RFrames and Joints affected by moving this chain to avoid redundant VTK updates."""
        moved_names = {b.name for b in self.chain_bodies[1:]}
        for branches in self.side_branch_bodies.values():
            for b in branches:
                moved_names.add(b.name)
        if self.co_support_chain is not None:
            for b in self.co_support_chain.chain_bodies[1:-1]:
                moved_names.add(b.name)
            for branches in self.co_support_chain.side_branch_bodies.values():
                for b in branches:
                    moved_names.add(b.name)
        self._moved_body_names = moved_names
        self._moved_rframe_attachments = [
            item for item in self.rframe_body_attachments if item[1].name in moved_names
        ]
        self._moved_cog_rframes = [
            rf for rf in self.rframes_list
            if getattr(rf, 'is_cog', False) and rf.parent_body and rf.parent_body.name in moved_names
        ]
        self._moved_joints = [
            j for j in self.joints_list
            if j.body_i.name in moved_names or j.body_j.name in moved_names
        ]

    # ------------------------------------------------------------------
    # Joint Coordinate & Limit Helpers
    # ------------------------------------------------------------------
    def read_current_q_from_bodies(self) -> np.ndarray:
        """Reads the current intrinsic joint coordinates `q` (in SI: rad or m) from the scene bodies."""
        q = np.zeros(self.num_dof, dtype=float)
        for step in self.active_steps:
            q[step.dof_index] = measure_joint_coordinate_si(step.joint)
        return q

    def get_joint_bounds(self, enforce_limits=True):
        """
        Returns `(q_min, q_max, is_bounded)` arrays of length `num_dof` in SI units.
        """
        q_min = np.full(self.num_dof, -np.inf, dtype=float)
        q_max = np.full(self.num_dof, +np.inf, dtype=float)
        is_bounded = np.zeros(self.num_dof, dtype=bool)

        if not enforce_limits:
            return q_min, q_max, is_bounded

        for idx, joint in enumerate(self.active_joints):
            if getattr(joint, 'limits_enabled', False):
                lo = float(getattr(joint, 'limit_min', -np.pi))
                hi = float(getattr(joint, 'limit_max', +np.pi))
                if lo > hi:
                    lo, hi = hi, lo
                q_min[idx] = lo
                q_max[idx] = hi
                is_bounded[idx] = True
        return q_min, q_max, is_bounded

    def clamp_q(self, q, enforce_limits=True) -> np.ndarray:
        """Clamps joint vector `q` to active joint limits when `enforce_limits` is True."""
        q_arr = np.asarray(q, dtype=float).copy()
        if not enforce_limits:
            return q_arr
        q_min, q_max, is_bounded = self.get_joint_bounds(enforce_limits=True)
        for i in range(self.num_dof):
            if is_bounded[i]:
                q_arr[i] = float(np.clip(q_arr[i], q_min[i], q_max[i]))
        return q_arr

    # ------------------------------------------------------------------
    # Forward Kinematics & Scene Application
    # ------------------------------------------------------------------
    def forward_kinematics(self, q) -> FKState:
        """
        Pure mathematical Forward Kinematics pass for joint vector `q` (SI units: rad / m),
        accelerated via Numba `@njit`. Does NOT mutate scene bodies or VTK actors.
        """
        q_arr = np.ascontiguousarray(q, dtype=np.float64)
        if q_arr.shape != (self.num_dof,):
            raise ValueError(f"Expected q of shape ({self.num_dof},), got {q_arr.shape}.")

        base_pos = np.ascontiguousarray(self.base_body.cog, dtype=np.float64)
        base_rot = np.ascontiguousarray(self.base_body.principal_axes, dtype=np.float64)

        body_pos, body_rot, joint_anchors, joint_axes, tcp_pos, tcp_rot = forward_kinematics_chain_numba(
            q_arr,
            base_pos,
            base_rot,
            self._nb_step_types,
            self._nb_step_signs,
            self._nb_step_dof_idx,
            self._nb_p_parent,
            self._nb_p_child,
            self._nb_F_parent,
            self._nb_F_child_T,
            self._nb_axis_parent,
            self._nb_tcp_local_pos,
            self._nb_tcp_local_rot,
        )

        body_poses = {
            body.name: (body_pos[idx], body_rot[idx])
            for idx, body in enumerate(self.chain_bodies)
        }

        return FKState(
            q=q_arr.copy(),
            body_poses=body_poses,
            tcp_pos=tcp_pos,
            tcp_rot=tcp_rot,
            joint_anchors=joint_anchors,
            joint_axes=joint_axes,
        )

    def apply_fk_to_scene(self, q, app=None, render=True, perf_out=None, co_q=None) -> FKState:
        """
        Evaluates Forward Kinematics at `q` and updates moved chain bodies, side-branch bodies,
        optional `co_support_chain` intermediate bodies (keeping its foot stationary on the ground),
        CoG and attached RFrames, Joints, Forces, Springs, and Bushings in the 3D scene.
        """
        t0 = perf_counter()
        # Rewind any cached simulation playback state FIRST so it does not overwrite our new pose
        if app is not None and hasattr(app, 'invalidate_results'):
            app.invalidate_results()
        t_inv = perf_counter()

        fk = self.forward_kinematics(q)
        self.current_q = fk.q.copy()

        # 0. Optional Pinned Co-Support Chain Closure (e.g. Right Leg tracking Pelvis while Right Foot stays fixed)
        co_fk = None
        if self.co_support_chain is not None and self.co_junction_body is not None:
            junc_pos, junc_rot = fk.body_poses[self.co_junction_body.name]
            if co_q is not None:
                q_co_use = self.co_support_chain.clamp_q(co_q, enforce_limits=self.co_enforce_limits)
            else:
                res_co = self.co_support_chain.solve_ik(
                    target_pos=junc_pos,
                    target_rot=junc_rot,
                    q_init=self.co_support_chain.current_q,
                    mode="6D",
                    enforce_limits=self.co_enforce_limits,
                    pos_tol_mm=0.05,
                    rot_tol_deg=0.05,
                    max_iters=80,
                    damping=0.02,
                    allow_restarts=False,
                )
                if not res_co.success:
                    res_co = self.co_support_chain.solve_ik(
                        target_pos=junc_pos,
                        target_rot=junc_rot,
                        q_init=self.co_support_chain.current_q,
                        mode="6D",
                        enforce_limits=self.co_enforce_limits,
                        pos_tol_mm=0.05,
                        rot_tol_deg=0.05,
                        max_iters=120,
                        damping=0.03,
                        allow_restarts=True,
                    )
                q_co_use = self.co_support_chain._unwrap_joint_step(
                    res_co.q, self.co_support_chain.current_q, enforce_limits=self.co_enforce_limits
                )
            co_fk = self.co_support_chain.forward_kinematics(q_co_use)
            self.co_support_chain.current_q = co_fk.q.copy()

        t_fk = perf_counter()

        # 1. Update chain bodies and propagate rigid deltas to side-branch subtrees
        for chain_body in self.chain_bodies[1:]:
            new_pos, new_rot = fk.body_poses[chain_body.name]
            old_pos, old_rot, _, _ = self.initial_body_states[chain_body.name]

            self._set_body_pose(chain_body, new_pos, new_rot)

            branches = self.side_branch_bodies.get(chain_body.name)
            if branches:
                delta_rot = new_rot @ old_rot.T
                for branch_body in branches:
                    b_init_pos, b_init_rot, _, _ = self.initial_body_states[branch_body.name]
                    b_pos = new_pos + delta_rot @ (b_init_pos - old_pos)
                    b_rot = delta_rot @ b_init_rot
                    self._set_body_pose(branch_body, b_pos, b_rot)

        # 1b. Update intermediate bodies of `co_support_chain` (`[1:-1]`; base stays fixed, junction already set)
        if co_fk is not None and self.co_support_chain is not None:
            for co_body in self.co_support_chain.chain_bodies[1:-1]:
                c_pos, c_rot = co_fk.body_poses[co_body.name]
                old_pos, old_rot, _, _ = self.initial_body_states[co_body.name]
                self._set_body_pose(co_body, c_pos, c_rot)

                co_branches = self.co_support_chain.side_branch_bodies.get(co_body.name)
                if co_branches:
                    delta_rot = c_rot @ old_rot.T
                    for branch_body in co_branches:
                        b_init_pos, b_init_rot, _, _ = self.initial_body_states[branch_body.name]
                        b_pos = c_pos + delta_rot @ (b_init_pos - old_pos)
                        b_rot = delta_rot @ b_init_rot
                        self._set_body_pose(branch_body, b_pos, b_rot)

        # 2. Update non-CoG RFrames attached to moved bodies (including tool0 / joint RFs)
        for rf, parent_body, p_loc, R_loc in self._moved_rframe_attachments:
            rf.position = parent_body.cog + parent_body.principal_axes @ p_loc
            rf.transform_matrix = parent_body.principal_axes @ R_loc
            rf.orientation = matrix_to_pos_angles_deg_numba(rf.transform_matrix)
            rf.update_transform()

        # 3. Refresh moved scene visual actors (CoG RFrames, Joints, Forces, Springs, Bushings)
        t_gl_ms = self._refresh_scene_actors(app=app, render=render, only_moved=True, return_render_ms=True)
        t_end = perf_counter()

        if perf_out is not None:
            perf_out["inv_ms"] = (t_inv - t0) * 1000.0
            perf_out["fk_ms"] = (t_fk - t_inv) * 1000.0
            perf_out["vtk_ms"] = ((t_end - t_fk) * 1000.0) - t_gl_ms
            perf_out["gl_ms"] = t_gl_ms

        return fk

    def restore_initial_pose(self, app=None, render=True):
        """Restores every body and RFrame in the scene back to the snapshot taken at chain init."""
        for name, (cog, rot, pos_angles, i_check) in self.initial_body_states.items():
            body = self.physics_bodies.get(name)
            if body is None or body.is_ground:
                continue
            body.cog = cog.copy()
            body.principal_axes = rot.copy()
            body.pos_angles = pos_angles.copy()
            if i_check is not None:
                body.I_check = i_check.copy()
            body.update_graphics_matrix(body.cog, body.principal_axes)

        for rf in self.rframes_list:
            if rf.name in self.initial_rframe_states:
                pos, ori, mat = self.initial_rframe_states[rf.name]
                rf.position = pos.copy()
                rf.orientation = ori.copy()
                rf.transform_matrix = mat.copy()
                rf.update_transform()

        self.current_q = self.initial_q.copy()
        if self.co_support_chain is not None:
            self.co_support_chain.current_q = self.co_support_chain.initial_q.copy()
        self._refresh_scene_actors(app=app, render=render, only_moved=False)

    @staticmethod
    def _set_body_pose(body, new_pos, new_rot):
        body.cog = new_pos.copy()
        body.principal_axes = new_rot.copy()
        body.pos_angles = matrix_to_pos_angles_deg_numba(body.principal_axes)
        if getattr(body, 'principal_inertia', None) is not None:
            body.I_check = (body.principal_axes * body.principal_inertia) @ body.principal_axes.T
        body.update_graphics_matrix(body.cog, body.principal_axes)

    def _refresh_scene_actors(self, app=None, render=True, only_moved=False, return_render_ms=False):
        current_scale = self.rframes_list[0].base_scale if self.rframes_list else 10.0

        cog_rframes = self._moved_cog_rframes if only_moved else [
            rf for rf in self.rframes_list
            if getattr(rf, 'is_cog', False) and rf.parent_body and not rf.parent_body.is_ground
        ]
        for rf in cog_rframes:
            rf.position = rf.parent_body.cog
            rf.transform_matrix = rf.parent_body.principal_axes
            rf.orientation = rf.parent_body.pos_angles
            rf.update_transform()

        joints_to_update = self._moved_joints if only_moved else self.joints_list
        for joint in joints_to_update:
            joint.update_transform(current_scale)

        render_ms = 0.0
        if app is not None:
            moved_names = self._moved_body_names
            for force in getattr(app, 'forces_list', []):
                if not only_moved or force.parent_body.name in moved_names:
                    force.update_transform(current_scale)
            for spring in getattr(app, 'springs_list', []):
                if not only_moved or spring.body_i.name in moved_names or spring.body_j.name in moved_names:
                    spring.update_transform(current_scale)
            for bushing in getattr(app, 'bushings_list', []):
                if not only_moved or bushing.body_i.name in moved_names or bushing.body_j.name in moved_names:
                    bushing.update_transform(current_scale)
            if getattr(app, 'selected_body', None) and app.selected_body in self.physics_bodies:
                if not only_moved or app.selected_body in moved_names:
                    app.display_body_properties(self.physics_bodies[app.selected_body])
            if render and getattr(app, 'plotter', None) is not None:
                t_r0 = perf_counter()
                app.plotter.render()
                render_ms = (perf_counter() - t_r0) * 1000.0
        if return_render_ms:
            return render_ms

    # ------------------------------------------------------------------
    # Analytical Geometric Jacobian & Damped Least-Squares IK Solver
    # ------------------------------------------------------------------
    def compute_jacobian(self, q, fk_state: FKState | None = None) -> np.ndarray:
        """
        Computes the exact 6 x N_dof geometric Jacobian J(q) in global coordinates via Numba `@njit`.
        """
        fk = fk_state if fk_state is not None else self.forward_kinematics(q)
        anchors = np.ascontiguousarray(fk.joint_anchors, dtype=np.float64)
        axes = np.ascontiguousarray(fk.joint_axes, dtype=np.float64)
        p_tcp = np.ascontiguousarray(fk.tcp_pos, dtype=np.float64)
        return compute_geometric_jacobian_numba(self._nb_dof_types, anchors, axes, p_tcp)

    @staticmethod
    def compute_pose_error(tcp_pos, tcp_rot, target_pos, target_rot=None, mode="6D"):
        """
        Computes the 6D task-space error vector `e = [e_pos; e_rot]` in global coordinates,
        plus scalar `(pos_err_m, rot_err_rad)` via Numba `@njit`.
        """
        if mode == "PositionOnly" or target_rot is None:
            mode_code = 1
            t_rot = np.eye(3, dtype=np.float64)
        elif mode == "PositionPlusAxis":
            mode_code = 2
            t_rot = np.ascontiguousarray(target_rot, dtype=np.float64)
        else:
            mode_code = 0
            t_rot = np.ascontiguousarray(target_rot, dtype=np.float64)

        return compute_pose_error_numba(
            np.ascontiguousarray(tcp_pos, dtype=np.float64),
            np.ascontiguousarray(tcp_rot, dtype=np.float64),
            np.ascontiguousarray(target_pos, dtype=np.float64),
            t_rot,
            mode_code,
        )

    def solve_ik(
        self,
        target_pos,
        target_rot=None,
        q_init=None,
        mode="6D",
        enforce_limits=True,
        pos_tol_mm=0.1,
        rot_tol_deg=0.1,
        max_iters=150,
        damping=0.05,
        max_step_rad=0.35,
        allow_restarts=True,
    ) -> IKResult:
        """
        Solves Inverse Kinematics for `(target_pos, target_rot)` using Damped Least-Squares
        (Levenberg-Marquardt) with active-set box-constraint projection and optional multi-start fallback.
        """
        q_start = self.current_q.copy() if q_init is None else np.asarray(q_init, dtype=float).copy()
        q_min, q_max, is_bounded = self.get_joint_bounds(enforce_limits=enforce_limits)

        # Build candidate starting configurations (primary q_start + mid-range / random fallbacks if allowed)
        q_mid = np.zeros(self.num_dof, dtype=float)
        for i in range(self.num_dof):
            if is_bounded[i]:
                q_mid[i] = 0.5 * (q_min[i] + q_max[i])

        q_clamped = self.clamp_q(q_start, enforce_limits=enforce_limits)
        # If q_clamped does not already satisfy the target and sits at a 0-angle toggle singularity on
        # asymmetrically bounded joints (e.g. knee [-5°, +165°] with q_mid = +80°), nudge slightly toward q_mid
        # so first-order Jacobian steps enter the physical flexion branch rather than hyperextending!
        fk_init = self.forward_kinematics(q_clamped)
        _, p_e_init, r_e_init = self.compute_pose_error(
            fk_init.tcp_pos, fk_init.tcp_rot, target_pos, target_rot, mode=mode
        )
        check_r = (mode != "PositionOnly" and target_rot is not None)
        already_at_target = (p_e_init * 1000.0 <= pos_tol_mm) and (
            not check_r or np.rad2deg(r_e_init) <= rot_tol_deg
        )
        if not already_at_target and enforce_limits:
            q_nudged = q_clamped.copy()
            nudged_any = False
            for i in range(self.num_dof):
                if is_bounded[i] and abs(q_nudged[i]) < 1e-12 and abs(q_mid[i]) > 0.05:
                    q_nudged[i] = np.clip(1e-4 * np.sign(q_mid[i]), q_min[i], q_max[i])
                    nudged_any = True
            candidates = [q_nudged, q_clamped] if nudged_any else [q_clamped]
        else:
            candidates = [q_clamped]

        if allow_restarts:
            if not np.allclose(candidates[0], q_mid, atol=1e-3):
                candidates.append(self.clamp_q(q_mid, enforce_limits=enforce_limits))
            rng = np.random.default_rng(42)
            for _ in range(2):
                span = np.where(is_bounded, 0.35 * (q_max - q_min), 0.8)
                q_rand = q_mid + rng.uniform(-1.0, 1.0, size=self.num_dof) * span
                candidates.append(self.clamp_q(q_rand, enforce_limits=enforce_limits))

        best_result = None
        for attempt_idx, q_seed in enumerate(candidates):
            res = self._solve_ik_single(
                target_pos=target_pos,
                target_rot=target_rot,
                q_seed=q_seed,
                mode=mode,
                enforce_limits=enforce_limits,
                q_min=q_min,
                q_max=q_max,
                is_bounded=is_bounded,
                q_mid=q_mid,
                pos_tol_mm=pos_tol_mm,
                rot_tol_deg=rot_tol_deg,
                max_iters=max_iters if attempt_idx == 0 else max(80, max_iters // 2),
                damping=damping,
                max_step_rad=max_step_rad,
            )
            if res.success:
                return res
            if best_result is None or (
                res.pos_error_mm + 2.0 * res.rot_error_deg
                < best_result.pos_error_mm + 2.0 * best_result.rot_error_deg
            ):
                best_result = res

        return best_result

    def _solve_ik_single(
        self,
        target_pos,
        target_rot,
        q_seed,
        mode,
        enforce_limits,
        q_min,
        q_max,
        is_bounded,
        q_mid,
        pos_tol_mm,
        rot_tol_deg,
        max_iters,
        damping,
        max_step_rad,
    ) -> IKResult:
        pos_tol_m = max(float(pos_tol_mm) * 1e-3, 1e-7)
        rot_tol_rad = max(float(np.deg2rad(rot_tol_deg)), 1e-6)
        check_rot = (mode != "PositionOnly") and (target_rot is not None)

        if mode == "PositionOnly" or not check_rot:
            mode_code = 1
            t_rot = np.eye(3, dtype=np.float64)
        elif mode == "PositionPlusAxis":
            mode_code = 2
            t_rot = np.ascontiguousarray(target_rot, dtype=np.float64)
        else:
            mode_code = 0
            t_rot = np.ascontiguousarray(target_rot, dtype=np.float64)

        q, iters_used, pos_err_m, rot_err_rad, tcp_pos, tcp_rot = solve_ik_dls_numba(
            np.ascontiguousarray(q_seed, dtype=np.float64),
            np.ascontiguousarray(self.base_body.cog, dtype=np.float64),
            np.ascontiguousarray(self.base_body.principal_axes, dtype=np.float64),
            self._nb_step_types,
            self._nb_step_signs,
            self._nb_step_dof_idx,
            self._nb_p_parent,
            self._nb_p_child,
            self._nb_F_parent,
            self._nb_F_child_T,
            self._nb_axis_parent,
            self._nb_dof_types,
            self._nb_tcp_local_pos,
            self._nb_tcp_local_rot,
            np.ascontiguousarray(target_pos, dtype=np.float64),
            t_rot,
            mode_code,
            bool(enforce_limits),
            np.ascontiguousarray(q_min, dtype=np.float64),
            np.ascontiguousarray(q_max, dtype=np.float64),
            np.ascontiguousarray(is_bounded, dtype=np.bool_),
            np.ascontiguousarray(q_mid, dtype=np.float64),
            pos_tol_m,
            rot_tol_rad,
            int(max_iters),
            float(damping),
            float(max_step_rad),
        )

        pos_err_mm = float(pos_err_m) * 1000.0
        rot_err_deg = float(np.rad2deg(rot_err_rad))
        converged = (pos_err_m <= pos_tol_m) and (not check_rot or rot_err_rad <= rot_tol_rad)

        saturated = []
        if enforce_limits:
            for idx, joint in enumerate(self.active_joints):
                if is_bounded[idx]:
                    if abs(q[idx] - q_min[idx]) < 1e-4 or abs(q[idx] - q_max[idx]) < 1e-4:
                        saturated.append(joint.name)

        if converged:
            msg = (
                f"[OK] IK Converged in {iters_used} iterations | "
                f"Pos err: {pos_err_mm:.3f} mm"
                + (f" | Rot err: {rot_err_deg:.3f} deg" if check_rot else "")
            )
        else:
            sat_info = f" | Limit reached: {', '.join(saturated)}" if saturated else ""
            msg = (
                f"[WARN] Target not fully reached ({iters_used} iters) | "
                f"Best Pos err: {pos_err_mm:.2f} mm"
                + (f" | Rot err: {rot_err_deg:.2f} deg" if check_rot else "")
                + sat_info
            )

        return IKResult(
            success=converged,
            q=q,
            iterations=int(iters_used),
            pos_error_mm=pos_err_mm,
            rot_error_deg=rot_err_deg,
            tcp_pos=tcp_pos,
            tcp_rot=tcp_rot,
            saturated_joints=saturated,
            message=msg,
        )

    # ------------------------------------------------------------------
    # Step 3: Cartesian / Joint-Space Trajectory Planner & Motion Export
    # ------------------------------------------------------------------
    def _unwrap_joint_step(self, q_new: np.ndarray, q_prev: np.ndarray, enforce_limits: bool) -> np.ndarray:
        """
        Keeps Revolute joint coordinates continuous relative to `q_prev` (avoiding +/- 2*pi jumps)
        while respecting active `[q_min, q_max]` stroke bounds.
        """
        q_out = np.asarray(q_new, dtype=float).copy()
        q_min, q_max, is_bounded = self.get_joint_bounds(enforce_limits=enforce_limits)
        for k, joint in enumerate(self.active_joints):
            if joint.joint_type != JointType.REVOLUTE:
                continue
            diff = (q_out[k] - q_prev[k] + np.pi) % (2.0 * np.pi) - np.pi
            cand = q_prev[k] + diff
            if enforce_limits and is_bounded[k]:
                if q_min[k] - 1e-6 <= cand <= q_max[k] + 1e-6:
                    q_out[k] = float(np.clip(cand, q_min[k], q_max[k]))
                else:
                    q_out[k] = float(np.clip(q_out[k], q_min[k], q_max[k]))
            else:
                q_out[k] = cand
        return q_out

    def plan_trajectory(
        self,
        waypoints: list[TrajectoryWaypoint],
        sample_rate_hz: float = 100.0,
        timing_mode: str = "quintic_stop",
        ik_mode: str = "6D",
        enforce_limits: bool = True,
        pos_tol_mm: float = 0.2,
        rot_tol_deg: float = 0.2,
        max_iters: int = 150,
        damping: float = 0.05,
        q_seed: np.ndarray | None = None,
    ) -> TrajectoryResult:
        """
        Plans a smooth, C2-continuous time-parameterized trajectory across 2 or more waypoints.
        Supports:
          - `timing_mode == "quintic_stop"`: Minimum-jerk quintic rest-to-rest on each segment,
            allowing per-segment mixing of `"MOVEL"` (Cartesian Linear + SLERP) and `"MOVEJ"` (Joint-Space).
          - `timing_mode == "smooth_spline"`: Global C2 pass-through spline across all waypoints
            with exact zero velocity & zero acceleration at start and end.
        """
        if len(waypoints) < 2:
            raise ValueError("At least 2 waypoints are required to generate a trajectory.")

        wp_times = np.array([float(wp.time_s) for wp in waypoints], dtype=float)
        if wp_times[0] < 0.0:
            raise ValueError("First waypoint time must be >= 0.0 s.")
        if np.any(np.diff(wp_times) <= 1e-6):
            raise ValueError("Waypoint times must be strictly increasing (t_0 < t_1 < ... < t_N).")

        rate = max(float(sample_rate_hz), 10.0)
        q_initial_seed = self.clamp_q(
            self.current_q.copy() if q_seed is None else np.asarray(q_seed, dtype=float).copy(),
            enforce_limits=enforce_limits,
        )
        check_rot = (ik_mode != "PositionOnly")

        # 1. Build exact sample timeline hitting every user waypoint timestamp.
        #    Also, if Waypoint 0 is at t_0 > 0 and is NOT already at Home (q = 0), prepend Home (q = 0)
        #    at t = 0.0 so the robot ramps smoothly from Zero All (q = 0) -> Waypoint 0 without teleporting!
        q_zero_start = self.clamp_q(np.zeros(self.num_dof, dtype=float), enforce_limits=enforce_limits)
        fk_zero_start = self.forward_kinematics(q_zero_start)
        _, p_err_z0, r_err_z0 = self.compute_pose_error(
            fk_zero_start.tcp_pos, fk_zero_start.tcp_rot, waypoints[0].pos_m, waypoints[0].rot_mat, mode=ik_mode
        )
        wp0_is_zero = (p_err_z0 * 1000.0 <= pos_tol_mm) and (
            not check_rot or np.rad2deg(r_err_z0) <= rot_tol_deg
        )

        prepended_home = (wp_times[0] > 1e-6) and (not wp0_is_zero)
        if prepended_home:
            eff_waypoints = [
                TrajectoryWaypoint(
                    time_s=0.0,
                    pos_m=fk_zero_start.tcp_pos.copy(),
                    rot_mat=fk_zero_start.tcp_rot.copy(),
                    segment_type="START",
                    label="Home_q0",
                )
            ] + list(waypoints)
        else:
            eff_waypoints = list(waypoints)

        eff_wp_times = np.array([float(wp.time_s) for wp in eff_waypoints], dtype=float)
        time_segments = []
        if eff_wp_times[0] > 1e-9:
            n_pre = max(2, int(np.ceil(eff_wp_times[0] * rate)) + 1)
            time_segments.append(np.linspace(0.0, eff_wp_times[0], n_pre, endpoint=False))

        eff_sample_indices = []
        running_count = sum(len(seg) for seg in time_segments)
        for m in range(len(eff_waypoints) - 1):
            eff_sample_indices.append(running_count)
            seg_dur = eff_wp_times[m + 1] - eff_wp_times[m]
            n_seg = max(2, int(np.ceil(seg_dur * rate)) + 1)
            seg_t = np.linspace(eff_wp_times[m], eff_wp_times[m + 1], n_seg, endpoint=(m == len(eff_waypoints) - 2))
            time_segments.append(seg_t)
            running_count += len(seg_t)
        eff_sample_indices.append(running_count - 1)

        times = np.concatenate(time_segments)
        n_samples = len(times)

        q_traj = np.zeros((n_samples, self.num_dof), dtype=float)
        tcp_pos_traj = np.zeros((n_samples, 3), dtype=float)
        target_pos_traj = np.zeros((n_samples, 3), dtype=float)
        pos_err_mm_traj = np.zeros(n_samples, dtype=float)
        rot_err_deg_traj = np.zeros(n_samples, dtype=float)

        saturated_set = set()
        failed_samples = 0

        # Solve effective Waypoint 0 (if prepended_home or wp0_is_zero, start cleanly from q_zero_start!)
        if prepended_home or wp0_is_zero:
            q_wp0 = q_zero_start.copy()
            wp0_ok = True
            wp0_perr_mm = 0.0 if prepended_home else p_err_z0 * 1000.0
            wp0_rerr_deg = 0.0 if prepended_home else float(np.rad2deg(r_err_z0))
        else:
            fk_seed = self.forward_kinematics(q_initial_seed)
            _, p_err0, r_err0 = self.compute_pose_error(
                fk_seed.tcp_pos, fk_seed.tcp_rot, eff_waypoints[0].pos_m, eff_waypoints[0].rot_mat, mode=ik_mode
            )
            if p_err0 * 1000.0 <= pos_tol_mm and (not check_rot or np.rad2deg(r_err0) <= rot_tol_deg):
                q_wp0 = q_initial_seed.copy()
                wp0_ok = True
                wp0_perr_mm = p_err0 * 1000.0
                wp0_rerr_deg = float(np.rad2deg(r_err0))
            else:
                res0 = self.solve_ik(
                    target_pos=eff_waypoints[0].pos_m,
                    target_rot=eff_waypoints[0].rot_mat,
                    q_init=q_initial_seed,
                    mode=ik_mode,
                    enforce_limits=enforce_limits,
                    pos_tol_mm=pos_tol_mm,
                    rot_tol_deg=rot_tol_deg,
                    max_iters=max_iters,
                    damping=damping,
                    allow_restarts=True,
                )
                q_wp0 = self._unwrap_joint_step(res0.q, q_initial_seed, enforce_limits=enforce_limits)
                wp0_ok = res0.success
                wp0_perr_mm = res0.pos_error_mm
                wp0_rerr_deg = res0.rot_error_deg
                saturated_set.update(res0.saturated_joints)

        fk_wp0 = self.forward_kinematics(q_wp0)

        # Fill optional initial hold [0, eff_wp_times[0]]
        first_wp_idx = eff_sample_indices[0]
        for idx in range(first_wp_idx + 1):
            q_traj[idx] = q_wp0
            tcp_pos_traj[idx] = fk_wp0.tcp_pos
            target_pos_traj[idx] = eff_waypoints[0].pos_m
            pos_err_mm_traj[idx] = wp0_perr_mm
            rot_err_deg_traj[idx] = wp0_rerr_deg
            if not wp0_ok and idx == first_wp_idx:
                failed_samples += 1

        eff_wp_converged = [bool(wp0_ok)]
        eff_wp_errors_mm = [float(wp0_perr_mm)]
        eff_wp_rot_errors_deg = [float(wp0_rerr_deg)]

        track_pos_tol_mm = min(float(pos_tol_mm) * 0.01, 1e-4)
        track_rot_tol_deg = min(float(rot_tol_deg) * 0.01, 1e-4)
        all_movej = all(str(wp.segment_type).upper() == "MOVEJ" for wp in eff_waypoints[1:])

        if timing_mode == "smooth_spline" and len(eff_waypoints) > 2:
            if all_movej:
                # Solve IK sequentially at waypoints, then C2 BPoly in joint space
                wp_qs = [q_wp0]
                q_prev = q_wp0.copy()
                for m in range(1, len(eff_waypoints)):
                    res_m = self.solve_ik(
                        target_pos=eff_waypoints[m].pos_m,
                        target_rot=eff_waypoints[m].rot_mat,
                        q_init=q_prev,
                        mode=ik_mode,
                        enforce_limits=enforce_limits,
                        pos_tol_mm=pos_tol_mm,
                        rot_tol_deg=rot_tol_deg,
                        max_iters=max_iters,
                        damping=damping,
                        allow_restarts=True,
                    )
                    q_m = self._unwrap_joint_step(res_m.q, q_prev, enforce_limits=enforce_limits)
                    wp_qs.append(q_m)
                    q_prev = q_m
                    saturated_set.update(res_m.saturated_joints)
                    eff_wp_converged.append(bool(res_m.success))
                    eff_wp_errors_mm.append(float(res_m.pos_error_mm))
                    eff_wp_rot_errors_deg.append(float(res_m.rot_error_deg))
                    if not res_m.success:
                        failed_samples += 1

                q_bpoly = _build_c2_clamped_bpoly(eff_wp_times, np.vstack(wp_qs))
                for idx in range(first_wp_idx + 1, n_samples):
                    q_s = self.clamp_q(q_bpoly(times[idx]), enforce_limits=enforce_limits)
                    fk_s = self.forward_kinematics(q_s)
                    q_traj[idx] = q_s
                    tcp_pos_traj[idx] = fk_s.tcp_pos
                    target_pos_traj[idx] = fk_s.tcp_pos
            else:
                # Continuous C2 Cartesian spline across all waypoints + warm-started IK
                pos_knots = np.array([wp.pos_m for wp in eff_waypoints], dtype=float)
                rot_knots = [wp.rot_mat for wp in eff_waypoints]
                if wp0_ok:
                    pos_knots[0] = fk_wp0.tcp_pos
                    if check_rot:
                        rot_knots[0] = fk_wp0.tcp_rot
                quats = Rotation.from_matrix(np.array(rot_knots)).as_quat()
                for m in range(1, len(quats)):
                    if np.dot(quats[m], quats[m - 1]) < 0.0:
                        quats[m] = -quats[m]

                pos_bpoly = _build_c2_clamped_bpoly(eff_wp_times, pos_knots)
                quat_bpoly = _build_c2_clamped_bpoly(eff_wp_times, quats)

                q_prev = q_wp0.copy()
                wp_idx_set = {eff_sample_indices[m]: m for m in range(1, len(eff_waypoints))}

                for idx in range(first_wp_idx + 1, n_samples):
                    t_curr = times[idx]
                    p_des = pos_bpoly(t_curr)
                    q_raw = quat_bpoly(t_curr)
                    q_nrm = np.linalg.norm(q_raw)
                    r_des = Rotation.from_quat(q_raw / q_nrm).as_matrix() if q_nrm > 1e-12 else eff_waypoints[-1].rot_mat

                    res_s = self.solve_ik(
                        target_pos=p_des,
                        target_rot=r_des,
                        q_init=q_prev,
                        mode=ik_mode,
                        enforce_limits=enforce_limits,
                        pos_tol_mm=track_pos_tol_mm,
                        rot_tol_deg=track_rot_tol_deg,
                        max_iters=max(60, max_iters // 2),
                        damping=damping,
                        max_step_rad=0.20,
                        allow_restarts=False,
                    )
                    q_curr = self._unwrap_joint_step(res_s.q, q_prev, enforce_limits=enforce_limits)
                    fk_curr = self.forward_kinematics(q_curr)
                    _, p_err, r_err = self.compute_pose_error(
                        fk_curr.tcp_pos, fk_curr.tcp_rot, p_des, r_des, mode=ik_mode
                    )
                    p_err_mm = p_err * 1000.0
                    r_err_deg = float(np.rad2deg(r_err))
                    ok_s = (p_err_mm <= pos_tol_mm) and (not check_rot or r_err_deg <= rot_tol_deg)

                    q_traj[idx] = q_curr
                    tcp_pos_traj[idx] = fk_curr.tcp_pos
                    target_pos_traj[idx] = p_des
                    pos_err_mm_traj[idx] = p_err_mm
                    rot_err_deg_traj[idx] = r_err_deg
                    saturated_set.update(res_s.saturated_joints)
                    if not ok_s:
                        failed_samples += 1
                    q_prev = q_curr

                    if idx in wp_idx_set:
                        eff_wp_converged.append(bool(ok_s))
                        eff_wp_errors_mm.append(float(p_err_mm))
                        eff_wp_rot_errors_deg.append(float(r_err_deg))
        else:
            # Segment-by-segment Quintic Minimum-Jerk (Rest-to-Rest at each waypoint, mixed MOVEL / MOVEJ)
            q_seg_start = q_wp0.copy()
            for m in range(len(eff_waypoints) - 1):
                i_start = eff_sample_indices[m]
                i_end = eff_sample_indices[m + 1]
                t_a = eff_wp_times[m]
                t_b = eff_wp_times[m + 1]
                seg_dur = t_b - t_a
                wp_a = eff_waypoints[m]
                wp_b = eff_waypoints[m + 1]
                seg_type = str(wp_b.segment_type).upper()
                if prepended_home and m == 0 and seg_type == "START":
                    seg_type = "MOVEJ"

                if seg_type == "MOVEJ":
                    res_b = self.solve_ik(
                        target_pos=wp_b.pos_m,
                        target_rot=wp_b.rot_mat,
                        q_init=q_seg_start,
                        mode=ik_mode,
                        enforce_limits=enforce_limits,
                        pos_tol_mm=pos_tol_mm,
                        rot_tol_deg=rot_tol_deg,
                        max_iters=max_iters,
                        damping=damping,
                        allow_restarts=True,
                    )
                    q_seg_end = self._unwrap_joint_step(res_b.q, q_seg_start, enforce_limits=enforce_limits)
                    saturated_set.update(res_b.saturated_joints)
                    if not res_b.success:
                        failed_samples += 1

                    for idx in range(i_start + 1, i_end + 1):
                        s = _quintic_step((times[idx] - t_a) / seg_dur)
                        q_s = (1.0 - s) * q_seg_start + s * q_seg_end
                        fk_s = self.forward_kinematics(q_s)
                        q_traj[idx] = q_s
                        tcp_pos_traj[idx] = fk_s.tcp_pos
                        target_pos_traj[idx] = fk_s.tcp_pos
                        if idx == i_end:
                            pos_err_mm_traj[idx] = res_b.pos_error_mm
                            rot_err_deg_traj[idx] = res_b.rot_error_deg

                    eff_wp_converged.append(bool(res_b.success))
                    eff_wp_errors_mm.append(float(res_b.pos_error_mm))
                    eff_wp_rot_errors_deg.append(float(res_b.rot_error_deg))
                    q_seg_start = q_seg_end.copy()
                else:
                    # MOVEL: Cartesian straight line + SLERP orientation with warm-started IK
                    fk_seg_start = self.forward_kinematics(q_seg_start)
                    p_seg_a = fk_seg_start.tcp_pos if (m == 0 and wp0_ok) else wp_a.pos_m
                    r_seg_a = fk_seg_start.tcp_rot if (m == 0 and wp0_ok and check_rot) else wp_a.rot_mat
                    slerp = Slerp([0.0, 1.0], Rotation.from_matrix([r_seg_a, wp_b.rot_mat]))
                    q_prev = q_seg_start.copy()
                    end_ok = True
                    end_perr_mm = 0.0
                    end_rerr_deg = 0.0

                    for idx in range(i_start + 1, i_end + 1):
                        s = _quintic_step((times[idx] - t_a) / seg_dur)
                        p_des = (1.0 - s) * p_seg_a + s * wp_b.pos_m
                        r_des = slerp(s).as_matrix()

                        res_s = self.solve_ik(
                            target_pos=p_des,
                            target_rot=r_des,
                            q_init=q_prev,
                            mode=ik_mode,
                            enforce_limits=enforce_limits,
                            pos_tol_mm=track_pos_tol_mm,
                            rot_tol_deg=track_rot_tol_deg,
                            max_iters=max(60, max_iters // 2),
                            damping=damping,
                            max_step_rad=0.20,
                            allow_restarts=False,
                        )
                        q_curr = self._unwrap_joint_step(res_s.q, q_prev, enforce_limits=enforce_limits)
                        fk_curr = self.forward_kinematics(q_curr)
                        _, p_err, r_err = self.compute_pose_error(
                            fk_curr.tcp_pos, fk_curr.tcp_rot, p_des, r_des, mode=ik_mode
                        )
                        p_err_mm = p_err * 1000.0
                        r_err_deg = float(np.rad2deg(r_err))
                        ok_s = (p_err_mm <= pos_tol_mm) and (not check_rot or r_err_deg <= rot_tol_deg)

                        q_traj[idx] = q_curr
                        tcp_pos_traj[idx] = fk_curr.tcp_pos
                        target_pos_traj[idx] = p_des
                        pos_err_mm_traj[idx] = p_err_mm
                        rot_err_deg_traj[idx] = r_err_deg
                        saturated_set.update(res_s.saturated_joints)
                        if not ok_s:
                            failed_samples += 1

                        if idx == i_end:
                            end_ok = ok_s
                            end_perr_mm = p_err_mm
                            end_rerr_deg = r_err_deg
                        q_prev = q_curr

                    eff_wp_converged.append(bool(end_ok))
                    eff_wp_errors_mm.append(float(end_perr_mm))
                    eff_wp_rot_errors_deg.append(float(end_rerr_deg))
                    q_seg_start = q_prev.copy()

        if prepended_home:
            wp_sample_indices = eff_sample_indices[1:]
            waypoint_converged = eff_wp_converged[1:]
            waypoint_errors_mm = eff_wp_errors_mm[1:]
            waypoint_rot_errors_deg = eff_wp_rot_errors_deg[1:]
        else:
            wp_sample_indices = eff_sample_indices
            waypoint_converged = eff_wp_converged
            waypoint_errors_mm = eff_wp_errors_mm
            waypoint_rot_errors_deg = eff_wp_rot_errors_deg

        # Compute smooth numerical velocity & acceleration histories (forcing exact 0 at endpoints)
        qd_traj = np.gradient(q_traj, times, axis=0)
        qd_traj[0] = 0.0
        qd_traj[-1] = 0.0
        qdd_traj = np.gradient(qd_traj, times, axis=0)
        qdd_traj[0] = 0.0
        qdd_traj[-1] = 0.0

        max_pos_err = float(np.max(pos_err_mm_traj)) if n_samples > 0 else 0.0
        max_rot_err = float(np.max(rot_err_deg_traj)) if n_samples > 0 else 0.0
        all_ok = (failed_samples == 0) and all(waypoint_converged)

        # Optional Pinned Co-Support Chain Trajectory Closure (e.g. Right Leg tracking Pelvis 6D pose)
        co_q_traj = None
        co_qd_traj = None
        co_qdd_traj = None
        co_pos_err_mm_traj = None
        co_max_pos_err = 0.0
        co_failed = 0
        co_note = ""

        if self.co_support_chain is not None and self.co_junction_body is not None:
            co_chain = self.co_support_chain
            n_co = co_chain.num_dof
            co_q_traj = np.zeros((n_samples, n_co), dtype=float)
            co_pos_err_mm_traj = np.zeros(n_samples, dtype=float)

            co_zero = co_chain.clamp_q(np.zeros(n_co, dtype=float), enforce_limits=enforce_limits)
            co_track_tol_mm = min(float(pos_tol_mm) * 0.01, 1e-5)
            co_track_rot_deg = min(float(rot_tol_deg) * 0.01, 1e-5)

            j_poses = [
                self.forward_kinematics(q_traj[idx]).body_poses[self.co_junction_body.name]
                for idx in range(n_samples)
            ]

            def _solve_co_at(sample_idx: int, q_seed_vec: np.ndarray, restarts: bool):
                jp, jr = j_poses[sample_idx]
                res_c = co_chain.solve_ik(
                    target_pos=jp,
                    target_rot=jr,
                    q_init=q_seed_vec,
                    mode="6D",
                    enforce_limits=enforce_limits,
                    pos_tol_mm=co_track_tol_mm,
                    rot_tol_deg=co_track_rot_deg,
                    max_iters=max(140, max_iters),
                    damping=min(float(damping), 0.01),
                    max_step_rad=0.25,
                    allow_restarts=restarts,
                )
                q_c = co_chain._unwrap_joint_step(res_c.q, q_seed_vec, enforce_limits=enforce_limits)
                fk_c = co_chain.forward_kinematics(q_c)
                _, pe_c, re_c = co_chain.compute_pose_error(fk_c.tcp_pos, fk_c.tcp_rot, jp, jr, mode="6D")
                pe_mm = pe_c * 1000.0
                re_deg = float(np.rad2deg(re_c))
                if not restarts and (pe_mm > max(co_track_tol_mm * 10.0, 1e-3) or re_deg > max(co_track_rot_deg * 10.0, 1e-3)):
                    res_r = co_chain.solve_ik(
                        target_pos=jp,
                        target_rot=jr,
                        q_init=q_seed_vec,
                        mode="6D",
                        enforce_limits=enforce_limits,
                        pos_tol_mm=co_track_tol_mm,
                        rot_tol_deg=co_track_rot_deg,
                        max_iters=max(180, max_iters),
                        damping=min(float(damping), 0.02),
                        max_step_rad=0.30,
                        allow_restarts=True,
                    )
                    q_r = co_chain._unwrap_joint_step(res_r.q, q_seed_vec, enforce_limits=enforce_limits)
                    fk_r = co_chain.forward_kinematics(q_r)
                    _, pe_r, re_r = co_chain.compute_pose_error(fk_r.tcp_pos, fk_r.tcp_rot, jp, jr, mode="6D")
                    if pe_r < pe_c:
                        res_c, q_c, pe_mm, re_deg = res_r, q_r, pe_r * 1000.0, float(np.rad2deg(re_r))
                ok_c = (pe_mm <= pos_tol_mm) and (re_deg <= rot_tol_deg)
                return q_c, pe_mm, ok_c, res_c.saturated_joints

            # 1. Solve peak excursion sample once to determine exact physical posture branch (q_pk)
            i_peak = int(np.argmax(np.linalg.norm(q_traj - q_traj[0], axis=1)))
            q_pk, pe_pk, ok_pk, sat_pk = _solve_co_at(i_peak, co_zero, restarts=True)
            pk_span = float(np.linalg.norm(q_traj[i_peak] - q_traj[0]))

            # 2. Anchor idx = 0 cleanly (keep exact co_zero if already at target)
            jp0, jr0 = j_poses[0]
            fk_c0 = co_chain.forward_kinematics(co_zero)
            _, p_e0, r_e0 = co_chain.compute_pose_error(fk_c0.tcp_pos, fk_c0.tcp_rot, jp0, jr0, mode="6D")
            if p_e0 * 1000.0 <= pos_tol_mm and np.rad2deg(r_e0) <= rot_tol_deg:
                co_q_traj[0] = co_zero.copy()
                co_pos_err_mm_traj[0] = p_e0 * 1000.0
            else:
                q_c0, pe_0, ok_0, sat_0 = _solve_co_at(0, co_zero, restarts=True)
                co_q_traj[0] = q_c0
                co_pos_err_mm_traj[0] = pe_0
                saturated_set.update(sat_0)
                if not ok_0:
                    co_failed += 1

            branch_vec = q_pk - co_q_traj[0]
            q_prev_co = co_q_traj[0].copy()

            # 3. Sweep forward 1 -> n_samples - 1 with proportional branch-guided predictor
            #    (eliminates both hyperextension branch flips and straight-limb nullspace swivel!)
            for idx in range(1, n_samples):
                if pk_span > 1e-6 and idx <= i_peak:
                    dq_prim = float(np.linalg.norm(q_traj[idx] - q_traj[idx - 1]))
                    alpha_step = min(0.25, dq_prim / pk_span)
                    q_pred = co_chain.clamp_q(q_prev_co + alpha_step * branch_vec, enforce_limits=enforce_limits)
                else:
                    q_pred = q_prev_co
                q_c, pe_mm, ok_c, sat_c = _solve_co_at(idx, q_pred, restarts=False)
                co_q_traj[idx] = q_c
                co_pos_err_mm_traj[idx] = pe_mm
                saturated_set.update(sat_c)
                if not ok_c:
                    co_failed += 1
                q_prev_co = q_c

            co_qd_traj = np.gradient(co_q_traj, times, axis=0)
            co_qd_traj[0] = 0.0
            co_qd_traj[-1] = 0.0
            co_qdd_traj = np.gradient(co_qd_traj, times, axis=0)
            co_qdd_traj[0] = 0.0
            co_qdd_traj[-1] = 0.0
            co_max_pos_err = float(np.max(co_pos_err_mm_traj)) if n_samples > 0 else 0.0
            if co_failed > 0:
                all_ok = False
            co_note = f" | Co-Support '{co_chain.base_body.name}' err: {co_max_pos_err:.3f} mm"

        all_joints = list(self.active_joints) + (
            list(self.co_support_chain.active_joints) if self.co_support_chain is not None else []
        )
        saturated_list = [j.name for j in all_joints if j.name in saturated_set]

        singularity_note = ""
        rev_indices = [k for k, j in enumerate(self.active_joints) if j.joint_type == JointType.REVOLUTE]
        if rev_indices and n_samples > 1:
            peak_deg_s = float(np.rad2deg(np.max(np.abs(qd_traj[:, rev_indices]))))
            if peak_deg_s > 400.0:
                fast_k = rev_indices[int(np.argmax(np.max(np.abs(qd_traj[:, rev_indices]), axis=0)))]
                singularity_note = (
                    f" | Note: High joint speed ({self.active_joints[fast_k].name}: {peak_deg_s:.0f} deg/s) "
                    f"near wrist/arm singularity -- consider MOVEJ or non-zero wrist angle"
                )

        if all_ok:
            msg = (
                f"[OK] Trajectory solved ({n_samples} samples, T = {times[-1]:.2f} s) | "
                f"Max TCP err: {max_pos_err:.3f} mm"
                + (f", {max_rot_err:.3f} deg" if check_rot else "")
                + co_note
                + singularity_note
            )
        else:
            sat_txt = f" | Limits hit: {', '.join(saturated_list)}" if saturated_list else ""
            total_fail = failed_samples + co_failed
            msg = (
                f"[WARN] Trajectory has {total_fail}/{n_samples} unconverged samples | "
                f"Max TCP err: {max_pos_err:.2f} mm{co_note}{sat_txt}{singularity_note}"
            )

        return TrajectoryResult(
            success=all_ok,
            times=times,
            q_traj=q_traj,
            qd_traj=qd_traj,
            qdd_traj=qdd_traj,
            tcp_pos_traj=tcp_pos_traj,
            target_pos_traj=target_pos_traj,
            pos_err_mm_traj=pos_err_mm_traj,
            waypoint_indices=wp_sample_indices,
            waypoint_converged=waypoint_converged,
            waypoint_errors_mm=waypoint_errors_mm,
            waypoint_rot_errors_deg=waypoint_rot_errors_deg,
            failed_samples=failed_samples,
            max_pos_error_mm=max_pos_err,
            max_rot_error_deg=max_rot_err,
            saturated_joints=saturated_list,
            message=msg,
            co_q_traj=co_q_traj,
            co_qd_traj=co_qd_traj,
            co_qdd_traj=co_qdd_traj,
            co_pos_err_mm_traj=co_pos_err_mm_traj,
            co_max_pos_error_mm=co_max_pos_err,
            co_failed_samples=co_failed,
        )

    def compute_auto_servo_gains(
        self,
        bandwidth_hz: float = 6.0,
        damping_ratio: float = 1.0,
        app=None,
        only_unset: bool = False,
    ) -> dict[str, tuple[float, float]]:
        """
        Computes inertia- and actuator-matched PD Servo gains `(Kp, Kd)` in SI units
        (`Nm/rad, Nms/rad` for Revolute; `N/m, Ns/m` for Prismatic) across all connected
        movable joints of the robot assembly, and stores them on `joint.servo_kp` / `joint.servo_kd`.
        """
        f_n = max(0.5, float(bandwidth_hz))
        omega_n = 2.0 * np.pi * f_n
        # Realistic robotic servo saturation deflection (~7 deg @ 3Hz, ~3.5 deg @ 6Hz, ~2 deg @ 10Hz)
        theta_sat_rad = float(np.clip(0.36 / f_n, 0.03, 0.15))
        stroke_sat_m = float(np.clip(0.036 / f_n, 0.003, 0.02))

        # Check if a fixed-step explicit integrator is currently selected so Kd/Kp stay RK4-safe
        dt_explicit = None
        if app is not None and hasattr(app, 'ui'):
            try:
                m_idx = app.ui.cmbSolverMethod.currentIndex()
                if m_idx in (0, 1, 2):
                    sps = float(app.ui.Edit_StepsPerSec.text().strip().replace(',', '.'))
                    if sps > 0.0:
                        dt_explicit = 1.0 / sps
            except Exception:
                dt_explicit = None

        # Build full robot joint adjacency across enabled supported joints
        adj = {}
        movable_joints = []
        seen_j = set()
        for jt in self.joints_list:
            if not getattr(jt, 'enabled', True):
                continue
            bi, bj = jt.body_i, jt.body_j
            if bi is None or bj is None or bi.is_ground or bj.is_ground:
                continue
            if not getattr(bi, 'enabled', True) or not getattr(bj, 'enabled', True):
                continue
            adj.setdefault(bi.name, []).append((bj.name, jt))
            adj.setdefault(bj.name, []).append((bi.name, jt))

        # Discover all connected joints reachable from base_body
        visited_b = {self.base_body.name}
        q_bfs = deque([self.base_body.name])
        while q_bfs:
            curr = q_bfs.popleft()
            for nb, jt in adj.get(curr, ()):
                if jt.name not in seen_j:
                    seen_j.add(jt.name)
                    if jt.joint_type in (JointType.REVOLUTE, JointType.PRISMATIC):
                        movable_joints.append(jt)
                if nb not in visited_b:
                    visited_b.add(nb)
                    q_bfs.append(nb)

        grounded_bodies = {
            bname for bname in visited_b
            if self.is_body_fixed_to_ground(self.physics_bodies[bname], self.joints_list)
        }
        # If no bodies are Fixed to Ground (e.g. Mode A Floor Contacts), treat Floor Contact feet as stance anchors
        stance_anchors = set(grounded_bodies)
        if not stance_anchors and app is not None:
            for cp in getattr(app, 'contact_pairs', []):
                if not getattr(cp, 'enabled', True):
                    continue
                bi_c, bj_c = cp.body_i, cp.body_j
                if (bi_c.is_ground or getattr(bi_c, 'is_static', False)) and bj_c.name in visited_b:
                    stance_anchors.add(bj_c.name)
                elif (bj_c.is_ground or getattr(bj_c, 'is_static', False)) and bi_c.name in visited_b:
                    stance_anchors.add(bi_c.name)
        if not stance_anchors:
            stance_anchors.add(self.base_body.name)

        n_stance = max(1, len(stance_anchors))
        g_mag = float(np.linalg.norm(ZMPStabilityAnalyzer.detect_gravity_vector(app, fallback_default=True))) if app is not None else 9.81

        # Hop distance of every body from the nearest stance anchor
        anchor_dist = {a: 0 for a in stance_anchors}
        dq_a = deque(stance_anchors)
        while dq_a:
            c = dq_a.popleft()
            for nb, _ in adj.get(c, ()):
                if nb not in anchor_dist:
                    anchor_dist[nb] = anchor_dist[c] + 1
                    dq_a.append(nb)

        def _body_pose0(b_obj):
            if b_obj.name in self.initial_body_states:
                p0, r0, _, _ = self.initial_body_states[b_obj.name]
                return p0, r0
            return np.asarray(b_obj.cog, dtype=float), np.asarray(b_obj.principal_axes, dtype=float)

        def _load_bodies_and_weights(load_root: str, base_root: str, blocked_joint) -> list[tuple[object, float]]:
            """
            Finds downstream load bodies driven by `blocked_joint` without looping through other
            stance legs: stops at any other stance anchor, and weights shared torso bodies by `1 / n_stance`.
            """
            # Distances from load_root vs other stance anchors when `blocked_joint` is cut
            d_load = {load_root: 0}
            q_l = deque([load_root])
            while q_l:
                c = q_l.popleft()
                if c in stance_anchors and c != load_root:
                    continue
                for nb, j_e in adj.get(c, ()):
                    if j_e is blocked_joint or nb == base_root:
                        continue
                    if nb not in d_load:
                        d_load[nb] = d_load[c] + 1
                        q_l.append(nb)

            other_anchors = [a for a in stance_anchors if a != load_root]
            d_other = {a: 0 for a in other_anchors}
            q_o = deque(other_anchors)
            while q_o:
                c = q_o.popleft()
                for nb, j_e in adj.get(c, ()):
                    if j_e is blocked_joint:
                        continue
                    if nb not in d_other:
                        d_other[nb] = d_other[c] + 1
                        q_o.append(nb)

            weighted = []
            for bname, dl in d_load.items():
                if bname in stance_anchors:
                    continue
                b_obj = self.physics_bodies.get(bname)
                if b_obj is None or b_obj.is_ground or getattr(b_obj, 'is_static', False):
                    continue
                do = d_other.get(bname, 999999)
                if do < dl:
                    # Closer to the opposite grounded leg -> belongs to the other leg!
                    continue
                w = (1.0 / float(n_stance)) if (n_stance > 1 and do <= dl + 2) else 1.0
                weighted.append((b_obj, w))
            if not weighted and load_root in self.physics_bodies:
                weighted.append((self.physics_bodies[load_root], 1.0))
            return weighted

        def _axis_locked_cluster_inertia(start_name: str, blocked_joint, p_anchor: np.ndarray, u_glob: np.ndarray, is_rev: bool) -> float:
            """
            Time-invariant minimum modal inertia on `start_name`'s side of `blocked_joint`:
            traverses `FIXED` joints to any depth and at most ONE orthogonal Revolute hop on `start_name`
            (whose relative axis angle on the same rigid body is a geometric constant for all poses!).
            """
            vis = {start_name}
            # 1. Expand all FIXED-welded bodies around start_name
            dq_fix = deque([start_name])
            while dq_fix:
                c = dq_fix.popleft()
                if c in grounded_bodies:
                    return np.inf
                for nb, j_edge in adj.get(c, ()):
                    if j_edge is blocked_joint or nb in vis:
                        continue
                    if j_edge.joint_type == JointType.FIXED:
                        vis.add(nb)
                        dq_fix.append(nb)

            # 2. Allow at most 1 hop across an orthogonal-axis Revolute joint attached to `vis`
            #    (fixes tiny 2-axis universal/ankle/wrist gimbal rings without overestimating multi-link chains)
            base_vis = list(vis)
            neighbor_point_masses = []
            for c in base_vis:
                for nb, j_edge in adj.get(c, ()):
                    if j_edge is blocked_joint or nb in vis:
                        continue
                    if is_rev and j_edge.joint_type == JointType.REVOLUTE:
                        _, r_bi = _body_pose0(j_edge.body_i)
                        u_other = r_bi @ j_edge.local_axis_i
                        if abs(float(np.dot(u_other, u_glob))) < 0.25:
                            vis.add(nb)
                            # Expand any FIXED bodies welded to `nb` (e.g. Box_Foot welded to ankle_roll_link)
                            dq_f2 = deque([nb])
                            while dq_f2:
                                c2 = dq_f2.popleft()
                                if c2 in grounded_bodies:
                                    return np.inf
                                for nb2, je2 in adj.get(c2, ()):
                                    if je2 is blocked_joint or nb2 in vis:
                                        continue
                                    if je2.joint_type == JointType.FIXED:
                                        vis.add(nb2)
                                        dq_f2.append(nb2)
                            continue
                    p_ji, r_ji = _body_pose0(j_edge.body_i)
                    p_j_anc = p_ji + r_ji @ j_edge.local_pos_i
                    nb_obj = self.physics_bodies.get(nb)
                    if nb_obj is not None and not nb_obj.is_ground:
                        neighbor_point_masses.append((float(nb_obj.mass), p_j_anc))

            for nm in vis:
                if nm in grounded_bodies:
                    return np.inf

            bodies_grp = [self.physics_bodies[nm] for nm in vis if nm in self.physics_bodies]
            if not is_rev:
                return max(sum(float(b.mass) for b in bodies_grp), 1e-3)

            tot = 0.0
            for b_obj in bodies_grp:
                p_b, r_b = _body_pose0(b_obj)
                u_loc = r_b.T @ u_glob
                I_p = np.maximum(np.asarray(b_obj.principal_inertia, dtype=float), 1e-7)
                r_arm = np.cross(p_b - p_anchor, u_glob)
                tot += float(np.dot(u_loc * u_loc, I_p)) + float(b_obj.mass) * float(np.dot(r_arm, r_arm))
            for m_nb, p_nb_anc in neighbor_point_masses:
                r_arm = np.cross(p_nb_anc - p_anchor, u_glob)
                tot += 0.35 * m_nb * float(np.dot(r_arm, r_arm))
            return max(tot, 1e-4)

        tuned = {}
        for jt in movable_joints:
            if only_unset and float(getattr(jt, 'servo_kp', 0.0)) > 0.0:
                tuned[jt.name] = (float(jt.servo_kp), float(jt.servo_kd))
                continue

            bi, bj = jt.body_i, jt.body_j
            p_bi, r_bi = _body_pose0(bi)
            p_anchor = p_bi + r_bi @ jt.local_pos_i
            u_glob = r_bi @ jt.local_axis_i
            u_nrm = np.linalg.norm(u_glob)
            u_glob = u_glob / u_nrm if u_nrm > 1e-9 else np.array([0.0, 0.0, 1.0])

            di = 0 if bi.is_ground else anchor_dist.get(bi.name, 999)
            dj = 0 if bj.is_ground else anchor_dist.get(bj.name, 999)
            if di <= dj:
                base_side, load_side = bi, bj
            else:
                base_side, load_side = bj, bi

            weighted_load = _load_bodies_and_weights(load_side.name, base_side.name, jt)
            is_rev = (jt.joint_type == JointType.REVOLUTE)

            if is_rev:
                m_load = 0.0
                grav_moment_stiff = 0.0
                for b_obj, w_share in weighted_load:
                    p_b, r_b = _body_pose0(b_obj)
                    u_loc = r_b.T @ u_glob
                    I_p = np.maximum(np.asarray(b_obj.principal_inertia, dtype=float), 1e-7)
                    r_arm = np.cross(p_b - p_anchor, u_glob)
                    dist_perp = float(np.linalg.norm(r_arm))
                    m_load += w_share * (float(np.dot(u_loc * u_loc, I_p)) + float(b_obj.mass) * (dist_perp ** 2))
                    grav_moment_stiff += w_share * float(b_obj.mass) * g_mag * dist_perp
                m_load = max(m_load, 1e-4)
            else:
                m_load = max(sum(w_share * float(b_obj.mass) for b_obj, w_share in weighted_load), 1e-3)
                grav_moment_stiff = 0.0

            cl_i = np.inf if bi.is_ground else _axis_locked_cluster_inertia(bi.name, jt, p_anchor, u_glob, is_rev)
            cl_j = np.inf if bj.is_ground else _axis_locked_cluster_inertia(bj.name, jt, p_anchor, u_glob, is_rev)
            inv_cl = (0.0 if np.isinf(cl_i) else 1.0 / cl_i) + (0.0 if np.isinf(cl_j) else 1.0 / cl_j)
            m_min_modal = (1.0 / inv_cl) if inv_cl > 1e-12 else m_load

            kp_inertia = m_load * (omega_n ** 2)
            rated_eff = float(getattr(jt, 'max_effort', 0.0))
            if rated_eff > 1e-6:
                sat_span = theta_sat_rad if is_rev else stroke_sat_m
                kp_eff_cap = rated_eff / sat_span
                kp_eff_floor = rated_eff / (3.0 * sat_span)
                kp_val = float(np.clip(kp_inertia, kp_eff_floor, kp_eff_cap))
            else:
                kp_val = float(kp_inertia)

            # Guarantee strong positive inverted-pendulum margin (> 4.5x gravitational toppling stiffness!)
            if is_rev and grav_moment_stiff > 0.0:
                kp_val = max(kp_val, 4.5 * grav_moment_stiff)

            # Critically damped against local/effective inertia (avoids over-damping multi-joint chains in series)
            m_eff_damp = min(m_load, 4.0 * m_min_modal)
            kd_val = float(2.0 * damping_ratio * np.sqrt(max(m_eff_damp * kp_val, 1e-12)))

            if dt_explicit is not None and dt_explicit > 0.0:
                kp_max_rk4 = 1.2 * m_min_modal / (dt_explicit ** 2)
                kd_max_rk4 = 1.0 * m_min_modal / dt_explicit
                if kp_val > kp_max_rk4:
                    kp_val = kp_max_rk4
                if kd_val > kd_max_rk4:
                    kd_val = kd_max_rk4

            kp_val = round(max(kp_val, 0.5), 2)
            kd_val = round(max(kd_val, 0.05), 3)
            jt.servo_kp = kp_val
            jt.servo_kd = kd_val
            tuned[jt.name] = (kp_val, kd_val)

        return tuned

    def export_trajectory_to_motions(
        self,
        traj_result: TrajectoryResult,
        app,
        sync_sim_time: bool = True,
        lock_undriven_joints: bool = False,
        control_mode: str = "kinematic",
    ) -> list:
        """
        Exports a solved `TrajectoryResult` into SimPhant `JointMotion` spline drivers:
          1) Invalidates stale results first and snaps the 3D robot to exact `q_traj[0]` at t = 0
             so `MBSolver.initialize_motions()` records the exact starting joint baselines.
          2) Writes relative displacement CSV files (`rad` for Revolute, `mm` for Prismatic)
             starting at `0.0` at `t = 0.0`.
          3) Creates or updates one `JointMotion` per active chain joint in `app.motions_list`
             and the Project Explorer tree.
        """
        if traj_result is None or len(traj_result.times) < 2:
            raise ValueError("No valid solved trajectory to export.")

        # 1. Clear stale solver state FIRST, then snap scene to Zero All (q = 0) baseline
        if hasattr(app, 'invalidate_results'):
            app.invalidate_results()
        q_zero = self.clamp_q(np.zeros(self.num_dof, dtype=float), enforce_limits=True)
        co_zero = (
            self.co_support_chain.clamp_q(
                np.zeros(self.co_support_chain.num_dof, dtype=float), enforce_limits=True
            )
            if self.co_support_chain is not None
            else None
        )
        self.apply_fk_to_scene(q_zero, app=app, render=True, co_q=co_zero)

        # 2. Choose deterministic output folder for spline CSV files
        proj_file = getattr(app, 'current_project_file', None)
        if proj_file:
            base_folder = os.path.dirname(os.path.abspath(proj_file))
            stem = os.path.splitext(os.path.basename(proj_file))[0]
        else:
            base_folder = getattr(app, 'working_dir', None) or os.getcwd()
            stem = re.sub(r'[^\w\-]+', '_', f"{self.base_body.name}_{self.ee_body.name}")

        spline_out_dir = os.path.join(base_folder, "splines", f"{stem}_IK")
        os.makedirs(spline_out_dir, exist_ok=True)

        if not hasattr(app, 'motions_list'):
            app.motions_list = []
        if not hasattr(app, 'node_motions') or app.node_motions is None:
            app.node_motions = QTreeWidgetItem(app.ui.treeHierarchy, ["Motions"])

        is_servo_export = (str(control_mode).lower() == "pd_servo")
        target_ctrl_mode = MotionControlMode.PD_SERVO if is_servo_export else MotionControlMode.KINEMATIC
        if is_servo_export:
            # Ensure every unset joint on the robot has sensible auto-tuned PD gains before exporting
            self.compute_auto_servo_gains(bandwidth_hz=6.0, app=app, only_unset=True)

        def _apply_mode_and_servo_params(mot_obj: JointMotion, jt_obj, q_zero_offset_si: float = 0.0):
            mot_obj.control_mode = target_ctrl_mode
            if is_servo_export:
                mot_obj.kp = max(0.0, float(getattr(jt_obj, 'servo_kp', 0.0)))
                mot_obj.kd = max(0.0, float(getattr(jt_obj, 'servo_kd', 0.0)))
                mot_obj.effort_limit = max(0.0, float(getattr(jt_obj, 'max_effort', 0.0)))
                lim_on = bool(getattr(jt_obj, 'limits_enabled', False))
                lo_si = float(getattr(jt_obj, 'limit_min', -np.pi)) - q_zero_offset_si
                hi_si = float(getattr(jt_obj, 'limit_max', np.pi)) - q_zero_offset_si
                if lo_si > hi_si:
                    lo_si, hi_si = hi_si, lo_si
                mot_obj.min_limit = lo_si
                mot_obj.max_limit = hi_si
                mot_obj.stroke_limits_enabled = lim_on and (hi_si > lo_si)

        exported_motions = []
        times = traj_result.times

        # Combine primary chain joints + optional co-support chain joints in one export pass
        export_batches = [(self.active_steps, traj_result.q_traj, q_zero)]
        if (
            self.co_support_chain is not None
            and traj_result.co_q_traj is not None
            and co_zero is not None
        ):
            export_batches.append((self.co_support_chain.active_steps, traj_result.co_q_traj, co_zero))

        for steps_list, q_mat, q_z in export_batches:
            for k, step in enumerate(steps_list):
                joint = step.joint
                is_rev = (joint.joint_type == JointType.REVOLUTE)
                trans_rot_idx = 1 if is_rev else 0

                # Displacement relative to q_zero (Zero All q=0) in JointMotion's intrinsic joint units
                # (rad for Rotational, mm for Translational).
                unit_mult = 1.0 if is_rev else 1000.0
                rel_vals = (q_mat[:, k] - q_z[k]) * unit_mult

                safe_jname = re.sub(r'[^\w\-]+', '_', joint.name)
                csv_path = os.path.normpath(os.path.join(spline_out_dir, f"IK_Motion_{safe_jname}.csv"))
                data_mat = np.column_stack((times, rel_vals))
                np.savetxt(csv_path, data_mat, fmt="%.6f; %.10f", encoding="utf-8")

                spline_expr = format_spline_expression(csv_path)

                # Reuse existing motion on this joint if present (respects 1-motion-per-joint rule)
                existing = next(
                    (m for m in app.motions_list if m.joint is joint and m.trans_rot.value == trans_rot_idx),
                    None,
                )
                if existing is None:
                    existing = next((m for m in app.motions_list if m.joint.name == joint.name), None)

                if existing is not None:
                    existing.trans_rot = existing.trans_rot.__class__(trans_rot_idx)
                    existing.motion_type = existing.motion_type.__class__(0)  # DISPLACEMENT
                    existing.enabled = True
                    existing.compile_expression(spline_expr, base_dir=getattr(app, 'working_dir', None))
                    motion_obj = existing
                else:
                    base_mname = f"IK_Motion_{joint.name}"
                    m_name = base_mname
                    cnt = 2
                    existing_names = {m.name for m in app.motions_list}
                    while m_name in existing_names:
                        m_name = f"{base_mname}_{cnt}"
                        cnt += 1

                    motion_obj = JointMotion(m_name, joint, trans_rot_idx, 0)  # 0 = DISPLACEMENT
                    motion_obj.enabled = True
                    motion_obj.compile_expression(spline_expr, base_dir=getattr(app, 'working_dir', None))
                    app.motions_list.append(motion_obj)
                    QTreeWidgetItem(app.node_motions, [motion_obj.name])

                _apply_mode_and_servo_params(motion_obj, joint, q_zero_offset_si=float(q_z[k]))
                exported_motions.append(motion_obj)

        # Optional: hold remaining connected Revolute / Prismatic robot joints at 0 displacement
        # so free upper-body / arm limbs on humanoids do not swing limp under gravity.
        if lock_undriven_joints:
            driven_joints = {m.joint.name for m in exported_motions if getattr(m, 'joint', None) is not None}
            adj = {}
            for jt in self.joints_list:
                if not getattr(jt, 'enabled', True):
                    continue
                bi, bj = jt.body_i, jt.body_j
                if bi is None or bj is None or bi.is_ground or bj.is_ground:
                    continue
                if not getattr(bi, 'enabled', True) or not getattr(bj, 'enabled', True):
                    continue
                adj.setdefault(bi.name, []).append((bj.name, jt))
                adj.setdefault(bj.name, []).append((bi.name, jt))

            visited_bodies = {self.base_body.name}
            bfs_q = deque([self.base_body.name])
            connected_joints = []
            seen_jnames = set()
            while bfs_q:
                b_curr = bfs_q.popleft()
                for nb_name, jt in adj.get(b_curr, []):
                    if jt.name not in seen_jnames:
                        seen_jnames.add(jt.name)
                        connected_joints.append(jt)
                    if nb_name not in visited_bodies:
                        visited_bodies.add(nb_name)
                        bfs_q.append(nb_name)

            for jt in connected_joints:
                if jt.name in driven_joints:
                    continue
                if jt.joint_type not in (JointType.REVOLUTE, JointType.PRISMATIC):
                    continue
                tr_idx = 1 if jt.joint_type == JointType.REVOLUTE else 0
                existing_m = next(
                    (m for m in app.motions_list if m.joint is jt or m.joint.name == jt.name),
                    None,
                )
                if existing_m is not None:
                    # Keep user's custom active motion untouched unless it is disabled or already a Hold_ motion
                    if getattr(existing_m, 'enabled', True) and not existing_m.name.startswith("Hold_"):
                        continue
                    existing_m.trans_rot = existing_m.trans_rot.__class__(tr_idx)
                    existing_m.motion_type = existing_m.motion_type.__class__(0)
                    existing_m.enabled = True
                    existing_m.compile_expression("0.0", base_dir=getattr(app, 'working_dir', None))
                    _apply_mode_and_servo_params(existing_m, jt, q_zero_offset_si=0.0)
                    exported_motions.append(existing_m)
                else:
                    h_base = f"Hold_{jt.name}"
                    h_name = h_base
                    cnt = 2
                    existing_names = {m.name for m in app.motions_list}
                    while h_name in existing_names:
                        h_name = f"{h_base}_{cnt}"
                        cnt += 1
                    hold_obj = JointMotion(h_name, jt, tr_idx, 0)
                    hold_obj.enabled = True
                    hold_obj.compile_expression("0.0", base_dir=getattr(app, 'working_dir', None))
                    _apply_mode_and_servo_params(hold_obj, jt, q_zero_offset_si=0.0)
                    app.motions_list.append(hold_obj)
                    QTreeWidgetItem(app.node_motions, [hold_obj.name])
                    exported_motions.append(hold_obj)

        app.node_motions.setExpanded(True)
        if sync_sim_time and hasattr(app, 'ui') and hasattr(app.ui, 'Edit_SimulationTime'):
            app.ui.Edit_SimulationTime.setText(f"{float(times[-1]):.3f}")

        if hasattr(app, 'refresh_tree_visuals'):
            app.refresh_tree_visuals()

        return exported_motions

    def simulate_kinematic_body_histories(self, traj_result: TrajectoryResult):
        """
        Evaluates pure kinematic whole-body 3D poses, linear velocities, and local angular
        velocities across all samples of `traj_result` without touching VTK actors.
        Returns `(moving_bodies, pos_hist, rot_hist, vel_hist, omega_loc_hist)`.
        """
        moving_bodies = [
            b for b in self.physics_bodies.values()
            if not b.is_ground and getattr(b, 'enabled', True) and not getattr(b, 'is_static', False)
        ]
        idx_map = {b.name: idx for idx, b in enumerate(moving_bodies)}
        n_samples = len(traj_result.times)
        n_b = len(moving_bodies)

        pos_hist = np.zeros((n_samples, n_b, 3), dtype=float)
        rot_hist = np.zeros((n_samples, n_b, 3, 3), dtype=float)

        # Initialize all moving bodies to their captured initial states (keeps stationary feet fixed)
        for b_idx, body in enumerate(moving_bodies):
            init_pos, init_rot, _, _ = self.initial_body_states[body.name]
            pos_hist[:, b_idx, :] = init_pos[None, :]
            rot_hist[:, b_idx, :, :] = init_rot[None, :, :]

        has_co = (
            self.co_support_chain is not None
            and traj_result.co_q_traj is not None
            and len(traj_result.co_q_traj) == n_samples
        )

        for s_idx in range(n_samples):
            fk = self.forward_kinematics(traj_result.q_traj[s_idx])
            for chain_body in self.chain_bodies[1:]:
                new_pos, new_rot = fk.body_poses[chain_body.name]
                old_pos, old_rot, _, _ = self.initial_body_states[chain_body.name]
                if chain_body.name in idx_map:
                    bi = idx_map[chain_body.name]
                    pos_hist[s_idx, bi] = new_pos
                    rot_hist[s_idx, bi] = new_rot

                branches = self.side_branch_bodies.get(chain_body.name)
                if branches:
                    delta_rot = new_rot @ old_rot.T
                    for branch_body in branches:
                        if branch_body.name not in idx_map:
                            continue
                        b_init_pos, b_init_rot, _, _ = self.initial_body_states[branch_body.name]
                        bi_br = idx_map[branch_body.name]
                        pos_hist[s_idx, bi_br] = new_pos + delta_rot @ (b_init_pos - old_pos)
                        rot_hist[s_idx, bi_br] = delta_rot @ b_init_rot

            if has_co:
                co_fk = self.co_support_chain.forward_kinematics(traj_result.co_q_traj[s_idx])
                for co_body in self.co_support_chain.chain_bodies[1:-1]:
                    c_pos, c_rot = co_fk.body_poses[co_body.name]
                    old_pos, old_rot, _, _ = self.initial_body_states[co_body.name]
                    if co_body.name in idx_map:
                        bi_c = idx_map[co_body.name]
                        pos_hist[s_idx, bi_c] = c_pos
                        rot_hist[s_idx, bi_c] = c_rot

                    co_branches = self.co_support_chain.side_branch_bodies.get(co_body.name)
                    if co_branches:
                        delta_rot = c_rot @ old_rot.T
                        for branch_body in co_branches:
                            if branch_body.name not in idx_map:
                                continue
                            b_init_pos, b_init_rot, _, _ = self.initial_body_states[branch_body.name]
                            bi_br = idx_map[branch_body.name]
                            pos_hist[s_idx, bi_br] = c_pos + delta_rot @ (b_init_pos - old_pos)
                            rot_hist[s_idx, bi_br] = delta_rot @ b_init_rot

        times = traj_result.times
        vel_hist = np.gradient(pos_hist, times, axis=0) if n_samples > 1 else np.zeros_like(pos_hist)
        if n_samples > 1:
            vel_hist[0] = 0.0
            vel_hist[-1] = 0.0

        omega_loc_hist = np.zeros((n_samples, n_b, 3), dtype=float)
        if n_samples > 2:
            for s_idx in range(1, n_samples - 1):
                dt_span = float(times[s_idx + 1] - times[s_idx - 1])
                if dt_span <= 1e-12:
                    continue
                for b_idx in range(n_b):
                    R_rel = np.ascontiguousarray(rot_hist[s_idx - 1, b_idx].T @ rot_hist[s_idx + 1, b_idx])
                    rotvec_prev = so3_rotvec_numba(R_rel)
                    # Map angular velocity into current frame `s_idx`
                    R_to_curr = rot_hist[s_idx, b_idx].T @ rot_hist[s_idx - 1, b_idx]
                    omega_loc_hist[s_idx, b_idx] = (R_to_curr @ rotvec_prev) / dt_span

        return moving_bodies, pos_hist, rot_hist, vel_hist, omega_loc_hist


# =============================================================================
#  STEP 4: WHOLE-BODY CoM & ZMP STABILITY ANALYZER
# =============================================================================

class ZMPStabilityAnalyzer:
    """
    Universal multibody Center-of-Mass (CoM) & Zero Moment Point (ZMP) stability
    engine for SimPhant. Supports both:
      - Post-Solve Dynamic Simulation (`MBSolver.simulation_history`, Mode A Contacts & Mode B Fixed Feet)
      - Pre-Solve Kinematic Trajectory Preview (`TrajectoryResult` with Dual-Support closure)
    """
    FLIGHT_LOAD_FRACTION = 0.05  # Below 5% of total robot weight Mg -> Flight / Unloaded phase

    @staticmethod
    def _fallback_gravity_vector(app) -> np.ndarray:
        """Returns a safe non-zero fallback gravity vector for UI layout when Gravity is temporarily off."""
        g_glob = getattr(app, 'global_gravity', None)
        if g_glob is not None:
            g_arr = np.asarray(g_glob, dtype=float)
            if np.linalg.norm(g_arr) > 1e-6:
                return g_arr.copy()
        for force in getattr(app, 'forces_list', []):
            if getattr(force, 'is_gravity', False):
                g_arr = np.asarray(force.base_vector, dtype=float)
                if np.linalg.norm(g_arr) > 1e-6:
                    return g_arr.copy()
        return np.array([0.0, 0.0, -9.81], dtype=float)

    @classmethod
    def detect_gravity_vector(cls, app, fallback_default: bool = False) -> np.ndarray:
        """
        Extracts the active 3D gravity acceleration vector [m/s^2].
        Raises `ValueError` if Gravity is disabled or zero-magnitude unless `fallback_default=True`.
        """
        if hasattr(app, 'ui') and hasattr(app.ui, 'chkEnabledGravity'):
            if not app.ui.chkEnabledGravity.isChecked():
                if fallback_default:
                    return cls._fallback_gravity_vector(app)
                raise ValueError(
                    "Gravity is currently disabled. Please enable Gravity before running CoM & ZMP Stability Analysis."
                )

        grav_forces = [
            f for f in getattr(app, 'forces_list', [])
            if getattr(f, 'is_gravity', False)
            and getattr(getattr(f, 'parent_body', None), 'enabled', True)
        ]
        if grav_forces:
            for force in grav_forces:
                if getattr(force, 'enabled', True):
                    g_vec = np.asarray(force.base_vector, dtype=float)
                    if np.linalg.norm(g_vec) > 1e-6:
                        return g_vec.copy()
            if fallback_default:
                return cls._fallback_gravity_vector(app)
            raise ValueError(
                "Gravity is disabled (or set to zero) on all active bodies. Please enable Gravity first."
            )

        if hasattr(app, 'ui') and hasattr(app.ui, 'Edit_GravityX'):
            try:
                gx = float(app.ui.Edit_GravityX.text().strip().replace(',', '.'))
                gy = float(app.ui.Edit_GravityY.text().strip().replace(',', '.'))
                gz = float(app.ui.Edit_GravityZ.text().strip().replace(',', '.'))
                g_ui = np.array([gx, gy, gz], dtype=float)
                if np.linalg.norm(g_ui) > 1e-6:
                    return g_ui
            except Exception:
                pass

        g_glob = getattr(app, 'global_gravity', None)
        if g_glob is not None and np.linalg.norm(g_glob) > 1e-6:
            return np.asarray(g_glob, dtype=float).copy()

        if fallback_default:
            return np.array([0.0, 0.0, -9.81], dtype=float)
        raise ValueError(
            "No active non-zero Gravity vector found. Please enable Gravity before running CoM & ZMP Stability Analysis."
        )

    @classmethod
    def is_gravity_active(cls, app) -> bool:
        """Returns True if Gravity is enabled with a non-zero acceleration vector in `app`."""
        try:
            cls.detect_gravity_vector(app, fallback_default=False)
            return True
        except ValueError:
            return False

    @staticmethod
    def build_ground_frame(gravity_vec: np.ndarray):
        """
        Constructs a right-handed orthonormal floor basis `(e1_hat, e2_hat, n_hat)` where
        `n_hat = -g / ||g||` points upward against gravity and `e1_hat x e2_hat = n_hat`.
        Returns `(e1_hat, e2_hat, n_hat, axis_labels)`.
        """
        g_norm = float(np.linalg.norm(gravity_vec))
        if g_norm <= 1e-9:
            raise ValueError("Gravity magnitude must be non-zero for ZMP analysis.")
        n_hat = -np.asarray(gravity_vec, dtype=float) / g_norm

        if abs(n_hat[2]) > 0.99:
            if n_hat[2] > 0.0:
                e1 = np.array([1.0, 0.0, 0.0])
                e2 = np.array([0.0, 1.0, 0.0])
                labels = ("X", "Y", "Z")
            else:
                e1 = np.array([1.0, 0.0, 0.0])
                e2 = np.array([0.0, -1.0, 0.0])
                labels = ("X", "-Y", "-Z")
        elif abs(n_hat[1]) > 0.99:
            if n_hat[1] > 0.0:
                e1 = np.array([1.0, 0.0, 0.0])
                e2 = np.array([0.0, 0.0, -1.0])
                labels = ("X", "-Z", "Y")
            else:
                e1 = np.array([1.0, 0.0, 0.0])
                e2 = np.array([0.0, 0.0, 1.0])
                labels = ("X", "Z", "-Y")
        else:
            ref = np.array([1.0, 0.0, 0.0]) if abs(n_hat[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
            e1 = ref - np.dot(ref, n_hat) * n_hat
            e1 = e1 / np.linalg.norm(e1)
            e2 = np.cross(n_hat, e1)
            e2 = e2 / np.linalg.norm(e2)
            labels = ("u₁", "u₂", "n")

        return e1, e2, n_hat, labels

    @staticmethod
    def auto_detect_support_feet_and_floor(app, n_hat: np.ndarray) -> tuple[list[str], float, str]:
        """
        Automatically detects candidate support foot bodies and ground elevation `h0_m` (along `n_hat`):
          - Mode A: Moving bodies with enabled `ContactPair`s against a static floor / `Ground`
          - Mode B: Moving bodies constrained to `Ground` via enabled `Fixed Joint`s
          - Fallback: Moving bodies with `'foot'` or `'ankle_roll'` in their name, or lowest bodies.
        Returns `(foot_body_names, floor_h0_m, mode_description)`.
        """
        bodies = getattr(app, 'physics_bodies', {})
        moving_bodies = [
            b for b in bodies.values()
            if not b.is_ground and getattr(b, 'enabled', True) and not getattr(b, 'is_static', False)
        ]
        if not moving_bodies:
            return [], 0.0, "No moving bodies"

        # 1. Mode A: Floor Contact Pairs
        contact_feet = []
        static_floors = []
        for cp in getattr(app, 'contact_pairs', []):
            if not getattr(cp, 'enabled', True):
                continue
            bi, bj = cp.body_i, cp.body_j
            if not getattr(bi, 'enabled', True) or not getattr(bj, 'enabled', True):
                continue
            bi_stat = bi.is_ground or getattr(bi, 'is_static', False)
            bj_stat = bj.is_ground or getattr(bj, 'is_static', False)
            if bi_stat and not bj_stat:
                if bj.name not in contact_feet:
                    contact_feet.append(bj.name)
                if not bi.is_ground and bi not in static_floors:
                    static_floors.append(bi)
            elif bj_stat and not bi_stat:
                if bi.name not in contact_feet:
                    contact_feet.append(bi.name)
                if not bj.is_ground and bj not in static_floors:
                    static_floors.append(bj)

        if contact_feet:
            if static_floors:
                floor_vals = []
                for fl in static_floors:
                    v_loc = np.asarray(fl.mesh.points, dtype=float) / MMtoM
                    v_w = fl.cog + v_loc @ fl.principal_axes.T
                    floor_vals.append(float(np.max(v_w @ n_hat)))
                h0_m = float(np.mean(floor_vals))
            else:
                h0_m = ZMPStabilityAnalyzer.estimate_sole_height_m(
                    [bodies[n] for n in contact_feet if n in bodies], n_hat
                )
            return contact_feet, h0_m, f"Floor Contacts ({len(contact_feet)} foot body/bodies)"

        # 2. Mode B: Fixed-to-Ground Bodies
        fixed_feet = []
        for j in getattr(app, 'joints_list', []):
            if not getattr(j, 'enabled', True) or j.joint_type != JointType.FIXED:
                continue
            bi, bj = j.body_i, j.body_j
            if bi.is_ground and not bj.is_ground and getattr(bj, 'enabled', True) and not getattr(bj, 'is_static', False):
                if bj.name not in fixed_feet:
                    fixed_feet.append(bj.name)
            elif bj.is_ground and not bi.is_ground and getattr(bi, 'enabled', True) and not getattr(bi, 'is_static', False):
                if bi.name not in fixed_feet:
                    fixed_feet.append(bi.name)

        if fixed_feet:
            h0_m = ZMPStabilityAnalyzer.estimate_sole_height_m(
                [bodies[n] for n in fixed_feet if n in bodies], n_hat
            )
            return fixed_feet, h0_m, f"Fixed-to-Ground Feet ({len(fixed_feet)} body/bodies)"

        # 3. Heuristic name match ('foot' or 'ankle_roll')
        named_feet = [
            b.name for b in moving_bodies
            if ("foot" in b.name.lower() or "ankle_roll" in b.name.lower())
        ]
        if named_feet:
            h0_m = ZMPStabilityAnalyzer.estimate_sole_height_m(
                [bodies[n] for n in named_feet], n_hat
            )
            return named_feet, h0_m, f"Foot Geometry ({len(named_feet)} body/bodies)"

        # Fallback: lowest moving body along n_hat
        lowest_b = min(moving_bodies, key=lambda b: float(np.dot(b.cog, n_hat)))
        h0_m = ZMPStabilityAnalyzer.estimate_sole_height_m([lowest_b], n_hat)
        return [lowest_b.name], h0_m, f"Base Footprint ({lowest_b.name})"

    @staticmethod
    def estimate_sole_height_m(foot_bodies: list, n_hat: np.ndarray) -> float:
        """Estimates ground plane height `h0_m` from the lowest sole vertices of `foot_bodies`."""
        mins = []
        for b in foot_bodies:
            if b is None or getattr(b, 'mesh', None) is None or b.mesh.n_points == 0:
                continue
            v_loc = np.asarray(b.mesh.points, dtype=float) / MMtoM
            v_w = b.cog + v_loc @ b.principal_axes.T
            mins.append(float(np.min(v_w @ n_hat)))
        return float(min(mins)) if mins else 0.0

    @classmethod
    def extract_sole_local_points_m(
        cls, body, init_pos: np.ndarray, init_rot: np.ndarray,
        e1_hat: np.ndarray, e2_hat: np.ndarray, n_hat: np.ndarray,
    ) -> np.ndarray:
        """
        Extracts the extreme perimeter 3D sole vertices (in body-local meters) near the bottom
        of `body` using fast 2D projection, avoiding 3D QHull overhead on dense STL meshes.
        """
        if getattr(body, 'mesh', None) is None or body.mesh.n_points == 0:
            return np.zeros((1, 3), dtype=float)

        v_loc = np.asarray(body.mesh.points, dtype=float) / MMtoM
        v_w0 = init_pos + v_loc @ init_rot.T
        h_vals = v_w0 @ n_hat
        h_min = float(np.min(h_vals))
        h_max = float(np.max(h_vals))
        sole_band = max(0.015, 0.20 * (h_max - h_min))
        mask = h_vals <= h_min + sole_band
        sole_loc = v_loc[mask]
        sole_w0 = v_w0[mask]
        if len(sole_loc) < 4:
            sole_loc = v_loc
            sole_w0 = v_w0

        if len(sole_loc) > 32:
            # Keep only the 2D convex-hull perimeter vertices of the sole (typically 12-30 vertices)
            pts_2d = np.column_stack((sole_w0 @ e1_hat, sole_w0 @ e2_hat)) * MMtoM
            hull_2d = cls.convex_hull_2d_ccw(pts_2d)
            if hull_2d is not None and len(hull_2d) >= 3:
                # Match each hull vertex back to its exact 3D local vertex
                dists = np.linalg.norm(pts_2d[:, None, :] - hull_2d[None, :, :], axis=2)
                idx_keep = np.unique(np.argmin(dists, axis=0))
                sole_loc = sole_loc[idx_keep]
        return np.ascontiguousarray(sole_loc, dtype=float)

    @staticmethod
    def convex_hull_2d_ccw(points_2d: np.ndarray) -> np.ndarray | None:
        """Fast Andrew's Monotone Chain 2D CCW convex hull `(K, 2)` without QHull Cython overhead."""
        if points_2d is None or len(points_2d) == 0:
            return None
        pts = np.asarray(points_2d, dtype=float)
        if len(pts) < 3:
            return pts.copy()

        order = np.lexsort((pts[:, 1], pts[:, 0]))
        sorted_pts = pts[order]

        # Deduplicate nearly identical 2D points
        diffs = np.abs(np.diff(sorted_pts, axis=0))
        keep = np.concatenate(([True], (diffs[:, 0] > 1e-7) | (diffs[:, 1] > 1e-7)))
        uniq = sorted_pts[keep]
        if len(uniq) < 3:
            return uniq.copy()

        lower = []
        for p in uniq:
            px, py = float(p[0]), float(p[1])
            while len(lower) >= 2:
                ox, oy = lower[-2]
                ax, ay = lower[-1]
                if (ax - ox) * (py - oy) - (ay - oy) * (px - ox) <= 1e-9:
                    lower.pop()
                else:
                    break
            lower.append((px, py))

        upper = []
        for p in uniq[::-1]:
            px, py = float(p[0]), float(p[1])
            while len(upper) >= 2:
                ox, oy = upper[-2]
                ax, ay = upper[-1]
                if (ax - ox) * (py - oy) - (ay - oy) * (px - ox) <= 1e-9:
                    upper.pop()
                else:
                    break
            upper.append((px, py))

        hull_pts = lower[:-1] + upper[:-1]
        if len(hull_pts) < 3:
            return np.array(uniq, dtype=float)
        return np.array(hull_pts, dtype=float)

    @staticmethod
    def signed_distance_to_polygon_mm(pt_2d_mm: np.ndarray, poly_ccw_mm: np.ndarray | None) -> float:
        """
        Returns the signed Euclidean distance (in mm) from `pt_2d_mm` to `poly_ccw_mm`:
          - `> 0`: strictly inside the support polygon (distance to nearest tipping edge)
          - `= 0`: on the tipping boundary
          - `< 0`: outside the support polygon (negative distance to closest edge/vertex)
        """
        if poly_ccw_mm is None or len(poly_ccw_mm) == 0 or not np.all(np.isfinite(pt_2d_mm)):
            return float("nan")
        k = len(poly_ccw_mm)
        if k == 1:
            return -float(np.linalg.norm(pt_2d_mm - poly_ccw_mm[0]))
        if k == 2:
            seg = poly_ccw_mm[1] - poly_ccw_mm[0]
            l2 = float(np.dot(seg, seg))
            u = float(np.clip(np.dot(pt_2d_mm - poly_ccw_mm[0], seg) / max(l2, 1e-12), 0.0, 1.0))
            return -float(np.linalg.norm(pt_2d_mm - (poly_ccw_mm[0] + u * seg)))

        v_next = np.roll(poly_ccw_mm, -1, axis=0)
        edges = v_next - poly_ccw_mm
        lengths = np.linalg.norm(edges, axis=1)
        valid = lengths > 1e-9
        if not np.any(valid):
            return -float(np.linalg.norm(pt_2d_mm - poly_ccw_mm[0]))

        v0 = poly_ccw_mm[valid]
        e_vec = edges[valid]
        e_len = lengths[valid]
        t_hat = e_vec / e_len[:, None]
        # Inward normal for CCW polygon: (-t_y, +t_x)
        n_in = np.column_stack((-t_hat[:, 1], t_hat[:, 0]))
        rel = pt_2d_mm[None, :] - v0
        inward_dists = np.sum(rel * n_in, axis=1)

        if np.all(inward_dists >= -1e-9):
            return float(np.min(inward_dists))

        # Point is outside: find exact Euclidean distance to closest boundary segment
        u_proj = np.clip(np.sum(rel * e_vec, axis=1) / (e_len * e_len), 0.0, 1.0)
        closest_pts = v0 + u_proj[:, None] * e_vec
        seg_dists = np.linalg.norm(pt_2d_mm[None, :] - closest_pts, axis=1)
        return -float(np.min(seg_dists))

    @classmethod
    def compute_from_body_histories(
        cls,
        source_label: str,
        times: np.ndarray,
        moving_bodies: list,
        pos_hist: np.ndarray,
        rot_hist: np.ndarray,
        vel_hist: np.ndarray,
        omega_loc_hist: np.ndarray,
        support_feet_bodies: list,
        gravity_vec: np.ndarray,
        floor_h0_m: float,
        support_mode_desc: str,
        foot_normal_forces_N: dict | None = None,
        cop_3d_m: np.ndarray | None = None,
    ) -> ZMPStabilityResult:
        """
        Unified mathematical core for Step 4 Whole-Body CoM & ZMP Stability Analysis.
        """
        if len(moving_bodies) == 0:
            raise ValueError("Scene contains no enabled moving rigid bodies.")
        if len(support_feet_bodies) == 0:
            raise ValueError("Please select at least one Support Foot body.")

        e1_hat, e2_hat, n_hat, axis_labels = cls.build_ground_frame(gravity_vec)
        masses = np.array([float(b.mass) for b in moving_bodies], dtype=float)
        total_mass = float(np.sum(masses))
        if total_mass <= 1e-12:
            raise ValueError("Total moving robot mass is zero.")

        feet_names = [b.name for b in support_feet_bodies]
        feet_mass = float(sum(b.mass for b in support_feet_bodies))
        body_idx_map = {b.name: idx for idx, b in enumerate(moving_bodies)}

        n_frames = len(times)
        # 1. Whole-body CoM position & velocity
        com_3d = np.tensordot(pos_hist, masses, axes=([1], [0])) / total_mass   # (N, 3)
        v_com_3d = np.tensordot(vel_hist, masses, axes=([1], [0])) / total_mass  # (N, 3)

        # 2. Whole-body Centroidal Angular Momentum L_G(t) about CoM in global coordinates
        L_G = np.zeros((n_frames, 3), dtype=float)
        for b_idx, body in enumerate(moving_bodies):
            m_b = masses[b_idx]
            I_p = np.asarray(body.principal_inertia, dtype=float)
            r_rel = pos_hist[:, b_idx, :] - com_3d
            v_rel = vel_hist[:, b_idx, :] - v_com_3d
            orbital = np.cross(r_rel, m_b * v_rel)

            # Spin angular momentum: A_i @ (I_p * omega_loc_i)
            Iw_loc = omega_loc_hist[:, b_idx, :] * I_p[None, :]
            spin = np.einsum('nij,nj->ni', rot_hist[:, b_idx, :, :], Iw_loc)
            L_G += orbital + spin

        # 3. Time derivatives a_com(t) and dL_G/dt(t)
        if n_frames > 1:
            a_com_3d = np.gradient(v_com_3d, times, axis=0)
            dL_G = np.gradient(L_G, times, axis=0)
        else:
            a_com_3d = np.zeros_like(v_com_3d)
            dL_G = np.zeros_like(L_G)

        # 4. Gravito-inertial wrench & ZMP projection on floor plane (x . n_hat = floor_h0_m)
        F_gi = total_mass * (a_com_3d - gravity_vec[None, :])  # (N, 3)
        F_1 = F_gi @ e1_hat
        F_2 = F_gi @ e2_hat
        F_n = F_gi @ n_hat

        c_1 = com_3d @ e1_hat
        c_2 = com_3d @ e2_hat
        c_n = com_3d @ n_hat
        dh = c_n - float(floor_h0_m)

        dL_1 = dL_G @ e1_hat
        dL_2 = dL_G @ e2_hat

        weight_N = total_mass * float(np.linalg.norm(gravity_vec))
        fn_min = cls.FLIGHT_LOAD_FRACTION * weight_N
        flight_mask = F_n <= fn_min

        u1_zmp = np.full(n_frames, np.nan, dtype=float)
        u2_zmp = np.full(n_frames, np.nan, dtype=float)
        u1_lipm = np.full(n_frames, np.nan, dtype=float)
        u2_lipm = np.full(n_frames, np.nan, dtype=float)

        valid = ~flight_mask
        if np.any(valid):
            fn_v = F_n[valid]
            u1_lipm[valid] = c_1[valid] - (dh[valid] * F_1[valid]) / fn_v
            u2_lipm[valid] = c_2[valid] - (dh[valid] * F_2[valid]) / fn_v
            u1_zmp[valid] = u1_lipm[valid] - dL_2[valid] / fn_v
            u2_zmp[valid] = u2_lipm[valid] + dL_1[valid] / fn_v

        com_2d_mm = np.column_stack((c_1, c_2)) * MMtoM
        zmp_2d_mm = np.column_stack((u1_zmp, u2_zmp)) * MMtoM
        zmp_lipm_2d_mm = np.column_stack((u1_lipm, u2_lipm)) * MMtoM
        zmp_3d_m = (
            u1_zmp[:, None] * e1_hat[None, :]
            + u2_zmp[:, None] * e2_hat[None, :]
            + float(floor_h0_m) * n_hat[None, :]
        )

        # 5. Pre-extract local sole vertices per support foot and evaluate Support Polygon P(t) + Margins
        foot_sole_loc = {}
        foot_outlines_t0_mm = {}
        for fb in support_feet_bodies:
            if fb.name not in body_idx_map:
                continue
            bi = body_idx_map[fb.name]
            sole_loc = cls.extract_sole_local_points_m(
                fb, pos_hist[0, bi], rot_hist[0, bi], e1_hat, e2_hat, n_hat
            )
            foot_sole_loc[fb.name] = (bi, sole_loc)

            pts_w0 = pos_hist[0, bi] + sole_loc @ rot_hist[0, bi].T
            pts_2d_0 = np.column_stack((pts_w0 @ e1_hat, pts_w0 @ e2_hat)) * MMtoM
            outline_0 = cls.convex_hull_2d_ccw(pts_2d_0)
            if outline_0 is not None:
                foot_outlines_t0_mm[fb.name] = outline_0

        foot_forces = foot_normal_forces_N or {}
        has_contact_forces = len(foot_forces) > 0

        support_polygons_2d_mm = []
        zmp_margin_mm = np.full(n_frames, np.nan, dtype=float)
        com_margin_mm = np.full(n_frames, np.nan, dtype=float)

        prev_pts_stack = None
        prev_poly = None

        for i in range(n_frames):
            active_pts_2d_mm = []
            all_pts_2d_mm = []
            for fname, (bi, sole_loc) in foot_sole_loc.items():
                pts_w = pos_hist[i, bi] + sole_loc @ rot_hist[i, bi].T
                pts_2d = np.column_stack((pts_w @ e1_hat, pts_w @ e2_hat)) * MMtoM
                all_pts_2d_mm.append(pts_2d)

                if fname in foot_forces:
                    # In contact mode, a foot contributes to P(t) when carrying load (or within 5 mm of floor)
                    f_val = float(foot_forces[fname][i])
                    min_clear_m = float(np.min(pts_w @ n_hat)) - float(floor_h0_m)
                    if f_val > 0.01 * weight_N or min_clear_m <= 0.005:
                        active_pts_2d_mm.append(pts_2d)
                else:
                    # In Fixed-Foot / Preview mode, include foot if sole is near floor plane (<= 25 mm lift)
                    min_clear_m = float(np.min(pts_w @ n_hat)) - float(floor_h0_m)
                    if min_clear_m <= 0.025:
                        active_pts_2d_mm.append(pts_2d)

            pts_use = active_pts_2d_mm if active_pts_2d_mm else all_pts_2d_mm
            if pts_use:
                pts_stack = np.vstack(pts_use)
                if (
                    prev_pts_stack is not None
                    and pts_stack.shape == prev_pts_stack.shape
                    and float(np.max(np.abs(pts_stack - prev_pts_stack))) < 1e-3
                ):
                    poly_i = prev_poly
                else:
                    poly_i = cls.convex_hull_2d_ccw(pts_stack)
                    prev_pts_stack = pts_stack
                    prev_poly = poly_i
            else:
                poly_i = None
                prev_pts_stack = None
                prev_poly = None
            support_polygons_2d_mm.append(poly_i)

            com_margin_mm[i] = cls.signed_distance_to_polygon_mm(com_2d_mm[i], poly_i)
            if not flight_mask[i]:
                zmp_margin_mm[i] = cls.signed_distance_to_polygon_mm(zmp_2d_mm[i], poly_i)

        # 6. Summary statistics
        finite_zmp_idx = np.where(np.isfinite(zmp_margin_mm))[0]
        flight_frames = int(np.sum(flight_mask))
        if len(finite_zmp_idx) > 0:
            worst_local = int(np.argmin(zmp_margin_mm[finite_zmp_idx]))
            worst_idx = int(finite_zmp_idx[worst_local])
            min_zmp_margin = float(zmp_margin_mm[worst_idx])
            min_zmp_time = float(times[worst_idx])
            unstable_frames = int(np.sum(zmp_margin_mm[finite_zmp_idx] < 0.0))
            is_stable = (unstable_frames == 0)
        else:
            min_zmp_margin = float("nan")
            min_zmp_time = 0.0
            unstable_frames = n_frames
            is_stable = False

        finite_com = com_margin_mm[np.isfinite(com_margin_mm)]
        min_com_margin = float(np.min(finite_com)) if len(finite_com) > 0 else float("nan")
        foot_pct = 100.0 * feet_mass / total_mass

        flight_txt = f" | Flight/Unloaded: {flight_frames} fr" if flight_frames > 0 else ""
        if len(finite_zmp_idx) == 0:
            summary_msg = f"[WARN] Robot is in free fall / unloaded across all {n_frames} frames (no ground support)."
        elif is_stable:
            tag = "[OK] STABLE" if min_zmp_margin >= 10.0 else "[CAUTION] MARGINAL"
            summary_msg = (
                f"{tag} ({source_label}) — Min ZMP Margin: +{min_zmp_margin:.1f} mm @ t={min_zmp_time:.2f}s | "
                f"Min CoM Margin: {min_com_margin:+.1f} mm | Mass: {total_mass:.2f} kg (Feet: {foot_pct:.1f}%){flight_txt}"
            )
        else:
            summary_msg = (
                f"[UNSTABLE — TIPPING] ({source_label}) — Min ZMP Margin: {min_zmp_margin:.1f} mm @ t={min_zmp_time:.2f}s "
                f"({unstable_frames}/{len(finite_zmp_idx)} frames outside polygon) | "
                f"Min CoM Margin: {min_com_margin:+.1f} mm | Mass: {total_mass:.2f} kg (Feet: {foot_pct:.1f}%){flight_txt}"
            )

        cop_2d_mm = None
        if cop_3d_m is not None and len(cop_3d_m) == n_frames:
            cop_2d_mm = np.column_stack((cop_3d_m @ e1_hat, cop_3d_m @ e2_hat)) * MMtoM

        return ZMPStabilityResult(
            source_label=source_label,
            times=times.copy(),
            total_mass_kg=total_mass,
            support_feet_mass_kg=feet_mass,
            support_feet_names=feet_names,
            support_mode_desc=support_mode_desc,
            floor_h0_m=float(floor_h0_m),
            n_hat=n_hat,
            e1_hat=e1_hat,
            e2_hat=e2_hat,
            axis_labels=axis_labels,
            com_3d_m=com_3d,
            com_2d_mm=com_2d_mm,
            zmp_3d_m=zmp_3d_m,
            zmp_2d_mm=zmp_2d_mm,
            zmp_lipm_2d_mm=zmp_lipm_2d_mm,
            fn_total_N=F_n,
            flight_mask=flight_mask,
            zmp_margin_mm=zmp_margin_mm,
            com_margin_mm=com_margin_mm,
            support_polygons_2d_mm=support_polygons_2d_mm,
            foot_outlines_t0_mm=foot_outlines_t0_mm,
            foot_normal_forces_N=foot_forces,
            is_stable=is_stable,
            min_zmp_margin_mm=min_zmp_margin,
            min_zmp_time_s=min_zmp_time,
            min_com_margin_mm=min_com_margin,
            unstable_frames=unstable_frames,
            flight_frames=flight_frames,
            summary_message=summary_msg,
            cop_2d_mm=cop_2d_mm,
        )

    @classmethod
    def analyze_from_solver(
        cls,
        app,
        support_feet_names: list[str],
        floor_h0_m: float,
        support_mode_desc: str = "Dynamic Solve",
    ) -> ZMPStabilityResult:
        """Evaluates Whole-Body CoM & ZMP Stability from `app.solver.simulation_history`."""
        solver = getattr(app, 'solver', None)
        if solver is None or getattr(solver, 'simulation_history', None) is None:
            raise ValueError("No completed dynamic simulation found. Run 'Solve' first or use Kinematic Preview ZMP.")

        gravity_vec = cls.detect_gravity_vector(app)
        hist = solver.simulation_history
        n_frames = len(hist)
        dt = float(getattr(app, 'simulation_dt', 0.01))
        times = (
            np.asarray(solver.time_history, dtype=float)[:n_frames]
            if getattr(solver, 'time_history', None) is not None
            else np.arange(n_frames, dtype=float) * dt
        )

        moving_bodies = list(solver.moving_bodies)
        n_b = len(moving_bodies)
        n_pos = solver.N_pos

        pos_hist = np.zeros((n_frames, n_b, 3), dtype=float)
        rot_hist = np.zeros((n_frames, n_b, 3, 3), dtype=float)
        vel_hist = np.zeros((n_frames, n_b, 3), dtype=float)
        omega_loc_hist = np.zeros((n_frames, n_b, 3), dtype=float)

        for b_idx in range(n_b):
            p_off = b_idx * 7
            v_off = n_pos + b_idx * 6
            pos_hist[:, b_idx, :] = hist[:, p_off : p_off + 3]
            vel_hist[:, b_idx, :] = hist[:, v_off : v_off + 3]
            omega_loc_hist[:, b_idx, :] = hist[:, v_off + 3 : v_off + 6]

            quats = hist[:, p_off + 3 : p_off + 7]
            norms = np.linalg.norm(quats, axis=1, keepdims=True)
            norms = np.where(norms > 1e-12, norms, 1.0)
            rot_hist[:, b_idx, :, :] = Rotation.from_quat(quats / norms).as_matrix()

        support_feet_bodies = [
            app.physics_bodies[name] for name in support_feet_names
            if name in app.physics_bodies and not app.physics_bodies[name].is_ground
        ]

        # Extract per-foot contact normal force histories if floor contacts exist on the selected feet
        foot_forces = {}
        relevant_cps = []
        for cp_idx, cp in enumerate(getattr(app, 'contact_pairs', [])):
            if not getattr(cp, 'enabled', True):
                continue
            bi, bj = cp.body_i, cp.body_j
            bi_stat = bi.is_ground or getattr(bi, 'is_static', False)
            bj_stat = bj.is_ground or getattr(bj, 'is_static', False)
            if bi_stat and bj.name in support_feet_names:
                relevant_cps.append((cp_idx, bj.name))
            elif bj_stat and bi.name in support_feet_names:
                relevant_cps.append((cp_idx, bi.name))

        cop_3d_m = None
        if relevant_cps:
            try:
                solver.ensure_postprocessed(dt)
            except Exception:
                pass
            ch = getattr(solver, 'contact_history', None)
            cop_h = getattr(solver, 'contact_cop_history', None)
            if ch is not None and ch.shape[0] >= n_frames:
                cop_num = np.zeros((n_frames, 3), dtype=float)
                cop_den = np.zeros(n_frames, dtype=float)
                has_exact_cop = (
                    cop_h is not None
                    and cop_h.shape[0] >= n_frames
                    and cop_h.shape[1] == ch.shape[1]
                )
                for cp_idx, fname in relevant_cps:
                    if cp_idx < ch.shape[1]:
                        f_cp = ch[:n_frames, cp_idx, 2]
                        foot_forces[fname] = foot_forces.get(fname, np.zeros(n_frames)) + f_cp
                        if has_exact_cop:
                            c_pts = cop_h[:n_frames, cp_idx, :]
                            valid_c = (f_cp > 1e-6) & np.all(np.isfinite(c_pts), axis=1)
                            cop_num[valid_c] += f_cp[valid_c, None] * c_pts[valid_c]
                            cop_den[valid_c] += f_cp[valid_c]
                if has_exact_cop and np.any(cop_den > 1e-6):
                    cop_3d_m = np.full((n_frames, 3), np.nan, dtype=float)
                    v_mask = cop_den > 1e-6
                    cop_3d_m[v_mask] = cop_num[v_mask] / cop_den[v_mask, None]

        # Identify active actuation mode in this dynamic solve
        active_mots = [
            m for m in getattr(app, 'motions_list', [])
            if getattr(m, 'enabled', True)
            and getattr(m.joint, 'enabled', True)
            and m.joint.body_i.enabled
            and m.joint.body_j.enabled
        ]
        if active_mots:
            n_servo = sum(1 for m in active_mots if getattr(m, 'is_pd_servo', False))
            if n_servo == len(active_mots):
                src_lbl = "Last Dynamic Solve — PD Servo"
            elif n_servo == 0:
                src_lbl = "Last Dynamic Solve — Kinematic"
            else:
                src_lbl = "Last Dynamic Solve — Mixed Kin/PD"
        else:
            src_lbl = "Last Dynamic Solve"

        return cls.compute_from_body_histories(
            source_label=src_lbl,
            times=times,
            moving_bodies=moving_bodies,
            pos_hist=pos_hist,
            rot_hist=rot_hist,
            vel_hist=vel_hist,
            omega_loc_hist=omega_loc_hist,
            support_feet_bodies=support_feet_bodies,
            gravity_vec=gravity_vec,
            floor_h0_m=floor_h0_m,
            support_mode_desc=support_mode_desc,
            foot_normal_forces_N=foot_forces,
            cop_3d_m=cop_3d_m,
        )

    @classmethod
    def analyze_from_trajectory_preview(
        cls,
        app,
        chain: KinematicChain,
        traj_result: TrajectoryResult,
        support_feet_names: list[str],
        floor_h0_m: float,
        support_mode_desc: str = "Kinematic Preview",
    ) -> ZMPStabilityResult:
        """Evaluates instant Pre-Solve Whole-Body CoM & ZMP Stability directly from `traj_result`."""
        if chain is None or traj_result is None or len(traj_result.times) < 2:
            raise ValueError("Please solve a Tab 2 Trajectory first to evaluate Kinematic Preview ZMP.")

        gravity_vec = cls.detect_gravity_vector(app)
        moving_bodies, pos_hist, rot_hist, vel_hist, omega_loc_hist = (
            chain.simulate_kinematic_body_histories(traj_result)
        )
        support_feet_bodies = [
            app.physics_bodies[name] for name in support_feet_names
            if name in app.physics_bodies and not app.physics_bodies[name].is_ground
        ]
        return cls.compute_from_body_histories(
            source_label="Tab 2 Kinematic Preview",
            times=traj_result.times,
            moving_bodies=moving_bodies,
            pos_hist=pos_hist,
            rot_hist=rot_hist,
            vel_hist=vel_hist,
            omega_loc_hist=omega_loc_hist,
            support_feet_bodies=support_feet_bodies,
            gravity_vec=gravity_vec,
            floor_h0_m=floor_h0_m,
            support_mode_desc=support_mode_desc,
            foot_normal_forces_N=None,
        )


# =============================================================================
#  UNIVERSAL ROBOTICS & INVERSE KINEMATICS UI (Step 1 & Step 2)
# =============================================================================

class _SceneRFComboBox(QComboBox):
    """ComboBox that refreshes its Reference Frame list right before opening its popup."""
    def __init__(self, refresh_callback=None, parent=None):
        super().__init__(parent)
        self._refresh_callback = refresh_callback

    def showPopup(self):
        if self._refresh_callback is not None:
            self._refresh_callback()
        super().showPopup()


class RoboticsWindow(QDialog):
    """
    Universal Robotics & Inverse Kinematics Workbench for SimPhant.
    Tab 1 provides:
      - Automatic serial-chain discovery between any Base Body and End-Effector Body
      - Whole-chain Joint Table with editable Stroke & Effort limits and interactive FK sliders
      - 6-DOF / 3-DOF / 5-DOF Damped Least-Squares IK solver with live 3D viewport preview
    """
    SLIDER_STEPS = 1000
    MIN_RENDER_INTERVAL_S = 0.008  # ~120 FPS synchronous budget (avoids deferring 7ms frames to WM_TIMER)

    def __init__(self, app, parent=None):
        super().__init__(parent or app)
        self.app = app
        self._uia_shield = install_win_uia_shield()
        self.chain: KinematicChain | None = None
        self._updating_ui = False
        self._row_widgets = []
        self._has_saturated_highlights = False
        self._is_docked = False
        self._dock_widget: QDockWidget | None = None
        self._disposing: bool = False
        self._gc_paused_for_drag = False
        self._plotter_timer_was_active = False

        # Step 3: Trajectory Planner & Preview state
        self._waypoints: list[TrajectoryWaypoint] = []
        self._wp_row_widgets: list[dict] = []
        self.last_trajectory: TrajectoryResult | None = None
        self._traj_preview_actors: list = []
        self._traj_play_idx: int = 0
        self._preview_co_q: np.ndarray | None = None

        # Step 4: Whole-Body CoM & ZMP Stability Analyzer state
        self.last_zmp_result: ZMPStabilityResult | None = None
        self._zmp_3d_static_actors: list = []
        self._zmp_com_actor = None
        self._zmp_marker_actor = None
        self._zmp_plumb_poly = None
        self._zmp_plumb_actor = None
        self._zmp_dyn_poly_actor = None
        self._zmp_last_poly_pts = None
        self._zmp_current_idx: int = 0
        self._zmp_summary_state: str = "info"
        self._zmp_preflight_state: str = "info"
        self._zmp_floor_user_edited: bool = False

        # Theme-aware semantic state trackers
        self._theme_refresh_pending = False
        self._chain_summary_state = "info"
        self._perf_stats_state = "ok"
        self._effort_summary_state = "info"

        # Performance telemetry trackers
        self._last_render_time = 0.0
        self._prev_frame_wall_time = 0.0
        self._first_pending_event_time = 0.0
        self._pending_event_count = 0
        self._perf_frame_counter = 0
        self._debugger_active = self._detect_debugger()

        self._fk_coalesce_timer = QTimer(self)
        self._fk_coalesce_timer.setTimerType(Qt.TimerType.PreciseTimer)
        self._fk_coalesce_timer.setSingleShot(True)
        self._fk_coalesce_timer.timeout.connect(self._flush_coalesced_fk)

        self._ik_coalesce_timer = QTimer(self)
        self._ik_coalesce_timer.setTimerType(Qt.TimerType.PreciseTimer)
        self._ik_coalesce_timer.setSingleShot(True)
        self._ik_coalesce_timer.timeout.connect(self._flush_coalesced_live_ik)

        self._traj_play_timer = QTimer(self)
        self._traj_play_timer.setTimerType(Qt.TimerType.PreciseTimer)
        self._traj_play_timer.timeout.connect(self._on_traj_play_tick)

        self.setWindowTitle("SimPhant — Robotics & Inverse Kinematics Workbench")
        self.resize(1120, 740)
        self.setWindowFlags(
            Qt.WindowType.Window
            | Qt.WindowType.WindowMinimizeButtonHint
            | Qt.WindowType.WindowMaximizeButtonHint
            | Qt.WindowType.WindowCloseButtonHint
        )

        self._pause_plotter_background_timer()

        self._build_ui()
        self._install_theme_change_hooks()
        self.apply_theme_colors()
        if getattr(self.app, "robotics_project_state", None):
            self.import_project_state(self.app.robotics_project_state)
        else:
            self.populate_scene_selectors(preserve_previous=False)
            self.rebuild_chain(auto_quiet=True)

    def _pause_plotter_background_timer(self):
        plotter = getattr(self.app, "plotter", None)
        rt = getattr(plotter, "render_timer", None) if plotter is not None else None
        if rt is not None and rt.isActive():
            self._plotter_timer_was_active = True
            rt.stop()

    def _restore_plotter_background_timer(self):
        if self._plotter_timer_was_active:
            plotter = getattr(self.app, "plotter", None)
            rt = getattr(plotter, "render_timer", None) if plotter is not None else None
            if rt is not None and not rt.isActive():
                rt.start()
            self._plotter_timer_was_active = False

    def _resume_gc_if_paused(self):
        if self._gc_paused_for_drag:
            gc.enable()
            self._gc_paused_for_drag = False

    @staticmethod
    def _detect_debugger() -> bool:
        if sys.gettrace() is not None:
            return True
        if hasattr(sys, "monitoring"):
            try:
                for tool_id in range(6):
                    if sys.monitoring.get_tool(tool_id) is not None:
                        return True
            except Exception:
                pass
        return False

    # ------------------------------------------------------------------
    # UI Construction
    # ------------------------------------------------------------------
    def _build_ui(self):
        self._dialog_root_layout = QVBoxLayout(self)
        self._dialog_root_layout.setContentsMargins(0, 0, 0, 0)

        self._content_widget = QWidget(self)
        self._dialog_root_layout.addWidget(self._content_widget)

        main_layout = QVBoxLayout(self._content_widget)
        main_layout.setContentsMargins(10, 10, 10, 8)
        main_layout.setSpacing(8)

        # --- Top Bar: Kinematic Chain Selection ---
        chain_group = QGroupBox("Kinematic Chain Definition")
        chain_layout = QGridLayout(chain_group)
        chain_layout.setContentsMargins(10, 6, 10, 6)
        chain_layout.setHorizontalSpacing(8)
        chain_layout.setVerticalSpacing(5)

        chain_layout.addWidget(QLabel("Base Body:"), 0, 0)
        self.cmbBaseBody = QComboBox()
        self.cmbBaseBody.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.cmbBaseBody.setMinimumContentsLength(8)
        self.cmbBaseBody.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.cmbBaseBody.setToolTip("Select the fixed root/base body of the kinematic chain (stays stationary during posing).")
        chain_layout.addWidget(self.cmbBaseBody, 0, 1)

        chain_layout.addWidget(QLabel("End-Effector:"), 0, 2)
        self.cmbEEBody = QComboBox()
        self.cmbEEBody.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.cmbEEBody.setMinimumContentsLength(8)
        self.cmbEEBody.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.cmbEEBody.setToolTip("Select the tip/end-effector body at the end of the kinematic chain to control.")
        chain_layout.addWidget(self.cmbEEBody, 0, 3)

        chain_layout.addWidget(QLabel("TCP Frame:"), 0, 4)
        self.cmbTCPRF = QComboBox()
        self.cmbTCPRF.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.cmbTCPRF.setMinimumContentsLength(8)
        self.cmbTCPRF.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.cmbTCPRF.setToolTip("Select the Tool Center Point (TCP) Reference Frame to track and solve IK for, or use the End-Effector CoG.")
        chain_layout.addWidget(self.cmbTCPRF, 0, 5)

        self.btnRebuildChain = QPushButton("Rebuild Chain")
        self.btnRebuildChain.setStyleSheet("font-weight: bold; padding: 4px 8px;")
        self.btnRebuildChain.setToolTip("Re-scan scene bodies, joints, and Reference Frames to rebuild the active kinematic chain.")
        chain_layout.addWidget(self.btnRebuildChain, 0, 6)

        self.btnToggleDock = QPushButton("Dock Left")
        self.btnToggleDock.setToolTip("Dock the Robotics Workbench on the left side of the main SimPhant window or pop it out as a floating window.")
        self.btnToggleDock.setStyleSheet("padding: 4px 8px;")
        chain_layout.addWidget(self.btnToggleDock, 0, 7)

        chain_layout.setColumnStretch(1, 1)
        chain_layout.setColumnStretch(3, 1)
        chain_layout.setColumnStretch(5, 1)

        chain_layout.addWidget(QLabel("Pinned Co-Support:"), 1, 0)
        self.cmbCoSupportBody = QComboBox()
        self.cmbCoSupportBody.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.cmbCoSupportBody.setMinimumContentsLength(8)
        self.cmbCoSupportBody.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.cmbCoSupportBody.setToolTip(
            "Optional second stationary support body (e.g. 'right_ankle_roll_link' when Base Body is 'left_ankle_roll_link'). "
            "Automatically solves closed-loop IK & exports JointMotions for BOTH legs simultaneously!"
        )
        chain_layout.addWidget(self.cmbCoSupportBody, 1, 1, 1, 3)

        self.lblCoSupportHint = QLabel(
            "(Optional 2nd grounded foot for simultaneous dual-leg IK, Trajectory && ZMP)"
        )
        self.lblCoSupportHint.setWordWrap(True)
        chain_layout.addWidget(self.lblCoSupportHint, 1, 4, 1, 4)

        self.lblChainSummary = QLabel("No active kinematic chain.")
        self.lblChainSummary.setWordWrap(True)
        self.lblChainSummary.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Minimum)
        chain_layout.addWidget(self.lblChainSummary, 2, 0, 1, 8)

        main_layout.addWidget(chain_group)

        # --- Central TabWidget (Tab 1: FK & IK | Tab 2: Trajectory | Tab 3: CoM & ZMP Stability) ---
        self.tabs = QTabWidget()
        self.tabFkIk = QWidget()
        self.tabTrajectory = QWidget()
        self.tabZmp = QWidget()
        self.tabs.addTab(self.tabFkIk, "1. Chain, Joint Limits, FK && IK")
        self.tabs.addTab(self.tabTrajectory, "2. Trajectory Planner && Motions")
        self.tabs.addTab(self.tabZmp, "3. CoM && ZMP Stability")
        main_layout.addWidget(self.tabs, stretch=1)

        self._build_tab_fk_ik()
        self._build_tab_trajectory()
        self._build_tab_zmp()

        # --- Bottom Performance Status Line ---
        perf_bar = QHBoxLayout()
        perf_bar.setContentsMargins(2, 0, 2, 0)
        perf_bar.setSpacing(8)

        dbg_flag = "YES (F5 Debugger)" if self._debugger_active else "No"
        self.lblPerfStats = QLabel(
            f"Perf [Debugger: {dbg_flag}] — Move any slider or solve IK to view live FPS and FK / VTK / OpenGL timings."
        )
        self.lblPerfStats.setWordWrap(True)
        self.lblPerfStats.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
        perf_bar.addWidget(self.lblPerfStats, stretch=1)

        main_layout.addLayout(perf_bar)

        # --- Wire top-level signals ---
        self.cmbBaseBody.currentIndexChanged.connect(self._on_chain_selector_changed)
        self.cmbEEBody.currentIndexChanged.connect(self._on_ee_body_changed)
        self.cmbTCPRF.currentIndexChanged.connect(self._on_chain_selector_changed)
        self.cmbCoSupportBody.currentIndexChanged.connect(self._on_chain_selector_changed)
        self.btnRebuildChain.clicked.connect(lambda: self.rebuild_chain(auto_quiet=False))
        self.btnToggleDock.clicked.connect(self.toggle_dock_mode)

    def _build_tab_fk_ik(self):
        tab_layout = QVBoxLayout(self.tabFkIk)
        tab_layout.setContentsMargins(6, 6, 6, 6)

        splitter = QSplitter(Qt.Orientation.Vertical)
        tab_layout.addWidget(splitter, stretch=1)

        # ==============================================================
        # TOP PANE: Active Chain Joint Table (Limits + FK Sliders + Servo Gains)
        # ==============================================================
        joint_group = QGroupBox("Active Chain Joints — Stroke Limits, FK Sliders, Effort Ratings && PD Servo Gains")
        jg_layout = QVBoxLayout(joint_group)

        toolbar_layout = QHBoxLayout()
        toolbar_layout.setSpacing(6)
        self.btnEnableAllLimits = QPushButton("Check All Limits")
        self.btnEnableAllLimits.setToolTip("Enable stroke limits ('Limit On') for all joints in the active chain.")
        self.btnDisableAllLimits = QPushButton("Uncheck All Limits")
        self.btnDisableAllLimits.setToolTip("Disable stroke limits ('Limit On') for all joints in the active chain.")
        toolbar_layout.addWidget(self.btnEnableAllLimits)
        toolbar_layout.addWidget(self.btnDisableAllLimits)

        toolbar_layout.addSpacing(8)
        toolbar_layout.addWidget(QLabel("PD Gains:"))
        self.cmbServoBandwidth = QComboBox()
        self.cmbServoBandwidth.addItem("Soft (3 Hz)", 3.0)
        self.cmbServoBandwidth.addItem("Medium (6 Hz)", 6.0)
        self.cmbServoBandwidth.addItem("Stiff (10 Hz)", 10.0)
        self.cmbServoBandwidth.setCurrentIndex(1)
        self.cmbServoBandwidth.setToolTip(
            "Select closed-loop servo natural frequency preset used by 'Auto-Tune PD Gains'."
        )
        toolbar_layout.addWidget(self.cmbServoBandwidth)

        self.btnAutoTunePD = QPushButton("Auto-Tune PD Gains")
        self.btnAutoTunePD.setStyleSheet("font-weight: bold;")
        self.btnAutoTunePD.setToolTip(
            "Automatically compute inertia- and effort-matched critically damped PD Servo gains (Kp, Kd) "
            "for all joints of the robot (including any Pinned Co-Support leg and upper-body joints)."
        )
        toolbar_layout.addWidget(self.btnAutoTunePD)

        toolbar_layout.addStretch(1)
        self.btnZeroJoints = QPushButton("Zero All (q = 0)")
        self.btnZeroJoints.setToolTip("Set all joint coordinates in the active chain to zero (clamped to active stroke limits).")
        self.btnResetInitialPose = QPushButton("Reset to Initial Pose")
        self.btnResetInitialPose.setToolTip("Restore all bodies and Reference Frames to the initial pose captured when the chain was built.")
        toolbar_layout.addWidget(self.btnZeroJoints)
        toolbar_layout.addWidget(self.btnResetInitialPose)
        jg_layout.addLayout(toolbar_layout)

        self.tblJoints = QTableWidget(0, 12)
        self.tblJoints.setWordWrap(True)
        self.tblJoints.setHorizontalHeaderLabels([
            "#",
            "Joint\nName",
            "Child\nBody",
            "Type",
            "Limit\nOn",
            "Min\n(deg/mm)",
            "Max\n(deg/mm)",
            "Current q\n(deg/mm)",
            "Interactive\nPose Slider",
            "Max Effort\n(Nm / N)",
            "Servo Kp\n(Nm/rad | N/m)",
            "Servo Kd\n(Nms/rad | Ns/m)",
        ])
        header = self.tblJoints.horizontalHeader()
        header.setDefaultAlignment(Qt.AlignmentFlag.AlignCenter)
        header.setFixedHeight(42)
        for col in (0, 1, 2, 3, 4, 5, 6, 7, 9, 10, 11):
            header.setSectionResizeMode(col, QHeaderView.ResizeMode.ResizeToContents)
        header.setSectionResizeMode(8, QHeaderView.ResizeMode.Stretch)
        self.tblJoints.verticalHeader().setVisible(False)
        self.tblJoints.setAlternatingRowColors(True)
        jg_layout.addWidget(self.tblJoints, stretch=1)

        splitter.addWidget(joint_group)

        # ==============================================================
        # BOTTOM PANE: TCP Pose Readout & Inverse Kinematics Solver
        # ==============================================================
        ik_container = QWidget()
        ik_outer = QHBoxLayout(ik_container)
        ik_outer.setContentsMargins(0, 0, 0, 0)
        ik_outer.setSpacing(10)

        # --- Left Box: Current TCP Pose + Target Pose Inputs ---
        pose_group = QGroupBox("End-Effector / TCP Pose && IK Target Coordinates")
        pose_grid = QGridLayout(pose_group)
        pose_grid.setHorizontalSpacing(8)
        pose_grid.setVerticalSpacing(6)

        # Headers
        self.lblCurrPoseHdr = QLabel("Current TCP Pose")
        self.lblTargPoseHdr = QLabel("IK Target Pose")
        pose_grid.addWidget(self.lblCurrPoseHdr, 0, 1, 1, 2)
        pose_grid.addWidget(self.lblTargPoseHdr, 0, 3, 1, 2)

        self.lblCurrX = QLabel("0.000")
        self.lblCurrY = QLabel("0.000")
        self.lblCurrZ = QLabel("0.000")
        self.lblCurrRoll = QLabel("0.000")
        self.lblCurrPitch = QLabel("0.000")
        self.lblCurrYaw = QLabel("0.000")
        for lbl in (self.lblCurrX, self.lblCurrY, self.lblCurrZ,
                    self.lblCurrRoll, self.lblCurrPitch, self.lblCurrYaw):
            lbl.setFrameStyle(QFrame.Shape.Panel | QFrame.Shadow.Sunken)
            lbl.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            lbl.setMinimumWidth(85)
            lbl.setStyleSheet(
                "background-color: #f4f6f9; color: #111111; font-weight: bold; "
                "padding: 2px 5px; font-family: Consolas, monospace;"
            )

        self.dsbTargetX = self._make_coord_spinbox(-100000.0, 100000.0, 10.0, " mm")
        self.dsbTargetX.setToolTip("Desired global X coordinate of the TCP (mm).")
        self.dsbTargetY = self._make_coord_spinbox(-100000.0, 100000.0, 10.0, " mm")
        self.dsbTargetY.setToolTip("Desired global Y coordinate of the TCP (mm).")
        self.dsbTargetZ = self._make_coord_spinbox(-100000.0, 100000.0, 10.0, " mm")
        self.dsbTargetZ.setToolTip("Desired global Z coordinate of the TCP (mm).")
        self.dsbTargetRoll = self._make_coord_spinbox(-360.0, 360.0, 5.0, " °")
        self.dsbTargetRoll.setToolTip("Desired global Roll angle around X axis (degrees).")
        self.dsbTargetPitch = self._make_coord_spinbox(-360.0, 360.0, 5.0, " °")
        self.dsbTargetPitch.setToolTip("Desired global Pitch angle around Y axis (degrees).")
        self.dsbTargetYaw = self._make_coord_spinbox(-360.0, 360.0, 5.0, " °")
        self.dsbTargetYaw.setToolTip("Desired global Yaw angle around Z axis (degrees).")

        rows_spec = [
            ("X Position (mm):", self.lblCurrX, self.dsbTargetX),
            ("Y Position (mm):", self.lblCurrY, self.dsbTargetY),
            ("Z Position (mm):", self.lblCurrZ, self.dsbTargetZ),
            ("Roll — X Angle (deg):", self.lblCurrRoll, self.dsbTargetRoll),
            ("Pitch — Y Angle (deg):", self.lblCurrPitch, self.dsbTargetPitch),
            ("Yaw — Z Angle (deg):", self.lblCurrYaw, self.dsbTargetYaw),
        ]
        for row_idx, (title, curr_w, targ_w) in enumerate(rows_spec, start=1):
            pose_grid.addWidget(QLabel(title), row_idx, 0)
            pose_grid.addWidget(curr_w, row_idx, 1, 1, 2)
            pose_grid.addWidget(targ_w, row_idx, 3, 1, 2)

        btn_row = QHBoxLayout()
        self.btnCopyCurrToTarget = QPushButton("Copy Current TCP → Target")
        self.btnCopyCurrToTarget.setToolTip("Copy the current 3D TCP position and orientation into the IK Target Pose fields.")
        self.btnCreateTargetRF = QPushButton("Create Visual Target RF at Target Pose")
        self.btnCreateTargetRF.setToolTip("Create a visible 3D Reference Frame in the viewport at the current IK Target Pose coordinates.")
        btn_row.addWidget(self.btnCopyCurrToTarget)
        btn_row.addWidget(self.btnCreateTargetRF)
        pose_grid.addLayout(btn_row, 7, 0, 1, 5)

        rf_pick_row = QHBoxLayout()
        rf_pick_row.addWidget(QLabel("Load Target from RFrame:"))
        self.cmbTargetRF = _SceneRFComboBox(refresh_callback=self.refresh_rframe_selectors)
        self.cmbTargetRF.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.cmbTargetRF.setMinimumContentsLength(8)
        self.cmbTargetRF.setToolTip(
            "Select an existing Reference Frame in the scene (or click any RF in the Model Tree / 3D Viewport) "
            "to copy its 3D pose into the IK target."
        )
        rf_pick_row.addWidget(self.cmbTargetRF, stretch=1)
        self.btnLoadTargetFromRF = QPushButton("Load RF Pose")
        self.btnLoadTargetFromRF.setToolTip("Copy the 3D position and orientation of the selected Reference Frame into the IK Target Pose fields.")
        rf_pick_row.addWidget(self.btnLoadTargetFromRF)
        pose_grid.addLayout(rf_pick_row, 8, 0, 1, 5)

        ik_outer.addWidget(pose_group, stretch=3)

        # --- Right Box: IK Solver Settings & Execution ---
        solver_group = QGroupBox("Inverse Kinematics (IK) Solver Controls")
        solver_layout = QVBoxLayout(solver_group)

        settings_grid = QGridLayout()
        settings_grid.addWidget(QLabel("IK Task Mode:"), 0, 0)
        self.cmbIKMode = QComboBox()
        self.cmbIKMode.addItem("6D Full Pose (Position X,Y,Z + Orientation)", "6D")
        self.cmbIKMode.addItem("3D Position Only (X, Y, Z — Free Orientation)", "PositionOnly")
        self.cmbIKMode.addItem("5D Position + Tool Z-Axis Alignment", "PositionPlusAxis")
        self.cmbIKMode.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.cmbIKMode.setMinimumContentsLength(14)
        self.cmbIKMode.setToolTip("Choose which TCP coordinates IK solves for: 6D full pose, 3D position only, or 5D position + Z-axis alignment.")
        settings_grid.addWidget(self.cmbIKMode, 0, 1, 1, 3)

        settings_grid.addWidget(QLabel("Pos Tolerance:"), 1, 0)
        self.dsbPosTol = QDoubleSpinBox()
        self.dsbPosTol.setDecimals(3)
        self.dsbPosTol.setRange(0.001, 100.0)
        self.dsbPosTol.setValue(0.100)
        self.dsbPosTol.setSuffix(" mm")
        self.dsbPosTol.setToolTip("Maximum allowed TCP position error (mm) for IK convergence.")
        settings_grid.addWidget(self.dsbPosTol, 1, 1)

        settings_grid.addWidget(QLabel("Rot Tolerance:"), 1, 2)
        self.dsbRotTol = QDoubleSpinBox()
        self.dsbRotTol.setDecimals(3)
        self.dsbRotTol.setRange(0.001, 45.0)
        self.dsbRotTol.setValue(0.100)
        self.dsbRotTol.setSuffix(" °")
        self.dsbRotTol.setToolTip("Maximum allowed TCP orientation error (degrees) for IK convergence.")
        settings_grid.addWidget(self.dsbRotTol, 1, 3)

        settings_grid.addWidget(QLabel("Max Iterations:"), 2, 0)
        self.spnMaxIters = QSpinBox()
        self.spnMaxIters.setRange(10, 2000)
        self.spnMaxIters.setValue(150)
        self.spnMaxIters.setToolTip("Maximum number of Damped Least-Squares iterations per IK solve.")
        settings_grid.addWidget(self.spnMaxIters, 2, 1)

        settings_grid.addWidget(QLabel("DLS Damping (λ):"), 2, 2)
        self.dsbDamping = QDoubleSpinBox()
        self.dsbDamping.setDecimals(4)
        self.dsbDamping.setRange(0.0001, 2.0)
        self.dsbDamping.setSingleStep(0.01)
        self.dsbDamping.setValue(0.0500)
        self.dsbDamping.setToolTip("Singularity damping factor λ for smooth, stable steps near workspace boundaries.")
        settings_grid.addWidget(self.dsbDamping, 2, 3)

        solver_layout.addLayout(settings_grid)

        self.chkLiveIK = QCheckBox("Live Interactive IK (auto-solve on Target edit)")
        self.chkLiveIK.setToolTip("Automatically solve IK and move the 3D robot whenever any IK Target Pose coordinate is edited.")
        solver_layout.addWidget(self.chkLiveIK)

        self.btnSolveIK = QPushButton("Solve IK && Apply Pose to Robot")
        self.btnSolveIK.setToolTip("Solve Inverse Kinematics for the specified Target Pose and apply the resulting joint angles to the 3D robot.")
        self.btnSolveIK.setMinimumHeight(38)
        self.btnSolveIK.setStyleSheet(
            "QPushButton { background-color: #1f6feb; color: white; font-weight: bold; font-size: 13px; border-radius: 4px; }"
            "QPushButton:hover { background-color: #1158c7; }"
        )
        solver_layout.addWidget(self.btnSolveIK)

        self.lblIKStatus = QLabel("Ready. Adjust FK sliders or set a Target Pose and click 'Solve IK'.")
        self.lblIKStatus.setWordWrap(True)
        self.lblIKStatus.setFrameStyle(QFrame.Shape.Panel | QFrame.Shadow.Sunken)
        self.lblIKStatus.setStyleSheet("background-color: #f8f9fa; color: #111111; padding: 6px; font-weight: bold;")
        solver_layout.addWidget(self.lblIKStatus)
        solver_layout.addStretch(1)

        ik_outer.addWidget(solver_group, stretch=2)
        splitter.addWidget(ik_container)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 2)

        # --- Wire Tab 1 Signals ---
        self.btnEnableAllLimits.clicked.connect(lambda: self._set_all_joint_limits_enabled(True))
        self.btnDisableAllLimits.clicked.connect(lambda: self._set_all_joint_limits_enabled(False))
        self.btnAutoTunePD.clicked.connect(self.auto_tune_pd_gains_from_ui)
        self.btnZeroJoints.clicked.connect(self.zero_all_joints)
        self.btnResetInitialPose.clicked.connect(self.reset_to_initial_pose)

        self.btnCopyCurrToTarget.clicked.connect(self.copy_current_tcp_to_target)
        self.btnCreateTargetRF.clicked.connect(self.create_visual_target_rf)
        self.btnLoadTargetFromRF.clicked.connect(self.load_target_from_selected_rf)
        self.cmbTargetRF.activated.connect(self._on_target_rf_combo_activated)
        self.btnSolveIK.clicked.connect(self.solve_and_apply_ik)
        self.cmbIKMode.currentIndexChanged.connect(self._on_ik_mode_changed)

        for spn in (self.dsbTargetX, self.dsbTargetY, self.dsbTargetZ,
                    self.dsbTargetRoll, self.dsbTargetPitch, self.dsbTargetYaw):
            spn.valueChanged.connect(self._on_target_spinbox_changed)

    def _build_tab_trajectory(self):
        tab_layout = QVBoxLayout(self.tabTrajectory)
        tab_layout.setContentsMargins(6, 6, 6, 6)

        v_splitter = QSplitter(Qt.Orientation.Vertical)
        tab_layout.addWidget(v_splitter, stretch=1)

        # ==============================================================
        # TOP PANE: Waypoint Sequence Table
        # ==============================================================
        wp_group = QGroupBox("Cartesian / Joint Waypoint Sequence (Ordered by Time t)")
        wp_layout = QVBoxLayout(wp_group)

        wp_bar = QHBoxLayout()
        wp_bar.setSpacing(6)
        self.btnAddCurrPoseWp = QPushButton("+ Add Current Pose")
        self.btnAddCurrPoseWp.setStyleSheet("font-weight: bold; padding: 3px 8px;")
        self.btnAddCurrPoseWp.setToolTip(
            "Append a new waypoint using the robot's current 3D TCP pose in the viewport."
        )
        wp_bar.addWidget(self.btnAddCurrPoseWp)

        self.cmbWpSourceRF = _SceneRFComboBox(refresh_callback=self.refresh_rframe_selectors)
        self.cmbWpSourceRF.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.cmbWpSourceRF.setMinimumContentsLength(8)
        self.cmbWpSourceRF.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.cmbWpSourceRF.setToolTip(
            "Select a scene Reference Frame (or click any RF in the Model Tree / 3D Viewport) "
            "to append as a trajectory waypoint."
        )
        wp_bar.addWidget(self.cmbWpSourceRF, stretch=1)

        self.btnAddRFrameWp = QPushButton("+ Add RF")
        self.btnAddRFrameWp.setToolTip(
            "Append a new waypoint at the selected Reference Frame's 3D position and orientation."
        )
        wp_bar.addWidget(self.btnAddRFrameWp)

        self.btnPreviewSelectedWp = QPushButton("Jump To")
        self.btnPreviewSelectedWp.setToolTip(
            "Solve IK for the selected waypoint row and move the 3D robot to preview that waypoint."
        )
        wp_bar.addWidget(self.btnPreviewSelectedWp)

        self.btnMoveWpUp = QPushButton("↑")
        self.btnMoveWpUp.setFixedWidth(28)
        self.btnMoveWpUp.setToolTip("Move the selected waypoint earlier in the sequence (swapping timestamps).")
        self.btnMoveWpDown = QPushButton("↓")
        self.btnMoveWpDown.setFixedWidth(28)
        self.btnMoveWpDown.setToolTip("Move the selected waypoint later in the sequence (swapping timestamps).")
        self.btnDeleteWp = QPushButton("Delete")
        self.btnDeleteWp.setToolTip("Remove the currently selected waypoint row from the table.")
        self.btnClearWps = QPushButton("Clear")
        self.btnClearWps.setToolTip("Clear all waypoints and remove any 3D trajectory preview path.")

        wp_bar.addWidget(self.btnMoveWpUp)
        wp_bar.addWidget(self.btnMoveWpDown)
        wp_bar.addWidget(self.btnDeleteWp)
        wp_bar.addWidget(self.btnClearWps)

        self.chkShow3DPath = QCheckBox("Show 3D Path")
        self.chkShow3DPath.setChecked(True)
        self.chkShow3DPath.setToolTip(
            "Display the planned 3D TCP trajectory curve and waypoint spheres in the SimPhant viewport."
        )
        wp_bar.addWidget(self.chkShow3DPath)
        wp_layout.addLayout(wp_bar)

        self.tblWaypoints = QTableWidget(0, 10)
        self.tblWaypoints.setHorizontalHeaderLabels([
            "#", "Time t (s)", "Segment Type",
            "X (mm)", "Y (mm)", "Z (mm)",
            "Roll (°)", "Pitch (°)", "Yaw (°)", "IK Status"
        ])
        self.tblWaypoints.verticalHeader().setVisible(False)
        self.tblWaypoints.setAlternatingRowColors(True)
        self.tblWaypoints.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.tblWaypoints.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        wp_hdr = self.tblWaypoints.horizontalHeader()
        for col in range(9):
            wp_hdr.setSectionResizeMode(col, QHeaderView.ResizeMode.ResizeToContents)
        wp_hdr.setSectionResizeMode(9, QHeaderView.ResizeMode.Stretch)
        wp_layout.addWidget(self.tblWaypoints, stretch=1)

        v_splitter.addWidget(wp_group)

        # ==============================================================
        # BOTTOM PANE: Left = Planner/Preview/Export | Right = Plot & Effort Check
        # ==============================================================
        bottom_widget = QWidget()
        bottom_h_layout = QHBoxLayout(bottom_widget)
        bottom_h_layout.setContentsMargins(0, 0, 0, 0)
        bottom_h_layout.setSpacing(10)

        # --- Left Group: Trajectory Solver, Scrubber & Motion Export ---
        ctrl_group = QGroupBox("Trajectory Generation, Preview && Export to SimPhant")
        ctrl_layout = QVBoxLayout(ctrl_group)

        cfg_grid = QGridLayout()
        cfg_grid.addWidget(QLabel("Timing Profile:"), 0, 0)
        self.cmbTimingMode = QComboBox()
        self.cmbTimingMode.addItem("Quintic Rest-to-Rest (Smooth Stop at Each Waypoint)", "quintic_stop")
        self.cmbTimingMode.addItem("Continuous C² Spline (Pass Through Waypoints)", "smooth_spline")
        self.cmbTimingMode.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.cmbTimingMode.setMinimumContentsLength(14)
        self.cmbTimingMode.setToolTip(
            "Choose whether the robot comes to a smooth C² stop at each waypoint or cruises continuously through interior waypoints."
        )
        cfg_grid.addWidget(self.cmbTimingMode, 0, 1, 1, 3)

        cfg_grid.addWidget(QLabel("Sample Rate:"), 1, 0)
        self.spnSampleRateHz = QSpinBox()
        self.spnSampleRateHz.setRange(20, 1000)
        self.spnSampleRateHz.setSingleStep(25)
        self.spnSampleRateHz.setValue(100)
        self.spnSampleRateHz.setSuffix(" Hz")
        self.spnSampleRateHz.setToolTip(
            "Number of IK trajectory samples per second written into the exported spline CSV files."
        )
        cfg_grid.addWidget(self.spnSampleRateHz, 1, 1)

        self.lblIkHint = QLabel("(Uses IK Mode && Limits from Tab 1)")
        cfg_grid.addWidget(self.lblIkHint, 1, 2, 1, 2)
        ctrl_layout.addLayout(cfg_grid)

        self.btnSolveTrajectory = QPushButton("1. Solve Trajectory IK && Preview 3D Path")
        self.btnSolveTrajectory.setMinimumHeight(34)
        self.btnSolveTrajectory.setStyleSheet(
            "QPushButton { background-color: #1f6feb; color: white; font-weight: bold; font-size: 12px; border-radius: 4px; }"
            "QPushButton:hover { background-color: #1158c7; }"
        )
        self.btnSolveTrajectory.setToolTip(
            "Compute warm-started Inverse Kinematics across the entire timeline and draw the 3D TCP path."
        )
        ctrl_layout.addWidget(self.btnSolveTrajectory)

        # Preview Scrubber Row
        scrub_row = QHBoxLayout()
        self.btnPlayPreview = QPushButton("▶ Play Preview")
        self.btnPlayPreview.setEnabled(False)
        self.btnPlayPreview.setToolTip("Animate the solved kinematic trajectory directly in the 3D viewport.")
        scrub_row.addWidget(self.btnPlayPreview)

        self.sldPreviewTime = QSlider(Qt.Orientation.Horizontal)
        self.sldPreviewTime.setRange(0, 0)
        self.sldPreviewTime.setEnabled(False)
        self.sldPreviewTime.setToolTip("Scrub through the solved trajectory in time to inspect robot posture and clearance.")
        scrub_row.addWidget(self.sldPreviewTime, stretch=1)

        self.lblPreviewTime = QLabel("t = 0.000 / 0.000 s")
        scrub_row.addWidget(self.lblPreviewTime)
        ctrl_layout.addLayout(scrub_row)

        self.chkSyncSimTime = QCheckBox("Sync Main Simulation Time (T_end) to Trajectory")
        self.chkSyncSimTime.setChecked(True)
        self.chkSyncSimTime.setToolTip(
            "Automatically set SimPhant's Simulation Time field to match the last waypoint's timestamp when exporting."
        )
        ctrl_layout.addWidget(self.chkSyncSimTime)

        self.chkHoldUndrivenJoints = QCheckBox("Hold Undriven Robot Joints (q = 0)")
        self.chkHoldUndrivenJoints.setChecked(False)
        self.chkHoldUndrivenJoints.setToolTip(
            "For full-body / humanoid robots (e.g. Unitree G1), also create 0-displacement holding JointMotions "
            "on remaining undriven joints of the robot so upper-body / arm links hold posture instead of swinging limp under gravity."
        )
        ctrl_layout.addWidget(self.chkHoldUndrivenJoints)

        act_row = QHBoxLayout()
        act_row.setSpacing(6)
        act_row.addWidget(QLabel("Actuation Mode:"))
        self.cmbActuationMode = QComboBox()
        self.cmbActuationMode.addItem("Kinematic Lock (Exact Spline — Inverse Dynamics)", "kinematic")
        self.cmbActuationMode.addItem("Compliant PD Servo (Kp, Kd + Max Effort Limit)", "pd_servo")
        self.cmbActuationMode.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.cmbActuationMode.setMinimumContentsLength(16)
        self.cmbActuationMode.setToolTip(
            "Choose whether exported JointMotions drive the robot via stiff kinematic constraints (Inverse Dynamics) "
            "or realistic torque/force-limited PD Servo actuators using Tab 1's (Kp, Kd, Max Effort, Min/Max) ratings."
        )
        act_row.addWidget(self.cmbActuationMode, stretch=1)
        ctrl_layout.addLayout(act_row)

        self.btnExportMotions = QPushButton("2. Apply to Scene as JointMotions (Spline / PD Drivers)")
        self.btnExportMotions.setMinimumHeight(34)
        self.btnExportMotions.setEnabled(False)
        self.btnExportMotions.setToolTip(
            "Snap the robot to Waypoint 1 (t=0), write per-joint spline CSVs, and create/update JointMotion drivers in SimPhant."
        )
        ctrl_layout.addWidget(self.btnExportMotions)

        self.lblTrajStatus = QLabel(
            "Add at least 2 waypoints (e.g. pose robot → '+ Add Current Robot Pose'), then click '1. Solve Trajectory IK'."
        )
        self.lblTrajStatus.setWordWrap(True)
        self.lblTrajStatus.setFrameStyle(QFrame.Shape.Panel | QFrame.Shadow.Sunken)
        self.lblTrajStatus.setStyleSheet("background-color: #f8f9fa; color: #111111; padding: 6px; font-weight: bold;")
        ctrl_layout.addWidget(self.lblTrajStatus)
        ctrl_layout.addStretch(1)

        bottom_h_layout.addWidget(ctrl_group, stretch=2)

        # --- Right Group: Trajectory Plot & Post-Solve Actuator Effort Check ---
        plot_group = QGroupBox("Trajectory Curves && Inverse-Dynamics Actuator Effort Check")
        plot_layout = QVBoxLayout(plot_group)

        plot_bar = QHBoxLayout()
        plot_bar.addWidget(QLabel("Plot:"))
        self.cmbTrajPlotMode = QComboBox()
        self.cmbTrajPlotMode.addItem("Planned Joint Positions q(t) [deg / mm]", "pos")
        self.cmbTrajPlotMode.addItem("Planned Joint Velocities dq/dt [deg/s / mm/s]", "vel")
        self.cmbTrajPlotMode.addItem("Planned TCP Tracking Error [mm]", "err")
        self.cmbTrajPlotMode.addItem("Solved Actuator Effort τ(t) from Last MBSolver Run [Nm / N]", "effort")
        self.cmbTrajPlotMode.addItem("Solved Joint Tracking Error (q_des − q_actual) [deg / mm]", "servo_err")
        self.cmbTrajPlotMode.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.cmbTrajPlotMode.setMinimumContentsLength(14)
        self.cmbTrajPlotMode.setToolTip("Select which trajectory or dynamic actuator curve to display in the chart.")
        plot_bar.addWidget(self.cmbTrajPlotMode, stretch=1)

        self.btnCheckTorques = QPushButton("Check Peak Torques (Last Solve)")
        self.btnCheckTorques.setToolTip(
            "Extract required inverse-dynamics actuator torques/forces from the most recent MBSolver simulation "
            "and compare them against each joint's Max Effort rating."
        )
        plot_bar.addWidget(self.btnCheckTorques)
        plot_layout.addLayout(plot_bar)

        pg.setConfigOption('background', 'w')
        pg.setConfigOption('foreground', 'k')
        pg.setConfigOptions(antialias=True)
        self.plotTraj = pg.PlotWidget()
        self.plotTraj.showGrid(x=True, y=True, alpha=0.3)
        self.plotTraj.setLabel('bottom', "Time", units='s')
        self.plotTraj.setLabel('left', "Value")
        self.plotTrajLegend = self.plotTraj.addLegend(offset=(8, 8))
        plot_layout.addWidget(self.plotTraj, stretch=1)

        self.lblEffortSummary = QLabel(
            "Actuator Effort Check: Run SimPhant's 'Solve' after exporting JointMotions, then click 'Check Peak Torques'."
        )
        self.lblEffortSummary.setWordWrap(True)
        self.lblEffortSummary.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Minimum)
        plot_layout.addWidget(self.lblEffortSummary)

        bottom_h_layout.addWidget(plot_group, stretch=3)
        v_splitter.addWidget(bottom_widget)
        v_splitter.setStretchFactor(0, 2)
        v_splitter.setStretchFactor(1, 3)

        # --- Wire Tab 2 Signals ---
        self.btnAddCurrPoseWp.clicked.connect(self.add_waypoint_from_current_pose)
        self.btnAddRFrameWp.clicked.connect(self.add_waypoint_from_selected_rf)
        self.cmbWpSourceRF.activated.connect(self._on_wp_rf_combo_activated)
        self.btnPreviewSelectedWp.clicked.connect(self.jump_robot_to_selected_waypoint)
        self.btnMoveWpUp.clicked.connect(lambda: self._move_selected_waypoint(-1))
        self.btnMoveWpDown.clicked.connect(lambda: self._move_selected_waypoint(+1))
        self.btnDeleteWp.clicked.connect(self.delete_selected_waypoint)
        self.btnClearWps.clicked.connect(self.clear_all_waypoints)
        self.chkShow3DPath.toggled.connect(self._on_show_3d_path_toggled)

        self.btnSolveTrajectory.clicked.connect(self.solve_trajectory_from_ui)
        self.btnPlayPreview.clicked.connect(self.toggle_trajectory_preview_playback)
        self.sldPreviewTime.valueChanged.connect(self._on_preview_slider_changed)
        self.btnExportMotions.clicked.connect(self.export_trajectory_motions_from_ui)
        self.cmbTrajPlotMode.currentIndexChanged.connect(self._refresh_trajectory_plot)
        self.btnCheckTorques.clicked.connect(self.check_peak_torques_from_last_solve)

    def _build_tab_zmp(self):
        """Constructs Step 4 (Tab 3): Whole-Body CoM & ZMP Dynamic Stability Analyzer."""
        tab_layout = QVBoxLayout(self.tabZmp)
        tab_layout.setContentsMargins(6, 6, 6, 6)

        v_splitter = QSplitter(Qt.Orientation.Vertical)
        tab_layout.addWidget(v_splitter, stretch=1)

        # ==============================================================
        # TOP PANE: Pre-Flight Checklist, Support Feet & Floor Setup
        # ==============================================================
        cfg_group = QGroupBox("Whole-Body CoM && ZMP Stability Configuration && Pre-Flight Checklist")
        cfg_layout = QVBoxLayout(cfg_group)
        cfg_layout.setSpacing(6)

        top_bar = QHBoxLayout()
        top_bar.setSpacing(8)
        top_bar.addWidget(QLabel("Motion Source:"))
        self.cmbZmpSource = QComboBox()
        self.cmbZmpSource.addItem("Completed Dynamic Simulation (MBSolver)", "solver")
        self.cmbZmpSource.addItem("Tab 2 Kinematic Trajectory Preview (Instant Pre-Solve)", "preview")
        self.cmbZmpSource.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.cmbZmpSource.setMinimumContentsLength(18)
        self.cmbZmpSource.setToolTip(
            "Evaluate ZMP & CoM either from a completed MBSolver dynamic run (ground truth with contacts/free limbs) "
            "or instantly from Tab 2's solved kinematic trajectory before running MBSolver."
        )
        top_bar.addWidget(self.cmbZmpSource, stretch=2)

        top_bar.addWidget(QLabel("Floor h₀:"))
        self.dsbZmpFloorH0 = QDoubleSpinBox()
        self.dsbZmpFloorH0.setDecimals(2)
        self.dsbZmpFloorH0.setRange(-100000.0, 100000.0)
        self.dsbZmpFloorH0.setSingleStep(1.0)
        self.dsbZmpFloorH0.setSuffix(" mm")
        self.dsbZmpFloorH0.setMinimumWidth(115)
        self.dsbZmpFloorH0.setToolTip(
            "Support ground plane elevation h₀ along the upward gravity normal n̂ (auto-detected from floor ContactPairs or lowest foot sole)."
        )
        top_bar.addWidget(self.dsbZmpFloorH0)

        self.btnAutoDetectZmp = QPushButton("Auto-Detect Feet && Floor")
        self.btnAutoDetectZmp.setToolTip(
            "Automatically detect support foot bodies (from Floor ContactPairs or Ground Fixed Joints) and ground plane elevation h₀."
        )
        top_bar.addWidget(self.btnAutoDetectZmp)

        self.chkShow3DZmp = QCheckBox("Show 3D CoM, ZMP && Polygon")
        self.chkShow3DZmp.setChecked(True)
        self.chkShow3DZmp.setToolTip(
            "Render the 3D Whole-Body CoM sphere, vertical plumb line, convex Support Polygon, and live Green/Amber/Red ZMP marker in the 3D viewport."
        )
        top_bar.addWidget(self.chkShow3DZmp)

        self.btnAnalyzeZmp = QPushButton("Analyze CoM && ZMP Stability")
        self.btnAnalyzeZmp.setMinimumHeight(34)
        self.btnAnalyzeZmp.setStyleSheet(
            "QPushButton { background-color: #1f6feb; color: white; font-weight: bold; font-size: 12px; padding: 4px 12px; border-radius: 4px; }"
            "QPushButton:hover { background-color: #1158c7; }"
        )
        self.btnAnalyzeZmp.setToolTip(
            "Compute Whole-Body Centroidal Momentum, ZMP ground projection, convex Support Polygon P(t), and signed tipping margins."
        )
        top_bar.addWidget(self.btnAnalyzeZmp)
        cfg_layout.addLayout(top_bar)

        mid_row = QHBoxLayout()
        mid_row.setSpacing(10)

        feet_col = QVBoxLayout()
        feet_hdr = QHBoxLayout()
        feet_hdr.addWidget(QLabel("Support Foot Bodies (checked bodies form convex Support Polygon):"))
        feet_hdr.addStretch(1)
        feet_col.addLayout(feet_hdr)

        self.lstSupportFeet = QListWidget()
        self.lstSupportFeet.setMaximumHeight(96)
        self.lstSupportFeet.setAlternatingRowColors(True)
        self.lstSupportFeet.setToolTip(
            "Check all robot bodies (feet / soles / ankles) whose bottom geometry can support the robot on the floor."
        )
        feet_col.addWidget(self.lstSupportFeet)
        mid_row.addLayout(feet_col, stretch=2)

        status_col = QVBoxLayout()
        self.lblZmpPreFlight = QLabel("Pre-Flight Checklist: Click 'Auto-Detect Feet & Floor' or 'Analyze CoM & ZMP Stability'.")
        self.lblZmpPreFlight.setWordWrap(True)
        self.lblZmpPreFlight.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Minimum)
        status_col.addWidget(self.lblZmpPreFlight)

        self.lblZmpSummary = QLabel(
            "Ready. Run a dynamic simulation (or solve a Tab 2 dual-leg trajectory) and click 'Analyze CoM & ZMP Stability'."
        )
        self.lblZmpSummary.setWordWrap(True)
        self.lblZmpSummary.setFrameStyle(QFrame.Shape.Panel | QFrame.Shadow.Sunken)
        self.lblZmpSummary.setStyleSheet("background-color: #f8f9fa; color: #111111; padding: 6px; font-weight: bold;")
        status_col.addWidget(self.lblZmpSummary)

        scrub_zmp = QHBoxLayout()
        scrub_zmp.addWidget(QLabel("Inspect Frame:"))
        self.sldZmpTime = QSlider(Qt.Orientation.Horizontal)
        self.sldZmpTime.setRange(0, 0)
        self.sldZmpTime.setEnabled(False)
        self.sldZmpTime.setToolTip(
            "Scrub across analyzed frames to inspect 3D robot posture, CoM plumb line, ZMP marker, and active Support Polygon."
        )
        scrub_zmp.addWidget(self.sldZmpTime, stretch=1)
        self.lblZmpTime = QLabel("t = 0.000 s | Margin: --")
        scrub_zmp.addWidget(self.lblZmpTime)
        status_col.addLayout(scrub_zmp)

        mid_row.addLayout(status_col, stretch=3)
        cfg_layout.addLayout(mid_row)
        v_splitter.addWidget(cfg_group)

        # ==============================================================
        # BOTTOM PANE: Left = 2D Footprint Map | Right = Stability Time-Histories
        # ==============================================================
        plots_splitter = QSplitter(Qt.Orientation.Horizontal)

        fp_group = QGroupBox("2D Ground Footprint — Support Polygon, CoM && ZMP [mm]")
        fp_layout = QVBoxLayout(fp_group)
        self.plotZmpFootprint = pg.PlotWidget()
        self.plotZmpFootprint.setAspectLocked(True, ratio=1.0)
        self.plotZmpFootprint.showGrid(x=True, y=True, alpha=0.3)
        self.plotZmpFootprint.setLabel('bottom', "Floor X (mm)")
        self.plotZmpFootprint.setLabel('left', "Floor Y (mm)")
        self.plotZmpFootprintLegend = self.plotZmpFootprint.addLegend(offset=(8, 8))
        fp_layout.addWidget(self.plotZmpFootprint, stretch=1)
        plots_splitter.addWidget(fp_group)

        hist_group = QGroupBox("Dynamic Stability Time-Histories")
        hist_layout = QVBoxLayout(hist_group)
        hist_bar = QHBoxLayout()
        hist_bar.addWidget(QLabel("Chart:"))
        self.cmbZmpPlotMode = QComboBox()
        self.cmbZmpPlotMode.addItem("Signed Stability Margin — ZMP && Static CoM [mm]", "margin")
        self.cmbZmpPlotMode.addItem("Sagittal (Forward) — CoM vs Full ZMP vs LIPM && Toe/Heel Bounds [mm]", "u1")
        self.cmbZmpPlotMode.addItem("Lateral (Sideways) — CoM vs Full ZMP vs LIPM && Left/Right Bounds [mm]", "u2")
        self.cmbZmpPlotMode.addItem("Vertical Ground Reaction Force F_n(t) && Per-Foot Loads [N]", "grf")
        self.cmbZmpPlotMode.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.cmbZmpPlotMode.setMinimumContentsLength(18)
        hist_bar.addWidget(self.cmbZmpPlotMode, stretch=1)
        hist_layout.addLayout(hist_bar)

        self.plotZmpHistory = pg.PlotWidget()
        self.plotZmpHistory.showGrid(x=True, y=True, alpha=0.3)
        self.plotZmpHistory.setLabel('bottom', "Time", units='s')
        self.plotZmpHistory.setLabel('left', "Stability Margin (mm)")
        self.plotZmpHistoryLegend = self.plotZmpHistory.addLegend(offset=(8, 8))
        self._zmp_time_cursor = None
        self._zmp_fp_com_pt = None
        self._zmp_fp_zmp_pt = None
        self._zmp_fp_poly_curve = None
        hist_layout.addWidget(self.plotZmpHistory, stretch=1)
        plots_splitter.addWidget(hist_group)

        plots_splitter.setStretchFactor(0, 2)
        plots_splitter.setStretchFactor(1, 3)
        v_splitter.addWidget(plots_splitter)
        v_splitter.setStretchFactor(0, 2)
        v_splitter.setStretchFactor(1, 3)

        # --- Wire Tab 3 Signals ---
        self.btnAutoDetectZmp.clicked.connect(self.auto_detect_zmp_from_ui)
        self.btnAnalyzeZmp.clicked.connect(self.analyze_zmp_from_ui)
        self.cmbZmpSource.currentIndexChanged.connect(self._on_zmp_config_changed)
        self.dsbZmpFloorH0.valueChanged.connect(self._on_zmp_floor_spinbox_edited)
        self.lstSupportFeet.itemChanged.connect(self._on_zmp_feet_item_changed)
        self.chkShow3DZmp.toggled.connect(self._on_show_3d_zmp_toggled)
        self.cmbZmpPlotMode.currentIndexChanged.connect(self._refresh_zmp_history_plot)
        self.sldZmpTime.valueChanged.connect(self._on_zmp_slider_changed)

    @staticmethod
    def _make_coord_spinbox(min_val, max_val, step, suffix):
        spn = QDoubleSpinBox()
        spn.setDecimals(3)
        spn.setRange(min_val, max_val)
        spn.setSingleStep(step)
        spn.setSuffix(suffix)
        spn.setMinimumWidth(110)
        return spn

    # ------------------------------------------------------------------
    # Theme-Aware Palette & Dynamic Label Styling (Dark / Light Windows Mode)
    # ------------------------------------------------------------------
    def _theme_colors(self) -> dict[str, str]:
        target_widget = getattr(self, "_content_widget", None) or self
        if is_dark_ui_theme(target_widget):
            return {
                "blue": "#66d9ef",
                "green": "#a6e22e",
                "orange": "#ffb86c",
                "red": "#ff6b6b",
                "muted": "#b0b8c4",
                "btn_dis_bg": "#555555",
                "btn_dis_fg": "#aaaaaa",
            }
        return {
            "blue": "#0550ae",
            "green": "#116329",
            "orange": "#b34700",
            "red": "#a40e26",
            "muted": "#57606a",
            "btn_dis_bg": "#d0d7de",
            "btn_dis_fg": "#57606a",
        }

    def _style_chain_summary_label(self, colors: dict[str, str] | None = None):
        c = colors or self._theme_colors()
        col = c["red"] if self._chain_summary_state == "error" else c["blue"]
        self.lblChainSummary.setStyleSheet(f"color: {col}; font-weight: bold;")

    def _style_perf_stats_label(self, colors: dict[str, str] | None = None):
        c = colors or self._theme_colors()
        if self._perf_stats_state == "warn":
            self.lblPerfStats.setStyleSheet(
                f"color: {c['orange']}; font-family: Consolas, monospace; font-size: 11px; font-weight: bold;"
            )
        else:
            self.lblPerfStats.setStyleSheet(
                f"color: {c['green']}; font-family: Consolas, monospace; font-size: 11px;"
            )

    def _style_effort_summary_label(self, colors: dict[str, str] | None = None):
        c = colors or self._theme_colors()
        state_map = {
            "info": c["blue"],
            "ok": c["green"],
            "warn": c["orange"],
            "error": c["red"],
        }
        col = state_map.get(self._effort_summary_state, c["blue"])
        self.lblEffortSummary.setStyleSheet(f"color: {col}; font-size: 11px; font-weight: bold;")

    def _style_waypoint_status_item(self, w_dict: dict, colors: dict[str, str] | None = None):
        c = colors or self._theme_colors()
        st = w_dict.get("stat_state", "pending")
        if st == "ok":
            fg = c["green"]
        elif st == "warn":
            fg = c["orange"]
        else:
            fg = c["muted"]
        w_dict["item_stat"].setForeground(QColor(fg))

    def apply_theme_colors(self):
        """Applies high-contrast dark or light accent colors matching the current OS / Qt theme."""
        try:
            c = self._theme_colors()
            self._style_chain_summary_label(c)
            self._style_perf_stats_label(c)
            self._style_effort_summary_label(c)
            if hasattr(self, 'lblCoSupportHint'):
                self.lblCoSupportHint.setStyleSheet(f"color: {c['muted']}; font-size: 11px;")
            self.lblCurrPoseHdr.setStyleSheet(f"font-weight: bold; color: {c['blue']};")
            self.lblTargPoseHdr.setStyleSheet(f"font-weight: bold; color: {c['orange']};")
            self.lblIkHint.setStyleSheet(f"color: {c['blue']}; font-size: 11px;")
            self.lblPreviewTime.setStyleSheet(
                f"font-family: Consolas, monospace; font-weight: bold; color: {c['blue']};"
            )
            if hasattr(self, 'lblZmpTime'):
                self.lblZmpTime.setStyleSheet(
                    f"font-family: Consolas, monospace; font-weight: bold; color: {c['blue']};"
                )
            if hasattr(self, 'lblZmpPreFlight'):
                pf_col = c["orange"] if self._zmp_preflight_state == "warn" else c["blue"]
                self.lblZmpPreFlight.setStyleSheet(f"color: {pf_col}; font-size: 11px; font-weight: bold;")
            self.btnExportMotions.setStyleSheet(
                "QPushButton { background-color: #238636; color: white; font-weight: bold; font-size: 12px; border-radius: 4px; }"
                "QPushButton:hover { background-color: #2ea043; }"
                f"QPushButton:disabled {{ background-color: {c['btn_dis_bg']}; color: {c['btn_dis_fg']}; }}"
            )
            for w in getattr(self, "_wp_row_widgets", []):
                self._style_waypoint_status_item(w, c)
        except RuntimeError:
            pass

    def _install_theme_change_hooks(self):
        app = QApplication.instance()
        if app is None:
            return
        style_hints = app.styleHints()
        if style_hints is not None and hasattr(style_hints, "colorSchemeChanged"):
            try:
                style_hints.colorSchemeChanged.connect(self._schedule_theme_refresh)
            except (RuntimeError, TypeError):
                pass

    def _schedule_theme_refresh(self, *args):
        if self._theme_refresh_pending:
            return
        self._theme_refresh_pending = True
        QTimer.singleShot(0, self._flush_theme_refresh)

    def _flush_theme_refresh(self):
        self._theme_refresh_pending = False
        self.apply_theme_colors()

    def changeEvent(self, event):
        if event.type() in (
            QEvent.Type.PaletteChange,
            QEvent.Type.ApplicationPaletteChange,
            QEvent.Type.ThemeChange,
            QEvent.Type.StyleChange,
        ):
            self._schedule_theme_refresh()
        super().changeEvent(event)

    # ------------------------------------------------------------------
    # Scene Discovery & Chain Population
    # ------------------------------------------------------------------
    def populate_scene_selectors(self, preserve_previous: bool = True):
        """Populates Base Body, End-Effector Body, TCP RF, and Target RF combo boxes from the scene."""
        self._updating_ui = True
        try:
            prev_base = self.cmbBaseBody.currentData() if preserve_previous else None
            prev_ee = self.cmbEEBody.currentData() if preserve_previous else None
            prev_co = (
                self.cmbCoSupportBody.currentData()
                if (preserve_previous and hasattr(self, 'cmbCoSupportBody'))
                else ""
            )

            self.cmbBaseBody.clear()
            self.cmbEEBody.clear()
            if hasattr(self, 'cmbCoSupportBody'):
                self.cmbCoSupportBody.clear()
                self.cmbCoSupportBody.addItem("<None — Single Chain>", "")

            enabled_bodies = [
                b for b in self.app.physics_bodies.values()
                if not b.is_ground and getattr(b, 'enabled', True)
            ]
            for b in enabled_bodies:
                self.cmbBaseBody.addItem(b.name, b.name)
                self.cmbEEBody.addItem(b.name, b.name)
                if hasattr(self, 'cmbCoSupportBody'):
                    self.cmbCoSupportBody.addItem(b.name, b.name)

            # Smart default selection: root link -> deepest leaf link
            default_base, default_ee = self._guess_default_chain_endpoints(enabled_bodies)
            base_to_pick = prev_base if (prev_base and prev_base in self.app.physics_bodies) else default_base
            ee_to_pick = prev_ee if (prev_ee and prev_ee in self.app.physics_bodies) else default_ee

            if base_to_pick:
                idx = self.cmbBaseBody.findData(base_to_pick)
                if idx >= 0:
                    self.cmbBaseBody.setCurrentIndex(idx)
            if ee_to_pick:
                idx = self.cmbEEBody.findData(ee_to_pick)
                if idx >= 0:
                    self.cmbEEBody.setCurrentIndex(idx)
            if hasattr(self, 'cmbCoSupportBody') and prev_co and prev_co in self.app.physics_bodies:
                idx_co = self.cmbCoSupportBody.findData(prev_co)
                if idx_co >= 0:
                    self.cmbCoSupportBody.setCurrentIndex(idx_co)

            self._populate_tcp_rf_combo(preserve_previous=preserve_previous)
            self._populate_target_rf_combo(preserve_previous=preserve_previous)
            self._populate_zmp_feet_list(preserve_checked=preserve_previous)
        finally:
            self._updating_ui = False

    def _guess_default_chain_endpoints(self, enabled_bodies):
        """Heuristically finds the root link and the longest-chain leaf link in the scene."""
        if len(enabled_bodies) < 2:
            names = [b.name for b in enabled_bodies]
            return (names[0] if names else None), (names[-1] if len(names) > 1 else None)

        child_set = set()
        parent_set = set()
        ground_anchored = set()
        adj = {}
        for j in getattr(self.app, 'joints_list', []):
            if not getattr(j, 'enabled', True):
                continue
            bi, bj = j.body_i, j.body_j
            if bi.is_ground and not bj.is_ground:
                ground_anchored.add(bj.name)
                continue
            if bj.is_ground and not bi.is_ground:
                ground_anchored.add(bi.name)
                continue
            if not bi.is_ground and not bj.is_ground:
                parent_set.add(bi.name)
                child_set.add(bj.name)
                adj.setdefault(bi.name, []).append(bj.name)
                adj.setdefault(bj.name, []).append(bi.name)

        # Prefer a body anchored to Ground, or a parent body that is never a child
        roots = [b.name for b in enabled_bodies if b.name in ground_anchored]
        if not roots:
            roots = [b.name for b in enabled_bodies if b.name in parent_set and b.name not in child_set]
        base_name = roots[0] if roots else enabled_bodies[0].name

        # BFS from base_name to find the farthest connected body
        visited = {base_name: 0}
        queue = deque([base_name])
        farthest_name = enabled_bodies[-1].name
        max_dist = -1
        while queue:
            curr = queue.popleft()
            d = visited[curr]
            if d > max_dist and curr != base_name:
                max_dist = d
                farthest_name = curr
            for nbr in adj.get(curr, []):
                if nbr not in visited:
                    visited[nbr] = d + 1
                    queue.append(nbr)

        return base_name, farthest_name

    def _populate_tcp_rf_combo(self, preserve_previous: bool = True):
        prev_tcp = self.cmbTCPRF.currentData() if preserve_previous else None
        self.cmbTCPRF.blockSignals(True)
        self.cmbTCPRF.clear()

        ee_name = self.cmbEEBody.currentData()
        ee_body = self.app.physics_bodies.get(ee_name) if ee_name else None

        self.cmbTCPRF.addItem(f"<End-Effector CoG ({ee_name or 'None'})>", "__EE_COG__")

        preferred_rf_name = None
        for rf in getattr(self.app, 'rframes', []):
            if rf.name == "Global_RF" or getattr(rf, 'is_cog', False):
                continue
            parent_name = rf.parent_body.name if getattr(rf, 'parent_body', None) else "Ground"
            label = f"{rf.name}  [{parent_name}]"
            self.cmbTCPRF.addItem(label, rf.name)
            if ee_body is not None and getattr(rf, 'parent_body', None) is ee_body:
                # Prefer a non-joint TCP frame like 'tool0' if available on the EE body
                if not rf.name.startswith("RF_joint") and preferred_rf_name is None:
                    preferred_rf_name = rf.name

        if prev_tcp and self.cmbTCPRF.findData(prev_tcp) >= 0:
            self.cmbTCPRF.setCurrentIndex(self.cmbTCPRF.findData(prev_tcp))
        elif preferred_rf_name and self.cmbTCPRF.findData(preferred_rf_name) >= 0:
            self.cmbTCPRF.setCurrentIndex(self.cmbTCPRF.findData(preferred_rf_name))
        else:
            self.cmbTCPRF.setCurrentIndex(0)

        self.cmbTCPRF.blockSignals(False)

    def _populate_target_rf_combo(self, preferred_rf_name: str | None = None, preserve_previous: bool = True):
        scene_sel = getattr(self.app, 'selected_rframe', None)
        prev_targ = preferred_rf_name or (self.cmbTargetRF.currentData() if preserve_previous else None) or scene_sel
        prev_wp_rf = (
            preferred_rf_name
            or (self.cmbWpSourceRF.currentData() if (preserve_previous and hasattr(self, 'cmbWpSourceRF')) else None)
            or scene_sel
        )

        all_rfs = list(getattr(self.app, 'rframes', []))
        custom_rfs = [r for r in all_rfs if not getattr(r, 'is_cog', False) and r.name != "Global_RF"]
        cog_rfs = [r for r in all_rfs if getattr(r, 'is_cog', False)]
        global_rfs = [r for r in all_rfs if r.name == "Global_RF"]
        ordered_rfs = custom_rfs + cog_rfs + global_rfs

        self.cmbTargetRF.blockSignals(True)
        self.cmbTargetRF.clear()
        if hasattr(self, 'cmbWpSourceRF'):
            self.cmbWpSourceRF.blockSignals(True)
            self.cmbWpSourceRF.clear()

        for rf in ordered_rfs:
            self.cmbTargetRF.addItem(rf.name, rf.name)
            if hasattr(self, 'cmbWpSourceRF'):
                self.cmbWpSourceRF.addItem(rf.name, rf.name)

        if prev_targ and self.cmbTargetRF.findData(prev_targ) >= 0:
            self.cmbTargetRF.setCurrentIndex(self.cmbTargetRF.findData(prev_targ))
        if hasattr(self, 'cmbWpSourceRF') and prev_wp_rf and self.cmbWpSourceRF.findData(prev_wp_rf) >= 0:
            self.cmbWpSourceRF.setCurrentIndex(self.cmbWpSourceRF.findData(prev_wp_rf))

        self.cmbTargetRF.blockSignals(False)
        if hasattr(self, 'cmbWpSourceRF'):
            self.cmbWpSourceRF.blockSignals(False)

    def refresh_rframe_selectors(self, preferred_rf_name: str | None = None):
        """Refreshes Target / Waypoint RFrame dropdowns from the live scene `app.rframes` list."""
        self._populate_target_rf_combo(preferred_rf_name=preferred_rf_name)

    def on_scene_rframe_selected(self, rf_name: str | None):
        """Syncs Tab 1 & Tab 2 RFrame selectors whenever the user selects or creates an RFrame in SimPhant."""
        if not rf_name:
            return
        if self.cmbTargetRF.findData(rf_name) < 0 or (
            hasattr(self, 'cmbWpSourceRF') and self.cmbWpSourceRF.findData(rf_name) < 0
        ):
            self._populate_target_rf_combo(preferred_rf_name=rf_name)
            return

        self.cmbTargetRF.blockSignals(True)
        self.cmbTargetRF.setCurrentIndex(self.cmbTargetRF.findData(rf_name))
        self.cmbTargetRF.blockSignals(False)

        if hasattr(self, 'cmbWpSourceRF'):
            self.cmbWpSourceRF.blockSignals(True)
            self.cmbWpSourceRF.setCurrentIndex(self.cmbWpSourceRF.findData(rf_name))
            self.cmbWpSourceRF.blockSignals(False)

    def _on_target_rf_combo_activated(self, _index: int):
        rf_name = self.cmbTargetRF.currentData()
        if rf_name and hasattr(self.app, 'update_rf_selection_visuals'):
            self.app.update_rf_selection_visuals(rf_name)

    def _on_wp_rf_combo_activated(self, _index: int):
        rf_name = self.cmbWpSourceRF.currentData()
        if rf_name and hasattr(self.app, 'update_rf_selection_visuals'):
            self.app.update_rf_selection_visuals(rf_name)

    @staticmethod
    def _get_rframe_pose_si(rf):
        """Returns the up-to-date global `(pos_m, rot_mat)` of any `RFrame` (including CoG frames)."""
        parent = getattr(rf, 'parent_body', None)
        if getattr(rf, 'is_cog', False) and parent is not None and not getattr(parent, 'is_ground', False):
            rf.position = parent.cog.copy()
            rf.transform_matrix = parent.principal_axes.copy()
            rf.orientation = parent.pos_angles.copy()
        return (
            np.asarray(rf.position, dtype=float).copy(),
            np.asarray(rf.transform_matrix, dtype=float).copy(),
        )

    def _on_ee_body_changed(self):
        if self._updating_ui:
            return
        self._populate_tcp_rf_combo()
        self.rebuild_chain(auto_quiet=True)

    def _on_chain_selector_changed(self):
        if self._updating_ui:
            return
        self.rebuild_chain(auto_quiet=True)

    def rebuild_chain(self, auto_quiet=False):
        """Constructs the `KinematicChain` for the selected Base Body, EE Body, and TCP RF."""
        self.stop_trajectory_preview_playback()
        self.clear_3d_preview_actors(render=False)
        self._invalidate_solved_trajectory()

        # Always rewind any non-zero dynamic playback before capturing initial chain poses
        solver = getattr(self.app, 'solver', None)
        if solver is not None and getattr(solver, 'simulation_history', None) is not None:
            if hasattr(self.app, 'playback_timer') and self.app.playback_timer.isActive():
                self.app.playback_timer.stop()
            if getattr(self.app, 'playback_time', 0.0) != 0.0 and hasattr(self.app, 'render_playback_frame'):
                self.app.playback_time = 0.0
                self.app.render_playback_frame()

        base_name = self.cmbBaseBody.currentData()
        ee_name = self.cmbEEBody.currentData()
        tcp_key = self.cmbTCPRF.currentData()

        if not base_name or not ee_name:
            self.chain = None
            self.tblJoints.setRowCount(0)
            self.lblChainSummary.setText("Select a valid Base Body and End-Effector Body.")
            return

        # If the newly chosen Base Body is fixed to Ground and was temporarily moved as a side-branch
        # of the previous chain during FK/trajectory preview (e.g. switching between left & right feet
        # on a biped), restore the Ground-consistent pose before building the new chain.
        new_base_body = self.app.physics_bodies.get(base_name)
        if (
            self.chain is not None
            and new_base_body is not None
            and base_name in getattr(self.chain, '_moved_body_names', ())
            and KinematicChain.is_body_fixed_to_ground(new_base_body, getattr(self.app, 'joints_list', ()))
        ):
            self.chain.restore_initial_pose(app=self.app, render=False)

        tcp_rf = None
        if tcp_key and tcp_key != "__EE_COG__":
            tcp_rf = next((r for r in getattr(self.app, 'rframes', []) if r.name == tcp_key), None)

        co_support_name = (
            self.cmbCoSupportBody.currentData()
            if hasattr(self, 'cmbCoSupportBody')
            else None
        ) or None
        if co_support_name in (base_name, ee_name):
            co_support_name = None

        try:
            self.chain = KinematicChain(
                physics_bodies=self.app.physics_bodies,
                joints_list=getattr(self.app, 'joints_list', []),
                base_body_name=base_name,
                ee_body_name=ee_name,
                tcp_rf=tcp_rf,
                rframes_list=getattr(self.app, 'rframes', []),
                co_support_body_name=co_support_name,
            )
        except RoboticsChainError as exc:
            self.chain = None
            self.tblJoints.setRowCount(0)
            self._chain_summary_state = "error"
            self.lblChainSummary.setText(f"[WARN] {exc}")
            self._style_chain_summary_label()
            if not auto_quiet:
                QMessageBox.warning(self, "Kinematic Chain Error", str(exc))
            return

        tcp_label = tcp_rf.name if tcp_rf is not None else f"CoG({ee_name})"
        body_path_str = " → ".join(b.name for b in self.chain.chain_bodies)
        co_suffix = ""
        if self.chain.co_support_chain is not None:
            co_c = self.chain.co_support_chain
            co_path_str = " → ".join(b.name for b in co_c.chain_bodies)
            co_suffix = f"\nPinned Co-Support ({co_c.num_dof} DOF):  {co_path_str}"
        elif co_support_name:
            co_suffix = f"\n[Note] Could not form disjoint co-support chain from '{co_support_name}'."

        self._chain_summary_state = "info"
        self._style_chain_summary_label()
        self.lblChainSummary.setText(
            f"Active Chain ({self.chain.num_dof} DOF, TCP: {tcp_label}):  {body_path_str}{co_suffix}"
        )
        self._refresh_zmp_preflight_banner()

        # Auto-initialize sensible PD Servo gains on any joints that still have servo_kp == 0
        bw_init = float(self.cmbServoBandwidth.currentData() or 6.0) if hasattr(self, 'cmbServoBandwidth') else 6.0
        self.chain.compute_auto_servo_gains(bandwidth_hz=bw_init, app=self.app, only_unset=True)

        self._populate_joint_table()
        fk = self.chain.forward_kinematics(self.chain.current_q)
        self._update_tcp_readout(fk.tcp_pos, fk.tcp_rot)
        self.copy_current_tcp_to_target()
        self.lblIKStatus.setText(
            f"Chain ready ({self.chain.num_dof} active joints). Drag sliders for FK or click 'Solve IK'."
        )

    # ------------------------------------------------------------------
    # Joint Table Population & Interactive FK Sliders
    # ------------------------------------------------------------------
    @staticmethod
    def _unit_scale(joint) -> float:
        """Conversion factor from internal SI (`rad` or `m`) to UI display (`deg` or `mm`)."""
        if joint.joint_type == JointType.PRISMATIC:
            return 1000.0
        return float(180.0 / np.pi)

    @staticmethod
    def _default_unbounded_range_ui(joint):
        if joint.joint_type == JointType.PRISMATIC:
            return -1000.0, 1000.0
        return -180.0, 180.0

    def _populate_joint_table(self):
        self._updating_ui = True
        self._row_widgets = []
        self.tblJoints.setRowCount(0)

        if self.chain is None:
            self._updating_ui = False
            return

        self.tblJoints.setRowCount(self.chain.num_dof)
        for row, step in enumerate(self.chain.active_steps):
            joint = step.joint
            scale = self._unit_scale(joint)
            is_rev = (joint.joint_type == JointType.REVOLUTE)
            unit_str = "°" if is_rev else " mm"

            # Col 0: #
            item_idx = QTableWidgetItem(str(row + 1))
            item_idx.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
            item_idx.setFlags(item_idx.flags() & ~Qt.ItemFlag.ItemIsEditable)
            self.tblJoints.setItem(row, 0, item_idx)

            # Col 1: Joint Name
            item_name = QTableWidgetItem(joint.name)
            item_name.setFlags(item_name.flags() & ~Qt.ItemFlag.ItemIsEditable)
            self.tblJoints.setItem(row, 1, item_name)

            # Col 2: Child Body
            item_child = QTableWidgetItem(step.child_body.name)
            item_child.setFlags(item_child.flags() & ~Qt.ItemFlag.ItemIsEditable)
            self.tblJoints.setItem(row, 2, item_child)

            # Col 3: Type
            item_type = QTableWidgetItem("Revolute" if is_rev else "Prismatic")
            item_type.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
            item_type.setFlags(item_type.flags() & ~Qt.ItemFlag.ItemIsEditable)
            self.tblJoints.setItem(row, 3, item_type)

            # Col 4: Limit On checkbox
            chk_lim = QCheckBox()
            chk_lim.setChecked(bool(getattr(joint, 'limits_enabled', False)))
            chk_lim.setToolTip("Enable or disable stroke limits for this joint.")
            chk_container = QWidget()
            chk_lay = QHBoxLayout(chk_container)
            chk_lay.setContentsMargins(0, 0, 0, 0)
            chk_lay.setAlignment(Qt.AlignmentFlag.AlignCenter)
            chk_lay.addWidget(chk_lim)
            self.tblJoints.setCellWidget(row, 4, chk_container)

            # Col 5: Min Limit spinbox (header already displays deg/mm -> compact width)
            spn_min = QDoubleSpinBox()
            spn_min.setDecimals(1)
            spn_min.setRange(-100000.0, 100000.0)
            spn_min.setSingleStep(5.0 if is_rev else 10.0)
            spn_min.setMinimumWidth(64)
            spn_min.setMaximumWidth(86)
            spn_min.setValue(float(getattr(joint, 'limit_min', -np.pi)) * scale)
            spn_min.setToolTip(f"Lower mechanical stroke limit ({'deg' if is_rev else 'mm'}).")
            spn_min.setEnabled(chk_lim.isChecked())
            self.tblJoints.setCellWidget(row, 5, spn_min)

            # Col 6: Max Limit spinbox
            spn_max = QDoubleSpinBox()
            spn_max.setDecimals(1)
            spn_max.setRange(-100000.0, 100000.0)
            spn_max.setSingleStep(5.0 if is_rev else 10.0)
            spn_max.setMinimumWidth(64)
            spn_max.setMaximumWidth(86)
            spn_max.setValue(float(getattr(joint, 'limit_max', +np.pi)) * scale)
            spn_max.setToolTip(f"Upper mechanical stroke limit ({'deg' if is_rev else 'mm'}).")
            spn_max.setEnabled(chk_lim.isChecked())
            self.tblJoints.setCellWidget(row, 6, spn_max)

            # Col 7: Current q spinbox
            spn_q = QDoubleSpinBox()
            spn_q.setDecimals(2)
            spn_q.setRange(-100000.0, 100000.0)
            spn_q.setSingleStep(1.0 if is_rev else 5.0)
            spn_q.setMinimumWidth(72)
            spn_q.setMaximumWidth(94)
            spn_q.setValue(float(self.chain.current_q[row]) * scale)
            spn_q.setToolTip(
                f"Current joint {'angle (deg)' if is_rev else 'displacement (mm)'} "
                "(edit to pose via Forward Kinematics)."
            )
            self.tblJoints.setCellWidget(row, 7, spn_q)

            # Col 8: Interactive Pose Slider
            slider = QSlider(Qt.Orientation.Horizontal)
            slider.setRange(0, self.SLIDER_STEPS)
            slider.setMinimumWidth(90)
            slider.setToolTip("Drag or use arrow keys to interactively pose this joint in 3D.")
            self.tblJoints.setCellWidget(row, 8, slider)

            # Col 9: Max Effort spinbox
            spn_eff = QDoubleSpinBox()
            spn_eff.setDecimals(1)
            spn_eff.setRange(0.0, 1000000.0)
            spn_eff.setSingleStep(5.0)
            spn_eff.setMinimumWidth(68)
            spn_eff.setMaximumWidth(90)
            spn_eff.setValue(float(getattr(joint, 'max_effort', 0.0)))
            spn_eff.setToolTip(f"Maximum actuator {'torque (Nm)' if is_rev else 'force (N)'} rating (0 = unlimited).")
            self.tblJoints.setCellWidget(row, 9, spn_eff)

            # Col 10: Servo Kp spinbox (SI: Nm/rad or N/m)
            spn_kp = QDoubleSpinBox()
            spn_kp.setDecimals(1)
            spn_kp.setRange(0.0, 10000000.0)
            spn_kp.setSingleStep(25.0 if is_rev else 100.0)
            spn_kp.setMinimumWidth(72)
            spn_kp.setMaximumWidth(96)
            spn_kp.setValue(float(getattr(joint, 'servo_kp', 0.0)))
            spn_kp.setToolTip(f"PD Servo Proportional Stiffness Kp ({'Nm/rad' if is_rev else 'N/m'}).")
            self.tblJoints.setCellWidget(row, 10, spn_kp)

            # Col 11: Servo Kd spinbox (SI: Nms/rad or Ns/m)
            spn_kd = QDoubleSpinBox()
            spn_kd.setDecimals(2)
            spn_kd.setRange(0.0, 1000000.0)
            spn_kd.setSingleStep(1.0 if is_rev else 10.0)
            spn_kd.setMinimumWidth(68)
            spn_kd.setMaximumWidth(92)
            spn_kd.setValue(float(getattr(joint, 'servo_kd', 0.0)))
            spn_kd.setToolTip(f"PD Servo Derivative Damping Kd ({'Nms/rad' if is_rev else 'Ns/m'}).")
            self.tblJoints.setCellWidget(row, 11, spn_kd)

            row_dict = {
                "joint": joint,
                "scale": scale,
                "chk_lim": chk_lim,
                "spn_min": spn_min,
                "spn_max": spn_max,
                "spn_q": spn_q,
                "slider": slider,
                "spn_eff": spn_eff,
                "spn_kp": spn_kp,
                "spn_kd": spn_kd,
            }
            self._row_widgets.append(row_dict)
            self._sync_row_slider_from_q(row)

            # Connect per-row signals
            chk_lim.toggled.connect(lambda state, r=row: self._on_row_limit_changed(r))
            spn_min.valueChanged.connect(lambda val, r=row: self._on_row_limit_changed(r))
            spn_max.valueChanged.connect(lambda val, r=row: self._on_row_limit_changed(r))
            spn_eff.valueChanged.connect(lambda val, r=row: self._on_row_effort_changed(r))
            spn_kp.valueChanged.connect(lambda val, r=row: self._on_row_servo_gain_changed(r))
            spn_kd.valueChanged.connect(lambda val, r=row: self._on_row_servo_gain_changed(r))
            spn_q.valueChanged.connect(lambda val, r=row: self._on_row_q_spinbox_changed(r))
            slider.sliderPressed.connect(self._on_slider_drag_started)
            slider.sliderReleased.connect(self._on_slider_drag_ended)
            slider.valueChanged.connect(lambda s_val, r=row: self._on_row_slider_changed(r))

        # Size non-slider columns compactly around 2-line headers + compact spinboxes
        header = self.tblJoints.horizontalHeader()
        compact_widths = {4: 46, 5: 72, 6: 72, 7: 78, 9: 78, 10: 84, 11: 82}
        for col in (0, 1, 2, 3):
            header.setSectionResizeMode(col, QHeaderView.ResizeMode.ResizeToContents)
        self.tblJoints.resizeColumnsToContents()
        for col in (0, 1, 2, 3):
            w_col = max(self.tblJoints.columnWidth(col) + 4, 30)
            header.setSectionResizeMode(col, QHeaderView.ResizeMode.Interactive)
            self.tblJoints.setColumnWidth(col, w_col)
        for col, w_col in compact_widths.items():
            header.setSectionResizeMode(col, QHeaderView.ResizeMode.Interactive)
            self.tblJoints.setColumnWidth(col, w_col)
        header.setSectionResizeMode(8, QHeaderView.ResizeMode.Stretch)

        self._has_saturated_highlights = False
        self._updating_ui = False

    def _get_row_effective_bounds_ui(self, row):
        w = self._row_widgets[row]
        joint = w["joint"]
        if w["chk_lim"].isChecked():
            lo = float(w["spn_min"].value())
            hi = float(w["spn_max"].value())
            if lo > hi:
                lo, hi = hi, lo
            if abs(hi - lo) < 1e-6:
                hi = lo + 1.0
            return lo, hi
        return self._default_unbounded_range_ui(joint)

    def _sync_row_slider_from_q(self, row):
        w = self._row_widgets[row]
        lo, hi = self._get_row_effective_bounds_ui(row)
        q_ui = float(w["spn_q"].value())
        ratio = (q_ui - lo) / (hi - lo) if hi > lo else 0.5
        s_val = int(round(np.clip(ratio, 0.0, 1.0) * self.SLIDER_STEPS))
        w["slider"].blockSignals(True)
        w["slider"].setValue(s_val)
        w["slider"].blockSignals(False)

    def _on_row_limit_changed(self, row):
        if self._updating_ui or self.chain is None:
            return
        w = self._row_widgets[row]
        joint = w["joint"]
        scale = w["scale"]

        lo_ui = float(w["spn_min"].value())
        hi_ui = float(w["spn_max"].value())
        if lo_ui > hi_ui:
            lo_ui, hi_ui = hi_ui, lo_ui

        lim_on = bool(w["chk_lim"].isChecked())
        joint.limits_enabled = lim_on
        joint.limit_min = lo_ui / scale
        joint.limit_max = hi_ui / scale
        w["spn_min"].setEnabled(lim_on)
        w["spn_max"].setEnabled(lim_on)

        # Clamp current q if limits are active
        if joint.limits_enabled:
            q_ui = float(w["spn_q"].value())
            if q_ui < lo_ui or q_ui > hi_ui:
                w["spn_q"].setValue(float(np.clip(q_ui, lo_ui, hi_ui)))
        self._sync_row_slider_from_q(row)

    def _on_row_effort_changed(self, row):
        if self._updating_ui or self.chain is None:
            return
        w = self._row_widgets[row]
        w["joint"].max_effort = float(w["spn_eff"].value())

    def _on_row_servo_gain_changed(self, row):
        if self._updating_ui or self.chain is None:
            return
        w = self._row_widgets[row]
        joint = w["joint"]
        joint.servo_kp = float(w["spn_kp"].value())
        joint.servo_kd = float(w["spn_kd"].value())
        # Keep any already-attached PD Servo motion synchronized immediately
        for m in getattr(self.app, 'motions_list', []):
            if m.joint is joint and getattr(m, 'is_pd_servo', False):
                m.kp = joint.servo_kp
                m.kd = joint.servo_kd

    def auto_tune_pd_gains_from_ui(self):
        """Computes inertia- and effort-matched critically damped PD Servo gains across the robot."""
        if self.chain is None:
            return
        bw_hz = float(self.cmbServoBandwidth.currentData() or 6.0)
        tuned = self.chain.compute_auto_servo_gains(
            bandwidth_hz=bw_hz, damping_ratio=1.0, app=self.app, only_unset=False
        )
        self._updating_ui = True
        try:
            for w in self._row_widgets:
                jt = w["joint"]
                w["spn_kp"].setValue(float(getattr(jt, 'servo_kp', 0.0)))
                w["spn_kd"].setValue(float(getattr(jt, 'servo_kd', 0.0)))
        finally:
            self._updating_ui = False

        # Sync any existing PD Servo motions in scene
        for m in getattr(self.app, 'motions_list', []):
            if getattr(m, 'is_pd_servo', False) and getattr(m, 'joint', None) is not None:
                if m.joint.name in tuned:
                    m.kp, m.kd = tuned[m.joint.name]

        self.lblIKStatus.setStyleSheet("background-color: #d4edda; color: #155724; padding: 6px; font-weight: bold;")
        self.lblIKStatus.setText(
            f"[OK] Auto-tuned PD Servo gains (Kp, Kd) at {bw_hz:.0f} Hz across {len(tuned)} robot joints."
        )
        self._persist_state_to_app()

    def _set_all_joint_limits_enabled(self, enabled: bool):
        if self.chain is None:
            return
        self._updating_ui = True
        for row, w in enumerate(self._row_widgets):
            w["chk_lim"].setChecked(enabled)
            w["spn_min"].setEnabled(enabled)
            w["spn_max"].setEnabled(enabled)
            w["joint"].limits_enabled = enabled
        if self.chain.co_support_chain is not None:
            for j_co in self.chain.co_support_chain.active_joints:
                j_co.limits_enabled = enabled
        self._updating_ui = False
        q_clamped = self.chain.clamp_q(self.chain.current_q, enforce_limits=True)
        self._apply_q_and_sync_ui(q_clamped)

    def _on_row_q_spinbox_changed(self, row):
        if self._updating_ui or self.chain is None:
            return
        w = self._row_widgets[row]
        q_ui = float(w["spn_q"].value())
        if w["chk_lim"].isChecked():
            lo, hi = self._get_row_effective_bounds_ui(row)
            q_ui = float(np.clip(q_ui, lo, hi))
            if abs(q_ui - w["spn_q"].value()) > 1e-6:
                w["spn_q"].blockSignals(True)
                w["spn_q"].setValue(q_ui)
                w["spn_q"].blockSignals(False)

        self.chain.current_q[row] = q_ui / w["scale"]
        self._sync_row_slider_from_q(row)
        self._clear_saturation_highlights()
        self._request_fk_render()

    def _on_row_slider_changed(self, row):
        if self._updating_ui or self.chain is None:
            return
        w = self._row_widgets[row]
        lo, hi = self._get_row_effective_bounds_ui(row)
        ratio = float(w["slider"].value()) / float(self.SLIDER_STEPS)
        q_ui = lo + ratio * (hi - lo)

        w["spn_q"].blockSignals(True)
        w["spn_q"].setValue(q_ui)
        w["spn_q"].blockSignals(False)

        self.chain.current_q[row] = q_ui / w["scale"]
        self._clear_saturation_highlights()
        self._request_fk_render()

    def _request_fk_render(self):
        """
        Non-starving leading + trailing frame throttle:
        - Always renders immediately once MIN_RENDER_INTERVAL_S has elapsed, even if a trailing QTimer
          was pending (prevents Win32 WM_MOUSEMOVE / WM_KEYDOWN input streams from starving WM_TIMER!).
        - Schedules a PreciseTimer trailing flush so the final slider position is always rendered.
        """
        if self.chain is None:
            return
        now = perf_counter()
        if self._pending_event_count == 0:
            self._first_pending_event_time = now
        self._pending_event_count += 1

        elapsed = now - self._last_render_time
        if elapsed >= self.MIN_RENDER_INTERVAL_S:
            if self._fk_coalesce_timer.isActive():
                self._fk_coalesce_timer.stop()
            self._flush_coalesced_fk()
        elif not self._fk_coalesce_timer.isActive():
            wait_ms = max(1, int((self.MIN_RENDER_INTERVAL_S - elapsed) * 1000.0))
            self._fk_coalesce_timer.start(wait_ms)

    def _on_slider_drag_started(self):
        if gc.isenabled() and not self._gc_paused_for_drag:
            gc.disable()
            self._gc_paused_for_drag = True

    def _on_slider_drag_ended(self):
        if self._fk_coalesce_timer.isActive():
            self._fk_coalesce_timer.stop()
            self._flush_coalesced_fk()
        self._resume_gc_if_paused()

    def _resolve_co_q_for_fk(self, q_primary: np.ndarray, explicit_co_q: np.ndarray | None = None) -> np.ndarray | None:
        """Computes or retrieves the co-support chain joint coordinates matching `q_primary`."""
        if self.chain is None or self.chain.co_support_chain is None or self.chain.co_junction_body is None:
            return None
        if explicit_co_q is not None:
            return explicit_co_q
        co_chain = self.chain.co_support_chain
        enforce_lim = True
        fk_p = self.chain.forward_kinematics(q_primary)
        j_pos, j_rot = fk_p.body_poses[self.chain.co_junction_body.name]

        # Fast exact zero-check when primary chain is at zero-home
        if float(np.linalg.norm(q_primary)) < 1e-10:
            co_z = co_chain.clamp_q(np.zeros(co_chain.num_dof, dtype=float), enforce_limits=enforce_lim)
            fk_cz = co_chain.forward_kinematics(co_z)
            _, pe_z, re_z = co_chain.compute_pose_error(fk_cz.tcp_pos, fk_cz.tcp_rot, j_pos, j_rot, mode="6D")
            if pe_z * 1000.0 <= 0.1 and np.rad2deg(re_z) <= 0.1:
                return co_z

        res_co = co_chain.solve_ik(
            target_pos=j_pos,
            target_rot=j_rot,
            q_init=co_chain.current_q,
            mode="6D",
            enforce_limits=enforce_lim,
            pos_tol_mm=0.05,
            rot_tol_deg=0.05,
            max_iters=45,
            damping=0.02,
            allow_restarts=False,
        )
        return res_co.q

    def _flush_coalesced_fk(self):
        if self.chain is None:
            return
        if QAccessible.isActive():
            QAccessible.setActive(False)
        t_start = perf_counter()
        dt_between_ms = (t_start - self._prev_frame_wall_time) * 1000.0 if self._prev_frame_wall_time > 0.0 else 0.0
        self._prev_frame_wall_time = t_start
        self._last_render_time = t_start

        events_merged = max(1, self._pending_event_count)
        event_lat_start = self._first_pending_event_time if self._pending_event_count > 0 else t_start
        self._pending_event_count = 0

        co_q_use = self._resolve_co_q_for_fk(self.chain.current_q, explicit_co_q=self._preview_co_q)
        self._preview_co_q = None

        perf = {}
        fk = self.chain.apply_fk_to_scene(self.chain.current_q, app=self.app, render=True, perf_out=perf, co_q=co_q_use)

        t_ui0 = perf_counter()
        self._update_tcp_readout(fk.tcp_pos, fk.tcp_rot)
        t_end = perf_counter()

        perf["ui_ms"] = (t_end - t_ui0) * 1000.0
        perf["total_ms"] = (t_end - t_start) * 1000.0
        perf["lat_ms"] = (t_end - event_lat_start) * 1000.0
        perf["dt_between_ms"] = dt_between_ms
        perf["events"] = events_merged
        self._record_perf_telemetry("FK", perf)

    def _record_perf_telemetry(self, source_tag: str, perf: dict):
        self._perf_frame_counter += 1
        total_ms = perf.get("total_ms", 0.0)
        fk_ms = perf.get("fk_ms", 0.0)
        vtk_ms = perf.get("vtk_ms", 0.0)
        gl_ms = perf.get("gl_ms", 0.0)
        ui_ms = perf.get("ui_ms", 0.0)
        lat_ms = perf.get("lat_ms", total_ms)
        dt_between = perf.get("dt_between_ms", 0.0)
        events = perf.get("events", 1)

        # Effective FPS during continuous motion (if consecutive frames are within 400 ms), else instantaneous capacity
        if 1.0 < dt_between < 400.0:
            fps_est = 1000.0 / dt_between
        else:
            fps_est = 1000.0 / max(total_ms, 0.1)

        mode_str = "Docked" if self._is_docked else "Floating"
        dbg_str = "YES" if self._debugger_active else "No"

        summary_text = (
            f"Perf #{self._perf_frame_counter} [{source_tag} | {mode_str} | Dbg:{dbg_str}]: "
            f"Work={total_ms:.1f}ms (~{fps_est:.0f} FPS) | "
            f"FK={fk_ms:.2f}ms  VTK={vtk_ms:.2f}ms  OpenGL={gl_ms:.2f}ms  UI={ui_ms:.2f}ms | "
            f"Lat={lat_ms:.1f}ms (ev={events})"
        )
        self._perf_stats_state = "warn" if (total_ms > 30.0 or lat_ms > 50.0) else "ok"
        self._style_perf_stats_label()
        self.lblPerfStats.setText(summary_text)

    def _apply_q_and_sync_ui(self, q, saturated_names=None, co_q=None):
        if self.chain is None:
            return
        self._fk_coalesce_timer.stop()
        self._ik_coalesce_timer.stop()
        self._pending_event_count = 0
        self._preview_co_q = None
        t_start = perf_counter()
        self._last_render_time = t_start
        saturated_set = set(saturated_names or [])
        co_q_use = self._resolve_co_q_for_fk(q, explicit_co_q=co_q)
        self._updating_ui = True
        try:
            if QAccessible.isActive():
                QAccessible.setActive(False)
            perf = {}
            fk = self.chain.apply_fk_to_scene(q, app=self.app, render=True, perf_out=perf, co_q=co_q_use)
            t_ui0 = perf_counter()
            for row, w in enumerate(self._row_widgets):
                q_ui = float(fk.q[row]) * w["scale"]
                w["spn_q"].setValue(q_ui)
                self._sync_row_slider_from_q(row)
                if w["joint"].name in saturated_set:
                    w["spn_q"].setStyleSheet("background-color: #fff3cd; color: #856404; font-weight: bold;")
                elif self._has_saturated_highlights:
                    w["spn_q"].setStyleSheet("")
            self._has_saturated_highlights = len(saturated_set) > 0
            self._update_tcp_readout(fk.tcp_pos, fk.tcp_rot)
            t_end = perf_counter()
            perf["ui_ms"] = (t_end - t_ui0) * 1000.0
            perf["total_ms"] = (t_end - t_start) * 1000.0
            perf["lat_ms"] = perf["total_ms"]
            perf["dt_between_ms"] = 0.0
            perf["events"] = 1
            self._record_perf_telemetry("IK/Sync", perf)
        finally:
            self._updating_ui = False

    def _clear_saturation_highlights(self):
        if not self._has_saturated_highlights:
            return
        for w in self._row_widgets:
            w["spn_q"].setStyleSheet("")
        self._has_saturated_highlights = False

    def zero_all_joints(self):
        if self.chain is None:
            return
        self.stop_trajectory_preview_playback()
        q_zero = self.chain.clamp_q(
            np.zeros(self.chain.num_dof, dtype=float),
            enforce_limits=True,
        )
        self._apply_q_and_sync_ui(q_zero)
        self.lblIKStatus.setText("Set all joints to q = 0 (clamped to active stroke limits).")

    def reset_to_initial_pose(self):
        if self.chain is None:
            return
        self.chain.restore_initial_pose(app=self.app, render=True)
        self._apply_q_and_sync_ui(self.chain.initial_q.copy())
        self.lblIKStatus.setStyleSheet("background-color: #f8f9fa; color: #111111; padding: 6px; font-weight: bold;")
        self.lblIKStatus.setText("Restored initial robot pose.")

    # ------------------------------------------------------------------
    # TCP Readout & IK Solver Actions
    # ------------------------------------------------------------------
    def _update_tcp_readout(self, tcp_pos_m, tcp_rot_mat):
        pos_mm = tcp_pos_m * MMtoM
        ori_zyx = matrix_to_pos_angles_deg(tcp_rot_mat)  # [Yaw(Z), Pitch(Y), Roll(X)]
        self.lblCurrX.setText(f"{pos_mm[0]:.3f}")
        self.lblCurrY.setText(f"{pos_mm[1]:.3f}")
        self.lblCurrZ.setText(f"{pos_mm[2]:.3f}")
        self.lblCurrRoll.setText(f"{ori_zyx[2]:.3f}")
        self.lblCurrPitch.setText(f"{ori_zyx[1]:.3f}")
        self.lblCurrYaw.setText(f"{ori_zyx[0]:.3f}")

    def copy_current_tcp_to_target(self):
        if self.chain is None:
            return
        fk = self.chain.forward_kinematics(self.chain.current_q)
        pos_mm = fk.tcp_pos * MMtoM
        ori_zyx = matrix_to_pos_angles_deg(fk.tcp_rot)
        self._set_target_spinboxes(
            pos_mm[0], pos_mm[1], pos_mm[2],
            ori_zyx[2], ori_zyx[1], ori_zyx[0]
        )

    def _set_target_spinboxes(self, x_mm, y_mm, z_mm, roll_deg, pitch_deg, yaw_deg):
        self._updating_ui = True
        try:
            self.dsbTargetX.setValue(float(x_mm))
            self.dsbTargetY.setValue(float(y_mm))
            self.dsbTargetZ.setValue(float(z_mm))
            self.dsbTargetRoll.setValue(float(roll_deg))
            self.dsbTargetPitch.setValue(float(pitch_deg))
            self.dsbTargetYaw.setValue(float(yaw_deg))
        finally:
            self._updating_ui = False

    def load_target_from_selected_rf(self):
        self.refresh_rframe_selectors()
        rf_name = self.cmbTargetRF.currentData() or self.cmbTargetRF.currentText().strip()
        if not rf_name:
            return
        rf = next((r for r in getattr(self.app, 'rframes', []) if r.name == rf_name), None)
        if rf is None:
            return
        pos_m, rot_mat = self._get_rframe_pose_si(rf)
        pos_mm = pos_m * MMtoM
        ori_zyx = matrix_to_pos_angles_deg(rot_mat)
        self._set_target_spinboxes(
            pos_mm[0], pos_mm[1], pos_mm[2],
            ori_zyx[2], ori_zyx[1], ori_zyx[0]
        )
        if self.chkLiveIK.isChecked():
            self.solve_and_apply_ik()

    def create_visual_target_rf(self):
        """Creates a visible RFrame in the SimPhant scene at the current IK Target coordinates."""
        target_pos_m, target_rot = self._get_target_pose_si()
        ori_zyx = matrix_to_pos_angles_deg(target_rot)

        existing_names = {r.name for r in getattr(self.app, 'rframes', [])}
        idx = 1
        rf_name = f"IK_Target_{idx}"
        while rf_name in existing_names:
            idx += 1
            rf_name = f"IK_Target_{idx}"

        new_rf = RFrame(
            name=rf_name,
            position=target_pos_m,
            orientation=ori_zyx,
            transform_matrix=target_rot,
            plotter=self.app.plotter,
            parent_body=self.app.physics_bodies.get("Ground"),
            is_cog=False,
        )
        current_scale = self.app.rframes[0].base_scale if self.app.rframes else 10.0
        new_rf.set_scale(current_scale)
        self.app.rframes.append(new_rf)
        if hasattr(self.app, 'node_rframes'):
            QTreeWidgetItem(self.app.node_rframes, [rf_name])
            self.app.node_rframes.setExpanded(True)

        self._populate_target_rf_combo(preferred_rf_name=rf_name)
        if hasattr(self.app, 'update_rf_selection_visuals'):
            self.app.update_rf_selection_visuals(rf_name)
        elif getattr(self.app, 'plotter', None) is not None:
            self.app.plotter.render()
        self.lblIKStatus.setText(f"Created visual Reference Frame '{rf_name}' at Target Pose.")

    def _get_target_pose_si(self):
        pos_m = np.array([
            self.dsbTargetX.value(),
            self.dsbTargetY.value(),
            self.dsbTargetZ.value(),
        ], dtype=float) / MMtoM
        ori_zyx = np.array([
            self.dsbTargetYaw.value(),
            self.dsbTargetPitch.value(),
            self.dsbTargetRoll.value(),
        ], dtype=float)
        rot_mat = pos_angles_deg_to_matrix(ori_zyx)
        return pos_m, rot_mat

    def _on_ik_mode_changed(self):
        mode = self.cmbIKMode.currentData()
        rot_enabled = (mode != "PositionOnly")
        self.dsbTargetRoll.setEnabled(rot_enabled)
        self.dsbTargetPitch.setEnabled(rot_enabled)
        self.dsbTargetYaw.setEnabled(rot_enabled)
        self.dsbRotTol.setEnabled(rot_enabled)
        if self.chkLiveIK.isChecked():
            self.solve_and_apply_ik()

    def _on_target_spinbox_changed(self):
        if self._updating_ui:
            return
        if self.chkLiveIK.isChecked():
            now = perf_counter()
            elapsed = now - self._last_render_time
            if elapsed >= self.MIN_RENDER_INTERVAL_S:
                if self._ik_coalesce_timer.isActive():
                    self._ik_coalesce_timer.stop()
                self._flush_coalesced_live_ik()
            elif not self._ik_coalesce_timer.isActive():
                wait_ms = max(1, int((self.MIN_RENDER_INTERVAL_S - elapsed) * 1000.0))
                self._ik_coalesce_timer.start(wait_ms)

    def _flush_coalesced_live_ik(self):
        self._last_render_time = perf_counter()
        self.solve_and_apply_ik()

    def solve_and_apply_ik(self) -> IKResult | None:
        if self.chain is None:
            return None

        target_pos_m, target_rot = self._get_target_pose_si()
        mode = self.cmbIKMode.currentData() or "6D"
        enforce_limits = True

        result = self.chain.solve_ik(
            target_pos=target_pos_m,
            target_rot=target_rot,
            q_init=self.chain.current_q,
            mode=mode,
            enforce_limits=enforce_limits,
            pos_tol_mm=self.dsbPosTol.value(),
            rot_tol_deg=self.dsbRotTol.value(),
            max_iters=self.spnMaxIters.value(),
            damping=self.dsbDamping.value(),
        )

        self._apply_q_and_sync_ui(result.q, saturated_names=result.saturated_joints)

        if result.success:
            self.lblIKStatus.setStyleSheet(
                "background-color: #d4edda; color: #155724; padding: 6px; font-weight: bold;"
            )
        else:
            self.lblIKStatus.setStyleSheet(
                "background-color: #fff3cd; color: #856404; padding: 6px; font-weight: bold;"
            )
        self.lblIKStatus.setText(result.message)
        return result

    # ------------------------------------------------------------------
    # Step 3 (Tab 2): Waypoint Management, Trajectory Solve, Preview & Export
    # ------------------------------------------------------------------
    def _next_default_waypoint_time(self) -> float:
        if not self._waypoints:
            return 0.0
        return round(float(self._waypoints[-1].time_s) + 1.5, 3)

    def add_waypoint_from_current_pose(self):
        if self.chain is None:
            return
        self._sync_waypoints_from_table()
        fk = self.chain.forward_kinematics(self.chain.current_q)
        wp = TrajectoryWaypoint(
            time_s=self._next_default_waypoint_time(),
            pos_m=fk.tcp_pos.copy(),
            rot_mat=fk.tcp_rot.copy(),
            segment_type="MOVEL",
            label=f"Pose_{len(self._waypoints) + 1}",
        )
        self._waypoints.append(wp)
        self._invalidate_solved_trajectory()
        self._rebuild_waypoint_table()
        self.tblWaypoints.selectRow(len(self._waypoints) - 1)
        self._update_3d_preview_actors()
        self._persist_state_to_app()

    def add_waypoint_from_selected_rf(self):
        self._sync_waypoints_from_table()
        self.refresh_rframe_selectors()
        rf_name = self.cmbWpSourceRF.currentData() or self.cmbWpSourceRF.currentText().strip()
        if not rf_name:
            return
        rf = next((r for r in getattr(self.app, 'rframes', []) if r.name == rf_name), None)
        if rf is None:
            return
        pos_m, rot_mat = self._get_rframe_pose_si(rf)
        wp = TrajectoryWaypoint(
            time_s=self._next_default_waypoint_time(),
            pos_m=pos_m,
            rot_mat=rot_mat,
            segment_type="MOVEL",
            label=rf.name,
        )
        self._waypoints.append(wp)
        self._invalidate_solved_trajectory()
        self._rebuild_waypoint_table()
        self.tblWaypoints.selectRow(len(self._waypoints) - 1)
        self._update_3d_preview_actors()
        self._persist_state_to_app()

        pos_mm = pos_m * MMtoM
        self.lblTrajStatus.setStyleSheet("background-color: #f8f9fa; color: #111111; padding: 6px; font-weight: bold;")
        self.lblTrajStatus.setText(
            f"Added Waypoint #{len(self._waypoints)} from Reference Frame '{rf.name}' "
            f"({pos_mm[0]:.1f}, {pos_mm[1]:.1f}, {pos_mm[2]:.1f} mm)."
        )

    def jump_robot_to_selected_waypoint(self):
        if self.chain is None or not self._waypoints:
            return
        row = self.tblWaypoints.currentRow()
        if row < 0 or row >= len(self._waypoints):
            row = 0
        self._sync_waypoints_from_table()
        wp = self._waypoints[row]
        res = self.chain.solve_ik(
            target_pos=wp.pos_m,
            target_rot=wp.rot_mat,
            q_init=self.chain.current_q,
            mode=self.cmbIKMode.currentData() or "6D",
            enforce_limits=True,
            pos_tol_mm=self.dsbPosTol.value(),
            rot_tol_deg=self.dsbRotTol.value(),
            max_iters=self.spnMaxIters.value(),
            damping=self.dsbDamping.value(),
        )
        self._apply_q_and_sync_ui(res.q, saturated_names=res.saturated_joints)
        self.lblTrajStatus.setStyleSheet("background-color: #f8f9fa; color: #111111; padding: 6px; font-weight: bold;")
        self.lblTrajStatus.setText(f"Waypoint #{row + 1}: {res.message}")

    def _move_selected_waypoint(self, delta: int):
        row = self.tblWaypoints.currentRow()
        new_row = row + delta
        if row < 0 or new_row < 0 or new_row >= len(self._waypoints):
            return
        self._sync_waypoints_from_table()
        # Swap poses/segment types while keeping monotonic timestamps in place
        t_a, t_b = self._waypoints[row].time_s, self._waypoints[new_row].time_s
        self._waypoints[row], self._waypoints[new_row] = self._waypoints[new_row], self._waypoints[row]
        self._waypoints[row].time_s = t_a
        self._waypoints[new_row].time_s = t_b
        self._invalidate_solved_trajectory()
        self._rebuild_waypoint_table()
        self.tblWaypoints.selectRow(new_row)
        self._update_3d_preview_actors()
        self._persist_state_to_app()

    def delete_selected_waypoint(self):
        row = self.tblWaypoints.currentRow()
        if row < 0 or row >= len(self._waypoints):
            return
        self._sync_waypoints_from_table()
        self._waypoints.pop(row)
        self._invalidate_solved_trajectory()
        self._rebuild_waypoint_table()
        if self._waypoints:
            self.tblWaypoints.selectRow(min(row, len(self._waypoints) - 1))
        self._update_3d_preview_actors()
        self._persist_state_to_app()

    def clear_all_waypoints(self):
        self.stop_trajectory_preview_playback()
        self._waypoints.clear()
        self._invalidate_solved_trajectory()
        self._rebuild_waypoint_table()
        self.clear_3d_preview_actors(render=True)
        self._persist_state_to_app()
        self.lblTrajStatus.setStyleSheet("background-color: #f8f9fa; color: #111111; padding: 6px; font-weight: bold;")
        self.lblTrajStatus.setText("Cleared all waypoints.")

    def _rebuild_waypoint_table(self):
        self._updating_ui = True
        self._wp_row_widgets = []
        self.tblWaypoints.setRowCount(len(self._waypoints))

        for row, wp in enumerate(self._waypoints):
            pos_mm = wp.pos_m * MMtoM
            ori_zyx = matrix_to_pos_angles_deg(wp.rot_mat)  # [Yaw(Z), Pitch(Y), Roll(X)]

            # Col 0: #
            item_idx = QTableWidgetItem(str(row + 1))
            item_idx.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
            item_idx.setFlags(item_idx.flags() & ~Qt.ItemFlag.ItemIsEditable)
            self.tblWaypoints.setItem(row, 0, item_idx)

            # Col 1: Time t (s)
            spn_t = QDoubleSpinBox()
            spn_t.setDecimals(3)
            spn_t.setRange(0.0, 10000.0)
            spn_t.setSingleStep(0.5)
            spn_t.setSuffix(" s")
            spn_t.setValue(float(wp.time_s))
            spn_t.setToolTip("Arrival timestamp for this waypoint in seconds (must increase strictly down the table).")
            self.tblWaypoints.setCellWidget(row, 1, spn_t)

            # Col 2: Segment Type
            cmb_seg = QComboBox()
            if row == 0:
                cmb_seg.addItem("Start Pose (t₀)", "START")
                cmb_seg.setEnabled(False)
                cmb_seg.setToolTip("Initial starting waypoint of the trajectory.")
            else:
                cmb_seg.addItem("Linear TCP (MOVEL)", "MOVEL")
                cmb_seg.addItem("Joint-Space (MOVEJ)", "MOVEJ")
                idx_seg = cmb_seg.findData(wp.segment_type.upper())
                cmb_seg.setCurrentIndex(idx_seg if idx_seg >= 0 else 0)
                cmb_seg.setToolTip(
                    "MOVEL moves the TCP in a straight 3D line + SLERP; MOVEJ interpolates smoothly in joint space."
                )
            self.tblWaypoints.setCellWidget(row, 2, cmb_seg)

            # Cols 3..5: X, Y, Z (mm)
            spn_x = self._make_coord_spinbox(-100000.0, 100000.0, 10.0, " mm")
            spn_y = self._make_coord_spinbox(-100000.0, 100000.0, 10.0, " mm")
            spn_z = self._make_coord_spinbox(-100000.0, 100000.0, 10.0, " mm")
            spn_x.setValue(float(pos_mm[0]))
            spn_y.setValue(float(pos_mm[1]))
            spn_z.setValue(float(pos_mm[2]))
            spn_x.setToolTip("Waypoint global X position (mm).")
            spn_y.setToolTip("Waypoint global Y position (mm).")
            spn_z.setToolTip("Waypoint global Z position (mm).")
            self.tblWaypoints.setCellWidget(row, 3, spn_x)
            self.tblWaypoints.setCellWidget(row, 4, spn_y)
            self.tblWaypoints.setCellWidget(row, 5, spn_z)

            # Cols 6..8: Roll, Pitch, Yaw (deg)
            spn_roll = self._make_coord_spinbox(-360.0, 360.0, 5.0, " °")
            spn_pitch = self._make_coord_spinbox(-360.0, 360.0, 5.0, " °")
            spn_yaw = self._make_coord_spinbox(-360.0, 360.0, 5.0, " °")
            spn_roll.setValue(float(ori_zyx[2]))
            spn_pitch.setValue(float(ori_zyx[1]))
            spn_yaw.setValue(float(ori_zyx[0]))
            spn_roll.setToolTip("Waypoint Roll angle around X (deg).")
            spn_pitch.setToolTip("Waypoint Pitch angle around Y (deg).")
            spn_yaw.setToolTip("Waypoint Yaw angle around Z (deg).")
            self.tblWaypoints.setCellWidget(row, 6, spn_roll)
            self.tblWaypoints.setCellWidget(row, 7, spn_pitch)
            self.tblWaypoints.setCellWidget(row, 8, spn_yaw)

            # Col 9: IK Status
            item_stat = QTableWidgetItem("Pending")
            item_stat.setFlags(item_stat.flags() & ~Qt.ItemFlag.ItemIsEditable)
            self.tblWaypoints.setItem(row, 9, item_stat)

            w_dict = {
                "spn_t": spn_t,
                "cmb_seg": cmb_seg,
                "spn_x": spn_x,
                "spn_y": spn_y,
                "spn_z": spn_z,
                "spn_roll": spn_roll,
                "spn_pitch": spn_pitch,
                "spn_yaw": spn_yaw,
                "item_stat": item_stat,
                "stat_state": "pending",
            }
            self._style_waypoint_status_item(w_dict)
            self._wp_row_widgets.append(w_dict)

            for w_sig in (spn_t, spn_x, spn_y, spn_z, spn_roll, spn_pitch, spn_yaw):
                w_sig.valueChanged.connect(self._on_waypoint_cell_edited)
            cmb_seg.currentIndexChanged.connect(self._on_waypoint_cell_edited)

        self.tblWaypoints.resizeColumnsToContents()
        self._updating_ui = False

    def _sync_waypoints_from_table(self):
        for row, w in enumerate(self._wp_row_widgets):
            if row >= len(self._waypoints):
                break
            wp = self._waypoints[row]
            wp.time_s = float(w["spn_t"].value())
            if row > 0:
                wp.segment_type = str(w["cmb_seg"].currentData() or "MOVEL")
            wp.pos_m = np.array([
                w["spn_x"].value(),
                w["spn_y"].value(),
                w["spn_z"].value(),
            ], dtype=float) / MMtoM
            wp.rot_mat = pos_angles_deg_to_matrix(np.array([
                w["spn_yaw"].value(),
                w["spn_pitch"].value(),
                w["spn_roll"].value(),
            ], dtype=float))

    def _on_waypoint_cell_edited(self, *args):
        if self._updating_ui:
            return
        self._sync_waypoints_from_table()
        self._invalidate_solved_trajectory()
        self._update_3d_preview_actors()
        self._persist_state_to_app()

    def _invalidate_solved_trajectory(self):
        self.stop_trajectory_preview_playback()
        self.last_trajectory = None
        if hasattr(self, 'btnPlayPreview'):
            self.btnPlayPreview.setEnabled(False)
            self.sldPreviewTime.blockSignals(True)
            self.sldPreviewTime.setRange(0, 0)
            self.sldPreviewTime.setValue(0)
            self.sldPreviewTime.blockSignals(False)
            self.sldPreviewTime.setEnabled(False)
            self.lblPreviewTime.setText("t = 0.000 / 0.000 s")
            self.btnExportMotions.setEnabled(False)
        colors = self._theme_colors()
        for w in getattr(self, '_wp_row_widgets', []):
            w["item_stat"].setText("Pending")
            w["stat_state"] = "pending"
            self._style_waypoint_status_item(w, colors)

    def solve_trajectory_from_ui(self) -> TrajectoryResult | None:
        if self.chain is None:
            return None
        self._sync_waypoints_from_table()
        if len(self._waypoints) < 2:
            QMessageBox.information(
                self,
                "Trajectory Planner",
                "Please add at least 2 waypoints before solving a trajectory."
            )
            return None

        try:
            q_zero_seed = self.chain.clamp_q(
                np.zeros(self.chain.num_dof, dtype=float),
                enforce_limits=True,
            )
            res = self.chain.plan_trajectory(
                waypoints=self._waypoints,
                sample_rate_hz=float(self.spnSampleRateHz.value()),
                timing_mode=self.cmbTimingMode.currentData() or "quintic_stop",
                ik_mode=self.cmbIKMode.currentData() or "6D",
                enforce_limits=True,
                pos_tol_mm=self.dsbPosTol.value(),
                rot_tol_deg=self.dsbRotTol.value(),
                max_iters=self.spnMaxIters.value(),
                damping=self.dsbDamping.value(),
                q_seed=q_zero_seed,
            )
        except ValueError as exc:
            QMessageBox.warning(self, "Trajectory Timing Error", str(exc))
            return None

        self.last_trajectory = res

        # Update per-waypoint status cells
        colors = self._theme_colors()
        for row, w in enumerate(self._wp_row_widgets):
            if row < len(res.waypoint_converged):
                ok = res.waypoint_converged[row]
                p_err = res.waypoint_errors_mm[row]
                r_err = res.waypoint_rot_errors_deg[row]
                if ok:
                    w["item_stat"].setText(f"OK ({p_err:.2f} mm, {r_err:.2f} deg)")
                    w["stat_state"] = "ok"
                else:
                    w["item_stat"].setText(f"WARN ({p_err:.1f} mm, {r_err:.1f} deg)")
                    w["stat_state"] = "warn"
                self._style_waypoint_status_item(w, colors)

        # Enable preview scrubber & export button
        n_frames = len(res.times)
        self.sldPreviewTime.blockSignals(True)
        self.sldPreviewTime.setRange(0, max(0, n_frames - 1))
        self.sldPreviewTime.setValue(0)
        self.sldPreviewTime.blockSignals(False)
        self.sldPreviewTime.setEnabled(True)
        self.btnPlayPreview.setEnabled(True)
        self.btnExportMotions.setEnabled(True)
        self.lblPreviewTime.setText(f"t = {res.times[0]:.3f} / {res.times[-1]:.3f} s")

        if res.success:
            self.lblTrajStatus.setStyleSheet(
                "background-color: #d4edda; color: #155724; padding: 6px; font-weight: bold;"
            )
        else:
            self.lblTrajStatus.setStyleSheet(
                "background-color: #fff3cd; color: #856404; padding: 6px; font-weight: bold;"
            )
        self.lblTrajStatus.setText(res.message)

        # Snap preview to t=0, draw 3D curve, and plot planned curves
        co_q0 = res.co_q_traj[0] if res.co_q_traj is not None and len(res.co_q_traj) > 0 else None
        self._apply_q_and_sync_ui(res.q_traj[0], saturated_names=res.saturated_joints, co_q=co_q0)
        self._update_3d_preview_actors()
        if self.cmbTrajPlotMode.currentData() == "effort":
            self.cmbTrajPlotMode.setCurrentIndex(0)
        else:
            self._refresh_trajectory_plot()
        self._refresh_zmp_preflight_banner()
        return res

    # ------------------------------------------------------------------
    # 3D Viewport Path & Waypoint Visualization + Kinematic Playback
    # ------------------------------------------------------------------
    def clear_3d_preview_actors(self, render=False):
        plotter = getattr(self.app, 'plotter', None)
        if plotter is not None:
            for act in self._traj_preview_actors:
                try:
                    plotter.remove_actor(act)
                except Exception:
                    pass
            if render:
                plotter.render()
        self._traj_preview_actors.clear()

    def _on_show_3d_path_toggled(self, checked):
        if checked:
            self._update_3d_preview_actors()
        else:
            self.clear_3d_preview_actors(render=True)

    def _update_3d_preview_actors(self):
        self.clear_3d_preview_actors(render=False)
        if not hasattr(self, 'chkShow3DPath') or not self.chkShow3DPath.isChecked():
            return
        plotter = getattr(self.app, 'plotter', None)
        if plotter is None:
            return

        # 1. Waypoint spheres (scaled proportionally to scene RFrame size)
        base_scale = self.app.rframes[0].base_scale if getattr(self.app, 'rframes', None) else 15.0
        wp_radius_mm = max(float(base_scale) * 0.14, 2.5)
        for idx, wp in enumerate(self._waypoints):
            center_mm = wp.pos_m * MMtoM
            sph = pv.Sphere(radius=wp_radius_mm, center=center_mm, theta_resolution=16, phi_resolution=16)
            color = "#2ea043" if idx == 0 else ("#ff6b6b" if idx == len(self._waypoints) - 1 else "#ffb86c")
            act = plotter.add_mesh(sph, color=color, pickable=False, reset_camera=False, render=False)
            self._traj_preview_actors.append(act)

        # 2. Continuous TCP trajectory polyline (if solved) or dashed straight segments between waypoints
        if self.last_trajectory is not None and len(self.last_trajectory.tcp_pos_traj) >= 2:
            pts_mm = self.last_trajectory.tcp_pos_traj * MMtoM
            poly = pv.lines_from_points(pts_mm)
            act_line = plotter.add_mesh(
                poly, color="#00d2ff", line_width=3.0, pickable=False, reset_camera=False, render=False
            )
            self._traj_preview_actors.append(act_line)
        elif len(self._waypoints) >= 2:
            pts_mm = np.array([wp.pos_m * MMtoM for wp in self._waypoints], dtype=float)
            poly = pv.lines_from_points(pts_mm)
            act_line = plotter.add_mesh(
                poly, color="#ffb86c", line_width=2.0, pickable=False, reset_camera=False, render=False
            )
            self._traj_preview_actors.append(act_line)

        plotter.render()

    def _on_preview_slider_changed(self, sample_idx: int):
        if self._updating_ui or self.chain is None or self.last_trajectory is None:
            return
        n = len(self.last_trajectory.times)
        if sample_idx < 0 or sample_idx >= n:
            return
        t_cur = float(self.last_trajectory.times[sample_idx])
        t_end = float(self.last_trajectory.times[-1])
        self.lblPreviewTime.setText(f"t = {t_cur:.3f} / {t_end:.3f} s")
        self.chain.current_q = self.last_trajectory.q_traj[sample_idx].copy()
        if self.last_trajectory.co_q_traj is not None and sample_idx < len(self.last_trajectory.co_q_traj):
            self._preview_co_q = self.last_trajectory.co_q_traj[sample_idx].copy()
        else:
            self._preview_co_q = None
        if self.last_zmp_result is not None and self.last_zmp_result.source_label == "Tab 2 Kinematic Preview":
            self.sync_zmp_to_time(t_cur, render_3d=False, sync_slider=True)
        self._request_fk_render()

    def toggle_trajectory_preview_playback(self):
        if self._traj_play_timer.isActive():
            self.stop_trajectory_preview_playback()
            return
        if self.last_trajectory is None or len(self.last_trajectory.times) < 2:
            return
        if self.sldPreviewTime.value() >= len(self.last_trajectory.times) - 1:
            self.sldPreviewTime.setValue(0)
        self._traj_play_idx = self.sldPreviewTime.value()
        self._traj_play_wall_start = perf_counter() - float(self.last_trajectory.times[self._traj_play_idx])
        self.btnPlayPreview.setText("⏸ Pause Preview")
        self._traj_play_timer.start(16)  # ~60 FPS real-time preview

    def stop_trajectory_preview_playback(self):
        if hasattr(self, '_traj_play_timer') and self._traj_play_timer.isActive():
            self._traj_play_timer.stop()
        if hasattr(self, 'btnPlayPreview'):
            self.btnPlayPreview.setText("▶ Play Preview")

    def _on_traj_play_tick(self):
        if self.last_trajectory is None or self.chain is None:
            self.stop_trajectory_preview_playback()
            return
        elapsed_t = perf_counter() - self._traj_play_wall_start
        times = self.last_trajectory.times
        if elapsed_t >= times[-1]:
            idx = len(times) - 1
            self.sldPreviewTime.setValue(idx)
            co_end = (
                self.last_trajectory.co_q_traj[idx]
                if self.last_trajectory.co_q_traj is not None and idx < len(self.last_trajectory.co_q_traj)
                else None
            )
            self._apply_q_and_sync_ui(self.last_trajectory.q_traj[idx], co_q=co_end)
            self.stop_trajectory_preview_playback()
            return
        idx = int(np.searchsorted(times, elapsed_t))
        idx = min(max(idx, 0), len(times) - 1)
        if idx != self.sldPreviewTime.value():
            self.sldPreviewTime.setValue(idx)

    # ------------------------------------------------------------------
    # Export to SimPhant JointMotions & Post-Solve Effort Check / Plotting
    # ------------------------------------------------------------------
    def export_trajectory_motions_from_ui(self):
        if self.chain is None or self.last_trajectory is None:
            return
        self.stop_trajectory_preview_playback()
        act_mode = self.cmbActuationMode.currentData() if hasattr(self, 'cmbActuationMode') else "kinematic"
        try:
            motions = self.chain.export_trajectory_to_motions(
                self.last_trajectory,
                app=self.app,
                sync_sim_time=self.chkSyncSimTime.isChecked(),
                lock_undriven_joints=self.chkHoldUndrivenJoints.isChecked(),
                control_mode=act_mode,
            )
        except Exception as exc:
            QMessageBox.critical(self, "Export Motions Error", f"Failed to export JointMotions:\n{exc}")
            return

        # Refresh Tab 1 Kp/Kd spinboxes in case unset joints were auto-initialized
        self._updating_ui = True
        try:
            for w in self._row_widgets:
                jt = w["joint"]
                w["spn_kp"].setValue(float(getattr(jt, 'servo_kp', 0.0)))
                w["spn_kd"].setValue(float(getattr(jt, 'servo_kd', 0.0)))
        finally:
            self._updating_ui = False

        self.zero_all_joints()
        self.sldPreviewTime.blockSignals(True)
        self.sldPreviewTime.setValue(0)
        self.sldPreviewTime.blockSignals(False)
        self.lblPreviewTime.setText(
            f"t = {self.last_trajectory.times[0]:.3f} / {self.last_trajectory.times[-1]:.3f} s"
        )
        m_names = ", ".join(m.name for m in motions[:8])
        if len(motions) > 8:
            m_names += f", ... ({len(motions)} total)"
        mode_tag = "Compliant PD Servos" if act_mode == "pd_servo" else "Kinematic Spline Motions"
        base_name = self.chain.base_body.name
        base_fixed = self.chain.is_base_fixed_to_ground(getattr(self.app, 'joints_list', None))
        has_floor_contact = any(
            getattr(cp, 'enabled', True)
            and (
                (cp.body_i is self.chain.base_body and (cp.body_j.is_ground or getattr(cp.body_j, 'is_static', False)))
                or (cp.body_j is self.chain.base_body and (cp.body_i.is_ground or getattr(cp.body_i, 'is_static', False)))
            )
            for cp in getattr(self.app, 'contact_pairs', [])
        )

        if base_fixed or has_floor_contact:
            self.lblTrajStatus.setStyleSheet(
                "background-color: #d4edda; color: #155724; padding: 6px; font-weight: bold;"
            )
            self.lblTrajStatus.setText(
                f"[OK] Exported {len(motions)} {mode_tag} ({m_names}) relative to Home (q = 0). "
                f"Click SimPhant's 'Solve' button to run dynamic simulation!"
            )
        else:
            self.lblTrajStatus.setStyleSheet(
                "background-color: #fff3cd; color: #856404; padding: 6px; font-weight: bold;"
            )
            self.lblTrajStatus.setText(
                f"[WARN] Exported {len(motions)} {mode_tag} ({m_names}), "
                f"but Base Body '{base_name}' has neither a Fixed Joint to 'Ground' nor a Floor ContactPair!"
            )
            QMessageBox.warning(
                self,
                "Base Body Not Supported on Ground",
                f"JointMotion drivers ({len(motions)}) were exported, "
                f"but the Base Body '{base_name}' is neither constrained to 'Ground' by an enabled Fixed Joint "
                f"nor supported by an enabled Floor ContactPair.\n\n"
                f"Before running the dynamic solver ('Solve'), please constrain '{base_name}' to 'Ground' "
                f"(or add a Floor ContactPair) — otherwise the robot will fall freely under gravity.",
            )

    def _refresh_trajectory_plot(self):
        if not hasattr(self, 'plotTraj'):
            return
        self.plotTraj.clear()
        self.plotTrajLegend = self.plotTraj.addLegend(offset=(8, 8))
        mode = self.cmbTrajPlotMode.currentData()

        palette = [
            "#1f77b4", "#d62728", "#2ca02c", "#ff7f0e",
            "#9467bd", "#8c564b", "#e377c2", "#17becf",
        ]

        if mode == "effort":
            self._plot_last_solve_efforts(palette)
            return
        if mode == "servo_err":
            self._plot_last_solve_tracking_errors(palette)
            return

        if self.last_trajectory is None or self.chain is None:
            self.plotTraj.setLabel('left', "Value")
            return

        times = self.last_trajectory.times
        has_co = (
            self.chain.co_support_chain is not None
            and self.last_trajectory.co_q_traj is not None
            and len(self.last_trajectory.co_q_traj) == len(times)
        )
        if mode == "pos":
            self.plotTraj.setLabel('left', "Joint Position (deg / mm)")
            for k, joint in enumerate(self.chain.active_joints):
                scale = self._unit_scale(joint)
                pen = pg.mkPen(color=palette[k % len(palette)], width=2)
                self.plotTraj.plot(times, self.last_trajectory.q_traj[:, k] * scale, pen=pen, name=joint.name)
            if has_co:
                for k, joint in enumerate(self.chain.co_support_chain.active_joints):
                    scale = self._unit_scale(joint)
                    pen = pg.mkPen(color=palette[k % len(palette)], width=2, style=Qt.PenStyle.DashLine)
                    self.plotTraj.plot(times, self.last_trajectory.co_q_traj[:, k] * scale, pen=pen, name=joint.name)
        elif mode == "vel":
            self.plotTraj.setLabel('left', "Joint Velocity (deg/s / mm/s)")
            for k, joint in enumerate(self.chain.active_joints):
                scale = self._unit_scale(joint)
                pen = pg.mkPen(color=palette[k % len(palette)], width=2)
                self.plotTraj.plot(times, self.last_trajectory.qd_traj[:, k] * scale, pen=pen, name=joint.name)
            if has_co and self.last_trajectory.co_qd_traj is not None:
                for k, joint in enumerate(self.chain.co_support_chain.active_joints):
                    scale = self._unit_scale(joint)
                    pen = pg.mkPen(color=palette[k % len(palette)], width=2, style=Qt.PenStyle.DashLine)
                    self.plotTraj.plot(times, self.last_trajectory.co_qd_traj[:, k] * scale, pen=pen, name=joint.name)
        elif mode == "err":
            self.plotTraj.setLabel('left', "TCP Tracking Error (mm)")
            pen = pg.mkPen(color="#d62728", width=2)
            self.plotTraj.plot(times, self.last_trajectory.pos_err_mm_traj, pen=pen, name="TCP Pos Error (mm)")
            if has_co and self.last_trajectory.co_pos_err_mm_traj is not None:
                pen_co = pg.mkPen(color="#1f77b4", width=2, style=Qt.PenStyle.DashLine)
                self.plotTraj.plot(times, self.last_trajectory.co_pos_err_mm_traj, pen=pen_co, name="Co-Support Closure Error (mm)")

    def check_peak_torques_from_last_solve(self):
        solver = getattr(self.app, 'solver', None)
        if solver is None or getattr(solver, 'simulation_history', None) is None:
            QMessageBox.information(
                self,
                "No Dynamic Simulation Results",
                "Please export the trajectory to JointMotions and click SimPhant's 'Solve' button first."
            )
            return

        try:
            solver.ensure_postprocessed(getattr(self.app, 'simulation_dt', None))
        except Exception as exc:
            QMessageBox.warning(self, "Post-Processing Error", f"Could not extract actuator efforts:\n{exc}")
            return

        idx_eff = self.cmbTrajPlotMode.findData("effort")
        if idx_eff >= 0 and self.cmbTrajPlotMode.currentIndex() != idx_eff:
            self.cmbTrajPlotMode.setCurrentIndex(idx_eff)
        else:
            self._refresh_trajectory_plot()

    def _plot_last_solve_efforts(self, palette):
        self.plotTraj.setLabel('left', "Actuator Effort (Nm / N)")
        solver = getattr(self.app, 'solver', None)
        if (
            self.chain is None
            or solver is None
            or getattr(solver, 'simulation_history', None) is None
        ):
            return

        try:
            solver.ensure_postprocessed(getattr(self.app, 'simulation_dt', None))
        except Exception:
            return

        mot_hist = getattr(solver, 'motion_lambda_history', None)
        if mot_hist is None or mot_hist.shape[1] == 0:
            self._effort_summary_state = "warn"
            self._style_effort_summary_label()
            self.lblEffortSummary.setText("No active JointMotions were present in the last MBSolver run.")
            return

        active_motions = [
            m for m in getattr(self.app, 'motions_list', [])
            if getattr(m, 'enabled', True)
            and getattr(m.joint, 'enabled', True)
            and m.joint.body_i.enabled
            and m.joint.body_j.enabled
        ]
        t_arr = (
            solver.time_history
            if getattr(solver, 'time_history', None) is not None
            else np.arange(mot_hist.shape[0], dtype=float) * float(getattr(self.app, 'simulation_dt', 0.01))
        )
        n_rows = min(len(t_arr), mot_hist.shape[0])
        t_arr = t_arr[:n_rows]

        summary_parts = []
        any_overloaded = False
        any_saturated = False

        joint_groups = [(self.chain.active_joints, Qt.PenStyle.SolidLine)]
        if self.chain.co_support_chain is not None:
            joint_groups.append((self.chain.co_support_chain.active_joints, Qt.PenStyle.DashLine))

        for j_list, pen_style in joint_groups:
            for k, joint in enumerate(j_list):
                m_idx = next((i for i, m in enumerate(active_motions) if m.joint is joint or m.joint.name == joint.name), None)
                if m_idx is None or m_idx >= mot_hist.shape[1]:
                    continue
                mot_obj = active_motions[m_idx]
                effort_curve = mot_hist[:n_rows, m_idx]
                pen = pg.mkPen(color=palette[k % len(palette)], width=2, style=pen_style)
                self.plotTraj.plot(t_arr, effort_curve, pen=pen, name=joint.name)

                peak_val = float(np.max(np.abs(effort_curve))) if n_rows > 0 else 0.0
                unit = "Nm" if joint.joint_type == JointType.REVOLUTE else "N"
                rated = (
                    float(getattr(mot_obj, 'effort_limit', 0.0))
                    if getattr(mot_obj, 'is_pd_servo', False) and float(getattr(mot_obj, 'effort_limit', 0.0)) > 1e-6
                    else float(getattr(joint, 'max_effort', 0.0))
                )
                if rated > 1e-6:
                    pct = 100.0 * peak_val / rated
                    if peak_val > rated * 1.002:
                        any_overloaded = True
                        summary_parts.append(f"{joint.name}: {peak_val:.1f}/{rated:.0f}{unit} ({pct:.0f}% OVER!)")
                    elif getattr(mot_obj, 'is_pd_servo', False) and peak_val >= rated * 0.995:
                        any_saturated = True
                        summary_parts.append(f"{joint.name}: {peak_val:.1f}/{rated:.0f}{unit} (SATURATED)")
                    else:
                        summary_parts.append(f"{joint.name}: {peak_val:.1f} {unit} ({pct:.0f}%)")
                else:
                    summary_parts.append(f"{joint.name}: {peak_val:.1f} {unit}")

        if not summary_parts:
            self._effort_summary_state = "warn"
            self.lblEffortSummary.setText("No matching JointMotions found in the last solve for the active chain.")
        elif any_overloaded:
            self._effort_summary_state = "error"
            self.lblEffortSummary.setText("[WARN] Peak Effort Exceeds Rating -- " + " | ".join(summary_parts))
        elif any_saturated:
            self._effort_summary_state = "warn"
            self.lblEffortSummary.setText("[CLIPPED] PD Servo Reached Max Effort Limit -- " + " | ".join(summary_parts))
        else:
            self._effort_summary_state = "ok"
            self.lblEffortSummary.setText("[OK] Peak Actuator Efforts -- " + " | ".join(summary_parts))
        self._style_effort_summary_label()

    def _plot_last_solve_tracking_errors(self, palette):
        """Plots `q_des(t) - q_actual(t)` [deg / mm] from the last MBSolver run across active chain joints."""
        self.plotTraj.setLabel('left', "Tracking Error q_des − q_act (deg / mm)")
        solver = getattr(self.app, 'solver', None)
        if (
            self.chain is None
            or solver is None
            or getattr(solver, 'simulation_history', None) is None
            or len(solver.simulation_history) == 0
        ):
            return

        active_motions = [
            m for m in getattr(self.app, 'motions_list', [])
            if getattr(m, 'enabled', True)
            and getattr(m.joint, 'enabled', True)
            and m.joint.body_i.enabled
            and m.joint.body_j.enabled
        ]
        if not active_motions:
            return

        n_frames = len(solver.simulation_history)
        dt = float(getattr(self.app, 'simulation_dt', 0.01))
        t_arr = (
            np.asarray(solver.time_history, dtype=float)[:n_frames]
            if getattr(solver, 'time_history', None) is not None
            else np.arange(n_frames, dtype=float) * dt
        )

        # Preserve current playback frame state
        cur_pb_idx = min(max(int(getattr(self.app, 'playback_time', 0.0) / max(dt, 1e-9)), 0), n_frames - 1)
        solver.unpack_state(solver.simulation_history[0])
        solver.initialize_motions()

        joint_groups = [(self.chain.active_joints, Qt.PenStyle.SolidLine)]
        if self.chain.co_support_chain is not None:
            joint_groups.append((self.chain.co_support_chain.active_joints, Qt.PenStyle.DashLine))

        matched = []
        for j_list, pen_style in joint_groups:
            for k, joint in enumerate(j_list):
                mot_obj = next((m for m in active_motions if m.joint is joint or m.joint.name == joint.name), None)
                if mot_obj is not None:
                    mot_obj._unwrapped_q = 0.0
                    matched.append((k, joint, mot_obj, pen_style, np.zeros(n_frames, dtype=float)))

        if not matched:
            solver.unpack_state(solver.simulation_history[cur_pb_idx])
            return

        for i in range(n_frames):
            solver.unpack_state(solver.simulation_history[i])
            t_i = float(t_arr[i])
            for _, joint, mot_obj, _, err_arr in matched:
                dq, qd, _, _, _, _ = solver._measure_motion_joint_state(mot_obj)
                if getattr(mot_obj, 'is_pd_servo', False):
                    _, _, q_targ = mot_obj.evaluate_pd_servo(t_i, dq, qd)
                else:
                    q_targ, _, _ = mot_obj.get_kinematics(t_i)
                scale = self._unit_scale(joint)
                err_arr[i] = (q_targ - dq) * scale

        solver.unpack_state(solver.simulation_history[cur_pb_idx])

        err_parts = []
        for k, joint, _, pen_style, err_arr in matched:
            pen = pg.mkPen(color=palette[k % len(palette)], width=2, style=pen_style)
            self.plotTraj.plot(t_arr, err_arr, pen=pen, name=joint.name)
            pk_err = float(np.max(np.abs(err_arr)))
            unit = "°" if joint.joint_type == JointType.REVOLUTE else "mm"
            err_parts.append(f"{joint.name}: {pk_err:.2f}{unit}")

        self._effort_summary_state = "info"
        self.lblEffortSummary.setText("Max Joint Tracking Error |q_des − q_act| -- " + " | ".join(err_parts))
        self._style_effort_summary_label()

    # ------------------------------------------------------------------
    # Step 4 (Tab 3): Whole-Body CoM & ZMP Stability Analyzer UI & 3D Actors
    # ------------------------------------------------------------------
    def _get_checked_zmp_feet(self) -> list[str]:
        if not hasattr(self, 'lstSupportFeet'):
            return []
        checked = []
        for i in range(self.lstSupportFeet.count()):
            it = self.lstSupportFeet.item(i)
            if it is not None and it.checkState() == Qt.CheckState.Checked:
                bname = it.data(Qt.ItemDataRole.UserRole)
                if bname:
                    checked.append(str(bname))
        return checked

    def _populate_zmp_feet_list(self, preserve_checked: bool = True):
        if not hasattr(self, 'lstSupportFeet'):
            return
        prev_checked = set(self._get_checked_zmp_feet()) if preserve_checked else set()

        g_vec = ZMPStabilityAnalyzer.detect_gravity_vector(self.app, fallback_default=True)
        _, _, n_hat, _ = ZMPStabilityAnalyzer.build_ground_frame(g_vec)
        auto_feet, auto_h0_m, mode_desc = ZMPStabilityAnalyzer.auto_detect_support_feet_and_floor(self.app, n_hat)

        use_checked = prev_checked if prev_checked else set(auto_feet)

        self.lstSupportFeet.blockSignals(True)
        self.lstSupportFeet.clear()

        moving_bodies = [
            b for b in self.app.physics_bodies.values()
            if not b.is_ground and getattr(b, 'enabled', True) and not getattr(b, 'is_static', False)
        ]
        # Put auto-detected / checked foot candidates at the top of the list for instant visibility
        auto_set = set(auto_feet)
        ordered = sorted(
            moving_bodies,
            key=lambda b: (0 if (b.name in use_checked or b.name in auto_set) else 1, b.name.lower()),
        )
        for b in ordered:
            item = QListWidgetItem(f"{b.name}  ({float(b.mass):.3f} kg)")
            item.setData(Qt.ItemDataRole.UserRole, b.name)
            item.setFlags(item.flags() | Qt.ItemFlag.ItemIsUserCheckable)
            item.setCheckState(
                Qt.CheckState.Checked if b.name in use_checked else Qt.CheckState.Unchecked
            )
            self.lstSupportFeet.addItem(item)
        self.lstSupportFeet.blockSignals(False)

        if not self._zmp_floor_user_edited:
            self.dsbZmpFloorH0.blockSignals(True)
            self.dsbZmpFloorH0.setValue(float(auto_h0_m) * MMtoM)
            self.dsbZmpFloorH0.blockSignals(False)

        # Default source: if a dynamic solve is already loaded, select "solver", else "preview"
        solver = getattr(self.app, 'solver', None)
        has_dyn = solver is not None and getattr(solver, 'simulation_history', None) is not None
        if not preserve_checked:
            self.cmbZmpSource.blockSignals(True)
            self.cmbZmpSource.setCurrentIndex(0 if has_dyn else 1)
            self.cmbZmpSource.blockSignals(False)

        self._refresh_zmp_preflight_banner(mode_desc_override=mode_desc)

    def auto_detect_zmp_from_ui(self):
        """Re-runs automatic support-foot and ground-plane detection from scene joints/contacts."""
        self._zmp_floor_user_edited = False
        self._populate_zmp_feet_list(preserve_checked=False)
        self._persist_state_to_app()

    def _on_zmp_floor_spinbox_edited(self, _val):
        if self._updating_ui:
            return
        self._zmp_floor_user_edited = True
        self._persist_state_to_app()

    def _on_zmp_feet_item_changed(self, _item):
        if self._updating_ui:
            return
        # Recompute suggested floor elevation if user hasn't manually overridden h0
        if not self._zmp_floor_user_edited:
            checked = self._get_checked_zmp_feet()
            if checked:
                g_vec = ZMPStabilityAnalyzer.detect_gravity_vector(self.app, fallback_default=True)
                _, _, n_hat, _ = ZMPStabilityAnalyzer.build_ground_frame(g_vec)
                mins = []
                for fn in checked:
                    fb = self.app.physics_bodies.get(fn)
                    if fb is not None and getattr(fb, 'mesh', None) is not None and fb.mesh.n_points > 0:
                        vw = fb.cog + (np.asarray(fb.mesh.points, dtype=float) / MMtoM) @ fb.principal_axes.T
                        mins.append(float(np.min(vw @ n_hat)))
                if mins:
                    self.dsbZmpFloorH0.blockSignals(True)
                    self.dsbZmpFloorH0.setValue(min(mins) * MMtoM)
                    self.dsbZmpFloorH0.blockSignals(False)
        self._refresh_zmp_preflight_banner()
        self._persist_state_to_app()

    def _on_zmp_config_changed(self, *_args):
        if self._updating_ui:
            return
        self._refresh_zmp_preflight_banner()
        self._persist_state_to_app()

    def _refresh_zmp_preflight_banner(self, mode_desc_override: str | None = None):
        if not hasattr(self, 'lblZmpPreFlight'):
            return
        has_grav_force = ZMPStabilityAnalyzer.is_gravity_active(self.app)
        g_vec = ZMPStabilityAnalyzer.detect_gravity_vector(self.app, fallback_default=True)
        _, _, n_hat, ax_lbl = ZMPStabilityAnalyzer.build_ground_frame(g_vec)
        if hasattr(self, 'plotZmpFootprint'):
            self.plotZmpFootprint.setLabel('bottom', f"Floor {ax_lbl[0]} (mm)")
            self.plotZmpFootprint.setLabel('left', f"Floor {ax_lbl[1]} (mm)")

        if mode_desc_override is None:
            _, _, mode_desc = ZMPStabilityAnalyzer.auto_detect_support_feet_and_floor(self.app, n_hat)
        else:
            mode_desc = mode_desc_override

        checked_feet = self._get_checked_zmp_feet()
        moving_bodies = [
            b for b in self.app.physics_bodies.values()
            if not b.is_ground and getattr(b, 'enabled', True) and not getattr(b, 'is_static', False)
        ]
        tot_m = sum(float(b.mass) for b in moving_bodies)
        feet_m = sum(
            float(self.app.physics_bodies[fn].mass)
            for fn in checked_feet
            if fn in self.app.physics_bodies
        )
        feet_pct = (100.0 * feet_m / tot_m) if tot_m > 1e-9 else 0.0

        grav_txt = (
            f"Gravity: [{g_vec[0]:.2f}, {g_vec[1]:.2f}, {g_vec[2]:.2f}] m/s²"
            if has_grav_force
            else "Gravity: [WARN: Gravity is currently DISABLED]"
        )
        notes = []
        warn = not has_grav_force or len(checked_feet) == 0
        src = self.cmbZmpSource.currentData()
        if len(checked_feet) == 0:
            notes.append("Check at least 1 Support Foot body!")
        if src == "preview" and len(checked_feet) >= 2 and (self.chain is None or self.chain.co_support_chain is None):
            warn = True
            notes.append(
                "Tip: Select the 2nd foot in 'Pinned Co-Support' above so Tab 2 Preview solves both legs together."
            )
        if feet_pct > 15.0:
            notes.append(f"Note: Support feet are {feet_pct:.1f}% of robot mass ({feet_m:.2f}/{tot_m:.2f} kg).")

        extra = ("  |  " + " ".join(notes)) if notes else ""
        self._zmp_preflight_state = "warn" if warn else "ok"
        c = self._theme_colors()
        pf_col = c["orange"] if warn else c["blue"]
        self.lblZmpPreFlight.setStyleSheet(f"color: {pf_col}; font-size: 11px; font-weight: bold;")
        self.lblZmpPreFlight.setText(
            f"Pre-Flight: {grav_txt}  |  Detected: {mode_desc}  |  "
            f"Selected Feet: {len(checked_feet)} ({feet_m:.2f} / {tot_m:.2f} kg){extra}"
        )

    def analyze_zmp_from_ui(self) -> ZMPStabilityResult | None:
        """Runs Step 4 Whole-Body CoM & ZMP Stability Analysis on the selected motion source."""
        checked_feet = self._get_checked_zmp_feet()
        if not checked_feet:
            QMessageBox.warning(
                self,
                "No Support Feet Selected",
                "Please check at least one Support Foot body (or click 'Auto-Detect Feet & Floor').",
            )
            return None

        floor_h0_m = float(self.dsbZmpFloorH0.value()) / MMtoM
        src = self.cmbZmpSource.currentData() or "solver"

        try:
            g_vec = ZMPStabilityAnalyzer.detect_gravity_vector(self.app)
            _, _, n_hat, _ = ZMPStabilityAnalyzer.build_ground_frame(g_vec)
            _, _, mode_desc = ZMPStabilityAnalyzer.auto_detect_support_feet_and_floor(self.app, n_hat)
            if src == "solver":
                res = ZMPStabilityAnalyzer.analyze_from_solver(
                    self.app, checked_feet, floor_h0_m, support_mode_desc=mode_desc
                )
            else:
                if self.last_trajectory is None and len(self._waypoints) >= 2 and self.chain is not None:
                    self.solve_trajectory_from_ui()
                res = ZMPStabilityAnalyzer.analyze_from_trajectory_preview(
                    self.app, self.chain, self.last_trajectory, checked_feet, floor_h0_m, support_mode_desc=mode_desc
                )
        except Exception as exc:
            QMessageBox.warning(self, "CoM & ZMP Stability Analysis", str(exc))
            return None

        self.last_zmp_result = res
        self._zmp_current_idx = 0

        if res.is_stable and res.flight_frames == 0:
            self.lblZmpSummary.setStyleSheet(
                "background-color: #d4edda; color: #155724; padding: 6px; font-weight: bold;"
            )
        elif res.is_stable and res.flight_frames > 0:
            self.lblZmpSummary.setStyleSheet(
                "background-color: #fff3cd; color: #856404; padding: 6px; font-weight: bold;"
            )
        else:
            self.lblZmpSummary.setStyleSheet(
                "background-color: #f8d7da; color: #721c24; padding: 6px; font-weight: bold;"
            )
        self.lblZmpSummary.setText(res.summary_message)

        n_frames = len(res.times)
        self.sldZmpTime.blockSignals(True)
        self.sldZmpTime.setRange(0, max(0, n_frames - 1))
        self.sldZmpTime.setValue(0)
        self.sldZmpTime.blockSignals(False)
        self.sldZmpTime.setEnabled(n_frames > 1)

        self._refresh_zmp_footprint_plot()
        self._refresh_zmp_history_plot()
        self._rebuild_zmp_3d_actors(render=False)

        # Sync to current playback time (if solver source) or t = 0
        init_t = (
            float(getattr(self.app, 'playback_time', 0.0))
            if src == "solver"
            else float(res.times[0])
        )
        self.sync_zmp_to_time(init_t, render_3d=True, sync_slider=True)
        return res

    def _refresh_zmp_footprint_plot(self):
        if not hasattr(self, 'plotZmpFootprint'):
            return
        self.plotZmpFootprint.clear()
        self.plotZmpFootprintLegend = self.plotZmpFootprint.addLegend(offset=(8, 8))
        self._zmp_fp_com_pt = None
        self._zmp_fp_zmp_pt = None
        self._zmp_fp_poly_curve = None

        res = self.last_zmp_result
        if res is None:
            return

        ax0, ax1, _ = res.axis_labels
        self.plotZmpFootprint.setLabel('bottom', f"Floor {ax0} (mm)")
        self.plotZmpFootprint.setLabel('left', f"Floor {ax1} (mm)")

        # 1. Individual foot sole outlines at t = 0
        for idx_f, (fname, hull_2d) in enumerate(res.foot_outlines_t0_mm.items()):
            if hull_2d is None or len(hull_2d) < 2:
                continue
            closed = np.vstack((hull_2d, hull_2d[0]))
            pen_f = pg.mkPen(color="#6c757d", width=1.6)
            self.plotZmpFootprint.plot(
                closed[:, 0], closed[:, 1], pen=pen_f,
                name=("Foot Soles" if idx_f == 0 else None),
            )

        # 2. Active convex support polygon P(t)
        poly0 = res.support_polygons_2d_mm[0] if res.support_polygons_2d_mm else None
        if poly0 is not None and len(poly0) >= 2:
            closed_p = np.vstack((poly0, poly0[0]))
        else:
            closed_p = np.zeros((0, 2))
        pen_poly = pg.mkPen(color="#2ea043", width=2.5, style=Qt.PenStyle.DashLine)
        self._zmp_fp_poly_curve = self.plotZmpFootprint.plot(
            closed_p[:, 0], closed_p[:, 1], pen=pen_poly, name="Support Polygon P(t)"
        )

        # 3. CoM floor projection trajectory
        pen_com = pg.mkPen(color="#0077b6", width=2.4)
        self.plotZmpFootprint.plot(
            res.com_2d_mm[:, 0], res.com_2d_mm[:, 1], pen=pen_com, name="CoM Projection"
        )

        # 4. ZMP trajectory (full continuous line + red markers on outside-polygon frames)
        valid_zmp = np.isfinite(res.zmp_2d_mm[:, 0]) & np.isfinite(res.zmp_2d_mm[:, 1])
        if np.any(valid_zmp):
            pen_zmp = pg.mkPen(color="#d97706", width=2.2)
            self.plotZmpFootprint.plot(
                res.zmp_2d_mm[:, 0], res.zmp_2d_mm[:, 1],
                pen=pen_zmp, connect="finite", name="ZMP Trajectory",
            )
        bad_mask = valid_zmp & (res.zmp_margin_mm < 0.0)
        if np.any(bad_mask):
            self.plotZmpFootprint.plot(
                res.zmp_2d_mm[bad_mask, 0], res.zmp_2d_mm[bad_mask, 1],
                pen=None, symbol='x', symbolSize=8, symbolPen='#d62728', symbolBrush='#d62728',
                name="Tipping (ZMP Outside)",
            )

        # 4b. Measured Contact Center of Pressure (CoP) if Floor ContactPairs were active
        if res.cop_2d_mm is not None:
            valid_cop = np.isfinite(res.cop_2d_mm[:, 0]) & np.isfinite(res.cop_2d_mm[:, 1])
            if np.any(valid_cop):
                pen_cop = pg.mkPen(color="#9c36b5", width=2.0, style=Qt.PenStyle.DashLine)
                self.plotZmpFootprint.plot(
                    res.cop_2d_mm[:, 0], res.cop_2d_mm[:, 1],
                    pen=pen_cop, connect="finite", name="Measured Contact CoP",
                )

        # 5. Live current-frame markers
        self._zmp_fp_com_pt = self.plotZmpFootprint.plot(
            [res.com_2d_mm[0, 0]], [res.com_2d_mm[0, 1]],
            pen=None, symbol='o', symbolSize=10,
            symbolPen=pg.mkPen('#023e8a', width=1.5), symbolBrush='#00b4d8',
            name="CoM(t)",
        )
        z0 = res.zmp_2d_mm[0]
        zx = [z0[0]] if np.isfinite(z0[0]) else []
        zy = [z0[1]] if np.isfinite(z0[1]) else []
        self._zmp_fp_zmp_pt = self.plotZmpFootprint.plot(
            zx, zy,
            pen=None, symbol='d', symbolSize=12,
            symbolPen=pg.mkPen('#111111', width=1.5), symbolBrush='#2ea043',
            name="ZMP(t)",
        )

    def _refresh_zmp_history_plot(self):
        if not hasattr(self, 'plotZmpHistory'):
            return
        self.plotZmpHistory.clear()
        self.plotZmpHistoryLegend = self.plotZmpHistory.addLegend(offset=(8, 8))
        self._zmp_time_cursor = None

        res = self.last_zmp_result
        if res is None:
            return

        t = res.times
        mode = self.cmbZmpPlotMode.currentData() or "margin"
        ax0, ax1, _ = res.axis_labels

        if mode == "margin":
            self.plotZmpHistory.setLabel('left', "Signed Edge Distance (mm)")
            zero_line = pg.InfiniteLine(pos=0.0, angle=0, pen=pg.mkPen('#d62728', width=2, style=Qt.PenStyle.DashLine))
            self.plotZmpHistory.addItem(zero_line)
            self.plotZmpHistory.plot(
                t, res.com_margin_mm,
                pen=pg.mkPen('#0077b6', width=2, style=Qt.PenStyle.DashLine),
                connect="finite", name="Static CoM Margin (mm)",
            )
            self.plotZmpHistory.plot(
                t, res.zmp_margin_mm,
                pen=pg.mkPen('#2ea043', width=2.6),
                connect="finite", name="Dynamic ZMP Margin (mm)  [> 0 Stable]",
            )
            bad = np.isfinite(res.zmp_margin_mm) & (res.zmp_margin_mm < 0.0)
            if np.any(bad):
                self.plotZmpHistory.plot(
                    t[bad], res.zmp_margin_mm[bad],
                    pen=None, symbol='o', symbolSize=6, symbolPen='#d62728', symbolBrush='#d62728',
                    name="Unstable (< 0 mm)",
                )
        elif mode in ("u1", "u2"):
            col = 0 if mode == "u1" else 1
            lbl = ax0 if col == 0 else ax1
            self.plotZmpHistory.setLabel('left', f"Floor {lbl} Coordinate (mm)")
            # Polygon min / max bounds along axis
            p_min = np.array([
                float(np.min(p[:, col])) if (p is not None and len(p) > 0) else np.nan
                for p in res.support_polygons_2d_mm
            ])
            p_max = np.array([
                float(np.max(p[:, col])) if (p is not None and len(p) > 0) else np.nan
                for p in res.support_polygons_2d_mm
            ])
            b_pen = pg.mkPen('#6c757d', width=1.8, style=Qt.PenStyle.DashLine)
            self.plotZmpHistory.plot(t, p_max, pen=b_pen, connect="finite", name=f"Polygon Max {lbl} Bound")
            self.plotZmpHistory.plot(t, p_min, pen=b_pen, connect="finite", name=f"Polygon Min {lbl} Bound")
            self.plotZmpHistory.plot(
                t, res.com_2d_mm[:, col], pen=pg.mkPen('#0077b6', width=2.2), name=f"CoM {lbl} (mm)"
            )
            self.plotZmpHistory.plot(
                t, res.zmp_lipm_2d_mm[:, col],
                pen=pg.mkPen('#9467bd', width=1.8, style=Qt.PenStyle.DotLine),
                connect="finite", name=f"Point-Mass LIPM ZMP {lbl} (mm)",
            )
            self.plotZmpHistory.plot(
                t, res.zmp_2d_mm[:, col],
                pen=pg.mkPen('#d97706', width=2.5),
                connect="finite", name=f"Full Whole-Body ZMP {lbl} (mm)",
            )
            if res.cop_2d_mm is not None and np.any(np.isfinite(res.cop_2d_mm[:, col])):
                self.plotZmpHistory.plot(
                    t, res.cop_2d_mm[:, col],
                    pen=pg.mkPen('#9c36b5', width=2.0, style=Qt.PenStyle.DashLine),
                    connect="finite", name=f"Measured Contact CoP {lbl} (mm)",
                )
        elif mode == "grf":
            self.plotZmpHistory.setLabel('left', "Vertical Force (N)")
            w_N = res.total_mass_kg * 9.81
            self.plotZmpHistory.addItem(
                pg.InfiniteLine(pos=w_N, angle=0, pen=pg.mkPen('#6c757d', width=1.5, style=Qt.PenStyle.DotLine))
            )
            self.plotZmpHistory.plot(
                t, res.fn_total_N, pen=pg.mkPen('#1f77b4', width=2.5), name="Total Inertial Normal Load F_n (N)"
            )
            foot_pal = ["#2ca02c", "#ff7f0e", "#d62728", "#9467bd"]
            for k, (fname, f_arr) in enumerate(res.foot_normal_forces_N.items()):
                self.plotZmpHistory.plot(
                    t[:len(f_arr)], f_arr,
                    pen=pg.mkPen(foot_pal[k % len(foot_pal)], width=2.0, style=Qt.PenStyle.DashLine),
                    name=f"Contact F_n: {fname} (N)",
                )

        cur_t = float(t[min(self._zmp_current_idx, len(t) - 1)])
        self._zmp_time_cursor = pg.InfiniteLine(
            pos=cur_t, angle=90, pen=pg.mkPen('#111111', width=1.5, style=Qt.PenStyle.DashDotLine)
        )
        self.plotZmpHistory.addItem(self._zmp_time_cursor)

    # ------------------------------------------------------------------
    # 3D Viewport CoM, Plumb Line, Support Polygon & ZMP Marker Actors
    # ------------------------------------------------------------------
    def clear_zmp_3d_actors(self, render: bool = False):
        plotter = getattr(self.app, 'plotter', None)
        actors_to_remove = list(self._zmp_3d_static_actors)
        for dyn_act in (
            self._zmp_com_actor,
            self._zmp_marker_actor,
            self._zmp_plumb_actor,
            self._zmp_dyn_poly_actor,
        ):
            if dyn_act is not None:
                actors_to_remove.append(dyn_act)

        if plotter is not None and actors_to_remove:
            for act in actors_to_remove:
                try:
                    plotter.remove_actor(act)
                except Exception:
                    pass
            if render:
                plotter.render()

        self._zmp_3d_static_actors.clear()
        self._zmp_com_actor = None
        self._zmp_marker_actor = None
        self._zmp_plumb_poly = None
        self._zmp_plumb_actor = None
        self._zmp_dyn_poly_actor = None
        self._zmp_last_poly_pts = None

    def _on_show_3d_zmp_toggled(self, checked: bool):
        if checked and self.last_zmp_result is not None:
            self._rebuild_zmp_3d_actors(render=False)
            t_cur = float(self.last_zmp_result.times[min(self._zmp_current_idx, len(self.last_zmp_result.times) - 1)])
            self.sync_zmp_to_time(t_cur, render_3d=True, sync_slider=False)
        else:
            self.clear_zmp_3d_actors(render=True)
        self._persist_state_to_app()

    @staticmethod
    def _poly2d_mm_to_world3d_mm(poly_2d_mm: np.ndarray, res: ZMPStabilityResult, lift_mm: float = 0.8) -> np.ndarray:
        """Maps 2D floor coordinates `(K, 2)` in mm into closed 3D world polyline points `(K+1, 3)` in mm."""
        closed = np.vstack((poly_2d_mm, poly_2d_mm[0]))
        h_mm = float(res.floor_h0_m) * MMtoM + lift_mm
        return (
            closed[:, 0:1] * res.e1_hat[None, :]
            + closed[:, 1:2] * res.e2_hat[None, :]
            + h_mm * res.n_hat[None, :]
        )

    def _rebuild_zmp_3d_actors(self, render: bool = False):
        self.clear_zmp_3d_actors(render=False)
        res = self.last_zmp_result
        if res is None or not hasattr(self, 'chkShow3DZmp') or not self.chkShow3DZmp.isChecked():
            return
        plotter = getattr(self.app, 'plotter', None)
        if plotter is None:
            return

        base_scale = self.app.rframes[0].base_scale if getattr(self.app, 'rframes', None) else 15.0
        com_radius = max(float(base_scale) * 0.22, 6.0)
        zmp_radius = max(float(base_scale) * 0.18, 5.0)
        h_mm = float(res.floor_h0_m) * MMtoM + 0.8

        # 1. Static floor CoM trace & ZMP trace polylines
        if len(res.com_2d_mm) >= 2:
            com_floor_pts = (
                res.com_2d_mm[:, 0:1] * res.e1_hat[None, :]
                + res.com_2d_mm[:, 1:2] * res.e2_hat[None, :]
                + h_mm * res.n_hat[None, :]
            )
            if float(np.max(np.linalg.norm(np.diff(com_floor_pts, axis=0), axis=1))) > 0.2:
                act_ct = plotter.add_mesh(
                    pv.lines_from_points(com_floor_pts),
                    color="#00b4d8", line_width=2.5, pickable=False, reset_camera=False, render=False,
                )
                self._zmp_3d_static_actors.append(act_ct)

        valid_z = np.isfinite(res.zmp_2d_mm[:, 0]) & np.isfinite(res.zmp_2d_mm[:, 1])
        if int(np.sum(valid_z)) >= 2:
            z_pts = (
                res.zmp_2d_mm[valid_z, 0:1] * res.e1_hat[None, :]
                + res.zmp_2d_mm[valid_z, 1:2] * res.e2_hat[None, :]
                + (h_mm + 0.3) * res.n_hat[None, :]
            )
            if float(np.max(np.linalg.norm(np.diff(z_pts, axis=0), axis=1))) > 0.2:
                act_zt = plotter.add_mesh(
                    pv.lines_from_points(z_pts),
                    color="#f59f00", line_width=2.5, pickable=False, reset_camera=False, render=False,
                )
                self._zmp_3d_static_actors.append(act_zt)

        # 2. Support Polygon 3D loop (rebuilt only when polygon vertices actually change)
        poly0 = res.support_polygons_2d_mm[0] if res.support_polygons_2d_mm else None
        if poly0 is not None and len(poly0) >= 3:
            pts3d = self._poly2d_mm_to_world3d_mm(poly0, res, lift_mm=1.0)
            self._zmp_dyn_poly_actor = plotter.add_mesh(
                pv.lines_from_points(pts3d),
                color="#2ea043", line_width=4.0, pickable=False, reset_camera=False, render=False,
            )
            self._zmp_last_poly_pts = poly0

        # 3. Dynamic CoM Sphere (origin-centered so SetPosition moves it in O(1))
        sph_com = pv.Sphere(radius=com_radius, center=(0.0, 0.0, 0.0), theta_resolution=18, phi_resolution=18)
        self._zmp_com_actor = plotter.add_mesh(
            sph_com, color="#00b4d8", pickable=False, reset_camera=False, render=False
        )

        # 4. Dynamic Plumb Line from 3D CoM straight down to floor projection
        c0_mm = res.com_3d_m[0] * MMtoM
        c0_proj_mm = (
            res.com_2d_mm[0, 0] * res.e1_hat
            + res.com_2d_mm[0, 1] * res.e2_hat
            + h_mm * res.n_hat
        )
        self._zmp_plumb_poly = pv.Line(c0_mm, c0_proj_mm)
        self._zmp_plumb_actor = plotter.add_mesh(
            self._zmp_plumb_poly, color="#00b4d8", line_width=2.0, pickable=False, reset_camera=False, render=False
        )

        # 5. Dynamic ZMP Sphere on floor (color changes Green / Amber / Red by stability margin)
        sph_zmp = pv.Sphere(radius=zmp_radius, center=(0.0, 0.0, 0.0), theta_resolution=18, phi_resolution=18)
        self._zmp_marker_actor = plotter.add_mesh(
            sph_zmp, color="#2ea043", pickable=False, reset_camera=False, render=False
        )

        if render:
            plotter.render()

    def sync_zmp_to_time(self, t_sec: float, render_3d: bool = False, sync_slider: bool = True):
        """Updates 2D Footprint markers, time cursor, and 3D CoM/ZMP/Polygon actors for timestamp `t_sec`."""
        res = self.last_zmp_result
        if res is None or len(res.times) == 0:
            return

        idx = int(np.searchsorted(res.times, float(t_sec)))
        if idx >= len(res.times):
            idx = len(res.times) - 1
        elif idx > 0 and abs(res.times[idx - 1] - t_sec) < abs(res.times[idx] - t_sec):
            idx -= 1
        self._zmp_current_idx = idx

        t_val = float(res.times[idx])
        z_margin = float(res.zmp_margin_mm[idx])
        is_flight = bool(res.flight_mask[idx])

        if sync_slider and hasattr(self, 'sldZmpTime'):
            self.sldZmpTime.blockSignals(True)
            self.sldZmpTime.setValue(idx)
            self.sldZmpTime.blockSignals(False)

        if hasattr(self, 'lblZmpTime'):
            if is_flight or not np.isfinite(z_margin):
                self.lblZmpTime.setText(f"t = {t_val:.3f} s | FLIGHT (Unloaded)")
            else:
                tag = "STABLE" if z_margin >= 0.0 else "TIPPING!"
                self.lblZmpTime.setText(f"t = {t_val:.3f} s | Margin: {z_margin:+.1f} mm ({tag})")

        # Determine marker semantic color
        if is_flight or not np.isfinite(z_margin):
            zmp_hex = "#8c959f"
            zmp_rgb = (0.55, 0.58, 0.62)
        elif z_margin < 0.0:
            zmp_hex = "#ff4d4f"
            zmp_rgb = (1.0, 0.30, 0.31)
        elif z_margin < 15.0:
            zmp_hex = "#ffb86c"
            zmp_rgb = (1.0, 0.72, 0.42)
        else:
            zmp_hex = "#2ea043"
            zmp_rgb = (0.18, 0.63, 0.26)

        # Update 2D Footprint live markers
        if self._zmp_fp_com_pt is not None:
            self._zmp_fp_com_pt.setData([res.com_2d_mm[idx, 0]], [res.com_2d_mm[idx, 1]])
        if self._zmp_fp_zmp_pt is not None:
            z2 = res.zmp_2d_mm[idx]
            if np.isfinite(z2[0]) and np.isfinite(z2[1]):
                self._zmp_fp_zmp_pt.setData([z2[0]], [z2[1]], symbolBrush=zmp_hex)
            else:
                self._zmp_fp_zmp_pt.setData([], [])
        if self._zmp_fp_poly_curve is not None and idx < len(res.support_polygons_2d_mm):
            poly_i = res.support_polygons_2d_mm[idx]
            if poly_i is not None and len(poly_i) >= 2:
                closed_p = np.vstack((poly_i, poly_i[0]))
                self._zmp_fp_poly_curve.setData(closed_p[:, 0], closed_p[:, 1])
        if self._zmp_time_cursor is not None:
            self._zmp_time_cursor.setPos(t_val)

        # Update 3D Viewport actors in O(1)
        plotter = getattr(self.app, 'plotter', None)
        if plotter is not None and hasattr(self, 'chkShow3DZmp') and self.chkShow3DZmp.isChecked():
            if self._zmp_com_actor is None:
                self._rebuild_zmp_3d_actors(render=False)

            if self._zmp_com_actor is not None:
                c3_mm = res.com_3d_m[idx] * MMtoM
                self._zmp_com_actor.SetPosition(float(c3_mm[0]), float(c3_mm[1]), float(c3_mm[2]))

                if self._zmp_plumb_poly is not None:
                    h_mm = float(res.floor_h0_m) * MMtoM + 0.8
                    c_proj_mm = (
                        res.com_2d_mm[idx, 0] * res.e1_hat
                        + res.com_2d_mm[idx, 1] * res.e2_hat
                        + h_mm * res.n_hat
                    )
                    self._zmp_plumb_poly.points[0] = c3_mm
                    self._zmp_plumb_poly.points[1] = c_proj_mm
                    self._zmp_plumb_poly.Modified()

            if self._zmp_marker_actor is not None:
                z3_m = res.zmp_3d_m[idx]
                if not is_flight and np.all(np.isfinite(z3_m)):
                    z3_mm = z3_m * MMtoM + 1.2 * res.n_hat
                    self._zmp_marker_actor.SetVisibility(True)
                    self._zmp_marker_actor.SetPosition(float(z3_mm[0]), float(z3_mm[1]), float(z3_mm[2]))
                    try:
                        self._zmp_marker_actor.GetProperty().SetColor(*zmp_rgb)
                    except Exception:
                        pass
                else:
                    self._zmp_marker_actor.SetVisibility(False)

            poly_i = res.support_polygons_2d_mm[idx] if idx < len(res.support_polygons_2d_mm) else None
            if poly_i is not None and poly_i is not self._zmp_last_poly_pts and len(poly_i) >= 3:
                if self._zmp_dyn_poly_actor is not None:
                    try:
                        plotter.remove_actor(self._zmp_dyn_poly_actor)
                    except Exception:
                        pass
                pts3d = self._poly2d_mm_to_world3d_mm(poly_i, res, lift_mm=1.0)
                self._zmp_dyn_poly_actor = plotter.add_mesh(
                    pv.lines_from_points(pts3d),
                    color="#2ea043", line_width=4.0, pickable=False, reset_camera=False, render=False,
                )
                self._zmp_last_poly_pts = poly_i

            if render_3d:
                plotter.render()

    def _on_zmp_slider_changed(self, frame_idx: int):
        if self._updating_ui or self.last_zmp_result is None:
            return
        res = self.last_zmp_result
        if frame_idx < 0 or frame_idx >= len(res.times):
            return
        t_cur = float(res.times[frame_idx])

        if res.source_label.startswith("Last Dynamic Solve"):
            solver = getattr(self.app, 'solver', None)
            if solver is not None and getattr(solver, 'simulation_history', None) is not None and hasattr(self.app, 'render_playback_frame'):
                self.app.playback_time = t_cur
                self.app.render_playback_frame()
                return
        elif res.source_label == "Tab 2 Kinematic Preview" and self.last_trajectory is not None and self.chain is not None:
            if frame_idx < len(self.last_trajectory.q_traj):
                self.sldPreviewTime.blockSignals(True)
                self.sldPreviewTime.setValue(frame_idx)
                self.sldPreviewTime.blockSignals(False)
                self.lblPreviewTime.setText(f"t = {t_cur:.3f} / {float(self.last_trajectory.times[-1]):.3f} s")
                co_q_f = (
                    self.last_trajectory.co_q_traj[frame_idx]
                    if self.last_trajectory.co_q_traj is not None and frame_idx < len(self.last_trajectory.co_q_traj)
                    else None
                )
                self.sync_zmp_to_time(t_cur, render_3d=False, sync_slider=False)
                self._apply_q_and_sync_ui(self.last_trajectory.q_traj[frame_idx], co_q=co_q_f)
                return

        self.sync_zmp_to_time(t_cur, render_3d=True, sync_slider=False)

    def on_external_playback_time(self, playback_time_s: float):
        """Hook called by `PhysicsEngineMain.render_playback_frame` / `export_video` during dynamic playback."""
        if self.last_zmp_result is None:
            return
        if not self.last_zmp_result.source_label.startswith("Last Dynamic Solve"):
            return
        if not self.is_workbench_open() and self._zmp_com_actor is None:
            return
        self.sync_zmp_to_time(playback_time_s, render_3d=False, sync_slider=True)

    def on_dynamic_solve_completed(self):
        """Hook called when `MBSolver` finishes a new dynamic simulation."""
        if hasattr(self, 'cmbZmpSource'):
            idx_sol = self.cmbZmpSource.findData("solver")
            if idx_sol >= 0:
                self.cmbZmpSource.blockSignals(True)
                self.cmbZmpSource.setCurrentIndex(idx_sol)
                self.cmbZmpSource.blockSignals(False)
        self._refresh_zmp_preflight_banner()

    # ------------------------------------------------------------------
    # Project Save / Load Serialization (Tab 2 Waypoints & Settings)
    # ------------------------------------------------------------------
    def _persist_state_to_app(self):
        if self.app is not None:
            self.app.robotics_project_state = self.export_project_state()

    def export_project_state(self) -> dict:
        """Serializes active chain selection, planner settings, Tab 2 waypoints, and Tab 3 ZMP config for `.mbd` saving."""
        self._sync_waypoints_from_table()
        waypoints_data = []
        for wp in self._waypoints:
            waypoints_data.append({
                "time_s": float(wp.time_s),
                "pos_m": np.asarray(wp.pos_m, dtype=float).tolist(),
                "rot_mat": np.asarray(wp.rot_mat, dtype=float).tolist(),
                "segment_type": str(wp.segment_type),
                "label": str(wp.label),
            })
        return {
            "base_body": self.cmbBaseBody.currentData() or "",
            "ee_body": self.cmbEEBody.currentData() or "",
            "tcp_rf": self.cmbTCPRF.currentData() or "__EE_COG__",
            "co_support_body": self.cmbCoSupportBody.currentData() if hasattr(self, 'cmbCoSupportBody') else "",
            "ik_mode": self.cmbIKMode.currentData() or "6D",
            "servo_bandwidth_hz": float(self.cmbServoBandwidth.currentData() or 6.0) if hasattr(self, 'cmbServoBandwidth') else 6.0,
            "timing_mode": self.cmbTimingMode.currentData() or "quintic_stop",
            "sample_rate_hz": int(self.spnSampleRateHz.value()),
            "sync_sim_time": bool(self.chkSyncSimTime.isChecked()),
            "hold_undriven_joints": bool(self.chkHoldUndrivenJoints.isChecked()) if hasattr(self, 'chkHoldUndrivenJoints') else False,
            "actuation_mode": self.cmbActuationMode.currentData() if hasattr(self, 'cmbActuationMode') else "kinematic",
            "show_3d_path": bool(self.chkShow3DPath.isChecked()),
            "zmp_source": self.cmbZmpSource.currentData() if hasattr(self, 'cmbZmpSource') else "solver",
            "zmp_feet": self._get_checked_zmp_feet(),
            "zmp_floor_h0_mm": float(self.dsbZmpFloorH0.value()) if hasattr(self, 'dsbZmpFloorH0') else 0.0,
            "zmp_floor_user_edited": bool(self._zmp_floor_user_edited),
            "zmp_show_3d": bool(self.chkShow3DZmp.isChecked()) if hasattr(self, 'chkShow3DZmp') else True,
            "waypoints": waypoints_data,
        }

    def is_active_chain_valid_in_scene(self) -> bool:
        """Returns True iff `self.chain` (and any co-support chain) references live, enabled scene bodies & joints."""
        if self.chain is None or self.app is None:
            return False
        bodies_map = getattr(self.app, 'physics_bodies', {})
        joints_set = set(getattr(self.app, 'joints_list', []))
        chains_to_check = [self.chain]
        if self.chain.co_support_chain is not None:
            chains_to_check.append(self.chain.co_support_chain)
        for ch in chains_to_check:
            for b in ch.chain_bodies:
                if bodies_map.get(b.name) is not b or not getattr(b, 'enabled', True):
                    return False
            for st in ch.chain_steps:
                if st.joint not in joints_set or not getattr(st.joint, 'enabled', True):
                    return False
        return True

    def on_dynamic_results_invalidated(self):
        """Clears dynamic-solver-dependent curves and ZMP overlays when `app.solver` is invalidated."""
        if self.last_zmp_result is not None and self.last_zmp_result.source_label.startswith("Last Dynamic Solve"):
            self.last_zmp_result = None
            self._zmp_current_idx = 0
            self.clear_zmp_3d_actors(render=False)
            self._refresh_zmp_footprint_plot()
            self._refresh_zmp_history_plot()
            if hasattr(self, 'sldZmpTime'):
                self.sldZmpTime.blockSignals(True)
                self.sldZmpTime.setRange(0, 0)
                self.sldZmpTime.setValue(0)
                self.sldZmpTime.blockSignals(False)
                self.sldZmpTime.setEnabled(False)
            if hasattr(self, 'lblZmpTime'):
                self.lblZmpTime.setText("t = 0.000 s | Margin: --")
            if hasattr(self, 'lblZmpSummary'):
                self.lblZmpSummary.setStyleSheet(
                    "background-color: #f8f9fa; color: #111111; padding: 6px; font-weight: bold;"
                )
                self.lblZmpSummary.setText(
                    "Ready. Run a dynamic simulation (or solve a Tab 2 dual-leg trajectory) and click 'Analyze CoM & ZMP Stability'."
                )
        if hasattr(self, 'cmbTrajPlotMode') and self.cmbTrajPlotMode.currentData() in ("effort", "servo_err"):
            self._refresh_trajectory_plot()
            self._effort_summary_state = "info"
            self.lblEffortSummary.setText(
                "Actuator Effort Check: Run SimPhant's 'Solve' after exporting JointMotions, then click 'Check Peak Torques'."
            )
            self._style_effort_summary_label()
        self._refresh_zmp_preflight_banner()

    def reset_for_new_project(self, render_3d: bool = False):
        """Resets all Tabs (1, 2, 3), tables, plots, banners, and 3D preview/ZMP actors to clean initial defaults."""
        self._fk_coalesce_timer.stop()
        self._ik_coalesce_timer.stop()
        self.stop_trajectory_preview_playback()
        self._resume_gc_if_paused()
        self.clear_3d_preview_actors(render=False)
        self.clear_zmp_3d_actors(render=render_3d)

        self._updating_ui = True
        try:
            # --- Top Bar & Tab 1 ---
            self.chain = None
            self._row_widgets = []
            self._has_saturated_highlights = False
            self._chain_summary_state = "info"

            for cmb in (self.cmbBaseBody, self.cmbEEBody, self.cmbTCPRF, self.cmbTargetRF):
                cmb.blockSignals(True)
                cmb.clear()
                cmb.blockSignals(False)

            if hasattr(self, 'cmbCoSupportBody'):
                self.cmbCoSupportBody.blockSignals(True)
                self.cmbCoSupportBody.clear()
                self.cmbCoSupportBody.addItem("<None — Single Chain>", "")
                self.cmbCoSupportBody.blockSignals(False)

            self.tblJoints.setRowCount(0)
            self.lblChainSummary.setText("No active kinematic chain.")

            for lbl in (
                self.lblCurrX, self.lblCurrY, self.lblCurrZ,
                self.lblCurrRoll, self.lblCurrPitch, self.lblCurrYaw,
            ):
                lbl.setText("0.000")
            for spn in (
                self.dsbTargetX, self.dsbTargetY, self.dsbTargetZ,
                self.dsbTargetRoll, self.dsbTargetPitch, self.dsbTargetYaw,
            ):
                spn.blockSignals(True)
                spn.setValue(0.0)
                spn.blockSignals(False)

            self.cmbIKMode.blockSignals(True)
            self.cmbIKMode.setCurrentIndex(0)
            self.cmbIKMode.blockSignals(False)
            if hasattr(self, 'cmbServoBandwidth'):
                self.cmbServoBandwidth.blockSignals(True)
                self.cmbServoBandwidth.setCurrentIndex(1)
                self.cmbServoBandwidth.blockSignals(False)
            self.dsbPosTol.setValue(0.100)
            self.dsbRotTol.setValue(0.100)
            self.spnMaxIters.setValue(150)
            self.dsbDamping.setValue(0.0500)
            self.chkLiveIK.setChecked(False)
            self.lblIKStatus.setStyleSheet("background-color: #f8f9fa; color: #111111; padding: 6px; font-weight: bold;")
            self.lblIKStatus.setText("Ready. Adjust FK sliders or set a Target Pose and click 'Solve IK'.")

            # --- Tab 2 ---
            self._waypoints.clear()
            self._wp_row_widgets = []
            self.last_trajectory = None
            self._traj_play_idx = 0
            self._preview_co_q = None

            if hasattr(self, 'cmbWpSourceRF'):
                self.cmbWpSourceRF.blockSignals(True)
                self.cmbWpSourceRF.clear()
                self.cmbWpSourceRF.blockSignals(False)

            self.tblWaypoints.setRowCount(0)
            self.cmbTimingMode.setCurrentIndex(0)
            self.spnSampleRateHz.setValue(100)
            self.chkSyncSimTime.setChecked(True)
            if hasattr(self, 'chkHoldUndrivenJoints'):
                self.chkHoldUndrivenJoints.setChecked(False)
            if hasattr(self, 'cmbActuationMode'):
                self.cmbActuationMode.setCurrentIndex(0)
            self.chkShow3DPath.blockSignals(True)
            self.chkShow3DPath.setChecked(True)
            self.chkShow3DPath.blockSignals(False)

            self.btnPlayPreview.setEnabled(False)
            self.sldPreviewTime.blockSignals(True)
            self.sldPreviewTime.setRange(0, 0)
            self.sldPreviewTime.setValue(0)
            self.sldPreviewTime.blockSignals(False)
            self.sldPreviewTime.setEnabled(False)
            self.lblPreviewTime.setText("t = 0.000 / 0.000 s")
            self.btnExportMotions.setEnabled(False)

            self.cmbTrajPlotMode.blockSignals(True)
            self.cmbTrajPlotMode.setCurrentIndex(0)
            self.cmbTrajPlotMode.blockSignals(False)
            self.plotTraj.clear()
            self.plotTrajLegend = self.plotTraj.addLegend(offset=(8, 8))
            self.plotTraj.setLabel('left', "Value")

            self.lblTrajStatus.setStyleSheet(
                "background-color: #f8f9fa; color: #111111; padding: 6px; font-weight: bold;"
            )
            self.lblTrajStatus.setText(
                "Add at least 2 waypoints (e.g. pose robot → '+ Add Current Robot Pose'), then click '1. Solve Trajectory IK'."
            )
            self._effort_summary_state = "info"
            self.lblEffortSummary.setText(
                "Actuator Effort Check: Run SimPhant's 'Solve' after exporting JointMotions, then click 'Check Peak Torques'."
            )

            # --- Tab 3 ---
            self.last_zmp_result = None
            self._zmp_current_idx = 0
            self._zmp_floor_user_edited = False
            self._zmp_preflight_state = "info"
            self._zmp_fp_com_pt = None
            self._zmp_fp_zmp_pt = None
            self._zmp_fp_poly_curve = None
            self._zmp_time_cursor = None

            if hasattr(self, 'lstSupportFeet'):
                self.lstSupportFeet.blockSignals(True)
                self.lstSupportFeet.clear()
                self.lstSupportFeet.blockSignals(False)
            if hasattr(self, 'cmbZmpSource'):
                self.cmbZmpSource.blockSignals(True)
                self.cmbZmpSource.setCurrentIndex(0)
                self.cmbZmpSource.blockSignals(False)
            if hasattr(self, 'dsbZmpFloorH0'):
                self.dsbZmpFloorH0.blockSignals(True)
                self.dsbZmpFloorH0.setValue(0.0)
                self.dsbZmpFloorH0.blockSignals(False)
            if hasattr(self, 'chkShow3DZmp'):
                self.chkShow3DZmp.blockSignals(True)
                self.chkShow3DZmp.setChecked(True)
                self.chkShow3DZmp.blockSignals(False)
            if hasattr(self, 'cmbZmpPlotMode'):
                self.cmbZmpPlotMode.blockSignals(True)
                self.cmbZmpPlotMode.setCurrentIndex(0)
                self.cmbZmpPlotMode.blockSignals(False)
            if hasattr(self, 'sldZmpTime'):
                self.sldZmpTime.blockSignals(True)
                self.sldZmpTime.setRange(0, 0)
                self.sldZmpTime.setValue(0)
                self.sldZmpTime.blockSignals(False)
                self.sldZmpTime.setEnabled(False)
            if hasattr(self, 'lblZmpTime'):
                self.lblZmpTime.setText("t = 0.000 s | Margin: --")
            if hasattr(self, 'plotZmpFootprint'):
                self.plotZmpFootprint.clear()
                self.plotZmpFootprintLegend = self.plotZmpFootprint.addLegend(offset=(8, 8))
                self.plotZmpFootprint.setLabel('bottom', "Floor X (mm)")
                self.plotZmpFootprint.setLabel('left', "Floor Y (mm)")
            if hasattr(self, 'plotZmpHistory'):
                self.plotZmpHistory.clear()
                self.plotZmpHistoryLegend = self.plotZmpHistory.addLegend(offset=(8, 8))
                self.plotZmpHistory.setLabel('left', "Stability Margin (mm)")
            if hasattr(self, 'lblZmpPreFlight'):
                self.lblZmpPreFlight.setText(
                    "Pre-Flight Checklist: Click 'Auto-Detect Feet & Floor' or 'Analyze CoM & ZMP Stability'."
                )
            if hasattr(self, 'lblZmpSummary'):
                self.lblZmpSummary.setStyleSheet(
                    "background-color: #f8f9fa; color: #111111; padding: 6px; font-weight: bold;"
                )
                self.lblZmpSummary.setText(
                    "Ready. Run a dynamic simulation (or solve a Tab 2 dual-leg trajectory) and click 'Analyze CoM & ZMP Stability'."
                )

            self.tabs.setCurrentIndex(0)
        finally:
            self._updating_ui = False

        self.apply_theme_colors()

    def close_and_dispose(self):
        """Closes, undocks, unhooks, and disposes RoboticsWindow when the current project is closed."""
        self._disposing = True
        self.reset_for_new_project(render_3d=False)
        self._restore_plotter_background_timer()

        qapp = QApplication.instance()
        if qapp is not None:
            style_hints = qapp.styleHints()
            if style_hints is not None and hasattr(style_hints, "colorSchemeChanged"):
                try:
                    style_hints.colorSchemeChanged.disconnect(self._schedule_theme_refresh)
                except (RuntimeError, TypeError):
                    pass

        if self._dock_widget is not None:
            try:
                self._dock_widget.blockSignals(True)
                self._dock_widget.setWidget(None)
                if self.app is not None:
                    self.app.removeDockWidget(self._dock_widget)
                self._dock_widget.hide()
                self._dock_widget.deleteLater()
            except RuntimeError:
                pass
            self._dock_widget = None
        self._is_docked = False

        try:
            self.blockSignals(True)
            self.hide()
            self.deleteLater()
        except RuntimeError:
            pass

    def import_project_state(self, state: dict | None):
        """Restores saved chain selection, planner settings, Tab 2 waypoints, and Tab 3 ZMP settings from `.mbd`."""
        self.reset_for_new_project(render_3d=False)
        self.populate_scene_selectors(preserve_previous=False)

        if not state or not isinstance(state, dict):
            self.rebuild_chain(auto_quiet=True)
            if self.app is not None:
                self.app.robotics_project_state = None
            return

        self._updating_ui = True
        try:
            base_name = state.get("base_body")
            ee_name = state.get("ee_body")
            if base_name and self.cmbBaseBody.findData(base_name) >= 0:
                self.cmbBaseBody.setCurrentIndex(self.cmbBaseBody.findData(base_name))
            if ee_name and self.cmbEEBody.findData(ee_name) >= 0:
                self.cmbEEBody.setCurrentIndex(self.cmbEEBody.findData(ee_name))
            self._populate_tcp_rf_combo(preserve_previous=False)
            tcp_rf = state.get("tcp_rf")
            if tcp_rf and self.cmbTCPRF.findData(tcp_rf) >= 0:
                self.cmbTCPRF.setCurrentIndex(self.cmbTCPRF.findData(tcp_rf))

            if hasattr(self, 'cmbCoSupportBody'):
                co_b = state.get("co_support_body", "")
                idx_co = self.cmbCoSupportBody.findData(co_b)
                self.cmbCoSupportBody.setCurrentIndex(idx_co if idx_co >= 0 else 0)

            ik_mode = state.get("ik_mode")
            if ik_mode and self.cmbIKMode.findData(ik_mode) >= 0:
                self.cmbIKMode.setCurrentIndex(self.cmbIKMode.findData(ik_mode))
            if hasattr(self, 'cmbServoBandwidth') and "servo_bandwidth_hz" in state:
                idx_bw = self.cmbServoBandwidth.findData(float(state["servo_bandwidth_hz"]))
                if idx_bw >= 0:
                    self.cmbServoBandwidth.setCurrentIndex(idx_bw)
            timing_mode = state.get("timing_mode")
            if timing_mode and self.cmbTimingMode.findData(timing_mode) >= 0:
                self.cmbTimingMode.setCurrentIndex(self.cmbTimingMode.findData(timing_mode))
            if "sample_rate_hz" in state:
                self.spnSampleRateHz.setValue(int(state["sample_rate_hz"]))
            if "sync_sim_time" in state:
                self.chkSyncSimTime.setChecked(bool(state["sync_sim_time"]))
            if "hold_undriven_joints" in state and hasattr(self, 'chkHoldUndrivenJoints'):
                self.chkHoldUndrivenJoints.setChecked(bool(state["hold_undriven_joints"]))
            if hasattr(self, 'cmbActuationMode') and "actuation_mode" in state:
                idx_am = self.cmbActuationMode.findData(state["actuation_mode"])
                if idx_am >= 0:
                    self.cmbActuationMode.setCurrentIndex(idx_am)
            if "show_3d_path" in state:
                self.chkShow3DPath.setChecked(bool(state["show_3d_path"]))

            if hasattr(self, 'cmbZmpSource') and "zmp_source" in state:
                idx_zs = self.cmbZmpSource.findData(state["zmp_source"])
                if idx_zs >= 0:
                    self.cmbZmpSource.setCurrentIndex(idx_zs)
            if hasattr(self, 'chkShow3DZmp') and "zmp_show_3d" in state:
                self.chkShow3DZmp.setChecked(bool(state["zmp_show_3d"]))

            self._zmp_floor_user_edited = bool(state.get("zmp_floor_user_edited", False))
            self._populate_zmp_feet_list(preserve_checked=False)
            saved_feet = state.get("zmp_feet")
            if isinstance(saved_feet, list) and saved_feet and hasattr(self, 'lstSupportFeet'):
                saved_set = set(saved_feet)
                self.lstSupportFeet.blockSignals(True)
                for i in range(self.lstSupportFeet.count()):
                    it = self.lstSupportFeet.item(i)
                    bname = it.data(Qt.ItemDataRole.UserRole)
                    it.setCheckState(Qt.CheckState.Checked if bname in saved_set else Qt.CheckState.Unchecked)
                self.lstSupportFeet.blockSignals(False)
            if self._zmp_floor_user_edited and "zmp_floor_h0_mm" in state and hasattr(self, 'dsbZmpFloorH0'):
                self.dsbZmpFloorH0.blockSignals(True)
                self.dsbZmpFloorH0.setValue(float(state["zmp_floor_h0_mm"]))
                self.dsbZmpFloorH0.blockSignals(False)
        finally:
            self._updating_ui = False

        self.rebuild_chain(auto_quiet=True)
        if state.get("enforce_limits") is False:
            self._set_all_joint_limits_enabled(False)

        restored_wps = []
        for wp_d in state.get("waypoints", []):
            try:
                restored_wps.append(
                    TrajectoryWaypoint(
                        time_s=float(wp_d.get("time_s", 0.0)),
                        pos_m=np.array(wp_d["pos_m"], dtype=float),
                        rot_mat=np.array(wp_d["rot_mat"], dtype=float),
                        segment_type=str(wp_d.get("segment_type", "MOVEL")),
                        label=str(wp_d.get("label", "")),
                    )
                )
            except Exception:
                continue

        self._waypoints = restored_wps
        self._invalidate_solved_trajectory()
        self._rebuild_waypoint_table()
        if self.is_workbench_open():
            self._update_3d_preview_actors()
        self._persist_state_to_app()

    # ------------------------------------------------------------------
    # Dock / Float Mode
    # ------------------------------------------------------------------
    def is_workbench_open(self) -> bool:
        if self._is_docked and self._dock_widget is not None:
            return self._dock_widget.isVisible()
        return self.isVisible()

    def present_workbench(self):
        install_win_uia_shield()
        self._pause_plotter_background_timer()
        self.apply_theme_colors()
        if self._is_docked and self._dock_widget is not None:
            self._dock_widget.show()
            self._dock_widget.raise_()
        else:
            self.show()
            self.raise_()
            self.activateWindow()
        if self._waypoints:
            self._update_3d_preview_actors()
        if self.last_zmp_result is not None and self.chkShow3DZmp.isChecked():
            self._rebuild_zmp_3d_actors(render=False)
            t_cur = float(self.last_zmp_result.times[min(self._zmp_current_idx, len(self.last_zmp_result.times) - 1)])
            self.sync_zmp_to_time(t_cur, render_3d=True, sync_slider=False)

    def toggle_dock_mode(self):
        """Switches the Robotics Workbench between a floating window and a left-side docked panel in MainWindow."""
        if not self._is_docked:
            if self._dock_widget is None:
                self._dock_widget = QDockWidget("Robotics && Inverse Kinematics Workbench", self.app)
                self._dock_widget.setAllowedAreas(
                    Qt.DockWidgetArea.LeftDockWidgetArea
                    | Qt.DockWidgetArea.RightDockWidgetArea
                    | Qt.DockWidgetArea.BottomDockWidgetArea
                    | Qt.DockWidgetArea.TopDockWidgetArea
                )
                self._dock_widget.visibilityChanged.connect(self._on_dock_visibility_changed)
            self._dialog_root_layout.removeWidget(self._content_widget)
            self._dock_widget.setWidget(self._content_widget)
            self.app.addDockWidget(Qt.DockWidgetArea.LeftDockWidgetArea, self._dock_widget)
            self._dock_widget.show()
            self.app.resizeDocks([self._dock_widget], [520], Qt.Orientation.Horizontal)
            self.hide()
            self._is_docked = True
            self.btnToggleDock.setText("Float Window")
            self.apply_theme_colors()
        else:
            if self._dock_widget is not None:
                self._dock_widget.setWidget(None)
                self.app.removeDockWidget(self._dock_widget)
                self._dock_widget.hide()
            self._dialog_root_layout.addWidget(self._content_widget)
            self._content_widget.show()
            self._is_docked = False
            self.btnToggleDock.setText("Dock Left")
            self.apply_theme_colors()
            self.show()
            self.raise_()
            self.activateWindow()

    def _on_dock_visibility_changed(self, visible: bool):
        if getattr(self, '_disposing', False):
            return
        if self._is_docked and not visible:
            self._persist_state_to_app()
            self._fk_coalesce_timer.stop()
            self._ik_coalesce_timer.stop()
            self.stop_trajectory_preview_playback()
            self.clear_3d_preview_actors(render=False)
            self.clear_zmp_3d_actors(render=True)
            self._resume_gc_if_paused()
            self._restore_plotter_background_timer()

    def closeEvent(self, event):
        if not getattr(self, '_disposing', False):
            self._persist_state_to_app()
            self._fk_coalesce_timer.stop()
            self._ik_coalesce_timer.stop()
            self.stop_trajectory_preview_playback()
            self.clear_3d_preview_actors(render=False)
            self.clear_zmp_3d_actors(render=True)
            self._resume_gc_if_paused()
            self._restore_plotter_background_timer()
        super().closeEvent(event)
