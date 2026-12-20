# -*- coding: utf-8 -*-
# =============================================================================
#  SimPhant™ — Multibody Dynamics Simulation Software
#  Version: 2026.12.1
#  Module: unit_motions.py
#  Description:
#      Formulates user-defined kinematic motion drivers (displacement, velocity, acceleration) 
#      that explicitly dictate the movement of joint degrees of freedom.
#
#  Copyright (C) 2026  Valeriy Shapovalov
#  GitHub: https://github.com/valeriy-sh79
#   
#  This file is part of SimPhant™.
#
#  SimPhant™ is free software: you can redistribute it and/or modify
#  it under the terms of the GNU General Public License as published by
#  the Free Software Foundation, either version 3 of the License, or
#  (at your option) any later version.
#
#  SimPhant™ is distributed in the hope that it will be useful,
#  but WITHOUT ANY WARRANTY; without even the implied warranty of
#  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#  GNU General Public License for more details.
#
#  You should have received a copy of the GNU General Public License
#  along with SimPhant™.  If not, see <https://www.gnu.org/licenses/>.
# =============================================================================

import numpy as np
import re
from enum import Enum

from unit_spline import SplineDataError, load_spline_expression, parse_spline_expression, format_spline_expression

class MotionTransRot(Enum):
    TRANSLATIONAL = 0
    ROTATIONAL = 1

class MotionType(Enum):
    DISPLACEMENT = 0
    VELOCITY = 1

class MotionControlMode(Enum):
    KINEMATIC = 0
    PD_SERVO = 1

# Exact UI <-> SI unit conversion factors for Rotational PD Servos on frmPD_Servo:
#   UI Kp: Nmm / deg      -> SI: Nm / rad      = (1e-3 Nm / Nmm) / (pi/180 rad / deg) = 180 / (1000 * pi)
#   UI Kd: Nmm / (deg/s)  -> SI: Nm / (rad/s)  = 180 / (1000 * pi)
ROT_SERVO_GAIN_UI_TO_SI = 180.0 / (1000.0 * np.pi)
ROT_SERVO_GAIN_SI_TO_UI = (1000.0 * np.pi) / 180.0

# Translational PD Servos:
#   UI Kp: N / mm         -> SI: N / m         = 1000.0
#   UI Kd: N / (mm/s)     -> SI: N / (m/s)     = 1000.0
TRANS_SERVO_GAIN_UI_TO_SI = 1000.0
TRANS_SERVO_GAIN_SI_TO_UI = 0.001

# ==========================================
# SAFE MATH COMPILER ENVIRONMENT
# ==========================================
def custom_step(x, x0, h0, x1, h1):
    """ Smooth STEP function (Hermite interpolation). """
    if x <= x0: return float(h0)
    if x >= x1: return float(h1)
    if x1 == x0: return float(h0) 
    u = (x - x0) / (x1 - x0)
    return float(h0 + (h1 - h0) * (u**2) * (3.0 - 2.0 * u))
    
def custom_if(x, e1, e2):
    """ Simplified IF function: (condition, value_if_negative, value_if_positive_or_zero) """
    if x < 0.0: return float(e1)
    else: return float(e2)

SAFE_DICT = {
    "np": np, "sin": np.sin, "cos": np.cos, "tan": np.tan,
    "pi": np.pi, "exp": np.exp, "sqrt": np.sqrt, "abs": np.abs,
    "deg2rad": np.deg2rad, "rad2deg": np.rad2deg,
    "step": custom_step, "STEP": custom_step,
    "IF": custom_if,
    "__builtins__": None 
}

# ==========================================
# THE KINEMATIC MOTION CLASS
# ==========================================
class JointMotion:
    """ 
    Rheonomic Constraint Driver or Compliant PD Joint Servo Actuator.
    Parses a user's time-dependent function and evaluates either kinematic constraints
    or torque/force-limited PD servo actuation with unilateral stroke end-stops.
    """
    def __init__(self, name, joint, trans_rot, motion_type, control_mode=MotionControlMode.KINEMATIC):
        self.name = name
        self.joint = joint
        self.trans_rot = MotionTransRot(trans_rot)  # 0: Translational, 1: Rotational
        self.motion_type = MotionType(motion_type)  # 0: Displacement, 1: Velocity
        self.control_mode = MotionControlMode(control_mode)
        
        self.enabled = True
        self.expression_str = "0.0"
        self.compiled_func = lambda t: 0.0
        self.spline_file_path = None

        # --- Compliant PD Servo Parameters (stored strictly in SI: Nm, rad, s OR N, m, s) ---
        self.kp = 0.0
        self.kd = 0.0
        self.effort_limit = 0.0          # > 0 clips motor torque/force to [-effort_limit, +effort_limit]; 0 = unlimited
        self.min_limit = -np.pi
        self.max_limit = np.pi
        self.stroke_limits_enabled = True
        self.init_default_servo_params(from_joint=True)

        # --- Solver Runtime State ---
        self.initial_angle = 0.0
        self.initial_dist = 0.0
        self._unwrapped_q = 0.0
        self.last_servo_effort = 0.0
        self.last_stop_effort = 0.0
        self.last_actual_q = 0.0
        self.last_actual_qd = 0.0
        self.last_target_q = 0.0

    @property
    def is_pd_servo(self) -> bool:
        return self.control_mode == MotionControlMode.PD_SERVO

    def init_default_servo_params(self, from_joint: bool = True):
        """Initializes SI PD servo gains and limits matching UI defaults (and URDF joint metadata if present)."""
        if self.trans_rot == MotionTransRot.ROTATIONAL:
            # Matches UI defaults: Kp = 50000 Nmm/deg, Kd = 100 Nmm/(deg/s), Limit = 300000 Nmm, [-180, +180] deg
            self.kp = 50000.0 * ROT_SERVO_GAIN_UI_TO_SI
            self.kd = 100.0 * ROT_SERVO_GAIN_UI_TO_SI
            self.effort_limit = 300.0
            self.min_limit = -np.pi
            self.max_limit = np.pi
            if from_joint and self.joint is not None:
                j_eff = float(getattr(self.joint, 'max_effort', 0.0))
                if j_eff > 0.0:
                    self.effort_limit = j_eff
                if getattr(self.joint, 'limits_enabled', False):
                    self.min_limit = float(self.joint.limit_min)
                    self.max_limit = float(self.joint.limit_max)
        else:
            # Translational defaults: Kp = 500 N/mm, Kd = 10 N/(mm/s), Limit = 5000 N, [-1000, +1000] mm
            self.kp = 500.0 * TRANS_SERVO_GAIN_UI_TO_SI
            self.kd = 10.0 * TRANS_SERVO_GAIN_UI_TO_SI
            self.effort_limit = 5000.0
            self.min_limit = -1.0
            self.max_limit = 1.0
            if from_joint and self.joint is not None:
                j_eff = float(getattr(self.joint, 'max_effort', 0.0))
                if j_eff > 0.0:
                    self.effort_limit = j_eff
                if getattr(self.joint, 'limits_enabled', False):
                    self.min_limit = float(self.joint.limit_min)
                    self.max_limit = float(self.joint.limit_max)
        self.stroke_limits_enabled = True

    def set_servo_params_from_ui(
        self,
        kp_ui: float,
        kd_ui: float,
        effort_limit_ui: float,
        min_limit_ui: float,
        max_limit_ui: float,
        limits_enabled: bool = True,
    ):
        """
        Converts UI values from `frmPD_Servo` into internal SI units:
          - Rotational UI:    Kp [Nmm/deg], Kd [Nmm/(deg/s)], Limit [Nmm], Min/Max [deg]
                              -> SI: [Nm/rad], [Nm/(rad/s)], [Nm], [rad]
          - Translational UI: Kp [N/mm],    Kd [N/(mm/s)],    Limit [N],   Min/Max [mm]
                              -> SI: [N/m],    [N/(m/s)],     [N],  [m]
        """
        lo_ui, hi_ui = float(min_limit_ui), float(max_limit_ui)
        if lo_ui > hi_ui:
            lo_ui, hi_ui = hi_ui, lo_ui

        if self.trans_rot == MotionTransRot.ROTATIONAL:
            self.kp = max(0.0, float(kp_ui)) * ROT_SERVO_GAIN_UI_TO_SI
            self.kd = max(0.0, float(kd_ui)) * ROT_SERVO_GAIN_UI_TO_SI
            self.effort_limit = max(0.0, float(effort_limit_ui)) / 1000.0
            self.min_limit = float(np.deg2rad(lo_ui))
            self.max_limit = float(np.deg2rad(hi_ui))
        else:
            self.kp = max(0.0, float(kp_ui)) * TRANS_SERVO_GAIN_UI_TO_SI
            self.kd = max(0.0, float(kd_ui)) * TRANS_SERVO_GAIN_UI_TO_SI
            self.effort_limit = max(0.0, float(effort_limit_ui))
            self.min_limit = lo_ui / 1000.0
            self.max_limit = hi_ui / 1000.0

        self.stroke_limits_enabled = bool(limits_enabled) and (self.max_limit > self.min_limit)

    def get_servo_params_for_ui(self) -> tuple[float, float, float, float, float]:
        """Returns `(kp_ui, kd_ui, effort_limit_ui, min_limit_ui, max_limit_ui)` in `frmPD_Servo` UI units."""
        if self.trans_rot == MotionTransRot.ROTATIONAL:
            return (
                float(self.kp * ROT_SERVO_GAIN_SI_TO_UI),
                float(self.kd * ROT_SERVO_GAIN_SI_TO_UI),
                float(self.effort_limit * 1000.0),
                float(np.rad2deg(self.min_limit)),
                float(np.rad2deg(self.max_limit)),
            )
        return (
            float(self.kp * TRANS_SERVO_GAIN_SI_TO_UI),
            float(self.kd * TRANS_SERVO_GAIN_SI_TO_UI),
            float(self.effort_limit),
            float(self.min_limit * 1000.0),
            float(self.max_limit * 1000.0),
        )

    def evaluate_pd_servo(self, t: float, delta_q: float, q_dot: float) -> tuple[float, float, float]:
        """
        Evaluates the compliant PD Servo actuator and unilateral mechanical stroke end-stops in SI units.
        Returns `(tau_motor, tau_stop, q_target)` where:
          - `tau_motor`: active motor torque [Nm] or force [N] on `body_j` along `+axis_i`
                         (saturated to `[-effort_limit, +effort_limit]` when `effort_limit > 0`)
          - `tau_stop`:  passive unilateral mechanical end-stop reaction [Nm or N] when `delta_q`
                         exceeds `[min_limit, max_limit]`
          - `q_target`:  effective target displacement [rad or m]
        """
        f0, df, _ = self.get_kinematics(t)
        has_bounds = self.stroke_limits_enabled and (self.max_limit > self.min_limit)

        if self.motion_type == MotionType.DISPLACEMENT:
            q_des = f0
            qd_des = df
            if has_bounds:
                if q_des > self.max_limit:
                    q_des = self.max_limit
                    qd_des = min(0.0, qd_des)
                elif q_des < self.min_limit:
                    q_des = self.min_limit
                    qd_des = max(0.0, qd_des)
            q_target = q_des
            tau_cmd = self.kp * (q_des - delta_q) + self.kd * (qd_des - q_dot)
        else:
            # Velocity Servo Mode: df is desired velocity v_des(t)
            q_target = delta_q
            if has_bounds and delta_q >= self.max_limit and df > 0.0:
                q_target = self.max_limit
                tau_cmd = self.kp * (self.max_limit - delta_q) - self.kd * q_dot
            elif has_bounds and delta_q <= self.min_limit and df < 0.0:
                q_target = self.min_limit
                tau_cmd = self.kp * (self.min_limit - delta_q) - self.kd * q_dot
            else:
                tau_cmd = self.kd * (df - q_dot)

        if self.effort_limit > 0.0:
            tau_motor = float(np.clip(tau_cmd, -self.effort_limit, self.effort_limit))
        else:
            tau_motor = float(tau_cmd)

        tau_stop = 0.0
        if has_bounds:
            is_rot = (self.trans_rot == MotionTransRot.ROTATIONAL)
            m_red = self._estimate_reduced_joint_inertia()
            # Inertia-matched mechanical stop (~12.7 Hz, critically damped -> <0.5 deg stop deflection & RK4-safe!)
            omega_stop = 80.0
            k_stop = max(10.0 * self.kp, m_red * (omega_stop ** 2))
            c_stop = max(5.0 * self.kd, 2.0 * np.sqrt(max(m_red * k_stop, 1e-12)))
            pen_ramp = 0.004363323 if is_rot else 0.00025  # Smooth C0 damping ramp over 0.25 deg / 0.25 mm

            if delta_q > self.max_limit:
                pen = delta_q - self.max_limit
                ramp = min(1.0, pen / pen_ramp)
                tau_stop = -max(0.0, k_stop * pen + ramp * c_stop * q_dot)
            elif delta_q < self.min_limit:
                pen = self.min_limit - delta_q
                ramp = min(1.0, pen / pen_ramp)
                tau_stop = max(0.0, k_stop * pen - ramp * c_stop * q_dot)

        return tau_motor, float(tau_stop), float(q_target)

    def _estimate_reduced_joint_inertia(self) -> float:
        """Estimates effective reduced rotational inertia [kg*m^2] or mass [kg] across `self.joint`."""
        jt = self.joint
        if jt is None:
            return 0.1 if self.trans_rot == MotionTransRot.ROTATIONAL else 1.0
        bi, bj = jt.body_i, jt.body_j
        if self.trans_rot == MotionTransRot.ROTATIONAL:
            def _eff_rot_I(body, loc_ax, loc_pos):
                if body is None or body.is_ground or getattr(body, 'is_static', False):
                    return np.inf
                I_p = np.maximum(np.asarray(body.principal_inertia, dtype=float), 1e-9)
                ax = np.asarray(loc_ax, dtype=float)
                r_perp_sq = max(0.0, float(np.dot(loc_pos, loc_pos) - np.dot(loc_pos, ax) ** 2))
                return float(np.dot(ax * ax, I_p)) + float(body.mass) * r_perp_sq

            I_i = _eff_rot_I(bi, jt.local_axis_i, jt.local_pos_i)
            I_j = _eff_rot_I(bj, jt.local_axis_j, jt.local_pos_j)
            inv_sum = (0.0 if np.isinf(I_i) else 1.0 / max(I_i, 1e-9)) + (
                0.0 if np.isinf(I_j) else 1.0 / max(I_j, 1e-9)
            )
            return (1.0 / inv_sum) if inv_sum > 1e-12 else 0.1

        inv_i = 0.0 if (bi is None or bi.is_ground or getattr(bi, 'is_static', False)) else 1.0 / max(float(bi.mass), 1e-9)
        inv_j = 0.0 if (bj is None or bj.is_ground or getattr(bj, 'is_static', False)) else 1.0 / max(float(bj.mass), 1e-9)
        inv_sum = inv_i + inv_j
        return (1.0 / inv_sum) if inv_sum > 1e-12 else 1.0

    def compile_expression(self, text, base_dir=None):
        """ Compiles a UI text string into a high-speed lambda function. """
        self.expression_str = text.strip()
        self.spline_file_path = None
        if not self.expression_str:
            self.compiled_func = lambda t: 0.0
            return True

        spline_path = parse_spline_expression(self.expression_str)
        if spline_path is not None:
            try:
                spline_func, resolved_path, _, _ = load_spline_expression(self.expression_str, base_dir=base_dir)
                self.spline_file_path = resolved_path
                self.expression_str = format_spline_expression(resolved_path)
                self.compiled_func = spline_func
                return True
            except SplineDataError as e:
                print(f"Error compiling spline motion expression '{self.expression_str}': {e}")
                self.compiled_func = lambda t: 0.0
                return False

        try:
            # 1. Replace ALL commas with dots (European decimals -> Python decimals)
            clean_str = self.expression_str.replace(',', '.')
            # 2. Replace ALL semicolons with commas (User argument separator -> Python separator)
            clean_str = clean_str.replace(';', ',')
            # 3. Replace lowercase 'if(' with uppercase 'IF(' case-insensitively
            safe_expr = re.sub(r'\bif\s*\(', 'IF(', clean_str, flags=re.IGNORECASE)
            
            # Compile into a callable lambda function
            self.compiled_func = eval(f"lambda t: {safe_expr}", SAFE_DICT)
            self.compiled_func(0.0) # Test evaluate to catch syntax errors immediately
            return True
        except Exception as e:
            print(f"Error compiling motion expression '{self.expression_str}': {e}")
            self.compiled_func = lambda t: 0.0
            return False

    def get_kinematics(self, t):
        """
        Uses Central Finite Differences to evaluate f(t), f'(t), and f''(t).
        Automatically handles unit conversion from UI to SI for the solver matrix.
        Returns: (position, velocity, acceleration)
        """
        if hasattr(self.compiled_func, 'evaluate_kinematics'):
            f0, df, ddf = self.compiled_func.evaluate_kinematics(t)
        else:
            h = 1e-5 # Time step for CFD (10 microseconds gives extreme precision)
            
            # 1. Evaluate base function at t, t+h, and t-h
            f0 = self.compiled_func(t)
            fp = self.compiled_func(t + h)
            fm = self.compiled_func(t - h)
            
            # 3. Central Finite Difference Math
            df = (fp - fm) / (2.0 * h)
            ddf = (fp - 2.0 * f0 + fm) / (h**2)
        
        # 2. Unit Conversion
        # UI Translational is defined in mm -> Solver strictly requires meters.
        # UI Rotational is defined in rad -> Solver requires radians (no change).
        scale = 0.001 if self.trans_rot == MotionTransRot.TRANSLATIONAL else 1.0
        
        f0 *= scale
        df *= scale
        ddf *= scale

        # 4. Route data based on user's definition choice
        if self.motion_type == MotionType.DISPLACEMENT:
            # User defined position: Return (Pos, Vel, Acc)
            return f0, df, ddf
        else:
            # User defined velocity: f0 IS the velocity, df IS the acceleration.
            # We return 0.0 for position, which we will handle cleanly in the KKT Baumgarte parameters.
            return 0.0, f0, df