# -*- coding: utf-8 -*-
# =============================================================================
#  SimPhant® — Multibody Dynamics Simulation Software
#  Version: 2026.12.1
#  Module: math_kernels.py
#  Description:
#      Provides optimized mathematical kernels for multibody dynamics simulations, including
#      functions for handling rotational and translational locks, as well as other common
#      vector and matrix operations used in the simulation engine.
#
#  Copyright (C) 2026  Valeriy Shapovalov
#  GitHub: https://github.com/valeriy-sh79
#   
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

import math
import numpy as np
from numba import njit

_NUMBA_WARMED_UP = False

# ==========================================
# NUMBA HELPER MATH FUNCTIONS
# ==========================================
@njit(fastmath=True, cache=True)
def skew(v):
    return np.array([
        [0.0, -v[2], v[1]],
        [v[2], 0.0, -v[0]],
        [-v[1], v[0], 0.0]
    ])

@njit(fastmath=True, cache=True)
def assign_spherical_lock(Phi_q, gamma_star, row_idx, col_i, col_j,
                          r_i, r_j, s_i_glob, s_j_glob, v_i, v_j, 
                          w_i, w_j, sp_i, sp_j, A_i, A_j, alpha, beta):
    Phi = (r_i + s_i_glob) - (r_j + s_j_glob)
    w_cross_sp_i = np.cross(w_i, sp_i)
    w_cross_sp_j = np.cross(w_j, sp_j)
    Phi_dot = (v_i + A_i @ w_cross_sp_i) - (v_j + A_j @ w_cross_sp_j)
    
    acc_cent_i = np.cross(w_i, w_cross_sp_i)
    acc_cent_j = np.cross(w_j, w_cross_sp_j)
    gamma = -A_i @ acc_cent_i + A_j @ acc_cent_j
    g_star = gamma - (2.0 * alpha * Phi_dot) - ((beta ** 2) * Phi)
    
    J_wi_sph = -A_i @ skew(sp_i)
    J_wj_sph = A_j @ skew(sp_j)
    
    for m in range(3):
        if col_i >= 0:
            Phi_q[row_idx + m, col_i + m] = 1.0
            Phi_q[row_idx + m, col_i+3:col_i+6] = J_wi_sph[m, :]
        if col_j >= 0:
            Phi_q[row_idx + m, col_j + m] = -1.0
            Phi_q[row_idx + m, col_j+3:col_j+6] = J_wj_sph[m, :]
        gamma_star[row_idx + m] = g_star[m]

@njit(fastmath=True, cache=True)
def assign_rotational_lock(Phi_q, gamma_star, row_idx, col_i, col_j, 
                           vec_i, vec_j, vec_dot_i, vec_dot_j, vec_cent_i, vec_cent_j, 
                           A_i, A_j, alpha, beta):
    Phi = np.dot(vec_i, vec_j)
    Phi_dot = np.dot(vec_dot_i, vec_j) + np.dot(vec_i, vec_dot_j)
    gamma = -(np.dot(vec_cent_i, vec_j) + 2.0 * np.dot(vec_dot_i, vec_dot_j) + np.dot(vec_i, vec_cent_j))
    
    if col_i >= 0: Phi_q[row_idx, col_i+3:col_i+6] = A_i.T @ np.cross(vec_i, vec_j)
    if col_j >= 0: Phi_q[row_idx, col_j+3:col_j+6] = A_j.T @ np.cross(vec_j, vec_i)
    gamma_star[row_idx] = gamma - (2.0 * alpha * Phi_dot) - ((beta ** 2) * Phi)

@njit(fastmath=True, cache=True)
def assign_translational_lock(Phi_q, gamma_star, row_idx, col_i, col_j,
                              d, d_dot, d_cent, vec_i, vec_dot_i, vec_cent_i,
                              s_i_glob, s_j_glob, A_i, A_j, alpha, beta):
    Phi = np.dot(d, vec_i)
    Phi_dot = np.dot(d_dot, vec_i) + np.dot(d, vec_dot_i)
    gamma = -(np.dot(d_cent, vec_i) + 2.0 * np.dot(d_dot, vec_dot_i) + np.dot(d, vec_cent_i))
    
    if col_i >= 0:
        Phi_q[row_idx, col_i:col_i+3] = -vec_i
        Phi_q[row_idx, col_i+3:col_i+6] = A_i.T @ np.cross(vec_i, d + s_i_glob)
    if col_j >= 0:
        Phi_q[row_idx, col_j:col_j+3] = vec_i
        Phi_q[row_idx, col_j+3:col_j+6] = A_j.T @ np.cross(s_j_glob, vec_i)
    gamma_star[row_idx] = gamma - (2.0 * alpha * Phi_dot) - ((beta ** 2) * Phi)


# ==========================================
# CORE JIT-COMPILED SOLVER KERNELS
# ==========================================

@njit(fastmath=True, cache=True)
def assemble_jacobian_numba(num_equations, num_states_vel, j_types, b_idx_i, b_idx_j,
                            pos, rot, vel, ang, j_pos_i, j_pos_j, j_axis_i, 
                            j_a_i, j_b_i, # <--- THE FIX: Add arguments
                            j_a_j, j_b_j,
                            alpha, beta):
    
    """ Builds the global Phi_q and gamma_star matrices purely in C. """
    Phi_q = np.zeros((num_equations, num_states_vel))
    gamma_star = np.zeros(num_equations)
    row_idx = 0

    for k in range(len(j_types)):
        j_type = j_types[k]
        idx_i, idx_j = b_idx_i[k], b_idx_j[k]

        # 1. State Extraction (Handle Ground as -1)
        if idx_i >= 0:
            r_i, A_i = pos[idx_i], rot[idx_i]
            v_i, w_i = vel[idx_i], ang[idx_i]
            col_i = idx_i * 6
        else:
            r_i, A_i, v_i, w_i, col_i = np.zeros(3), np.eye(3), np.zeros(3), np.zeros(3), -1
            
        if idx_j >= 0:
            r_j, A_j = pos[idx_j], rot[idx_j]
            v_j, w_j = vel[idx_j], ang[idx_j]
            col_j = idx_j * 6
        else:
            r_j, A_j, v_j, w_j, col_j = np.zeros(3), np.eye(3), np.zeros(3), np.zeros(3), -1

        # 2. Local Vectors & Global Rotations
        sp_i, sp_j = j_pos_i[k], j_pos_j[k]
        
        # Extract pre-stamped orthogonal vectors for Body I and Body J
        v_loc_i, a_loc_i, b_loc_i = j_axis_i[k], j_a_i[k], j_b_i[k]
        a_loc_j, b_loc_j = j_a_j[k], j_b_j[k]
        
        w_glob_i, w_glob_j = A_i @ w_i, A_j @ w_j
        s_i_glob, s_j_glob = A_i @ sp_i, A_j @ sp_j

        # Simply apply the global rotation directly to our pre-stamped vectors:
        v_glob_i = A_i @ v_loc_i
        a_glob_i, b_glob_i = A_i @ a_loc_i, A_i @ b_loc_i
        a_glob_j, b_glob_j = A_j @ a_loc_j, A_j @ b_loc_j

        # 4. Global Derivatives & Accelerations
        d = (r_j + s_j_glob) - (r_i + s_i_glob)
        
        v_dot_i, a_dot_i, b_dot_i = np.cross(w_glob_i, v_glob_i), np.cross(w_glob_i, a_glob_i), np.cross(w_glob_i, b_glob_i)
        a_dot_j, b_dot_j = np.cross(w_glob_j, a_glob_j), np.cross(w_glob_j, b_glob_j)
        d_dot = v_j + np.cross(w_glob_j, s_j_glob) - v_i - np.cross(w_glob_i, s_i_glob)

        v_cent_i, a_cent_i, b_cent_i = np.cross(w_glob_i, v_dot_i), np.cross(w_glob_i, a_dot_i), np.cross(w_glob_i, b_dot_i)
        a_cent_j, b_cent_j = np.cross(w_glob_j, a_dot_j), np.cross(w_glob_j, b_dot_j)
        d_cent = np.cross(w_glob_j, np.cross(w_glob_j, s_j_glob)) - np.cross(w_glob_i, np.cross(w_glob_i, s_i_glob))

        # ==========================================
        # JOINT MAPPING LOGIC (1=FIXED, 2=SPHERICAL, 3=REVOLUTE, 4=CYLINDRICAL, 5=PRISMATIC, 6=PLANAR)
        # ==========================================
        
        # --- Shared Spherical Constraints (Rows 1, 2, 3) ---
        if j_type in (1, 2, 3): 
            assign_spherical_lock(Phi_q, gamma_star, row_idx, col_i, col_j, r_i, r_j, s_i_glob, s_j_glob, v_i, v_j, w_i, w_j, sp_i, sp_j, A_i, A_j, alpha, beta)
            row_idx += 3

        # --- Rotational Locks ---
        if j_type in (1, 3, 4, 5, 6): # Prevent Pitch
            assign_rotational_lock(Phi_q, gamma_star, row_idx, col_i, col_j, v_glob_i, a_glob_j, v_dot_i, a_dot_j, v_cent_i, a_cent_j, A_i, A_j, alpha, beta); row_idx += 1
        if j_type in (1, 3, 4, 5, 6): # Prevent Yaw/Roll
            assign_rotational_lock(Phi_q, gamma_star, row_idx, col_i, col_j, v_glob_i, b_glob_j, v_dot_i, b_dot_j, v_cent_i, b_cent_j, A_i, A_j, alpha, beta); row_idx += 1
        if j_type in (1, 5): # Prevent Twist
            assign_rotational_lock(Phi_q, gamma_star, row_idx, col_i, col_j, a_glob_i, b_glob_j, a_dot_i, b_dot_j, a_cent_i, b_cent_j, A_i, A_j, alpha, beta); row_idx += 1

        # --- Translational Locks ---
        if j_type in (4, 5): # Prevent Slider X/Y Derailment
            assign_translational_lock(Phi_q, gamma_star, row_idx, col_i, col_j, d, d_dot, d_cent, a_glob_i, a_dot_i, a_cent_i, s_i_glob, s_j_glob, A_i, A_j, alpha, beta); row_idx += 1
            assign_translational_lock(Phi_q, gamma_star, row_idx, col_i, col_j, d, d_dot, d_cent, b_glob_i, b_dot_i, b_cent_i, s_i_glob, s_j_glob, A_i, A_j, alpha, beta); row_idx += 1
        if j_type == 6: # Prevent Planar Lift
            assign_translational_lock(Phi_q, gamma_star, row_idx, col_i, col_j, d, d_dot, d_cent, v_glob_i, v_dot_i, v_cent_i, s_i_glob, s_j_glob, A_i, A_j, alpha, beta); row_idx += 1

    return Phi_q, gamma_star

@njit(fastmath=True, cache=True)
def assemble_gear_jacobian_numba(num_gear_eq, num_states_vel, g_b_idx_1, g_b_idx_2, g_b_idx_c, g_n1_loc, g_n2_loc, rot, ang, alpha, baumgarte_enabled):
    """ 
    Assembles the 1-row Coupler Constraint Jacobian for perfectly rigid Epicyclic/Bevel gears!
    Math: w_1 * r_1 + w_2 * r_2 - w_carrier * (r_1 + r_2) = 0
    """
    Phi_q = np.zeros((num_gear_eq, num_states_vel))
    gamma_star = np.zeros(num_gear_eq)
    
    for k in range(num_gear_eq):
        idx_1, idx_2, idx_c = g_b_idx_1[k], g_b_idx_2[k], g_b_idx_c[k]
        
        # 1. Carrier tracking maps the gears into dynamically moving global space
        A_c = rot[idx_c] if idx_c >= 0 else np.eye(3)
        n1_glob = A_c @ g_n1_loc[k]
        n2_glob = A_c @ g_n2_loc[k]
        
        col_1 = idx_1 * 6 if idx_1 >= 0 else -1
        col_2 = idx_2 * 6 if idx_2 >= 0 else -1
        col_c = idx_c * 6 if idx_c >= 0 else -1
        
        # 2. Place Willis Kinematics into the Angular Velocity columns!
        if col_1 >= 0:
            Phi_q[k, col_1+3 : col_1+6] = rot[idx_1].T @ n1_glob
        if col_2 >= 0:
            Phi_q[k, col_2+3 : col_2+6] = rot[idx_2].T @ n2_glob
            
        if col_c >= 0:
            # Carrier balances the torque (Action = Reaction)
            Phi_q[k, col_c+3 : col_c+6] = -rot[idx_c].T @ (n1_glob + n2_glob)
            
        # Standard velocity-level rigid coupling (no drift correction) by default.
        gamma_star[k] = 0.0
        
        if baumgarte_enabled:
            # Feed back the current velocity-level constraint violation so any drift
            # introduced by neighboring stiff events (e.g. impacts) decays exponentially
            # instead of persisting/compounding indefinitely.
            w1_glob = (rot[idx_1] @ ang[idx_1]) if idx_1 >= 0 else np.zeros(3)
            w2_glob = (rot[idx_2] @ ang[idx_2]) if idx_2 >= 0 else np.zeros(3)
            wc_glob = (rot[idx_c] @ ang[idx_c]) if idx_c >= 0 else np.zeros(3)
            
            phi_dot = np.dot(n1_glob, w1_glob) + np.dot(n2_glob, w2_glob) - np.dot(n1_glob + n2_glob, wc_glob)
            gamma_star[k] = -2.0 * alpha * phi_dot
        
    return Phi_q, gamma_star

@njit(fastmath=True, cache=True)
def solve_kkt_system_numba(M_diag, Phi_q, Q, gamma_star, epsilon, exact_minimum_norm=True):
    """
    Solves the constrained multibody KKT Schur-Complement system with automatic detection
    of redundant / overconstrained closed kinematic loops:
      - Full-rank path (standard open-chain & non-redundant mechanisms):
        Verified in O(m^3/6) via row-equilibrated Cholesky probe; solves `(C + eps*I) lambda = RHS`
        directly with zero extra overhead.
      - Redundant / closed-loop path (`rank(Phi_q) < m`, e.g. a biped with both feet fixed to Ground):
        1) Projects out conflicting null-space drift in row-equilibrated Delassus space (Gauss's
           Principle of Least Constraint) so tiny `1e-7 kg*m^2` URDF links never mask rank deficiency
           and `1/epsilon` (`~10^7`) never amplifies sub-millimeter loop mismatch into MN/MNm forces.
        2) When `exact_minimum_norm=True`, resolves the exact minimum-Euclidean-norm multiplier
           vector `min ||lambda||_2` satisfying `Phi_q^T lambda = F_c` so parallel limbs share
           loads evenly and physically. (During intermediate ODE integration steps where only
           accelerations `M^-1 (Q - F_c)` are needed, `exact_minimum_norm=False` skips Step 2
           because `Phi_q^T lambda` is already identical.)
    """
    m, n = Phi_q.shape
    if m == 0:
        return np.zeros(0, dtype=np.float64)

    Minv = 1.0 / M_diag
    Minv_Q = Q * Minv
    Minv_PhiT = np.ascontiguousarray(Phi_q.T * Minv.reshape((n, 1)))
    C_raw = Phi_q @ Minv_PhiT
    RHS_lambda = Phi_q @ Minv_Q - gamma_star

    inv_d = np.empty(m, dtype=np.float64)
    for i in range(m):
        if C_raw[i, i] > 1e-30:
            inv_d[i] = 1.0 / np.sqrt(C_raw[i, i])
        else:
            inv_d[i] = 1.0

    C_norm = np.empty((m, m), dtype=np.float64)
    for i in range(m):
        di = inv_d[i]
        for j in range(m):
            C_norm[i, j] = 0.5 * (C_raw[i, j] + C_raw[j, i]) * di * inv_d[j]

    rank_tol = 1e-8
    is_full_rank = (m <= n)
    if is_full_rank:
        C_probe = C_norm.copy()
        for i in range(m):
            C_probe[i, i] -= rank_tol
        for j in range(m):
            s = C_probe[j, j]
            for k in range(j):
                s -= C_probe[j, k] * C_probe[j, k]
            if s <= 0.0:
                is_full_rank = False
                break
            diag_val = np.sqrt(s)
            inv_diag = 1.0 / diag_val
            C_probe[j, j] = diag_val
            for i in range(j + 1, m):
                v = C_probe[i, j]
                for k in range(j):
                    v -= C_probe[i, k] * C_probe[j, k]
                C_probe[i, j] = v * inv_diag

    if is_full_rank:
        if epsilon > 0.0:
            for i in range(m):
                C_raw[i, i] += epsilon
        return np.linalg.solve(C_raw, RHS_lambda)

    # Stage 1: Row-equilibrated truncated spectral solve (Gauss's Principle of Least Constraint)
    eigs, vecs = np.linalg.eigh(C_norm)
    rhs_norm = RHS_lambda * inv_d
    vt_rhs = vecs.T @ rhs_norm
    scaled = np.zeros(m, dtype=np.float64)
    reg = epsilon if epsilon > 0.0 else 0.0
    for i in range(m):
        if eigs[i] > rank_tol:
            scaled[i] = vt_rhs[i] / (eigs[i] + reg)
    lam_part = inv_d * (vecs @ scaled)

    if not exact_minimum_norm:
        return lam_part

    # Stage 2: Exact minimum-Euclidean-norm multiplier distribution `min ||lambda||_2 s.t. Phi_q^T lambda = F_c`
    F_c = Phi_q.T @ lam_part
    G = Phi_q @ Phi_q.T
    for i in range(m):
        for j in range(i + 1, m):
            avg = 0.5 * (G[i, j] + G[j, i])
            G[i, j] = avg
            G[j, i] = avg

    g_eigs, g_vecs = np.linalg.eigh(G)
    g_cut = rank_tol * g_eigs[m - 1] if g_eigs[m - 1] > 0.0 else rank_tol
    rhs_g = Phi_q @ F_c
    vt_g = g_vecs.T @ rhs_g
    scaled_g = np.zeros(m, dtype=np.float64)
    for i in range(m):
        if g_eigs[i] > g_cut:
            scaled_g[i] = vt_g[i] / g_eigs[i]
    return g_vecs @ scaled_g


@njit(fastmath=True, cache=True)
def apply_contact_manifold_numba(row_pen, row_tar,
                                 pen_cog, tar_cog,
                                 pen_velocity, tar_velocity,
                                 w_pen_glob, w_tar_glob,
                                 pen_rot_t, tar_rot_t,
                                 points_glob, normals_glob, depths,
                                 stiffness, exponent, damping, d_max,
                                 friction_enabled, mu, slip_tolerance,
                                 Q):
    """Applies one contact manifold into Q and returns accumulated scalar contact forces and weighted CoP sum."""
    total_f_spring = 0.0
    total_f_damp = 0.0
    total_f_normal = 0.0
    total_f_friction = 0.0
    cop_wx = 0.0
    cop_wy = 0.0
    cop_wz = 0.0

    for idx in range(depths.shape[0]):
        p_glob = points_glob[idx]
        n_glob = normals_glob[idx]
        depth = depths[idx]

        r_pen = p_glob - pen_cog
        r_tar = p_glob - tar_cog

        v_pen_point = pen_velocity + np.cross(w_pen_glob, r_pen)
        v_tar_point = tar_velocity + np.cross(w_tar_glob, r_tar)

        v_rel = v_pen_point - v_tar_point
        v_rel_normal = np.dot(v_rel, n_glob)
        v_rel_tangent = v_rel - (v_rel_normal * n_glob)
        v_slip = np.linalg.norm(v_rel_tangent)

        f_spring = stiffness * (depth ** exponent)
        # ADAMS IMPACT-style damping: ramp the coefficient 0 -> damping over [0, d_max],
        # then hold it constant, instead of scaling it by the full (unbounded) depth.
        if d_max > 0.0:
            ramp = depth / d_max
            if ramp > 1.0:
                ramp = 1.0
        else:
            ramp = 1.0
        c_eff = damping * ramp
        f_damp = -c_eff * v_rel_normal
        f_mag_normal = f_spring + f_damp
        if f_mag_normal < 0.0:
            f_mag_normal = 0.0

        f_frict_glob = np.zeros(3)
        f_mag_friction = 0.0

        if friction_enabled and v_slip > 1e-6 and mu > 0.0:
            mu_eff = mu * np.tanh(v_slip / slip_tolerance)
            f_mag_friction = mu_eff * f_mag_normal
            frict_dir = -v_rel_tangent / v_slip
            f_frict_glob = frict_dir * f_mag_friction

        f_pen_glob = (n_glob * f_mag_normal) + f_frict_glob
        f_tar_glob = -f_pen_glob

        total_f_spring += f_spring
        total_f_damp += f_damp
        total_f_normal += f_mag_normal
        total_f_friction += f_mag_friction
        cop_wx += f_mag_normal * p_glob[0]
        cop_wy += f_mag_normal * p_glob[1]
        cop_wz += f_mag_normal * p_glob[2]

        if row_pen >= 0:
            for axis in range(3):
                Q[row_pen + axis] += f_pen_glob[axis]
            t_pen = np.cross(r_pen, f_pen_glob)
            t_pen_loc = pen_rot_t @ t_pen
            for axis in range(3):
                Q[row_pen + 3 + axis] += t_pen_loc[axis]

        if row_tar >= 0:
            for axis in range(3):
                Q[row_tar + axis] += f_tar_glob[axis]
            t_tar = np.cross(r_tar, f_tar_glob)
            t_tar_loc = tar_rot_t @ t_tar
            for axis in range(3):
                Q[row_tar + 3 + axis] += t_tar_loc[axis]

    return total_f_spring, total_f_damp, total_f_normal, total_f_friction, cop_wx, cop_wy, cop_wz


# ==========================================
# ROBOTICS KINEMATICS & IK NUMBA KERNELS
# ==========================================
# Step / DOF type codes for Robotics kernels:
#   0 = FIXED, 1 = REVOLUTE, 2 = PRISMATIC
# IK mode codes:
#   0 = 6D Full Pose, 1 = 3D Position Only, 2 = 5D Position + Tool Z-Axis

@njit(fastmath=True, cache=True)
def matrix_to_pos_angles_deg_numba(R):
    """
    Converts a 3x3 rotation matrix to SimPhant's [Yaw(Z), Pitch(Y), Roll(X)] Euler angles in degrees
    (extrinsic 'xyz' convention matching RigidBody.pos_angles and RFrame.orientation).
    """
    sy = np.hypot(R[0, 0], R[1, 0])
    rad2deg = 180.0 / np.pi
    if sy > 1e-7:
        ang_x = np.arctan2(R[2, 1], R[2, 2])
        ang_y = np.arctan2(-R[2, 0], sy)
        ang_z = np.arctan2(R[1, 0], R[0, 0])
    else:
        ang_y = np.arctan2(-R[2, 0], sy)
        ang_z = 0.0
        if R[2, 0] < 0.0:
            ang_x = np.arctan2(R[0, 1], R[1, 1])
        else:
            ang_x = np.arctan2(-R[0, 1], R[1, 1])
    out = np.empty(3, dtype=np.float64)
    out[0] = ang_z * rad2deg
    out[1] = ang_y * rad2deg
    out[2] = ang_x * rad2deg
    return out


@njit(fastmath=True, cache=True)
def pos_angles_deg_to_matrix_numba(ori_zyx_deg):
    """Converts SimPhant's [Yaw(Z), Pitch(Y), Roll(X)] angles in degrees to a 3x3 rotation matrix."""
    deg2rad = np.pi / 180.0
    az = ori_zyx_deg[0] * deg2rad
    ay = ori_zyx_deg[1] * deg2rad
    ax = ori_zyx_deg[2] * deg2rad
    cx, sx = np.cos(ax), np.sin(ax)
    cy, sy = np.cos(ay), np.sin(ay)
    cz, sz = np.cos(az), np.sin(az)
    R = np.empty((3, 3), dtype=np.float64)
    R[0, 0] = cz * cy
    R[0, 1] = cz * sy * sx - sz * cx
    R[0, 2] = cz * sy * cx + sz * sx
    R[1, 0] = sz * cy
    R[1, 1] = sz * sy * sx + cz * cx
    R[1, 2] = sz * sy * cx - cz * sx
    R[2, 0] = -sy
    R[2, 1] = cy * sx
    R[2, 2] = cy * cx
    return R


@njit(fastmath=True, cache=True)
def so3_rotvec_numba(R):
    """Exact SO(3) logarithmic map (rotation vector axis * angle in rad) for a 3x3 rotation matrix."""
    vx = 0.5 * (R[2, 1] - R[1, 2])
    vy = 0.5 * (R[0, 2] - R[2, 0])
    vz = 0.5 * (R[1, 0] - R[0, 1])
    s = np.sqrt(vx * vx + vy * vy + vz * vz)
    c = 0.5 * (R[0, 0] + R[1, 1] + R[2, 2] - 1.0)
    if c > 1.0:
        c = 1.0
    elif c < -1.0:
        c = -1.0
    out = np.empty(3, dtype=np.float64)
    if s > 1e-8:
        scale = np.arctan2(s, c) / s
        out[0] = vx * scale
        out[1] = vy * scale
        out[2] = vz * scale
        return out
    if c > 0.0:
        out[0] = vx
        out[1] = vy
        out[2] = vz
        return out
    # Near 180 degrees: extract unit axis from symmetric part 0.5 * (R + I)
    xx = max(0.0, 0.5 * (R[0, 0] + 1.0))
    yy = max(0.0, 0.5 * (R[1, 1] + 1.0))
    zz = max(0.0, 0.5 * (R[2, 2] + 1.0))
    ax = np.sqrt(xx)
    ay = np.sqrt(yy)
    az = np.sqrt(zz)
    if ax >= ay and ax >= az:
        if R[0, 1] + R[1, 0] < 0.0:
            ay = -ay
        if R[0, 2] + R[2, 0] < 0.0:
            az = -az
    elif ay >= ax and ay >= az:
        if R[0, 1] + R[1, 0] < 0.0:
            ax = -ax
        if R[1, 2] + R[2, 1] < 0.0:
            az = -az
    else:
        if R[0, 2] + R[2, 0] < 0.0:
            ax = -ax
        if R[1, 2] + R[2, 1] < 0.0:
            ay = -ay
    norm = np.sqrt(ax * ax + ay * ay + az * az)
    if norm > 1e-12:
        scale = np.arctan2(s, c) / norm
        out[0] = ax * scale
        out[1] = ay * scale
        out[2] = az * scale
        return out
    out[0] = np.pi
    out[1] = 0.0
    out[2] = 0.0
    return out


@njit(fastmath=True, cache=True)
def forward_kinematics_chain_numba(
    q,
    base_pos,
    base_rot,
    step_types,
    step_signs,
    step_dof_idx,
    step_p_parent,
    step_p_child,
    step_F_parent,
    step_F_child_T,
    step_axis_parent,
    tcp_local_pos,
    tcp_local_rot,
):
    """
    Evaluates Forward Kinematics along a packed serial chain in compiled machine code.
    Returns (body_pos, body_rot, joint_anchors, joint_axes, tcp_pos, tcp_rot).
    """
    n_steps = step_types.shape[0]
    n_dof = q.shape[0]

    body_pos = np.empty((n_steps + 1, 3), dtype=np.float64)
    body_rot = np.empty((n_steps + 1, 3, 3), dtype=np.float64)
    joint_anchors = np.empty((n_dof, 3), dtype=np.float64)
    joint_axes = np.empty((n_dof, 3), dtype=np.float64)

    body_pos[0] = base_pos
    body_rot[0] = base_rot

    Rz = np.eye(3, dtype=np.float64)

    for s in range(n_steps):
        r_p = body_pos[s]
        A_p = body_rot[s]
        j_type = step_types[s]
        sign = step_signs[s]
        dof_i = step_dof_idx[s]
        q_val = q[dof_i] if dof_i >= 0 else 0.0

        anchor_glob = r_p + A_p @ step_p_parent[s]
        axis_glob = (A_p @ step_axis_parent[s]) * sign
        norm_ax = np.linalg.norm(axis_glob)
        if norm_ax > 1e-12:
            axis_glob = axis_glob / norm_ax

        if dof_i >= 0:
            joint_anchors[dof_i] = anchor_glob
            joint_axes[dof_i] = axis_glob

        F_p = step_F_parent[s]
        F_c_T = step_F_child_T[s]

        if j_type == 1:  # REVOLUTE
            th = sign * q_val
            ct = np.cos(th)
            st = np.sin(th)
            Rz[0, 0] = ct
            Rz[0, 1] = -st
            Rz[1, 0] = st
            Rz[1, 1] = ct
            A_c = (A_p @ F_p) @ (Rz @ F_c_T)
            r_c = anchor_glob - A_c @ step_p_child[s]
        elif j_type == 2:  # PRISMATIC
            A_c = A_p @ (F_p @ F_c_T)
            r_c = anchor_glob + q_val * axis_glob - A_c @ step_p_child[s]
        else:  # FIXED
            A_c = A_p @ (F_p @ F_c_T)
            r_c = anchor_glob - A_c @ step_p_child[s]

        body_pos[s + 1] = r_c
        body_rot[s + 1] = A_c

    r_ee = body_pos[n_steps]
    A_ee = body_rot[n_steps]
    tcp_pos = r_ee + A_ee @ tcp_local_pos
    tcp_rot = A_ee @ tcp_local_rot

    return body_pos, body_rot, joint_anchors, joint_axes, tcp_pos, tcp_rot


@njit(fastmath=True, cache=True)
def compute_geometric_jacobian_numba(dof_types, joint_anchors, joint_axes, tcp_pos):
    """Computes the 6 x N_dof analytical Geometric Jacobian J(q)."""
    n_dof = dof_types.shape[0]
    J = np.zeros((6, n_dof), dtype=np.float64)
    for k in range(n_dof):
        u_k = joint_axes[k]
        if dof_types[k] == 1:  # REVOLUTE
            diff = tcp_pos - joint_anchors[k]
            J[0, k] = u_k[1] * diff[2] - u_k[2] * diff[1]
            J[1, k] = u_k[2] * diff[0] - u_k[0] * diff[2]
            J[2, k] = u_k[0] * diff[1] - u_k[1] * diff[0]
            J[3, k] = u_k[0]
            J[4, k] = u_k[1]
            J[5, k] = u_k[2]
        elif dof_types[k] == 2:  # PRISMATIC
            J[0, k] = u_k[0]
            J[1, k] = u_k[1]
            J[2, k] = u_k[2]
    return J


@njit(fastmath=True, cache=True)
def compute_pose_error_numba(tcp_pos, tcp_rot, target_pos, target_rot, mode_code):
    """
    Computes 6D task-space error vector [e_pos; e_rot] and scalar (pos_err_m, rot_err_rad).
    mode_code: 0 = 6D, 1 = PositionOnly, 2 = PositionPlusAxis.
    """
    err_vec = np.zeros(6, dtype=np.float64)
    e_pos = target_pos - tcp_pos
    err_vec[0] = e_pos[0]
    err_vec[1] = e_pos[1]
    err_vec[2] = e_pos[2]
    pos_err_m = np.sqrt(e_pos[0] * e_pos[0] + e_pos[1] * e_pos[1] + e_pos[2] * e_pos[2])

    if mode_code == 1:  # PositionOnly
        return err_vec, pos_err_m, 0.0

    if mode_code == 2:  # PositionPlusAxis
        z_curr = np.ascontiguousarray(tcp_rot[:, 2])
        z_targ = np.ascontiguousarray(target_rot[:, 2])
        cx = z_curr[1] * z_targ[2] - z_curr[2] * z_targ[1]
        cy = z_curr[2] * z_targ[0] - z_curr[0] * z_targ[2]
        cz = z_curr[0] * z_targ[1] - z_curr[1] * z_targ[0]
        sin_ang = np.sqrt(cx * cx + cy * cy + cz * cz)
        cos_ang = z_curr[0] * z_targ[0] + z_curr[1] * z_targ[1] + z_curr[2] * z_targ[2]
        if cos_ang > 1.0:
            cos_ang = 1.0
        elif cos_ang < -1.0:
            cos_ang = -1.0
        rot_err_rad = np.arctan2(sin_ang, cos_ang)
        if sin_ang > 1e-9:
            scale = rot_err_rad / sin_ang
            err_vec[3] = cx * scale
            err_vec[4] = cy * scale
            err_vec[5] = cz * scale
        elif cos_ang < 0.0:
            if abs(z_curr[0]) < 0.9:
                px, py, pz = 1.0, 0.0, 0.0
            else:
                px, py, pz = 0.0, 1.0, 0.0
            ax = z_curr[1] * pz - z_curr[2] * py
            ay = z_curr[2] * px - z_curr[0] * pz
            az = z_curr[0] * py - z_curr[1] * px
            nrm = np.sqrt(ax * ax + ay * ay + az * az)
            err_vec[3] = ax / nrm * np.pi
            err_vec[4] = ay / nrm * np.pi
            err_vec[5] = az / nrm * np.pi
        return err_vec, pos_err_m, rot_err_rad

    # mode_code == 0: Full 6D Pose
    R_err = target_rot @ np.ascontiguousarray(tcp_rot.T)
    e_rot = so3_rotvec_numba(R_err)
    err_vec[3] = e_rot[0]
    err_vec[4] = e_rot[1]
    err_vec[5] = e_rot[2]
    rot_err_rad = np.sqrt(e_rot[0] * e_rot[0] + e_rot[1] * e_rot[1] + e_rot[2] * e_rot[2])
    return err_vec, pos_err_m, rot_err_rad


@njit(fastmath=True, cache=True)
def solve_ik_dls_numba(
    q_seed,
    base_pos,
    base_rot,
    step_types,
    step_signs,
    step_dof_idx,
    step_p_parent,
    step_p_child,
    step_F_parent,
    step_F_child_T,
    step_axis_parent,
    dof_types,
    tcp_local_pos,
    tcp_local_rot,
    target_pos,
    target_rot,
    mode_code,
    enforce_limits,
    q_min,
    q_max,
    is_bounded,
    q_mid,
    pos_tol_m,
    rot_tol_rad,
    max_iters,
    damping,
    max_step_rad,
):
    """
    Compiled Damped Least-Squares (Levenberg-Marquardt) IK solver with active-set box limits
    and backtracking line search. Returns (q, iters_used, pos_err_m, rot_err_rad, tcp_pos, tcp_rot).
    """
    n_dof = q_seed.shape[0]
    check_rot = (mode_code != 1)
    m_task = 3 if mode_code == 1 else 6
    rot_weight = 0.35 if check_rot else 0.0

    q = q_seed.copy()
    _, _, joint_anchors, joint_axes, tcp_pos, tcp_rot = forward_kinematics_chain_numba(
        q, base_pos, base_rot, step_types, step_signs, step_dof_idx,
        step_p_parent, step_p_child, step_F_parent, step_F_child_T,
        step_axis_parent, tcp_local_pos, tcp_local_rot,
    )
    err_vec, pos_err_m, rot_err_rad = compute_pose_error_numba(
        tcp_pos, tcp_rot, target_pos, target_rot, mode_code
    )

    lam = damping if damping > 1e-4 else 1e-4
    iters_used = 0
    alphas = np.array([1.0, 0.5, 0.25, 0.1], dtype=np.float64)

    for it in range(1, max_iters + 1):
        if pos_err_m <= pos_tol_m and (not check_rot or rot_err_rad <= rot_tol_rad):
            iters_used = it - 1
            break
        iters_used = it

        J_full = compute_geometric_jacobian_numba(dof_types, joint_anchors, joint_axes, tcp_pos)

        J_eff = np.empty((m_task, n_dof), dtype=np.float64)
        e_eff = np.empty(m_task, dtype=np.float64)
        for r in range(3):
            e_eff[r] = err_vec[r]
            for c in range(n_dof):
                J_eff[r, c] = J_full[r, c]
        if m_task == 6:
            for r in range(3, 6):
                e_eff[r] = err_vec[r] * rot_weight
                for c in range(n_dof):
                    J_eff[r, c] = J_full[r, c] * rot_weight

        curr_cost = np.linalg.norm(e_eff)
        lam_eff = lam * (1.0 + 0.5 * curr_cost)
        lam_sq = lam_eff * lam_eff

        free_mask = np.ones(n_dof, dtype=np.bool_)
        dq = np.zeros(n_dof, dtype=np.float64)

        for _ in range(n_dof + 1):
            n_free = 0
            for idx in range(n_dof):
                if free_mask[idx]:
                    n_free += 1
            if n_free == 0:
                dq[:] = 0.0
                break

            J_free = np.empty((m_task, n_free), dtype=np.float64)
            free_indices = np.empty(n_free, dtype=np.int32)
            col_ptr = 0
            for idx in range(n_dof):
                if free_mask[idx]:
                    free_indices[col_ptr] = idx
                    for r in range(m_task):
                        J_free[r, col_ptr] = J_eff[r, idx]
                    col_ptr += 1

            JJT = J_free @ np.ascontiguousarray(J_free.T)
            for r in range(m_task):
                JJT[r, r] += lam_sq

            y_task = np.linalg.solve(JJT, e_eff)
            dq_free = np.ascontiguousarray(J_free.T) @ y_task

            if enforce_limits and n_free > m_task:
                bias = np.empty(n_free, dtype=np.float64)
                for c in range(n_free):
                    orig_i = free_indices[c]
                    bias[c] = q_mid[orig_i] - q[orig_i]
                Jb = J_free @ bias
                y_null = np.linalg.solve(JJT, Jb)
                proj_bias = bias - (np.ascontiguousarray(J_free.T) @ y_null)
                dq_free = dq_free + 0.05 * proj_bias

            dq[:] = 0.0
            for c in range(n_free):
                dq[free_indices[c]] = dq_free[c]

            if not enforce_limits:
                break

            newly_clamped = False
            for idx in range(n_dof):
                if not free_mask[idx] or not is_bounded[idx]:
                    continue
                if q[idx] <= q_min[idx] + 1e-7 and dq[idx] < 0.0:
                    free_mask[idx] = False
                    newly_clamped = True
                elif q[idx] >= q_max[idx] - 1e-7 and dq[idx] > 0.0:
                    free_mask[idx] = False
                    newly_clamped = True
            if not newly_clamped:
                break

        max_abs_dq = 0.0
        for idx in range(n_dof):
            a_dq = abs(dq[idx])
            if a_dq > max_abs_dq:
                max_abs_dq = a_dq
        if max_abs_dq < 1e-9:
            break
        if max_abs_dq > max_step_rad:
            dq = dq * (max_step_rad / max_abs_dq)

        accepted = False
        for a_idx in range(4):
            alpha = alphas[a_idx]
            q_trial = q + alpha * dq
            if enforce_limits:
                for idx in range(n_dof):
                    if is_bounded[idx]:
                        if q_trial[idx] < q_min[idx]:
                            q_trial[idx] = q_min[idx]
                        elif q_trial[idx] > q_max[idx]:
                            q_trial[idx] = q_max[idx]

            _, _, ja_t, jx_t, tp_t, tr_t = forward_kinematics_chain_numba(
                q_trial, base_pos, base_rot, step_types, step_signs, step_dof_idx,
                step_p_parent, step_p_child, step_F_parent, step_F_child_T,
                step_axis_parent, tcp_local_pos, tcp_local_rot,
            )
            err_t, p_err_t, r_err_t = compute_pose_error_numba(
                tp_t, tr_t, target_pos, target_rot, mode_code
            )
            if m_task == 3:
                trial_cost = np.sqrt(err_t[0] ** 2 + err_t[1] ** 2 + err_t[2] ** 2)
            else:
                trial_cost = np.sqrt(
                    err_t[0] ** 2 + err_t[1] ** 2 + err_t[2] ** 2
                    + (rot_weight * err_t[3]) ** 2
                    + (rot_weight * err_t[4]) ** 2
                    + (rot_weight * err_t[5]) ** 2
                )

            if trial_cost < curr_cost or a_idx == 3:
                q = q_trial
                joint_anchors = ja_t
                joint_axes = jx_t
                tcp_pos = tp_t
                tcp_rot = tr_t
                err_vec = err_t
                pos_err_m = p_err_t
                rot_err_rad = r_err_t
                if trial_cost < curr_cost:
                    lam = max(lam * 0.85, 1e-4)
                else:
                    lam = min(lam * 1.5, 1.0)
                accepted = True
                break

        if not accepted:
            break

    return q, iters_used, pos_err_m, rot_err_rad, tcp_pos, tcp_rot


# ==========================================
# ANALYTICAL PRIMITIVE CONTACT NUMBA KERNELS
# ==========================================

@njit(cache=True)
def _clamp_box_point_numba(px, py, pz, hx, hy, hz):
    qx = -hx if px < -hx else (hx if px > hx else px)
    qy = -hy if py < -hy else (hy if py > hy else py)
    qz = -hz if pz < -hz else (hz if pz > hz else pz)
    return qx, qy, qz


@njit(cache=True)
def _sdf_box_point_numba(px, py, pz, hx, hy, hz):
    dx = abs(px) - hx
    dy = abs(py) - hy
    dz = abs(pz) - hz
    ox = dx if dx > 0.0 else 0.0
    oy = dy if dy > 0.0 else 0.0
    oz = dz if dz > 0.0 else 0.0
    out_d = math.sqrt(ox * ox + oy * oy + oz * oz)
    m = dx if dx > dy else dy
    if dz > m:
        m = dz
    in_d = m if m < 0.0 else 0.0
    return out_d + in_d


@njit(cache=True)
def _clip_polygon_halfspace_numba(in_verts, n_in, nx, ny, nz, offset, out_verts):
    """Clips convex 3D polygon `in_verts[:n_in]` to `dot(x, n) <= offset` into `out_verts`."""
    if n_in < 3:
        return 0
    out_count = 0
    v_prev_x = in_verts[n_in - 1, 0]
    v_prev_y = in_verts[n_in - 1, 1]
    v_prev_z = in_verts[n_in - 1, 2]
    d_prev = v_prev_x * nx + v_prev_y * ny + v_prev_z * nz - offset
    prev_in = d_prev <= 1e-14

    for i in range(n_in):
        v_curr_x = in_verts[i, 0]
        v_curr_y = in_verts[i, 1]
        v_curr_z = in_verts[i, 2]
        d_curr = v_curr_x * nx + v_curr_y * ny + v_curr_z * nz - offset
        curr_in = d_curr <= 1e-14

        if curr_in != prev_in:
            denom = d_prev - d_curr
            t = d_prev / denom if abs(denom) > 1e-30 else 0.5
            out_verts[out_count, 0] = v_prev_x + t * (v_curr_x - v_prev_x)
            out_verts[out_count, 1] = v_prev_y + t * (v_curr_y - v_prev_y)
            out_verts[out_count, 2] = v_prev_z + t * (v_curr_z - v_prev_z)
            out_count += 1

        if curr_in:
            out_verts[out_count, 0] = v_curr_x
            out_verts[out_count, 1] = v_curr_y
            out_verts[out_count, 2] = v_curr_z
            out_count += 1

        v_prev_x, v_prev_y, v_prev_z = v_curr_x, v_curr_y, v_curr_z
        d_prev = d_curr
        prev_in = curr_in

    return out_count if out_count >= 3 else 0


@njit(cache=True)
def _polygon_area_centroid_numba(verts, n_verts):
    """Returns `(area, cx, cy, cz)` for planar convex polygon `verts[:n_verts]`."""
    v0x, v0y, v0z = verts[0, 0], verts[0, 1], verts[0, 2]
    area_sum = 0.0
    cx = 0.0
    cy = 0.0
    cz = 0.0
    for i in range(1, n_verts - 1):
        v1x, v1y, v1z = verts[i, 0], verts[i, 1], verts[i, 2]
        v2x, v2y, v2z = verts[i + 1, 0], verts[i + 1, 1], verts[i + 1, 2]
        e1x, e1y, e1z = v1x - v0x, v1y - v0y, v1z - v0z
        e2x, e2y, e2z = v2x - v0x, v2y - v0y, v2z - v0z
        crx = e1y * e2z - e1z * e2y
        cry = e1z * e2x - e1x * e2z
        crz = e1x * e2y - e1y * e2x
        tri_a = 0.5 * math.sqrt(crx * crx + cry * cry + crz * crz)
        area_sum += tri_a
        cx += tri_a * (v0x + v1x + v2x) / 3.0
        cy += tri_a * (v0y + v1y + v2y) / 3.0
        cz += tri_a * (v0z + v1z + v2z) / 3.0
    if area_sum <= 1e-24:
        return 0.0, v0x, v0y, v0z
    return area_sum, cx / area_sum, cy / area_sum, cz / area_sum


@njit(cache=True)
def _fill_box_face_quad_numba(face_idx, hx, hy, hz, out_quad):
    """Populates the 4 CCW vertices and outward unit normal of canonical Box face `face_idx` (0..5)."""
    if face_idx == 0:  # +X
        out_quad[0] = (hx, -hy, -hz); out_quad[1] = (hx, hy, -hz)
        out_quad[2] = (hx, hy, hz);   out_quad[3] = (hx, -hy, hz)
        return 1.0, 0.0, 0.0, hx
    if face_idx == 1:  # -X
        out_quad[0] = (-hx, -hy, hz);  out_quad[1] = (-hx, hy, hz)
        out_quad[2] = (-hx, hy, -hz);  out_quad[3] = (-hx, -hy, -hz)
        return -1.0, 0.0, 0.0, hx
    if face_idx == 2:  # +Y
        out_quad[0] = (-hx, hy, -hz); out_quad[1] = (-hx, hy, hz)
        out_quad[2] = (hx, hy, hz);   out_quad[3] = (hx, hy, -hz)
        return 0.0, 1.0, 0.0, hy
    if face_idx == 3:  # -Y
        out_quad[0] = (-hx, -hy, hz);  out_quad[1] = (-hx, -hy, -hz)
        out_quad[2] = (hx, -hy, -hz);  out_quad[3] = (hx, -hy, hz)
        return 0.0, -1.0, 0.0, hy
    if face_idx == 4:  # +Z
        out_quad[0] = (-hx, -hy, hz); out_quad[1] = (hx, -hy, hz)
        out_quad[2] = (hx, hy, hz);   out_quad[3] = (-hx, hy, hz)
        return 0.0, 0.0, 1.0, hz
    # face_idx == 5: -Z
    out_quad[0] = (-hx, hy, -hz);  out_quad[1] = (hx, hy, -hz)
    out_quad[2] = (hx, -hy, -hz);  out_quad[3] = (-hx, -hy, -hz)
    return 0.0, 0.0, -1.0, hz


@njit(cache=True)
def box_plane_contact_numba(hx, hy, hz, nlx, nly, nlz, signed_center_h):
    """
    Exact analytical contact between Box(hx, hy, hz) and an infinite half-space Plane.
    `(nlx, nly, nlz)` is the Plane's unit outward (+Z empty-space) normal in Box local coordinates.
    Returns `(status, cx, cy, cz, depth)` in Box local coordinates:
      status == 0: separated / touching
      status == 1: valid overlap
      status == -1: ContactResolutionError (complete submersion or wrap-around)
    """
    ext = hx * abs(nlx) + hy * abs(nly) + hz * abs(nlz)
    depth = ext - signed_center_h
    if depth <= 1e-12:
        return 0, 0.0, 0.0, 0.0, 0.0
    if signed_center_h + ext <= 1e-12:
        return -1, 0.0, 0.0, 0.0, 0.0

    # Plane half-space in Box local coords: dot(x, n_loc) <= -signed_center_h
    plane_off = -signed_center_h

    buf_a = np.empty((16, 3), dtype=np.float64)
    buf_b = np.empty((16, 3), dtype=np.float64)
    face_verts = np.empty((7, 16, 3), dtype=np.float64)
    face_counts = np.empty(7, dtype=np.int32)
    face_centers = np.empty((7, 3), dtype=np.float64)
    n_faces = 0

    for f_idx in range(6):
        fnx, fny, fnz, _ = _fill_box_face_quad_numba(f_idx, hx, hy, hz, buf_a)
        cnt = _clip_polygon_halfspace_numba(buf_a, 4, nlx, nly, nlz, plane_off, buf_b)
        if cnt >= 3:
            area, fcx, fcy, fcz = _polygon_area_centroid_numba(buf_b, cnt)
            if area > 1e-22:
                # Upper/back Box face submerged into Plane -> overlap wraps past separating surface
                if fnx * nlx + fny * nly + fnz * nlz > 0.05:
                    return -1, 0.0, 0.0, 0.0, 0.0
                for vi in range(cnt):
                    face_verts[n_faces, vi, 0] = buf_b[vi, 0]
                    face_verts[n_faces, vi, 1] = buf_b[vi, 1]
                    face_verts[n_faces, vi, 2] = buf_b[vi, 2]
                face_counts[n_faces] = cnt
                face_centers[n_faces, 0] = fcx
                face_centers[n_faces, 1] = fcy
                face_centers[n_faces, 2] = fcz
                n_faces += 1

    # Reconstruct the planar cap polygon lying on dot(x, n_loc) == plane_off from the 12 Box edges
    corners = np.empty((8, 3), dtype=np.float64)
    ci = 0
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            for sz in (-1.0, 1.0):
                corners[ci, 0] = sx * hx
                corners[ci, 1] = sy * hy
                corners[ci, 2] = sz * hz
                ci += 1

    edges_a = (0, 0, 0, 1, 1, 2, 2, 3, 4, 4, 5, 6)
    edges_b = (1, 2, 4, 3, 5, 3, 6, 7, 5, 6, 7, 7)
    cap_pts = np.empty((12, 3), dtype=np.float64)
    n_cap = 0

    for ei in range(12):
        ia = edges_a[ei]
        ib = edges_b[ei]
        ax_p, ay_p, az_p = corners[ia, 0], corners[ia, 1], corners[ia, 2]
        bx_p, by_p, bz_p = corners[ib, 0], corners[ib, 1], corners[ib, 2]
        da = ax_p * nlx + ay_p * nly + az_p * nlz - plane_off
        db = bx_p * nlx + by_p * nly + bz_p * nlz - plane_off
        has_pt = False
        px = py = pz = 0.0
        if abs(da) <= 1e-13 and abs(db) <= 1e-13:
            continue
        elif abs(da) <= 1e-13:
            px, py, pz = ax_p, ay_p, az_p
            has_pt = True
        elif abs(db) <= 1e-13:
            px, py, pz = bx_p, by_p, bz_p
            has_pt = True
        elif (da < 0.0 and db > 0.0) or (da > 0.0 and db < 0.0):
            t = da / (da - db)
            px = ax_p + t * (bx_p - ax_p)
            py = ay_p + t * (by_p - ay_p)
            pz = az_p + t * (bz_p - az_p)
            has_pt = True
        if has_pt:
            dup = False
            for k in range(n_cap):
                if ((px - cap_pts[k, 0]) ** 2 + (py - cap_pts[k, 1]) ** 2 + (pz - cap_pts[k, 2]) ** 2) <= 1e-24:
                    dup = True
                    break
            if not dup and n_cap < 12:
                cap_pts[n_cap, 0] = px
                cap_pts[n_cap, 1] = py
                cap_pts[n_cap, 2] = pz
                n_cap += 1

    if n_cap >= 3:
        mcx = mcy = mcz = 0.0
        for k in range(n_cap):
            mcx += cap_pts[k, 0]
            mcy += cap_pts[k, 1]
            mcz += cap_pts[k, 2]
        mcx /= n_cap; mcy /= n_cap; mcz /= n_cap

        if abs(nlx) < 0.9:
            u1x, u1y, u1z = 0.0, nlz, -nly
        else:
            u1x, u1y, u1z = -nlz, 0.0, nlx
        u1m = math.sqrt(u1x * u1x + u1y * u1y + u1z * u1z)
        u1x /= u1m; u1y /= u1m; u1z /= u1m
        u2x = nly * u1z - nlz * u1y
        u2y = nlz * u1x - nlx * u1z
        u2z = nlx * u1y - nly * u1x

        angs = np.empty(12, dtype=np.float64)
        for k in range(n_cap):
            rx, ry, rz = cap_pts[k, 0] - mcx, cap_pts[k, 1] - mcy, cap_pts[k, 2] - mcz
            angs[k] = math.atan2(rx * u2x + ry * u2y + rz * u2z, rx * u1x + ry * u1y + rz * u1z)

        # Insertion sort by angle
        for i in range(1, n_cap):
            key_a = angs[i]
            kx, ky, kz = cap_pts[i, 0], cap_pts[i, 1], cap_pts[i, 2]
            j = i - 1
            while j >= 0 and angs[j] > key_a:
                angs[j + 1] = angs[j]
                cap_pts[j + 1, 0] = cap_pts[j, 0]
                cap_pts[j + 1, 1] = cap_pts[j, 1]
                cap_pts[j + 1, 2] = cap_pts[j, 2]
                j -= 1
            angs[j + 1] = key_a
            cap_pts[j + 1, 0] = kx
            cap_pts[j + 1, 1] = ky
            cap_pts[j + 1, 2] = kz

        for k in range(n_cap):
            buf_a[k, 0] = cap_pts[k, 0]
            buf_a[k, 1] = cap_pts[k, 1]
            buf_a[k, 2] = cap_pts[k, 2]
        cap_area, fcx, fcy, fcz = _polygon_area_centroid_numba(buf_a, n_cap)
        if cap_area > 1e-22:
            for k in range(n_cap):
                face_verts[n_faces, k, 0] = buf_a[k, 0]
                face_verts[n_faces, k, 1] = buf_a[k, 1]
                face_verts[n_faces, k, 2] = buf_a[k, 2]
            face_counts[n_faces] = n_cap
            face_centers[n_faces, 0] = fcx
            face_centers[n_faces, 1] = fcy
            face_centers[n_faces, 2] = fcz
            n_faces += 1

    if n_faces >= 4:
        rx = ry = rz = 0.0
        for fi in range(n_faces):
            rx += face_centers[fi, 0]
            ry += face_centers[fi, 1]
            rz += face_centers[fi, 2]
        rx /= n_faces; ry /= n_faces; rz /= n_faces

        vol = 0.0
        vcx = vcy = vcz = 0.0
        for fi in range(n_faces):
            cnt = face_counts[fi]
            v0x, v0y, v0z = face_verts[fi, 0, 0], face_verts[fi, 0, 1], face_verts[fi, 0, 2]
            for i in range(1, cnt - 1):
                v1x, v1y, v1z = face_verts[fi, i, 0], face_verts[fi, i, 1], face_verts[fi, i, 2]
                v2x, v2y, v2z = face_verts[fi, i + 1, 0], face_verts[fi, i + 1, 1], face_verts[fi, i + 1, 2]
                d1x, d1y, d1z = v1x - rx, v1y - ry, v1z - rz
                d2x, d2y, d2z = v2x - rx, v2y - ry, v2z - rz
                d0x, d0y, d0z = v0x - rx, v0y - ry, v0z - rz
                crx = d1y * d2z - d1z * d2y
                cry = d1z * d2x - d1x * d2z
                crz = d1x * d2y - d1y * d2x
                vt = abs(crx * d0x + cry * d0y + crz * d0z) / 6.0
                vol += vt
                vcx += vt * 0.25 * (rx + v0x + v1x + v2x)
                vcy += vt * 0.25 * (ry + v0y + v1y + v2y)
                vcz += vt * 0.25 * (rz + v0z + v1z + v2z)
        if vol > 1e-36:
            return 1, vcx / vol, vcy / vol, vcz / vol, depth

    # Ultra-shallow picometer vertex/edge fallback
    vx = -hx if nlx >= 0.0 else hx
    vy = -hy if nly >= 0.0 else hy
    vz = -hz if nlz >= 0.0 else hz
    if abs(nlx) <= 1e-12: vx = 0.0
    if abs(nly) <= 1e-12: vy = 0.0
    if abs(nlz) <= 1e-12: vz = 0.0
    return 1, vx + 0.5 * depth * nlx, vy + 0.5 * depth * nly, vz + 0.5 * depth * nlz, depth


@njit(cache=True)
def box_box_contact_numba(hax, hay, haz, hbx, hby, hbz, R_ab, t_ab):
    """
    Exact 3D Sutherland-Hodgman polyhedron intersection for Box A vs Box B in Box A's local frame.
    Returns `(status, cx, cy, cz, nx, ny, nz, depth)` in Box A's local frame:
      status == 0: separated / touching
      status == 1: valid overlap (`n` pushes Box A away from Box B)
      status == -1: ContactResolutionError (containment or wrap-around)
    """
    tx, ty, tz = t_ab[0], t_ab[1], t_ab[2]

    # 1. Fast 15-axis Separating Axis Theorem (SAT) early-out
    r00, r01, r02 = abs(R_ab[0, 0]) + 1e-15, abs(R_ab[0, 1]) + 1e-15, abs(R_ab[0, 2]) + 1e-15
    r10, r11, r12 = abs(R_ab[1, 0]) + 1e-15, abs(R_ab[1, 1]) + 1e-15, abs(R_ab[1, 2]) + 1e-15
    r20, r21, r22 = abs(R_ab[2, 0]) + 1e-15, abs(R_ab[2, 1]) + 1e-15, abs(R_ab[2, 2]) + 1e-15

    # 3 axes of A
    if abs(tx) >= hax + hbx * r00 + hby * r01 + hbz * r02:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    if abs(ty) >= hay + hbx * r10 + hby * r11 + hbz * r12:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    if abs(tz) >= haz + hbx * r20 + hby * r21 + hbz * r22:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    # 3 axes of B
    tbx = tx * R_ab[0, 0] + ty * R_ab[1, 0] + tz * R_ab[2, 0]
    tby = tx * R_ab[0, 1] + ty * R_ab[1, 1] + tz * R_ab[2, 1]
    tbz = tx * R_ab[0, 2] + ty * R_ab[1, 2] + tz * R_ab[2, 2]
    if abs(tbx) >= hbx + hax * r00 + hay * r10 + haz * r20:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    if abs(tby) >= hby + hax * r01 + hay * r11 + haz * r21:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    if abs(tbz) >= hbz + hax * r02 + hay * r12 + haz * r22:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    # 9 edge-edge cross-product axes (A_i x B_j)
    if abs(tz * R_ab[1, 0] - ty * R_ab[2, 0]) >= hay * r20 + haz * r10 + hby * r02 + hbz * r01:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    if abs(tz * R_ab[1, 1] - ty * R_ab[2, 1]) >= hay * r21 + haz * r11 + hbx * r02 + hbz * r00:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    if abs(tz * R_ab[1, 2] - ty * R_ab[2, 2]) >= hay * r22 + haz * r12 + hbx * r01 + hby * r00:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    if abs(tx * R_ab[2, 0] - tz * R_ab[0, 0]) >= hax * r20 + haz * r00 + hby * r12 + hbz * r11:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    if abs(tx * R_ab[2, 1] - tz * R_ab[0, 1]) >= hax * r21 + haz * r01 + hbx * r12 + hbz * r10:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    if abs(tx * R_ab[2, 2] - tz * R_ab[0, 2]) >= hax * r22 + haz * r02 + hbx * r11 + hby * r10:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    if abs(ty * R_ab[0, 0] - tx * R_ab[1, 0]) >= hax * r10 + hay * r00 + hby * r22 + hbz * r21:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    if abs(ty * R_ab[0, 1] - tx * R_ab[1, 1]) >= hax * r11 + hay * r01 + hbx * r22 + hbz * r20:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    if abs(ty * R_ab[0, 2] - tx * R_ab[1, 2]) >= hax * r12 + hay * r02 + hbx * r21 + hby * r20:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    # 2. Build the 6 planes of A and 6 planes of B in A's local frame
    a_planes = np.empty((6, 4), dtype=np.float64)
    a_planes[0] = (1.0, 0.0, 0.0, hax);  a_planes[1] = (-1.0, 0.0, 0.0, hax)
    a_planes[2] = (0.0, 1.0, 0.0, hay);  a_planes[3] = (0.0, -1.0, 0.0, hay)
    a_planes[4] = (0.0, 0.0, 1.0, haz);  a_planes[5] = (0.0, 0.0, -1.0, haz)

    b_planes = np.empty((6, 4), dtype=np.float64)
    b_quad_loc = np.empty((4, 3), dtype=np.float64)
    for fi in range(6):
        lnx, lny, lnz, ext_b = _fill_box_face_quad_numba(fi, hbx, hby, hbz, b_quad_loc)
        gnx = R_ab[0, 0] * lnx + R_ab[0, 1] * lny + R_ab[0, 2] * lnz
        gny = R_ab[1, 0] * lnx + R_ab[1, 1] * lny + R_ab[1, 2] * lnz
        gnz = R_ab[2, 0] * lnx + R_ab[2, 1] * lny + R_ab[2, 2] * lnz
        off_b = (gnx * tx + gny * ty + gnz * tz) + ext_b
        b_planes[fi, 0] = gnx
        b_planes[fi, 1] = gny
        b_planes[fi, 2] = gnz
        b_planes[fi, 3] = off_b

    face_verts = np.empty((12, 16, 3), dtype=np.float64)
    face_counts = np.empty(12, dtype=np.int32)
    face_normals = np.empty((12, 3), dtype=np.float64)
    face_offsets = np.empty(12, dtype=np.float64)
    face_areas = np.empty(12, dtype=np.float64)
    face_centers = np.empty((12, 3), dtype=np.float64)
    face_self_wt = np.empty(12, dtype=np.float64)  # 1.0 = A, 0.0 = B, 0.5 = flush coplanar A & B
    n_faces = 0

    buf_1 = np.empty((16, 3), dtype=np.float64)
    buf_2 = np.empty((16, 3), dtype=np.float64)

    # 2a. Clip A's 6 faces against B's 6 half-spaces
    for fi in range(6):
        anx, any_, anz, off_a = _fill_box_face_quad_numba(fi, hax, hay, haz, buf_1)
        # Anti-parallel coplanar check (pure 0-thickness touch)
        for bj in range(6):
            dot_ab = anx * b_planes[bj, 0] + any_ * b_planes[bj, 1] + anz * b_planes[bj, 2]
            if dot_ab < -1.0 + 1e-11 and abs(off_a + b_planes[bj, 3]) <= 1e-11:
                return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

        cnt = 4
        for bj in range(6):
            cnt = _clip_polygon_halfspace_numba(
                buf_1, cnt, b_planes[bj, 0], b_planes[bj, 1], b_planes[bj, 2], b_planes[bj, 3], buf_2
            )
            if cnt < 3:
                break
            for vi in range(cnt):
                buf_1[vi, 0] = buf_2[vi, 0]
                buf_1[vi, 1] = buf_2[vi, 1]
                buf_1[vi, 2] = buf_2[vi, 2]

        if cnt >= 3:
            area, fcx, fcy, fcz = _polygon_area_centroid_numba(buf_1, cnt)
            if area > 1e-22:
                wt = 1.0
                for bj in range(6):
                    dot_ab = anx * b_planes[bj, 0] + any_ * b_planes[bj, 1] + anz * b_planes[bj, 2]
                    if dot_ab > 1.0 - 1e-11 and abs(off_a - b_planes[bj, 3]) <= 1e-11:
                        wt = 0.5
                        break
                for vi in range(cnt):
                    face_verts[n_faces, vi, 0] = buf_1[vi, 0]
                    face_verts[n_faces, vi, 1] = buf_1[vi, 1]
                    face_verts[n_faces, vi, 2] = buf_1[vi, 2]
                face_counts[n_faces] = cnt
                face_normals[n_faces, 0] = anx
                face_normals[n_faces, 1] = any_
                face_normals[n_faces, 2] = anz
                face_offsets[n_faces] = off_a
                face_areas[n_faces] = area
                face_centers[n_faces, 0] = fcx
                face_centers[n_faces, 1] = fcy
                face_centers[n_faces, 2] = fcz
                face_self_wt[n_faces] = wt
                n_faces += 1

    # 2b. Clip B's 6 faces against A's 6 half-spaces (skipping flush coplanar duplicates already emitted)
    for bj in range(6):
        bnx, bny, bnz, off_b = b_planes[bj, 0], b_planes[bj, 1], b_planes[bj, 2], b_planes[bj, 3]
        is_coplanar_dup = False
        for fi in range(6):
            dot_ab = bnx * a_planes[fi, 0] + bny * a_planes[fi, 1] + bnz * a_planes[fi, 2]
            if dot_ab > 1.0 - 1e-11 and abs(off_b - a_planes[fi, 3]) <= 1e-11:
                is_coplanar_dup = True
                break
        if is_coplanar_dup:
            continue

        _fill_box_face_quad_numba(bj, hbx, hby, hbz, b_quad_loc)
        for vi in range(4):
            lx, ly, lz = b_quad_loc[vi, 0], b_quad_loc[vi, 1], b_quad_loc[vi, 2]
            buf_1[vi, 0] = tx + R_ab[0, 0] * lx + R_ab[0, 1] * ly + R_ab[0, 2] * lz
            buf_1[vi, 1] = ty + R_ab[1, 0] * lx + R_ab[1, 1] * ly + R_ab[1, 2] * lz
            buf_1[vi, 2] = tz + R_ab[2, 0] * lx + R_ab[2, 1] * ly + R_ab[2, 2] * lz

        cnt = 4
        for fi in range(6):
            cnt = _clip_polygon_halfspace_numba(
                buf_1, cnt, a_planes[fi, 0], a_planes[fi, 1], a_planes[fi, 2], a_planes[fi, 3], buf_2
            )
            if cnt < 3:
                break
            for vi in range(cnt):
                buf_1[vi, 0] = buf_2[vi, 0]
                buf_1[vi, 1] = buf_2[vi, 1]
                buf_1[vi, 2] = buf_2[vi, 2]

        if cnt >= 3:
            area, fcx, fcy, fcz = _polygon_area_centroid_numba(buf_1, cnt)
            if area > 1e-22:
                for vi in range(cnt):
                    face_verts[n_faces, vi, 0] = buf_1[vi, 0]
                    face_verts[n_faces, vi, 1] = buf_1[vi, 1]
                    face_verts[n_faces, vi, 2] = buf_1[vi, 2]
                face_counts[n_faces] = cnt
                face_normals[n_faces, 0] = bnx
                face_normals[n_faces, 1] = bny
                face_normals[n_faces, 2] = bnz
                face_offsets[n_faces] = off_b
                face_areas[n_faces] = area
                face_centers[n_faces, 0] = fcx
                face_centers[n_faces, 1] = fcy
                face_centers[n_faces, 2] = fcz
                face_self_wt[n_faces] = 0.0
                n_faces += 1

    if n_faces < 4:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    # 3. Volume, Volume Centroid, and Area-Weighted Separating Normal
    rx = ry = rz = 0.0
    for fi in range(n_faces):
        rx += face_centers[fi, 0]
        ry += face_centers[fi, 1]
        rz += face_centers[fi, 2]
    rx /= n_faces; ry /= n_faces; rz /= n_faces

    vol = 0.0
    vcx = vcy = vcz = 0.0
    self_area = 0.0
    other_area = 0.0
    n_acc_x = n_acc_y = n_acc_z = 0.0

    for fi in range(n_faces):
        cnt = face_counts[fi]
        fnx, fny, fnz = face_normals[fi, 0], face_normals[fi, 1], face_normals[fi, 2]
        area = face_areas[fi]
        wt = face_self_wt[fi]
        h_pyr = (face_centers[fi, 0] - rx) * fnx + (face_centers[fi, 1] - ry) * fny + (face_centers[fi, 2] - rz) * fnz
        if h_pyr > 0.0:
            v0x, v0y, v0z = face_verts[fi, 0, 0], face_verts[fi, 0, 1], face_verts[fi, 0, 2]
            for i in range(1, cnt - 1):
                v1x, v1y, v1z = face_verts[fi, i, 0], face_verts[fi, i, 1], face_verts[fi, i, 2]
                v2x, v2y, v2z = face_verts[fi, i + 1, 0], face_verts[fi, i + 1, 1], face_verts[fi, i + 1, 2]
                d1x, d1y, d1z = v1x - rx, v1y - ry, v1z - rz
                d2x, d2y, d2z = v2x - rx, v2y - ry, v2z - rz
                d0x, d0y, d0z = v0x - rx, v0y - ry, v0z - rz
                crx = d1y * d2z - d1z * d2y
                cry = d1z * d2x - d1x * d2z
                crz = d1x * d2y - d1y * d2x
                vt = abs(crx * d0x + cry * d0y + crz * d0z) / 6.0
                vol += vt
                vcx += vt * 0.25 * (rx + v0x + v1x + v2x)
                vcy += vt * 0.25 * (ry + v0y + v1y + v2y)
                vcz += vt * 0.25 * (rz + v0z + v1z + v2z)

        self_area += wt * area
        other_area += (1.0 - wt) * area
        n_acc_x -= wt * area * fnx
        n_acc_y -= wt * area * fny
        n_acc_z -= wt * area * fnz

    if vol <= 1e-36:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    n_mag = math.sqrt(n_acc_x * n_acc_x + n_acc_y * n_acc_y + n_acc_z * n_acc_z)
    if self_area <= 1e-24 or other_area <= 1e-24 or n_mag <= 1e-8 * self_area:
        return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    nx, ny, nz = n_acc_x / n_mag, n_acc_y / n_mag, n_acc_z / n_mag
    cog_x, cog_y, cog_z = vcx / vol, vcy / vol, vcz / vol

    facings = np.empty(12, dtype=np.float64)
    for fi in range(n_faces):
        facing = face_normals[fi, 0] * nx + face_normals[fi, 1] * ny + face_normals[fi, 2] * nz
        facings[fi] = facing
        wt = face_self_wt[fi]
        if (wt > 0.75 and facing > 0.05) or (wt < 0.25 and facing < -0.05):
            return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    # 4. Exact LP Ray-Interval Depth along `n` over vertices, midpoints, centroids & 2D ridge crossings
    if abs(nx) < 0.9:
        u1x, u1y, u1z = 0.0, nz, -ny
    else:
        u1x, u1y, u1z = -nz, 0.0, nx
    u1m = math.sqrt(u1x * u1x + u1y * u1y + u1z * u1z)
    u1x /= u1m; u1y /= u1m; u1z /= u1m
    u2x = ny * u1z - nz * u1y
    u2y = nz * u1x - nx * u1z
    u2z = nx * u1y - ny * u1x

    a_e1 = np.empty((96, 3), dtype=np.float64)
    a_e2 = np.empty((96, 3), dtype=np.float64)
    b_e1 = np.empty((96, 3), dtype=np.float64)
    b_e2 = np.empty((96, 3), dtype=np.float64)
    na_e = 0
    nb_e = 0

    cands = np.empty((600, 3), dtype=np.float64)
    n_cands = 0

    for fi in range(n_faces):
        if n_cands < 600:
            cands[n_cands, 0] = face_centers[fi, 0]
            cands[n_cands, 1] = face_centers[fi, 1]
            cands[n_cands, 2] = face_centers[fi, 2]
            n_cands += 1
        cnt = face_counts[fi]
        wt = face_self_wt[fi]
        for i in range(cnt):
            j = (i + 1) % cnt
            p1x, p1y, p1z = face_verts[fi, i, 0], face_verts[fi, i, 1], face_verts[fi, i, 2]
            p2x, p2y, p2z = face_verts[fi, j, 0], face_verts[fi, j, 1], face_verts[fi, j, 2]
            if n_cands + 2 <= 600:
                cands[n_cands, 0] = p1x; cands[n_cands, 1] = p1y; cands[n_cands, 2] = p1z
                n_cands += 1
                cands[n_cands, 0] = 0.5 * (p1x + p2x)
                cands[n_cands, 1] = 0.5 * (p1y + p2y)
                cands[n_cands, 2] = 0.5 * (p1z + p2z)
                n_cands += 1
            if wt >= 0.5 and na_e < 96:
                a_e1[na_e, 0] = p1x; a_e1[na_e, 1] = p1y; a_e1[na_e, 2] = p1z
                a_e2[na_e, 0] = p2x; a_e2[na_e, 1] = p2y; a_e2[na_e, 2] = p2z
                na_e += 1
            if wt <= 0.5 and nb_e < 96:
                b_e1[nb_e, 0] = p1x; b_e1[nb_e, 1] = p1y; b_e1[nb_e, 2] = p1z
                b_e2[nb_e, 0] = p2x; b_e2[nb_e, 1] = p2y; b_e2[nb_e, 2] = p2z
                nb_e += 1

    for ia in range(na_e):
        p1x, p1y, p1z = a_e1[ia, 0], a_e1[ia, 1], a_e1[ia, 2]
        p2x, p2y, p2z = a_e2[ia, 0], a_e2[ia, 1], a_e2[ia, 2]
        a1x = p1x * u1x + p1y * u1y + p1z * u1z
        a1y = p1x * u2x + p1y * u2y + p1z * u2z
        dax = (p2x * u1x + p2y * u1y + p2z * u1z) - a1x
        day = (p2x * u2x + p2y * u2y + p2z * u2z) - a1y
        for ib in range(nb_e):
            if n_cands >= 600:
                break
            q1x, q1y, q1z = b_e1[ib, 0], b_e1[ib, 1], b_e1[ib, 2]
            q2x, q2y, q2z = b_e2[ib, 0], b_e2[ib, 1], b_e2[ib, 2]
            b1x = q1x * u1x + q1y * u1y + q1z * u1z
            b1y = q1x * u2x + q1y * u2y + q1z * u2z
            dbx = (q2x * u1x + q2y * u1y + q2z * u1z) - b1x
            dby = (q2x * u2x + q2y * u2y + q2z * u2z) - b1y
            det = -dax * dby + day * dbx
            if abs(det) > 1e-18:
                rx_e, ry_e = b1x - a1x, b1y - a1y
                s = (-rx_e * dby + ry_e * dbx) / det
                t = (dax * ry_e - day * rx_e) / det
                if -1e-12 <= s <= 1.0 + 1e-12 and -1e-12 <= t <= 1.0 + 1e-12:
                    sc = 0.0 if s < 0.0 else (1.0 if s > 1.0 else s)
                    cands[n_cands, 0] = p1x + sc * (p2x - p1x)
                    cands[n_cands, 1] = p1y + sc * (p2y - p1y)
                    cands[n_cands, 2] = p1z + sc * (p2z - p1z)
                    n_cands += 1

    max_depth = 0.0
    any_valid = False
    for ci in range(n_cands):
        px, py, pz = cands[ci, 0], cands[ci, 1], cands[ci, 2]
        s_enter = -1e30
        enter_self = False
        s_exit = 1e30
        exit_other = False
        feasible = True
        for fi in range(n_faces):
            facing = facings[fi]
            num = face_offsets[fi] - (
                face_normals[fi, 0] * px + face_normals[fi, 1] * py + face_normals[fi, 2] * pz
            )
            wt = face_self_wt[fi]
            if abs(facing) <= 1e-12:
                if num < -1e-11:
                    feasible = False
                    break
            elif facing < 0.0:
                val = num / facing
                if val > s_enter + 1e-14:
                    s_enter = val
                    enter_self = wt >= 0.5
                elif abs(val - s_enter) <= 1e-14 and wt >= 0.5:
                    enter_self = True
            else:
                val = num / facing
                if val < s_exit - 1e-14:
                    s_exit = val
                    exit_other = wt <= 0.5
                elif abs(val - s_exit) <= 1e-14 and wt <= 0.5:
                    exit_other = True
        if feasible and enter_self and exit_other and s_exit > s_enter:
            any_valid = True
            d_ray = s_exit - s_enter
            if d_ray > max_depth:
                max_depth = d_ray

    if not any_valid:
        return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    if max_depth <= 1e-12:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    return 1, cog_x, cog_y, cog_z, nx, ny, nz, max_depth


@njit(cache=True)
def _pen_box_cyl_numba(nx, ny, nz, hx, hy, hz, R_cyl, hc_cyl, ax, ay, az, ccx, ccy, ccz):
    h_box = hx * abs(nx) + hy * abs(ny) + hz * abs(nz)
    an = ax * nx + ay * ny + az * nz
    rad_sq = 1.0 - an * an
    if rad_sq < 0.0:
        rad_sq = 0.0
    h_cyl = hc_cyl * abs(an) + R_cyl * math.sqrt(rad_sq)
    return h_box + h_cyl + (ccx * nx + ccy * ny + ccz * nz)


@njit(cache=True)
def _segment_hits_box_interior_numba(p0x, p0y, p0z, ax, ay, az, hc, hx, hy, hz, tol):
    s_min = -hc
    s_max = hc
    for k in range(3):
        pk = p0x if k == 0 else (p0y if k == 1 else p0z)
        dk = ax if k == 0 else (ay if k == 1 else az)
        hk = (hx if k == 0 else (hy if k == 1 else hz)) - tol
        if hk <= 0.0:
            return False
        if abs(dk) <= 1e-15:
            if abs(pk) >= hk:
                return False
        else:
            inv_d = 1.0 / dk
            t1 = (-hk - pk) * inv_d
            t2 = (hk - pk) * inv_d
            if t1 > t2:
                t1, t2 = t2, t1
            if t1 > s_min:
                s_min = t1
            if t2 < s_max:
                s_max = t2
            if s_min >= s_max:
                return False
    return s_max > s_min + 1e-12


@njit(cache=True)
def _ray_box_cyl_interval_numba(ox, oy, oz, dx, dy, dz, hx, hy, hz, R_bc, cc, R_cyl, hc_cyl):
    s_min = -1e30
    s_max = 1e30
    enter_is_box = True
    exit_is_box = True

    for k in range(3):
        ok = ox if k == 0 else (oy if k == 1 else oz)
        dk = dx if k == 0 else (dy if k == 1 else dz)
        hk = hx if k == 0 else (hy if k == 1 else hz)
        if abs(dk) <= 1e-15:
            if abs(ok) > hk:
                return False, 0.0, 0.0, False, False
        else:
            inv_d = 1.0 / dk
            t1 = (-hk - ok) * inv_d
            t2 = (hk - ok) * inv_d
            if t1 > t2:
                t1, t2 = t2, t1
            if t1 > s_min:
                s_min = t1
            if t2 < s_max:
                s_max = t2
            if s_min >= s_max:
                return False, 0.0, 0.0, False, False

    rox, roy, roz = ox - cc[0], oy - cc[1], oz - cc[2]
    ocx = R_bc[0, 0] * rox + R_bc[1, 0] * roy + R_bc[2, 0] * roz
    ocy = R_bc[0, 1] * rox + R_bc[1, 1] * roy + R_bc[2, 1] * roz
    ocz = R_bc[0, 2] * rox + R_bc[1, 2] * roy + R_bc[2, 2] * roz

    dcx = R_bc[0, 0] * dx + R_bc[1, 0] * dy + R_bc[2, 0] * dz
    dcy = R_bc[0, 1] * dx + R_bc[1, 1] * dy + R_bc[2, 1] * dz
    dcz = R_bc[0, 2] * dx + R_bc[1, 2] * dy + R_bc[2, 2] * dz

    if abs(dcz) <= 1e-15:
        if abs(ocz) > hc_cyl:
            return False, 0.0, 0.0, False, False
    else:
        inv_dz = 1.0 / dcz
        t1 = (-hc_cyl - ocz) * inv_dz
        t2 = (hc_cyl - ocz) * inv_dz
        if t1 > t2:
            t1, t2 = t2, t1
        if t1 > s_min:
            s_min = t1
            enter_is_box = False
        if t2 < s_max:
            s_max = t2
            exit_is_box = False
        if s_min >= s_max:
            return False, 0.0, 0.0, False, False

    A = dcx * dcx + dcy * dcy
    B = ocx * dcx + ocy * dcy
    C = ocx * ocx + ocy * ocy - R_cyl * R_cyl
    if A <= 1e-18:
        if C > 0.0:
            return False, 0.0, 0.0, False, False
    else:
        disc = B * B - A * C
        if disc <= 0.0:
            return False, 0.0, 0.0, False, False
        sqrt_disc = math.sqrt(disc)
        inv_A = 1.0 / A
        t1 = (-B - sqrt_disc) * inv_A
        t2 = (-B + sqrt_disc) * inv_A
        if t1 > s_min:
            s_min = t1
            enter_is_box = False
        if t2 < s_max:
            s_max = t2
            exit_is_box = False
        if s_min >= s_max:
            return False, 0.0, 0.0, False, False

    return True, s_min, s_max, enter_is_box, exit_is_box


@njit(cache=True)
def box_cylinder_contact_numba(hx, hy, hz, R_cyl, hc_cyl, R_bc, cc):
    """
    Analytical contact between Box(hx, hy, hz) and solid Cylinder(R_cyl, hc_cyl) in Box local frame.
    Returns `(status, cx, cy, cz, nx, ny, nz, depth)` in Box local frame:
      status == 0: separated / touching
      status == 1: valid overlap (`n` pushes Box away from Cylinder)
      status == -1: ContactResolutionError (containment or wrap-around)
    """
    ux, uy, uz = R_bc[0, 0], R_bc[1, 0], R_bc[2, 0]
    vx, vy, vz = R_bc[0, 1], R_bc[1, 1], R_bc[2, 1]
    ax, ay, az = R_bc[0, 2], R_bc[1, 2], R_bc[2, 2]
    ccx, ccy, ccz = cc[0], cc[1], cc[2]

    best_pen = 1e30
    bnx, bny, bnz = 0.0, 0.0, 1.0

    # 1. Fast 14 discrete separating-axis checks (6 Box faces + 2 Cyl caps + 6 edge x axis)
    cand = np.empty((14, 3), dtype=np.float64)
    cand[0] = (1.0, 0.0, 0.0);  cand[1] = (-1.0, 0.0, 0.0)
    cand[2] = (0.0, 1.0, 0.0);  cand[3] = (0.0, -1.0, 0.0)
    cand[4] = (0.0, 0.0, 1.0);  cand[5] = (0.0, 0.0, -1.0)
    cand[6] = (ax, ay, az);     cand[7] = (-ax, -ay, -az)
    cand[8] = (0.0, -az, ay);   cand[9] = (0.0, az, -ay)
    cand[10] = (az, 0.0, -ax);  cand[11] = (-az, 0.0, ax)
    cand[12] = (-ay, ax, 0.0);  cand[13] = (ay, -ax, 0.0)

    for i in range(14):
        dx, dy, dz = cand[i, 0], cand[i, 1], cand[i, 2]
        nrm = math.sqrt(dx * dx + dy * dy + dz * dz)
        if nrm > 1e-14:
            inv = 1.0 / nrm
            nx, ny, nz = dx * inv, dy * inv, dz * inv
            p = _pen_box_cyl_numba(nx, ny, nz, hx, hy, hz, R_cyl, hc_cyl, ax, ay, az, ccx, ccy, ccz)
            if p <= 1e-12:
                return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
            if p < best_pen:
                best_pen = p
                bnx, bny, bnz = nx, ny, nz

    # 2. 8 Box corners -> barrel radial & circular rim directions
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            for sz in (-1.0, 1.0):
                dx, dy, dz = sx * hx - ccx, sy * hy - ccy, sz * hz - ccz
                wx = ux * dx + uy * dy + uz * dz
                wy = vx * dx + vy * dy + vz * dz
                wz = ax * dx + ay * dy + az * dz
                rho = math.hypot(wx, wy)
                if rho > 1e-14:
                    gx = (ux * wx + vx * wy) / rho
                    gy = (uy * wx + vy * wy) / rho
                    gz = (uz * wx + vz * wy) / rho
                    for sgn in (1.0, -1.0):
                        p = _pen_box_cyl_numba(sgn * gx, sgn * gy, sgn * gz, hx, hy, hz, R_cyl, hc_cyl, ax, ay, az, ccx, ccy, ccz)
                        if p <= 1e-12:
                            return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
                        if p < best_pen:
                            best_pen = p; bnx, bny, bnz = sgn * gx, sgn * gy, sgn * gz
                    if rho > R_cyl and abs(wz) > hc_cyl:
                        dr = rho - R_cyl
                        dz_c = wz - math.copysign(hc_cyl, wz)
                        rm = math.hypot(dr, dz_c)
                        rx = (ux * (wx / rho * dr) + vx * (wy / rho * dr) + ax * dz_c) / rm
                        ry = (uy * (wx / rho * dr) + vy * (wy / rho * dr) + ay * dz_c) / rm
                        rz = (uz * (wx / rho * dr) + vz * (wy / rho * dr) + az * dz_c) / rm
                        for sgn in (1.0, -1.0):
                            p = _pen_box_cyl_numba(sgn * rx, sgn * ry, sgn * rz, hx, hy, hz, R_cyl, hc_cyl, ax, ay, az, ccx, ccy, ccz)
                            if p <= 1e-12:
                                return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
                            if p < best_pen:
                                best_pen = p; bnx, bny, bnz = sgn * rx, sgn * ry, sgn * rz

    # 3. 4 Great circles (3 Box-edge circles + 1 Cylinder-equator circle) + golden-section polish
    b1_arr = np.empty((4, 3), dtype=np.float64)
    b2_arr = np.empty((4, 3), dtype=np.float64)
    b1_arr[0] = (0.0, 1.0, 0.0); b2_arr[0] = (0.0, 0.0, 1.0)
    b1_arr[1] = (0.0, 0.0, 1.0); b2_arr[1] = (1.0, 0.0, 0.0)
    b1_arr[2] = (1.0, 0.0, 0.0); b2_arr[2] = (0.0, 1.0, 0.0)
    b1_arr[3] = (ux, uy, uz);    b2_arr[3] = (vx, vy, vz)

    N_ang = 24
    step = 2.0 * math.pi / N_ang
    gr = 0.6180339887498949
    for c_idx in range(4):
        b1x, b1y, b1z = b1_arr[c_idx, 0], b1_arr[c_idx, 1], b1_arr[c_idx, 2]
        b2x, b2y, b2z = b2_arr[c_idx, 0], b2_arr[c_idx, 1], b2_arr[c_idx, 2]
        best_c = 1e30
        best_ang = 0.0
        for m in range(N_ang):
            ang = m * step
            ca, sa = math.cos(ang), math.sin(ang)
            nx = ca * b1x + sa * b2x
            ny = ca * b1y + sa * b2y
            nz = ca * b1z + sa * b2z
            p = _pen_box_cyl_numba(nx, ny, nz, hx, hy, hz, R_cyl, hc_cyl, ax, ay, az, ccx, ccy, ccz)
            if p <= 1e-12:
                return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
            if p < best_c:
                best_c = p; best_ang = ang
            if p < best_pen:
                best_pen = p; bnx, bny, bnz = nx, ny, nz

        lo, hi = best_ang - step, best_ang + step
        x1 = hi - gr * (hi - lo); x2 = lo + gr * (hi - lo)
        ca1, sa1 = math.cos(x1), math.sin(x1)
        f1 = _pen_box_cyl_numba(ca1 * b1x + sa1 * b2x, ca1 * b1y + sa1 * b2y, ca1 * b1z + sa1 * b2z, hx, hy, hz, R_cyl, hc_cyl, ax, ay, az, ccx, ccy, ccz)
        ca2, sa2 = math.cos(x2), math.sin(x2)
        f2 = _pen_box_cyl_numba(ca2 * b1x + sa2 * b2x, ca2 * b1y + sa2 * b2y, ca2 * b1z + sa2 * b2z, hx, hy, hz, R_cyl, hc_cyl, ax, ay, az, ccx, ccy, ccz)
        for _ in range(20):
            if f1 <= 1e-12 or f2 <= 1e-12:
                return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
            if f1 < f2:
                if f1 < best_pen:
                    ca, sa = math.cos(x1), math.sin(x1)
                    best_pen = f1; bnx, bny, bnz = ca * b1x + sa * b2x, ca * b1y + sa * b2y, ca * b1z + sa * b2z
                hi, x2, f2 = x2, x1, f1
                x1 = hi - gr * (hi - lo)
                ca1, sa1 = math.cos(x1), math.sin(x1)
                f1 = _pen_box_cyl_numba(ca1 * b1x + sa1 * b2x, ca1 * b1y + sa1 * b2y, ca1 * b1z + sa1 * b2z, hx, hy, hz, R_cyl, hc_cyl, ax, ay, az, ccx, ccy, ccz)
            else:
                if f2 < best_pen:
                    ca, sa = math.cos(x2), math.sin(x2)
                    best_pen = f2; bnx, bny, bnz = ca * b1x + sa * b2x, ca * b1y + sa * b2y, ca * b1z + sa * b2z
                lo, x1, f1 = x1, x2, f2
                x2 = lo + gr * (hi - lo)
                ca2, sa2 = math.cos(x2), math.sin(x2)
                f2 = _pen_box_cyl_numba(ca2 * b1x + sa2 * b2x, ca2 * b1y + sa2 * b2y, ca2 * b1z + sa2 * b2z, hx, hy, hz, R_cyl, hc_cyl, ax, ay, az, ccx, ccy, ccz)

    # 4. Containment & Analytical Wrap-Around Checks
    ex = hc_cyl * abs(ax) + R_cyl * math.sqrt(max(0.0, 1.0 - ax * ax))
    ey = hc_cyl * abs(ay) + R_cyl * math.sqrt(max(0.0, 1.0 - ay * ay))
    ez = hc_cyl * abs(az) + R_cyl * math.sqrt(max(0.0, 1.0 - az * az))
    if abs(ccx) + ex <= hx + 1e-12 and abs(ccy) + ey <= hy + 1e-12 and abs(ccz) + ez <= hz + 1e-12:
        return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    all_box_in = True
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            for sz in (-1.0, 1.0):
                dx, dy, dz = sx * hx - ccx, sy * hy - ccy, sz * hz - ccz
                wx = ux * dx + uy * dy + uz * dz
                wy = vx * dx + vy * dy + vz * dz
                wz = ax * dx + ay * dy + az * dz
                if wx * wx + wy * wy > (R_cyl - 1e-12) ** 2 or abs(wz) > hc_cyl - 1e-12:
                    all_box_in = False
    if all_box_in:
        return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    # Check if Cylinder barrel wraps past equator inside Box (for non-axial contact)
    an = ax * bnx + ay * bny + az * bnz
    bpx = bnx - an * ax
    bpy = bny - an * ay
    bpz = bnz - an * az
    bpm = math.sqrt(bpx * bpx + bpy * bpy + bpz * bpz)
    if bpm > 0.08:
        bpx /= bpm; bpy /= bpm; bpz /= bpm
        eqx = ay * bpz - az * bpy
        eqy = az * bpx - ax * bpz
        eqz = ax * bpy - ay * bpx
        # Check centerline and slightly back-facing generatrices (past equator by sin(0.01))
        if _segment_hits_box_interior_numba(ccx, ccy, ccz, ax, ay, az, hc_cyl, hx, hy, hz, 1e-9):
            return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        c01, s01 = math.cos(0.01), math.sin(0.01)
        for sgn_eq in (-1.0, 1.0):
            gx_w = ccx + R_cyl * (sgn_eq * c01 * eqx - s01 * bpx)
            gy_w = ccy + R_cyl * (sgn_eq * c01 * eqy - s01 * bpy)
            gz_w = ccz + R_cyl * (sgn_eq * c01 * eqz - s01 * bpz)
            if _segment_hits_box_interior_numba(gx_w, gy_w, gz_w, ax, ay, az, hc_cyl, hx, hy, hz, 1e-9):
                return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    # Check if Cylinder back cap (outward normal dot b_n < -0.05) enters Box interior
    for cap_sgn in (-1.0, 1.0):
        if cap_sgn * an < -0.05:
            cap_cx = ccx + cap_sgn * hc_cyl * ax
            cap_cy = ccy + cap_sgn * hc_cyl * ay
            cap_cz = ccz + cap_sgn * hc_cyl * az
            if _sdf_box_point_numba(cap_cx, cap_cy, cap_cz, hx, hy, hz) < -1e-9:
                return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
            for m in range(12):
                ang = m * (2.0 * math.pi / 12.0)
                ca, sa = math.cos(ang), math.sin(ang)
                px = cap_cx + R_cyl * (ca * ux + sa * vx)
                py = cap_cy + R_cyl * (ca * uy + sa * vy)
                pz = cap_cz + R_cyl * (ca * uz + sa * vz)
                if _sdf_box_point_numba(px, py, pz, hx, hy, hz) < -1e-9:
                    return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    # 5. Exact Analytical Ray-Interval Integration over Tight Overlap Window
    if abs(bnx) < 0.9:
        t1x, t1y, t1z = 0.0, bnz, -bny
    else:
        t1x, t1y, t1z = -bnz, 0.0, bnx
    t1m = math.sqrt(t1x * t1x + t1y * t1y + t1z * t1z)
    t1x /= t1m; t1y /= t1m; t1z /= t1m
    t2x = bny * t1z - bnz * t1y
    t2y = bnz * t1x - bnx * t1z
    t2z = bnx * t1y - bny * t1x

    z_sup = hc_cyl if an >= 0.0 else -hc_cyl
    if bpm > 1e-12:
        w_cx = ccx + z_sup * ax + R_cyl * bpx
        w_cy = ccy + z_sup * ay + R_cyl * bpy
        w_cz = ccz + z_sup * az + R_cyl * bpz
    else:
        w_cx = ccx + z_sup * ax
        w_cy = ccy + z_sup * ay
        w_cz = ccz + z_sup * az

    x_lo = max(-hx, ccx - ex); x_hi = min(hx, ccx + ex)
    y_lo = max(-hy, ccy - ey); y_hi = min(hy, ccy + ey)
    z_lo = max(-hz, ccz - ez); z_hi = min(hz, ccz + ez)
    if x_lo > x_hi or y_lo > y_hi or z_lo > z_hi:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    u_min = 1e30; u_max = -1e30; v_min = 1e30; v_max = -1e30
    for ix in range(2):
        px = x_lo if ix == 0 else x_hi
        for iy in range(2):
            py = y_lo if iy == 0 else y_hi
            for iz in range(2):
                pz = z_lo if iz == 0 else z_hi
                u_val = px * t1x + py * t1y + pz * t1z
                v_val = px * t2x + py * t2y + pz * t2z
                if u_val < u_min: u_min = u_val
                if u_val > u_max: u_max = u_val
                if v_val < v_min: v_min = v_val
                if v_val > v_max: v_max = v_val

    max_depth = 0.0
    vol_w = 0.0
    cx = cy = cz = 0.0
    valid_rays = 0
    wrap_rays = 0

    wu_c = min(max(w_cx * t1x + w_cy * t1y + w_cz * t1z, u_min), u_max)
    wv_c = min(max(w_cx * t2x + w_cy * t2y + w_cz * t2z, v_min), v_max)

    N_g = 11
    du = (u_max - u_min) / N_g
    dv = (v_max - v_min) / N_g
    dA = max(du * dv, 1e-16)

    for gi in range(-1, N_g):
        for gj in range(N_g):
            if gi == -1:
                if gj > 0:
                    continue
                u_s, v_s = wu_c, wv_c
                cell_w = 1e-4 * dA
            else:
                u_s = u_min + (gi + 0.5) * du
                v_s = v_min + (gj + 0.5) * dv
                cell_w = dA

            ox = u_s * t1x + v_s * t2x
            oy = u_s * t1y + v_s * t2y
            oz = u_s * t1z + v_s * t2z
            ok, s_ent, s_ext, ent_box, ext_box = _ray_box_cyl_interval_numba(
                ox, oy, oz, bnx, bny, bnz, hx, hy, hz, R_bc, cc, R_cyl, hc_cyl
            )
            if not ok:
                continue
            chord = s_ext - s_ent
            if chord <= 1e-13:
                continue
            if ent_box and (not ext_box):
                valid_rays += 1
                if chord > max_depth:
                    max_depth = chord
                s_mid = 0.5 * (s_ent + s_ext)
                wt = cell_w * chord
                vol_w += wt
                cx += wt * (ox + s_mid * bnx)
                cy += wt * (oy + s_mid * bny)
                cz += wt * (oz + s_mid * bnz)
            elif (not ent_box) and ext_box:
                wrap_rays += 1
            elif ent_box and ext_box and chord > 1e-6:
                # Ray entered and exited through opposing Box walls inside Cylinder (punched through Box)
                wrap_rays += 1

    if wrap_rays > 0:
        return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    if valid_rays == 0:
        if best_pen > min(hx, hy, hz):
            return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        q_bx, q_by, q_bz = _clamp_box_point_numba(w_cx, w_cy, w_cz, hx, hy, hz)
        return 1, 0.5 * (w_cx + q_bx), 0.5 * (w_cy + q_by), 0.5 * (w_cz + q_bz), bnx, bny, bnz, best_pen

    return 1, cx / vol_w, cy / vol_w, cz / vol_w, bnx, bny, bnz, max_depth


@njit(cache=True)
def box_closed_torus_contact_numba(hx, hy, hz, R_maj, r_min, R_bt, ct):
    """
    Analytical contact between Box(hx, hy, hz) and Closed Torus = Disk(R_maj) (+) Sphere(r_min)
    expressed in Box local coordinates.
    Returns `(status, cx, cy, cz, nx, ny, nz, depth)` in Box local frame:
      status == 0: separated / touching
      status == 1: valid overlap (`n` pushes Box away from Closed Torus)
      status == -1: ContactResolutionError (containment or wrap-around)
    """
    ux, uy, uz = R_bt[0, 0], R_bt[1, 0], R_bt[2, 0]
    vx, vy, vz = R_bt[0, 1], R_bt[1, 1], R_bt[2, 1]
    ax, ay, az = R_bt[0, 2], R_bt[1, 2], R_bt[2, 2]

    # 1. Fast O(1) separating axis early-outs (3 Box axes + 1 Torus axis)
    ex = r_min + R_maj * math.hypot(ux, vx)
    ey = r_min + R_maj * math.hypot(uy, vy)
    ez = r_min + R_maj * math.hypot(uz, vz)
    if abs(ct[0]) >= hx + ex or abs(ct[1]) >= hy + ey or abs(ct[2]) >= hz + ez:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    ext_box_a = hx * abs(ax) + hy * abs(ay) + hz * abs(az)
    proj_a = ct[0] * ax + ct[1] * ay + ct[2] * az
    if abs(proj_a) >= r_min + ext_box_a:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    # Containment checks
    if abs(ct[0]) + ex <= hx + 1e-12 and abs(ct[1]) + ey <= hy + 1e-12 and abs(ct[2]) + ez <= hz + 1e-12:
        return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    all_box_in = True
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            for sz in (-1.0, 1.0):
                dx, dy, dz = sx * hx - ct[0], sy * hy - ct[1], sz * hz - ct[2]
                lx = ux * dx + uy * dy + uz * dz
                ly = vx * dx + vy * dy + vz * dz
                lz = ax * dx + ay * dy + az * dz
                dr = max(math.hypot(lx, ly) - R_maj, 0.0)
                if dr * dr + lz * lz > (r_min - 1e-12) ** 2:
                    all_box_in = False
    if all_box_in:
        return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    # 2. Multi-seed Alternating Projections + Exact 2D/1D Safeguarded Newton on Disk(R_maj)
    best_d2 = 1e30
    best_x1 = 0.0
    best_x2 = 0.0
    for s_idx in range(17):
        if s_idx == 0:
            x1, x2 = 0.0, 0.0
        else:
            ang = (s_idx - 1) * (2.0 * math.pi / 16.0)
            x1, x2 = R_maj * math.cos(ang), R_maj * math.sin(ang)
        px = ct[0] + x1 * ux + x2 * vx
        py = ct[1] + x1 * uy + x2 * vy
        pz = ct[2] + x1 * uz + x2 * vz
        qx, qy, qz = _clamp_box_point_numba(px, py, pz, hx, hy, hz)
        d2 = (px - qx) ** 2 + (py - qy) ** 2 + (pz - qz) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_x1, best_x2 = x1, x2

    bx_proj1 = -(ct[0] * ux + ct[1] * uy + ct[2] * uz)
    bx_proj2 = -(ct[0] * vx + ct[1] * vy + ct[2] * vz)
    bp_nrm = math.hypot(bx_proj1, bx_proj2)
    if bp_nrm > R_maj:
        bx_proj1 *= R_maj / bp_nrm
        bx_proj2 *= R_maj / bp_nrm

    seeds_1 = (best_x1, bx_proj1, 0.0, -best_x1)
    seeds_2 = (best_x2, bx_proj2, 0.0, -best_x2)

    min_sdf = 1e30
    opt_x1 = best_x1
    opt_x2 = best_x2

    for k_seed in range(4):
        x1 = seeds_1[k_seed]
        x2 = seeds_2[k_seed]
        for _ in range(24):
            px = ct[0] + x1 * ux + x2 * vx
            py = ct[1] + x1 * uy + x2 * vy
            pz = ct[2] + x1 * uz + x2 * vz
            qx, qy, qz = _clamp_box_point_numba(px, py, pz, hx, hy, hz)
            wx, wy, wz = px - qx, py - qy, pz - qz
            d2 = wx * wx + wy * wy + wz * wz
            if d2 <= 1e-28:
                break
            g1 = ux * wx + uy * wy + uz * wz
            g2 = vx * wx + vy * wy + vz * wz
            h11 = h12 = h22 = 0.0
            if abs(px) > hx:
                h11 += ux * ux; h12 += ux * vx; h22 += vx * vx
            if abs(py) > hy:
                h11 += uy * uy; h12 += uy * vy; h22 += vy * vy
            if abs(pz) > hz:
                h11 += uz * uz; h12 += uz * vz; h22 += vz * vz
            det = h11 * h22 - h12 * h12
            nx1, nx2 = x1, x2
            used_newton = False
            if det > 1e-12:
                dx1 = -(h22 * g1 - h12 * g2) / det
                dx2 = -(-h12 * g1 + h11 * g2) / det
                tx1, tx2 = x1 + dx1, x2 + dx2
                if tx1 * tx1 + tx2 * tx2 <= R_maj * R_maj:
                    nx1, nx2 = tx1, tx2
                    used_newton = True
            if not used_newton:
                rx, ry, rz = qx - ct[0], qy - ct[1], qz - ct[2]
                nx1 = ux * rx + uy * ry + uz * rz
                nx2 = vx * rx + vy * ry + vz * rz
                rn = math.hypot(nx1, nx2)
                if rn > R_maj:
                    ang = math.atan2(x2, x1) if (x1 * x1 + x2 * x2 > 0.25 * R_maj * R_maj) else math.atan2(nx2, nx1)
                    ca, sa = math.cos(ang), math.sin(ang)
                    cx1, cx2 = R_maj * ca, R_maj * sa
                    cpx = ct[0] + cx1 * ux + cx2 * vx
                    cpy = ct[1] + cx1 * uy + cx2 * vy
                    cpz = ct[2] + cx1 * uz + cx2 * vz
                    cqx, cqy, cqz = _clamp_box_point_numba(cpx, cpy, cpz, hx, hy, hz)
                    cwx, cwy, cwz = cpx - cqx, cpy - cqy, cpz - cqz
                    tx_v = R_maj * (-sa * ux + ca * vx)
                    ty_v = R_maj * (-sa * uy + ca * vy)
                    tz_v = R_maj * (-sa * uz + ca * vz)
                    rx_v = cx1 * ux + cx2 * vx
                    ry_v = cx1 * uy + cx2 * vy
                    rz_v = cx1 * uz + cx2 * vz
                    fp = cwx * tx_v + cwy * ty_v + cwz * tz_v
                    fpp = -(cwx * rx_v + cwy * ry_v + cwz * rz_v)
                    if abs(cpx) > hx: fpp += tx_v * tx_v
                    if abs(cpy) > hy: fpp += ty_v * ty_v
                    if abs(cpz) > hz: fpp += tz_v * tz_v
                    if fpp > 1e-12:
                        d_ang = -fp / fpp
                        if d_ang > 0.5: d_ang = 0.5
                        elif d_ang < -0.5: d_ang = -0.5
                        ang_new = ang + d_ang
                        tx1, tx2 = R_maj * math.cos(ang_new), R_maj * math.sin(ang_new)
                        tpx = ct[0] + tx1 * ux + tx2 * vx
                        tpy = ct[1] + tx1 * uy + tx2 * vy
                        tpz = ct[2] + tx1 * uz + tx2 * vz
                        tqx, tqy, tqz = _clamp_box_point_numba(tpx, tpy, tpz, hx, hy, hz)
                        if (tpx - tqx) ** 2 + (tpy - tqy) ** 2 + (tpz - tqz) ** 2 < d2:
                            nx1, nx2 = tx1, tx2
                        else:
                            nx1 *= R_maj / rn; nx2 *= R_maj / rn
                    else:
                        nx1 *= R_maj / rn; nx2 *= R_maj / rn
            if (nx1 - x1) ** 2 + (nx2 - x2) ** 2 <= 1e-28:
                x1, x2 = nx1, nx2
                break
            x1, x2 = nx1, nx2

        px = ct[0] + x1 * ux + x2 * vx
        py = ct[1] + x1 * uy + x2 * vy
        pz = ct[2] + x1 * uz + x2 * vz
        s_val = _sdf_box_point_numba(px, py, pz, hx, hy, hz)
        if s_val < min_sdf:
            min_sdf = s_val
            opt_x1, opt_x2 = x1, x2

    for r_frac in (0.0, 0.35, 0.7, 1.0):
        n_a = 1 if r_frac == 0.0 else 24
        rr = r_frac * R_maj
        for m in range(n_a):
            ang = m * (2.0 * math.pi / n_a)
            gx1 = rr * math.cos(ang) if r_frac > 0.0 else 0.0
            gx2 = rr * math.sin(ang) if r_frac > 0.0 else 0.0
            px = ct[0] + gx1 * ux + gx2 * vx
            py = ct[1] + gx1 * uy + gx2 * vy
            pz = ct[2] + gx1 * uz + gx2 * vz
            s_val = _sdf_box_point_numba(px, py, pz, hx, hy, hz)
            if s_val < min_sdf:
                min_sdf = s_val
                opt_x1, opt_x2 = gx1, gx2

    depth = r_min - min_sdf
    if depth <= 1e-12:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    # If core Disk penetrates deeper than equator tolerance into Box, torus rim wraps past 90 deg
    if min_sdf < -0.02 * r_min:
        return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    p_opt_x = ct[0] + opt_x1 * ux + opt_x2 * vx
    p_opt_y = ct[1] + opt_x1 * uy + opt_x2 * vy
    p_opt_z = ct[2] + opt_x1 * uz + opt_x2 * vz
    q_opt_x, q_opt_y, q_opt_z = _clamp_box_point_numba(p_opt_x, p_opt_y, p_opt_z, hx, hy, hz)
    wx, wy, wz = p_opt_x - q_opt_x, p_opt_y - q_opt_y, p_opt_z - q_opt_z
    w_len = math.sqrt(wx * wx + wy * wy + wz * wz)
    if w_len > 1e-12:
        nx, ny, nz = -wx / w_len, -wy / w_len, -wz / w_len
    else:
        mx = hx - abs(p_opt_x)
        my = hy - abs(p_opt_y)
        mz = hz - abs(p_opt_z)
        if mx <= my and mx <= mz:
            nx, ny, nz = (-1.0 if p_opt_x >= 0.0 else 1.0), 0.0, 0.0
        elif my <= mz:
            nx, ny, nz = 0.0, (-1.0 if p_opt_y >= 0.0 else 1.0), 0.0
        else:
            nx, ny, nz = 0.0, 0.0, (-1.0 if p_opt_z >= 0.0 else 1.0)

    # Smooth volume-weighted centroid over submerged patch of Disk(R_maj)
    w_sum = 0.0
    cx = cy = cz = 0.0

    w0 = depth * 1e-4 * (R_maj * R_maj + 1e-12)
    mx0 = 0.5 * ((p_opt_x + r_min * nx) + q_opt_x)
    my0 = 0.5 * ((p_opt_y + r_min * ny) + q_opt_y)
    mz0 = 0.5 * ((p_opt_z + r_min * nz) + q_opt_z)
    w_sum += w0
    cx += w0 * mx0; cy += w0 * my0; cz += w0 * mz0

    n_rings = 5
    n_ang = 24
    dr_ring = R_maj / n_rings
    d_theta = 2.0 * math.pi / n_ang
    for ir in range(n_rings):
        r_mid = (ir + 0.5) * dr_ring
        dA = r_mid * dr_ring * d_theta
        for ia in range(n_ang):
            ang = ia * d_theta
            gx1 = r_mid * math.cos(ang)
            gx2 = r_mid * math.sin(ang)
            px = ct[0] + gx1 * ux + gx2 * vx
            py = ct[1] + gx1 * uy + gx2 * vy
            pz = ct[2] + gx1 * uz + gx2 * vz
            qx, qy, qz = _clamp_box_point_numba(px, py, pz, hx, hy, hz)
            sd = _sdf_box_point_numba(px, py, pz, hx, hy, hz)
            loc_d = r_min - sd
            if loc_d > 0.0:
                wt = dA * loc_d
                swx, swy, swz = qx - px, qy - py, qz - pz
                sw_len = math.sqrt(swx * swx + swy * swy + swz * swz)
                if sw_len > 1e-12:
                    dnx, dny, dnz = swx / sw_len, swy / sw_len, swz / sw_len
                else:
                    dnx, dny, dnz = nx, ny, nz
                mx_i = 0.5 * ((px + r_min * dnx) + qx)
                my_i = 0.5 * ((py + r_min * dny) + qy)
                mz_i = 0.5 * ((pz + r_min * dnz) + qz)
                w_sum += wt
                cx += wt * mx_i; cy += wt * my_i; cz += wt * mz_i

    return 1, cx / w_sum, cy / w_sum, cz / w_sum, nx, ny, nz, depth


@njit(cache=True)
def cylinder_plane_contact_numba(r_cyl, hc, nlx, nly, nlz, signed_h):
    """
    Analytical contact between Cylinder(r_cyl, hc) at local origin and an infinite Plane
    with outward unit normal n_loc = (nlx, nly, nlz) and signed CoG height signed_h.
    Returns (status, cx_loc, cy_loc, cz_loc, depth):
      status ==  0: separated
      status ==  1: valid contact (normal in Cylinder local frame is n_loc)
      status == -1: deep wrap / containment (raise ContactResolutionError)
    """
    nr = math.hypot(nlx, nly)
    ext = hc * abs(nlz) + r_cyl * nr
    depth = ext - signed_h
    if depth <= 1e-12:
        return 0, 0.0, 0.0, 0.0, 0.0

    # Containment & wrap-around checks:
    # 1. Whole cylinder completely submerged beneath the plane
    if signed_h + ext <= 1e-12:
        return -1, 0.0, 0.0, 0.0, 0.0
    # 2. Tilted/upright cylinder: opposite cap rim enters the plane
    if abs(nlz) > 0.05 and signed_h < r_cyl * nr - hc * abs(nlz) - 1e-11:
        return -1, 0.0, 0.0, 0.0, 0.0
    # 3. Horizontal/tilted barrel: plane cuts past cylinder radial equator (wrapping past 90 deg)
    if nr > 0.08 and signed_h < hc * abs(nlz) - 0.01 * r_cyl * nr - 1e-11:
        return -1, 0.0, 0.0, 0.0, 0.0

    # Pure cap-parallel case (cylinder axis perpendicular to plane)
    if nr <= 1e-10:
        z_cap = -hc if nlz > 0.0 else hc
        z_pl = -signed_h / nlz
        return 1, 0.0, 0.0, 0.5 * (z_cap + z_pl), depth

    ux, uy = -nlx / nr, -nly / nr
    z_lo = -hc
    z_hi = hc
    if nlz > 1e-12:
        z_cut = (r_cyl * nr - signed_h) / nlz
        if z_cut < z_hi:
            z_hi = z_cut
    elif nlz < -1e-12:
        z_cut = (r_cyl * nr - signed_h) / nlz
        if z_cut > z_lo:
            z_lo = z_cut

    if z_hi <= z_lo + 1e-15:
        z_c = -hc if nlz >= 0.0 else hc
        p_deep_x = r_cyl * ux
        p_deep_y = r_cyl * uy
        return (
            1,
            p_deep_x + 0.5 * depth * nlx,
            p_deep_y + 0.5 * depth * nly,
            z_c + 0.5 * depth * nlz,
            depth,
        )

    # Exact circular-segment volume & centroid quadrature over submerged z-slices
    N_s = 24
    dz = (z_hi - z_lo) / N_s
    vol = 0.0
    mu = 0.0
    mz = 0.0
    r2 = r_cyl * r_cyl
    r3 = r2 * r_cyl
    for i in range(N_s):
        z = z_lo + (i + 0.5) * dz
        a = (signed_h + z * nlz) / nr
        if a >= r_cyl:
            continue
        if a <= -r_cyl:
            area = math.pi * r2
            mom_u = 0.0
        else:
            ratio = a / r_cyl
            if ratio > 1.0:
                ratio = 1.0
            elif ratio < -1.0:
                ratio = -1.0
            ang = math.acos(ratio)
            sq = math.sqrt(max(0.0, r2 - a * a))
            area = r2 * ang - a * sq
            mom_u = (2.0 / 3.0) * (sq * sq * sq)
        vol += area * dz
        mu += mom_u * dz
        mz += area * z * dz

    if vol <= 1e-24:
        z_c = -hc if nlz >= 0.0 else hc
        return (
            1,
            r_cyl * ux + 0.5 * depth * nlx,
            r_cyl * uy + 0.5 * depth * nly,
            z_c + 0.5 * depth * nlz,
            depth,
        )

    u_bar = mu / vol
    z_bar = mz / vol
    cx_loc = u_bar * ux
    cy_loc = u_bar * uy
    cz_loc = z_bar

    # Shift along plane normal so centroid sits cleanly on the contact surface mid-plane
    h_cent = signed_h + cx_loc * nlx + cy_loc * nly + cz_loc * nlz
    p_deep_x = r_cyl * ux
    p_deep_y = r_cyl * uy
    p_deep_z = -hc if nlz >= 0.0 else hc
    h_deep = signed_h + p_deep_x * nlx + p_deep_y * nly + p_deep_z * nlz  # == -depth
    h_target = 0.5 * h_deep
    shift = h_target - h_cent
    return 1, cx_loc + shift * nlx, cy_loc + shift * nly, cz_loc + shift * nlz, depth


@njit(cache=True)
def closed_torus_plane_contact_numba(R_maj, r_min, nlx, nly, nlz, signed_h):
    """
    Analytical contact between ClosedTorus(R_maj, r_min) at local origin and an infinite Plane
    with outward unit normal n_loc = (nlx, nly, nlz) and signed CoG height signed_h.
    Returns (status, cx_loc, cy_loc, cz_loc, depth).
    """
    nr = math.hypot(nlx, nly)
    ext = r_min + R_maj * nr
    depth = ext - signed_h
    if depth <= 1e-12:
        return 0, 0.0, 0.0, 0.0, 0.0

    # Containment & tube-equator wrap-around checks
    if signed_h + ext <= 1e-12:
        return -1, 0.0, 0.0, 0.0, 0.0
    if signed_h < R_maj * nr - 0.02 * r_min - 1e-11:
        return -1, 0.0, 0.0, 0.0, 0.0

    # Pure flat-cap contact (plane parallel to torus equatorial plane)
    if nr <= 1e-10:
        z_cap = -r_min if nlz > 0.0 else r_min
        z_pl = -signed_h / nlz
        return 1, 0.0, 0.0, 0.5 * (z_cap + z_pl), depth

    ux, uy = -nlx / nr, -nly / nr
    p_deep_x = R_maj * ux - r_min * nlx
    p_deep_y = R_maj * uy - r_min * nly
    p_deep_z = -r_min * nlz

    # Tighten [z_lo, z_hi] to the actual submerged z-band using outer radius bound R(z) <= R_maj + r_min
    z_lo = -r_min
    z_hi = r_min
    r_max = R_maj + r_min
    if nlz > 1e-14:
        z_cut = (r_max * nr - signed_h) / nlz
        if z_cut < z_hi:
            z_hi = z_cut
    elif nlz < -1e-14:
        z_cut = (r_max * nr - signed_h) / nlz
        if z_cut > z_lo:
            z_lo = z_cut

    if z_hi <= z_lo + 1e-15:
        return (
            1,
            p_deep_x + 0.5 * depth * nlx,
            p_deep_y + 0.5 * depth * nly,
            p_deep_z + 0.5 * depth * nlz,
            depth,
        )

    N_s = 24
    dz = (z_hi - z_lo) / N_s
    vol = 0.0
    mu = 0.0
    mz = 0.0
    r_min2 = r_min * r_min
    for i in range(N_s):
        z = z_lo + (i + 0.5) * dz
        Rz = R_maj + math.sqrt(max(0.0, r_min2 - z * z))
        a = (signed_h + z * nlz) / nr
        if a >= Rz:
            continue
        Rz2 = Rz * Rz
        if a <= -Rz:
            area = math.pi * Rz2
            mom_u = 0.0
        else:
            ratio = a / Rz
            if ratio > 1.0:
                ratio = 1.0
            elif ratio < -1.0:
                ratio = -1.0
            ang = math.acos(ratio)
            sq = math.sqrt(max(0.0, Rz2 - a * a))
            area = Rz2 * ang - a * sq
            mom_u = (2.0 / 3.0) * (sq * sq * sq)
        vol += area * dz
        mu += mom_u * dz
        mz += area * z * dz

    if vol <= 1e-24:
        return (
            1,
            p_deep_x + 0.5 * depth * nlx,
            p_deep_y + 0.5 * depth * nly,
            p_deep_z + 0.5 * depth * nlz,
            depth,
        )

    u_bar = mu / vol
    z_bar = mz / vol
    cx_loc = u_bar * ux
    cy_loc = u_bar * uy
    cz_loc = z_bar
    h_cent = signed_h + cx_loc * nlx + cy_loc * nly + cz_loc * nlz
    shift = -0.5 * depth - h_cent
    return 1, cx_loc + shift * nlx, cy_loc + shift * nly, cz_loc + shift * nlz, depth


@njit(cache=True)
def _clamp_cylinder_point_numba(px, py, pz, r_cyl, hc):
    """Exact closest point on solid Cylinder(r_cyl, hc) centered at local origin."""
    rho = math.hypot(px, py)
    qz = -hc if pz < -hc else (hc if pz > hc else pz)
    if rho <= r_cyl:
        return px, py, qz
    sc = r_cyl / rho
    return px * sc, py * sc, qz


@njit(cache=True)
def _sdf_cylinder_point_numba(px, py, pz, r_cyl, hc):
    """Exact signed distance to solid Cylinder(r_cyl, hc) (< 0 inside, > 0 outside)."""
    dr = math.hypot(px, py) - r_cyl
    dz = abs(pz) - hc
    or_ = dr if dr > 0.0 else 0.0
    oz_ = dz if dz > 0.0 else 0.0
    out_d = math.hypot(or_, oz_)
    m = dr if dr > dz else dz
    in_d = m if m < 0.0 else 0.0
    return out_d + in_d


@njit(cache=True)
def _pen_cyl_cyl_numba(nx, ny, nz, r1, h1, r2, h2, ax, ay, az, c2x, c2y, c2z):
    """Support penetration of Cylinder A(r1, h1) and Cylinder B(r2, h2, axis=a, center=c2) along unit n."""
    s1 = h1 * abs(nz) + r1 * math.hypot(nx, ny)
    an = ax * nx + ay * ny + az * nz
    rad2 = 1.0 - an * an
    if rad2 < 0.0:
        rad2 = 0.0
    s2 = h2 * abs(an) + r2 * math.sqrt(rad2)
    return s1 + s2 + (c2x * nx + c2y * ny + c2z * nz)


@njit(cache=True)
def _ray_cyl_cyl_interval_numba(ox, oy, oz, dx, dy, dz, r1, h1, R_12, c2, r2, h2):
    """
    Exact intersection of ray o + s*d (in Cyl A frame) with Cyl A(r1, h1) AND Cyl B(c2, R_12, r2, h2).
    Returns (ok, s_ent, s_ext, ent_w_self, ext_w_self) where w_self in {0.0, 0.5, 1.0}.
    """
    s_min = -1e30
    s_max = 1e30
    ent_w = 1.0
    ext_w = 1.0

    # 1. Cyl A caps: z in [-h1, +h1]
    if abs(dz) <= 1e-15:
        if abs(oz) > h1:
            return False, 0.0, 0.0, 0.0, 0.0
    else:
        inv_dz = 1.0 / dz
        t1 = (-h1 - oz) * inv_dz
        t2 = (h1 - oz) * inv_dz
        if t1 > t2:
            t1, t2 = t2, t1
        if t1 > s_min:
            s_min = t1
            ent_w = 1.0
        if t2 < s_max:
            s_max = t2
            ext_w = 1.0
        if s_min >= s_max:
            return False, 0.0, 0.0, 0.0, 0.0

    # 2. Cyl A barrel: x^2 + y^2 <= r1^2
    A1 = dx * dx + dy * dy
    B1 = ox * dx + oy * dy
    C1 = ox * ox + oy * oy - r1 * r1
    if A1 <= 1e-18:
        if C1 > 0.0:
            return False, 0.0, 0.0, 0.0, 0.0
    else:
        disc1 = B1 * B1 - A1 * C1
        if disc1 <= 0.0:
            return False, 0.0, 0.0, 0.0, 0.0
        sd1 = math.sqrt(disc1)
        inv_A1 = 1.0 / A1
        t1 = (-B1 - sd1) * inv_A1
        t2 = (-B1 + sd1) * inv_A1
        if t1 > s_min:
            s_min = t1
            ent_w = 1.0
        if t2 < s_max:
            s_max = t2
            ext_w = 1.0
        if s_min >= s_max:
            return False, 0.0, 0.0, 0.0, 0.0

    # 3. Transform ray into Cyl B local frame
    rox, roy, roz = ox - c2[0], oy - c2[1], oz - c2[2]
    ocx = R_12[0, 0] * rox + R_12[1, 0] * roy + R_12[2, 0] * roz
    ocy = R_12[0, 1] * rox + R_12[1, 1] * roy + R_12[2, 1] * roz
    ocz = R_12[0, 2] * rox + R_12[1, 2] * roy + R_12[2, 2] * roz

    dcx = R_12[0, 0] * dx + R_12[1, 0] * dy + R_12[2, 0] * dz
    dcy = R_12[0, 1] * dx + R_12[1, 1] * dy + R_12[2, 1] * dz
    dcz = R_12[0, 2] * dx + R_12[1, 2] * dy + R_12[2, 2] * dz

    # 3a. Cyl B caps: z_b in [-h2, +h2]
    if abs(dcz) <= 1e-15:
        if abs(ocz) > h2:
            return False, 0.0, 0.0, 0.0, 0.0
    else:
        inv_dcz = 1.0 / dcz
        t1 = (-h2 - ocz) * inv_dcz
        t2 = (h2 - ocz) * inv_dcz
        if t1 > t2:
            t1, t2 = t2, t1
        if t1 > s_min + 1e-13:
            s_min = t1
            ent_w = 0.0
        elif abs(t1 - s_min) <= 1e-13:
            ent_w = 0.5
        if t2 < s_max - 1e-13:
            s_max = t2
            ext_w = 0.0
        elif abs(t2 - s_max) <= 1e-13:
            ext_w = 0.5
        if s_min >= s_max:
            return False, 0.0, 0.0, 0.0, 0.0

    # 3b. Cyl B barrel: x_b^2 + y_b^2 <= r2^2
    A2 = dcx * dcx + dcy * dcy
    B2 = ocx * dcx + ocy * dcy
    C2 = ocx * ocx + ocy * ocy - r2 * r2
    if A2 <= 1e-18:
        if C2 > 0.0:
            return False, 0.0, 0.0, 0.0, 0.0
    else:
        disc2 = B2 * B2 - A2 * C2
        if disc2 <= 0.0:
            return False, 0.0, 0.0, 0.0, 0.0
        sd2 = math.sqrt(disc2)
        inv_A2 = 1.0 / A2
        t1 = (-B2 - sd2) * inv_A2
        t2 = (-B2 + sd2) * inv_A2
        if t1 > s_min + 1e-13:
            s_min = t1
            ent_w = 0.0
        elif abs(t1 - s_min) <= 1e-13:
            ent_w = 0.5
        if t2 < s_max - 1e-13:
            s_max = t2
            ext_w = 0.0
        elif abs(t2 - s_max) <= 1e-13:
            ext_w = 0.5
        if s_min >= s_max:
            return False, 0.0, 0.0, 0.0, 0.0

    return True, s_min, s_max, ent_w, ext_w


@njit(cache=True)
def cylinder_cylinder_contact_numba(r1, h1, r2, h2, R_12, c2):
    """
    Analytical contact between Cylinder A(r1, h1) at origin and Cylinder B(r2, h2)
    at c2 with relative rotation R_12 (in Cylinder A local frame).
    Returns (status, cx, cy, cz, nx, ny, nz, depth) in Cylinder A local frame
    (normal pushes Cylinder A away from Cylinder B).
    """
    a2x, a2y, a2z = R_12[0, 2], R_12[1, 2], R_12[2, 2]
    c2x, c2y, c2z = c2[0], c2[1], c2[2]

    # Fast bounding-sphere early-out
    reach = math.hypot(r1, h1) + math.hypot(r2, h2)
    if c2x * c2x + c2y * c2y + c2z * c2z >= reach * reach:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    best_pen = 1e30
    bnx, bny, bnz = 0.0, 0.0, 1.0

    # 1. Exact candidate axes: A-caps, B-caps, A_z x B_z, radial c2 perp A_z, radial c2 perp B_z
    crx, cry = -a2y, a2x
    crm = math.hypot(crx, cry)
    rad1_m = math.hypot(c2x, c2y)
    proj_c2_a2 = c2x * a2x + c2y * a2y + c2z * a2z
    brx = c2x - proj_c2_a2 * a2x
    bry = c2y - proj_c2_a2 * a2y
    brz = c2z - proj_c2_a2 * a2z
    brm = math.sqrt(brx * brx + bry * bry + brz * brz)

    cand = np.zeros((10, 3), dtype=np.float64)
    cand[0, 2] = 1.0
    cand[1, 2] = -1.0
    cand[2, 0] = a2x; cand[2, 1] = a2y; cand[2, 2] = a2z
    cand[3, 0] = -a2x; cand[3, 1] = -a2y; cand[3, 2] = -a2z
    if crm > 1e-12:
        cand[4, 0] = crx / crm; cand[4, 1] = cry / crm
        cand[5, 0] = -crx / crm; cand[5, 1] = -cry / crm
    if rad1_m > 1e-12:
        cand[6, 0] = -c2x / rad1_m; cand[6, 1] = -c2y / rad1_m
        cand[7, 0] = c2x / rad1_m; cand[7, 1] = c2y / rad1_m
    if brm > 1e-12:
        cand[8, 0] = -brx / brm; cand[8, 1] = -bry / brm; cand[8, 2] = -brz / brm
        cand[9, 0] = brx / brm; cand[9, 1] = bry / brm; cand[9, 2] = brz / brm

    for i in range(10):
        nx, ny, nz = cand[i, 0], cand[i, 1], cand[i, 2]
        if nx * nx + ny * ny + nz * nz > 0.5:
            p = _pen_cyl_cyl_numba(nx, ny, nz, r1, h1, r2, h2, a2x, a2y, a2z, c2x, c2y, c2z)
            if p <= 1e-12:
                return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
            if p < best_pen:
                best_pen = p
                bnx, bny, bnz = nx, ny, nz

    # 2. Coarse S^2 spherical search + non-smooth tangent-plane pattern polish on top 2 minima
    best2_pen = 1e30
    b2nx, b2ny, b2nz = bnx, bny, bnz
    for ip in range(1, 16):
        th = ip * (math.pi / 16.0)
        st = math.sin(th)
        ct_p = math.cos(th)
        for ia in range(24):
            ph = ia * (2.0 * math.pi / 24.0)
            nx = st * math.cos(ph)
            ny = st * math.sin(ph)
            nz = ct_p
            p = _pen_cyl_cyl_numba(nx, ny, nz, r1, h1, r2, h2, a2x, a2y, a2z, c2x, c2y, c2z)
            if p <= 1e-12:
                return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
            if p < best_pen:
                best2_pen = best_pen; b2nx, b2ny, b2nz = bnx, bny, bnz
                best_pen = p; bnx, bny, bnz = nx, ny, nz
            elif p < best2_pen:
                best2_pen = p; b2nx, b2ny, b2nz = nx, ny, nz

    for seed_i in range(2):
        cnx = bnx if seed_i == 0 else b2nx
        cny = bny if seed_i == 0 else b2ny
        cnz = bnz if seed_i == 0 else b2nz
        cpen = _pen_cyl_cyl_numba(cnx, cny, cnz, r1, h1, r2, h2, a2x, a2y, a2z, c2x, c2y, c2z)
        step_s = 0.15
        for _ in range(30):
            if abs(cnx) < 0.9:
                e1x, e1y, e1z = 0.0, cnz, -cny
            else:
                e1x, e1y, e1z = -cnz, 0.0, cnx
            e1m = math.sqrt(e1x * e1x + e1y * e1y + e1z * e1z)
            e1x /= e1m; e1y /= e1m; e1z /= e1m
            e2x = cny * e1z - cnz * e1y
            e2y = cnz * e1x - cnx * e1z
            e2z = cnx * e1y - cny * e1x

            improved = False
            for d_idx in range(8):
                ang = d_idx * (0.25 * math.pi)
                dx = cnx + step_s * (math.cos(ang) * e1x + math.sin(ang) * e2x)
                dy = cny + step_s * (math.cos(ang) * e1y + math.sin(ang) * e2y)
                dz = cnz + step_s * (math.cos(ang) * e1z + math.sin(ang) * e2z)
                dm = math.sqrt(dx * dx + dy * dy + dz * dz)
                dx /= dm; dy /= dm; dz /= dm
                p_try = _pen_cyl_cyl_numba(dx, dy, dz, r1, h1, r2, h2, a2x, a2y, a2z, c2x, c2y, c2z)
                if p_try <= 1e-12:
                    return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
                if p_try < cpen - 1e-15:
                    cpen = p_try
                    cnx, cny, cnz = dx, dy, dz
                    improved = True
            if not improved:
                step_s *= 0.5
                if step_s < 1e-9:
                    break
        if cpen < best_pen:
            best_pen = cpen
            bnx, bny, bnz = cnx, cny, cnz

    # Containment & deep wrap checks (symmetric in A and B)
    ex2 = h2 * abs(a2x) + r2 * math.sqrt(max(0.0, 1.0 - a2x * a2x))
    ey2 = h2 * abs(a2y) + r2 * math.sqrt(max(0.0, 1.0 - a2y * a2y))
    ez2 = h2 * abs(a2z) + r2 * math.sqrt(max(0.0, 1.0 - a2z * a2z))
    if abs(c2z) + ez2 <= h1 + 1e-12 and math.hypot(c2x, c2y) + max(ex2, ey2) <= r1 + 1e-12:
        return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    # Check A inside B in B's frame
    c1_bx = -(R_12[0, 0] * c2x + R_12[1, 0] * c2y + R_12[2, 0] * c2z)
    c1_by = -(R_12[0, 1] * c2x + R_12[1, 1] * c2y + R_12[2, 1] * c2z)
    c1_bz = -(R_12[0, 2] * c2x + R_12[1, 2] * c2y + R_12[2, 2] * c2z)
    a1_bx, a1_by, a1_bz = R_12[2, 0], R_12[2, 1], R_12[2, 2]
    ex1_b = h1 * abs(a1_bx) + r1 * math.sqrt(max(0.0, 1.0 - a1_bx * a1_bx))
    ey1_b = h1 * abs(a1_by) + r1 * math.sqrt(max(0.0, 1.0 - a1_by * a1_by))
    ez1_b = h1 * abs(a1_bz) + r1 * math.sqrt(max(0.0, 1.0 - a1_bz * a1_bz))
    if abs(c1_bz) + ez1_b <= h2 + 1e-12 and math.hypot(c1_bx, c1_by) + max(ex1_b, ey1_b) <= r2 + 1e-12:
        return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    min_dim = min(min(r1, h1), min(r2, h2))
    if best_pen > 1.02 * min_dim:
        return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    # Canonical tangent basis (t1, t2) depending only on global/geometric line of b_n up to sign
    # so A<->B swap preserves the ray grid symmetrically!
    if abs(bnx) < 0.9:
        t1x, t1y, t1z = 0.0, bnz, -bny
    else:
        t1x, t1y, t1z = -bnz, 0.0, bnx
    t1m = math.sqrt(t1x * t1x + t1y * t1y + t1z * t1z)
    t1x /= t1m; t1y /= t1m; t1z /= t1m
    t2x = bny * t1z - bnz * t1y
    t2y = bnz * t1x - bnx * t1z
    t2z = bnx * t1y - bny * t1x

    # Deepest support witnesses on both Cyl A (in -b_n) and Cyl B (in +b_n)
    z1_sup = -h1 if bnz >= 0.0 else h1
    rm1 = math.hypot(bnx, bny)
    if rm1 > 1e-12:
        w1x, w1y, w1z = -r1 * bnx / rm1, -r1 * bny / rm1, z1_sup
    else:
        w1x, w1y, w1z = 0.0, 0.0, z1_sup

    nb_x = R_12[0, 0] * bnx + R_12[1, 0] * bny + R_12[2, 0] * bnz
    nb_y = R_12[0, 1] * bnx + R_12[1, 1] * bny + R_12[2, 1] * bnz
    nb_z = R_12[0, 2] * bnx + R_12[1, 2] * bny + R_12[2, 2] * bnz
    z2_sup = h2 if nb_z >= 0.0 else -h2
    rm2 = math.hypot(nb_x, nb_y)
    if rm2 > 1e-12:
        wb_loc_x, wb_loc_y, wb_loc_z = r2 * nb_x / rm2, r2 * nb_y / rm2, z2_sup
    else:
        wb_loc_x, wb_loc_y, wb_loc_z = 0.0, 0.0, z2_sup
    w2x = c2x + R_12[0, 0] * wb_loc_x + R_12[0, 1] * wb_loc_y + R_12[0, 2] * wb_loc_z
    w2y = c2y + R_12[1, 0] * wb_loc_x + R_12[1, 1] * wb_loc_y + R_12[1, 2] * wb_loc_z
    w2z = c2z + R_12[2, 0] * wb_loc_x + R_12[2, 1] * wb_loc_y + R_12[2, 2] * wb_loc_z

    # Tight overlap AABB in A's frame
    x_lo = max(-r1, c2x - ex2); x_hi = min(r1, c2x + ex2)
    y_lo = max(-r1, c2y - ey2); y_hi = min(r1, c2y + ey2)
    z_lo = max(-h1, c2z - ez2); z_hi = min(h1, c2z + ez2)
    if x_lo > x_hi or y_lo > y_hi or z_lo > z_hi:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    u_min = 1e30; u_max = -1e30; v_min = 1e30; v_max = -1e30
    for ix in range(2):
        px = x_lo if ix == 0 else x_hi
        for iy in range(2):
            py = y_lo if iy == 0 else y_hi
            for iz in range(2):
                pz = z_lo if iz == 0 else z_hi
                uv = px * t1x + py * t1y + pz * t1z
                vv = px * t2x + py * t2y + pz * t2z
                if uv < u_min: u_min = uv
                if uv > u_max: u_max = uv
                if vv < v_min: v_min = vv
                if vv > v_max: v_max = vv

    wu1 = min(max(w1x * t1x + w1y * t1y + w1z * t1z, u_min), u_max)
    wv1 = min(max(w1x * t2x + w1y * t2y + w1z * t2z, v_min), v_max)
    wu2 = min(max(w2x * t1x + w2y * t1y + w2z * t1z, u_min), u_max)
    wv2 = min(max(w2x * t2x + w2y * t2y + w2z * t2z, v_min), v_max)

    max_depth = 0.0
    vol_w = 0.0
    cx = cy = cz = 0.0
    valid_rays = 0
    wrap_rays = 0

    N_g = 11
    du = (u_max - u_min) / N_g
    dv = (v_max - v_min) / N_g
    dA = max(du * dv, 1e-16)

    for gi in range(-2, N_g):
        for gj in range(N_g):
            if gi == -2:
                if gj > 0: continue
                u_s, v_s = wu1, wv1
                cell_w = 1e-4 * dA
            elif gi == -1:
                if gj > 0: continue
                u_s, v_s = wu2, wv2
                cell_w = 1e-4 * dA
            else:
                u_s = u_min + (gi + 0.5) * du
                v_s = v_min + (gj + 0.5) * dv
                cell_w = dA

            ox = u_s * t1x + v_s * t2x
            oy = u_s * t1y + v_s * t2y
            oz = u_s * t1z + v_s * t2z
            ok, s_ent, s_ext, ent_w, ext_w = _ray_cyl_cyl_interval_numba(
                ox, oy, oz, bnx, bny, bnz, r1, h1, R_12, c2, r2, h2
            )
            if not ok:
                continue
            chord = s_ext - s_ent
            if chord <= 1e-13:
                continue
            if ent_w >= 0.5 and ext_w <= 0.5:
                valid_rays += 1
                if chord > max_depth:
                    max_depth = chord
                s_mid = 0.5 * (s_ent + s_ext)
                wt = cell_w * chord
                vol_w += wt
                cx += wt * (ox + s_mid * bnx)
                cy += wt * (oy + s_mid * bny)
                cz += wt * (oz + s_mid * bnz)
            else:
                wrap_rays += 1

    if wrap_rays > 0:
        return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    if valid_rays == 0:
        mx = 0.5 * (w1x + w2x)
        my = 0.5 * (w1y + w2y)
        mz = 0.5 * (w1z + w2z)
        return 1, mx, my, mz, bnx, bny, bnz, best_pen

    return 1, cx / vol_w, cy / vol_w, cz / vol_w, bnx, bny, bnz, max_depth


@njit(cache=True)
def cylinder_closed_torus_contact_numba(r_cyl, hc, R_maj, r_min, R_ct, ct):
    """
    Analytical contact between Cylinder(r_cyl, hc) at origin and ClosedTorus(R_maj, r_min)
    at ct with relative rotation R_ct (in Cylinder local frame).
    Returns (status, cx, cy, cz, nx, ny, nz, depth) in Cylinder local frame
    (normal pushes Cylinder away from ClosedTorus).
    """
    ux, uy, uz = R_ct[0, 0], R_ct[1, 0], R_ct[2, 0]
    vx, vy, vz = R_ct[0, 1], R_ct[1, 1], R_ct[2, 1]
    ax, ay, az = R_ct[0, 2], R_ct[1, 2], R_ct[2, 2]

    # Fast axial, radial, and torus-plane early-outs
    ez_t = r_min + R_maj * math.hypot(uz, vz)
    if abs(ct[2]) >= hc + ez_t:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    if math.hypot(ct[0], ct[1]) >= r_cyl + R_maj + r_min:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    ext_cyl_a = hc * abs(az) + r_cyl * math.hypot(ax, ay)
    proj_a = ct[0] * ax + ct[1] * ay + ct[2] * az
    if abs(proj_a) >= r_min + ext_cyl_a:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    # Containment checks:
    # A. ClosedTorus completely inside Cylinder
    if abs(ct[2]) + ez_t <= hc + 1e-12 and math.hypot(ct[0], ct[1]) + R_maj + r_min <= r_cyl + 1e-12:
        return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    # B. Cylinder completely inside ClosedTorus (24 rim sample points on both caps)
    all_cyl_in = True
    r_lim2 = (r_min - 1e-12) * (r_min - 1e-12) if r_min > 1e-12 else 0.0
    for cap_s in (-1.0, 1.0):
        for m in range(12):
            ang = m * (2.0 * math.pi / 12.0)
            dx = r_cyl * math.cos(ang) - ct[0]
            dy = r_cyl * math.sin(ang) - ct[1]
            dz = cap_s * hc - ct[2]
            lx = ux * dx + uy * dy + uz * dz
            ly = vx * dx + vy * dy + vz * dz
            lz = ax * dx + ay * dy + az * dz
            dr = math.hypot(lx, ly) - R_maj
            if dr < 0.0:
                dr = 0.0
            if dr * dr + lz * lz > r_lim2:
                all_cyl_in = False
    if all_cyl_in:
        return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    # Multi-start Alternating Projections between Disk(R_maj) and Cylinder(r_cyl, hc)
    opt_x1 = 0.0
    opt_x2 = 0.0
    min_sdf = 1e30

    for s_idx in range(17):
        if s_idx == 0:
            x1, x2 = 0.0, 0.0
        else:
            ang = (s_idx - 1) * (2.0 * math.pi / 16.0)
            x1, x2 = R_maj * math.cos(ang), R_maj * math.sin(ang)

        for _ in range(28):
            px = ct[0] + x1 * ux + x2 * vx
            py = ct[1] + x1 * uy + x2 * vy
            pz = ct[2] + x1 * uz + x2 * vz
            qx, qy, qz = _clamp_cylinder_point_numba(px, py, pz, r_cyl, hc)
            if (px - qx) ** 2 + (py - qy) ** 2 + (pz - qz) ** 2 <= 1e-28:
                break
            rx, ry, rz = qx - ct[0], qy - ct[1], qz - ct[2]
            nx1 = ux * rx + uy * ry + uz * rz
            nx2 = vx * rx + vy * ry + vz * rz
            rn = math.hypot(nx1, nx2)
            if rn > R_maj:
                sc = R_maj / rn
                nx1 *= sc
                nx2 *= sc
            if (nx1 - x1) ** 2 + (nx2 - x2) ** 2 <= 1e-28:
                x1, x2 = nx1, nx2
                break
            x1, x2 = nx1, nx2

        px = ct[0] + x1 * ux + x2 * vx
        py = ct[1] + x1 * uy + x2 * vy
        pz = ct[2] + x1 * uz + x2 * vz
        s_val = _sdf_cylinder_point_numba(px, py, pz, r_cyl, hc)
        if s_val < min_sdf:
            min_sdf = s_val
            opt_x1, opt_x2 = x1, x2

    # Polar scan for deep interior penetration if Disk enters Cylinder
    for r_frac in (0.0, 0.35, 0.7, 1.0):
        n_a = 1 if r_frac == 0.0 else 24
        rr = r_frac * R_maj
        for m in range(n_a):
            ang = m * (2.0 * math.pi / n_a)
            gx1 = rr * math.cos(ang) if r_frac > 0.0 else 0.0
            gx2 = rr * math.sin(ang) if r_frac > 0.0 else 0.0
            px = ct[0] + gx1 * ux + gx2 * vx
            py = ct[1] + gx1 * uy + gx2 * vy
            pz = ct[2] + gx1 * uz + gx2 * vz
            s_val = _sdf_cylinder_point_numba(px, py, pz, r_cyl, hc)
            if s_val < min_sdf:
                min_sdf = s_val
                opt_x1, opt_x2 = gx1, gx2

    depth = r_min - min_sdf
    if depth <= 1e-12:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    if min_sdf < -0.02 * r_min or depth > 1.02 * min(r_cyl, hc) + r_min:
        return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    p_opt_x = ct[0] + opt_x1 * ux + opt_x2 * vx
    p_opt_y = ct[1] + opt_x1 * uy + opt_x2 * vy
    p_opt_z = ct[2] + opt_x1 * uz + opt_x2 * vz
    q_opt_x, q_opt_y, q_opt_z = _clamp_cylinder_point_numba(p_opt_x, p_opt_y, p_opt_z, r_cyl, hc)
    wx, wy, wz = p_opt_x - q_opt_x, p_opt_y - q_opt_y, p_opt_z - q_opt_z
    w_len = math.sqrt(wx * wx + wy * wy + wz * wz)
    if w_len > 1e-12:
        nx, ny, nz = -wx / w_len, -wy / w_len, -wz / w_len
    else:
        rho_o = math.hypot(p_opt_x, p_opt_y)
        mr = r_cyl - rho_o
        mz = hc - abs(p_opt_z)
        if mr <= mz and rho_o > 1e-12:
            nx, ny, nz = -p_opt_x / rho_o, -p_opt_y / rho_o, 0.0
        else:
            nx, ny, nz = 0.0, 0.0, (-1.0 if p_opt_z >= 0.0 else 1.0)

    # Volume-weighted centroid over submerged patch of Disk(R_maj)
    w_sum = 0.0
    cx = cy = cz = 0.0
    w0 = depth * 1e-4 * (R_maj * R_maj + r_cyl * r_cyl + 1e-12)
    mx0 = 0.5 * ((p_opt_x + r_min * nx) + q_opt_x)
    my0 = 0.5 * ((p_opt_y + r_min * ny) + q_opt_y)
    mz0 = 0.5 * ((p_opt_z + r_min * nz) + q_opt_z)
    w_sum += w0
    cx += w0 * mx0; cy += w0 * my0; cz += w0 * mz0

    n_rings = 5
    n_ang = 24
    dr_ring = R_maj / n_rings
    d_th = 2.0 * math.pi / n_ang
    for ir in range(n_rings):
        r_mid = (ir + 0.5) * dr_ring
        dA = r_mid * dr_ring * d_th
        for ia in range(n_ang):
            ang = ia * d_th
            gx1 = r_mid * math.cos(ang)
            gx2 = r_mid * math.sin(ang)
            px = ct[0] + gx1 * ux + gx2 * vx
            py = ct[1] + gx1 * uy + gx2 * vy
            pz = ct[2] + gx1 * uz + gx2 * vz
            qx, qy, qz = _clamp_cylinder_point_numba(px, py, pz, r_cyl, hc)
            sd = _sdf_cylinder_point_numba(px, py, pz, r_cyl, hc)
            loc_d = r_min - sd
            if loc_d > 0.0:
                wt = dA * loc_d
                swx, swy, swz = qx - px, qy - py, qz - pz
                sw_len = math.sqrt(swx * swx + swy * swy + swz * swz)
                if sw_len > 1e-12:
                    dnx, dny, dnz = swx / sw_len, swy / sw_len, swz / sw_len
                else:
                    dnx, dny, dnz = nx, ny, nz
                mx_i = 0.5 * ((px + r_min * dnx) + qx)
                my_i = 0.5 * ((py + r_min * dny) + qy)
                mz_i = 0.5 * ((pz + r_min * dnz) + qz)
                w_sum += wt
                cx += wt * mx_i; cy += wt * my_i; cz += wt * mz_i

    return 1, cx / w_sum, cy / w_sum, cz / w_sum, nx, ny, nz, depth


@njit(cache=True)
def closed_torus_closed_torus_contact_numba(R1, r1, R2, r2, R_12, c2):
    """
    Analytical contact between ClosedTorus A(R1, r1) at origin and ClosedTorus B(R2, r2)
    at c2 with relative rotation R_12 (in ClosedTorus A local frame).
    Reduces via Minkowski sum ClosedTorus = Disk(R) (+) Sphere(r) to exact 3D Disk-Disk distance!
    Returns (status, cx, cy, cz, nx, ny, nz, depth) in ClosedTorus A local frame
    (normal pushes ClosedTorus A away from ClosedTorus B).
    """
    u2x, u2y, u2z = R_12[0, 0], R_12[1, 0], R_12[2, 0]
    v2x, v2y, v2z = R_12[0, 1], R_12[1, 1], R_12[2, 1]
    c2x, c2y, c2z = c2[0], c2[1], c2[2]

    r_sum = r1 + r2
    max_reach = R1 + R2 + r_sum
    if c2x * c2x + c2y * c2y + c2z * c2z >= max_reach * max_reach:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    best_d2 = 1e30
    bp1x = bp1y = bp1z = 0.0
    bp2x = bp2y = bp2z = 0.0

    # Symmetric multi-start alternating projections seeded from both Disk A and Disk B
    for s_idx in range(34):
        if s_idx < 17:
            if s_idx == 0:
                p1x, p1y = 0.0, 0.0
            else:
                ang = (s_idx - 1) * (2.0 * math.pi / 16.0)
                p1x, p1y = R1 * math.cos(ang), R1 * math.sin(ang)
            p1z = 0.0
        else:
            b_idx = s_idx - 17
            if b_idx == 0:
                lx2, ly2 = 0.0, 0.0
            else:
                ang = (b_idx - 1) * (2.0 * math.pi / 16.0)
                lx2, ly2 = R2 * math.cos(ang), R2 * math.sin(ang)
            qx0 = c2x + lx2 * u2x + ly2 * v2x
            qy0 = c2y + lx2 * u2y + ly2 * v2y
            r0 = math.hypot(qx0, qy0)
            if r0 > R1:
                p1x, p1y = qx0 * (R1 / r0), qy0 * (R1 / r0)
            else:
                p1x, p1y = qx0, qy0
            p1z = 0.0

        p2x, p2y, p2z = c2x, c2y, c2z
        for _ in range(32):
            rx, ry, rz = p1x - c2x, p1y - c2y, -c2z
            x2 = u2x * rx + u2y * ry + u2z * rz
            y2 = v2x * rx + v2y * ry + v2z * rz
            rn2 = math.hypot(x2, y2)
            if rn2 > R2:
                sc2 = R2 / rn2
                x2 *= sc2
                y2 *= sc2
            p2x = c2x + x2 * u2x + y2 * v2x
            p2y = c2y + x2 * u2y + y2 * v2y
            p2z = c2z + x2 * u2z + y2 * v2z

            np1x, np1y = p2x, p2y
            rn1 = math.hypot(np1x, np1y)
            if rn1 > R1:
                sc1 = R1 / rn1
                np1x *= sc1
                np1y *= sc1
            if (np1x - p1x) ** 2 + (np1y - p1y) ** 2 <= 1e-28:
                p1x, p1y = np1x, np1y
                break
            p1x, p1y = np1x, np1y

        dx, dy, dz = p1x - p2x, p1y - p2y, -p2z
        d2 = dx * dx + dy * dy + dz * dz
        if d2 < best_d2:
            best_d2 = d2
            bp1x, bp1y, bp1z = p1x, p1y, 0.0
            bp2x, bp2y, bp2z = p2x, p2y, p2z

    d_disk = math.sqrt(best_d2)
    depth = r_sum - d_disk
    if depth <= 1e-12:
        return 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    # Containment or core-disk intersection / rim wrap past equator
    if d_disk <= abs(r1 - r2) + 1e-12 or d_disk <= 1e-12 or depth > min(r1, r2) * 1.02:
        return -1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0

    nx = (bp1x - bp2x) / d_disk
    ny = (bp1y - bp2y) / d_disk
    nz = (bp1z - bp2z) / d_disk

    # Symmetrized volume-weighted centroid integrated over BOTH Disk A -> Disk B and Disk B -> Disk A!
    w_sum = 0.0
    cx = cy = cz = 0.0
    w0 = depth * 1e-4 * (R1 * R1 + R2 * R2 + 1e-12)
    mx0 = 0.5 * ((bp1x - r1 * nx) + (bp2x + r2 * nx))
    my0 = 0.5 * ((bp1y - r1 * ny) + (bp2y + r2 * ny))
    mz0 = 0.5 * ((bp1z - r1 * nz) + (bp2z + r2 * nz))
    w_sum += w0
    cx += w0 * mx0; cy += w0 * my0; cz += w0 * mz0

    n_rings = 5
    n_ang = 24
    d_th = 2.0 * math.pi / n_ang

    # Pass 1: Polar quadrature on Disk A projected to Disk B
    dr1 = R1 / n_rings
    for ir in range(n_rings):
        rm = (ir + 0.5) * dr1
        dA1 = rm * dr1 * d_th
        for ia in range(n_ang):
            ang = ia * d_th
            q1x = rm * math.cos(ang)
            q1y = rm * math.sin(ang)
            rx, ry, rz = q1x - c2x, q1y - c2y, -c2z
            x2 = u2x * rx + u2y * ry + u2z * rz
            y2 = v2x * rx + v2y * ry + v2z * rz
            rn2 = math.hypot(x2, y2)
            if rn2 > R2:
                sc2 = R2 / rn2
                x2 *= sc2
                y2 *= sc2
            q2x = c2x + x2 * u2x + y2 * v2x
            q2y = c2y + x2 * u2y + y2 * v2y
            q2z = c2z + x2 * u2z + y2 * v2z
            ddx, ddy, ddz = q1x - q2x, q1y - q2y, -q2z
            dist_loc = math.sqrt(ddx * ddx + ddy * ddy + ddz * ddz)
            loc_dep = r_sum - dist_loc
            if loc_dep > 0.0 and dist_loc > 1e-12:
                lnx, lny, lnz = ddx / dist_loc, ddy / dist_loc, ddz / dist_loc
                wt = dA1 * loc_dep
                mx_i = 0.5 * ((q1x - r1 * lnx) + (q2x + r2 * lnx))
                my_i = 0.5 * ((q1y - r1 * lny) + (q2y + r2 * lny))
                mz_i = 0.5 * ((-r1 * lnz) + (q2z + r2 * lnz))
                w_sum += wt
                cx += wt * mx_i; cy += wt * my_i; cz += wt * mz_i

    # Pass 2: Polar quadrature on Disk B projected to Disk A (guarantees exact A <-> B symmetry!)
    dr2 = R2 / n_rings
    for ir in range(n_rings):
        rm = (ir + 0.5) * dr2
        dA2 = rm * dr2 * d_th
        for ia in range(n_ang):
            ang = ia * d_th
            lx2 = rm * math.cos(ang)
            ly2 = rm * math.sin(ang)
            q2x = c2x + lx2 * u2x + ly2 * v2x
            q2y = c2y + lx2 * u2y + ly2 * v2y
            q2z = c2z + lx2 * u2z + ly2 * v2z
            q1x, q1y = q2x, q2y
            rn1 = math.hypot(q1x, q1y)
            if rn1 > R1:
                sc1 = R1 / rn1
                q1x *= sc1
                q1y *= sc1
            ddx, ddy, ddz = q1x - q2x, q1y - q2y, -q2z
            dist_loc = math.sqrt(ddx * ddx + ddy * ddy + ddz * ddz)
            loc_dep = r_sum - dist_loc
            if loc_dep > 0.0 and dist_loc > 1e-12:
                lnx, lny, lnz = ddx / dist_loc, ddy / dist_loc, ddz / dist_loc
                wt = dA2 * loc_dep
                mx_i = 0.5 * ((q1x - r1 * lnx) + (q2x + r2 * lnx))
                my_i = 0.5 * ((q1y - r1 * lny) + (q2y + r2 * lny))
                mz_i = 0.5 * ((-r1 * lnz) + (q2z + r2 * lnz))
                w_sum += wt
                cx += wt * mx_i; cy += wt * my_i; cz += wt * mz_i

    return 1, cx / w_sum, cy / w_sum, cz / w_sum, nx, ny, nz, depth


def warm_up_numba_kernels():
    """Precompiles the Numba kernels used by the constrained solver."""
    global _NUMBA_WARMED_UP

    if _NUMBA_WARMED_UP:
        return

    joint_types = np.array([1, 4], dtype=np.int32)
    body_idx_i = np.array([-1, 0], dtype=np.int32)
    body_idx_j = np.array([0, -1], dtype=np.int32)

    pos = np.zeros((1, 3), dtype=np.float64)
    rot = np.zeros((1, 3, 3), dtype=np.float64)
    rot[0] = np.eye(3, dtype=np.float64)
    vel = np.zeros((1, 3), dtype=np.float64)
    ang = np.zeros((1, 3), dtype=np.float64)

    j_pos_i = np.zeros((2, 3), dtype=np.float64)
    j_pos_j = np.zeros((2, 3), dtype=np.float64)
    j_axis_i = np.array([
        [0.0, 0.0, 1.0],
        [0.0, 0.0, 1.0],
    ], dtype=np.float64)
    j_a_i = np.array([
        [1.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
    ], dtype=np.float64)
    j_b_i = np.array([
        [0.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
    ], dtype=np.float64)
    j_a_j = np.array([
        [1.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
    ], dtype=np.float64)
    j_b_j = np.array([
        [0.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
    ], dtype=np.float64)

    assemble_jacobian_numba(
        10,
        6,
        joint_types,
        body_idx_i,
        body_idx_j,
        pos,
        rot,
        vel,
        ang,
        j_pos_i,
        j_pos_j,
        j_axis_i,
        j_a_i,
        j_b_i,
        j_a_j,
        j_b_j,
        20.0,
        20.0,
    )

    g_b_idx_1 = np.array([0], dtype=np.int32)
    g_b_idx_2 = np.array([-1], dtype=np.int32)
    g_b_idx_c = np.array([-1], dtype=np.int32)
    g_n1_loc = np.array([[0.0, 0.0, 1.0]], dtype=np.float64)
    g_n2_loc = np.array([[0.0, 1.0, 0.0]], dtype=np.float64)

    assemble_gear_jacobian_numba(
        1,
        6,
        g_b_idx_1,
        g_b_idx_2,
        g_b_idx_c,
        g_n1_loc,
        g_n2_loc,
        rot,
        ang,
        20.0,
        True,
    )

    M_diag = np.ones(2, dtype=np.float64)
    Phi_q = np.array([[1.0, 0.0]], dtype=np.float64)
    Q = np.zeros(2, dtype=np.float64)
    gamma_star = np.zeros(1, dtype=np.float64)
    solve_kkt_system_numba(M_diag, Phi_q, Q, gamma_star, 1e-7, True)
    Phi_q_red = np.array([[1.0, 0.0], [1.0, 0.0]], dtype=np.float64)
    gamma_red = np.zeros(2, dtype=np.float64)
    solve_kkt_system_numba(M_diag, Phi_q_red, Q, gamma_red, 1e-7, True)
    solve_kkt_system_numba(M_diag, Phi_q_red, Q, gamma_red, 1e-7, False)

    contact_Q = np.zeros(12, dtype=np.float64)
    apply_contact_manifold_numba(
        0,
        6,
        np.zeros(3, dtype=np.float64),
        np.array([0.0, 0.0, -0.01], dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        np.eye(3, dtype=np.float64),
        np.eye(3, dtype=np.float64),
        np.array([[0.0, 0.0, 0.0]], dtype=np.float64),
        np.array([[0.0, 0.0, 1.0]], dtype=np.float64),
        np.array([0.001], dtype=np.float64),
        1e5,
        1.5,
        10.0,
        0.0001,
        True,
        0.3,
        0.01,
        contact_Q,
    )

    # --- Warm up Robotics FK, Jacobian, Euler & DLS IK kernels ---
    eye3 = np.eye(3, dtype=np.float64)
    zero3 = np.zeros(3, dtype=np.float64)
    matrix_to_pos_angles_deg_numba(eye3)
    pos_angles_deg_to_matrix_numba(zero3)
    so3_rotvec_numba(eye3)

    rk_q = np.array([0.1], dtype=np.float64)
    rk_step_types = np.array([1], dtype=np.int32)
    rk_step_signs = np.array([1.0], dtype=np.float64)
    rk_step_dof = np.array([0], dtype=np.int32)
    rk_p_par = np.zeros((1, 3), dtype=np.float64)
    rk_p_chi = np.array([[0.0, 0.0, -0.1]], dtype=np.float64)
    rk_F_par = np.zeros((1, 3, 3), dtype=np.float64)
    rk_F_par[0] = eye3
    rk_F_chi_T = np.zeros((1, 3, 3), dtype=np.float64)
    rk_F_chi_T[0] = eye3
    rk_ax_par = np.array([[0.0, 0.0, 1.0]], dtype=np.float64)
    rk_dof_types = np.array([1], dtype=np.int32)
    rk_q_min = np.array([-np.pi], dtype=np.float64)
    rk_q_max = np.array([np.pi], dtype=np.float64)
    rk_bounded = np.array([True], dtype=np.bool_)
    rk_q_mid = np.array([0.0], dtype=np.float64)

    _, _, rk_ja, rk_jx, rk_tp, rk_tr = forward_kinematics_chain_numba(
        rk_q, zero3, eye3, rk_step_types, rk_step_signs, rk_step_dof,
        rk_p_par, rk_p_chi, rk_F_par, rk_F_chi_T, rk_ax_par, zero3, eye3,
    )
    compute_geometric_jacobian_numba(rk_dof_types, rk_ja, rk_jx, rk_tp)
    compute_pose_error_numba(rk_tp, rk_tr, zero3, eye3, 0)
    solve_ik_dls_numba(
        rk_q, zero3, eye3, rk_step_types, rk_step_signs, rk_step_dof,
        rk_p_par, rk_p_chi, rk_F_par, rk_F_chi_T, rk_ax_par, rk_dof_types,
        zero3, eye3, rk_tp, rk_tr, 0, True, rk_q_min, rk_q_max, rk_bounded, rk_q_mid,
        1e-4, 1e-4, 5, 0.05, 0.35,
    )

    # --- Warm up Analytical Primitive Contact kernels ---
    box_plane_contact_numba(0.025, 0.025, 0.025, 0.0, 0.0, 1.0, 0.024)
    box_box_contact_numba(0.025, 0.025, 0.025, 0.05, 0.05, 0.015, eye3, np.array([0.0, 0.0, -0.039], dtype=np.float64))
    box_cylinder_contact_numba(0.04, 0.03, 0.015, 0.02, 0.025, eye3, np.array([0.0, 0.0, 0.039], dtype=np.float64))
    box_closed_torus_contact_numba(0.04, 0.03, 0.015, 0.025, 0.01, eye3, np.array([0.0, 0.0, 0.024], dtype=np.float64))
    cylinder_plane_contact_numba(0.02, 0.025, 0.0, 0.0, 1.0, 0.024)
    closed_torus_plane_contact_numba(0.025, 0.01, 0.0, 0.0, 1.0, 0.009)
    cylinder_cylinder_contact_numba(0.02, 0.025, 0.02, 0.025, eye3, np.array([0.0, 0.0, -0.049], dtype=np.float64))
    cylinder_closed_torus_contact_numba(0.02, 0.025, 0.025, 0.01, eye3, np.array([0.0, 0.0, 0.034], dtype=np.float64))
    closed_torus_closed_torus_contact_numba(0.025, 0.01, 0.025, 0.01, eye3, np.array([0.0, 0.0, -0.019], dtype=np.float64))

    _NUMBA_WARMED_UP = True