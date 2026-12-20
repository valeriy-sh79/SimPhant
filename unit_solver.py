# -*- coding: utf-8 -*-
# =============================================================================
#  SimPhant® — Multibody Dynamics Simulation Software
#  Version: 2026.12.1
#  Module: unit_solver.py
#  Description:
#      The core Multibody Dynamics (MBD) engine that formulates the Augmented DAE matrices, 
#      integrates the physics step, and extracts exact reaction forces.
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

import numpy as np
import os
import csv
import logging
import warnings
from time import perf_counter

from integrators import CustomRK4, SciPyIntegrator
from scipy.spatial.transform import Rotation
from unit_forces import ForceType
from unit_joints import JointType, GearType
from unit_collision import (
    RegionContactGeometry,
    empty_contact_manifold,
    ContactResolutionError,
    supports_native_contact,
    evaluate_analytical_contact,
)

# By default, SciPy formats quaternions as [x, y, z, w] (scalar last).
# We will strictly follow this convention to avoid mathematical bugs.
# Orientation pipeline note:
# - Per moving body, the solver state stores [X, Y, Z, qx, qy, qz, qw, Vx, Vy, Vz, Wx_loc, Wy_loc, Wz_loc].
# - Quaternion time integration is implemented explicitly in get_quaternion_derivative_local() using local angular velocity.
# - Quaternion <-> rotation-matrix conversions are delegated to scipy.spatial.transform.Rotation.
# - Euler angles are derived only for UI/export helpers; body.principal_axes remains the authoritative body orientation.

from math_kernels import solve_kkt_system_numba, assemble_jacobian_numba, assemble_gear_jacobian_numba, apply_contact_manifold_numba

class MBSolver:
    """ The Core Multibody Dynamics Solver (Hybrid Formulation) """
    
    # --- Added springs_list AND gear_pairs to the arguments here! ---
    def __init__(self, physics_bodies, forces_list, joints_list=None, springs_list=None, contact_pairs=None, gear_pairs=None, motions_list=None, epsilon=1e-7, alpha=20.0, beta=20.0):
        self.forces_list = forces_list 
        self.joints_list = joints_list if joints_list is not None else [] 
        self.springs_list = springs_list if springs_list is not None else []
        self.contact_pairs = contact_pairs if contact_pairs is not None else []
        # --- Safely store the gear pairs ---
        self.gear_pairs = gear_pairs if gear_pairs is not None else []
        # --- Safely store the contact pairs ---
        self.contact_pairs = contact_pairs if contact_pairs is not None else []
        # --- Safely store the kinematic motions ---
        self.motions_list = motions_list if motions_list is not None else []
        # --- Solver Tuning Parameters ---
        self.epsilon = epsilon
        self.alpha = alpha
        self.beta = beta
        # Code-level dev flag (not yet exposed in UI): feeds the gear constraint's own
        # velocity-level drift back as a Baumgarte correction, so a transient disturbance
        # (e.g. a stiff contact impact on a gear-coupled body) decays instead of persisting.
        self.gear_baumgarte_enabled = False # Deactivated by default since increases twice the simulation time
        
        # 1. Filter out the ground, static planes, AND disabled bodies. 
        self.moving_bodies = [
            b for b in physics_bodies.values()
            if not b.is_ground and not getattr(b, 'is_static', False) and b.enabled
        ]
        self.num_bodies = len(self.moving_bodies)
        
        # 2. Map bodies to their indices for fast matrix assembly
        self.body_index_map = {body.name: idx for idx, body in enumerate(self.moving_bodies)}
        
        # 3. Determine State Vector Size
        self.N_pos = self.num_bodies * 7 # [X, Y, Z, qx, qy, qz, qw]
        self.N_vel = self.num_bodies * 6 # [Vx, Vy, Vz, Wx_local, Wy_local, Wz_local]
        self.N_total = self.N_pos + self.N_vel

        # 4. PRE-COMPUTE THE CONSTANT (DIAGONAL) MASS MATRIX
        # M is diagonal, so it is stored as a vector: M^-1 * x is an elementwise division (no inverse, no LU).
        self.M_diag = self.build_mass_diagonal()
        
        # 5. Pre-Count Constraints to size the Jacobian Matrix & Reaction Forces
        self.num_equations = 0
        for joint in self.joints_list:
            if not joint.enabled or not joint.body_i.enabled or not joint.body_j.enabled:
                continue
            if (getattr(joint.body_i, 'is_locked_in_space', joint.body_i.is_ground)
                    and getattr(joint.body_j, 'is_locked_in_space', joint.body_j.is_ground)):
                continue
            
            if joint.joint_type == JointType.SPHERICAL: 
                self.num_equations += 3
            elif joint.joint_type == JointType.REVOLUTE: 
                self.num_equations += 5
            elif joint.joint_type == JointType.PRISMATIC: 
                self.num_equations += 5
            elif joint.joint_type == JointType.CYLINDRICAL: 
                self.num_equations += 4
            elif joint.joint_type == JointType.PLANAR: 
                self.num_equations += 3
            elif joint.joint_type == JointType.FIXED: 
                self.num_equations += 6
                                    
        self.current_lambdas = np.zeros(self.num_equations)
        # --- Immediate Abort Flag ---
        self.cancel_flag = False

    def _reset_solver_profile(self):
        """Resets per-run timing and contact counters used for profiling."""
        self.solve_profile = {
            'rhs_calls': 0,
            'broadphase_time': 0.0,
            'narrowphase_time': 0.0,
            'active_contact_pairs_total': 0,
            'active_contact_pairs_peak': 0,
            'contact_points_total': 0,
            'region_intersections': 0,
            'analytical_queries': 0,
            'analytical_time': 0.0,
            'boolean_time': 0.0,
            'region_processing_time': 0.0,
            'ray_query_time': 0.0,
            'ray_queries': 0,
            'rays_total': 0,
            'ray_candidates_total': 0,
            'regions_measured': 0,
            'empty_intersections': 0,
            'rhs_with_active_pairs': 0,
            'rhs_with_contact_regions': 0,
            'pairs': {},
        }

    def _get_solver_profile(self):
        """Returns the active profiling dictionary, creating it on demand."""
        if not hasattr(self, 'solve_profile'):
            self._reset_solver_profile()
        return self.solve_profile

    def _log_solver_profile(self, total_solve_time, post_processing_time):
        """Prints and logs a compact summary of the latest solver profile."""
        profile = self._get_solver_profile()
        summary = (
            "Solver profile summary:\n"
            f"  Total solve time: {total_solve_time:.3f} s\n"
            f"  Total RHS call count: {profile['rhs_calls']}\n"
            f"  Broadphase time: {profile['broadphase_time']:.3f} s\n"
            f"  Narrow-phase time: {profile['narrowphase_time']:.3f} s\n"
            f"  Active contact pairs processed (total / peak per RHS): "
            f"{profile['active_contact_pairs_total']} / {profile['active_contact_pairs_peak']}\n"
            f"  Region intersection queries: {profile['region_intersections']}\n"
            f"  Analytical primitive queries: {profile['analytical_queries']} ({profile['analytical_time']:.3f} s)\n"
            f"  Total contact regions processed: {profile['contact_points_total']}\n"
            f"{self._format_contact_stages(profile)}\n"
            f"  Post-processing time: {post_processing_time:.3f} s"
        )
        steps = getattr(self, 'integration_step_profile', None)
        if steps is not None:
            rejected = steps['rejected_steps']
            rejected_label = str(rejected) if rejected is not None else 'unavailable for this SciPy method'
            summary += (
                f"\n  Accepted steps: {steps['accepted_steps']}; error-test rejections: {rejected_label}"
                f"; geometry retries: {steps['geometry_retries']}"
                f"; tunnel-guard retries: {steps.get('tunnel_guard_retries', 0)}\n"
                f"  Accepted step min/max: {steps['min_accepted_step']} / {steps['max_accepted_step']:.9g} s\n"
                f"  RHS initialization/step/dense-output/rollback: {steps['initialization_rhs_calls']} / "
                f"{steps['step_rhs_calls']} / {steps['dense_output_rhs_calls']} / {steps['rollback_rhs_calls']}\n"
                f"  RHS wall time: {steps['rhs_time']:.3f} s; error-rejected RHS: {steps['rejected_rhs_calls']}\n"
                f"  Dense output calls/unused: {steps['dense_output_calls']} / {steps['dense_output_unused']}"
                f"; wall time (includes its RHS): {steps['dense_output_time']:.3f} s\n"
                f"  Recovery cap active: {steps['recovery_cap_active_steps']} accepted steps, "
                f"{steps['recovery_cap_active_sim_time']:.9g} simulated s, "
                f"{steps['recovery_cap_active_wall_time']:.3f} wall s\n"
                f"  Recovery cap reached: {steps['recovery_cap_limited_steps']} accepted steps, "
                f"{steps['recovery_cap_limited_sim_time']:.9g} simulated s, "
                f"{steps['recovery_cap_limited_wall_time']:.3f} wall s, "
                f"{steps['recovery_cap_limited_rhs_calls']} RHS\n"
                f"  Final recovery cap: {steps['final_recovery_cap']}; "
                f"user-cap-limited steps: {steps['user_cap_limited_steps']}"
            )
        logging.info(summary)
        print(summary)

    @staticmethod
    def _format_contact_stages(profile):
        return (
            f"  Boolean intersection time: {profile['boolean_time']:.3f} s\n"
            f"  Region processing time (excluding rays): {profile['region_processing_time']:.3f} s\n"
            f"  Ray query time (including tree, candidates, hit intervals): {profile['ray_query_time']:.3f} s\n"
            f"  Empty intersections: {profile['empty_intersections']}; regions measured: {profile['regions_measured']}\n"
            f"  Ray batches/rays/candidates: {profile['ray_queries']} / {profile['rays_total']} / "
            f"{profile['ray_candidates_total']}\n"
            f"  RHS with AABB pairs/force regions: {profile['rhs_with_active_pairs']} / "
            f"{profile['rhs_with_contact_regions']}"
        )

    def _clear_postprocess_histories(self):
        """Clears derived telemetry histories until they are extracted explicitly."""
        self.lambda_history = None
        self.gear_lambda_history = None
        self.contact_history = None
        self.contact_cop_history = None
        self.motion_lambda_history = None
        self.diagnostics_ready = False

    def _extract_result_diagnostics(self, time_history):
        """Keep telemetry RHS work separate from the integration profile."""
        integration_profile = self._get_solver_profile()
        self._reset_solver_profile()
        started = perf_counter()
        try:
            return self._evaluate_result_diagnostics(time_history)
        finally:
            self.postprocess_profile = self.solve_profile
            self.solve_profile = integration_profile
            self.postprocess_wall_time = perf_counter() - started
            logging.info(
                "Post-processing profile: %.3f s; RHS: %d; narrow phase: %.3f s\n%s",
                self.postprocess_wall_time, self.postprocess_profile['rhs_calls'],
                self.postprocess_profile['narrowphase_time'],
                self._format_contact_stages(self.postprocess_profile))

    def _evaluate_result_diagnostics(self, time_history):
        """Evaluates recorded frames to populate joint, gear, motion, and contact histories."""
        actual_frames = len(self.simulation_history)

        active_motions = [
            m for m in self.motions_list
            if m.enabled and m.joint.enabled and m.joint.body_i.enabled and m.joint.body_j.enabled
        ]
        self.num_motion_eq = len(active_motions)
        for m in self.motions_list:
            m._unwrapped_q = 0.0
        for g in self.gear_pairs:
            g.last_lambda = 0.0

        self.lambda_history = np.zeros((actual_frames, self.num_equations))
        self.gear_lambda_history = np.zeros((actual_frames, self.num_gear_eq)) if hasattr(self, 'num_gear_eq') else np.zeros((actual_frames, 0))
        self.contact_history = np.zeros((actual_frames, len(self.contact_pairs), 4))
        self.contact_cop_history = np.full((actual_frames, len(self.contact_pairs), 3), np.nan)
        self.motion_lambda_history = np.zeros((actual_frames, self.num_motion_eq))

        print(f"Extracting Reaction Forces for {actual_frames} recorded frames...")

        post_processing_start = perf_counter()
        for i in range(actual_frames):
            t = time_history[i]
            Y_frame = self.simulation_history[i]

            try:
                self.evaluate_derivatives(t, Y_frame, exact_multipliers=True)
            except Exception:
                print(f"Post-processing stopped early at frame {i} due to math error.")
                self.simulation_history = self.simulation_history[:i]
                self.time_history = np.asarray(time_history[:i], dtype=float)
                self.lambda_history = self.lambda_history[:i]
                self.gear_lambda_history = self.gear_lambda_history[:i]
                self.contact_history = self.contact_history[:i]
                self.contact_cop_history = self.contact_cop_history[:i]
                self.motion_lambda_history = self.motion_lambda_history[:i]
                break

            self.lambda_history[i, :] = self.current_lambdas

            if hasattr(self, 'current_gear_lambdas'):
                self.gear_lambda_history[i, :] = self.current_gear_lambdas
            if hasattr(self, 'current_motion_lambdas'):
                self.motion_lambda_history[i, :] = self.current_motion_lambdas

            for idx, cp in enumerate(self.contact_pairs):
                f_tot = getattr(cp, 'current_F_total', 0.0)
                self.contact_history[i, idx, 0] = getattr(cp, 'current_F_spring', 0.0)
                self.contact_history[i, idx, 1] = getattr(cp, 'current_F_damp', 0.0)
                self.contact_history[i, idx, 2] = f_tot
                self.contact_history[i, idx, 3] = getattr(cp, 'current_F_friction', 0.0)
                cop_w = getattr(cp, 'current_cop_weighted', None)
                if f_tot > 1e-6 and cop_w is not None:
                    self.contact_cop_history[i, idx, :] = cop_w / f_tot

        self.diagnostics_ready = True
        return perf_counter() - post_processing_start

    def ensure_postprocessed(self, dt=None):
        """Builds derived telemetry histories on demand when CSV export or Telemetry needs them."""
        if getattr(self, 'simulation_history', None) is None:
            raise RuntimeError("No simulation history is available for post-processing.")

        # Spring rest length/angle, bushing reference pose and motion offsets are defined by the t=0 configuration,
        # not by the pose the bodies currently have (after playback, or when the results come from a project file).
        if not getattr(self, '_baselines_ready', False):
            self.unpack_state(self.simulation_history[0])
            if getattr(self, 'diagnostics_ready', False):
                self.initialize_springs()
                self.initialize_motions()
            else:
                self.prepare_runtime_evaluation_state()
            self._baselines_ready = True

        if getattr(self, 'diagnostics_ready', False):
            return 0.0

        if getattr(self, 'time_history', None) is not None:
            time_history = self.time_history
        elif dt is not None:
            time_history = np.arange(len(self.simulation_history), dtype=float) * dt
        else:
            raise RuntimeError("Time history is unavailable. Provide dt to extract telemetry on demand.")

        print("Preparing telemetry histories on demand...")
        elapsed = self._extract_result_diagnostics(time_history)
        logging.info(f"Deferred post-processing complete in {elapsed:.3f} s")
        return elapsed

    def _build_collision_cache(self, body, mode):
        """Builds the selected closed solid and its region-query cache once per solve."""
        import trimesh

        mesh_attr = f'collision_mesh_mode_{mode}'

        if getattr(body, 'is_plane', False):
            from unit_primitives import PrimitiveGenerator
            max_partner_mm = 1000.0
            for cp in self.contact_pairs:
                if not cp.enabled:
                    continue
                other = cp.body_j if cp.body_i is body else (cp.body_i if cp.body_j is body else None)
                if other is not None and getattr(other, 'local_aabb_half_extents', None) is not None:
                    ext_mm = 2.0 * float(np.linalg.norm(other.local_aabb_half_extents)) * 1000.0
                    if ext_mm > max_partner_mm:
                        max_partner_mm = ext_mm
            collision_mesh = PrimitiveGenerator.generate_plane_collision_slab(
                lateral_mm=max(10000.0, 10.0 * max_partner_mm),
                depth_mm=max(5000.0, 5.0 * max_partner_mm),
            )
        elif mode == 3:
            collision_mesh = body.raw_geom.convex_hull
        else:
            if mode == 1:
                clean_mesh = body.mesh.clean().subdivide(1, subfilter='linear')
            elif mode == 2:
                clean_mesh = body.mesh.clean().decimate(0.5)
            else:
                clean_mesh = body.mesh.clean()

            verts = np.array(clean_mesh.points)
            try:
                faces = clean_mesh.faces.reshape((-1, 4))[:, 1:4]
            except ValueError:
                faces = clean_mesh.faces.reshape((-1, 3))

            collision_mesh = trimesh.Trimesh(vertices=verts, faces=faces)

        geometry = RegionContactGeometry(collision_mesh, body.name)
        setattr(body, mesh_attr, collision_mesh)
        setattr(body, f'collision_regions_mode_{mode}', geometry)

    def _get_collision_cache(self, body, mode):
        attr = f'collision_regions_mode_{mode}'
        if not hasattr(body, attr):
            self._build_collision_cache(body, mode)
        return getattr(body, attr)

    def prepare_contact_collision_meshes(self):
        """Prebuilds collision caches for all enabled contact pairs before integration starts."""
        prepared = set()

        for cp in self.contact_pairs:
            if not cp.enabled or not cp.body_i.enabled or not cp.body_j.enabled:
                continue
            if getattr(cp, 'use_native_geometry', False) and supports_native_contact(cp.body_i, cp.body_j):
                continue

            mode = getattr(cp, 'mesh_mode', 0)
            for body in (cp.body_i, cp.body_j):
                key = (id(body), mode)
                if key in prepared:
                    continue
                self._build_collision_cache(body, mode)
                prepared.add(key)

    def prepare_runtime_evaluation_state(self):
        """Builds the derived arrays and caches that evaluate_derivatives expects."""
        self.prepare_static_numba_data()
        self.initialize_springs()
        self.initialize_motions()
        self.prepare_contact_collision_meshes()
        
    # ==========================================
    # --- PHASE 1: THE STATE MANAGER ---
    # ==========================================
    
    def pack_state(self):
        """ Gathers 3D object states into a single 1D solver array Y. """
        Y = np.zeros(self.N_total)
        pos_idx = 0
        vel_idx = self.N_pos
        
        for body in self.moving_bodies:
            # Translations (Global)
            Y[pos_idx : pos_idx+3] = body.cog
            
            # Rotations (Quaternions via SciPy [x, y, z, w])
            r = Rotation.from_matrix(body.principal_axes)
            Y[pos_idx+3 : pos_idx+7] = r.as_quat() 
            
            # Velocities (Global Linear, LOCAL Angular)
            Y[vel_idx : vel_idx+3] = body.velocity
            Y[vel_idx+3 : vel_idx+6] = body.angular_velocity # Treated as Local in Hybrid!
            
            pos_idx += 7
            vel_idx += 6
            
        return Y

    def unpack_state(self, Y):
        """ Pushes 1D array back into 3D objects, updating matrices instantly. """
        pos_idx = 0
        vel_idx = self.N_pos
        
        for body in self.moving_bodies:
            body.cog = Y[pos_idx : pos_idx+3]
            quat = Y[pos_idx+3 : pos_idx+7]
            
            # --- THE FIX: Protection against Numerical Explosions (NaNs or Zeros) ---
            if np.any(np.isnan(quat)) or np.any(np.isinf(quat)):
                print(f"CRITICAL WARNING: Numerical explosion detected on '{body.name}'.")
                quat = np.array([0.0, 0.0, 0.0, 1.0]) # Reset to identity
            
            # Normalize quaternion to prevent ballooning/distortion
            q_norm = np.linalg.norm(quat)
            if q_norm > 1e-12:
                quat = quat / q_norm
            else:
                quat = np.array([0.0, 0.0, 0.0, 1.0]) 
            
            r = Rotation.from_quat(quat)
            body.principal_axes = r.as_matrix()
            
            # Euler angles are UI/export helpers; quaternion + matrix remain authoritative.
            with warnings.catch_warnings():
                warnings.simplefilter("ignore", UserWarning)
                euler_xyz = r.as_euler('xyz', degrees=True)
            body.pos_angles = np.array([euler_xyz[2], euler_xyz[1], euler_xyz[0]])
            
            body.velocity = Y[vel_idx : vel_idx+3]
            body.angular_velocity = Y[vel_idx+3 : vel_idx+6]
            
            pos_idx += 7
            vel_idx += 6

    


    def prepare_static_numba_data(self):
        """ Gathers all static joint data ONCE before the solver loops start. """
        # --- Only include joints if BOTH bodies are currently enabled and at least one can move ---
        active_joints = [
            j for j in self.joints_list 
            if j.enabled and j.body_i.enabled and j.body_j.enabled
            and not (getattr(j.body_i, 'is_locked_in_space', j.body_i.is_ground)
                     and getattr(j.body_j, 'is_locked_in_space', j.body_j.is_ground))
        ]
        N_j = len(active_joints)
        
        self.num_equations = 0
        self.j_types = np.zeros(N_j, dtype=np.int32)
        self.b_idx_i = np.zeros(N_j, dtype=np.int32)
        self.b_idx_j = np.zeros(N_j, dtype=np.int32)
        
        self.j_pos_i, self.j_pos_j = np.zeros((N_j, 3)), np.zeros((N_j, 3))
        self.j_axis_i = np.zeros((N_j, 3))
        self.j_a_j, self.j_b_j = np.zeros((N_j, 3)), np.zeros((N_j, 3))
        
        # --- THE FIX: Add arrays for Body I ---
        self.j_a_i, self.j_b_i = np.zeros((N_j, 3)), np.zeros((N_j, 3))
        
        for k, joint in enumerate(active_joints):
            self.j_types[k] = joint.joint_type.value # 1=Fixed, 2=Spherical, etc.
            locked_i = getattr(joint.body_i, 'is_locked_in_space', joint.body_i.is_ground)
            locked_j = getattr(joint.body_j, 'is_locked_in_space', joint.body_j.is_ground)
            self.b_idx_i[k] = -1 if locked_i else self.body_index_map[joint.body_i.name]
            self.b_idx_j[k] = -1 if locked_j else self.body_index_map[joint.body_j.name]
            
            if locked_i and not joint.body_i.is_ground:
                A_i0 = joint.body_i.principal_axes
                self.j_pos_i[k] = joint.body_i.cog + A_i0 @ joint.local_pos_i
                self.j_axis_i[k] = A_i0 @ joint.local_axis_i
                self.j_a_i[k] = A_i0 @ joint.local_a_i
                self.j_b_i[k] = A_i0 @ joint.local_b_i
            else:
                self.j_pos_i[k] = joint.local_pos_i
                self.j_axis_i[k] = joint.local_axis_i
                self.j_a_i[k], self.j_b_i[k] = joint.local_a_i, joint.local_b_i

            if locked_j and not joint.body_j.is_ground:
                A_j0 = joint.body_j.principal_axes
                self.j_pos_j[k] = joint.body_j.cog + A_j0 @ joint.local_pos_j
                self.j_a_j[k] = A_j0 @ joint.local_a_j
                self.j_b_j[k] = A_j0 @ joint.local_b_j
            else:
                self.j_pos_j[k] = joint.local_pos_j
                self.j_a_j[k], self.j_b_j[k] = joint.local_a_j, joint.local_b_j
            
            if joint.joint_type == JointType.SPHERICAL: self.num_equations += 3
            elif joint.joint_type == JointType.REVOLUTE: self.num_equations += 5
            elif joint.joint_type == JointType.PRISMATIC: self.num_equations += 5
            elif joint.joint_type == JointType.CYLINDRICAL: self.num_equations += 4
            elif joint.joint_type == JointType.PLANAR: self.num_equations += 3
            elif joint.joint_type == JointType.FIXED: self.num_equations += 6

        # --- PREPARE GEAR COUPLERS ---
        active_gears = [g for g in self.gear_pairs if g.enabled and g.body_1.enabled and g.body_2.enabled]
        self.num_gear_eq = len(active_gears)
        
        self.g_b_idx_1 = np.zeros(self.num_gear_eq, dtype=np.int32)
        self.g_b_idx_2 = np.zeros(self.num_gear_eq, dtype=np.int32)
        self.g_b_idx_c = np.zeros(self.num_gear_eq, dtype=np.int32)
        self.g_n1_loc = np.zeros((self.num_gear_eq, 3))
        self.g_n2_loc = np.zeros((self.num_gear_eq, 3))
        
        for k, gear in enumerate(active_gears):
            gear.bind_kinematics() # Calculate Epicyclic Geometry at t=0
            
            self.g_b_idx_1[k] = self.body_index_map.get(gear.body_1.name, -1)
            self.g_b_idx_2[k] = self.body_index_map.get(gear.body_2.name, -1)
            self.g_b_idx_c[k] = self.body_index_map.get(gear.carrier.name, -1)
            
            self.g_n1_loc[k] = gear.n1_loc
            self.g_n2_loc[k] = gear.n2_loc

        # --- PREPARE MOTION EQUATION COUNT ---
        active_motions = [
            m for m in self.motions_list
            if m.enabled and m.joint.enabled and m.joint.body_i.enabled and m.joint.body_j.enabled
        ]
        self.num_motion_eq = len(active_motions)

    def pack_dynamic_states(self):
        """ Quickly dumps current states to flat arrays for Numba. """
        N_b = self.num_bodies
        pos, vel, ang = np.zeros((N_b, 3)), np.zeros((N_b, 3)), np.zeros((N_b, 3))
        rot = np.zeros((N_b, 3, 3))
        
        for i, body in enumerate(self.moving_bodies):
            pos[i], vel[i], ang[i] = body.cog, body.velocity, body.angular_velocity
            rot[i] = body.principal_axes
            
        return pos, rot, vel, ang

    # ==========================================
    # --- PHASE 2: HYBRID EVALUATOR ---
    # ==========================================
    
    def initialize_springs(self):
        """ Calculates the t=0 resting lengths and angles for all compliant elements. """
        for spring in self.springs_list:
            if not spring.enabled: continue

            # Get Global attachment points
            r_i_glob = spring.body_i.principal_axes @ spring.local_pos_i
            r_j_glob = spring.body_j.principal_axes @ spring.local_pos_j
            p_i = spring.body_i.cog + r_i_glob
            p_j = spring.body_j.cog + r_j_glob

            if hasattr(spring, 'initial_length'): # Compression Spring
                spring.initial_length = np.linalg.norm(p_j - p_i)

            elif hasattr(spring, 'initial_angle'): # Torsion Spring
                axis_glob = spring.body_i.principal_axes @ spring.local_axis_i
                ref_i_glob = spring.body_i.principal_axes @ spring.local_ref_i
                ref_j_glob = spring.body_j.principal_axes @ spring.local_ref_j

                # Project J's reference axis onto the plane perpendicular to the primary twist axis
                y_axis = np.cross(axis_glob, ref_i_glob)
                proj_j = ref_j_glob - np.dot(ref_j_glob, axis_glob) * axis_glob
                if np.linalg.norm(proj_j) > 1e-8: 
                    proj_j /= np.linalg.norm(proj_j)

                # Calculate resting angle using atan2
                cos_th = np.dot(ref_i_glob, proj_j)
                sin_th = np.dot(y_axis, proj_j)
                spring.initial_angle = np.arctan2(sin_th, cos_th)
             
            # --- Capture Bushing Baseline ---
            elif hasattr(spring, 'k_trans'): # Bushing
                spring.capture_baseline()
    
    def initialize_motions(self):
        """ Calculates the t=0 resting lengths and angles for kinematic and PD servo drivers. """
        for motion in self.motions_list:
            if not motion.enabled: continue
            
            joint = motion.joint
            A_i, A_j = joint.body_i.principal_axes, joint.body_j.principal_axes
            motion._unwrapped_q = 0.0
            
            if motion.trans_rot.value == 1: # Rotational
                v_glob_i = A_i @ joint.local_axis_i
                ref_i_glob = A_i @ joint.local_a_i
                ref_j_glob = A_j @ joint.local_a_j
                
                y_axis = np.cross(v_glob_i, ref_i_glob)
                proj_j = ref_j_glob - np.dot(ref_j_glob, v_glob_i) * v_glob_i
                if np.linalg.norm(proj_j) > 1e-8: proj_j /= np.linalg.norm(proj_j)
                
                cos_th = np.dot(ref_i_glob, proj_j)
                sin_th = np.dot(y_axis, proj_j)
                motion.initial_angle = np.arctan2(sin_th, cos_th)
                
            else: # Translational
                s_i_glob = A_i @ joint.local_pos_i
                s_j_glob = A_j @ joint.local_pos_j
                d = (joint.body_j.cog + s_j_glob) - (joint.body_i.cog + s_i_glob)
                v_glob_i = A_i @ joint.local_axis_i
                
                motion.initial_dist = np.dot(d, v_glob_i)

    def _measure_motion_joint_state(self, motion):
        """
        Measures current relative joint displacement `delta_q` (with continuous multi-turn
        unwrapping for rotational joints) and relative joint velocity `q_dot` in SI units.
        Returns `(delta_q, q_dot, v_glob_i, s_i_glob, s_j_glob, d_vec)`.
        """
        joint = motion.joint
        body_i, body_j = joint.body_i, joint.body_j
        A_i, A_j = body_i.principal_axes, body_j.principal_axes
        w_glob_i, w_glob_j = A_i @ body_i.angular_velocity, A_j @ body_j.angular_velocity
        v_glob_i = A_i @ joint.local_axis_i

        if motion.trans_rot.value == 1:  # Rotational (rad, rad/s)
            q_dot = float(np.dot(w_glob_j - w_glob_i, v_glob_i))
            ref_i_glob, ref_j_glob = A_i @ joint.local_a_i, A_j @ joint.local_a_j
            y_axis = np.cross(v_glob_i, ref_i_glob)
            proj_j = ref_j_glob - np.dot(ref_j_glob, v_glob_i) * v_glob_i
            nrm = np.linalg.norm(proj_j)
            if nrm > 1e-8:
                proj_j = proj_j / nrm
            theta_curr = float(np.arctan2(np.dot(y_axis, proj_j), np.dot(ref_i_glob, proj_j)))

            delta_raw = ((theta_curr - getattr(motion, 'initial_angle', 0.0) + np.pi) % (2.0 * np.pi)) - np.pi
            prev_u = float(getattr(motion, '_unwrapped_q', 0.0))
            turns = np.round((prev_u - delta_raw) / (2.0 * np.pi))
            delta_q = float(delta_raw + turns * (2.0 * np.pi))
            if abs(delta_q - prev_u) < 0.75 * np.pi:
                motion._unwrapped_q = delta_q
            return delta_q, q_dot, v_glob_i, None, None, None

        # Translational (m, m/s)
        s_i_glob, s_j_glob = A_i @ joint.local_pos_i, A_j @ joint.local_pos_j
        d_vec = (body_j.cog + s_j_glob) - (body_i.cog + s_i_glob)
        delta_q = float(np.dot(d_vec, v_glob_i) - getattr(motion, 'initial_dist', 0.0))
        d_dot = body_j.velocity + np.cross(w_glob_j, s_j_glob) - body_i.velocity - np.cross(w_glob_i, s_i_glob)
        v_dot_i = np.cross(w_glob_i, v_glob_i)
        q_dot = float(np.dot(d_dot, v_glob_i) + np.dot(d_vec, v_dot_i))
        return delta_q, q_dot, v_glob_i, s_i_glob, s_j_glob, d_vec
                    
    def build_mass_diagonal(self):
        """ Diagonal of the constant 6N x 6N Mass Matrix: [m, m, m, Jxx, Jyy, Jzz] per body (Evaluated ONCE). """
        M_diag = np.zeros(self.N_vel)
        
        for idx, body in enumerate(self.moving_bodies):
            row_start = idx * 6
            
            # 1. Translational Mass (Global)
            M_diag[row_start:row_start+3] = body.mass
            
            # 2. Rotational Inertia (Local - STRICTLY CONSTANT)
            M_diag[row_start+3:row_start+6] = body.principal_inertia
            
        return M_diag

    def build_force_vector(self, t):
        """ Assembles the 6N x 1 Force Vector (Global F, Local T) incl.Actuators """
        Q = np.zeros(self.N_vel)
        
        # 1. Apply Local Gyroscopic Forces
        for idx, body in enumerate(self.moving_bodies):
            w_loc = body.angular_velocity
            I_loc = np.diag(body.principal_inertia)
            
            # Local Gyroscopic Torque = -(w_loc x (I_loc * w_loc))
            gyro_torque = -np.cross(w_loc, I_loc @ w_loc)
            
            row_start = idx * 6
            Q[row_start+3 : row_start+6] = gyro_torque
            
        # 2. Apply Active Forces (Gravity, Thrusters, Motors, Actuators)
        for force in self.forces_list:
            # Skip if force, body, or gravity is disabled!
            if not force.enabled or force.parent_body.is_ground or not force.parent_body.enabled:
                continue
                
            body = force.parent_body    
            body_idx = self.body_index_map.get(body.name)
            if body_idx is None: continue
            row_start = body_idx * 6
            
            if force.is_gravity:
                # F = m * g
                actual_force = force.base_vector * body.mass
                Q[row_start : row_start+3] += actual_force
                
            elif force.force_type == ForceType.FORCE:
                F_global = force.get_global_vector(t)
                Q[row_start : row_start+3] += F_global
                
                r_loc = force.get_local_position() 
                F_loc = force.get_local_vector(t)   
                Q[row_start+3 : row_start+6] += np.cross(r_loc, F_loc)
                
            elif force.force_type == ForceType.TORQUE:
                T_loc = force.get_local_vector(t)
                Q[row_start+3 : row_start+6] += T_loc

            elif force.force_type == ForceType.E_MOTOR:
                # --- E-MOTOR: Rotational Speed Limit ---
                T_loc_max = force.get_local_vector(t)
                T_max = np.linalg.norm(T_loc_max)
                
                # Failsafe: Only apply curve if max speed is defined
                if T_max > 1e-6 and force.speed_max > 0.0:
                    axis_local = T_loc_max / T_max
                    
                    # 1. Project current angular velocity onto the motor axis
                    omega_current = np.dot(body.angular_velocity, axis_local)
                    
                    # 2. Calculate torque scaling: T = T_max * (1 - w / w_max)
                    scale = 1.0 - (omega_current / force.speed_max)
                    # --- Prevent regenerative braking if disabled ---
                    if not force.allow_braking:
                        scale = max(0.0, scale)
                    T_dynamic = T_loc_max * scale
                    
                    Q[row_start+3 : row_start+6] += T_dynamic
                else:
                    # Fallback to standard constant torque if speed_max is 0
                    Q[row_start+3 : row_start+6] += T_loc_max

            elif force.force_type == ForceType.ACTUATOR:
                # --- ACTUATOR: Linear Speed Limit ---
                F_global_max = force.get_global_vector(t)
                F_max = np.linalg.norm(F_global_max)
                
                if F_max > 1e-6 and force.speed_max > 0.0:
                    axis_global = F_global_max / F_max
                    
                    # 1. Calculate the global velocity of the exact point where the force is applied
                    r_glob = body.principal_axes @ force.get_local_position()
                    w_glob = body.principal_axes @ body.angular_velocity
                    
                    # (Assumes body.velocity stores the global linear velocity [vx, vy, vz])
                    v_point_glob = body.velocity + np.cross(w_glob, r_glob) 
                    
                    # 2. Project current velocity onto the actuator axis
                    v_current = np.dot(v_point_glob, axis_global)
                    
                    # 3. Calculate force scaling: F = F_max * (1 - v / v_max)
                    scale = 1.0 - (v_current / force.speed_max)
                    # --- Prevent active braking if disabled ---
                    if not force.allow_braking:
                        scale = max(0.0, scale)
                    F_dynamic_global = F_global_max * scale
                    
                    # Apply Translational Force
                    Q[row_start : row_start+3] += F_dynamic_global
                    
                    # Apply corresponding Local Torque for off-center actuators
                    F_dynamic_local = body.principal_axes.T @ F_dynamic_global
                    Q[row_start+3 : row_start+6] += np.cross(force.get_local_position(), F_dynamic_local)
                else:
                    # Fallback to standard constant force
                    Q[row_start : row_start+3] += F_global_max
                    Q[row_start+3 : row_start+6] += np.cross(force.get_local_position(), force.get_local_vector(t))
        
        # 3. Inject Bearing Forces (Radial & Axial Separations) from Gears!
        for gear in self.gear_pairs:
            if not gear.enabled or not gear.body_1.enabled or not gear.body_2.enabled: continue
                
            F_t = gear.last_lambda # Borrow previous time-step's Tangential Force
            if abs(F_t) < 1e-8: continue
            
            # Mathematical Derivation of Shaft Forces
            if gear.gear_type == GearType.BEVEL:
                # For Bevel Gears, the pressure angle thrust acts on a cone!
                # It decomposes into Radial and Axial loads based on the Pitch Angle (gamma).
                F_r = abs(F_t) * np.tan(gear.alpha) * np.cos(gear.gamma)
                F_a = abs(F_t) * np.tan(gear.alpha) * np.sin(gear.gamma)
            else:
                # For Spur/Helical/Internal Gears
                F_r = abs(F_t) * np.tan(gear.alpha) / np.cos(gear.beta)
                F_a = abs(F_t) * np.tan(gear.beta) * np.sign(F_t)
            
            A_c = gear.carrier.principal_axes if not gear.carrier.is_ground else np.eye(3)
            c_cog = gear.carrier.cog if not gear.carrier.is_ground else np.zeros(3)
            
            # Map tracking vectors back to global
            ur_glob = A_c @ gear.ur_loc
            za_glob = A_c @ gear.za_loc
            
            # --- Calculate the Orthogonal Tangential Vector ---
            ut_glob = np.cross(za_glob, ur_glob)
            
            # Apply Radial/Axial to Body 1, Reaction applies to Body 2
            F_active_1 = (-F_r * ur_glob) + (F_a * za_glob)
            F_active_2 = -F_active_1
            
            # --- Calculate Linear Tangential Push ---
            # --- Add the Minus Sign! (Matches Lagrangian Q - Phi^T*Lambda) ---
            F_t_linear_1 = -F_t * ut_glob
            F_t_linear_2 = -F_t_linear_1
            
            p_pitch_glob = c_cog + A_c @ gear.p_pitch_loc
            
            idx_1 = self.body_index_map.get(gear.body_1.name)
            idx_2 = self.body_index_map.get(gear.body_2.name)
            
            # --- Retrieve the Carrier index ---
            idx_c = self.body_index_map.get(gear.carrier.name) 
            
            # Add separation forces to the shafts. 
            if idx_1 is not None:
                r1 = p_pitch_glob - gear.body_1.cog
                # Add ALL linear forces (including Ft) to translation [0:3]
                Q[idx_1*6 : idx_1*6+3] += F_active_1 + F_t_linear_1
                # Add ONLY Fr and Fa to rotation [3:6]. (Ft torque is handled flawlessly by Phi_q Matrix!)
                Q[idx_1*6+3 : idx_1*6+6] += gear.body_1.principal_axes.T @ np.cross(r1, F_active_1)
            
            if idx_2 is not None:
                r2 = p_pitch_glob - gear.body_2.cog
                Q[idx_2*6 : idx_2*6+3] += F_active_2 + F_t_linear_2
                Q[idx_2*6+3 : idx_2*6+6] += gear.body_2.principal_axes.T @ np.cross(r2, F_active_2)
                
            # --- Cancel the fake double-torque on the Carrier! ---
            # F_t_linear_1 and 2 physically pull on the joints, which naturally creates a torque on the Carrier.
            # However, our matrix Phi_q ALSO applies this exact torque mathematically! 
            # We must subtract the manual linear couple from the Carrier to prevent double-torquing!
            if idx_c is not None:
                r_c1 = gear.body_1.cog - gear.carrier.cog
                r_c2 = gear.body_2.cog - gear.carrier.cog
                
                # Calculate the extraneous global moment generated by our manual linear forces
                M_extra_glob = np.cross(r_c1, F_t_linear_1) + np.cross(r_c2, F_t_linear_2)
                
                # Subtract it from the Carrier's local rotational torque
                Q[idx_c*6+3 : idx_c*6+6] -= gear.carrier.principal_axes.T @ M_extra_glob
        
        # 3. Apply Compliant Spring-Damper Forces
        # It calculates the dynamic Delta_L, projects the velocities using dot products
        # and mathematically pushes the two bodies apart or twists them together
        
        for spring in self.springs_list:
            if not spring.enabled or (spring.body_i.is_ground and spring.body_j.is_ground):
                continue

            # Safe index retrieval (Ground bodies have no row in Q)
            idx_i = self.body_index_map.get(spring.body_i.name)
            idx_j = self.body_index_map.get(spring.body_j.name)
            row_i = idx_i * 6 if idx_i is not None else None
            row_j = idx_j * 6 if idx_j is not None else None

            A_i, A_j = spring.body_i.principal_axes, spring.body_j.principal_axes
            w_i_glob = A_i @ spring.body_i.angular_velocity
            w_j_glob = A_j @ spring.body_j.angular_velocity
            
            r_i_glob = A_i @ spring.local_pos_i
            r_j_glob = A_j @ spring.local_pos_j
            p_i = spring.body_i.cog + r_i_glob
            p_j = spring.body_j.cog + r_j_glob

            if hasattr(spring, 'initial_length'): 
                # --- COMPRESSION SPRING MATH ---
                vec_ij = p_j - p_i
                L = np.linalg.norm(vec_ij)
                if L < 1e-8: continue
                u_ij = vec_ij / L

                # Calculate velocities at the exact attachment points
                v_i_glob = spring.body_i.velocity + np.cross(w_i_glob, r_i_glob)
                v_j_glob = spring.body_j.velocity + np.cross(w_j_glob, r_j_glob)

                # Project relative velocity onto the spring axis
                L_dot = np.dot(v_j_glob - v_i_glob, u_ij)
                delta_L = L - spring.initial_length

                if getattr(spring, 'is_nonlinear', False):
                    # Documented convention: F_spring = F_preload - F(x, v) (expansion-positive).
                    # F_mag here is the contraction-direction magnitude, i.e. F_mag = -F_spring.
                    F_mag = -spring.evaluate_nonlinear_force(delta_L, L_dot) - spring.preload
                else:
                    # F_mag = K*x + C*v - Preload
                    F_mag = (spring.stiffness * delta_L) + (spring.damping * L_dot) - spring.preload

                F_i_glob = F_mag * u_ij  # Force on I pulls towards J if stretched
                F_j_glob = -F_i_glob

                if row_i is not None:
                    Q[row_i : row_i+3] += F_i_glob
                    Q[row_i+3 : row_i+6] += A_i.T @ np.cross(r_i_glob, F_i_glob)
                if row_j is not None:
                    Q[row_j : row_j+3] += F_j_glob
                    Q[row_j+3 : row_j+6] += A_j.T @ np.cross(r_j_glob, F_j_glob)

            elif hasattr(spring, 'initial_angle'): 
                # --- TORSION SPRING MATH ---
                axis_glob = A_i @ spring.local_axis_i
                ref_i_glob = A_i @ spring.local_ref_i
                ref_j_glob = A_j @ spring.local_ref_j

                # Project relative angular velocity onto the twist axis
                theta_dot = np.dot(w_j_glob - w_i_glob, axis_glob)

                # Calculate current twist angle purely geometrically (Stateless & Safe!)
                y_axis = np.cross(axis_glob, ref_i_glob)
                proj_j = ref_j_glob - np.dot(ref_j_glob, axis_glob) * axis_glob
                if np.linalg.norm(proj_j) > 1e-8: proj_j /= np.linalg.norm(proj_j)

                cos_th = np.dot(ref_i_glob, proj_j)
                sin_th = np.dot(y_axis, proj_j)
                current_angle = np.arctan2(sin_th, cos_th)

                # Shortest path angular difference (Valid for twists within +/- 180 degrees)
                delta_theta = current_angle - spring.initial_angle
                if delta_theta > np.pi: delta_theta -= 2 * np.pi
                elif delta_theta < -np.pi: delta_theta += 2 * np.pi

                # Tau_mag = K*theta + C*w - Preload
                if getattr(spring, 'is_nonlinear', False):
                    # T_spring = T_preload - T(theta, omega); tau_mag is the opposite sign
                    tau_mag = -spring.evaluate_nonlinear_torque(delta_theta, theta_dot) - spring.preload
                else:
                    tau_mag = (spring.stiffness * delta_theta) + (spring.damping * theta_dot) - spring.preload

                T_i_glob = tau_mag * axis_glob
                T_j_glob = -T_i_glob

                if row_i is not None:
                    Q[row_i+3 : row_i+6] += A_i.T @ T_i_glob
                if row_j is not None:
                    Q[row_j+3 : row_j+6] += A_j.T @ T_j_glob
                    
            # --- Core Bushing Physics ---
            elif hasattr(spring, 'k_trans'): 
                load = spring.evaluate()
                if row_i is not None:
                    Q[row_i : row_i+3] += load.F_i
                    Q[row_i+3 : row_i+6] += load.M_i
                if row_j is not None:
                    Q[row_j : row_j+3] += load.F_j
                    Q[row_j+3 : row_j+6] += load.M_j

        # 4. Apply Compliant Joint PD Servo Actuators (& Mechanical Stroke End-Stops)
        for motion in self.motions_list:
            if (
                not motion.enabled
                or not getattr(motion, 'is_pd_servo', False)
                or not motion.joint.enabled
                or not motion.joint.body_i.enabled
                or not motion.joint.body_j.enabled
            ):
                continue

            joint = motion.joint
            if joint.body_i.is_ground and joint.body_j.is_ground:
                continue

            idx_i = self.body_index_map.get(joint.body_i.name)
            idx_j = self.body_index_map.get(joint.body_j.name)
            row_i = idx_i * 6 if idx_i is not None else None
            row_j = idx_j * 6 if idx_j is not None else None

            delta_q, q_dot, v_glob_i, s_i_glob, s_j_glob, d_vec = self._measure_motion_joint_state(motion)
            tau_motor, tau_stop, q_target = motion.evaluate_pd_servo(t, delta_q, q_dot)
            tau_total = tau_motor + tau_stop

            motion.last_servo_effort = tau_motor
            motion.last_stop_effort = tau_stop
            motion.last_actual_q = delta_q
            motion.last_actual_qd = q_dot
            motion.last_target_q = q_target

            A_i, A_j = joint.body_i.principal_axes, joint.body_j.principal_axes
            if motion.trans_rot.value == 1:  # Rotational torque along joint axis
                if row_i is not None:
                    Q[row_i+3 : row_i+6] -= tau_total * joint.local_axis_i
                if row_j is not None:
                    Q[row_j+3 : row_j+6] += tau_total * (A_j.T @ v_glob_i)
            else:  # Translational force along joint axis (exact virtual-work conjugate)
                if row_i is not None:
                    Q[row_i : row_i+3] -= tau_total * v_glob_i
                    Q[row_i+3 : row_i+6] += tau_total * (A_i.T @ np.cross(v_glob_i, d_vec + s_i_glob))
                if row_j is not None:
                    Q[row_j : row_j+3] += tau_total * v_glob_i
                    Q[row_j+3 : row_j+6] += tau_total * (A_j.T @ np.cross(s_j_glob, v_glob_i))
                    
        return Q

    def _apply_contact_manifold(self, cp, pen, tar, points_glob, normals_glob, depths, Q):
        """Applies one penetrator-target contact manifold directly into the generalized force vector."""
        if len(depths) == 0:
            return

        idx_pen = self.body_index_map.get(pen.name)
        idx_tar = self.body_index_map.get(tar.name)
        row_pen = idx_pen * 6 if idx_pen is not None else -1
        row_tar = idx_tar * 6 if idx_tar is not None else -1

        w_pen_glob = pen.principal_axes @ pen.angular_velocity
        w_tar_glob = tar.principal_axes @ tar.angular_velocity
        f_spring, f_damp, f_total, f_friction, cop_wx, cop_wy, cop_wz = apply_contact_manifold_numba(
            row_pen,
            row_tar,
            pen.cog,
            tar.cog,
            pen.velocity,
            tar.velocity,
            w_pen_glob,
            w_tar_glob,
            pen.principal_axes.T,
            tar.principal_axes.T,
            points_glob,
            normals_glob,
            depths,
            cp.stiffness,
            cp.exponent,
            cp.damping,
            getattr(cp, 'd_max_m', 0.0001),
            cp.friction_enabled,
            cp.mu,
            cp.slip_tolerance,
            Q,
        )

        cp.current_F_spring += f_spring
        cp.current_F_damp += f_damp
        cp.current_F_total += f_total
        cp.current_F_friction += f_friction
        cp.current_cop_weighted[0] += cop_wx
        cp.current_cop_weighted[1] += cop_wy
        cp.current_cop_weighted[2] += cop_wz

    def get_quaternion_derivative_local(self, w_loc, q):
        """ 
        Shabana's Local Formulation: dq/dt = 1/2 * G_bar^T * w_local 
        Expects SciPy Quaternions: [qx, qy, qz, qw].
        """
        qx, qy, qz, qw = q
        wx, wy, wz = w_loc
        
        # Extracted directly from quaternion multiplication rules
        dqx =  0.5 * ( qw*wx + qy*wz - qz*wy )
        dqy =  0.5 * ( qw*wy + qz*wx - qx*wz )
        dqz =  0.5 * ( qw*wz + qx*wy - qy*wx )
        dqw = -0.5 * ( qx*wx + qy*wy + qz*wz )
        
        return np.array([dqx, dqy, dqz, dqw])

    def evaluate_derivatives(self, t, Y, exact_multipliers=False):
        """ Calculates dY/dt = [ Position_Derivatives, Accelerations ] """
        
        # --- Instantly break the integration loop if the user clicked Abort! ---
        if getattr(self, 'cancel_flag', False):
            raise InterruptedError("Simulation manually aborted by the user.")

        profile = self._get_solver_profile()
        profile['rhs_calls'] += 1
        
        self.unpack_state(Y)
        
        # --- Zero out contact trackers for this sub-step ---
        for cp in self.contact_pairs:
            cp.current_F_spring = 0.0
            cp.current_F_damp = 0.0
            cp.current_F_total = 0.0
            cp.current_F_friction = 0.0
            cp.current_cop_weighted = np.zeros(3)

        if not hasattr(self, 'last_collision_print_time'):
            self.last_collision_print_time = -1.0 
            
        print_telemetry = (t - self.last_collision_print_time) >= 0.05

        broadphase_start = perf_counter()
        active_contacts = self.check_broadphase_collisions(t)
        profile['broadphase_time'] += perf_counter() - broadphase_start
        active_contact_count = len(active_contacts)
        profile['active_contact_pairs_total'] += active_contact_count
        profile['rhs_with_active_pairs'] += int(active_contact_count > 0)
        if active_contact_count > profile['active_contact_pairs_peak']:
            profile['active_contact_pairs_peak'] = active_contact_count
        
        Q = self.build_force_vector(t)

        # ==========================================
        # --- PHASE 3 - COMPLIANT CONTACT FORCES ---
        # ==========================================
        regions_before = profile['contact_points_total']
        for cp in active_contacts:
            # We pass the two bodies defined in the pair to the Narrow Phase
            manifold_i_j, manifold_j_i = self.evaluate_narrow_phase(cp)
            points_i_j, normals_i_j, depths_i_j = manifold_i_j
            points_j_i, normals_j_i, depths_j_i = manifold_j_i
            contact_point_count = len(depths_i_j) + len(depths_j_i)
            profile['contact_points_total'] += contact_point_count

            self._apply_contact_manifold(cp, cp.body_i, cp.body_j, points_i_j, normals_i_j, depths_i_j, Q)
            self._apply_contact_manifold(cp, cp.body_j, cp.body_i, points_j_i, normals_j_i, depths_j_i, Q)

            if contact_point_count > 0 and print_telemetry:
                max_depth = 0.0
                if len(depths_i_j) > 0:
                    max_depth = max(max_depth, float(np.max(depths_i_j)))
                if len(depths_j_i) > 0:
                    max_depth = max(max_depth, float(np.max(depths_j_i)))
                print(f"[{t:.3f}s] NARROW PHASE: {contact_point_count} regions between {cp.body_i.name} & {cp.body_j.name} (Max Depth: {max_depth * 1000.0:.2f} mm)")
                self.last_collision_print_time = t
        profile['rhs_with_contact_regions'] += int(profile['contact_points_total'] > regions_before)
        # ==========================================

        # ==========================================
        # --- PHASE 4 - KINEMATIC MOTIONS INJECTION ---
        # ==========================================
        # ==========================================
        # --- PREPARE EQUATION COUNTS ---
        # ==========================================
        active_motions = [
            m for m in self.motions_list
            if m.enabled and m.joint.enabled and m.joint.body_i.enabled and m.joint.body_j.enabled
        ]
        kinematic_motions = [m for m in active_motions if not getattr(m, 'is_pd_servo', False)]
        self.num_motion_eq = len(active_motions)
        num_kin_mot_eq = len(kinematic_motions)
        
        num_total_eq = self.num_equations + self.num_gear_eq + num_kin_mot_eq
        self.current_motion_lambdas = np.zeros(self.num_motion_eq)
        
        if num_total_eq > 0:
            pos, rot, vel, ang = self.pack_dynamic_states()
            
            # 1. Gather Standard Joints
            if self.num_equations > 0:
                Phi_q, gamma_star = assemble_jacobian_numba(
                    self.num_equations, self.N_vel, self.j_types, self.b_idx_i, self.b_idx_j,
                    pos, rot, vel, ang, self.j_pos_i, self.j_pos_j, self.j_axis_i, 
                    self.j_a_i, self.j_b_i, self.j_a_j, self.j_b_j, self.alpha, self.beta
                )
            else:
                Phi_q = np.zeros((0, self.N_vel))
                gamma_star = np.zeros(0)
                
            # 2. Gather Gear Couplers
            if self.num_gear_eq > 0:
                Phi_q_gears, gamma_star_gears = assemble_gear_jacobian_numba(
                    self.num_gear_eq, self.N_vel, self.g_b_idx_1, self.g_b_idx_2, self.g_b_idx_c,
                    self.g_n1_loc, self.g_n2_loc, rot, ang, self.alpha,
                    getattr(self, 'gear_baumgarte_enabled', True)
                )
                if self.num_equations > 0:
                    Phi_q = np.vstack((Phi_q, Phi_q_gears))
                    gamma_star = np.concatenate((gamma_star, gamma_star_gears))
                else:
                    Phi_q = Phi_q_gears
                    gamma_star = gamma_star_gears

            # ==========================================
            # 3. PHASE 4 - KINEMATIC MOTIONS INJECTION
            # ==========================================
            if num_kin_mot_eq > 0:
                Phi_q_mot = np.zeros((num_kin_mot_eq, self.N_vel))
                gamma_star_mot = np.zeros(num_kin_mot_eq)
                
                for k, motion in enumerate(kinematic_motions):
                    joint = motion.joint
                    f0, df, ddf = motion.get_kinematics(t)
                    
                    b_beta = self.beta if motion.motion_type.value == 0 else 0.0 
                    
                    idx_i = self.body_index_map.get(joint.body_i.name, -1)
                    idx_j = self.body_index_map.get(joint.body_j.name, -1)
                    
                    col_i, col_j = idx_i * 6 if idx_i >= 0 else -1, idx_j * 6 if idx_j >= 0 else -1
                    
                    A_i = joint.body_i.principal_axes
                    A_j = joint.body_j.principal_axes
                    w_i = joint.body_i.angular_velocity
                    w_j = joint.body_j.angular_velocity
                    v_i = joint.body_i.velocity
                    v_j = joint.body_j.velocity
                    
                    r_i = joint.body_i.cog
                    r_j = joint.body_j.cog
                    
                    w_glob_i, w_glob_j = A_i @ w_i, A_j @ w_j
                    v_glob_i = A_i @ joint.local_axis_i
                    
                    if motion.trans_rot.value == 1: # Rotational
                        if col_i >= 0: Phi_q_mot[k, col_i+3 : col_i+6] = -joint.local_axis_i
                        if col_j >= 0: Phi_q_mot[k, col_j+3 : col_j+6] = A_j.T @ v_glob_i
                            
                        w_rel = w_glob_j - w_glob_i
                        v_dot_i = np.cross(w_glob_i, v_glob_i)
                        
                        delta_q, phi_dot_kin, _, _, _, _ = self._measure_motion_joint_state(motion)
                        gamma_kin = -np.dot(w_rel, v_dot_i)
                        err_vel = phi_dot_kin - df
                        err_pos = delta_q - f0
                        
                        gamma_star_mot[k] = ddf + gamma_kin - (2.0 * self.alpha * err_vel) - ((b_beta**2) * err_pos)
                        
                    else: # Translational
                        s_i_glob, s_j_glob = A_i @ joint.local_pos_i, A_j @ joint.local_pos_j
                        d = (r_j + s_j_glob) - (r_i + s_i_glob)
                        
                        if col_i >= 0:
                            Phi_q_mot[k, col_i : col_i+3] = -v_glob_i
                            Phi_q_mot[k, col_i+3 : col_i+6] = A_i.T @ np.cross(v_glob_i, d + s_i_glob)
                        if col_j >= 0:
                            Phi_q_mot[k, col_j : col_j+3] = v_glob_i
                            Phi_q_mot[k, col_j+3 : col_j+6] = A_j.T @ np.cross(s_j_glob, v_glob_i)
                            
                        d_dot = v_j + np.cross(w_glob_j, s_j_glob) - v_i - np.cross(w_glob_i, s_i_glob)
                        v_dot_i = np.cross(w_glob_i, v_glob_i)
                        d_cent = np.cross(w_glob_j, np.cross(w_glob_j, s_j_glob)) - np.cross(w_glob_i, np.cross(w_glob_i, s_i_glob))
                        v_cent_i = np.cross(w_glob_i, v_dot_i)
                        
                        phi_dot_kin = np.dot(d_dot, v_glob_i) + np.dot(d, v_dot_i)
                        gamma_kin = -(np.dot(d_cent, v_glob_i) + 2.0 * np.dot(d_dot, v_dot_i) + np.dot(d, v_cent_i))
                        
                        err_vel = phi_dot_kin - df
                        err_pos = np.dot(d, v_glob_i) - getattr(motion, 'initial_dist', 0.0) - f0
                        
                        gamma_star_mot[k] = ddf + gamma_kin - (2.0 * self.alpha * err_vel) - ((b_beta**2) * err_pos)
                        
                # 4. Stack the Motion matrices onto the main KKT matrices
                if self.num_equations + self.num_gear_eq > 0:
                    Phi_q = np.vstack((Phi_q, Phi_q_mot))
                    gamma_star = np.concatenate((gamma_star, gamma_star_mot))
                else:
                    Phi_q = Phi_q_mot
                    gamma_star = gamma_star_mot

            # ==========================================
            # 5. SOLVE KKT SYSTEM
            # ==========================================
            need_exact_norm = bool(exact_multipliers or self.num_gear_eq > 0)
            try:
                lambdas = solve_kkt_system_numba(self.M_diag, Phi_q, Q, gamma_star, self.epsilon, need_exact_norm)
            except np.linalg.LinAlgError:
                Minv_Q = Q / self.M_diag
                Minv_PhiT = Phi_q.T * (1.0 / self.M_diag)[:, None]
                C_matrix = Phi_q @ Minv_PhiT
                RHS_lambda = Phi_q @ Minv_Q - gamma_star
                lambdas, _, _, _ = np.linalg.lstsq(C_matrix, RHS_lambda, rcond=None)

            # Store the standard joint forces (used heavily for CSV export)
            self.current_lambdas = lambdas[:self.num_equations] if self.num_equations > 0 else np.zeros(0)
            
            # Store the Gear forces for the NEXT active bearing load injection step
            if self.num_gear_eq > 0:
                # --- THE FIX: Add an upper boundary so it doesn't swallow the Motion forces! ---
                end_gear_idx = self.num_equations + self.num_gear_eq
                gear_lambdas = lambdas[self.num_equations : end_gear_idx]
                
                self.current_gear_lambdas = gear_lambdas
                active_gears = [g for g in self.gear_pairs if g.enabled and g.body_1.enabled and g.body_2.enabled]
                for k, gear in enumerate(active_gears):
                    gear.last_lambda = gear_lambdas[k]
            
            # --- Store Motion / PD Servo Actuator Efforts in exact `active_motions` order ---
            if self.num_motion_eq > 0:
                start_idx = self.num_equations + self.num_gear_eq
                kin_lambdas = lambdas[start_idx : start_idx + num_kin_mot_eq]
                k_kin = 0
                for m_idx, motion in enumerate(active_motions):
                    if getattr(motion, 'is_pd_servo', False):
                        self.current_motion_lambdas[m_idx] = getattr(motion, 'last_servo_effort', 0.0)
                    else:
                        self.current_motion_lambdas[m_idx] = kin_lambdas[k_kin]
                        k_kin += 1
            
            constraint_forces = Phi_q.T @ lambdas
            RHS_accel = Q - constraint_forces
            accelerations = RHS_accel / self.M_diag
            
        else:
            self.current_lambdas = np.zeros(0)
            self.current_gear_lambdas = np.zeros(0)
            if self.num_motion_eq > 0:
                for m_idx, motion in enumerate(active_motions):
                    self.current_motion_lambdas[m_idx] = getattr(motion, 'last_servo_effort', 0.0)
            accelerations = Q / self.M_diag
            
        if not np.all(np.isfinite(accelerations)):
            self._log_divergence_diagnostics(t, Q, accelerations)
            raise FloatingPointError(
                f"Numerical divergence (NaN/Inf acceleration) detected at t={t:.6f}s. "
                f"See debug_log.txt for a full per-body/contact/gear diagnostic dump."
            )
            
        dY = np.zeros(self.N_total)
        pos_idx, vel_idx, accel_idx = 0, self.N_pos, 0
        
        for body in self.moving_bodies:
            dY[pos_idx : pos_idx+3] = body.velocity
            dq = self.get_quaternion_derivative_local(body.angular_velocity, Y[pos_idx+3 : pos_idx+7])
            dY[pos_idx+3 : pos_idx+7] = dq
            dY[vel_idx : vel_idx+6] = accelerations[accel_idx : accel_idx+6]
            pos_idx += 7; vel_idx += 6; accel_idx += 6
            
        return dY
    
    def _log_divergence_diagnostics(self, t, Q, accelerations):
        """Dumps per-body/contact/gear state to debug_log.txt to trace the origin of a NaN/Inf blow-up."""
        header = f"=== DIVERGENCE DETECTED at t={t:.6f}s ==="
        logging.error(header)
        print(header)
        
        for i, body in enumerate(self.moving_bodies):
            row = i * 6
            a_lin, a_ang = accelerations[row:row+3], accelerations[row+3:row+6]
            flag = " <-- NON-FINITE" if not (np.all(np.isfinite(a_lin)) and np.all(np.isfinite(a_ang))) else ""
            msg = (f"  Body '{body.name}': v={body.velocity} |v|={np.linalg.norm(body.velocity):.3e} m/s | "
                   f"w={body.angular_velocity} |w|={np.linalg.norm(body.angular_velocity):.3e} rad/s | "
                   f"a_lin={a_lin} a_ang={a_ang} | Q_force={Q[row:row+3]} Q_torque={Q[row+3:row+6]}{flag}")
            logging.error(msg)
            print(msg)
            
        for cp in self.contact_pairs:
            if not cp.enabled or not cp.body_i.enabled or not cp.body_j.enabled:
                continue
            msg = (f"  Contact '{cp.name}' ({cp.body_i.name}-{cp.body_j.name}): "
                   f"F_spring={cp.current_F_spring:.3e} N | F_damp={cp.current_F_damp:.3e} N | "
                   f"F_total={cp.current_F_total:.3e} N | F_fric={cp.current_F_friction:.3e} N")
            logging.error(msg)
            print(msg)
            
        if hasattr(self, 'current_gear_lambdas') and len(self.current_gear_lambdas) > 0:
            active_gears = [g for g in self.gear_pairs if g.enabled and g.body_1.enabled and g.body_2.enabled]
            for k, gear in enumerate(active_gears):
                msg = f"  Gear '{gear.name}': reaction_force(F_t)={self.current_gear_lambdas[k]:.3e} N"
                logging.error(msg)
                print(msg)

    def run_simulation(self, t_end, dt, integrator=None, progress_callback=None, post_process=False):
        """ 
        Runs the mathematical simulation using the Strategy Pattern. 
        integrator: Defaults to CustomRK4 if None is provided.
        """
        if integrator is None:
            integrator = CustomRK4()

        self._reset_solver_profile()
        self.integration_step_profile = None
        self.postprocess_profile = None
        self.integration_wall_time = 0.0
        self.postprocess_wall_time = 0.0
        total_solve_start = perf_counter()
        post_processing_time = 0.0
            
        num_steps = int(t_end / dt)
        total_frames = num_steps + 1    
        
        # Define the exact time points we want data for
        t_eval = np.linspace(0.0, t_end, total_frames)
        t_span = (0.0, t_end)
        
        # 1. Grab initial state
        initial_Y = self.pack_state()
        
        msg = f"Starting Solver: {total_frames} frames up to {t_end}s using {integrator.__class__.__name__}..."
        print(msg)
        logging.info(msg)

        # --- Build the derived arrays/caches that evaluate_derivatives expects ---
        self.prepare_runtime_evaluation_state()
        self._baselines_ready = True
        
        # ==========================================
        # PHASE 1: THE INTEGRATION (CRUNCHING THE ODE)
        # ==========================================
        # This single line handles the entire timeline!
        # SciPy will adaptively shrink dt internally to resolve collisions/stiffness.
        try:
            integration_start = perf_counter()
            Y_history = integrator.solve(self.evaluate_derivatives, t_span, initial_Y, t_eval, progress_callback)
            self.integration_wall_time = perf_counter() - integration_start
            actual_frames = len(Y_history)
            self.simulation_history = np.array(Y_history, copy=True)
            self.time_history = np.array(t_eval[:actual_frames], copy=True)
            self._clear_postprocess_histories()

            if post_process:
                post_processing_time = self._extract_result_diagnostics(self.time_history)
                logging.info("Simulation Math & Post-Processing Complete.")
            else:
                logging.info("Simulation Math Complete. Post-processing deferred until telemetry/export is requested.")

            print("Simulation complete!") # "Simulation complete (or aborted gracefully)."
            return self.simulation_history
        finally:
            total_solve_time = perf_counter() - total_solve_start
            self.total_solve_time = total_solve_time
            self.integration_step_profile = getattr(integrator, 'step_profile', None)
            self._log_solver_profile(total_solve_time, post_processing_time)
    
    # ==========================================
    # --- PHASE 4: POST-PROCESSING ---
    # ==========================================
    
    def export_csv(self, filepath, dt):
        """ Exports the entire simulation history to a human-readable CSV. """
        logging.info(f"Starting CSV Export to {filepath}...")
        self.ensure_postprocessed(dt)
        
        # 1. Build the Header Row dynamically
        headers = ["Time (s)"]
        for body in self.moving_bodies:
            name = body.name
            headers.extend([
                f"{name}_X (m)", f"{name}_Y (m)", f"{name}_Z (m)", 
                f"{name}_Yaw (deg)", f"{name}_Pitch (deg)", f"{name}_Roll (deg)",
                f"{name}_Vx (m/s)", f"{name}_Vy (m/s)", f"{name}_Vz (m/s)", 
                f"{name}_Wx_loc (rad/s)", f"{name}_Wy_loc (rad/s)", f"{name}_Wz_loc (rad/s)",
                f"{name}_Wx_glob (rad/s)", f"{name}_Wy_glob (rad/s)", f"{name}_Wz_glob (rad/s)",
                f"{name}_KE_Trans (J)", f"{name}_KE_Rot (J)", f"{name}_KE_Total (J)",
                f"{name}_PE (J)", f"{name}_Energy_Total (J)"
            ])
            
        # --- Export Headers for Forces & Actuators ---
        for force in self.forces_list:
            if (not force.enabled
                    or force.parent_body.is_ground
                    or getattr(force.parent_body, 'is_static', False)
                    or not force.parent_body.enabled):
                continue
            name = force.name
            if getattr(force, 'is_gravity', False):
                headers.extend([f"{name}_Fx (N, Glob)", f"{name}_Fy (N, Glob)", f"{name}_Fz (N, Glob)"])
            elif force.force_type in (ForceType.FORCE, ForceType.ACTUATOR):
                headers.extend([
                    f"{name}_Fx (N, Loc)", f"{name}_Fy (N, Loc)", f"{name}_Fz (N, Loc)",
                    f"{name}_Fx (N, Glob)", f"{name}_Fy (N, Glob)", f"{name}_Fz (N, Glob)"
                ])
            elif force.force_type in (ForceType.TORQUE, ForceType.E_MOTOR):
                headers.extend([
                    f"{name}_Tx (Nm, Loc)", f"{name}_Ty (Nm, Loc)", f"{name}_Tz (Nm, Loc)",
                    f"{name}_Tx (Nm, Glob)", f"{name}_Ty (Nm, Glob)", f"{name}_Tz (Nm, Glob)"
                ])
                
        # --- Export Headers for Springs & Bushings ---
        for spring in self.springs_list:
            # 1. STRICT GHOST CHECK: Ensure the object is actively enabled
            if not getattr(spring, 'enabled', True):
                continue
                
            # 2. Ensure it isn't attached to missing or disabled bodies
            if not getattr(spring.body_i, 'enabled', True) or not getattr(spring.body_j, 'enabled', True):
                continue
                
            if spring.body_i.is_ground and spring.body_j.is_ground:
                continue
                
            name = spring.name
            if hasattr(spring, 'initial_length'): # Compression Spring
                if getattr(spring, 'is_nonlinear', False):
                    # Elastic/Damping split is meaningless for a user-defined F(x, v) characteristic
                    headers.extend([
                        f"{name}_Def_dx (m)", f"{name}_Vel_v (m/s)", f"{name}_F_result (N)"
                    ])
                else:
                    headers.extend([
                        f"{name}_Def_dx (m)", f"{name}_Vel_v (m/s)", 
                        f"{name}_F_def_kx (N)", f"{name}_F_damp_cv (N)", f"{name}_F_result (N)"
                    ])
            elif hasattr(spring, 'initial_angle'): # Torsion Spring
                if getattr(spring, 'is_nonlinear', False):
                    headers.extend([
                        f"{name}_Def_dTh (rad)", f"{name}_Vel_w (rad/s)", f"{name}_T_result (Nm)"
                    ])
                else:
                    headers.extend([
                        f"{name}_Def_dTh (rad)", f"{name}_Vel_w (rad/s)", 
                        f"{name}_T_def_kTh (Nm)", f"{name}_T_damp_cw (Nm)", f"{name}_T_result (Nm)"
                    ])
            elif hasattr(spring, 'k_trans'): # Bushing
                headers.extend([
                    f"{name}_dx (m)", f"{name}_dy (m)", f"{name}_dz (m)",
                    f"{name}_dRx (rad)", f"{name}_dRy (rad)", f"{name}_dRz (rad)",
                    f"{name}_Fx (N)", f"{name}_Fy (N)", f"{name}_Fz (N)",
                    f"{name}_Tx (Nm)", f"{name}_Ty (Nm)", f"{name}_Tz (Nm)"
                ])

        # Add Reaction Force Headers (Joints)
        if self.num_equations > 0:
            for joint in self.joints_list:
                if not joint.enabled: continue
                name = joint.name
                if joint.joint_type == JointType.SPHERICAL:
                    headers.extend([f"{name}_Fx (N, Global)", f"{name}_Fy (N, Global)", f"{name}_Fz (N, Global)"])
                elif joint.joint_type in (JointType.REVOLUTE, JointType.PRISMATIC, JointType.CYLINDRICAL, JointType.PLANAR, JointType.FIXED): 
                    headers.extend([
                        f"{name}_Fx (N, Global)", f"{name}_Fy (N, Global)", f"{name}_Fz (N, Global)",
                        f"{name}_Tx (Nm, Global)", f"{name}_Ty (Nm, Global)", f"{name}_Tz (Nm, Global)" 
                    ])
        
        # --- Export Headers for Gear Constraints! ---
        for gear in self.gear_pairs:
            if not gear.enabled or not gear.body_1.enabled or not gear.body_2.enabled: continue
            name = gear.name
            headers.extend([f"{name}_Ft_tangential (N)", f"{name}_Fr_radial (N)", f"{name}_Fa_axial (N)", f"{name}_Fc_contact (N)"])
               
        # --- Contact Pair Headers ---
        for cp in self.contact_pairs:
            headers.extend([
                f"{cp.name}_F_elastic (N)",
                f"{cp.name}_F_damping (N)",
                f"{cp.name}_F_total (N)",
                f"{cp.name}_F_friction (N)"
            ])
        
        # --- Export Headers for Kinematic Motions ---
        for motion in self.motions_list:
            if not motion.enabled or not motion.joint.enabled: continue
            unit = "N" if motion.trans_rot.value == 0 else "Nm"
            headers.append(f"{motion.name}_Actuator_Effort ({unit})")
                        
        def fmt(val):
            return f"{val:.6f}".replace('.', ',')
            
        # 2. Open and Write to File
        try:
            with open(filepath, mode='w', newline='') as file:
                writer = csv.writer(file, delimiter=';') 
                writer.writerow(headers)
                
                total_frames = len(self.simulation_history)
                for i in range(total_frames):
                    t = i * dt 
                    row_data = [fmt(t)]
                    
                    self.unpack_state(self.simulation_history[i])
                    
                    # A. Record Body States
                    for body in self.moving_bodies:
                        v = body.velocity
                        ke_trans = 0.5 * body.mass * np.dot(v, v)
                        
                        w_loc = body.angular_velocity
                        w_glob = body.principal_axes @ w_loc
                        
                        I_loc = body.principal_inertia 
                        ke_rot = 0.5 * np.dot(w_loc, I_loc * w_loc)
                        ke_total = ke_trans + ke_rot
                        
                        g_vector = np.array([0.0, 0.0, 0.0])
                        for force in self.forces_list:
                            if force.parent_body.name == body.name and getattr(force, 'is_gravity', False):
                                # --- THE FIX: Check if gravity is actually enabled before using it! ---
                                if force.enabled:
                                    g_vector = force.base_vector
                                break
                                
                        pe = -body.mass * np.dot(g_vector, body.cog)
                        total_energy = ke_total + pe
                        
                        row_data.extend([
                            fmt(body.cog[0]), fmt(body.cog[1]), fmt(body.cog[2]),
                            fmt(body.pos_angles[0]), fmt(body.pos_angles[1]), fmt(body.pos_angles[2]),
                            fmt(v[0]), fmt(v[1]), fmt(v[2]),
                            fmt(w_loc[0]), fmt(w_loc[1]), fmt(w_loc[2]),
                            fmt(w_glob[0]), fmt(w_glob[1]), fmt(w_glob[2]),
                            fmt(ke_trans), fmt(ke_rot), fmt(ke_total), fmt(pe), fmt(total_energy)
                        ])
                        (not force.enabled
                                or force.parent_body.is_ground
                                or getattr(force.parent_body, 'is_static', False)
                                or not force.parent_body.enabled)
                    # B. --- Record Applied Forces & Actuators ---
                    for force in self.forces_list:
                        if not force.enabled or force.parent_body.is_ground or not force.parent_body.enabled:
                            continue
                            
                        body = force.parent_body
                        if getattr(force, 'is_gravity', False):
                            F_glob = force.base_vector * body.mass
                            row_data.extend([fmt(F_glob[0]), fmt(F_glob[1]), fmt(F_glob[2])])
                            
                        elif force.force_type == ForceType.FORCE:
                            F_glob = force.get_global_vector(t)
                            F_loc = force.get_local_vector(t)
                            row_data.extend([fmt(F_loc[0]), fmt(F_loc[1]), fmt(F_loc[2]), fmt(F_glob[0]), fmt(F_glob[1]), fmt(F_glob[2])])
                            
                        elif force.force_type == ForceType.TORQUE:
                            T_glob = force.get_global_vector(t)
                            T_loc = force.get_local_vector(t)
                            row_data.extend([fmt(T_loc[0]), fmt(T_loc[1]), fmt(T_loc[2]), fmt(T_glob[0]), fmt(T_glob[1]), fmt(T_glob[2])])
                            
                        elif force.force_type == ForceType.ACTUATOR:
                            F_glob_max = force.get_global_vector(t)
                            F_max = np.linalg.norm(F_glob_max)
                            scale = 1.0
                            if F_max > 1e-6 and force.speed_max > 0.0:
                                axis_global = F_glob_max / F_max
                                r_glob = body.principal_axes @ force.get_local_position()
                                w_glob = body.principal_axes @ body.angular_velocity
                                v_point_glob = body.velocity + np.cross(w_glob, r_glob) 
                                v_current = np.dot(v_point_glob, axis_global)
                                scale = 1.0 - (v_current / force.speed_max)
                                if not force.allow_braking: scale = max(0.0, scale)
                                
                            F_glob = F_glob_max * scale
                            F_loc = body.principal_axes.T @ F_glob
                            row_data.extend([fmt(F_loc[0]), fmt(F_loc[1]), fmt(F_loc[2]), fmt(F_glob[0]), fmt(F_glob[1]), fmt(F_glob[2])])
                            
                        elif force.force_type == ForceType.E_MOTOR:
                            T_loc_max = force.get_local_vector(t)
                            T_max = np.linalg.norm(T_loc_max)
                            scale = 1.0
                            if T_max > 1e-6 and force.speed_max > 0.0:
                                axis_local = T_loc_max / T_max
                                omega_current = np.dot(body.angular_velocity, axis_local)
                                scale = 1.0 - (omega_current / force.speed_max)
                                if not force.allow_braking: scale = max(0.0, scale)
                                
                            T_loc = T_loc_max * scale
                            T_glob = body.principal_axes @ T_loc
                            row_data.extend([fmt(T_loc[0]), fmt(T_loc[1]), fmt(T_loc[2]), fmt(T_glob[0]), fmt(T_glob[1]), fmt(T_glob[2])])

                    # C. --- Record Compliant Springs ---
                    for spring in self.springs_list:
                        # STRICT GHOST CHECK: Ensure the object is actively enabled
                        if not getattr(spring, 'enabled', True):
                            continue
                            
                        # Ensure it isn't attached to missing or disabled bodies
                        if not getattr(spring.body_i, 'enabled', True) or not getattr(spring.body_j, 'enabled', True):
                            continue
                            
                        if spring.body_i.is_ground and spring.body_j.is_ground:
                            continue
                            
                        A_i, A_j = spring.body_i.principal_axes, spring.body_j.principal_axes
                        w_i_glob = A_i @ spring.body_i.angular_velocity
                        w_j_glob = A_j @ spring.body_j.angular_velocity
                        r_i_glob = A_i @ spring.local_pos_i
                        r_j_glob = A_j @ spring.local_pos_j
                        p_i = spring.body_i.cog + r_i_glob
                        p_j = spring.body_j.cog + r_j_glob
                        
                        if hasattr(spring, 'initial_length'): 
                            is_nonlinear = getattr(spring, 'is_nonlinear', False)
                            vec_ij = p_j - p_i
                            L = np.linalg.norm(vec_ij)
                            if L < 1e-8:
                                row_data.extend([fmt(0.0)] * (3 if is_nonlinear else 5))
                                continue
                                
                            u_ij = vec_ij / L
                            v_i_glob = spring.body_i.velocity + np.cross(w_i_glob, r_i_glob)
                            v_j_glob = spring.body_j.velocity + np.cross(w_j_glob, r_j_glob)
                            
                            L_dot = np.dot(v_j_glob - v_i_glob, u_ij)
                            delta_L = L - spring.initial_length
                            
                            if is_nonlinear:
                                F_res = -spring.evaluate_nonlinear_force(delta_L, L_dot) - spring.preload
                                # Elastic/Damping split is meaningless for a user-defined F(x, v) characteristic
                                row_data.extend([fmt(delta_L), fmt(L_dot), fmt(F_res)])
                            else:
                                F_def = spring.stiffness * delta_L
                                F_damp = spring.damping * L_dot
                                F_res = F_def + F_damp - spring.preload
                                # Log Kinematics + Forces (Global vectors removed!)
                                row_data.extend([
                                    fmt(delta_L), fmt(L_dot),
                                    fmt(F_def), fmt(F_damp), fmt(F_res)
                                ])
                            
                        elif hasattr(spring, 'initial_angle'): 
                            axis_glob = A_i @ spring.local_axis_i
                            ref_i_glob = A_i @ spring.local_ref_i
                            ref_j_glob = A_j @ spring.local_ref_j
                            
                            theta_dot = np.dot(w_j_glob - w_i_glob, axis_glob)
                            
                            y_axis = np.cross(axis_glob, ref_i_glob)
                            proj_j = ref_j_glob - np.dot(ref_j_glob, axis_glob) * axis_glob
                            if np.linalg.norm(proj_j) > 1e-8: proj_j /= np.linalg.norm(proj_j)
                            
                            cos_th = np.dot(ref_i_glob, proj_j)
                            sin_th = np.dot(y_axis, proj_j)
                            current_angle = np.arctan2(sin_th, cos_th)
                            
                            delta_theta = current_angle - spring.initial_angle
                            if delta_theta > np.pi: delta_theta -= 2 * np.pi
                            elif delta_theta < -np.pi: delta_theta += 2 * np.pi
                            
                            if getattr(spring, 'is_nonlinear', False):
                                T_res = -spring.evaluate_nonlinear_torque(delta_theta, theta_dot) - spring.preload
                                # Elastic/Damping split is meaningless for a user-defined T(theta, omega)
                                row_data.extend([fmt(delta_theta), fmt(theta_dot), fmt(T_res)])
                            else:
                                T_def = spring.stiffness * delta_theta
                                T_damp = spring.damping * theta_dot
                                T_res = T_def + T_damp - spring.preload
                                
                                # Log Kinematics + Torques (Global vectors removed!)
                                row_data.extend([
                                    fmt(delta_theta), fmt(theta_dot),
                                    fmt(T_def), fmt(T_damp), fmt(T_res)
                                ])
                            
                        # --- Bushing CSV Telemetry (same evaluation as the solver) ---
                        elif hasattr(spring, 'k_trans'): 
                            st = spring.evaluate()
                            row_data.extend([
                                fmt(st.u[0]), fmt(st.u[1]), fmt(st.u[2]),
                                fmt(st.phi[0]), fmt(st.phi[1]), fmt(st.phi[2]),
                                fmt(st.F_loc[0]), fmt(st.F_loc[1]), fmt(st.F_loc[2]),
                                fmt(st.T_loc[0]), fmt(st.T_loc[1]), fmt(st.T_loc[2])
                            ]) 

                    # D. Add the Reaction Forces (Joint Lambdas)    
                    if self.num_equations > 0:
                        lambdas = self.lambda_history[i]
                        idx = 0
                        for joint in self.joints_list:
                            if not joint.enabled: continue
                            if joint.joint_type == JointType.SPHERICAL:
                                row_data.extend([fmt(lambdas[idx]), fmt(lambdas[idx+1]), fmt(lambdas[idx+2])])
                                idx += 3
                            elif joint.joint_type == JointType.REVOLUTE: 
                                A_i, A_j = joint.body_i.principal_axes, joint.body_j.principal_axes
                                v_glob_i = A_i @ joint.local_axis_i
                                a_glob_j = A_j @ joint.local_a_j
                                b_glob_j = A_j @ joint.local_b_j
                                T_glob = lambdas[idx+3] * np.cross(v_glob_i, a_glob_j) + lambdas[idx+4] * np.cross(v_glob_i, b_glob_j)
                                row_data.extend([
                                    fmt(lambdas[idx]), fmt(lambdas[idx+1]), fmt(lambdas[idx+2]),
                                    fmt(T_glob[0]), fmt(T_glob[1]), fmt(T_glob[2]) 
                                ])
                                idx += 5    
                            elif joint.joint_type == JointType.PRISMATIC: 
                                A_i = joint.body_i.principal_axes
                                A_j = joint.body_j.principal_axes
                                
                                # --- THE FIX: Use the exact 1-RF axes! ---
                                v_loc_i = joint.local_axis_i
                                a_loc_i = getattr(joint, 'local_a_i', np.array([1.0, 0.0, 0.0]))
                                b_loc_i = getattr(joint, 'local_b_i', np.array([0.0, 1.0, 0.0]))
                                
                                # Rotate all vectors to Global Frame
                                v_glob_i = A_i @ v_loc_i
                                a_glob_i = A_i @ a_loc_i
                                b_glob_i = A_i @ b_loc_i
                                
                                a_glob_j = A_j @ joint.local_a_j
                                b_glob_j = A_j @ joint.local_b_j
                                
                                s_i_glob = A_i @ joint.local_pos_i
                                s_j_glob = A_j @ joint.local_pos_j
                                d = (joint.body_j.cog + s_j_glob) - (joint.body_i.cog + s_i_glob)
                                
                                F_body_i = -lambdas[idx+3] * a_glob_i - lambdas[idx+4] * b_glob_i
                                T_pure_i = lambdas[idx+0] * np.cross(v_glob_i, a_glob_j) + \
                                           lambdas[idx+1] * np.cross(v_glob_i, b_glob_j) + \
                                           lambdas[idx+2] * np.cross(a_glob_i, b_glob_j)
                                
                                F_glob = -F_body_i
                                T_glob = T_pure_i + np.cross(d, F_body_i)
                                
                                row_data.extend([
                                    fmt(F_glob[0]), fmt(F_glob[1]), fmt(F_glob[2]),
                                    fmt(T_glob[0]), fmt(T_glob[1]), fmt(T_glob[2]) 
                                ])
                                idx += 5

                            elif joint.joint_type == JointType.CYLINDRICAL:
                                A_i = joint.body_i.principal_axes
                                A_j = joint.body_j.principal_axes
                                
                                # --- THE FIX: Use the exact 1-RF axes! ---
                                v_loc_i = joint.local_axis_i
                                a_loc_i = getattr(joint, 'local_a_i', np.array([1.0, 0.0, 0.0]))
                                b_loc_i = getattr(joint, 'local_b_i', np.array([0.0, 1.0, 0.0]))
                                
                                v_glob_i = A_i @ v_loc_i
                                a_glob_i = A_i @ a_loc_i
                                b_glob_i = A_i @ b_loc_i
                                
                                a_glob_j = A_j @ joint.local_a_j
                                b_glob_j = A_j @ joint.local_b_j
                                
                                s_i_glob = A_i @ joint.local_pos_i
                                s_j_glob = A_j @ joint.local_pos_j
                                d = (joint.body_j.cog + s_j_glob) - (joint.body_i.cog + s_i_glob)
                                
                                F_body_i = -lambdas[idx+2] * a_glob_i - lambdas[idx+3] * b_glob_i
                                T_pure_i = lambdas[idx+0] * np.cross(v_glob_i, a_glob_j) + \
                                           lambdas[idx+1] * np.cross(v_glob_i, b_glob_j)
                                
                                F_glob = -F_body_i
                                T_glob = T_pure_i + np.cross(d, F_body_i)
                                
                                row_data.extend([
                                    fmt(F_glob[0]), fmt(F_glob[1]), fmt(F_glob[2]),
                                    fmt(T_glob[0]), fmt(T_glob[1]), fmt(T_glob[2]) 
                                ])
                                idx += 4

                            elif joint.joint_type == JointType.PLANAR:
                                # (Leave Planar as it was, it already uses v_glob_i correctly)
                                A_i = joint.body_i.principal_axes
                                A_j = joint.body_j.principal_axes
                                
                                v_glob_i = A_i @ joint.local_axis_i
                                a_glob_j = A_j @ joint.local_a_j
                                b_glob_j = A_j @ joint.local_b_j
                                
                                s_i_glob = A_i @ joint.local_pos_i
                                s_j_glob = A_j @ joint.local_pos_j
                                d = (joint.body_j.cog + s_j_glob) - (joint.body_i.cog + s_i_glob)
                                
                                F_body_i = -lambdas[idx+2] * v_glob_i
                                T_pure_i = lambdas[idx+0] * np.cross(v_glob_i, a_glob_j) + \
                                           lambdas[idx+1] * np.cross(v_glob_i, b_glob_j)
                                
                                F_glob = -F_body_i
                                T_glob = T_pure_i + np.cross(d, F_body_i)
                                
                                row_data.extend([
                                    fmt(F_glob[0]), fmt(F_glob[1]), fmt(F_glob[2]),
                                    fmt(T_glob[0]), fmt(T_glob[1]), fmt(T_glob[2]) 
                                ])
                                idx += 3

                            elif joint.joint_type == JointType.FIXED:
                                A_i = joint.body_i.principal_axes
                                A_j = joint.body_j.principal_axes
                                
                                # --- THE FIX: Use the exact 1-RF axes! ---
                                v_loc_i = joint.local_axis_i
                                a_loc_i = getattr(joint, 'local_a_i', np.array([1.0, 0.0, 0.0]))
                                
                                v_glob_i = A_i @ v_loc_i
                                a_glob_i = A_i @ a_loc_i
                                
                                a_glob_j = A_j @ joint.local_a_j
                                b_glob_j = A_j @ joint.local_b_j
                                
                                F_glob = np.array([lambdas[idx+0], lambdas[idx+1], lambdas[idx+2]])
                                T_glob = lambdas[idx+3] * np.cross(v_glob_i, a_glob_j) + \
                                         lambdas[idx+4] * np.cross(v_glob_i, b_glob_j) + \
                                         lambdas[idx+5] * np.cross(a_glob_i, b_glob_j)
                                         
                                row_data.extend([
                                    fmt(F_glob[0]), fmt(F_glob[1]), fmt(F_glob[2]),
                                    fmt(T_glob[0]), fmt(T_glob[1]), fmt(T_glob[2]) 
                                ])
                                idx += 6
                    
                    # F. --- Record Kinematic Motion Actuator Effort ---
                    if hasattr(self, 'motion_lambda_history') and self.motion_lambda_history is not None and self.motion_lambda_history.shape[1] > 0:
                        mot_lambdas = self.motion_lambda_history[i]
                        m_idx = 0
                        for motion in self.motions_list:
                            if not motion.enabled or not motion.joint.enabled or not motion.joint.body_i.enabled or not motion.joint.body_j.enabled: continue
                            row_data.append(fmt(mot_lambdas[m_idx]))
                            m_idx += 1
                    
                    # --- Export Telemetry for Gear Constraints ---
                    if hasattr(self, 'gear_lambda_history'):
                        gear_lambdas = self.gear_lambda_history[i]
                        g_idx = 0
                        for gear in self.gear_pairs:
                            if not gear.enabled or not gear.body_1.enabled or not gear.body_2.enabled: continue
                            F_t = gear_lambdas[g_idx]
                            
                            # Safely handle Bevel vs Standard
                            if gear.gear_type == GearType.BEVEL:
                                F_r = abs(F_t) * np.tan(gear.alpha) * np.cos(gear.gamma)
                                F_a = abs(F_t) * np.tan(gear.alpha) * np.sin(gear.gamma)
                            else:
                                F_r = abs(F_t) * np.tan(gear.alpha) / np.cos(gear.beta)
                                F_a = abs(F_t) * np.tan(gear.beta) * np.sign(F_t)
                                
                            F_c = np.sqrt(F_t**2 + F_r**2 + F_a**2)
                            row_data.extend([fmt(F_t), fmt(F_r), fmt(F_a), fmt(F_c)])
                            g_idx += 1
                                        
                    # E. --- Record Contact Pairs ---
                    for idx, cp in enumerate(self.contact_pairs):
                        f_spr = self.contact_history[i, idx, 0]
                        f_dmp = self.contact_history[i, idx, 1]
                        f_tot = self.contact_history[i, idx, 2]
                        f_frict = self.contact_history[i, idx, 3]
                        
                        row_data.extend([fmt(f_spr), fmt(f_dmp), fmt(f_tot), fmt(f_frict)])
                                            
                    writer.writerow(row_data)
                    
            logging.info("CSV Export Complete with Comprehensive Force/Spring Data.")
            print(f"Data exported successfully to: {filepath}")
            
        except Exception as e:
            logging.error(f"Failed to write CSV: {e}")
            print(f"Error exporting CSV: {e}")
            
    def check_broadphase_collisions(self, t):
        """ Broad Phase: Checks AABB / analytical sphere / infinite half-space overlap ONLY for explicit Contact Pairs. """
        active_contacts = []
        
        for cp in self.contact_pairs:
            # Skip if the contact pair or either body is disabled
            if not cp.enabled or not cp.body_i.enabled or not cp.body_j.enabled:
                continue

            native_active = getattr(cp, 'use_native_geometry', False) and supports_native_contact(cp.body_i, cp.body_j)
            if native_active:
                kind_i = cp.body_i.primitive_spec.kind
                kind_j = cp.body_j.primitive_spec.kind
                # Exact O(1) center-distance broad-phase for Sphere-Sphere (no AABB rotation matrices needed)
                if kind_i == "sphere" and kind_j == "sphere":
                    r_sum = 0.001 * (
                        cp.body_i.primitive_spec.params["radius"] + cp.body_j.primitive_spec.params["radius"]
                    )
                    d_vec = cp.body_i.cog - cp.body_j.cog
                    if float(np.dot(d_vec, d_vec)) <= r_sum * r_sum:
                        active_contacts.append(cp)
                    continue
                # Exact signed-height broad-phase for Sphere-Plane
                if (kind_i == "sphere" and kind_j == "plane") or (kind_i == "plane" and kind_j == "sphere"):
                    sph_body = cp.body_i if kind_i == "sphere" else cp.body_j
                    plane_body = cp.body_j if kind_i == "sphere" else cp.body_i
                    r_s = 0.001 * sph_body.primitive_spec.params["radius"]
                    n_glob = plane_body.principal_axes[:, 2]
                    if float(np.dot(sph_body.cog - plane_body.cog, n_glob)) <= r_s:
                        active_contacts.append(cp)
                    continue
                # Exact oriented-support broad-phase for Box-Plane
                if (kind_i == "box" and kind_j == "plane") or (kind_i == "plane" and kind_j == "box"):
                    box_body = cp.body_i if kind_i == "box" else cp.body_j
                    plane_body = cp.body_j if kind_i == "box" else cp.body_i
                    pb = box_body.primitive_spec.params
                    n_glob = plane_body.principal_axes[:, 2]
                    n_loc = np.abs(box_body.principal_axes.T @ n_glob)
                    ext = 0.0005 * (pb["length_x"] * n_loc[0] + pb["width_y"] * n_loc[1] + pb["height_z"] * n_loc[2])
                    if float(np.dot(box_body.cog - plane_body.cog, n_glob)) <= ext:
                        active_contacts.append(cp)
                    continue
                # Exact oriented-support broad-phase for Cylinder-Plane
                if (kind_i == "cylinder" and kind_j == "plane") or (kind_i == "plane" and kind_j == "cylinder"):
                    cyl_body = cp.body_i if kind_i == "cylinder" else cp.body_j
                    plane_body = cp.body_j if kind_i == "cylinder" else cp.body_i
                    pc = cyl_body.primitive_spec.params
                    n_glob = plane_body.principal_axes[:, 2]
                    n_loc = cyl_body.principal_axes.T @ n_glob
                    ext = 0.0005 * pc["length_z"] * abs(float(n_loc[2])) + 0.001 * pc["radius"] * float(np.hypot(n_loc[0], n_loc[1]))
                    if float(np.dot(cyl_body.cog - plane_body.cog, n_glob)) <= ext:
                        active_contacts.append(cp)
                    continue
                # Exact oriented-support broad-phase for Closed Torus-Plane
                if (kind_i == "closed_torus" and kind_j == "plane") or (kind_i == "plane" and kind_j == "closed_torus"):
                    ct_body = cp.body_i if kind_i == "closed_torus" else cp.body_j
                    plane_body = cp.body_j if kind_i == "closed_torus" else cp.body_i
                    pt = ct_body.primitive_spec.params
                    n_glob = plane_body.principal_axes[:, 2]
                    n_loc = ct_body.principal_axes.T @ n_glob
                    ext = 0.001 * (pt["minor_radius"] + pt["major_radius"] * float(np.hypot(n_loc[0], n_loc[1])))
                    if float(np.dot(ct_body.cog - plane_body.cog, n_glob)) <= ext:
                        active_contacts.append(cp)
                    continue

            i_plane = getattr(cp.body_i, 'is_plane', False)
            j_plane = getattr(cp.body_j, 'is_plane', False)
            if i_plane or j_plane:
                if i_plane and j_plane:
                    continue
                plane_body = cp.body_i if i_plane else cp.body_j
                other_body = cp.body_j if i_plane else cp.body_i
                min_b, max_b = other_body.get_global_aabb()
                if min_b is None:
                    continue
                n_glob = plane_body.principal_axes[:, 2]
                center_b = 0.5 * (min_b + max_b)
                half_b = 0.5 * (max_b - min_b)
                # Minimum signed height of the partner AABB along the Plane's +Z empty-space normal
                min_signed_dist = float(np.dot(center_b - plane_body.cog, n_glob) - np.dot(np.abs(n_glob), half_b))
                if min_signed_dist <= 0.0:
                    active_contacts.append(cp)
                continue

            if native_active and cp.body_i.primitive_spec.kind == "sphere":
                r_i = 0.001 * cp.body_i.primitive_spec.params["radius"]
                min_i, max_i = cp.body_i.cog - r_i, cp.body_i.cog + r_i
            else:
                min_i, max_i = cp.body_i.get_global_aabb()

            if native_active and cp.body_j.primitive_spec.kind == "sphere":
                r_j = 0.001 * cp.body_j.primitive_spec.params["radius"]
                min_j, max_j = cp.body_j.cog - r_j, cp.body_j.cog + r_j
            else:
                min_j, max_j = cp.body_j.get_global_aabb()
            
            if min_i is None or min_j is None: 
                continue
            
            # --- The AABB Overlap Math ---
            overlap_x = (min_i[0] <= max_j[0]) and (max_i[0] >= min_j[0])
            overlap_y = (min_i[1] <= max_j[1]) and (max_i[1] >= min_j[1])
            overlap_z = (min_i[2] <= max_j[2]) and (max_i[2] >= min_j[2])
            
            if overlap_x and overlap_y and overlap_z:
                active_contacts.append(cp)
                
        return active_contacts    
    
    def evaluate_narrow_phase(self, cp):
        """Evaluate each disconnected solid overlap once, using analytical geometry when enabled or master mesh regions."""
        profile = self._get_solver_profile()
        stages = ('boolean_time', 'region_processing_time', 'ray_query_time', 'analytical_time')
        pair = profile['pairs'].setdefault(cp.name, dict.fromkeys(
            ('queries', 'regions', 'time', 'analytical_queries') + stages, 0))
        before = tuple(profile[key] for key in stages)
        started = perf_counter()
        pair['queries'] += 1
        try:
            body_a, body_b = cp.body_i, cp.body_j
            if getattr(cp, 'use_native_geometry', False) and supports_native_contact(body_a, body_b):
                profile['analytical_queries'] += 1
                pair['analytical_queries'] += 1
                t_ana = perf_counter()
                try:
                    manifold = evaluate_analytical_contact(body_a, body_b)
                finally:
                    profile['analytical_time'] += perf_counter() - t_ana
                pair['regions'] += len(manifold[2])
            else:
                mesh_mode = getattr(cp, 'mesh_mode', 0)
                geometry_a = self._get_collision_cache(body_a, mesh_mode)
                geometry_b = self._get_collision_cache(body_b, mesh_mode)
                pos_a, pos_b = body_a.cog, body_b.cog
                # An infinite plane is translationally invariant along its tangential X/Y axes;
                # shift its proxy slab beneath the partner CoG so collision works anywhere in space.
                if getattr(body_a, 'is_plane', False) and not getattr(body_b, 'is_plane', False):
                    rel = pos_b - pos_a
                    ex, ey = body_a.principal_axes[:, 0], body_a.principal_axes[:, 1]
                    pos_a = pos_a + np.dot(rel, ex) * ex + np.dot(rel, ey) * ey
                elif getattr(body_b, 'is_plane', False) and not getattr(body_a, 'is_plane', False):
                    rel = pos_a - pos_b
                    ex, ey = body_b.principal_axes[:, 0], body_b.principal_axes[:, 1]
                    pos_b = pos_b + np.dot(rel, ex) * ex + np.dot(rel, ey) * ey
                profile['region_intersections'] += 1
                manifold = geometry_a.contact_regions(
                    geometry_b, body_a.principal_axes, pos_a,
                    body_b.principal_axes, pos_b, profile=profile)
                pair['regions'] += len(manifold[2])
        except ContactResolutionError as exc:
            raise ContactResolutionError(f"Contact '{cp.name}': {exc}") from exc
        except (ValueError, RuntimeError) as exc:
            raise ValueError(f"Contact '{cp.name}': {exc}") from exc
        finally:
            elapsed = perf_counter() - started
            profile['narrowphase_time'] += elapsed
            pair['time'] += elapsed
            for key, previous in zip(stages, before):
                pair[key] += profile[key] - previous
        return manifold, empty_contact_manifold()

    @staticmethod
    def _rot_matrix_from_quat_fast(q):
        """Fast inline 3x3 rotation matrix from SciPy [qx, qy, qz, qw] quaternion."""
        n = float(np.linalg.norm(q))
        if n <= 1e-12:
            return np.eye(3)
        x, y, z, w = float(q[0]) / n, float(q[1]) / n, float(q[2]) / n, float(q[3]) / n
        return np.array([
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z),       2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z),       1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y),       2.0 * (y * z + w * x),       1.0 - 2.0 * (x * x + y * y)],
        ], dtype=np.float64)

    def snapshot_contact_step_state(self):
        """Captures lightweight per-pair region counts and gear lambdas prior to an adaptive trial step."""
        pairs = self._get_solver_profile().get('pairs', {})
        regions = {name: p.get('regions', 0) for name, p in pairs.items()}
        gear_lambdas = [g.last_lambda for g in self.gear_pairs] if self.gear_pairs else None
        return regions, gear_lambdas

    def restore_contact_step_state(self, accepted_state, gear_lambdas):
        """Restores body kinematics and gear reaction state without incurring an extra RHS evaluation."""
        self.unpack_state(accepted_state)
        if gear_lambdas is not None:
            for g, val in zip(self.gear_pairs, gear_lambdas):
                g.last_lambda = val

    def evaluate_swept_tunnel_guard(self, t0, Y0, t1, Y1, regions_before):
        """
        Zero-RHS Continuous Broad-Phase Tunneling Guard (Swept Relative AABB + Cubic Hermite Hull).
        Returns `(suggested_step_cap, keep_proximity_cap)`:
          - `suggested_step_cap`: float step cap if `[t0, t1]` jumped across or deep into a contact
            pair's AABB proximity zone faster than its characteristic thickness without resolving contact;
            `None` if the step is safe to accept.
          - `keep_proximity_cap`: `True` if at `t1` a pair's AABBs still overlap without active solid
            contact (e.g. passing through a hollow torus hole), keeping the local step cap active until exit.
        """
        dt = float(t1 - t0)
        if dt <= 0.0 or not self.contact_pairs:
            return None, False

        profile_pairs = self._get_solver_profile().get('pairs', {})
        kin_cache = {}

        def get_kin(body):
            if body.name in kin_cache:
                return kin_cache[body.name]
            idx = self.body_index_map.get(body.name)
            if idx is None:
                c_loc = getattr(body, 'local_aabb_center', None)
                h_loc = getattr(body, 'local_aabb_half_extents', None)
                if c_loc is None or h_loc is None:
                    kin_cache[body.name] = None
                    return None
                A = body.principal_axes
                c = body.cog + A @ c_loc
                h = np.abs(A) @ h_loc
                res = (c, c, np.zeros(3), np.zeros(3), h, h, h, 0.0, float(np.min(h_loc)))
                kin_cache[body.name] = res
                return res

            p_idx = idx * 7
            v_idx = self.N_pos + idx * 6
            p0 = Y0[p_idx : p_idx + 3]
            p1 = Y1[p_idx : p_idx + 3]
            v0 = Y0[v_idx : v_idx + 3]
            v1 = Y1[v_idx : v_idx + 3]

            spec = getattr(body, 'primitive_spec', None)
            if spec is not None and spec.kind == 'sphere':
                r = 0.001 * spec.params['radius']
                h = np.array([r, r, r], dtype=np.float64)
                res = (p0, p1, v0, v1, h, h, h, 0.0, r)
                kin_cache[body.name] = res
                return res

            c_loc = getattr(body, 'local_aabb_center', None)
            h_loc = getattr(body, 'local_aabb_half_extents', None)
            if c_loc is None or h_loc is None:
                kin_cache[body.name] = None
                return None

            A0 = self._rot_matrix_from_quat_fast(Y0[p_idx + 3 : p_idx + 7])
            A1 = self._rot_matrix_from_quat_fast(Y1[p_idx + 3 : p_idx + 7])
            c0 = p0 + A0 @ c_loc
            c1 = p1 + A1 @ c_loc
            h0 = np.abs(A0) @ h_loc
            h1 = np.abs(A1) @ h_loc
            h_max = np.maximum(h0, h1)

            w0 = Y0[v_idx + 3 : v_idx + 6]
            w1 = Y1[v_idx + 3 : v_idx + 6]
            w_max = max(float(np.linalg.norm(w0)), float(np.linalg.norm(w1)))
            r_bound = float(np.linalg.norm(h_loc))
            rot_travel = r_bound * w_max * dt
            if rot_travel > 1e-6:
                h_max = np.minimum(np.full(3, r_bound), h_max + 0.5 * rot_travel)

            res = (c0, c1, v0, v1, h0, h1, h_max, rot_travel, float(np.min(h_loc)))
            kin_cache[body.name] = res
            return res

        suggested_cap = None
        keep_proximity_cap = False

        for cp in self.contact_pairs:
            if not cp.enabled or not cp.body_i.enabled or not cp.body_j.enabled:
                continue
            bi, bj = cp.body_i, cp.body_j
            i_plane = getattr(bi, 'is_plane', False)
            j_plane = getattr(bj, 'is_plane', False)
            if i_plane and j_plane:
                continue

            step_regions = profile_pairs.get(cp.name, {}).get('regions', 0) - regions_before.get(cp.name, 0)

            if i_plane or j_plane:
                if step_regions > 0:
                    continue
                pb = bi if i_plane else bj
                ob = bj if i_plane else bi
                kin_o = get_kin(ob)
                if kin_o is None:
                    continue
                c0, c1, v0, v1, h0, h1, h_max, rot_o, h_min = kin_o
                n_glob = pb.principal_axes[:, 2]
                abs_n = np.abs(n_glob)
                m1 = c0 + (dt / 3.0) * v0
                m2 = c1 - (dt / 3.0) * v1
                c_min = np.minimum(np.minimum(c0, c1), np.minimum(m1, m2))
                c_max = np.maximum(np.maximum(c0, c1), np.maximum(m1, m2))
                swept_c = 0.5 * (c_min + c_max)
                swept_h = 0.5 * (c_max - c_min) + h_max
                if float(np.dot(swept_c - pb.cog, n_glob) - np.dot(abs_n, swept_h)) > 0.0:
                    continue
                travel = float(np.linalg.norm(c_max - c_min)) + rot_o
                g0 = float(np.dot(c0 - pb.cog, n_glob) - np.dot(abs_n, h0))
                g1 = float(np.dot(c1 - pb.cog, n_glob) - np.dot(abs_n, h1))
            else:
                kin_i = get_kin(bi)
                kin_j = get_kin(bj)
                if kin_i is None or kin_j is None:
                    continue
                ci0, ci1, vi0, vi1, hi0, hi1, hi_max, rot_i, hmin_i = kin_i
                cj0, cj1, vj0, vj1, hj0, hj1, hj_max, rot_j, hmin_j = kin_j

                r0 = ci0 - cj0
                r1 = ci1 - cj1
                H0 = hi0 + hj0
                H1 = hi1 + hj1
                g0 = float(np.max(np.abs(r0) - H0))
                g1 = float(np.max(np.abs(r1) - H1))
                # If contact force was already evaluated and did not jump clean through from outside to outside, accept!
                if step_regions > 0 and not (g0 > 0.0 and g1 > 0.0):
                    continue

                vr0 = vi0 - vj0
                vr1 = vi1 - vj1
                rm1 = r0 + (dt / 3.0) * vr0
                rm2 = r1 - (dt / 3.0) * vr1
                r_min = np.minimum(np.minimum(r0, r1), np.minimum(rm1, rm2))
                r_max = np.maximum(np.maximum(r0, r1), np.maximum(rm1, rm2))
                H_max = hi_max + hj_max
                if not (r_min[0] <= H_max[0] and r_max[0] >= -H_max[0] and
                        r_min[1] <= H_max[1] and r_max[1] >= -H_max[1] and
                        r_min[2] <= H_max[2] and r_max[2] >= -H_max[2]):
                    continue
                h_min = min(hmin_i, hmin_j)
                travel = float(np.linalg.norm(r_max - r_min)) + rot_i + rot_j

            safe_travel = max(0.25 * h_min, 1e-4)
            if step_regions == 0 and g1 <= 0.0 and travel > 0.05 * safe_travel:
                keep_proximity_cap = True
            if travel > safe_travel:
                if g0 > safe_travel:
                    frac = min(0.5, max(0.8 * g0 / travel, safe_travel / travel))
                else:
                    frac = min(0.5, 0.85 * safe_travel / travel)
                cap = dt * max(frac, 1e-4)
                suggested_cap = cap if suggested_cap is None else min(suggested_cap, cap)

        return suggested_cap, keep_proximity_cap