# -*- coding: utf-8 -*-
# =============================================================================
#  SimPhant® — Multibody Dynamics Simulation Software
#  Version: 2026.12.0
#  Module: unit_rigidbody.py
#  Description:
#      Computes and stores the exact physical properties of mechanical parts, including mass, 
#      center of gravity, and the principal inertia tensor derived from 3D CAD meshes.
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
import pyvista as pv
from scipy.spatial.transform import Rotation
import math3d 

MMtoM = 1000.0
DEFAULT_DENSITY = 7850.0  # Default density in kg/m^3 (Steel)

class RigidBody:
    """ Python port of TRigidBody from Unit_RigidBody.pas """
    def __init__(self, name, raw_geom, block_mesh, actor, tree_item, density=DEFAULT_DENSITY,     is_ground=False, external_mass_properties=None, skip_mass_calculation=False, primitive_spec=None, is_static=False):
        self.name = name
        self.enabled = True
        self.visible = True
        self.is_ground = is_ground      # <--- Flag to lock this body in space
        self.primitive_spec = primitive_spec
        self.is_static = bool(is_static) or (primitive_spec is not None and primitive_spec.is_plane)
        self.base_color = "slategray"  
        self.show_edges = False         
        self.mesh = block_mesh
        self.actor = actor
        self.tree_item = tree_item
        
        self.raw_geom = raw_geom 
        self.density = density if (not is_ground and not self.is_static) else 0.0 # Ground / static Plane has 0 density
        
        # Default physical properties (Perfect for the Ground body)
        self.volume = 0.0
        self.mass = 0.0
        self.cog = np.zeros(3)
        self.inertia_tensor = np.eye(3)
        self.principal_inertia = np.zeros(3)
        self.principal_axes = np.eye(3) # Identity Matrix (No rotation)
        self.pos_angles = np.zeros(3) 
        
        # --- Kinematic Velocity States ---
        # 1. Store the user-defined initial states (Used for resets and saving)
        self.initial_velocity = np.zeros(3)         # [vx, vy, vz] in m/s (Global)
        self.initial_angular_velocity = np.zeros(3) # [wx, wy, wz] in rad/s (Local)
        
        # 2. Store the current dynamic states (Used by the solver and PyVista)
        self.velocity = np.zeros(3)         # [vx, vy, vz] in m/s
        self.angular_velocity = np.zeros(3) # [wx, wy, wz] in rad/s --- Represents the LOCAL angular velocity
            
        self.I_check = np.eye(3)
        self.math_error = 0.0
        
        # Only calculate physics if it is a real moving body.
        # skip_mass_calculation: the caller (project loader) restores every mass property
        # (volume, mass, CoG, inertia, axes) from saved data, so the mesh integral is not needed.
        if not self.is_ground and not self.is_static and not skip_mass_calculation:
            if external_mass_properties is not None:
                # URDF (or any other externally-supplied) exact mass/CoG/inertia -- skip the
                # mesh volume-integral calculation entirely and trust the provided values.
                ext_mass, ext_cog, ext_inertia_tensor = external_mass_properties
                self.set_mass_properties(ext_mass, ext_cog, ext_inertia_tensor,
                                         mesh_volume=self._measure_mesh_volume())
            elif self.primitive_spec is not None:
                vol, mass, local_cog, p_inertia = self.primitive_spec.compute_local_mass_properties(
                    self.density, self.raw_geom
                )
                self.primitive_spec.local_cog_offset_m = tuple(float(v) for v in local_cog)
                self.volume = vol
                self.mass = mass
                self.cog = np.asarray(local_cog, dtype=float)
                self.principal_inertia = np.asarray(p_inertia, dtype=float)
                self.principal_axes = np.eye(3)
                self.sync_inertia_to_orientation()
            else:
                self.calculate_mass_properties()

    @property
    def is_plane(self):
        return self.primitive_spec is not None and self.primitive_spec.is_plane

    @property
    def is_locked_in_space(self):
        return bool(self.is_ground or self.is_static)

    def _measure_mesh_volume(self):
        """ Returns the raw mesh's enclosed volume in m^3, or None if it cannot be trusted
        (no mesh, inconsistent triangle winding, or degenerate). Cheap: a signed-triangle sum,
        no inertia integral. Robot meshes often have tiny open boundaries (not strictly watertight);
        with consistent winding the signed volume is still a good approximation, so that is accepted. """
        try:
            if self.raw_geom is None or not self.raw_geom.is_winding_consistent:
                return None
            # Open meshes make the signed volume depend on the origin, so measure about the mesh's own center.
            centered = self.raw_geom.copy()
            centered.apply_translation(-centered.bounds.mean(axis=0))
            volume = abs(float(centered.volume)) / (MMtoM ** 3)
            return volume if volume > 1e-12 else None
        except Exception:
            return None

    @staticmethod
    def _safe_surface_centroid(mesh):
        """Returns a finite 3D centroid strictly inside `mesh.bounds` (area-weighted if possible)."""
        try:
            areas = np.asarray(mesh.area_faces, dtype=float)
            centers = np.asarray(mesh.triangles_center, dtype=float)
            total_area = float(np.sum(areas))
            if total_area > 1e-18 and np.all(np.isfinite(centers)):
                c = np.average(centers, weights=areas, axis=0)
                if np.all(np.isfinite(c)):
                    return c
        except Exception:
            pass
        if mesh.bounds is not None and len(mesh.bounds) == 2:
            return np.asarray(mesh.bounds.mean(axis=0), dtype=float)
        return np.zeros(3, dtype=float)

    @staticmethod
    def _is_valid_solid_inertia(vol, cog, inertia_mat, bounds):
        """Checks that signed-tetrahedron mass properties are finite, positive, and inside mesh bounds."""
        if not np.isfinite(vol) or vol <= 1e-12:
            return False
        if cog is None or not np.all(np.isfinite(cog)):
            return False
        if bounds is not None and len(bounds) == 2:
            ext = np.asarray(bounds[1] - bounds[0], dtype=float)
            margin = max(float(np.max(ext)) * 0.25, 1e-6)
            if np.any(cog < bounds[0] - margin) or np.any(cog > bounds[1] + margin):
                return False
        if inertia_mat is None or not np.all(np.isfinite(inertia_mat)):
            return False
        sym_I = 0.5 * (inertia_mat + inertia_mat.T)
        eigs = np.linalg.eigvalsh(sym_I)
        return bool(np.all(eigs > 1e-24))

    def calculate_mass_properties(self):
        """ Derives mass, CoG, and inertia from the raw mesh's volume integral (CAD-imported bodies). """
        try:
            physics_mesh = self.raw_geom.copy()
            physics_mesh.apply_scale(1.0 / MMtoM)
            physics_mesh.density = self.density

            with np.errstate(divide='ignore', invalid='ignore'):
                if physics_mesh.is_watertight:
                    if float(physics_mesh.volume) < 0.0:
                        physics_mesh.invert()
                        physics_mesh.density = self.density
                    vol = float(physics_mesh.volume)
                    cog = np.asarray(physics_mesh.center_mass, dtype=float)
                    inertia_mat = np.asarray(physics_mesh.moment_inertia, dtype=float) if vol > 1e-12 else None
                    if self._is_valid_solid_inertia(vol, cog, inertia_mat, physics_mesh.bounds):
                        self.volume = vol
                        self._finalize_mass_properties(vol * self.density, cog, 0.5 * (inertia_mat + inertia_mat.T))
                        return

                # Non-watertight mesh (e.g. ROS/URDF visual STL with tiny open seams):
                # evaluate signed tetrahedra about the mesh's own bounding-box center so origin offset cancels.
                bbox_center = np.asarray(physics_mesh.bounds.mean(axis=0), dtype=float)
                centered = physics_mesh.copy()
                centered.apply_translation(-bbox_center)
                centered.density = self.density
                vol_c = float(centered.volume)
                if vol_c < 0.0:
                    centered.invert()
                    centered.density = self.density
                    vol_c = float(centered.volume)

                if vol_c > 1e-12:
                    cog_local = np.asarray(centered.center_mass, dtype=float)
                    inertia_c = np.asarray(centered.moment_inertia, dtype=float)
                    if self._is_valid_solid_inertia(vol_c, cog_local, inertia_c, centered.bounds):
                        self.volume = vol_c
                        self._finalize_mass_properties(
                            vol_c * self.density,
                            cog_local + bbox_center,
                            0.5 * (inertia_c + inertia_c.T),
                        )
                        return

                # Fallback 1: open thin shell / broken winding -> estimate from 3D convex hull if volumetric
                if len(physics_mesh.vertices) >= 4:
                    try:
                        hull = physics_mesh.convex_hull
                        hull.density = self.density
                        vol_h = float(hull.volume)
                        cog_h = np.asarray(hull.center_mass, dtype=float)
                        inertia_h = np.asarray(hull.moment_inertia, dtype=float) if vol_h > 1e-12 else None
                        if self._is_valid_solid_inertia(vol_h, cog_h, inertia_h, physics_mesh.bounds):
                            print(
                                f"Note: '{self.name}' is an open non-watertight surface; "
                                f"mass/CoG/inertia estimated from its convex hull."
                            )
                            self.volume = vol_h
                            self._finalize_mass_properties(
                                vol_h * self.density,
                                cog_h,
                                0.5 * (inertia_h + inertia_h.T),
                            )
                            return
                    except Exception:
                        pass

                # Fallback 2: purely flat 2D / degenerate facet -> safe finite surface centroid, zero mass
                safe_cog = self._safe_surface_centroid(physics_mesh)
                self.volume = 0.0
                print(f"Note: '{self.name}' has negligible 3D volume. Defaulting mass/inertia to zero.")
                self._finalize_mass_properties(0.0, safe_cog, inertia_tensor=None)

        except Exception as e:
            print(f"Warning: Physics math bypassed for '{self.name}': {e}")

    def set_mass_properties(self, mass, cog, inertia_tensor, mesh_volume=None):
        """
        Directly assigns mass, center of gravity, and inertia tensor from an external source
        (e.g. a URDF <inertial> block, already expressed in this body's world/scene frame),
        bypassing the mesh volume-integral calculation in calculate_mass_properties() entirely.
        Runs the same principal-axis diagonalization so mesh alignment (center_and_align_mesh)
        and RFrame orientation stay fully consistent with CAD-derived bodies.

        URDF supplies mass/CoG/inertia only. When a trustworthy mesh_volume (m^3) is given, the
        body reports that real volume and its effective density = mass / volume. Otherwise a
        bookkeeping volume = mass / density (current density) is used. Either way
        mass == density * volume holds, so update_density() keeps scaling mass and inertia together.
        """
        if mesh_volume is not None and mesh_volume > 1e-12 and mass > 1e-12:
            self.volume = mesh_volume
            self.density = mass / mesh_volume
        else:
            if mesh_volume is None:
                print(f"Note: '{self.name}' has no reliable mesh volume; volume is derived from mass and default density.")
            if self.density > 1e-12:
                self.volume = mass / self.density

        self._finalize_mass_properties(mass, cog, inertia_tensor)

    def _finalize_mass_properties(self, mass, cog, inertia_tensor=None):
        """
        Shared tail for both calculation paths above: stamps mass/CoG and, when an inertia
        tensor is supplied, diagonalizes it to principal axes and derives the display Euler
        angles. Passing inertia_tensor=None mirrors the original "negligible volume" behavior:
        mass/CoG are updated but inertia/principal axes are left at their __init__ defaults.
        """
        self.mass = mass
        self.cog = np.asarray(cog, dtype=float)

        if inertia_tensor is None:
            return

        self.inertia_tensor = np.asarray(inertia_tensor, dtype=float)

        components, transform = math3d.calculate_principal_axes(self.inertia_tensor)
        self.principal_inertia = components
        self.principal_axes = transform

        I_p_matrix = np.diag(self.principal_inertia)
        self.I_check = self.principal_axes @ I_p_matrix @ self.principal_axes.T
        self.math_error = np.max(np.abs(self.inertia_tensor - self.I_check))

        # --- THE FIX: Yaw-Pitch-Roll formulation (Extrinsic XYZ) ---
        r = Rotation.from_matrix(self.principal_axes)
        euler_xyz = r.as_euler('xyz', degrees=True)

        # Assign based on the logic: 0=Z(Yaw), 1=Y(Pitch), 2=X(Roll)
        self.pos_angles = np.array([euler_xyz[2], euler_xyz[1], euler_xyz[0]])
    
    def sync_inertia_to_orientation(self):
        """Rebuilds global inertia_tensor and I_check from principal_inertia and principal_axes."""
        I_p_matrix = np.diag(self.principal_inertia)
        self.I_check = self.principal_axes @ I_p_matrix @ self.principal_axes.T
        self.inertia_tensor = self.I_check.copy()
        self.math_error = 0.0

    def clear_collision_caches(self):
        """Invalidates prebuilt RegionContactGeometry caches after geometry modifications."""
        for mode in range(4):
            for prefix in ("collision_mesh_mode_", "collision_regions_mode_"):
                attr = f"{prefix}{mode}"
                if hasattr(self, attr):
                    delattr(self, attr)

    def rebuild_from_primitive(self, new_spec):
        """
        Regenerates mesh, local AABB, and mass/inertia properties in-place from `new_spec`,
        preserving the body's current spatial orientation (`principal_axes`) and geometric anchor.
        Returns the local-frame CoG shift (meters) so callers can sync attached elements.
        """
        old_offset = (
            np.asarray(self.primitive_spec.local_cog_offset_m, dtype=float)
            if self.primitive_spec is not None
            else np.zeros(3, dtype=float)
        )

        new_raw_geom = new_spec.generate_mesh()
        self.is_static = new_spec.is_plane
        if self.is_static:
            self.density = 0.0
            vol, mass = 0.0, 0.0
            new_local_cog = np.zeros(3, dtype=float)
            new_p_inertia = np.zeros(3, dtype=float)
        else:
            if self.density <= 0.0:
                self.density = DEFAULT_DENSITY
            vol, mass, new_local_cog, new_p_inertia = new_spec.compute_local_mass_properties(
                self.density, new_raw_geom
            )

        new_spec.local_cog_offset_m = tuple(float(v) for v in new_local_cog)
        delta_local_cog = new_local_cog - old_offset

        if np.linalg.norm(new_local_cog) > 1e-15:
            new_raw_geom.apply_translation(-new_local_cog * MMtoM)

        self.raw_geom = new_raw_geom
        self.primitive_spec = new_spec

        if self.mesh is not None:
            faces_padded = np.insert(new_raw_geom.faces, 0, 3, axis=1)
            new_pv = pv.PolyData(new_raw_geom.vertices, faces_padded.flatten())
            new_pv = new_pv.clean().compute_normals(split_vertices=True, feature_angle=60)
            self.mesh.copy_from(new_pv)

        if self.is_static:
            self.volume = 0.0
            self.mass = 0.0
            self.principal_inertia = np.zeros(3, dtype=float)
            self.inertia_tensor = np.eye(3, dtype=float)
            self.I_check = np.eye(3, dtype=float)
            self.math_error = 0.0
            self.initial_velocity = np.zeros(3, dtype=float)
            self.initial_angular_velocity = np.zeros(3, dtype=float)
            self.velocity = np.zeros(3, dtype=float)
            self.angular_velocity = np.zeros(3, dtype=float)
        else:
            self.volume = vol
            self.mass = mass
            self.principal_inertia = np.asarray(new_p_inertia, dtype=float)
            self.cog = self.cog + self.principal_axes @ delta_local_cog
            self.sync_inertia_to_orientation()

        self.generate_local_aabb()
        self.clear_collision_caches()
        self.update_graphics_matrix(self.cog, self.principal_axes)
        return delta_local_cog

    def copy_mass_properties_from(self, src):
        """ Clones every stored mass property from another body without any recalculation. """
        self.is_static = getattr(src, 'is_static', False)
        self.primitive_spec = (
            src.primitive_spec.clone() if getattr(src, 'primitive_spec', None) is not None else None
        )
        self.density = src.density
        self.volume = src.volume
        self.mass = src.mass
        self.cog = src.cog.copy()
        self.inertia_tensor = src.inertia_tensor.copy()
        self.principal_inertia = src.principal_inertia.copy()
        self.principal_axes = src.principal_axes.copy()
        self.pos_angles = src.pos_angles.copy()
        self.I_check = src.I_check.copy()
        self.math_error = src.math_error

    def update_density(self, new_density):
        """ 
        Safely updates the mass and inertia using a strict linear scaling ratio!
        This avoids recalculating Trimesh volume integrals and perfectly preserves 
        the original CAD inertia tensors even after saving and loading.
        """
        if self.is_ground or self.is_static or not self.raw_geom:
            return
            
        if self.density <= 0.0 or new_density <= 0.0:
            print(f"Protection: Density must be strictly positive for '{self.name}'.")
            return
            
        try:
            # 1. Calculate the linear scaling multiplier
            ratio = new_density / self.density
            
            # 2. Scale the core properties
            self.density = new_density
            self.mass = self.mass * ratio                 
            
            if abs(self.volume) > 1e-12:
                # 3. Instantly scale local matrices and vectors perfectly
                self.principal_inertia = self.principal_inertia * ratio
                
                # --- THE FIX: Recalculate I_check with the CURRENT spatial orientation! ---
                I_p_matrix = np.diag(self.principal_inertia)
                self.I_check = self.principal_axes @ I_p_matrix @ self.principal_axes.T
                if self.primitive_spec is not None:
                    self.inertia_tensor = self.I_check.copy()
                    self.math_error = 0.0
                else:
                    self.inertia_tensor = self.inertia_tensor * ratio
                
        except Exception as e:
            print(f"Warning: Failed to update density for '{self.name}': {e}")
            
    def center_and_align_mesh(self):
        """ 
        Step 1 of Direct Matrix Animation: 
        Counter-translates and Counter-rotates the raw PyVista mesh so its internal 
        (0,0,0) origin is the physical CoG, and its axes align with the Principal Axes.
        """
        if self.is_ground or not self.mesh:
            return

        # A. Counter-Translate: Move physical CoG to (0,0,0)
        # The PyVista mesh is natively in mm. self.cog is in meters.
        shift_mm = -self.cog * MMtoM 
        self.mesh.translate(shift_mm, inplace=True)
        if self.primitive_spec is not None and self.raw_geom is not None and np.linalg.norm(shift_mm) > 1e-12:
            self.raw_geom.apply_translation(shift_mm)

        # B. Counter-Rotate: Twist the mesh to align with the Principal Axes
        # We multiply the mesh vertices by the Transpose (Inverse) of the Principal matrix
        inv_rot = self.principal_axes.T
        
        inv_4x4 = np.eye(4)
        inv_4x4[:3, :3] = inv_rot
        self.mesh.transform(inv_4x4, inplace=True)
        
        # C. Map it immediately back to the global starting position!
        self.update_graphics_matrix(self.cog, self.principal_axes)
        
        # --- Generate the Local Bounding Box for Collision Detection ---
        self.generate_local_aabb()

    def update_graphics_matrix(self, pos_m, rot_3x3):
        """ 
        Step 2 of Direct Matrix Animation: 
        Pushes the exact solver 4x4 matrix directly to the Graphics Card for instant rendering.
        """
        if self.is_ground or not self.actor:
            return
            
        # Construct the 4x4 Homogeneous Matrix
        gpu_matrix = np.eye(4)
        gpu_matrix[:3, :3] = rot_3x3
        gpu_matrix[:3, 3] = pos_m * MMtoM # Convert solver meters -> Viewport mm
        
        # Instantly move/rotate the body on screen (bypassing PyVista Python validation overhead)
        self.actor.SetUserMatrix(pv.vtkmatrix_from_array(gpu_matrix))        
        
    def generate_local_aabb(self):
        """ Extracts the 8 corners of the bounding box strictly from the centered local mesh. """
        if self.is_ground or not self.mesh: return
        
        # The PyVista mesh is natively in mm. We must convert to Physics Meters.
        bounds = self.mesh.bounds # (xmin, xmax, ymin, ymax, zmin, zmax)
        
        xmin, xmax = bounds[0] / MMtoM, bounds[1] / MMtoM
        ymin, ymax = bounds[2] / MMtoM, bounds[3] / MMtoM
        zmin, zmax = bounds[4] / MMtoM, bounds[5] / MMtoM

        min_corner = np.array([xmin, ymin, zmin])
        max_corner = np.array([xmax, ymax, zmax])

        # Cache the local box center/extents so global AABBs can be updated cheaply.
        self.local_aabb_center = 0.5 * (min_corner + max_corner)
        self.local_aabb_half_extents = 0.5 * (max_corner - min_corner)
        
        # Store the 8 corners of the perfect mathematical box
        self.local_corners = np.array([
            [xmin, ymin, zmin], [xmax, ymin, zmin],
            [xmin, ymax, zmin], [xmax, ymax, zmin],
            [xmin, ymin, zmax], [xmax, ymin, zmax],
            [xmin, ymax, zmax], [xmax, ymax, zmax]
        ])

    def get_global_aabb(self):
        """ Calculates the dynamic Axis-Aligned Bounding Box (AABB) in global space. """
        if self.is_ground or getattr(self, 'local_aabb_center', None) is None or getattr(self, 'local_aabb_half_extents', None) is None:
            return None, None
        
        # Update the world-space AABB from the local box center/extents.
        global_center = self.principal_axes @ self.local_aabb_center + self.cog
        global_half_extents = np.abs(self.principal_axes) @ self.local_aabb_half_extents

        min_xyz = global_center - global_half_extents
        max_xyz = global_center + global_half_extents
        
        return min_xyz, max_xyz    
    
    def reset_velocities(self):
        """ Restores the body's dynamic velocity back to the user-defined initial state at t=0. """
        self.velocity = self.initial_velocity.copy()
        self.angular_velocity = self.initial_angular_velocity.copy()