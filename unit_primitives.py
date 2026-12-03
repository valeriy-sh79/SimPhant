# -*- coding: utf-8 -*-
# =============================================================================
#  SimPhant™ — Multibody Dynamics Simulation Software
#  Version: 2026.12.0
#  Module: unit_primitives.py
#  Description:
#      Contains procedural mesh generators for creating standard parameterized geometric shapes
#      like boxes, cylinders, spheres, and structural links.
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

from dataclasses import dataclass, field
from typing import Dict, Tuple
import numpy as np
import trimesh

MM_TO_M = 1000.0


class PrimitiveGenerator:
    """ 
    Procedural generator for standard 3D CAD primitives. 
    Solid meshes are returned as strictly watertight trimesh.Trimesh objects in millimeters.
    """
    
    @staticmethod
    def _revolve_profile(profile_rz, N_radial=48):
        """ 
        A universal Surface of Revolution engine. 
        Takes a 2D profile (Radius, Z-Height) and spins it 360 degrees into a watertight 3D shell.
        Emits single pole vertices on the symmetry axis (r == 0) so no degenerate zero-area
        pole triangles violate manifoldness.
        """
        angles = np.linspace(0, 2 * np.pi, N_radial, endpoint=False)
        cos_a = np.cos(angles)
        sin_a = np.sin(angles)

        vertices = []
        ring_indices = []

        # 1. Spin the vertices (collapse r == 0 poles to single vertices)
        for r, z in profile_rz:
            r_val = float(r)
            z_val = float(z)
            if abs(r_val) <= 1e-12:
                pole_idx = len(vertices)
                vertices.append([0.0, 0.0, z_val])
                ring_indices.append(pole_idx)
            else:
                start = len(vertices)
                for c, s in zip(cos_a, sin_a):
                    vertices.append([r_val * c, r_val * s, z_val])
                ring_indices.append(list(range(start, start + N_radial)))

        # 2. Stitch adjacent rings/poles with consistent manifold winding
        faces = []
        for r1, r2 in zip(ring_indices[:-1], ring_indices[1:]):
            if isinstance(r1, int) and isinstance(r2, int):
                continue
            elif isinstance(r1, int):
                for j in range(N_radial):
                    j_next = (j + 1) % N_radial
                    faces.append([r1, r2[j_next], r2[j]])
            elif isinstance(r2, int):
                for j in range(N_radial):
                    j_next = (j + 1) % N_radial
                    faces.append([r1[j], r1[j_next], r2])
            else:
                for j in range(N_radial):
                    j_next = (j + 1) % N_radial
                    faces.append([r1[j], r1[j_next], r2[j_next]])
                    faces.append([r1[j], r2[j_next], r2[j]])

        mesh = trimesh.Trimesh(
            vertices=np.asarray(vertices, dtype=float),
            faces=np.asarray(faces, dtype=np.int64),
            process=True,
        )
        
        # Auto-flip normals outward if the profile traced inside-out
        if mesh.volume < 0.0:
            mesh.invert()

        return mesh

    @staticmethod
    def generate_box(length_x, width_y, height_z):
        # Failsafe clamping to prevent zero-volume crashes
        lx = max(float(length_x), 0.001)
        wy = max(float(width_y), 0.001)
        hz = max(float(height_z), 0.001)
        return trimesh.creation.box(extents=[lx, wy, hz])

    @staticmethod
    def generate_sphere(radius):
        r = max(float(radius), 0.001)
        # Icosphere creates a beautiful, symmetrical geodesic sphere
        return trimesh.creation.icosphere(subdivisions=3, radius=r)

    @staticmethod
    def generate_cylinder(radius, length_z, N_radial=48):
        r = max(float(radius), 0.001)
        hz = max(float(length_z), 0.001)
        profile = [
            (0.0, hz / 2.0),
            (r, hz / 2.0),
            (r, -hz / 2.0),
            (0.0, -hz / 2.0),
        ]
        return PrimitiveGenerator._revolve_profile(profile, N_radial=N_radial)

    @staticmethod
    def generate_prism(n_sides, circum_radius, length_z):
        n = max(int(round(n_sides)), 3)
        r = max(float(circum_radius), 0.001)
        hz = max(float(length_z), 0.001)
        return trimesh.creation.cylinder(radius=r, height=hz, sections=n)

    @staticmethod
    def generate_tube(outer_radius, inner_radius, length_z):
        r_out = max(float(outer_radius), float(inner_radius))
        r_in = max(min(float(outer_radius), float(inner_radius)), 0.0)
        hz = max(float(length_z), 0.001)

        if r_in <= 1e-9:
            return PrimitiveGenerator.generate_cylinder(r_out, hz)
        
        # If user typed identical radii, enforce a 1mm thickness
        if r_out - r_in < 0.001: 
            r_out = r_in + 0.001
            
        # Draw a closed rectangular box in 2D
        profile = [
            (r_in, hz / 2.0),
            (r_in, -hz / 2.0),
            (r_out, -hz / 2.0),
            (r_out, hz / 2.0),
            (r_in, hz / 2.0) # Close the loop
        ]
        return PrimitiveGenerator._revolve_profile(profile)

    @staticmethod
    def generate_torus(major_radius, minor_radius):
        r_maj = max(float(major_radius), 0.002)
        # Protect against the torus mathematically passing through its own center
        r_min = max(0.001, min(float(minor_radius), r_maj - 0.001))
        
        # Draw a 2D circle shifted outwards by the Major Radius
        angles = np.linspace(0, 2 * np.pi, 32, endpoint=True)
        profile = []
        for a in angles:
            r = r_maj + r_min * np.cos(a)
            z = r_min * np.sin(a)
            profile.append((r, z))
            
        return PrimitiveGenerator._revolve_profile(profile)

    @staticmethod
    def generate_closed_torus(major_radius, minor_radius):
        """
        Generates the convex hull of a torus (fat disk / rounded coin without inner hole),
        defined as Minkowski sum Disk(major_radius) (+) Sphere(minor_radius).
        """
        r_maj = max(float(major_radius), 0.001)
        r_min = max(float(minor_radius), 0.001)

        angles = np.linspace(0.5 * np.pi, -0.5 * np.pi, 17, endpoint=True)
        profile = [(0.0, r_min)]
        for a in angles:
            profile.append((r_maj + r_min * np.cos(a), r_min * np.sin(a)))
        profile.append((0.0, -r_min))
        return PrimitiveGenerator._revolve_profile(profile)

    @staticmethod
    def generate_truncated_cone(bottom_radius, top_radius, length_z):
        r_bot = max(float(bottom_radius), 0.0)
        r_top = max(float(top_radius), 0.0)
        hz = max(float(length_z), 0.001)
        
        if r_bot == 0.0 and r_top == 0.0:
            r_bot = 0.001
            
        # Tracing from Top Pole -> Top Edge -> Bottom Edge -> Bottom Pole
        profile = [
            (0.0, hz / 2.0),
            (r_top, hz / 2.0),
            (r_bot, -hz / 2.0),
            (0.0, -hz / 2.0)
        ]
        return PrimitiveGenerator._revolve_profile(profile)

    @staticmethod
    def generate_link(cyl_radius, sphere_radius, length_z):
        # Enforce that the spheres are always slightly thicker than the joining cylinder
        r_s = max(float(sphere_radius), 0.002)
        r_c = max(0.001, min(float(cyl_radius), r_s - 0.001))
        hz = max(float(length_z), 0.0)
        
        # Calculate exactly where the cylinder mathematically intersects the spheres
        h_int = np.sqrt(r_s**2 - r_c**2)
        
        # 1. Map the outer hull of the Top Sphere (stopping at intersection)
        phi_int_top = np.arctan2(r_c, -h_int)
        phi_top = np.linspace(0, phi_int_top, 16)
        top_r = r_s * np.sin(phi_top)
        top_z = (hz / 2.0) + r_s * np.cos(phi_top)
        
        # 2. Map the outer hull of the Bottom Sphere (starting at intersection)
        phi_int_bot = np.arctan2(r_c, h_int)
        phi_bot = np.linspace(phi_int_bot, np.pi, 16)
        bot_r = r_s * np.sin(phi_bot)
        bot_z = (-hz / 2.0) + r_s * np.cos(phi_bot)
        
        profile = []
        for r, z in zip(top_r, top_z): profile.append((r, z))
        # The straight vertical drop of the cylinder is implied by connecting top to bottom!
        for r, z in zip(bot_r, bot_z): profile.append((r, z))
        
        return PrimitiveGenerator._revolve_profile(profile)

    @staticmethod
    def generate_plane(length_x, width_y):
        """
        Generates a 2D visual quad in millimeters on local z = 0 with outward normal +Z.
        Dimensions are used strictly for viewport visualization; collision treats the plane
        as an infinite half-space (z_local <= 0 solid, z_local > 0 empty).
        """
        lx = max(float(length_x), 1.0)
        wy = max(float(width_y), 1.0)
        vertices = np.array([
            [-0.5 * lx, -0.5 * wy, 0.0],
            [ 0.5 * lx, -0.5 * wy, 0.0],
            [ 0.5 * lx,  0.5 * wy, 0.0],
            [-0.5 * lx,  0.5 * wy, 0.0],
        ], dtype=float)
        faces = np.array([[0, 1, 2], [0, 2, 3]], dtype=np.int64)
        return trimesh.Trimesh(vertices=vertices, faces=faces, process=False)

    @staticmethod
    def generate_plane_collision_slab(lateral_mm=10000.0, depth_mm=5000.0):
        """
        Closed solid half-space proxy (top face at z = 0, solid interior in [-depth_mm, 0])
        used when falling back to RegionContactGeometry against CAD meshes or general solids.
        """
        lat = max(float(lateral_mm), 100.0)
        dep = max(float(depth_mm), 100.0)
        slab = trimesh.creation.box(extents=[lat, lat, dep])
        slab.apply_translation([0.0, 0.0, -0.5 * dep])
        return slab


@dataclass
class PrimitiveSpec:
    """
    Parametric definition of a SimPhant geometric primitive.
    Dimensions in `params` are stored in millimeters (matching UI spinboxes and STL meshes).
    """
    kind: str
    params: Dict[str, float] = field(default_factory=dict)
    anchor_rf_name: str = ""
    target_rf_name: str = ""
    axis_idx: int = 2
    local_cog_offset_m: Tuple[float, float, float] = (0.0, 0.0, 0.0)

    def __post_init__(self):
        self.kind = str(self.kind).strip().lower()
        self.axis_idx = int(self.axis_idx)
        self.params = self._normalize_params(self.kind, self.params)

    @staticmethod
    def _normalize_params(kind: str, raw: Dict[str, float]) -> Dict[str, float]:
        p = dict(raw or {})
        if kind == "box":
            return {
                "length_x": max(float(p.get("length_x", 50.0)), 0.001),
                "width_y": max(float(p.get("width_y", 50.0)), 0.001),
                "height_z": max(float(p.get("height_z", 50.0)), 0.001),
            }
        if kind == "cylinder":
            r = float(p.get("radius", p.get("outer_radius", 25.0)))
            return {
                "radius": max(r, 0.001),
                "length_z": max(float(p.get("length_z", 50.0)), 0.001),
            }
        if kind == "tube":
            d1 = float(p.get("outer_radius", 25.0))
            d2 = float(p.get("inner_radius", 15.0))
            r_out = max(d1, d2)
            r_in = max(min(d1, d2), 0.001)
            if r_out - r_in < 0.001:
                r_out = r_in + 0.001
            return {
                "outer_radius": r_out,
                "inner_radius": r_in,
                "length_z": max(float(p.get("length_z", 50.0)), 0.001),
            }
        if kind == "sphere":
            return {"radius": max(float(p.get("radius", 25.0)), 0.001)}
        if kind == "prism":
            return {
                "n_sides": float(max(int(round(float(p.get("n_sides", 6)))), 3)),
                "circum_radius": max(float(p.get("circum_radius", 25.0)), 0.001),
                "length_z": max(float(p.get("length_z", 50.0)), 0.001),
            }
        if kind == "torus":
            r_maj = max(float(p.get("major_radius", 25.0)), 0.002)
            r_min = max(0.001, min(float(p.get("minor_radius", 10.0)), r_maj - 0.001))
            return {"major_radius": r_maj, "minor_radius": r_min}
        if kind == "closed_torus":
            return {
                "major_radius": max(float(p.get("major_radius", 25.0)), 0.001),
                "minor_radius": max(float(p.get("minor_radius", 10.0)), 0.001),
            }
        if kind == "truncated_cone":
            r_bot = max(float(p.get("bottom_radius", 25.0)), 0.0)
            r_top = max(float(p.get("top_radius", 15.0)), 0.0)
            if r_bot == 0.0 and r_top == 0.0:
                r_bot = 0.001
            return {
                "bottom_radius": r_bot,
                "top_radius": r_top,
                "length_z": max(float(p.get("length_z", 50.0)), 0.001),
            }
        if kind == "link":
            r_s = max(float(p.get("sphere_radius", 5.0)), 0.002)
            r_c = max(0.001, min(float(p.get("cyl_radius", 2.0)), r_s - 0.001))
            return {
                "cyl_radius": r_c,
                "sphere_radius": r_s,
                "length_z": max(float(p.get("length_z", 50.0)), 0.0),
            }
        if kind == "plane":
            return {
                "length_x": max(float(p.get("length_x", 200.0)), 1.0),
                "width_y": max(float(p.get("width_y", 200.0)), 1.0),
            }
        raise ValueError(f"Unsupported primitive kind: '{kind}'.")

    @classmethod
    def from_ui(
        cls,
        prim_type_text: str,
        d1: float,
        d2: float,
        d3: float,
        option_checked: bool = False,
        anchor_rf_name: str = "",
        target_rf_name: str = "",
        axis_idx: int = 2,
    ) -> "PrimitiveSpec":
        text = str(prim_type_text)
        if "Box" in text:
            kind = "box"
            params = {"length_x": d1, "width_y": d2, "height_z": d3}
        elif "Cylinder" in text or "Tube" in text:
            if option_checked:
                kind = "cylinder"
                params = {"radius": d1, "length_z": d3}
            else:
                kind = "tube"
                params = {"outer_radius": d1, "inner_radius": d2, "length_z": d3}
        elif "Sphere" in text:
            kind = "sphere"
            params = {"radius": d1}
        elif "Prism" in text:
            kind = "prism"
            params = {"n_sides": d1, "circum_radius": d2, "length_z": d3}
        elif "Torus" in text:
            kind = "closed_torus" if option_checked else "torus"
            params = {"major_radius": d1, "minor_radius": d2}
        elif "Cone" in text:
            kind = "truncated_cone"
            params = {"bottom_radius": d1, "top_radius": d2, "length_z": d3}
        elif "Link" in text:
            kind = "link"
            params = {"cyl_radius": d1, "sphere_radius": d2, "length_z": d3}
        elif "Plane" in text:
            kind = "plane"
            params = {"length_x": d1, "width_y": d2}
        else:
            raise ValueError(f"Unrecognized UI primitive type: '{prim_type_text}'.")

        return cls(
            kind=kind,
            params=params,
            anchor_rf_name=anchor_rf_name,
            target_rf_name=target_rf_name,
            axis_idx=axis_idx,
        )

    @property
    def is_plane(self) -> bool:
        return self.kind == "plane"

    def base_body_name(self) -> str:
        names = {
            "box": "Box",
            "tube": "Tube",
            "cylinder": "Cylinder",
            "sphere": "Sphere",
            "prism": "Prism",
            "torus": "Torus",
            "closed_torus": "ClosedTorus",
            "truncated_cone": "Cone",
            "link": "Link",
            "plane": "Plane",
        }
        return names.get(self.kind, "Prim")

    def ui_combo_index(self) -> int:
        mapping = {
            "box": 0,
            "tube": 1,
            "cylinder": 1,
            "sphere": 2,
            "prism": 3,
            "torus": 4,
            "closed_torus": 4,
            "truncated_cone": 5,
            "link": 6,
            "plane": 7,
        }
        return mapping[self.kind]

    def is_option_checked(self) -> bool:
        return self.kind in ("cylinder", "closed_torus")

    def ui_dimensions(self) -> Tuple[float, float, float]:
        p = self.params
        if self.kind == "box":
            return p["length_x"], p["width_y"], p["height_z"]
        if self.kind == "tube":
            return p["outer_radius"], p["inner_radius"], p["length_z"]
        if self.kind == "cylinder":
            return p["radius"], max(0.5 * p["radius"], 0.001), p["length_z"]
        if self.kind == "sphere":
            return p["radius"], 0.0, 0.0
        if self.kind == "prism":
            return float(int(round(p["n_sides"]))), p["circum_radius"], p["length_z"]
        if self.kind in ("torus", "closed_torus"):
            return p["major_radius"], p["minor_radius"], 0.0
        if self.kind == "truncated_cone":
            return p["bottom_radius"], p["top_radius"], p["length_z"]
        if self.kind == "link":
            return p["cyl_radius"], p["sphere_radius"], p["length_z"]
        if self.kind == "plane":
            return p["length_x"], p["width_y"], 0.0
        return 50.0, 50.0, 50.0

    def generate_mesh(self) -> trimesh.Trimesh:
        p = self.params
        if self.kind == "box":
            return PrimitiveGenerator.generate_box(p["length_x"], p["width_y"], p["height_z"])
        if self.kind == "tube":
            return PrimitiveGenerator.generate_tube(p["outer_radius"], p["inner_radius"], p["length_z"])
        if self.kind == "cylinder":
            return PrimitiveGenerator.generate_cylinder(p["radius"], p["length_z"])
        if self.kind == "sphere":
            return PrimitiveGenerator.generate_sphere(p["radius"])
        if self.kind == "prism":
            return PrimitiveGenerator.generate_prism(int(round(p["n_sides"])), p["circum_radius"], p["length_z"])
        if self.kind == "torus":
            return PrimitiveGenerator.generate_torus(p["major_radius"], p["minor_radius"])
        if self.kind == "closed_torus":
            return PrimitiveGenerator.generate_closed_torus(p["major_radius"], p["minor_radius"])
        if self.kind == "truncated_cone":
            return PrimitiveGenerator.generate_truncated_cone(p["bottom_radius"], p["top_radius"], p["length_z"])
        if self.kind == "link":
            return PrimitiveGenerator.generate_link(p["cyl_radius"], p["sphere_radius"], p["length_z"])
        if self.kind == "plane":
            return PrimitiveGenerator.generate_plane(p["length_x"], p["width_y"])
        raise ValueError(f"Unsupported primitive kind: '{self.kind}'.")

    def compute_local_mass_properties(
        self, density: float, raw_mesh_mm: trimesh.Trimesh = None
    ) -> Tuple[float, float, np.ndarray, np.ndarray]:
        """
        Computes (volume_m3, mass_kg, local_cog_m, principal_inertia_kgm2) in the canonical
        local primitive coordinate frame prior to global placement.
        """
        if self.kind == "plane" or density <= 0.0:
            return 0.0, 0.0, np.zeros(3, dtype=float), np.zeros(3, dtype=float)

        rho = float(density)
        p = self.params

        if self.kind == "box":
            lx = p["length_x"] / MM_TO_M
            wy = p["width_y"] / MM_TO_M
            hz = p["height_z"] / MM_TO_M
            vol = lx * wy * hz
            mass = vol * rho
            inertia = np.array([
                mass * (wy**2 + hz**2) / 12.0,
                mass * (lx**2 + hz**2) / 12.0,
                mass * (lx**2 + wy**2) / 12.0,
            ], dtype=float)
            return vol, mass, np.zeros(3, dtype=float), inertia

        if self.kind == "sphere":
            r = p["radius"] / MM_TO_M
            vol = (4.0 / 3.0) * np.pi * (r ** 3)
            mass = vol * rho
            inertia = np.full(3, 0.4 * mass * (r ** 2), dtype=float)
            return vol, mass, np.zeros(3, dtype=float), inertia

        if self.kind == "cylinder":
            r = p["radius"] / MM_TO_M
            h = p["length_z"] / MM_TO_M
            vol = np.pi * (r ** 2) * h
            mass = vol * rho
            ixy = mass * (3.0 * (r ** 2) + (h ** 2)) / 12.0
            iz = 0.5 * mass * (r ** 2)
            return vol, mass, np.zeros(3, dtype=float), np.array([ixy, ixy, iz], dtype=float)

        if self.kind == "tube":
            ro = p["outer_radius"] / MM_TO_M
            ri = p["inner_radius"] / MM_TO_M
            h = p["length_z"] / MM_TO_M
            vol = np.pi * (ro**2 - ri**2) * h
            mass = vol * rho
            ixy = mass * (3.0 * (ro**2 + ri**2) + (h ** 2)) / 12.0
            iz = 0.5 * mass * (ro**2 + ri**2)
            return vol, mass, np.zeros(3, dtype=float), np.array([ixy, ixy, iz], dtype=float)

        if self.kind == "torus":
            R = p["major_radius"] / MM_TO_M
            r = p["minor_radius"] / MM_TO_M
            vol = 2.0 * (np.pi ** 2) * R * (r ** 2)
            mass = vol * rho
            ixy = mass * (0.5 * (R ** 2) + 0.625 * (r ** 2))
            iz = mass * ((R ** 2) + 0.75 * (r ** 2))
            return vol, mass, np.zeros(3, dtype=float), np.array([ixy, ixy, iz], dtype=float)

        if self.kind == "closed_torus":
            R = p["major_radius"] / MM_TO_M
            r = p["minor_radius"] / MM_TO_M
            vol = np.pi * r * (2.0 * (R ** 2) + np.pi * R * r + (4.0 / 3.0) * (r ** 2))
            mass = vol * rho
            iz_unit = 0.5 * np.pi * (
                2.0 * (R ** 4) * r
                + 2.0 * np.pi * (R ** 3) * (r ** 2)
                + 8.0 * (R ** 2) * (r ** 3)
                + 1.5 * np.pi * R * (r ** 4)
                + (16.0 / 15.0) * (r ** 5)
            )
            int_z2_rho2 = (
                (2.0 / 3.0) * (R ** 2) * (r ** 3)
                + 0.25 * np.pi * R * (r ** 4)
                + (4.0 / 15.0) * (r ** 5)
            )
            ixy_unit = 0.5 * iz_unit + np.pi * int_z2_rho2
            return vol, mass, np.zeros(3, dtype=float), rho * np.array([ixy_unit, ixy_unit, iz_unit], dtype=float)

        if self.kind == "truncated_cone":
            r1 = p["bottom_radius"] / MM_TO_M
            r2 = p["top_radius"] / MM_TO_M
            h = p["length_z"] / MM_TO_M
            denom = r1**2 + r1 * r2 + r2**2
            vol = (np.pi * h / 3.0) * denom
            mass = vol * rho
            z_from_bot = h * (r1**2 + 2.0 * r1 * r2 + 3.0 * r2**2) / (4.0 * denom)
            z_cog = -0.5 * h + z_from_bot
            if abs(r1 - r2) > 1e-12:
                iz_unit = (3.0 * vol / 10.0) * (r1**5 - r2**5) / (r1**3 - r2**3)
            else:
                iz_unit = 0.5 * vol * (r1 ** 2)
            dr = r2 - r1
            int_u2_r2 = (h ** 3) * ((r1 ** 2) / 3.0 + 0.5 * r1 * dr + 0.2 * (dr ** 2))
            ix_bot_unit = 0.5 * iz_unit + np.pi * int_u2_r2
            ixy_unit = ix_bot_unit - vol * (z_from_bot ** 2)
            return (
                vol,
                mass,
                np.array([0.0, 0.0, z_cog], dtype=float),
                rho * np.array([ixy_unit, ixy_unit, iz_unit], dtype=float),
            )

        # Exact volume-integral fallback for polygonal Prism and spherical-ended Link
        mesh_mm = raw_mesh_mm if raw_mesh_mm is not None else self.generate_mesh()
        mesh_m = mesh_mm.copy()
        mesh_m.apply_scale(1.0 / MM_TO_M)
        if mesh_m.volume < 0.0:
            mesh_m.invert()
        mesh_m.density = rho
        vol = float(mesh_m.volume)
        mass = vol * rho
        cog = np.asarray(mesh_m.center_mass, dtype=float)
        cog[np.abs(cog) < 1e-14] = 0.0
        centered = mesh_m.copy()
        centered.apply_translation(-cog)
        centered.density = rho
        inertia_diag = np.diag(np.asarray(centered.moment_inertia, dtype=float)).copy()
        return vol, mass, cog, inertia_diag

    def summary_text(self) -> str:
        p = self.params
        if self.kind == "box":
            return f"Box ({p['length_x']:.2f} × {p['width_y']:.2f} × {p['height_z']:.2f} mm)"
        if self.kind == "cylinder":
            return f"Cylinder (R={p['radius']:.2f} mm, H={p['length_z']:.2f} mm)"
        if self.kind == "tube":
            return f"Tube (Ro={p['outer_radius']:.2f}, Ri={p['inner_radius']:.2f}, H={p['length_z']:.2f} mm)"
        if self.kind == "sphere":
            return f"Sphere (R={p['radius']:.2f} mm)"
        if self.kind == "prism":
            return f"Prism (n={int(round(p['n_sides']))}, R={p['circum_radius']:.2f} mm, H={p['length_z']:.2f} mm)"
        if self.kind == "torus":
            return f"Torus (R={p['major_radius']:.2f} mm, r={p['minor_radius']:.2f} mm)"
        if self.kind == "closed_torus":
            return f"Closed Torus (R={p['major_radius']:.2f} mm, r={p['minor_radius']:.2f} mm)"
        if self.kind == "truncated_cone":
            return f"Truncated Cone (Rb={p['bottom_radius']:.2f}, Rt={p['top_radius']:.2f}, H={p['length_z']:.2f} mm)"
        if self.kind == "link":
            return f"Link (Rc={p['cyl_radius']:.2f}, Rs={p['sphere_radius']:.2f}, L={p['length_z']:.2f} mm)"
        if self.kind == "plane":
            return f"Plane (Visual {p['length_x']:.2f} × {p['width_y']:.2f} mm, Infinite Collision)"
        return self.kind

    def clone(self) -> "PrimitiveSpec":
        return PrimitiveSpec(
            kind=self.kind,
            params=dict(self.params),
            anchor_rf_name=self.anchor_rf_name,
            target_rf_name=self.target_rf_name,
            axis_idx=self.axis_idx,
            local_cog_offset_m=tuple(float(v) for v in self.local_cog_offset_m),
        )

    def to_dict(self) -> dict:
        return {
            "kind": self.kind,
            "params": {k: float(v) for k, v in self.params.items()},
            "anchor_rf_name": self.anchor_rf_name,
            "target_rf_name": self.target_rf_name,
            "axis_idx": int(self.axis_idx),
            "local_cog_offset_m": [float(v) for v in self.local_cog_offset_m],
        }

    @classmethod
    def from_dict(cls, data: dict) -> "PrimitiveSpec":
        if not data:
            return None
        offset = data.get("local_cog_offset_m", [0.0, 0.0, 0.0])
        return cls(
            kind=data["kind"],
            params=data.get("params", {}),
            anchor_rf_name=data.get("anchor_rf_name", ""),
            target_rf_name=data.get("target_rf_name", ""),
            axis_idx=int(data.get("axis_idx", 2)),
            local_cog_offset_m=(float(offset[0]), float(offset[1]), float(offset[2])),
        )