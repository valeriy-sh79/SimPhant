# -*- coding: utf-8 -*-
# =============================================================================
#  SimPhant® — Multibody Dynamics Simulation Software
#  Version: 2026.12.0
#  Module: unit_collision.py
#  Description:
#      Defines the ContactPair class for handling collision interactions between rigid bodies, 
#      including normal and frictional forces using the Hunt-Crossley / Hertzian non-linear penalty model.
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
import trimesh
from contextlib import contextmanager
from time import perf_counter
from manifold3d import Error, Manifold, Mesh64
from trimesh.ray.ray_triangle import ray_triangle_candidates
from math_kernels import (
    box_plane_contact_numba,
    box_box_contact_numba,
    box_cylinder_contact_numba,
    box_closed_torus_contact_numba,
    cylinder_plane_contact_numba,
    closed_torus_plane_contact_numba,
    cylinder_cylinder_contact_numba,
    cylinder_closed_torus_contact_numba,
    closed_torus_closed_torus_contact_numba,
)

ANALYTICAL_DEPTH_TOL = 1e-12
MM_TO_M_SCALE = 0.001


@contextmanager
def _contact_stage(profile, key, exclude=None):
    if profile is None:
        yield
        return
    excluded_before = profile.get(exclude, 0.0)
    started = perf_counter()
    try:
        yield
    finally:
        elapsed = perf_counter() - started
        excluded = profile.get(exclude, 0.0) - excluded_before
        profile[key] = profile.get(key, 0.0) + elapsed - excluded


def empty_contact_manifold():
    return np.empty((0, 3)), np.empty((0, 3)), np.empty(0)


class ContactResolutionError(ValueError):
    """An overlap has no resolved single separating direction at this trial state."""


class RegionContactGeometry:
    """Cached closed solid and surface queries, expressed in local meters."""

    def __init__(self, mesh_mm, name):
        self.name = name
        self.mesh = mesh_mm.copy()
        if not self.mesh.is_volume or not np.all(np.isfinite(self.mesh.vertices)):
            raise ValueError(f"Contact geometry '{name}' must be a closed, consistently oriented solid.")
        self.mesh.apply_scale(0.001)
        self.origin = self.mesh.bounds.mean(axis=0)
        self.mesh.apply_translation(-self.origin)
        self.solid = Manifold(Mesh64(
            vert_properties=np.ascontiguousarray(self.mesh.vertices, dtype=np.float64),
            tri_verts=np.ascontiguousarray(self.mesh.faces, dtype=np.uint64),
        ))
        if self.solid.status() != Error.NoError or self.solid.is_empty():
            raise ValueError(f"Contact geometry '{name}' is not a valid Manifold solid: {self.solid.status()}.")
        self.surface_ids = np.unique(self.solid.to_mesh64().run_original_id)

    def _region_contact(self, region, tolerance, profile=None):
        """Measure opposite surface patches, without requiring an interior centroid."""
        mesh = region.to_mesh64()
        vertices = np.asarray(mesh.vert_properties[:, :3])
        origin = 0.5 * (vertices.min(axis=0) + vertices.max(axis=0))
        scale = float(np.ptp(vertices, axis=0).max())
        if scale <= tolerance:
            return None
        surface = trimesh.Trimesh(vertices=(vertices - origin) / scale,
                                  faces=mesh.tri_verts, process=False)
        owners = np.repeat(np.asarray(mesh.run_original_id), np.diff(mesh.run_index) // 3)
        self_faces = np.isin(owners, self.surface_ids)
        area_vectors = surface.face_normals * surface.area_faces[:, None]
        normal = -area_vectors[self_faces].sum(axis=0)
        magnitude = np.linalg.norm(normal)
        patch_area = surface.area_faces[self_faces].sum()
        if not np.any(self_faces) or np.all(self_faces) or magnitude <= 1e-8 * patch_area:
            raise ContactResolutionError(f"Unresolved or contained overlap on '{self.name}'.")
        normal /= magnitude
        facing = surface.face_normals @ normal
        if np.any(facing[self_faces] > 0.05) or np.any(facing[~self_faces] < -0.05):
            raise ContactResolutionError(f"Overlap wraps beyond a separating surface on '{self.name}'.")

        with _contact_stage(profile, 'ray_query_time'):
            samples = np.vstack((surface.vertices, surface.triangles_center))
            projected = samples @ normal
            rays = samples + (projected.min() - projected - 1.0)[:, None] * normal
            directions = np.tile(normal, (len(rays), 1))
            if profile is not None:
                profile['ray_queries'] = profile.get('ray_queries', 0) + 1
                profile['rays_total'] = profile.get('rays_total', 0) + len(rays)
            candidates, candidate_rays = ray_triangle_candidates(rays, directions, surface.triangles_tree)
            if profile is not None:
                profile['ray_candidates_total'] = profile.get('ray_candidates_total', 0) + len(candidates)
            locations, valid_planes = trimesh.intersections.planes_lines(
                surface.triangles[candidates, 0], surface.face_normals[candidates],
                rays[candidate_rays], directions[candidate_rays])
            candidates, candidate_rays = candidates[valid_planes], candidate_rays[valid_planes]
            try:
                with np.errstate(divide='raise', invalid='raise'):
                    barycentric = trimesh.triangles.points_to_barycentric(
                        surface.triangles[candidates], locations, method='cross')
            except FloatingPointError as exc:
                raise ContactResolutionError(f"Degenerate overlap triangles on '{self.name}'.") from exc
            hit = np.all((barycentric >= -1e-13) & (barycentric <= 1 + 1e-13), axis=1)
            face_ids, ray_ids = candidates[hit], candidate_rays[hit]
            if len(face_ids) < 2:
                raise ContactResolutionError(f"No opposing surface hits on '{self.name}'.")
            distances = (np.einsum('ij,ij->i', surface.triangles_center[face_ids] - rays[ray_ids],
                                   surface.face_normals[face_ids]) / facing[face_ids]
                         + rays[ray_ids] @ normal)
            order = np.lexsort((distances, ray_ids))
            ray_ids, distances, face_ids = ray_ids[order], distances[order], face_ids[order]
            valid = ((ray_ids[1:] == ray_ids[:-1]) & self_faces[face_ids[:-1]]
                     & ~self_faces[face_ids[1:]] & (facing[face_ids[:-1]] < 0)
                     & (facing[face_ids[1:]] > 0))
            if not np.any(valid):
                raise ContactResolutionError(f"No opposing surface interval on '{self.name}'.")
            depth = float(np.max(np.diff(distances)[valid])) * scale
        if depth <= tolerance:
            return None
        center = surface.center_mass * scale + origin
        if not np.all(np.isfinite(center)) or not np.isfinite(depth):
            raise ContactResolutionError(f"Non-finite overlap measurement on '{self.name}'.")
        return center, normal, depth

    def contact_regions(self, other, rotation, position, other_rotation, other_position, profile=None):
        """Return one common application point, normal on self, and depth per overlap volume."""
        relative_rotation = rotation.T @ other_rotation
        relative_position = (rotation.T @ (other_position - position)
                             + relative_rotation @ other.origin - self.origin)
        transform = np.column_stack((relative_rotation, relative_position))
        with _contact_stage(profile, 'boolean_time'):
            intersection = self.solid ^ other.solid.transform(transform)
            if intersection.status() != Error.NoError:
                raise ValueError(f"Contact intersection '{self.name}' / '{other.name}' failed: {intersection.status()}.")
            if intersection.is_empty():
                if profile is not None:
                    profile['empty_intersections'] = profile.get('empty_intersections', 0) + 1
                return empty_contact_manifold()

        with _contact_stage(profile, 'region_processing_time', exclude='ray_query_time'):
            tolerance = max(self.solid.get_tolerance(), other.solid.get_tolerance(), 1e-12)
            contacts = []
            for region in intersection.decompose():
                if region.volume() <= tolerance ** 3:
                    continue
                if profile is not None:
                    profile['regions_measured'] = profile.get('regions_measured', 0) + 1
                contact = self._region_contact(region, tolerance, profile)
                if contact is not None:
                    contacts.append(contact)
            if not contacts:
                return empty_contact_manifold()
            points, normals, depths = (np.asarray(values) for values in zip(*contacts))
            order = np.lexsort((points[:, 2], points[:, 1], points[:, 0]))
            world_origin = position + rotation @ self.origin
            return (np.ascontiguousarray(points[order] @ rotation.T + world_origin),
                    np.ascontiguousarray(normals[order] @ rotation.T),
                    np.ascontiguousarray(depths[order]))


def _single_contact_manifold(point, normal, depth):
    """Packs one global contact point, unit normal (pushing body_a away from body_b), and depth."""
    pts = np.empty((1, 3), dtype=np.float64)
    nrms = np.empty((1, 3), dtype=np.float64)
    deps = np.empty(1, dtype=np.float64)
    pts[0] = point
    nrms[0] = normal
    deps[0] = depth
    return pts, nrms, deps


def _reversed_contact(handler):
    """Adapts a (primary, secondary) handler to (secondary, primary) by negating the separating normal."""
    def _wrapped(body_a, body_b):
        pts, nrms, deps = handler(body_b, body_a)
        if len(deps) == 0:
            return pts, nrms, deps
        return pts, np.ascontiguousarray(-nrms), deps
    return _wrapped


def _contact_sphere_sphere(sph_a, sph_b):
    """Analytical contact between Sphere A and Sphere B."""
    r_a = sph_a.primitive_spec.params["radius"] * MM_TO_M_SCALE
    r_b = sph_b.primitive_spec.params["radius"] * MM_TO_M_SCALE
    r_sum = r_a + r_b

    d_vec = sph_a.cog - sph_b.cog
    dist_sq = float(np.dot(d_vec, d_vec))
    if dist_sq >= r_sum * r_sum:
        return empty_contact_manifold()

    dist = math.sqrt(dist_sq)
    depth = r_sum - dist
    if depth <= ANALYTICAL_DEPTH_TOL:
        return empty_contact_manifold()

    if dist <= abs(r_a - r_b) + ANALYTICAL_DEPTH_TOL or dist <= ANALYTICAL_DEPTH_TOL:
        raise ContactResolutionError(
            f"Unresolved or contained sphere overlap between '{sph_a.name}' and '{sph_b.name}'."
        )

    normal = d_vec / dist
    p_a = sph_a.cog - r_a * normal
    p_b = sph_b.cog + r_b * normal
    point = 0.5 * (p_a + p_b)
    return _single_contact_manifold(point, normal, depth)


def _contact_sphere_plane(sph, plane):
    """
    Analytical contact between a Sphere and an infinite half-space Plane.
    Plane local +Z points into empty space; (x - plane.cog) . n_plane <= 0 is solid.
    """
    r_s = sph.primitive_spec.params["radius"] * MM_TO_M_SCALE
    n_raw = plane.principal_axes[:, 2]
    n_len = float(np.linalg.norm(n_raw))
    if n_len <= 1e-12:
        raise ContactResolutionError(f"Degenerate normal vector on Plane '{plane.name}'.")
    normal = n_raw / n_len if abs(n_len - 1.0) > 1e-12 else n_raw.copy()

    signed_h = float(np.dot(sph.cog - plane.cog, normal))
    depth = r_s - signed_h
    if depth <= ANALYTICAL_DEPTH_TOL:
        return empty_contact_manifold()

    p_sphere = sph.cog - r_s * normal
    p_plane = sph.cog - signed_h * normal
    point = 0.5 * (p_sphere + p_plane)
    return _single_contact_manifold(point, normal, depth)


def _contact_sphere_box(sph, box):
    """Analytical contact between a Sphere and an oriented Box (face, edge, and corner regimes)."""
    r_s = sph.primitive_spec.params["radius"] * MM_TO_M_SCALE
    p_box = box.primitive_spec.params
    hx = 0.5 * p_box["length_x"] * MM_TO_M_SCALE
    hy = 0.5 * p_box["width_y"] * MM_TO_M_SCALE
    hz = 0.5 * p_box["height_z"] * MM_TO_M_SCALE

    A_b = box.principal_axes
    u = A_b.T @ (sph.cog - box.cog)

    qx = min(max(float(u[0]), -hx), hx)
    qy = min(max(float(u[1]), -hy), hy)
    qz = min(max(float(u[2]), -hz), hz)

    wx = float(u[0]) - qx
    wy = float(u[1]) - qy
    wz = float(u[2]) - qz
    dist_sq = wx * wx + wy * wy + wz * wz
    if dist_sq >= r_s * r_s:
        return empty_contact_manifold()

    far_sq = (abs(float(u[0])) + hx) ** 2 + (abs(float(u[1])) + hy) ** 2 + (abs(float(u[2])) + hz) ** 2
    if far_sq <= (r_s + ANALYTICAL_DEPTH_TOL) ** 2:
        raise ContactResolutionError(
            f"Unresolved containment of Box '{box.name}' inside Sphere '{sph.name}'."
        )

    dist = math.sqrt(dist_sq)
    depth = r_s - dist
    if depth <= ANALYTICAL_DEPTH_TOL:
        return empty_contact_manifold()

    if dist <= ANALYTICAL_DEPTH_TOL:
        mx = hx - abs(float(u[0]))
        my = hy - abs(float(u[1]))
        mz = hz - abs(float(u[2]))
        if min(mx, my, mz) > ANALYTICAL_DEPTH_TOL:
            raise ContactResolutionError(
                f"Overlap wraps beyond separating surface: Sphere '{sph.name}' center inside Box '{box.name}'."
            )
        n_loc = np.array([
            math.copysign(1.0, float(u[0])) if mx <= ANALYTICAL_DEPTH_TOL else 0.0,
            math.copysign(1.0, float(u[1])) if my <= ANALYTICAL_DEPTH_TOL else 0.0,
            math.copysign(1.0, float(u[2])) if mz <= ANALYTICAL_DEPTH_TOL else 0.0,
        ], dtype=np.float64)
        n_mag = float(np.linalg.norm(n_loc))
        if n_mag <= 1e-12:
            raise ContactResolutionError(f"Ambiguous surface normal between '{sph.name}' and '{box.name}'.")
        n_loc /= n_mag
    else:
        n_loc = np.array([wx / dist, wy / dist, wz / dist], dtype=np.float64)

    q_loc = np.array([qx, qy, qz], dtype=np.float64)
    p_s_loc = u - r_s * n_loc
    p_c_loc = 0.5 * (p_s_loc + q_loc)

    normal = A_b @ n_loc
    point = box.cog + A_b @ p_c_loc
    return _single_contact_manifold(point, normal, depth)


def _contact_sphere_cylinder(sph, cyl):
    """Analytical contact between a Sphere and a solid Cylinder (side barrel, flat caps, and rims)."""
    r_s = sph.primitive_spec.params["radius"] * MM_TO_M_SCALE
    r_c = cyl.primitive_spec.params["radius"] * MM_TO_M_SCALE
    hz = 0.5 * cyl.primitive_spec.params["length_z"] * MM_TO_M_SCALE

    A_c = cyl.principal_axes
    u = A_c.T @ (sph.cog - cyl.cog)
    ux, uy, uz = float(u[0]), float(u[1]), float(u[2])

    rho = math.hypot(ux, uy)
    rho_q = min(rho, r_c)
    z_q = min(max(uz, -hz), hz)

    dr = rho - rho_q
    dz = uz - z_q
    dist_sq = dr * dr + dz * dz
    if dist_sq >= r_s * r_s:
        return empty_contact_manifold()

    far_sq = (rho + r_c) ** 2 + (abs(uz) + hz) ** 2
    if far_sq <= (r_s + ANALYTICAL_DEPTH_TOL) ** 2:
        raise ContactResolutionError(
            f"Unresolved containment of Cylinder '{cyl.name}' inside Sphere '{sph.name}'."
        )

    dist = math.sqrt(dist_sq)
    depth = r_s - dist
    if depth <= ANALYTICAL_DEPTH_TOL:
        return empty_contact_manifold()

    if rho > 1e-15:
        er_x, er_y = ux / rho, uy / rho
    else:
        er_x, er_y = 1.0, 0.0

    if dist <= ANALYTICAL_DEPTH_TOL:
        m_rad = r_c - rho
        m_ax = hz - abs(uz)
        if min(m_rad, m_ax) > ANALYTICAL_DEPTH_TOL:
            raise ContactResolutionError(
                f"Overlap wraps beyond separating surface: Sphere '{sph.name}' center inside Cylinder '{cyl.name}'."
            )
        nr = 1.0 if (m_rad <= ANALYTICAL_DEPTH_TOL and rho > 1e-15) else 0.0
        nz = math.copysign(1.0, uz) if m_ax <= ANALYTICAL_DEPTH_TOL else 0.0
        n_mag = math.hypot(nr, nz)
        if n_mag <= 1e-12:
            raise ContactResolutionError(f"Ambiguous surface normal between '{sph.name}' and '{cyl.name}'.")
        nr /= n_mag
        nz /= n_mag
        n_loc = np.array([nr * er_x, nr * er_y, nz], dtype=np.float64)
    else:
        nr = dr / dist
        nz = dz / dist
        n_loc = np.array([nr * er_x, nr * er_y, nz], dtype=np.float64)

    q_loc = np.array([rho_q * er_x, rho_q * er_y, z_q], dtype=np.float64)
    p_s_loc = u - r_s * n_loc
    p_c_loc = 0.5 * (p_s_loc + q_loc)

    normal = A_c @ n_loc
    point = cyl.cog + A_c @ p_c_loc
    return _single_contact_manifold(point, normal, depth)


def _contact_sphere_closed_torus(sph, ctorus):
    """
    Analytical contact between a Sphere and a Closed Torus (convex hull of torus = Disk(R) (+) Sphere(r_min)).
    Seamlessly covers flat circular end-faces and the semicircular outer torus rim.
    """
    r_s = sph.primitive_spec.params["radius"] * MM_TO_M_SCALE
    r_maj = ctorus.primitive_spec.params["major_radius"] * MM_TO_M_SCALE
    r_min = ctorus.primitive_spec.params["minor_radius"] * MM_TO_M_SCALE
    r_sum = r_s + r_min

    A_t = ctorus.principal_axes
    u = A_t.T @ (sph.cog - ctorus.cog)
    ux, uy, uz = float(u[0]), float(u[1]), float(u[2])

    rho = math.hypot(ux, uy)
    rho_d = min(rho, r_maj)
    dr = rho - rho_d
    dz = uz

    dist_disk_sq = dr * dr + dz * dz
    if dist_disk_sq >= r_sum * r_sum:
        return empty_contact_manifold()

    far_dist = math.hypot(rho + r_maj, abs(dz)) + r_min
    if far_dist <= r_s + ANALYTICAL_DEPTH_TOL:
        raise ContactResolutionError(
            f"Unresolved containment of Closed Torus '{ctorus.name}' inside Sphere '{sph.name}'."
        )

    dist_disk = math.sqrt(dist_disk_sq)
    depth = r_sum - dist_disk
    if depth <= ANALYTICAL_DEPTH_TOL:
        return empty_contact_manifold()

    if dist_disk < r_min - ANALYTICAL_DEPTH_TOL or dist_disk <= ANALYTICAL_DEPTH_TOL:
        raise ContactResolutionError(
            f"Overlap wraps beyond separating surface: Sphere '{sph.name}' center inside Closed Torus '{ctorus.name}'."
        )

    if rho > 1e-15:
        er_x, er_y = ux / rho, uy / rho
    else:
        er_x, er_y = 1.0, 0.0

    nr = dr / dist_disk
    nz = dz / dist_disk
    n_loc = np.array([nr * er_x, nr * er_y, nz], dtype=np.float64)

    q_disk = np.array([rho_d * er_x, rho_d * er_y, 0.0], dtype=np.float64)
    p_t_loc = q_disk + r_min * n_loc
    p_s_loc = u - r_s * n_loc
    p_c_loc = 0.5 * (p_s_loc + p_t_loc)

    normal = A_t @ n_loc
    point = ctorus.cog + A_t @ p_c_loc
    return _single_contact_manifold(point, normal, depth)


def _contact_box_plane(box, plane):
    """
    Analytical contact between an oriented Box and an infinite half-space Plane.
    Uses exact support depth and exact 3D clipped-polyhedron volume centroid.
    """
    p_box = box.primitive_spec.params
    hx = 0.5 * p_box["length_x"] * MM_TO_M_SCALE
    hy = 0.5 * p_box["width_y"] * MM_TO_M_SCALE
    hz = 0.5 * p_box["height_z"] * MM_TO_M_SCALE

    n_raw = plane.principal_axes[:, 2]
    n_len = float(np.linalg.norm(n_raw))
    if n_len <= 1e-12:
        raise ContactResolutionError(f"Degenerate normal vector on Plane '{plane.name}'.")
    normal_glob = n_raw / n_len if abs(n_len - 1.0) > 1e-12 else n_raw.copy()

    A_b = box.principal_axes
    n_loc = A_b.T @ normal_glob
    signed_h = float(np.dot(box.cog - plane.cog, normal_glob))

    status, cx, cy, cz, depth = box_plane_contact_numba(
        hx, hy, hz, float(n_loc[0]), float(n_loc[1]), float(n_loc[2]), signed_h
    )
    if status == 0:
        return empty_contact_manifold()
    if status < 0:
        raise ContactResolutionError(
            f"Overlap wraps beyond separating surface between Box '{box.name}' and Plane '{plane.name}'."
        )
    point = box.cog + A_b @ np.array([cx, cy, cz], dtype=np.float64)
    return _single_contact_manifold(point, normal_glob, depth)


def _contact_box_box(box_a, box_b):
    """
    Analytical contact between two oriented Boxes via 15-axis SAT + 3D Sutherland-Hodgman
    intersection polyhedron volume centroid, area-weighted normal, and exact ray-interval depth.
    """
    pa = box_a.primitive_spec.params
    pb = box_b.primitive_spec.params
    hax = 0.5 * pa["length_x"] * MM_TO_M_SCALE
    hay = 0.5 * pa["width_y"] * MM_TO_M_SCALE
    haz = 0.5 * pa["height_z"] * MM_TO_M_SCALE
    hbx = 0.5 * pb["length_x"] * MM_TO_M_SCALE
    hby = 0.5 * pb["width_y"] * MM_TO_M_SCALE
    hbz = 0.5 * pb["height_z"] * MM_TO_M_SCALE

    A_a = box_a.principal_axes
    A_b = box_b.principal_axes
    R_ab = np.ascontiguousarray(A_a.T @ A_b, dtype=np.float64)
    t_ab = np.ascontiguousarray(A_a.T @ (box_b.cog - box_a.cog), dtype=np.float64)

    status, cx, cy, cz, nx, ny, nz, depth = box_box_contact_numba(
        hax, hay, haz, hbx, hby, hbz, R_ab, t_ab
    )
    if status == 0:
        return empty_contact_manifold()
    if status < 0:
        raise ContactResolutionError(
            f"Unresolved or wrapped overlap between Box '{box_a.name}' and Box '{box_b.name}'."
        )
    point = box_a.cog + A_a @ np.array([cx, cy, cz], dtype=np.float64)
    normal = A_a @ np.array([nx, ny, nz], dtype=np.float64)
    return _single_contact_manifold(point, normal, depth)


def _contact_box_cylinder(box, cyl):
    """
    Analytical contact between an oriented Box and a solid Cylinder across barrel, end-cap,
    rim, box-edge, and box-corner regimes.
    """
    pb = box.primitive_spec.params
    pc = cyl.primitive_spec.params
    hx = 0.5 * pb["length_x"] * MM_TO_M_SCALE
    hy = 0.5 * pb["width_y"] * MM_TO_M_SCALE
    hz = 0.5 * pb["height_z"] * MM_TO_M_SCALE
    r_cyl = pc["radius"] * MM_TO_M_SCALE
    hc_cyl = 0.5 * pc["length_z"] * MM_TO_M_SCALE

    A_b = box.principal_axes
    A_c = cyl.principal_axes
    R_bc = np.ascontiguousarray(A_b.T @ A_c, dtype=np.float64)
    cc = np.ascontiguousarray(A_b.T @ (cyl.cog - box.cog), dtype=np.float64)

    status, cx, cy, cz, nx, ny, nz, depth = box_cylinder_contact_numba(
        hx, hy, hz, r_cyl, hc_cyl, R_bc, cc
    )
    if status == 0:
        return empty_contact_manifold()
    if status < 0:
        raise ContactResolutionError(
            f"Unresolved or wrapped overlap between Box '{box.name}' and Cylinder '{cyl.name}'."
        )
    point = box.cog + A_b @ np.array([cx, cy, cz], dtype=np.float64)
    normal = A_b @ np.array([nx, ny, nz], dtype=np.float64)
    return _single_contact_manifold(point, normal, depth)


def _contact_box_closed_torus(box, ctorus):
    """
    Analytical contact between an oriented Box and a Closed Torus (Disk(R_maj) (+) Sphere(r_min)).
    """
    pb = box.primitive_spec.params
    pt = ctorus.primitive_spec.params
    hx = 0.5 * pb["length_x"] * MM_TO_M_SCALE
    hy = 0.5 * pb["width_y"] * MM_TO_M_SCALE
    hz = 0.5 * pb["height_z"] * MM_TO_M_SCALE
    r_maj = pt["major_radius"] * MM_TO_M_SCALE
    r_min = pt["minor_radius"] * MM_TO_M_SCALE

    A_b = box.principal_axes
    A_t = ctorus.principal_axes
    R_bt = np.ascontiguousarray(A_b.T @ A_t, dtype=np.float64)
    ct = np.ascontiguousarray(A_b.T @ (ctorus.cog - box.cog), dtype=np.float64)

    status, cx, cy, cz, nx, ny, nz, depth = box_closed_torus_contact_numba(
        hx, hy, hz, r_maj, r_min, R_bt, ct
    )
    if status == 0:
        return empty_contact_manifold()
    if status < 0:
        raise ContactResolutionError(
            f"Unresolved or wrapped overlap between Box '{box.name}' and Closed Torus '{ctorus.name}'."
        )
    point = box.cog + A_b @ np.array([cx, cy, cz], dtype=np.float64)
    normal = A_b @ np.array([nx, ny, nz], dtype=np.float64)
    return _single_contact_manifold(point, normal, depth)


def _contact_cylinder_plane(cyl, plane):
    """
    Analytical contact between an oriented Cylinder and a static infinite half-space Plane (+Z outward normal).
    """
    pc = cyl.primitive_spec.params
    r_cyl = pc["radius"] * MM_TO_M_SCALE
    hc = 0.5 * pc["length_z"] * MM_TO_M_SCALE

    n_raw = plane.principal_axes[:, 2]
    n_len = float(np.linalg.norm(n_raw))
    if n_len <= 1e-12:
        raise ContactResolutionError(f"Degenerate normal vector on Plane '{plane.name}'.")
    normal_glob = n_raw / n_len if abs(n_len - 1.0) > 1e-12 else n_raw.copy()

    A_c = cyl.principal_axes
    n_loc = A_c.T @ normal_glob
    signed_h = float(np.dot(cyl.cog - plane.cog, normal_glob))

    status, cx, cy, cz, depth = cylinder_plane_contact_numba(
        r_cyl, hc, float(n_loc[0]), float(n_loc[1]), float(n_loc[2]), signed_h
    )
    if status == 0:
        return empty_contact_manifold()
    if status < 0:
        raise ContactResolutionError(
            f"Overlap wraps beyond separating surface between Cylinder '{cyl.name}' and Plane '{plane.name}'."
        )
    point = cyl.cog + A_c @ np.array([cx, cy, cz], dtype=np.float64)
    return _single_contact_manifold(point, normal_glob, depth)


def _contact_closed_torus_plane(ctorus, plane):
    """
    Analytical contact between an oriented Closed Torus and a static infinite half-space Plane (+Z outward normal).
    """
    pt = ctorus.primitive_spec.params
    r_maj = pt["major_radius"] * MM_TO_M_SCALE
    r_min = pt["minor_radius"] * MM_TO_M_SCALE

    n_raw = plane.principal_axes[:, 2]
    n_len = float(np.linalg.norm(n_raw))
    if n_len <= 1e-12:
        raise ContactResolutionError(f"Degenerate normal vector on Plane '{plane.name}'.")
    normal_glob = n_raw / n_len if abs(n_len - 1.0) > 1e-12 else n_raw.copy()

    A_t = ctorus.principal_axes
    n_loc = A_t.T @ normal_glob
    signed_h = float(np.dot(ctorus.cog - plane.cog, normal_glob))

    status, cx, cy, cz, depth = closed_torus_plane_contact_numba(
        r_maj, r_min, float(n_loc[0]), float(n_loc[1]), float(n_loc[2]), signed_h
    )
    if status == 0:
        return empty_contact_manifold()
    if status < 0:
        raise ContactResolutionError(
            f"Overlap wraps beyond separating surface between Closed Torus '{ctorus.name}' and Plane '{plane.name}'."
        )
    point = ctorus.cog + A_t @ np.array([cx, cy, cz], dtype=np.float64)
    return _single_contact_manifold(point, normal_glob, depth)


def _contact_cylinder_cylinder(cyl_a, cyl_b):
    """
    Analytical contact between two oriented Cylinders via S^2 support MTV + analytical ray-interval integration.
    """
    pa = cyl_a.primitive_spec.params
    pb = cyl_b.primitive_spec.params
    r_a = pa["radius"] * MM_TO_M_SCALE
    h_a = 0.5 * pa["length_z"] * MM_TO_M_SCALE
    r_b = pb["radius"] * MM_TO_M_SCALE
    h_b = 0.5 * pb["length_z"] * MM_TO_M_SCALE

    A_a = cyl_a.principal_axes
    A_b = cyl_b.principal_axes
    R_ab = np.ascontiguousarray(A_a.T @ A_b, dtype=np.float64)
    c_b = np.ascontiguousarray(A_a.T @ (cyl_b.cog - cyl_a.cog), dtype=np.float64)

    status, cx, cy, cz, nx, ny, nz, depth = cylinder_cylinder_contact_numba(
        r_a, h_a, r_b, h_b, R_ab, c_b
    )
    if status == 0:
        return empty_contact_manifold()
    if status < 0:
        raise ContactResolutionError(
            f"Unresolved or wrapped overlap between Cylinder '{cyl_a.name}' and Cylinder '{cyl_b.name}'."
        )
    point = cyl_a.cog + A_a @ np.array([cx, cy, cz], dtype=np.float64)
    normal = A_a @ np.array([nx, ny, nz], dtype=np.float64)
    return _single_contact_manifold(point, normal, depth)


def _contact_cylinder_closed_torus(cyl, ctorus):
    """
    Analytical contact between an oriented Cylinder and a Closed Torus (Disk(R_maj) (+) Sphere(r_min)).
    """
    pc = cyl.primitive_spec.params
    pt = ctorus.primitive_spec.params
    r_cyl = pc["radius"] * MM_TO_M_SCALE
    hc = 0.5 * pc["length_z"] * MM_TO_M_SCALE
    r_maj = pt["major_radius"] * MM_TO_M_SCALE
    r_min = pt["minor_radius"] * MM_TO_M_SCALE

    A_c = cyl.principal_axes
    A_t = ctorus.principal_axes
    R_ct = np.ascontiguousarray(A_c.T @ A_t, dtype=np.float64)
    ct = np.ascontiguousarray(A_c.T @ (ctorus.cog - cyl.cog), dtype=np.float64)

    status, cx, cy, cz, nx, ny, nz, depth = cylinder_closed_torus_contact_numba(
        r_cyl, hc, r_maj, r_min, R_ct, ct
    )
    if status == 0:
        return empty_contact_manifold()
    if status < 0:
        raise ContactResolutionError(
            f"Unresolved or wrapped overlap between Cylinder '{cyl.name}' and Closed Torus '{ctorus.name}'."
        )
    point = cyl.cog + A_c @ np.array([cx, cy, cz], dtype=np.float64)
    normal = A_c @ np.array([nx, ny, nz], dtype=np.float64)
    return _single_contact_manifold(point, normal, depth)


def _contact_closed_torus_closed_torus(torus_a, torus_b):
    """
    Analytical contact between two oriented Closed Tori via exact 3D Disk-Disk closest distance.
    """
    pa = torus_a.primitive_spec.params
    pb = torus_b.primitive_spec.params
    r_maj_a = pa["major_radius"] * MM_TO_M_SCALE
    r_min_a = pa["minor_radius"] * MM_TO_M_SCALE
    r_maj_b = pb["major_radius"] * MM_TO_M_SCALE
    r_min_b = pb["minor_radius"] * MM_TO_M_SCALE

    A_a = torus_a.principal_axes
    A_b = torus_b.principal_axes
    R_ab = np.ascontiguousarray(A_a.T @ A_b, dtype=np.float64)
    c_b = np.ascontiguousarray(A_a.T @ (torus_b.cog - torus_a.cog), dtype=np.float64)

    status, cx, cy, cz, nx, ny, nz, depth = closed_torus_closed_torus_contact_numba(
        r_maj_a, r_min_a, r_maj_b, r_min_b, R_ab, c_b
    )
    if status == 0:
        return empty_contact_manifold()
    if status < 0:
        raise ContactResolutionError(
            f"Unresolved or wrapped overlap between Closed Torus '{torus_a.name}' and Closed Torus '{torus_b.name}'."
        )
    point = torus_a.cog + A_a @ np.array([cx, cy, cz], dtype=np.float64)
    normal = A_a @ np.array([nx, ny, nz], dtype=np.float64)
    return _single_contact_manifold(point, normal, depth)


ANALYTICAL_CONTACT_DISPATCH = {
    ("sphere", "sphere"): _contact_sphere_sphere,
    ("sphere", "plane"): _contact_sphere_plane,
    ("plane", "sphere"): _reversed_contact(_contact_sphere_plane),
    ("sphere", "box"): _contact_sphere_box,
    ("box", "sphere"): _reversed_contact(_contact_sphere_box),
    ("sphere", "cylinder"): _contact_sphere_cylinder,
    ("cylinder", "sphere"): _reversed_contact(_contact_sphere_cylinder),
    ("sphere", "closed_torus"): _contact_sphere_closed_torus,
    ("closed_torus", "sphere"): _reversed_contact(_contact_sphere_closed_torus),
    ("box", "plane"): _contact_box_plane,
    ("plane", "box"): _reversed_contact(_contact_box_plane),
    ("box", "box"): _contact_box_box,
    ("box", "cylinder"): _contact_box_cylinder,
    ("cylinder", "box"): _reversed_contact(_contact_box_cylinder),
    ("box", "closed_torus"): _contact_box_closed_torus,
    ("closed_torus", "box"): _reversed_contact(_contact_box_closed_torus),
    ("cylinder", "plane"): _contact_cylinder_plane,
    ("plane", "cylinder"): _reversed_contact(_contact_cylinder_plane),
    ("closed_torus", "plane"): _contact_closed_torus_plane,
    ("plane", "closed_torus"): _reversed_contact(_contact_closed_torus_plane),
    ("cylinder", "cylinder"): _contact_cylinder_cylinder,
    ("cylinder", "closed_torus"): _contact_cylinder_closed_torus,
    ("closed_torus", "cylinder"): _reversed_contact(_contact_cylinder_closed_torus),
    ("closed_torus", "closed_torus"): _contact_closed_torus_closed_torus,
}


def supports_native_contact(body_a, body_b) -> bool:
    """Returns True if both bodies are parametric primitives with a registered analytical contact handler."""
    spec_a = getattr(body_a, "primitive_spec", None)
    spec_b = getattr(body_b, "primitive_spec", None)
    if spec_a is None or spec_b is None:
        return False
    return (spec_a.kind, spec_b.kind) in ANALYTICAL_CONTACT_DISPATCH


def evaluate_analytical_contact(body_a, body_b):
    """Evaluates exact analytical contact manifold (points_glob, normals_glob, depths) for supported primitive pairs."""
    spec_a = getattr(body_a, "primitive_spec", None)
    spec_b = getattr(body_b, "primitive_spec", None)
    if spec_a is None or spec_b is None:
        raise ValueError("Analytical contact requires parametric primitives on both bodies.")
    handler = ANALYTICAL_CONTACT_DISPATCH.get((spec_a.kind, spec_b.kind))
    if handler is None:
        raise ValueError(
            f"No analytical contact handler registered for ({spec_a.kind}, {spec_b.kind})."
        )
    return handler(body_a, body_b)


class ContactPair:
    """ 
    Nonlinear penalty stiffness and linear-ramped damping per solid overlap region.
    Supports both master CAD-mesh solid intersection and optional analytical Native Geometry mode.
    """
    def __init__(self, name, body_i, body_j, stiffness_ui, exponent, damping_ui, 
                 friction_enabled=False, mu=0.3, slip_tol_ui=10.0, mesh_mode=0,
                 symmetric_contact_search=True, contact_candidate_reduction_enabled=True,
                 d_max_ui=0.1, use_native_geometry=False):
        self.name = name
        self.body_i = body_i
        self.body_j = body_j
        self.use_native_geometry = bool(use_native_geometry)
        
        self.exponent = exponent
        
        # ==========================================
        # --- NORMAL FORCE UNIT CONVERSIONS ---
        # ==========================================
        # Stiffness: UI (N/mm^n) -> Solver SI (N/m^n)
        self.stiffness = stiffness_ui * (1000.0 ** self.exponent) 
        
        # Damping: UI (N/(mm/s)) -> Solver SI (N/(m/s))
        self.damping = damping_ui * 1000.0 
        
        # ==========================================
        # --- FRICTION PROPERTIES ---
        # ==========================================
        self.friction_enabled = friction_enabled
        self.mu = mu
        
        # Slip Tolerance: UI (mm/s) -> Solver SI (m/s)
        self.slip_tolerance = slip_tol_ui / 1000.0 
        
        # --- Store the Mesh Simplification Mode ---
        self.mesh_mode = mesh_mode # <--- Changed here (0=Standard, 1=Fine, 2=Decimate, 3=ConvexHull)
        
        # Legacy project fields; region contact does not use vertex-search tuning.
        self.symmetric_contact_search = symmetric_contact_search
        self.contact_candidate_reduction_enabled = contact_candidate_reduction_enabled
        
        # Penetration Depth (d_max): UI (mm) -> Solver SI (m).
        # Damping coefficient ramps 0 -> damping over [0, d_max], then saturates (ADAMS IMPACT model).
        self.d_max_m = d_max_ui / 1000.0
        
        # Trackers for the CSV
        self.current_F_spring = 0.0
        self.current_F_damp = 0.0
        self.current_F_total = 0.0
        self.current_F_friction = 0.0 
        
        self.enabled = True
        self.tree_item = None