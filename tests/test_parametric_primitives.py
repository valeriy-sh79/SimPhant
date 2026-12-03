import os
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import numpy as np
import pyvista as pv
from scipy.spatial.transform import Rotation

from integrators import SciPyIntegrator
from unit_collision import (
    ContactPair,
    ContactResolutionError,
    RegionContactGeometry,
    evaluate_analytical_contact,
    supports_native_contact,
)
from unit_forces import Force, ForceFrame, ForceType
from unit_joints import Joint, JointType
from unit_kinematics import RFrame
from unit_primitives import PrimitiveGenerator, PrimitiveSpec
from unit_project import ProjectManager
from unit_rigidbody import DEFAULT_DENSITY, RigidBody
from unit_solver import MBSolver


def _to_pv_mesh(mesh_3d):
    faces_padded = np.insert(mesh_3d.faces, 0, 3, axis=1)
    return pv.PolyData(mesh_3d.vertices, faces_padded.flatten()).clean().compute_normals(
        split_vertices=True, feature_angle=60
    )


def _make_primitive_body(name, spec, pos_m=None, rot_3x3=None, density=DEFAULT_DENSITY):
    raw_geom = spec.generate_mesh()
    pv_mesh = _to_pv_mesh(raw_geom)
    body = RigidBody(
        name=name,
        raw_geom=raw_geom,
        block_mesh=pv_mesh,
        actor=None,
        tree_item=None,
        density=density,
        primitive_spec=spec,
    )
    body.center_and_align_mesh()
    if rot_3x3 is not None:
        body.principal_axes = np.asarray(rot_3x3, dtype=float)
    origin = np.zeros(3) if pos_m is None else np.asarray(pos_m, dtype=float)
    body.cog = origin + body.principal_axes @ np.asarray(spec.local_cog_offset_m, dtype=float)
    if not body.is_static:
        body.sync_inertia_to_orientation()
    return body


class ParametricPrimitivesTests(unittest.TestCase):
    def test_all_solid_primitives_build_watertight_manifold_geometries(self):
        ui_cases = [
            ("Box", 50.0, 40.0, 30.0, False, "box"),
            ("Cylinder / Tube", 25.0, 15.0, 50.0, False, "tube"),
            ("Cylinder / Tube", 25.0, 15.0, 50.0, True, "cylinder"),
            ("Sphere", 25.0, 0.0, 0.0, False, "sphere"),
            ("Uniform n-sided Prism", 6.0, 25.0, 50.0, False, "prism"),
            ("Torus", 25.0, 10.0, 0.0, False, "torus"),
            ("Torus", 25.0, 10.0, 0.0, True, "closed_torus"),
            ("Truncated Cone", 25.0, 15.0, 50.0, False, "truncated_cone"),
            ("Link", 2.0, 5.0, 50.0, False, "link"),
        ]
        for ui_label, d1, d2, d3, opt, expected_kind in ui_cases:
            spec = PrimitiveSpec.from_ui(ui_label, d1, d2, d3, option_checked=opt)
            self.assertEqual(spec.kind, expected_kind)
            mesh = spec.generate_mesh()
            self.assertTrue(mesh.is_watertight, f"{expected_kind} must be watertight")
            self.assertTrue(mesh.is_volume, f"{expected_kind} must be a closed volume")
            rcg = RegionContactGeometry(mesh, expected_kind)
            self.assertIsNotNone(rcg.solid)

            roundtrip = PrimitiveSpec.from_dict(spec.to_dict())
            self.assertEqual(roundtrip.kind, spec.kind)
            self.assertEqual(roundtrip.params, spec.params)
            self.assertEqual(roundtrip.is_option_checked(), opt)

    def test_rebuild_from_primitive_updates_mass_inertia_and_invalidates_cache(self):
        rot = Rotation.from_euler("xyz", [25.0, -15.0, 40.0], degrees=True).as_matrix()
        tube_spec = PrimitiveSpec.from_ui(
            "Cylinder / Tube", 25.0, 15.0, 50.0, option_checked=False, anchor_rf_name="Global_RF", axis_idx=1
        )
        body = _make_primitive_body("Tube_1", tube_spec, pos_m=[0.1, -0.2, 0.3], rot_3x3=rot)

        # Pre-populate a collision cache to confirm rebuild invalidates it
        body.collision_regions_mode_0 = RegionContactGeometry(body.raw_geom, body.name)
        old_mass = body.mass
        old_axes = body.principal_axes.copy()
        old_cog = body.cog.copy()

        # Toggle option ON (Tube -> Solid Cylinder) and enlarge radius/height
        cyl_spec = PrimitiveSpec.from_ui(
            "Cylinder / Tube", 30.0, 15.0, 80.0, option_checked=True, anchor_rf_name="Global_RF", axis_idx=1
        )
        delta_cog = body.rebuild_from_primitive(cyl_spec)
        np.testing.assert_allclose(delta_cog, 0.0, atol=1e-15)
        np.testing.assert_allclose(body.principal_axes, old_axes, atol=1e-15)
        np.testing.assert_allclose(body.cog, old_cog, atol=1e-15)
        self.assertFalse(hasattr(body, "collision_regions_mode_0"))

        expected_vol = np.pi * (0.03 ** 2) * 0.08
        expected_mass = expected_vol * DEFAULT_DENSITY
        self.assertGreater(body.mass, old_mass)
        self.assertAlmostEqual(body.volume, expected_vol, places=12)
        self.assertAlmostEqual(body.mass, expected_mass, places=9)
        self.assertAlmostEqual(body.math_error, 0.0, places=15)
        np.testing.assert_allclose(body.local_aabb_half_extents, [0.03, 0.03, 0.04], rtol=1e-3, atol=1e-4)

    def test_asymmetric_box_and_cone_resizing_preserve_orientation_and_anchor(self):
        rot = Rotation.from_euler("xyz", [10.0, 35.0, -20.0], degrees=True).as_matrix()
        box_spec = PrimitiveSpec.from_ui("Box", 60.0, 40.0, 30.0)
        box = _make_primitive_body("Box_1", box_spec, pos_m=[0.2, 0.1, 0.0], rot_3x3=rot)
        axes_before = box.principal_axes.copy()
        cog_before = box.cog.copy()

        # Swap longest and shortest box dimensions; local axes must not flip
        box.rebuild_from_primitive(PrimitiveSpec.from_ui("Box", 20.0, 90.0, 50.0))
        np.testing.assert_allclose(box.principal_axes, axes_before, atol=1e-15)
        np.testing.assert_allclose(box.cog, cog_before, atol=1e-15)

        # Truncated cone: geometric mid-height remains anchored while CoG shifts along local Z
        anchor = np.array([0.0, 0.0, 0.5])
        cone_spec = PrimitiveSpec.from_ui("Truncated Cone", 30.0, 10.0, 60.0)
        cone = _make_primitive_body("Cone_1", cone_spec, pos_m=anchor, rot_3x3=rot)
        geom_center_before = cone.cog - cone.principal_axes @ np.asarray(cone.primitive_spec.local_cog_offset_m)
        np.testing.assert_allclose(geom_center_before, anchor, atol=1e-15)

        cone.rebuild_from_primitive(PrimitiveSpec.from_ui("Truncated Cone", 10.0, 30.0, 60.0))
        geom_center_after = cone.cog - cone.principal_axes @ np.asarray(cone.primitive_spec.local_cog_offset_m)
        np.testing.assert_allclose(geom_center_after, anchor, atol=1e-15)
        self.assertGreater(cone.primitive_spec.local_cog_offset_m[2], 0.0)

    def test_infinite_plane_is_static_and_collides_far_outside_visual_bounds(self):
        ground = RigidBody("Ground", None, None, None, None, is_ground=True)
        # Visual plane is only 40 x 40 mm at the origin, but sphere drops at X=+4.5 m, Y=-2.5 m!
        plane_spec = PrimitiveSpec.from_ui("Plane", 40.0, 40.0, 0.0)
        plane = _make_primitive_body("Plane_1", plane_spec, pos_m=[0.0, 0.0, 0.0])
        self.assertTrue(plane.is_plane)
        self.assertTrue(plane.is_static)

        sphere_spec = PrimitiveSpec.from_ui("Sphere", 25.0, 0.0, 0.0)
        ball = _make_primitive_body("Sphere_1", sphere_spec, pos_m=[4.5, -2.5, 0.030])

        with patch.object(Force, "create_visuals", lambda self: None):
            grav = Force(
                name="Grav_Sphere_1",
                force_type=ForceType.FORCE,
                parent_body=ball,
                fixed_in=ForceFrame.SPACE_FIXED,
                position=[0.0, 0.0, 0.0],
                vector=[0.0, 0.0, -9.81],
                plotter=None,
            )
            grav.is_gravity = True
            grav.base_vector = np.array([0.0, 0.0, -9.81])

        cp = ContactPair("ball-plane", ball, plane, stiffness_ui=2000.0, exponent=1.5, damping_ui=0.0)
        bodies = {"Ground": ground, "Plane_1": plane, "Sphere_1": ball}
        solver = MBSolver(bodies, [grav], [], contact_pairs=[cp])

        self.assertEqual([b.name for b in solver.moving_bodies], ["Sphere_1"])
        history = solver.run_simulation(0.08, 0.002, integrator=SciPyIntegrator("RK45", rtol=1e-6, atol=1e-8))

        z_traj = history[:, 2]
        vz_traj = history[:, 9]
        self.assertLess(float(np.min(z_traj)), 0.025)
        self.assertGreater(float(np.min(z_traj)), 0.022)
        self.assertGreater(float(np.max(vz_traj)), 0.25)
        np.testing.assert_allclose(plane.cog, [0.0, 0.0, 0.0], atol=1e-15)
        np.testing.assert_allclose(plane.velocity, [0.0, 0.0, 0.0], atol=1e-15)

    def test_tilted_plane_deflects_along_plane_normal(self):
        ground = RigidBody("Ground", None, None, None, None, is_ground=True)
        tilt = Rotation.from_euler("y", 30.0, degrees=True).as_matrix()  # +Z normal tilts toward +X
        plane = _make_primitive_body("Plane_Tilted", PrimitiveSpec.from_ui("Plane", 80.0, 80.0, 0.0), rot_3x3=tilt)
        n_plane = plane.principal_axes[:, 2]
        ball = _make_primitive_body(
            "Sphere_1",
            PrimitiveSpec.from_ui("Sphere", 20.0, 0.0, 0.0),
            pos_m=0.024 * n_plane,
        )
        cp = ContactPair("ball-tilted-plane", ball, plane, stiffness_ui=1500.0, exponent=1.5, damping_ui=2.0)
        solver = MBSolver({"Ground": ground, "Plane_Tilted": plane, "Sphere_1": ball}, [], [], contact_pairs=[cp])
        solver.prepare_runtime_evaluation_state()
        # Penetrate 0.5 mm into the tilted plane
        ball.cog = 0.0195 * n_plane
        y0 = solver.pack_state()
        dy = solver.evaluate_derivatives(0.0, y0)
        accel = dy[7:10]
        accel_dir = accel / np.linalg.norm(accel)
        np.testing.assert_allclose(accel_dir, n_plane, atol=1e-6)

    def test_project_save_and_load_roundtrips_parametric_primitives_and_plane(self):
        ground = RigidBody("Ground", None, None, None, None, is_ground=True)
        cyl = _make_primitive_body(
            "Cylinder_1",
            PrimitiveSpec.from_ui("Cylinder / Tube", 20.0, 10.0, 60.0, option_checked=True, anchor_rf_name="Global_RF"),
            pos_m=[0.0, 0.0, 0.1],
        )
        ct = _make_primitive_body(
            "ClosedTorus_1",
            PrimitiveSpec.from_ui("Torus", 25.0, 8.0, 0.0, option_checked=True, anchor_rf_name="Global_RF"),
            pos_m=[0.1, 0.0, 0.2],
        )
        plane = _make_primitive_body(
            "Plane_1",
            PrimitiveSpec.from_ui("Plane", 250.0, 180.0, 0.0, anchor_rf_name="Global_RF", axis_idx=2),
            pos_m=[0.0, 0.0, 0.0],
        )
        sph = _make_primitive_body(
            "Sphere_1",
            PrimitiveSpec.from_ui("Sphere", 18.0, 0.0, 0.0, anchor_rf_name="Global_RF"),
            pos_m=[0.0, 0.0, 0.25],
        )
        cp_native = ContactPair("sph-cyl", sph, cyl, stiffness_ui=1000.0, exponent=1.5, damping_ui=2.0, use_native_geometry=True)

        def _text_box(val="0"):
            box = MagicMock()
            box.text.return_value = str(val)
            return box

        def _combo(idx=0):
            cmb = MagicMock()
            cmb.currentIndex.return_value = idx
            return cmb

        ui_mock = MagicMock()
        ui_mock.Edit_GravityX = _text_box("0")
        ui_mock.Edit_GravityY = _text_box("0")
        ui_mock.Edit_GravityZ = _text_box("-9.81")
        ui_mock.Edit_SimulationTime = _text_box("1.0")
        ui_mock.Edit_StepsPerSec = _text_box("500")
        ui_mock.Edit_Alpha_Beta = _text_box("50")
        ui_mock.cmbSolverCompliance = _combo(0)
        ui_mock.cmbSolverMethod = _combo(4)
        ui_mock.cmbRtol = _combo(1)
        ui_mock.cmbAtol = _combo(2)
        ui_mock.cmbMaxStep = _combo(0)

        save_app = SimpleNamespace(
            working_dir=None,
            physics_bodies={"Ground": ground, "Cylinder_1": cyl, "ClosedTorus_1": ct, "Plane_1": plane, "Sphere_1": sph},
            rframes=[],
            forces_list=[],
            joints_list=[],
            springs_list=[],
            bushings_list=[],
            contact_pairs=[cp_native],
            gear_pairs_list=[],
            motions_list=[],
            solver=None,
            ui=ui_mock,
        )

        load_app = SimpleNamespace(
            working_dir=None,
            body_counter=0,
            global_gravity=np.zeros(3),
            physics_bodies={"Ground": RigidBody("Ground", None, None, None, None, is_ground=True)},
            rframes=[],
            forces_list=[],
            joints_list=[],
            springs_list=[],
            bushings_list=[],
            contact_pairs=[],
            gear_pairs_list=[],
            motions_list=[],
            plotter=MagicMock(),
            node_bodies=None,
            node_rframes=None,
            node_forces=None,
            node_joints=None,
            node_springs=None,
            node_bushings=None,
            node_contacts=None,
            node_gear_pairs=None,
            node_motions=None,
            update_rframe_scales=lambda: None,
            ui=save_app.ui,
        )

        with tempfile.TemporaryDirectory() as tmpdir:
            mbd_path = os.path.join(tmpdir, "prims_roundtrip.mbd")
            ProjectManager.save_project(save_app, mbd_path)
            with patch("PySide6.QtWidgets.QTreeWidgetItem", return_value=MagicMock()), patch.object(
                RFrame, "create_visuals", lambda self: None
            ):
                ProjectManager.load_project(load_app, mbd_path)

        self.assertEqual(load_app.physics_bodies["Cylinder_1"].primitive_spec.kind, "cylinder")
        self.assertAlmostEqual(load_app.physics_bodies["Cylinder_1"].mass, cyl.mass, places=9)
        self.assertEqual(load_app.physics_bodies["ClosedTorus_1"].primitive_spec.kind, "closed_torus")
        self.assertAlmostEqual(load_app.physics_bodies["ClosedTorus_1"].mass, ct.mass, places=9)
        loaded_plane = load_app.physics_bodies["Plane_1"]
        self.assertTrue(loaded_plane.is_plane)
        self.assertTrue(loaded_plane.is_static)
        self.assertEqual(loaded_plane.primitive_spec.params["length_x"], 250.0)
        self.assertEqual(loaded_plane.primitive_spec.params["width_y"], 180.0)
        self.assertEqual(len(load_app.contact_pairs), 1)
        self.assertTrue(load_app.contact_pairs[0].use_native_geometry)


class SphereAnalyticalContactTests(unittest.TestCase):
    def test_supports_native_contact_matches_sphere_scope(self):
        sphere = _make_primitive_body("S", PrimitiveSpec.from_ui("Sphere", 20.0, 0.0, 0.0))
        plane = _make_primitive_body("P", PrimitiveSpec.from_ui("Plane", 100.0, 100.0, 0.0))
        box = _make_primitive_body("B", PrimitiveSpec.from_ui("Box", 40.0, 40.0, 40.0))
        cyl = _make_primitive_body("C", PrimitiveSpec.from_ui("Cylinder / Tube", 20.0, 10.0, 50.0, option_checked=True))
        ct = _make_primitive_body("CT", PrimitiveSpec.from_ui("Torus", 25.0, 8.0, 0.0, option_checked=True))
        tube = _make_primitive_body("T", PrimitiveSpec.from_ui("Cylinder / Tube", 20.0, 10.0, 50.0, option_checked=False))
        torus = _make_primitive_body("TR", PrimitiveSpec.from_ui("Torus", 25.0, 8.0, 0.0, option_checked=False))
        cone = _make_primitive_body("CN", PrimitiveSpec.from_ui("Truncated Cone", 25.0, 15.0, 40.0))
        cad = RigidBody("CAD", box.raw_geom.copy(), box.mesh.copy(deep=True), None, None)

        for partner in (sphere, plane, box, cyl, ct):
            self.assertTrue(supports_native_contact(sphere, partner))
            self.assertTrue(supports_native_contact(partner, sphere))

        for unsupported in (tube, torus, cone, cad):
            self.assertFalse(supports_native_contact(sphere, unsupported))
            self.assertFalse(supports_native_contact(unsupported, sphere))

    def test_sphere_sphere_exact_geometry_swap_symmetry_and_containment(self):
        s1 = _make_primitive_body("S1", PrimitiveSpec.from_ui("Sphere", 25.0, 0.0, 0.0), pos_m=[0.1, -0.2, 0.3])
        dir_unit = np.array([2.0, -1.0, 2.0]) / 3.0
        for depth in (1.1e-11, 1e-6, 0.0015):
            dist = (0.025 + 0.015) - depth
            s2 = _make_primitive_body(
                "S2",
                PrimitiveSpec.from_ui("Sphere", 15.0, 0.0, 0.0),
                pos_m=s1.cog - dist * dir_unit,
            )
            pts, nrms, deps = evaluate_analytical_contact(s1, s2)
            self.assertEqual(len(deps), 1)
            np.testing.assert_allclose(deps, [depth], rtol=1e-12, atol=1e-15)
            np.testing.assert_allclose(nrms, [dir_unit], atol=1e-14)
            expected_pt = s1.cog - (0.025 - 0.5 * depth) * dir_unit
            np.testing.assert_allclose(pts, [expected_pt], atol=1e-14)

            rev_pts, rev_nrms, rev_deps = evaluate_analytical_contact(s2, s1)
            np.testing.assert_allclose(rev_pts, pts, atol=1e-15)
            np.testing.assert_allclose(rev_nrms, -nrms, atol=1e-15)
            np.testing.assert_allclose(rev_deps, deps, atol=1e-15)

        # Separated / touching
        s2_sep = _make_primitive_body("S2_sep", PrimitiveSpec.from_ui("Sphere", 15.0, 0.0, 0.0), pos_m=s1.cog + [0.04, 0.0, 0.0])
        self.assertEqual(evaluate_analytical_contact(s1, s2_sep)[2].size, 0)

        # Contained sphere raises ContactResolutionError
        s2_in = _make_primitive_body("S2_in", PrimitiveSpec.from_ui("Sphere", 10.0, 0.0, 0.0), pos_m=s1.cog + [0.005, 0.0, 0.0])
        with self.assertRaises(ContactResolutionError):
            evaluate_analytical_contact(s1, s2_in)

    def test_sphere_sphere_dynamics_matches_mesh_and_avoids_boolean_queries(self):
        def _run_collision(native_mode):
            ground = RigidBody("Ground", None, None, None, None, is_ground=True)
            s1 = _make_primitive_body("S1", PrimitiveSpec.from_ui("Sphere", 25.0, 0.0, 0.0), pos_m=[-0.030, 0.0, 0.0])
            s2 = _make_primitive_body("S2", PrimitiveSpec.from_ui("Sphere", 25.0, 0.0, 0.0), pos_m=[0.030, 0.0, 0.0])
            s1.initial_velocity = np.array([1.0, 0.0, 0.0])
            s1.reset_velocities()
            cp = ContactPair(
                "s1-s2", s1, s2, stiffness_ui=3000.0, exponent=1.5, damping_ui=0.0, use_native_geometry=native_mode
            )
            solver = MBSolver({"Ground": ground, "S1": s1, "S2": s2}, [], [], contact_pairs=[cp])
            hist = solver.run_simulation(0.05, 0.001, integrator=SciPyIntegrator("RK45", rtol=1e-7, atol=1e-9))
            return solver, hist

        solver_native, hist_native = _run_collision(True)
        solver_mesh, hist_mesh = _run_collision(False)

        self.assertGreater(solver_native.solve_profile["analytical_queries"], 0)
        self.assertEqual(solver_native.solve_profile["region_intersections"], 0)
        self.assertEqual(solver_mesh.solve_profile["analytical_queries"], 0)
        self.assertGreater(solver_mesh.solve_profile["region_intersections"], 0)

        # Equal-mass elastic head-on collision transfers momentum cleanly: S1 stops, S2 moves at +1 m/s
        v1_end = hist_native[-1, 14]
        v2_end = hist_native[-1, 20]
        self.assertAlmostEqual(float(v1_end), 0.0, delta=1e-4)
        self.assertAlmostEqual(float(v2_end), 1.0, delta=1e-4)
        # Trajectories closely match CAD mesh mode (small difference only from icosphere facet approximation)
        np.testing.assert_allclose(hist_native[-1, :3], hist_mesh[-1, :3], atol=3e-4)
        np.testing.assert_allclose(hist_native[-1, 7:10], hist_mesh[-1, 7:10], atol=3e-4)

    def test_sphere_plane_tilted_and_elastic_rebound(self):
        rot = Rotation.from_euler("xyz", [20.0, -35.0, 15.0], degrees=True).as_matrix()
        plane = _make_primitive_body("Plane_1", PrimitiveSpec.from_ui("Plane", 50.0, 50.0, 0.0), pos_m=[0.5, -0.4, 0.1], rot_3x3=rot)
        n_plane = plane.principal_axes[:, 2]
        tangential_shift = 3.5 * plane.principal_axes[:, 0] - 2.2 * plane.principal_axes[:, 1]

        sph = _make_primitive_body(
            "Sphere_1",
            PrimitiveSpec.from_ui("Sphere", 20.0, 0.0, 0.0),
            pos_m=plane.cog + tangential_shift + (0.020 - 0.0012) * n_plane,
        )
        pts, nrms, deps = evaluate_analytical_contact(sph, plane)
        np.testing.assert_allclose(deps, [0.0012], atol=1e-15)
        np.testing.assert_allclose(nrms, [n_plane], atol=1e-15)

        rev_pts, rev_nrms, rev_deps = evaluate_analytical_contact(plane, sph)
        np.testing.assert_allclose(rev_pts, pts, atol=1e-15)
        np.testing.assert_allclose(rev_nrms, -nrms, atol=1e-15)
        np.testing.assert_allclose(rev_deps, deps, atol=1e-15)

        # Dynamic elastic drop onto horizontal Plane in Native Geometry mode: zero geometry retries!
        ground = RigidBody("Ground", None, None, None, None, is_ground=True)
        floor = _make_primitive_body("Floor", PrimitiveSpec.from_ui("Plane", 80.0, 80.0, 0.0))
        ball = _make_primitive_body("Ball", PrimitiveSpec.from_ui("Sphere", 25.0, 0.0, 0.0), pos_m=[2.0, -1.5, 0.040])
        with patch.object(Force, "create_visuals", lambda self: None):
            grav = Force("Grav_Ball", ForceType.FORCE, ball, ForceFrame.SPACE_FIXED, [0, 0, 0], [0, 0, -9.81], None)
            grav.is_gravity = True
            grav.base_vector = np.array([0.0, 0.0, -9.81])
        cp = ContactPair("ball-floor", ball, floor, stiffness_ui=2500.0, exponent=1.5, damping_ui=0.0, use_native_geometry=True)
        solver = MBSolver({"Ground": ground, "Floor": floor, "Ball": ball}, [grav], [], contact_pairs=[cp])
        hist = solver.run_simulation(0.12, 0.002, integrator=SciPyIntegrator("RK45", rtol=1e-7, atol=1e-9))
        self.assertEqual(solver.integration_step_profile["geometry_retries"], 0)
        self.assertEqual(solver.solve_profile["region_intersections"], 0)
        e0 = ball.mass * 9.81 * hist[0, 2]
        ef = ball.mass * (9.81 * hist[-1, 2] + 0.5 * hist[-1, 9] ** 2)
        self.assertAlmostEqual(ef, e0, delta=1e-4 * e0)

    def test_sphere_box_face_edge_and_corner_regimes(self):
        rot = Rotation.from_euler("xyz", [30.0, -20.0, 45.0], degrees=True).as_matrix()
        box = _make_primitive_body("Box_1", PrimitiveSpec.from_ui("Box", 60.0, 40.0, 20.0), pos_m=[0.2, -0.1, 0.05], rot_3x3=rot)
        r_s = 0.015

        # 1. Face contact (+Z local face: hz=0.010)
        local_face = np.array([0.01, -0.005, 0.010 + r_s - 0.001])
        sph = _make_primitive_body("Sph", PrimitiveSpec.from_ui("Sphere", 15.0, 0.0, 0.0), pos_m=box.cog + rot @ local_face)
        pts, nrms, deps = evaluate_analytical_contact(sph, box)
        np.testing.assert_allclose(deps, [0.001], atol=1e-15)
        np.testing.assert_allclose(nrms, [rot @ np.array([0.0, 0.0, 1.0])], atol=1e-14)

        # 2. Edge contact (+X, +Z edge: hx=0.030, hz=0.010)
        edge_dir = np.array([3.0, 0.0, 4.0]) / 5.0
        local_edge = np.array([0.030, 0.004, 0.010]) + (r_s - 0.0008) * edge_dir
        sph.cog = box.cog + rot @ local_edge
        pts, nrms, deps = evaluate_analytical_contact(sph, box)
        np.testing.assert_allclose(deps, [0.0008], atol=1e-15)
        np.testing.assert_allclose(nrms, [rot @ edge_dir], atol=1e-14)

        # 3. Corner contact (+X, -Y, +Z vertex)
        corner_dir = np.array([1.0, -2.0, 2.0]) / 3.0
        local_corner = np.array([0.030, -0.020, 0.010]) + (r_s - 0.0006) * corner_dir
        sph.cog = box.cog + rot @ local_corner
        pts, nrms, deps = evaluate_analytical_contact(sph, box)
        np.testing.assert_allclose(deps, [0.0006], atol=1e-15)
        np.testing.assert_allclose(nrms, [rot @ corner_dir], atol=1e-14)

        rev_pts, rev_nrms, rev_deps = evaluate_analytical_contact(box, sph)
        np.testing.assert_allclose(rev_pts, pts, atol=1e-15)
        np.testing.assert_allclose(rev_nrms, -nrms, atol=1e-15)
        np.testing.assert_allclose(rev_deps, deps, atol=1e-15)

        # Center inside box raises ContactResolutionError
        sph.cog = box.cog + rot @ np.array([0.0, 0.0, 0.002])
        with self.assertRaises(ContactResolutionError):
            evaluate_analytical_contact(sph, box)

    def test_sphere_cylinder_and_closed_torus_regimes(self):
        rot = Rotation.from_euler("xyz", [-25.0, 40.0, 15.0], degrees=True).as_matrix()
        cyl = _make_primitive_body(
            "Cyl_1",
            PrimitiveSpec.from_ui("Cylinder / Tube", 25.0, 10.0, 50.0, option_checked=True),
            pos_m=[-0.1, 0.25, 0.05],
            rot_3x3=rot,
        )
        sph = _make_primitive_body("Sph", PrimitiveSpec.from_ui("Sphere", 20.0, 0.0, 0.0))

        # Cylinder barrel contact
        sph.cog = cyl.cog + rot @ np.array([0.025 + 0.020 - 0.0011, 0.0, 0.008])
        pts, nrms, deps = evaluate_analytical_contact(sph, cyl)
        np.testing.assert_allclose(deps, [0.0011], atol=1e-15)
        np.testing.assert_allclose(nrms, [rot @ np.array([1.0, 0.0, 0.0])], atol=1e-14)

        # Cylinder flat cap contact
        sph.cog = cyl.cog + rot @ np.array([0.005, -0.006, 0.025 + 0.020 - 0.0007])
        pts, nrms, deps = evaluate_analytical_contact(sph, cyl)
        np.testing.assert_allclose(deps, [0.0007], atol=1e-15)
        np.testing.assert_allclose(nrms, [rot @ np.array([0.0, 0.0, 1.0])], atol=1e-14)

        # Cylinder rim contact
        rim_dir = np.array([0.6, 0.0, 0.8])
        sph.cog = cyl.cog + rot @ (np.array([0.025, 0.0, 0.025]) + (0.020 - 0.0009) * rim_dir)
        pts, nrms, deps = evaluate_analytical_contact(sph, cyl)
        np.testing.assert_allclose(deps, [0.0009], atol=1e-15)
        np.testing.assert_allclose(nrms, [rot @ rim_dir], atol=1e-14)
        np.testing.assert_allclose(evaluate_analytical_contact(cyl, sph)[1], -nrms, atol=1e-15)

        # Closed Torus flat face & rounded rim contacts
        ct = _make_primitive_body(
            "CT_1",
            PrimitiveSpec.from_ui("Torus", 25.0, 10.0, 0.0, option_checked=True),
            pos_m=[0.05, -0.15, 0.2],
            rot_3x3=rot,
        )
        # Flat circular face (rho <= 25 mm, z surface at +10 mm)
        sph.cog = ct.cog + rot @ np.array([0.012, -0.008, 0.010 + 0.020 - 0.0005])
        pts, nrms, deps = evaluate_analytical_contact(sph, ct)
        np.testing.assert_allclose(deps, [0.0005], atol=1e-15)
        np.testing.assert_allclose(nrms, [rot @ np.array([0.0, 0.0, 1.0])], atol=1e-14)

        # Rounded outer rim (core circle at r=25 mm, tube radius=10 mm)
        tor_dir = np.array([0.8, 0.0, -0.6])
        sph.cog = ct.cog + rot @ (np.array([0.025, 0.0, 0.0]) + (0.010 + 0.020 - 0.0013) * tor_dir)
        pts, nrms, deps = evaluate_analytical_contact(sph, ct)
        np.testing.assert_allclose(deps, [0.0013], atol=1e-15)
        np.testing.assert_allclose(nrms, [rot @ tor_dir], atol=1e-14)
        np.testing.assert_allclose(evaluate_analytical_contact(ct, sph)[1], -nrms, atol=1e-15)


class SweptTunnelGuardTests(unittest.TestCase):
    @staticmethod
    def _fix_body_to_ground(ground, body):
        with patch.object(Joint, "create_visuals", lambda self: None):
            jt = Joint(f"Fix_{body.name}", JointType.FIXED, ground, body, None)
        jt.local_pos_i = body.cog.copy()
        jt.local_pos_j = np.zeros(3)
        jt.local_axis_i = body.principal_axes[:, 2].copy()
        jt.local_axis_j = np.array([0.0, 0.0, 1.0])
        jt.local_a_i = body.principal_axes[:, 0].copy()
        jt.local_b_i = body.principal_axes[:, 1].copy()
        jt.local_a_j = np.array([1.0, 0.0, 0.0])
        jt.local_b_j = np.array([0.0, 1.0, 0.0])
        return jt

    def test_sphere_onto_closed_torus_with_unlimited_max_step_does_not_tunnel(self):
        rot_y = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])
        for native_mode in (True, False):
            with self.subTest(native=native_mode):
                ground = RigidBody("Ground", None, None, None, None, is_ground=True)
                sphere = _make_primitive_body(
                    "Sphere_1", PrimitiveSpec.from_ui("Sphere", 25.0, 0.0, 0.0), pos_m=[0.0, 0.105, 0.0]
                )
                torus = _make_primitive_body(
                    "Torus_1",
                    PrimitiveSpec.from_ui("Torus", 40.0, 10.0, 0.0, option_checked=True),
                    pos_m=[0.0, 0.0, 0.0],
                    rot_3x3=rot_y,
                )
                jt = self._fix_body_to_ground(ground, torus)
                with patch.object(Force, "create_visuals", lambda self: None):
                    g1 = Force("Grav_Sphere_1", ForceType.FORCE, sphere, ForceFrame.SPACE_FIXED, [0, 0, 0], [0, -9.81, 0], None)
                    g1.is_gravity = True
                    g1.base_vector = np.array([0.0, -9.81, 0.0])
                    g2 = Force("Grav_Torus_1", ForceType.FORCE, torus, ForceFrame.SPACE_FIXED, [0, 0, 0], [0, -9.81, 0], None)
                    g2.is_gravity = True
                    g2.base_vector = np.array([0.0, -9.81, 0.0])

                cp = ContactPair(
                    "Contact_1",
                    sphere,
                    torus,
                    stiffness_ui=500.0,
                    exponent=1.5,
                    damping_ui=0.1,
                    use_native_geometry=native_mode,
                )
                solver = MBSolver(
                    {"Ground": ground, "Sphere_1": sphere, "Torus_1": torus},
                    [g1, g2],
                    [jt],
                    contact_pairs=[cp],
                )
                hist = solver.run_simulation(
                    1.0, 0.002, integrator=SciPyIntegrator("RK45", rtol=1e-3, atol=1e-6, max_step=np.inf)
                )
                self.assertGreater(solver.integration_step_profile["tunnel_guard_retries"], 0)
                self.assertGreater(float(np.min(hist[:, 1])), 0.030)
                self.assertAlmostEqual(float(hist[-1, 1]), 0.03495, delta=1e-4)

    def test_sphere_passing_through_open_torus_hole_resumes_large_steps(self):
        rot_y = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])
        ground = RigidBody("Ground", None, None, None, None, is_ground=True)
        # Small R=10 mm sphere drops straight through the 30 mm inner hole of Open Torus(R=40, r=10 mm)
        sphere = _make_primitive_body(
            "Sphere_Small", PrimitiveSpec.from_ui("Sphere", 10.0, 0.0, 0.0), pos_m=[0.0, 0.120, 0.0]
        )
        open_torus = _make_primitive_body(
            "OpenTorus",
            PrimitiveSpec.from_ui("Torus", 40.0, 10.0, 0.0, option_checked=False),
            pos_m=[0.0, 0.0, 0.0],
            rot_3x3=rot_y,
        )
        jt = self._fix_body_to_ground(ground, open_torus)
        with patch.object(Force, "create_visuals", lambda self: None):
            g1 = Force("Grav_Sphere", ForceType.FORCE, sphere, ForceFrame.SPACE_FIXED, [0, 0, 0], [0, -9.81, 0], None)
            g1.is_gravity = True
            g1.base_vector = np.array([0.0, -9.81, 0.0])

        cp = ContactPair("hole-pass", sphere, open_torus, stiffness_ui=500.0, exponent=1.5, damping_ui=1.0)
        solver = MBSolver(
            {"Ground": ground, "Sphere_Small": sphere, "OpenTorus": open_torus},
            [g1],
            [jt],
            contact_pairs=[cp],
        )
        hist = solver.run_simulation(
            0.8, 0.002, integrator=SciPyIntegrator("RK45", rtol=1e-3, atol=1e-6, max_step=np.inf)
        )
        # Zero solid contacts occurred, exact free-fall y(0.8) = 0.12 - 0.5*9.81*0.64 = -3.0192 m,
        # and large free-fall steps (> 50 ms) resumed cleanly after exiting the torus AABB!
        self.assertEqual(solver.solve_profile["contact_points_total"], 0)
        self.assertAlmostEqual(float(hist[-1, 1]), 0.120 - 0.5 * 9.81 * (0.8 ** 2), places=3)
        self.assertGreater(solver.integration_step_profile["max_accepted_step"], 0.05)


class BoxAnalyticalContactTests(unittest.TestCase):
    def test_supports_native_contact_matches_box_scope(self):
        box = _make_primitive_body("B", PrimitiveSpec.from_ui("Box", 40.0, 30.0, 20.0))
        plane = _make_primitive_body("P", PrimitiveSpec.from_ui("Plane", 100.0, 100.0, 0.0))
        sphere = _make_primitive_body("S", PrimitiveSpec.from_ui("Sphere", 20.0, 0.0, 0.0))
        cyl = _make_primitive_body("C", PrimitiveSpec.from_ui("Cylinder / Tube", 20.0, 10.0, 50.0, option_checked=True))
        ct = _make_primitive_body("CT", PrimitiveSpec.from_ui("Torus", 25.0, 8.0, 0.0, option_checked=True))
        tube = _make_primitive_body("T", PrimitiveSpec.from_ui("Cylinder / Tube", 20.0, 10.0, 50.0, option_checked=False))
        torus = _make_primitive_body("TR", PrimitiveSpec.from_ui("Torus", 25.0, 8.0, 0.0, option_checked=False))
        cone = _make_primitive_body("CN", PrimitiveSpec.from_ui("Truncated Cone", 25.0, 15.0, 40.0))
        cad = RigidBody("CAD", box.raw_geom.copy(), box.mesh.copy(deep=True), None, None)

        for partner in (plane, sphere, box, cyl, ct):
            self.assertTrue(supports_native_contact(box, partner))
            self.assertTrue(supports_native_contact(partner, box))

        for unsupported in (tube, torus, cone, cad):
            self.assertFalse(supports_native_contact(box, unsupported))
            self.assertFalse(supports_native_contact(unsupported, box))

    def test_box_plane_matches_master_region_across_flat_wedge_corner_and_wrap(self):
        plane_rot = Rotation.from_euler("xyz", [12.0, -18.0, 25.0], degrees=True).as_matrix()
        plane = _make_primitive_body(
            "Plane_1", PrimitiveSpec.from_ui("Plane", 100.0, 100.0, 0.0), pos_m=[0.1, -0.2, 0.05], rot_3x3=plane_rot
        )
        n_p = plane_rot[:, 2]
        t_shift = 0.8 * plane_rot[:, 0] - 0.5 * plane_rot[:, 1]
        plane_rcg = RegionContactGeometry(PrimitiveGenerator.generate_plane_collision_slab(4000.0, 2000.0), "Plane_1")
        box_rcg = RegionContactGeometry(PrimitiveGenerator.generate_box(40.0, 30.0, 20.0), "Box_1")

        for rel_euler, z_h in (
            ([0.0, 0.0, 0.0], 0.0085),
            ([0.0, 1e-6, 0.0], 0.0085),
            ([0.0, 15.0, 0.0], 0.0110),
            ([25.0, 35.0, 10.0], 0.0200),
        ):
            R_b = plane_rot @ Rotation.from_euler("xyz", rel_euler, degrees=True).as_matrix()
            pos_b = plane.cog + t_shift + z_h * n_p
            box = _make_primitive_body("Box_1", PrimitiveSpec.from_ui("Box", 40.0, 30.0, 20.0), pos_m=pos_b, rot_3x3=R_b)

            pts_a, nrm_a, dep_a = evaluate_analytical_contact(box, plane)
            pts_r, nrm_r, dep_r = box_rcg.contact_regions(plane_rcg, R_b, pos_b, plane_rot, plane.cog + t_shift)
            np.testing.assert_allclose(pts_a, pts_r, atol=1e-13)
            np.testing.assert_allclose(nrm_a, nrm_r, atol=1e-13)
            np.testing.assert_allclose(dep_a, dep_r, atol=1e-13)

            rev_pts, rev_nrm, rev_dep = evaluate_analytical_contact(plane, box)
            np.testing.assert_allclose(rev_pts, pts_a, atol=1e-15)
            np.testing.assert_allclose(rev_nrm, -nrm_a, atol=1e-15)
            np.testing.assert_allclose(rev_dep, dep_a, atol=1e-15)

        # Separated
        box_sep = _make_primitive_body(
            "Box_Sep", PrimitiveSpec.from_ui("Box", 40.0, 30.0, 20.0), pos_m=plane.cog + 0.05 * n_p, rot_3x3=plane_rot
        )
        self.assertEqual(evaluate_analytical_contact(box_sep, plane)[2].size, 0)

        # Deep wrap-around raises ContactResolutionError
        R_deep = plane_rot @ Rotation.from_euler("xyz", [25.0, 35.0, 10.0], degrees=True).as_matrix()
        box_deep = _make_primitive_body(
            "Box_Deep", PrimitiveSpec.from_ui("Box", 40.0, 30.0, 20.0), pos_m=plane.cog + 0.008 * n_p, rot_3x3=R_deep
        )
        with self.assertRaises(ContactResolutionError):
            evaluate_analytical_contact(box_deep, plane)

    def test_box_box_flush_tilted_edge_crossing_symmetry_and_dynamics(self):
        # 1. Flush stacked identical cubes
        c1 = _make_primitive_body("C1", PrimitiveSpec.from_ui("Box", 50.0, 50.0, 50.0), pos_m=[0.0, 0.0, 0.049])
        c2 = _make_primitive_body("C2", PrimitiveSpec.from_ui("Box", 50.0, 50.0, 50.0), pos_m=[0.0, 0.0, 0.0])
        pts, nrms, deps = evaluate_analytical_contact(c1, c2)
        np.testing.assert_allclose(pts, [[0.0, 0.0, 0.0245]], atol=1e-15)
        np.testing.assert_allclose(nrms, [[0.0, 0.0, 1.0]], atol=1e-15)
        np.testing.assert_allclose(deps, [0.001], atol=1e-15)

        rev_pts, rev_nrms, rev_deps = evaluate_analytical_contact(c2, c1)
        np.testing.assert_allclose(rev_pts, pts, atol=1e-15)
        np.testing.assert_allclose(rev_nrms, -nrms, atol=1e-15)
        np.testing.assert_allclose(rev_deps, deps, atol=1e-15)

        # 2. Crossed bars without inside vertices
        horiz = _make_primitive_body("H", PrimitiveSpec.from_ui("Box", 100.0, 10.0, 10.0), pos_m=[0.0, 0.0, 0.0095])
        vert = _make_primitive_body("V", PrimitiveSpec.from_ui("Box", 10.0, 100.0, 10.0), pos_m=[0.0, 0.0, 0.0])
        pts_x, nrms_x, deps_x = evaluate_analytical_contact(horiz, vert)
        np.testing.assert_allclose(pts_x, [[0.0, 0.0, 0.00475]], atol=1e-15)
        np.testing.assert_allclose(nrms_x, [[0.0, 0.0, 1.0]], atol=1e-15)
        np.testing.assert_allclose(deps_x, [0.0005], atol=1e-15)

        # 3. Contained box raises ContactResolutionError
        inner = _make_primitive_body("Inner", PrimitiveSpec.from_ui("Box", 10.0, 10.0, 10.0), pos_m=[0.0, 0.0, 0.0])
        with self.assertRaises(ContactResolutionError):
            evaluate_analytical_contact(inner, c2)

        # 4. Dynamic tilted Box settling on fixed Box matches CAD Mesh mode with zero boolean queries
        def _run_box_drop(native_mode):
            ground = RigidBody("Ground", None, None, None, None, is_ground=True)
            floor_box = _make_primitive_body("FloorBox", PrimitiveSpec.from_ui("Box", 120.0, 120.0, 30.0))
            jt = SweptTunnelGuardTests._fix_body_to_ground(ground, floor_box)
            tilt = Rotation.from_euler("x", 8.0, degrees=True).as_matrix()
            top_box = _make_primitive_body(
                "TopBox", PrimitiveSpec.from_ui("Box", 40.0, 40.0, 40.0), pos_m=[0.0, 0.0, 0.045], rot_3x3=tilt
            )
            with patch.object(Force, "create_visuals", lambda self: None):
                grav = Force("G", ForceType.FORCE, top_box, ForceFrame.SPACE_FIXED, [0, 0, 0], [0, 0, -9.81], None)
                grav.is_gravity = True
                grav.base_vector = np.array([0.0, 0.0, -9.81])
            cp = ContactPair(
                "box-box", top_box, floor_box, stiffness_ui=1500.0, exponent=1.5, damping_ui=5.0, use_native_geometry=native_mode
            )
            solver = MBSolver({"Ground": ground, "FloorBox": floor_box, "TopBox": top_box}, [grav], [jt], contact_pairs=[cp])
            hist = solver.run_simulation(0.35, 0.002, integrator=SciPyIntegrator("RK45", rtol=1e-4, atol=1e-6))
            return solver, hist

        s_nat, h_nat = _run_box_drop(True)
        s_msh, h_msh = _run_box_drop(False)
        self.assertEqual(s_nat.solve_profile["region_intersections"], 0)
        self.assertGreater(s_nat.solve_profile["analytical_queries"], 0)
        np.testing.assert_allclose(h_nat[-1, 7:10], h_msh[-1, 7:10], atol=5e-5)

    def test_box_cylinder_and_box_closed_torus_regimes_and_dynamics(self):
        box = _make_primitive_body("Box", PrimitiveSpec.from_ui("Box", 80.0, 60.0, 30.0))

        # 1. Overhanging horizontal cylinder barrel on Box top face
        R_horiz = Rotation.from_euler("y", 90.0, degrees=True).as_matrix()
        cyl = _make_primitive_body(
            "Cyl",
            PrimitiveSpec.from_ui("Cylinder / Tube", 20.0, 10.0, 50.0, option_checked=True),
            pos_m=[0.030, 0.0, 0.015 + 0.020 - 0.001],
            rot_3x3=R_horiz,
        )
        pts_c, nrm_c, dep_c = evaluate_analytical_contact(box, cyl)
        np.testing.assert_allclose(dep_c, [0.001], atol=1e-6)
        np.testing.assert_allclose(nrm_c, [[0.0, 0.0, -1.0]], atol=1e-6)
        # Clipped X-span is [+5 mm, +40 mm] -> midpoint +22.5 mm!
        self.assertAlmostEqual(float(pts_c[0, 0]), 0.0225, delta=5e-4)
        np.testing.assert_allclose(evaluate_analytical_contact(cyl, box)[1], [[0.0, 0.0, 1.0]], atol=1e-6)

        # Equator wrap-around raises ContactResolutionError
        cyl_deep = _make_primitive_body(
            "CylDeep",
            PrimitiveSpec.from_ui("Cylinder / Tube", 20.0, 10.0, 50.0, option_checked=True),
            pos_m=[0.0, 0.0, 0.015 + 0.020 - 0.022],
            rot_3x3=R_horiz,
        )
        with self.assertRaises(ContactResolutionError):
            evaluate_analytical_contact(box, cyl_deep)

        # 2. Closed Torus flat face & 3D corner impact on Box
        ct_flat = _make_primitive_body(
            "CTFlat",
            PrimitiveSpec.from_ui("Torus", 25.0, 10.0, 0.0, option_checked=True),
            pos_m=[0.0, 0.0, 0.015 + 0.010 - 0.0012],
        )
        pts_t, nrm_t, dep_t = evaluate_analytical_contact(ct_flat, box)
        np.testing.assert_allclose(dep_t, [0.0012], atol=1e-12)
        np.testing.assert_allclose(nrm_t, [[0.0, 0.0, 1.0]], atol=1e-12)
        np.testing.assert_allclose(pts_t[0, :2], [0.0, 0.0], atol=1e-4)

        R_ct = Rotation.from_euler("xyz", [35.0, -25.0, 10.0], degrees=True).as_matrix()
        ct_corner = _make_primitive_body(
            "CTCorner",
            PrimitiveSpec.from_ui("Torus", 25.0, 10.0, 0.0, option_checked=True),
            pos_m=[0.062, 0.045, 0.032],
            rot_3x3=R_ct,
        )
        pts_k, nrm_k, dep_k = evaluate_analytical_contact(box, ct_corner)
        self.assertGreater(float(dep_k[0]), 0.003)
        np.testing.assert_allclose(evaluate_analytical_contact(ct_corner, box)[1], -nrm_k, atol=1e-15)

        # Deep torus wrap-around raises ContactResolutionError
        ct_deep = _make_primitive_body(
            "CTDeep",
            PrimitiveSpec.from_ui("Torus", 25.0, 10.0, 0.0, option_checked=True),
            pos_m=[0.0, 0.0, 0.015 + 0.010 - 0.012],
        )
        with self.assertRaises(ContactResolutionError):
            evaluate_analytical_contact(ct_deep, box)

        # 3. Dynamic Cylinder drop onto fixed Box in Native Geometry mode
        ground = RigidBody("Ground", None, None, None, None, is_ground=True)
        floor_box = _make_primitive_body("FloorBox", PrimitiveSpec.from_ui("Box", 120.0, 120.0, 30.0))
        jt = SweptTunnelGuardTests._fix_body_to_ground(ground, floor_box)
        roller = _make_primitive_body(
            "Roller",
            PrimitiveSpec.from_ui("Cylinder / Tube", 18.0, 8.0, 50.0, option_checked=True),
            pos_m=[0.0, 0.0, 0.060],
            rot_3x3=R_horiz,
        )
        with patch.object(Force, "create_visuals", lambda self: None):
            grav = Force("G_Roller", ForceType.FORCE, roller, ForceFrame.SPACE_FIXED, [0, 0, 0], [0, 0, -9.81], None)
            grav.is_gravity = True
            grav.base_vector = np.array([0.0, 0.0, -9.81])
        cp_rc = ContactPair("roller-box", roller, floor_box, stiffness_ui=1500.0, exponent=1.5, damping_ui=5.0, use_native_geometry=True)
        solver = MBSolver({"Ground": ground, "FloorBox": floor_box, "Roller": roller}, [grav], [jt], contact_pairs=[cp_rc])
        hist = solver.run_simulation(0.35, 0.002, integrator=SciPyIntegrator("RK45", rtol=1e-4, atol=1e-6))
        self.assertEqual(solver.solve_profile["region_intersections"], 0)
        self.assertGreater(solver.solve_profile["analytical_queries"], 0)
        # Floor top = +15 mm, Roller R = 18 mm -> settles near Z = +33 mm
        self.assertAlmostEqual(float(hist[-1, 9]), 0.033, delta=2e-4)


class CylinderAndClosedTorusAnalyticalContactTests(unittest.TestCase):
    def test_all_14_analytical_pairs_supported_and_plane_plane_excluded(self):
        sphere = _make_primitive_body("S", PrimitiveSpec.from_ui("Sphere", 20.0, 0.0, 0.0))
        plane = _make_primitive_body("P", PrimitiveSpec.from_ui("Plane", 100.0, 100.0, 0.0))
        box = _make_primitive_body("B", PrimitiveSpec.from_ui("Box", 40.0, 40.0, 40.0))
        cyl = _make_primitive_body("C", PrimitiveSpec.from_ui("Cylinder / Tube", 20.0, 10.0, 50.0, option_checked=True))
        ct = _make_primitive_body("CT", PrimitiveSpec.from_ui("Torus", 25.0, 8.0, 0.0, option_checked=True))
        tube = _make_primitive_body("T", PrimitiveSpec.from_ui("Cylinder / Tube", 20.0, 10.0, 50.0, option_checked=False))
        torus = _make_primitive_body("TR", PrimitiveSpec.from_ui("Torus", 25.0, 8.0, 0.0, option_checked=False))
        prism = _make_primitive_body("PR", PrimitiveSpec.from_ui("Prism", 30.0, 6.0, 40.0))
        link = _make_primitive_body("LK", PrimitiveSpec.from_ui("Link", 60.0, 12.0, 10.0))

        eligible = (plane, sphere, box, cyl, ct)
        for a in eligible:
            for b in eligible:
                if a is plane and b is plane:
                    self.assertFalse(supports_native_contact(a, b))
                else:
                    self.assertTrue(
                        supports_native_contact(a, b),
                        f"Expected supports_native_contact=True for ({a.primitive_spec.kind}, {b.primitive_spec.kind})",
                    )

        for unsup in (tube, torus, prism, link):
            for el in eligible:
                self.assertFalse(supports_native_contact(unsup, el))
                self.assertFalse(supports_native_contact(el, unsup))

    def test_cylinder_plane_and_closed_torus_plane_regimes_and_dynamics(self):
        plane = _make_primitive_body("Floor", PrimitiveSpec.from_ui("Plane", 80.0, 80.0, 0.0))

        # 1. Upright Cylinder flat cap on Plane far beyond visual finite patch
        cyl_up = _make_primitive_body(
            "CylUp",
            PrimitiveSpec.from_ui("Cylinder / Tube", 20.0, 10.0, 50.0, option_checked=True),
            pos_m=[2.5, -1.8, 0.025 - 0.0012],
        )
        pts, nrms, deps = evaluate_analytical_contact(cyl_up, plane)
        np.testing.assert_allclose(deps, [0.0012], atol=1e-12)
        np.testing.assert_allclose(nrms, [[0.0, 0.0, 1.0]], atol=1e-12)
        np.testing.assert_allclose(pts[0], [2.5, -1.8, -0.0006], atol=1e-12)

        rev_pts, rev_nrms, rev_deps = evaluate_analytical_contact(plane, cyl_up)
        np.testing.assert_allclose(rev_pts, pts, atol=1e-15)
        np.testing.assert_allclose(rev_nrms, -nrms, atol=1e-15)
        np.testing.assert_allclose(rev_deps, deps, atol=1e-15)

        # Tilted Cylinder rim on Plane
        R_tilt = Rotation.from_euler("y", 30.0, degrees=True).as_matrix()
        ext_30 = 0.025 * np.cos(np.deg2rad(30.0)) + 0.020 * np.sin(np.deg2rad(30.0))
        cyl_tilt = _make_primitive_body(
            "CylTilt",
            PrimitiveSpec.from_ui("Cylinder / Tube", 20.0, 10.0, 50.0, option_checked=True),
            pos_m=[0.0, 0.0, ext_30 - 0.0015],
            rot_3x3=R_tilt,
        )
        pts_t, nrms_t, deps_t = evaluate_analytical_contact(cyl_tilt, plane)
        np.testing.assert_allclose(deps_t, [0.0015], atol=1e-12)
        np.testing.assert_allclose(nrms_t, [[0.0, 0.0, 1.0]], atol=1e-12)

        # Horizontal barrel wrap-around raises ContactResolutionError
        R_horiz = Rotation.from_euler("y", 90.0, degrees=True).as_matrix()
        cyl_wrap = _make_primitive_body(
            "CylWrap",
            PrimitiveSpec.from_ui("Cylinder / Tube", 20.0, 10.0, 50.0, option_checked=True),
            pos_m=[0.0, 0.0, -0.002],
            rot_3x3=R_horiz,
        )
        with self.assertRaises(ContactResolutionError):
            evaluate_analytical_contact(cyl_wrap, plane)

        # 2. Closed Torus flat, tiny-tilt, and upright rim on Plane
        ct_flat = _make_primitive_body(
            "CTFlat",
            PrimitiveSpec.from_ui("Torus", 25.0, 10.0, 0.0, option_checked=True),
            pos_m=[-1.2, 0.9, 0.010 - 0.0008],
        )
        pts_cf, nrms_cf, deps_cf = evaluate_analytical_contact(ct_flat, plane)
        np.testing.assert_allclose(deps_cf, [0.0008], atol=1e-12)
        np.testing.assert_allclose(pts_cf[0], [-1.2, 0.9, -0.0004], atol=1e-12)

        R_tiny = Rotation.from_euler("x", 1e-4, degrees=True).as_matrix()
        ext_tiny = 0.010 + 0.025 * abs(np.sin(np.deg2rad(1e-4)))
        ct_tiny = _make_primitive_body(
            "CTTiny",
            PrimitiveSpec.from_ui("Torus", 25.0, 10.0, 0.0, option_checked=True),
            pos_m=[0.0, 0.0, ext_tiny - 0.0005],
            rot_3x3=R_tiny,
        )
        pts_ct, _, deps_ct = evaluate_analytical_contact(ct_tiny, plane)
        np.testing.assert_allclose(deps_ct, [0.0005], atol=1e-12)

        ct_wrap = _make_primitive_body(
            "CTWrap",
            PrimitiveSpec.from_ui("Torus", 25.0, 10.0, 0.0, option_checked=True),
            pos_m=[0.0, 0.0, -0.002],
        )
        with self.assertRaises(ContactResolutionError):
            evaluate_analytical_contact(ct_wrap, plane)

        # 3. Dynamic Closed Torus wheel settling on infinite Plane
        ground = RigidBody("Ground", None, None, None, None, is_ground=True)
        R_wheel = Rotation.from_euler("x", 90.0, degrees=True).as_matrix()
        wheel = _make_primitive_body(
            "WheelCT",
            PrimitiveSpec.from_ui("Torus", 25.0, 10.0, 0.0, option_checked=True),
            pos_m=[3.0, 0.0, 0.050],
            rot_3x3=R_wheel,
        )
        with patch.object(Force, "create_visuals", lambda self: None):
            grav = Force("G_Wheel", ForceType.FORCE, wheel, ForceFrame.SPACE_FIXED, [0, 0, 0], [0, 0, -9.81], None)
            grav.is_gravity = True
            grav.base_vector = np.array([0.0, 0.0, -9.81])
        cp = ContactPair("wheel-plane", wheel, plane, stiffness_ui=2000.0, exponent=1.5, damping_ui=6.0, use_native_geometry=True)
        solver = MBSolver({"Ground": ground, "Floor": plane, "WheelCT": wheel}, [grav], [], contact_pairs=[cp])
        hist = solver.run_simulation(0.35, 0.002, integrator=SciPyIntegrator("RK45", rtol=1e-4, atol=1e-6))
        self.assertEqual(solver.solve_profile["region_intersections"], 0)
        self.assertGreater(solver.solve_profile["analytical_queries"], 0)
        # Upright wheel outer radius = R_maj + r_min = 35 mm -> settles near Z = 0.035 m
        self.assertAlmostEqual(float(hist[-1, 2]), 0.035, delta=2e-4)

    def test_cylinder_cylinder_swap_symmetry_regimes_and_dynamics(self):
        R_x = Rotation.from_euler("y", 90.0, degrees=True).as_matrix()
        R_y = Rotation.from_euler("x", 90.0, degrees=True).as_matrix()

        # 1. Parallel overhanging horizontal cylinders: overlap X in [-15 mm, +25 mm] -> midpoint +5 mm
        c1 = _make_primitive_body(
            "C1",
            PrimitiveSpec.from_ui("Cylinder / Tube", 20.0, 10.0, 50.0, option_checked=True),
            pos_m=[0.010, 0.0, 0.039],
            rot_3x3=R_x,
        )
        c2 = _make_primitive_body(
            "C2",
            PrimitiveSpec.from_ui("Cylinder / Tube", 20.0, 10.0, 50.0, option_checked=True),
            pos_m=[0.0, 0.0, 0.0],
            rot_3x3=R_x,
        )
        pts_ab, nrm_ab, dep_ab = evaluate_analytical_contact(c1, c2)
        pts_ba, nrm_ba, dep_ba = evaluate_analytical_contact(c2, c1)
        np.testing.assert_allclose(dep_ab, [0.001], atol=1e-5)
        np.testing.assert_allclose(nrm_ab, [[0.0, 0.0, 1.0]], atol=1e-6)
        self.assertAlmostEqual(float(pts_ab[0, 0]), 0.005, delta=5e-4)
        np.testing.assert_allclose(dep_ba, dep_ab, atol=1e-6)
        np.testing.assert_allclose(nrm_ba, -nrm_ab, atol=1e-6)
        np.testing.assert_allclose(pts_ba, pts_ab, atol=2e-4)

        # 2. Crossed 90-deg cylinders: exact circle radius sum 40 mm -> 1.0 mm depth
        c_cross = _make_primitive_body(
            "CCross",
            PrimitiveSpec.from_ui("Cylinder / Tube", 20.0, 10.0, 50.0, option_checked=True),
            pos_m=[0.0, 0.0, 0.039],
            rot_3x3=R_y,
        )
        pts_cr, nrm_cr, dep_cr = evaluate_analytical_contact(c_cross, c2)
        np.testing.assert_allclose(dep_cr, [0.001], atol=1e-6)
        np.testing.assert_allclose(nrm_cr, [[0.0, 0.0, 1.0]], atol=1e-6)
        np.testing.assert_allclose(pts_cr[0], [0.0, 0.0, 0.0195], atol=1e-4)

        # 3. Deep wrap raises ContactResolutionError
        c_deep = _make_primitive_body(
            "CDeep",
            PrimitiveSpec.from_ui("Cylinder / Tube", 10.0, 5.0, 40.0, option_checked=True),
            pos_m=[0.0, 0.0, 0.030 + 0.010 - 0.018],
            rot_3x3=R_x,
        )
        c_big = _make_primitive_body(
            "CBig",
            PrimitiveSpec.from_ui("Cylinder / Tube", 30.0, 10.0, 40.0, option_checked=True),
            rot_3x3=R_x,
        )
        with self.assertRaises(ContactResolutionError):
            evaluate_analytical_contact(c_deep, c_big)

        # 4. Dynamic crossed-cylinder drop onto fixed base cylinder (Native vs CAD Mesh)
        def _run_crossed_drop(native_mode):
            ground = RigidBody("Ground", None, None, None, None, is_ground=True)
            base_c = _make_primitive_body(
                "BaseC",
                PrimitiveSpec.from_ui("Cylinder / Tube", 20.0, 10.0, 70.0, option_checked=True),
                rot_3x3=R_x,
            )
            jt = SweptTunnelGuardTests._fix_body_to_ground(ground, base_c)
            top_c = _make_primitive_body(
                "TopC",
                PrimitiveSpec.from_ui("Cylinder / Tube", 20.0, 10.0, 70.0, option_checked=True),
                pos_m=[0.0, 0.0, 0.055],
                rot_3x3=R_y,
            )
            with patch.object(Force, "create_visuals", lambda self: None):
                grav = Force("G_TopC", ForceType.FORCE, top_c, ForceFrame.SPACE_FIXED, [0, 0, 0], [0, 0, -9.81], None)
                grav.is_gravity = True
                grav.base_vector = np.array([0.0, 0.0, -9.81])
            cp = ContactPair(
                "top-base", top_c, base_c, stiffness_ui=1800.0, exponent=1.5, damping_ui=6.0, use_native_geometry=native_mode
            )
            solver = MBSolver({"Ground": ground, "BaseC": base_c, "TopC": top_c}, [grav], [jt], contact_pairs=[cp])
            hist = solver.run_simulation(0.30, 0.002, integrator=SciPyIntegrator("RK45", rtol=1e-4, atol=1e-6))
            return hist, solver

        h_nat, s_nat = _run_crossed_drop(True)
        h_msh, s_msh = _run_crossed_drop(False)
        self.assertEqual(s_nat.solve_profile["region_intersections"], 0)
        self.assertGreater(s_msh.solve_profile["region_intersections"], 0)
        self.assertAlmostEqual(float(h_nat[-1, 9]), 0.040, delta=3e-4)
        np.testing.assert_allclose(h_nat[-1, 7:10], h_msh[-1, 7:10], atol=5e-4)

    def test_cylinder_closed_torus_and_closed_torus_closed_torus_regimes_and_dynamics(self):
        # 1. Cylinder vs Closed Torus skewed 3D contact & swap symmetry
        cyl = _make_primitive_body(
            "Cyl",
            PrimitiveSpec.from_ui("Cylinder / Tube", 20.0, 10.0, 50.0, option_checked=True),
        )
        R_sk = Rotation.from_euler("xyz", [35.0, -25.0, 15.0], degrees=True).as_matrix()
        ct = _make_primitive_body(
            "CT",
            PrimitiveSpec.from_ui("Torus", 25.0, 10.0, 0.0, option_checked=True),
            pos_m=[0.048, 0.012, 0.018],
            rot_3x3=R_sk,
        )
        pts_ct, nrm_ct, dep_ct = evaluate_analytical_contact(cyl, ct)
        rev_pts, rev_nrm, rev_dep = evaluate_analytical_contact(ct, cyl)
        self.assertGreater(float(dep_ct[0]), 0.003)
        np.testing.assert_allclose(rev_pts, pts_ct, atol=1e-15)
        np.testing.assert_allclose(rev_nrm, -nrm_ct, atol=1e-15)
        np.testing.assert_allclose(rev_dep, dep_ct, atol=1e-15)

        # Containment raises ContactResolutionError (small Cylinder inside large Closed Torus)
        cyl_tiny = _make_primitive_body(
            "CylTiny",
            PrimitiveSpec.from_ui("Cylinder / Tube", 4.0, 2.0, 6.0, option_checked=True),
        )
        ct_big = _make_primitive_body(
            "CTBig",
            PrimitiveSpec.from_ui("Torus", 25.0, 12.0, 0.0, option_checked=True),
        )
        with self.assertRaises(ContactResolutionError):
            evaluate_analytical_contact(cyl_tiny, ct_big)

        # 2. Closed Torus vs Closed Torus exact swap symmetry & wrap detection
        t1 = _make_primitive_body(
            "T1",
            PrimitiveSpec.from_ui("Torus", 25.0, 10.0, 0.0, option_checked=True),
            pos_m=[0.01, -0.02, 0.03],
            rot_3x3=Rotation.from_euler("xyz", [15.0, -20.0, 30.0], degrees=True).as_matrix(),
        )
        t2 = _make_primitive_body(
            "T2",
            PrimitiveSpec.from_ui("Torus", 20.0, 8.0, 0.0, option_checked=True),
            pos_m=t1.cog + np.array([0.046, 0.015, -0.010]),
            rot_3x3=Rotation.from_euler("xyz", [-30.0, 40.0, -10.0], degrees=True).as_matrix(),
        )
        p12, n12, d12 = evaluate_analytical_contact(t1, t2)
        p21, n21, d21 = evaluate_analytical_contact(t2, t1)
        self.assertGreater(float(d12[0]), 0.001)
        np.testing.assert_allclose(d21, d12, atol=1e-12)
        np.testing.assert_allclose(n21, -n12, atol=1e-12)
        np.testing.assert_allclose(p21, p12, atol=1e-12)

        t2_deep = _make_primitive_body(
            "T2Deep",
            PrimitiveSpec.from_ui("Torus", 25.0, 10.0, 0.0, option_checked=True),
            pos_m=t1.cog + t1.principal_axes @ np.array([0.0, 0.0, 0.005]),
            rot_3x3=t1.principal_axes,
        )
        with self.assertRaises(ContactResolutionError):
            evaluate_analytical_contact(t1, t2_deep)

        # 3. Dynamic stacked Closed Torus drop onto fixed Closed Torus
        ground = RigidBody("Ground", None, None, None, None, is_ground=True)
        base_t = _make_primitive_body("BaseT", PrimitiveSpec.from_ui("Torus", 25.0, 10.0, 0.0, option_checked=True))
        jt = SweptTunnelGuardTests._fix_body_to_ground(ground, base_t)
        top_t = _make_primitive_body(
            "TopT",
            PrimitiveSpec.from_ui("Torus", 25.0, 10.0, 0.0, option_checked=True),
            pos_m=[0.0, 0.0, 0.032],
        )
        with patch.object(Force, "create_visuals", lambda self: None):
            grav = Force("G_TopT", ForceType.FORCE, top_t, ForceFrame.SPACE_FIXED, [0, 0, 0], [0, 0, -9.81], None)
            grav.is_gravity = True
            grav.base_vector = np.array([0.0, 0.0, -9.81])
        cp = ContactPair("t-t", top_t, base_t, stiffness_ui=1800.0, exponent=1.5, damping_ui=6.0, use_native_geometry=True)
        solver = MBSolver({"Ground": ground, "BaseT": base_t, "TopT": top_t}, [grav], [jt], contact_pairs=[cp])
        hist = solver.run_simulation(0.30, 0.002, integrator=SciPyIntegrator("RK45", rtol=1e-4, atol=1e-6))
        self.assertEqual(solver.solve_profile["region_intersections"], 0)
        self.assertGreater(solver.solve_profile["analytical_queries"], 0)
        # Stacked minor radii = 10 mm + 10 mm = 20 mm -> settles near Z = 0.020 m
        self.assertAlmostEqual(float(hist[-1, 9]), 0.020, delta=2e-4)


if __name__ == "__main__":
    unittest.main()
