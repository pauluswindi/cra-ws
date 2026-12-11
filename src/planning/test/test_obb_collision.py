"""OBB clearance controls decisions independently of enclosing sphere radii."""

import unittest
import numpy as np
from planning.algorithms.human_collision import nearest_obb_collision
from simulation.frame_transform import FrameTransform


class OBBTests(unittest.TestCase):
    def test_long_link_empty_sphere_volume_is_not_blocked(self):
        boxes = [(np.zeros(3), np.eye(3), np.array([1., .05, .05]))]
        a = tuple(FrameTransform.mujoco_base_to_robot_base([0., .4, 0.]))
        capsules = [((0, 0), a, a, .05)]
        small = nearest_obb_collision([('link', np.zeros(3), 1.)], capsules, .05, boxes)
        huge = nearest_obb_collision([('link', np.zeros(3), 100.)], capsules, .05, boxes)
        self.assertEqual(small['status'], 'FAR')
        self.assertAlmostEqual(small['clearance'], .3)
        self.assertEqual(small['clearance'], huge['clearance'])
        self.assertEqual(small['geometry_model'], 'OBB_CAPSULE')

    def test_near_surface_and_missing_geometry_fail_closed(self):
        boxes = [(np.zeros(3), np.eye(3), np.array([1., .05, .05]))]
        a = tuple(FrameTransform.mujoco_base_to_robot_base([0., .13, 0.]))
        capsules = [((0, 0), a, a, .05)]
        result = nearest_obb_collision([('link', np.zeros(3), 1.)], capsules, .05, boxes)
        self.assertEqual(result['status'], 'NEAR')
        self.assertAlmostEqual(result['clearance'], .03)
        missing = nearest_obb_collision([('link', np.zeros(3), 1.)], capsules, .05, [None])
        self.assertEqual(missing['status'], 'UNKNOWN')

    def test_supported_primitive_boxes_and_unsupported_geometry(self):
        import mujoco
        from planning.algorithms.human_collision import geometry_local_box
        fixtures = [('box', '.1 .2 .3', [.1, .2, .3]),
                    ('ellipsoid', '.1 .2 .3', [.1, .2, .3]),
                    ('sphere', '.1', [.1, .1, .1]),
                    ('cylinder', '.1 .2', [.1, .1, .2]),
                    ('capsule', '.1 .2', [.1, .1, .3])]
        for kind, size, expected in fixtures:
            with self.subTest(kind=kind):
                model = mujoco.MjModel.from_xml_string(
                    f'<mujoco><worldbody><geom type="{kind}" size="{size}"/>'
                    '</worldbody></mujoco>')
                center, half = geometry_local_box(model, 0)
                np.testing.assert_allclose(center, 0.)
                np.testing.assert_allclose(half, expected)
        plane = mujoco.MjModel.from_xml_string(
            '<mujoco><worldbody><geom type="plane" size="1 1 .1"/></worldbody></mujoco>')
        with self.assertRaises(ValueError):
            geometry_local_box(plane, 0)
