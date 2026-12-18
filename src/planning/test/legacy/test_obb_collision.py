"""OBB clearance controls decisions independently of enclosing sphere radii."""

import unittest

import mujoco
import numpy as np

from cra_planning_native import geometry_local_box, robot_human_collision
from simulation.frame_transform import FrameTransform


class OBBTests(unittest.TestCase):
    def test_native_query_uses_rotated_and_translated_base(self):
        model = mujoco.MjModel.from_xml_string("""
            <mujoco>
              <worldbody>
                <body name="base_link" pos="1 -2 3" euler="15 25 60">
                  <geom name="link" type="box" pos=".2 .1 -.05"
                        euler="10 30 -20" size=".12 .04 .06"/>
                </body>
              </worldbody>
            </mujoco>
        """)
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        center = np.array([.02, -.01, .03])
        half = model.geom_size[0].copy()
        world_to_base = data.xmat[1].reshape(3, 3).T
        geom_rotation = data.geom_xmat[0].reshape(3, 3)
        geom_center = world_to_base @ (data.geom_xpos[0] - data.xpos[1])
        box_center = geom_center + world_to_base @ geom_rotation @ center
        rotation = world_to_base @ geom_rotation
        base_point = box_center + rotation @ [0., .10, 0.]
        point = FrameTransform.mujoco_base_to_robot_base(base_point)
        capsules = [((1, 2), point, point, .02)]
        actual = robot_human_collision(
            model, data, 1, [0], {0: (center, half)}, capsules, .05, include_pairs=True,
            robot_from_mujoco=FrameTransform.ROBOT_FROM_MUJOCO_BASE)
        self.assertEqual(actual['status'], 'NEAR')
        self.assertEqual(actual['robot_geom'], 'link')
        self.assertAlmostEqual(actual['clearance'], .04)
        self.assertAlmostEqual(actual['center_distance'], np.linalg.norm(base_point - geom_center))
        self.assertAlmostEqual(actual['pairs'][(0, 1, 2)], .04)

    @staticmethod
    def _long_box():
        model = mujoco.MjModel.from_xml_string(
            '<mujoco><worldbody><geom name="link" type="box" size="1 .05 .05"/></worldbody></mujoco>')
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        return model, data, {0: geometry_local_box(model, 0)}

    def test_long_link_empty_sphere_volume_is_not_blocked(self):
        model, data, boxes = self._long_box()
        a = tuple(FrameTransform.mujoco_base_to_robot_base([0., .4, 0.]))
        capsules = [((0, 0), a, a, .05)]
        small = robot_human_collision(model, data, 0, [0], boxes, capsules, .05,
            robot_from_mujoco=FrameTransform.ROBOT_FROM_MUJOCO_BASE)
        model.geom_rbound[0] = 100.
        huge = robot_human_collision(model, data, 0, [0], boxes, capsules, .05,
            robot_from_mujoco=FrameTransform.ROBOT_FROM_MUJOCO_BASE)
        self.assertEqual(small['status'], 'FAR')
        self.assertAlmostEqual(small['clearance'], .3)
        self.assertEqual(small['clearance'], huge['clearance'])
        self.assertEqual(huge['robot_radius'], 100.)
        self.assertEqual(small['geometry_model'], 'OBB_CAPSULE')

    def test_near_surface_and_missing_geometry_fail_closed(self):
        model, data, boxes = self._long_box()
        a = tuple(FrameTransform.mujoco_base_to_robot_base([0., .13, 0.]))
        capsules = [((0, 0), a, a, .05)]
        result = robot_human_collision(model, data, 0, [0], boxes, capsules, .05,
            robot_from_mujoco=FrameTransform.ROBOT_FROM_MUJOCO_BASE)
        self.assertEqual(result['status'], 'NEAR')
        self.assertAlmostEqual(result['clearance'], .03)
        missing = robot_human_collision(model, data, 0, [0], {}, capsules, .05,
            robot_from_mujoco=FrameTransform.ROBOT_FROM_MUJOCO_BASE)
        self.assertEqual(missing['status'], 'UNKNOWN')

    def test_supported_primitive_boxes_and_unsupported_geometry(self):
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
