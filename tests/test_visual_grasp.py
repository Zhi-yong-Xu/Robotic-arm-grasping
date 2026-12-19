"""Rendered monocular ArUco PBVS and IBVS regressions (requires OpenGL)."""
from contextlib import redirect_stdout
from pathlib import Path
import io
import unittest
from unittest.mock import patch

import mujoco
import numpy as np

import main  # Registers the controllers and task.
from src.config import load_config
from src.simulation import Simulator


ROOT = Path(__file__).resolve().parents[1]


class VisualGraspTest(unittest.TestCase):
    def test_moving_pickup_and_visual_placement(self):
        scenarios = (('panda', 0, [0.60, -0.33]), ('kuka', 0, None),
                     ('kuka', 1, None), ('kuka', 2, None), ('ur3', 0, None), ('ur3', 1, None))
        cases = [(mode, *scenario) for mode in ('pbvs', 'ibvs') for scenario in scenarios]
        for mode, name, seed, shifted_marker in cases:
            with self.subTest(mode=mode, robot=name, seed=seed):
                np.random.seed(seed)
                cfg = load_config(ROOT / 'config' / f'{name}.yaml')
                self.assertTrue(cfg['vision']['enabled'])
                cfg['vision']['servo_mode'] = mode
                cfg['task']['place_pos'] = [30., 20., 10.]  # Must not override the camera.
                if shifted_marker:
                    cfg['vision']['place_marker_xy'] = shifted_marker
                sim = Simulator(cfg)
                self.addCleanup(sim.vision.close)
                r, task = sim.robot, sim.task
                self.assertEqual(sim.vision.name, 'wrist_cam')
                self.assertNotEqual(r.model.cam_bodyid[sim.vision.cam_id], 0)
                searched = False
                marker = r.model.geom('place_vision_marker').pos[:2].copy()
                expected_xy = marker + cfg['vision']['marker_to_goal_xy']
                speed_at_close = None
                peak_grasp_dq = peak_grasp_tcp_speed = 0.0
                image_phases = set()
                used_aux_at_pickup = False
                npvel = np.zeros(6)
                no_depth = patch.object(mujoco.Renderer, 'enable_depth_rendering',
                                        side_effect=AssertionError('ArUco must not render depth'))
                with redirect_stdout(io.StringIO()), no_depth:
                    for _ in range(round(45 / r.dt)):
                        r.forward()
                        p, q = r.ee_pose()
                        phase = task.phase
                        target = task.update(r.data.time, p, q)
                        if phase == task.MOVE_TO_PLACE_ABOVE and task.place_pos is None:
                            searched = True
                            self.assertEqual(task.phase, task.MOVE_TO_PLACE_ABOVE)
                            np.testing.assert_allclose(target.pos[:2], cfg['vision']['place_search_xy'])
                        if phase != task.phase and task.phase == task.CLOSE_GRIPPER:
                            # Read ground truth only in the test: the free cube must really move.
                            mujoco.mj_objectVelocity(r.model, r.data, mujoco.mjtObj.mjOBJ_BODY,
                                                     task.cube_bid, npvel, 0)
                            speed_at_close = np.linalg.norm(npvel[3:5])
                        if phase in (task.MOVE_TO_GRAB_HEIGHT, task.CLOSE_GRIPPER, task.VERIFY_GRASP):
                            used_aux_at_pickup |= any(m.tag_id == 14 and m.used for m in sim.vision.frame_markers)
                        if task.done:
                            break
                        ref, _ = sim.reference_twist(target)
                        dq = sim.kin_ctrl.compute(target, ref)['dq']
                        if name == 'kuka' and task.MOVE_TO_GRAB_HEIGHT <= phase <= task.VERIFY_GRASP:
                            peak_grasp_dq = max(peak_grasp_dq, np.linalg.norm(dq))
                            peak_grasp_tcp_speed = max(peak_grasp_tcp_speed, np.linalg.norm(r.ee_twist()[:3]))
                        if sim.kin_ctrl.image_error is not None and phase not in image_phases:
                            self.assertEqual(sim.kin_ctrl.image_error.shape, (4, 2))
                            # Disturb only the Cartesian setpoint and check that the
                            # image-guided output still commands the same TCP twist.
                            raw = sim.kin_ctrl.twist_cmd_raw.copy()
                            target.pos += [0.1, -0.1, 0.2]
                            sim.kin_ctrl.compute(target, ref)
                            np.testing.assert_allclose(sim.kin_ctrl.twist_cmd_raw, raw)
                            image_phases.add(phase)
                        sim.step(sim.compute_arm_torque(dq))
                self.assertTrue(task.succeeded, task.failure_reason)
                if mode == 'ibvs':
                    self.assertTrue({task.MOVE_TO_GRAB_HEIGHT, task.MOVE_TO_PLACE_ABOVE,
                                     task.MOVE_TO_PLACE_HEIGHT} <= image_phases)
                else:
                    self.assertFalse(image_phases)
                if name == 'kuka':
                    # A TCP command limit alone did not prevent the near-singular IK from
                    # commanding >100 rad/s in joint-space norm and shaking the wrist.
                    self.assertGreater(peak_grasp_dq, 0.)
                    self.assertLess(peak_grasp_dq, 3.0)
                    self.assertLess(peak_grasp_tcp_speed, .35)
                if name == 'kuka' and seed == 2 and mode == 'ibvs':
                    self.assertTrue(used_aux_at_pickup, 'Occluded primary tag must use the backup slide tag')
                if shifted_marker:
                    self.assertTrue(searched, 'Shifted target should require wrist camera search')
                self.assertIsNotNone(speed_at_close)
                self.assertGreaterEqual(speed_at_close, task.min_pickup_speed)
                np.testing.assert_allclose(task.place_pos[:2], expected_xy, atol=.003)
                self.assertLessEqual(np.linalg.norm(r.data.xpos[task.cube_bid, :2] - expected_xy),
                                     task.place_xy_tol)
                self.assertTrue(task.placement_confirmed)
                sim.vision.close()

    def test_invisible_cube_does_not_fall_back_to_ground_truth(self):
        for mode in ('pbvs', 'ibvs'):
            with self.subTest(mode=mode):
                self._assert_invisible_cube_stops_pickup(mode)

    def _assert_invisible_cube_stops_pickup(self, mode):
        cfg = load_config(ROOT / 'config' / 'panda.yaml')
        cfg['vision']['servo_mode'] = mode
        sim = Simulator(cfg)
        self.addCleanup(sim.vision.close)
        r, task = sim.robot, sim.task
        # The orange physical cube still moves, but its two visual tags are invisible.
        for material in ('vision_cube', 'vision_cube_side'):
            r.model.mat_rgba[r.model.material(material).id, 3] = 0
        with redirect_stdout(io.StringIO()):
            for _ in range(round(2.0 / r.dt)):
                r.forward()
                p, q = r.ee_pose()
                target = task.update(r.data.time, p, q)
                self.assertNotEqual(task.phase, task.CLOSE_GRIPPER)
                if task.done:
                    break
                ref, _ = sim.reference_twist(target)
                dq = sim.kin_ctrl.compute(target, ref)['dq']
                sim.step(sim.compute_arm_torque(dq))
        self.assertIsNone(task._cube_pos())
        self.assertEqual(task.phase, task.FAILED)
        self.assertIn('视觉目标丢失', task.failure_reason)
        sim.vision.close()
