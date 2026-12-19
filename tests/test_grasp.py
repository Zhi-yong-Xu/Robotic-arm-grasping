"""无界面抓放回归测试：python -m unittest discover -s tests -v"""
from contextlib import redirect_stdout
import io
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import mujoco
import numpy as np

import main  # 注册仿真组件
from src.config import load_config as load_yaml
from src.dynamic_controller import DSCController
from src.simulation import Simulator
from src.visualization import draw_scene, PLACE_CONFIRMED_COLOR, PLACE_TARGET_COLOR


ROOT = Path(__file__).resolve().parents[1]


def load_config(path):
    """Keep exact-physics regressions independent of camera/GL and image noise."""
    cfg = load_yaml(path)
    cfg["vision"]["enabled"] = False
    cfg["vision"]["servo_mode"] = "pbvs"  # Truth comparison has no image features.
    return cfg


class GraspSimulationTest(unittest.TestCase):
    def run_task(self, config, *, mass=None, seed=0, force_slip=False,
                 force_lift_timeout=False, grip_force_cap=None, actuator_limit=None,
                 max_finger_penetration=None, static_pickup=False, verify_moving_pickup=False):
        np.random.seed(seed)
        cfg = load_config(ROOT / "config" / config)
        if static_pickup:
            cfg["simulation"]["moving_pickup"]["enabled"] = False
        if grip_force_cap is not None:
            cfg["task"]["grip_max_force"] = grip_force_cap
        sim = Simulator(cfg)
        robot, task = sim.robot, sim.task
        self.assertEqual(sim.dyn_ctrl.payload_mass, 0.0)
        model, bid = robot.model, task.cube_bid
        if mass is not None and mass != model.body_mass[bid]:
            model.body_inertia[bid] *= mass / model.body_mass[bid]
            model.body_mass[bid] = mass
            mujoco.mj_setConst(model, mujoco.MjData(model))
        if actuator_limit is not None:
            model.actuator_forcerange[task.gripper_ids] = [-actuator_limit, actuator_limit]
        pickup_origin = task._cube_pos().copy()
        pregrasp_travel = pregrasp_peak_speed = 0.0
        events = {}
        worst_finger_penetration = 0.0
        with redirect_stdout(io.StringIO()):
            for step in range(round(60 / robot.dt)):
                robot.forward()
                if max_finger_penetration is not None:
                    for contact in robot.data.contact:
                        bodies = (model.geom_bodyid[contact.geom1], model.geom_bodyid[contact.geom2])
                        if task.cube_bid in bodies and any(body in task.finger_bids for body in bodies):
                            worst_finger_penetration = max(worst_finger_penetration, -contact.dist)
                position, quat = robot.ee_pose()
                previous = task.phase
                gripper_before = robot.data.ctrl[task.gripper_ids].copy()
                if previous == task.LIFT_CUBE:
                    if force_lift_timeout:
                        task.step_in_phase = task.max_phase
                    if force_slip and task.step_in_phase == 0:
                        # 模拟夹稳后物体相对夹爪位置发生异常变化。
                        task._grasp_ref[2] += 2 * task.max_slip
                target = task.update(step * robot.dt, position, quat)
                if verify_moving_pickup and previous <= task.MOVE_TO_GRAB_HEIGHT:
                    pregrasp_travel = max(pregrasp_travel, np.linalg.norm(task._cube_pos()[:2] - pickup_origin[:2]))
                    pregrasp_peak_speed = max(pregrasp_peak_speed, np.linalg.norm(task._cube_linear_velocity()[:2]))
                if task.phase != previous:
                    if verify_moving_pickup and task.phase == task.CLOSE_GRIPPER:
                        # Require actual block translation and synchronization, not just a moving target.
                        self.assertGreater(pregrasp_travel, 0.085)
                        self.assertGreater(pregrasp_peak_speed, 0.11)
                        self.assertGreaterEqual(np.linalg.norm(task._cube_linear_velocity()[:2]),
                                                task.min_pickup_speed)
                        self.assertGreaterEqual(task.min_pickup_speed, 0.06)
                        self.assertLessEqual(np.linalg.norm((target.pos - position)[:2]), task.track_xy_tol)
                        self.assertLessEqual(np.linalg.norm((task._cube_linear_velocity() - robot.ee_twist()[:3])[:2]),
                                             task.track_speed_tol)
                        self.assertIsNotNone(target.twist_feedforward)
                    if verify_moving_pickup and task.phase == task.LIFT_CUBE:
                        self.assertGreater(np.linalg.norm(task._cube_linear_velocity()[:2]), 0.005)
                        self.assertIsNotNone(target.twist_feedforward)
                    if verify_moving_pickup and task.phase == task.MOVE_TO_PLACE_ABOVE:
                        self.assertIsNone(target.twist_feedforward)
                    if task.phase in (task.LIFT_CUBE, task.MOVE_TO_PLACE_ABOVE, task.RELEASE_CUBE):
                        events[task.phase] = (task._contact_loads(), float(task._cube_pos()[2]))
                    if task.phase == task.FAILED and previous in (task.VERIFY_GRASP, task.LIFT_CUBE):
                        np.testing.assert_array_equal(robot.data.ctrl[task.gripper_ids], gripper_before)
                if task.done:
                    break
                twist, _ = sim.reference_twist(target)
                dq = sim.kin_ctrl.compute(target, twist)["dq"]
                sim.step(sim.compute_arm_torque(dq))
        self.assertTrue(task.done, "抓放任务未在 60 s 的仿真时间内结束")
        if max_finger_penetration is not None:
            self.assertLess(worst_finger_penetration, max_finger_penetration,
                            f"手指与物体最大穿透量 {worst_finger_penetration * 1000:.3f} mm")
        return task, events

    def test_placement_frame_uses_configured_center_on_ground(self):
        for config in ("panda.yaml", "kuka.yaml", "ur3.yaml"):
            with self.subTest(config=config):
                cfg = load_config(ROOT / "config" / config)
                cfg["task"]["place_pos"][1] += 0.02
                sim = Simulator(cfg)
                robot, task = sim.robot, sim.task
                scene = mujoco.MjvScene(robot.model, maxgeom=8)
                viewer = SimpleNamespace(user_scn=scene)
                pos, _ = robot.ee_pose()
                draw_scene(viewer, task, pos)
                self.assertEqual(scene.ngeom, 7)  # four placement edges, two track rails, one target marker
                for rail in (scene.geoms[4], scene.geoms[5]):
                    self.assertAlmostEqual(rail.size[0], sim.pickup.amplitude)
                np.testing.assert_allclose(np.mean([scene.geoms[i].pos[:2] for i in (4, 5)], axis=0),
                                           sim.pickup.center[:2], atol=1e-7)
                edges = [scene.geoms[i] for i in range(4)]
                self.assertTrue(all(g.type == mujoco.mjtGeom.mjGEOM_BOX for g in edges))
                np.testing.assert_allclose(np.mean([g.pos[:2] for g in edges], axis=0), task.place_pos[:2])
                for g in edges:
                    self.assertGreater(g.pos[2] - g.size[2], robot.data.geom_xpos[task.ground_gid, 2])
                    np.testing.assert_allclose(g.rgba, PLACE_TARGET_COLOR)

    def test_grasp_configs_use_integral_and_no_payload_feedforward(self):
        for config, mass in (("panda.yaml", 5.0), ("kuka.yaml", 5.0), ("ur3.yaml", 0.1)):
            with self.subTest(config=config):
                sim = Simulator(load_config(ROOT / "config" / config))
                task, dyn = sim.task, sim.dyn_ctrl
                self.assertEqual(dyn.payload_mass, 0.0)
                self.assertGreater(dyn.ki, 0)
                self.assertEqual(sim.robot.model.body_mass[task.cube_bid], mass)
                sim.robot.forward()
                dq = np.zeros(sim.robot.n_arm)
                calc_payload = dyn._calc_payload_torque
                with (patch.object(dyn, "_calc_payload_torque", wraps=calc_payload) as payload,
                      patch.object(dyn, "_update_integral", wraps=dyn._update_integral) as integral):
                    for phase in range(task.MOVE_TO_INIT, task.FAILED + 1):
                        task.phase = phase
                        sim.compute_arm_torque(dq)
                        np.testing.assert_array_equal(calc_payload(**payload.call_args.kwargs), dq)
                        if phase in (task.LIFT_CUBE, task.MOVE_TO_PLACE_ABOVE, task.MOVE_TO_PLACE_HEIGHT):
                            expected_mode = "track"
                        elif phase in (task.RELEASE_CUBE, task.RETREAT, task.MOVE_BACK_TO_INIT):
                            expected_mode = "decay"
                        elif phase == task.FAILED:
                            expected_mode = "hold"
                        else:
                            expected_mode = "reset"
                        self.assertEqual(integral.call_args.args[-1], expected_mode)

    def test_integral_uses_torque_headroom_and_can_back_off_after_saturation(self):
        sim = Simulator(load_config(ROOT / "config" / "panda.yaml"))
        dyn = DSCController(sim.robot, {"filter_gain": 20.0, "kd": 1.0, "ki": 1.0 / sim.robot.dt,
                                       "tau_limit": 10.0, "integral_torque_limit": 3.0})
        tau = np.array([9.0, -9.0, 0.0, 12.0, -12.0, 0.0, 0.0])
        error = np.array([5.0, -5.0, 5.0, 5.0, -5.0, 0.0, 0.0])
        dyn._update_integral(tau, error, "track")
        np.testing.assert_allclose(dyn.integral_torque, [1, -1, 3, 0, 0, 0, 0])
        dyn._update_integral(tau, np.array([-1, 1, -1, -1, 1, 0, 0]), "track")
        expected = np.array([0, 0, 2, -1, 1, 0, 0])
        np.testing.assert_allclose(dyn.integral_torque, expected)
        dyn._update_integral(tau, None, "hold")
        np.testing.assert_allclose(dyn.integral_torque, expected)
        dyn._update_integral(tau, None, "decay")
        self.assertLess(np.linalg.norm(dyn.integral_torque), np.linalg.norm(expected))
        self.assertGreater(np.linalg.norm(dyn.integral_torque), 0.0)
        dyn._update_integral(tau, None, "reset")
        np.testing.assert_array_equal(dyn.integral_torque, np.zeros_like(tau))

    def test_grip_force_tracks_physical_weight_independent_of_arm_payload_feedforward(self):
        cfg = load_config(ROOT / "config" / "panda.yaml")
        cfg["dynamic_controller"]["payload_mass"] = 0.0
        sim = Simulator(cfg)
        task, model = sim.task, sim.robot.model
        self.assertAlmostEqual(task.grip_force_target, 49.05)
        model.body_mass[task.cube_bid] = 2.5
        self.assertAlmostEqual(task.grip_force_target, 24.525)
        model.opt.gravity *= 0.5
        self.assertAlmostEqual(task.grip_force_target, 12.2625)
        model.body_mass[task.cube_bid] = 0.1
        self.assertEqual(task.grip_force_target, task.grip_min_force)

    def test_robots_lift_and_place_on_support_before_opening(self):
        heavy_cases = ((0.1, 0), (5.0, 0), (5.0, 2), (5.0, 7))
        ur3_cases = tuple((None, seed) for seed in (0, 2, 7, 12))  # 用模型中原有的 100 g 质量
        for config, cases in (("panda.yaml", heavy_cases), ("kuka.yaml", heavy_cases),
                              ("ur3.yaml", ur3_cases)):
            for mass, seed in cases:
                with self.subTest(config=config, mass=mass, seed=seed):
                    penetration_limit = 0.001 if config in ("panda.yaml", "ur3.yaml") else None
                    task, events = self.run_task(config, mass=mass, seed=seed,
                                                 max_finger_penetration=penetration_limit)
                    self.assertTrue(task.succeeded, task.failure_reason)
                    (left, right, _), z_at_grasp = events[task.LIFT_CUBE]
                    self.assertGreaterEqual(min(left, right), 0.9 * task.grip_force_target)
                    _, z_at_transport = events[task.MOVE_TO_PLACE_ABOVE]
                    self.assertGreater(z_at_transport - z_at_grasp, 0.1)
                    (_, _, release_force), _ = events[task.RELEASE_CUBE]
                    self.assertGreaterEqual(release_force, task.min_support_force)
                    self.assertLessEqual(release_force, task.max_support_force)
                    self.assertLessEqual(np.linalg.norm(task._cube_pos()[:2] - task.place_pos[:2]),
                                         task.place_xy_tol)
                    self.assertAlmostEqual(task._contact_loads()[2], task.cube_weight, delta=0.1)
                    self.assertTrue(task.placement_confirmed)
                    robot = task.robot
                    scene = mujoco.MjvScene(robot.model, maxgeom=8)
                    viewer = SimpleNamespace(user_scn=scene)
                    pos, _ = robot.ee_pose()
                    draw_scene(viewer, task, pos)
                    np.testing.assert_allclose(scene.geoms[0].rgba, PLACE_CONFIRMED_COLOR)
                    # 即使已经回位，方块被抬离承托面后也不能显示绿色。
                    cube_jid = robot.model.body_jntadr[task.cube_bid]
                    cube_qadr = robot.model.jnt_qposadr[cube_jid]
                    robot.data.qpos[cube_qadr + 2] += 0.05
                    robot.forward()
                    self.assertFalse(task.placement_confirmed)
                    draw_scene(viewer, task, pos)
                    np.testing.assert_allclose(scene.geoms[0].rgba, PLACE_TARGET_COLOR)
                    # 地面承托也不能弥补位置超差。
                    robot.data.qpos[cube_qadr + 2] -= 0.05
                    robot.data.qpos[cube_qadr] += 2 * task.place_xy_tol
                    robot.forward()
                    self.assertFalse(task.placement_confirmed)

    def test_moving_blocks_are_caught_while_in_motion(self):
        for config in ("panda.yaml", "kuka.yaml", "ur3.yaml"):
            with self.subTest(config=config):
                task, events = self.run_task(config, verify_moving_pickup=True)
                self.assertIn(task.LIFT_CUBE, events)
                self.assertTrue(task.succeeded, task.failure_reason)
                self.assertTrue(task.placement_confirmed)

    def test_disabled_pickup_keeps_the_fixed_block_mode(self):
        for config in ("panda.yaml", "kuka.yaml", "ur3.yaml"):
            with self.subTest(config=config):
                task, events = self.run_task(config, static_pickup=True)
                self.assertIsNone(task.pickup)
                self.assertIn(task.RELEASE_CUBE, events)
                self.assertTrue(task.succeeded, task.failure_reason)
                self.assertTrue(task.placement_confirmed)

    def test_over_limit_or_unreachable_grip_does_not_lift(self):
        cases = (({"grip_force_cap": 40.0}, "超过上限"),
                 ({"actuator_limit": 20.0}, "夹持力未稳定达标"))
        for kwargs, message in cases:
            with self.subTest(**kwargs):
                task, events = self.run_task("kuka.yaml", **kwargs)
                self.assertEqual(task.phase, task.FAILED)
                self.assertIn(message, task.failure_reason)
                self.assertEqual(events, {})

    def test_slip_and_lift_timeout_both_stop_before_release(self):
        cases = (("panda.yaml", {"force_slip": True}, "夹持不稳"),
                 ("kuka.yaml", {"force_lift_timeout": True}, "抬升超时"))
        for config, kwargs, message in cases:
            with self.subTest(config=config):
                task, events = self.run_task(config, **kwargs)
                self.assertEqual(task.phase, task.FAILED)
                self.assertIn(message, task.failure_reason)
                self.assertIn(task.LIFT_CUBE, events)
                self.assertNotIn(task.RELEASE_CUBE, events)


if __name__ == "__main__":
    unittest.main()
