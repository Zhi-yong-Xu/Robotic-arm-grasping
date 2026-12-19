"""MuJoCo Viewer 中的放置区、取件轨道与末端标记，不参与碰撞。"""
import mujoco
import numpy as np


PLACE_TARGET_COLOR = (0.20, 0.82, 0.68, 1.0)
PLACE_CONFIRMED_COLOR = (0.42, 1.0, 0.22, 1.0)
_IDENTITY = np.eye(3).ravel()


def _draw_place_frame(scene, task):
    if task.place_pos is None or scene.maxgeom - scene.ngeom < 4:
        return
    model, data = task.robot.model, task.robot.data
    x, y = task.place_pos[:2]
    # 方框内缘围住方块足迹并留出放置容差；成功仍以状态机的圆形中心容差为准。
    cube_half_width = max((max(model.geom_size[gid, :2]) for gid in task.cube_gids
                           if model.geom_type[gid] == mujoco.mjtGeom.mjGEOM_BOX), default=0.02)
    half_span = cube_half_width + task.place_xy_tol
    stroke = 0.0015
    top = half_span + 2 * stroke
    edge = half_span + stroke
    # 当前所有场景的承托面均为水平 ground 平面，略微抬高避免深度冲突。
    z = data.geom_xpos[task.ground_gid, 2] + 0.001
    color = PLACE_CONFIRMED_COLOR if task.placement_confirmed else PLACE_TARGET_COLOR
    for dx, dy, sx, sy in ((edge, 0, stroke, top), (-edge, 0, stroke, top),
                           (0, edge, half_span, stroke), (0, -edge, half_span, stroke)):
        geom = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_BOX,
                            (sx, sy, 0.0005), (x + dx, y + dy, z), _IDENTITY, color)
        geom.emission = 0.5  # 机械臂阴影下仍可辨认方框颜色。
        scene.ngeom += 1


def _draw_pickup_track(scene, task):
    """画出滑台中心的行程范围，作为观察水平位移的静止参照。"""
    pickup = task.pickup
    if pickup is None or scene.maxgeom - scene.ngeom < 2:
        return
    data = task.robot.data
    axis = pickup.axis
    across = np.array([-axis[1], axis[0], 0.0])
    rotation = np.column_stack((axis, across, [0.0, 0.0, 1.0])).ravel()
    center = pickup.center
    center[2] = data.geom_xpos[task.ground_gid, 2] + 0.001
    for offset in (-0.064, 0.064):
        geom = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_BOX,
                            (pickup.amplitude, 0.002, 0.0005), center + offset * across,
                            rotation, (0.37, 0.67, 0.94, 1.0))
        geom.emission = 0.4
        scene.ngeom += 1


def draw_scene(viewer, task, target_pos):
    """按场景配置刷新地面的放置框和当前末端目标点。"""
    scene = viewer.user_scn
    scene.ngeom = 0
    _draw_place_frame(scene, task)
    _draw_pickup_track(scene, task)
    if scene.ngeom < scene.maxgeom:
        mujoco.mjv_initGeom(scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE,
                            (0.006, 0, 0), target_pos, _IDENTITY, (1, 1, 0, 0.8))
        scene.ngeom += 1
