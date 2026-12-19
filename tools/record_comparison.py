"""Record paired PBVS/IBVS demos from the live MuJoCo controller and its RGB frames."""

import argparse
from contextlib import ExitStack, contextmanager
import math
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

import cv2
import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import main  # noqa: E402,F401 -- register robots, controllers, and task
from src.camera_preview import CameraPreview  # noqa: E402
from src.config import load_config  # noqa: E402
from src.simulation import Simulator  # noqa: E402
from src.visualization import _draw_pickup_track, _draw_place_frame  # noqa: E402


ROBOTS = {"panda": "Franka Panda", "kuka": "KUKA iiwa14", "ur3": "Universal Robots UR3"}
# Fixed observer viewpoints for the video only: (look-at, azimuth, elevation, distance).
OBSERVERS = {
    "panda": ((.37, -.12, .30), 110, -34, 1.33),
    "kuka": ((.43, -.13, .33), 110, -34, 1.47),
    "ur3": ((0., -.18, .23), 200, -35, .98),
}
MODES = {"pbvs": "World-space position feedback", "ibvs": "Four-corner image feedback"}
PHASES = (
    "Initialize", "Track moving cube", "Open gripper", "Track and descend",
    "Close gripper", "Verify grasp", "Lift off tray", "Find and approach placement",
    "Lower to support", "Release cube", "Retreat and verify", "Return to start",
    "Placement verified", "Task failed",
)
WIDTH, HEIGHT = 800, 896
FPS = 30
BG = (24, 20, 17)  # BGR
PANEL = (37, 30, 24)
TEXT = (248, 242, 233)
MUTED = (184, 174, 156)
MODE_COLOR = {"pbvs": (235, 189, 81), "ibvs": (145, 182, 255)}


def label(frame, value, x, y, size=.52, color=TEXT, bold=False):
    cv2.putText(frame, value, (x, y), cv2.FONT_HERSHEY_SIMPLEX,
                size, color, 2 if bold else 1, cv2.LINE_AA)


@contextmanager
def encoder(path):
    command = [
        "ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo",
        "-pixel_format", "bgr24", "-video_size", f"{WIDTH}x{HEIGHT}",
        "-framerate", str(FPS), "-i", "pipe:0", "-an", "-c:v", "libx264",
        "-threads", "3", "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p", str(path),
    ]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as process:
        try:
            yield process.stdin
        finally:
            process.stdin.close()
        if process.wait() != 0:
            raise RuntimeError("FFmpeg failed to encode a mode recording")


def panel(robot_name, mode, workspace, wrist, sim, feedback, close_speed):
    frame = np.full((HEIGHT, WIDTH, 3), BG, dtype=np.uint8)
    task, vision = sim.task, sim.vision
    accent = MODE_COLOR[mode]
    frame[:4] = accent
    label(frame, mode.upper(), 16, 37, 1.0, accent, bold=True)
    label(frame, ROBOTS[robot_name], 137, 28, .70, bold=True)
    label(frame, MODES[mode], 137, 49, .49, MUTED)
    label(frame, f"{sim.robot.data.time:05.2f} s", 682, 29, .63)
    label(frame, "SIM TIME", 684, 48, .37, MUTED)

    # This fixed external view is for the audience only, never an input to the controller.
    frame[60:460] = cv2.cvtColor(workspace, cv2.COLOR_RGB2BGR)
    cv2.rectangle(frame, (0, 60), (242, 87), PANEL, -1)
    label(frame, "SCENE / OBSERVER VIEW", 12, 78, .44)
    label(frame, PHASES[task.phase], 16, 486, .64,
          (140, 235, 138) if task.placement_confirmed else TEXT, bold=True)
    label(frame, "WRIST CAMERA / CONTROLLER RGB", 16, 517, .47, accent)
    view_w = 480
    view_h = round(vision.height * view_w / vision.width)
    if wrist is not None:
        frame[525:525 + view_h, 16:16 + view_w] = cv2.resize(
            wrist, (view_w, view_h), interpolation=cv2.INTER_AREA)

    frame[501:885, 510:784] = PANEL
    label(frame, "LIVE CONTROL", 524, 526, .48, accent, bold=True)
    used = [str(m.tag_id) for m in vision.frame_markers if m.used]
    label(frame, "Tags used: " + (", ".join(used) or "--"), 524, 551)
    if mode == "ibvs" and feedback is not None:
        f = vision.height / (2 * math.tan(math.radians(vision.fovy) / 2))
        err = f * math.sqrt(float(np.sum(feedback.error ** 2)) / 4)
        label(frame, f"Corner RMS: {err:5.1f} px", 524, 576)
        label(frame, f"Feature: {feedback.observation.marker}", 524, 599, .47, MUTED)
    elif mode == "ibvs":
        label(frame, "No active corner feedback", 524, 576, .49)
    else:
        label(frame, "Position error in world XYZ", 524, 576, .49)

    cv2.line(frame, (524, 616), (769, 616), MUTED, 1)
    label(frame, "OBSERVED OUTCOME", 524, 640, .45, accent, bold=True)
    speed = "--" if close_speed is None else f"{100 * close_speed:.1f} cm/s"
    label(frame, "Cube speed at close", 524, 663, .45, MUTED)
    label(frame, speed, 524, 689, .63, bold=True)
    support = task._contact_loads()[2]
    label(frame, f"Ground load: {support:5.1f} N", 524, 722, .52)
    if task.placement_confirmed:
        label(frame, "Placement confirmed", 524, 747, .52, (140, 235, 138), bold=True)
    else:
        label(frame, "Placement not yet verified", 524, 747, .49, MUTED)
    label(frame, "#10/#11 cube   #12/#14 tray", 524, 790, .43, MUTED)
    label(frame, "#13 placement reference", 524, 810, .43, MUTED)
    if mode == "ibvs":
        label(frame, "White / orange: tracked corners", 524, 843, .41, MUTED)
        label(frame, "Cyan crosses: desired corners", 524, 864, .41, MUTED)
    else:
        label(frame, "Colored outline: used tag", 524, 843, .43, MUTED)
        label(frame, "Gray outline: decoded only", 524, 864, .43, MUTED)
    return frame


def record_mode(robot_name, mode, seed, path):
    np.random.seed(seed)  # Both modes start at the same randomized cube position.
    cfg = load_config(ROOT / "config" / f"{robot_name}.yaml")
    cfg["vision"]["servo_mode"] = mode
    sim = Simulator(cfg)
    robot, task, vision = sim.robot, sim.task, sim.vision
    if vision is None or not sim.pickup.enabled:
        raise RuntimeError("Recording requires enabled wrist vision and moving pickup")
    preview = CameraPreview(vision.name, mode)
    preview.cv = cv2  # Reuse preview overlays, without opening a desktop window.
    wrist = last_frame = None
    shown_time = -np.inf
    frames = 0
    image_phases = set()
    place_corners_used = False
    close_speed = None
    body_velocity = np.zeros(6)
    camera = mujoco.MjvCamera()
    camera.lookat[:], camera.azimuth, camera.elevation, camera.distance = OBSERVERS[robot_name]
    with ExitStack() as stack:
        stack.callback(vision.close)
        renderer = stack.enter_context(mujoco.Renderer(robot.model, height=400, width=WIDTH))
        pipe = stack.enter_context(encoder(path))
        for _ in range(round(45 / robot.dt)):
            robot.forward()
            old_phase = task.phase
            traj = task.update(robot.data.time, *robot.ee_pose())
            ref, _ = sim.reference_twist(traj)
            dq = sim.kin_ctrl.compute(traj, ref)["dq"]
            if old_phase != task.phase and task.phase == task.CLOSE_GRIPPER:
                # Read ground truth strictly for the display, not for the controller.
                mujoco.mj_objectVelocity(robot.model, robot.data, mujoco.mjtObj.mjOBJ_BODY,
                                         task.cube_bid, body_velocity, 0)
                close_speed = np.linalg.norm(body_velocity[3:5])
            feedback = sim.kin_ctrl.image_feedback
            if feedback is not None:
                image_phases.add(old_phase)
                if old_phase == task.MOVE_TO_PLACE_HEIGHT:
                    place_corners_used |= feedback.observation is vision.image_observations.get("place")
            if vision.frame_time != shown_time:
                annotated = preview.annotated_image(vision.rgb, vision.frame_markers, feedback,
                                                   frame_time=vision.frame_time, fovy=vision.fovy)
                wrist = annotated[:vision.height, :vision.width]
                shown_time = vision.frame_time
            if robot.data.time + robot.dt * .01 >= frames / FPS or task.done:
                renderer.update_scene(robot.data, camera=camera)
                renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0
                _draw_place_frame(renderer.scene, task)
                _draw_pickup_track(renderer.scene, task)
                last_frame = panel(robot_name, mode, renderer.render(), wrist,
                                   sim, feedback, close_speed).tobytes()
                pipe.write(last_frame)
                frames += 1
            if task.done:
                break
            sim.step(sim.compute_arm_torque(dq))

        if not (task.succeeded and task.placement_confirmed):
            raise RuntimeError(f"{robot_name} {mode}: {task.failure_reason or 'placement not verified'}")
        if close_speed is None or close_speed < task.min_pickup_speed:
            raise RuntimeError(f"{robot_name} {mode}: cube was not moving fast enough at close")
        if mode == "ibvs" and not (
            task.MOVE_TO_GRAB_HEIGHT in image_phases and place_corners_used
        ):
            raise RuntimeError(f"{robot_name}: missing IBVS feedback during pickup or placement descent")
        if mode == "pbvs" and image_phases:
            raise RuntimeError(f"{robot_name}: unexpected IBVS feedback in PBVS recording")
        for _ in range(FPS):  # Hold the verified final frame for one second.
            pipe.write(last_frame)
    print(f"{robot_name} {mode}: verified at {robot.data.time:.2f} s, "
          f"cube {100 * close_speed:.1f} cm/s at close", flush=True)
    return frames + FPS


def record_pair(name, seed, target):
    with TemporaryDirectory(prefix="grasp-compare-", dir=target.parent) as scratch:
        tmp = Path(scratch)
        left, right = tmp / "pbvs.mp4", tmp / "ibvs.mp4"
        counts = [record_mode(name, mode, seed, path)
                  for mode, path in zip(MODES, (left, right))]
        filters = []
        for i, count in enumerate(counts):
            filters.append(f"[{i}:v]tpad=stop_mode=clone:stop={max(counts) - count}[v{i}]")
        filters.append("[v0][v1]hstack=inputs=2:shortest=1[out]")
        result = tmp / "pair.mp4"
        subprocess.run([
            "ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-i", str(left), "-i", str(right),
            "-filter_complex", ";".join(filters), "-map", "[out]", "-an", "-c:v", "libx264",
            "-threads", "4", "-preset", "medium", "-crf", "19", "-pix_fmt", "yuv420p",
            "-movflags", "+faststart", str(result),
        ], check=True)
        result.replace(target)
    print(f"Wrote {target}", flush=True)


def cli():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot", choices=ROBOTS, action="append", help="Repeat for a subset of robots")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--out-dir", type=Path, default=ROOT / "docs" / "videos")
    args = parser.parse_args()
    if shutil.which("ffmpeg") is None:
        parser.error("FFmpeg with the libx264 encoder must be available on PATH")
    out = args.out_dir.resolve()
    out.mkdir(parents=True, exist_ok=True)
    for name in args.robot or ROBOTS:
        record_pair(name, args.seed, out / f"{name}-pbvs-vs-ibvs.mp4")


if __name__ == "__main__":
    cli()
