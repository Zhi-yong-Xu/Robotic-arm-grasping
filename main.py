"""抓放仿真入口: python main.py --config config/panda.yaml"""
import argparse

from src.config import load_config
from src.simulation import Simulator
from src.registry import (
    robot_registry, observer_registry,
    kinematic_registry, dynamic_registry, task_registry,
)
from src import robot as _r                   # noqa: F401
from src import observer as _o                # noqa: F401
from src import kinematic_controller as _k    # noqa: F401
from src import dynamic_controller as _d      # noqa: F401
from src import task as _task                 # noqa: F401  ← 注册 PandaGraspTask


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="config/panda.yaml")
    args = parser.parse_args()
    cfg = load_config(args.config)
    if "task" not in cfg:
        parser.error("抓放配置必须包含 task 区块")

    print("=" * 60)
    print(f"机器人    : {cfg['robot']['type']}    可选: {robot_registry.available}")

    print(f"任务      : {cfg['task']['type']}    可选: {task_registry.available}")

    vision_cfg = cfg.get("vision", {})
    perception = "仿真真值对照"
    if vision_cfg.get('enabled'):
        camera = vision_cfg.get('camera', 'wrist_cam')
        mode = vision_cfg.get('servo_mode', 'pbvs')
        control = 'four-corner IBVS' if mode == 'ibvs' else mode.upper()
        perception = f"RGB ArUco ({camera}) + {control}"
    moving = cfg["simulation"].get("moving_pickup", {}).get("enabled", False)
    print(f"抓放定位  : {perception}；往复滑台：{'开启' if moving else '关闭'}")
    print(f"观测器    : {cfg['observer']['type']}    可选: {observer_registry.available}")
    print(f"运动学控制: {cfg['kinematic_controller']['type']}  可选: {kinematic_registry.available}")
    print(f"动力学控制: {cfg['dynamic_controller']['type']}  可选: {dynamic_registry.available}")
    print("=" * 60)

    Simulator(cfg).run()


if __name__ == "__main__":
    main()