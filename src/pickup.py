"""Physics-driven source of moving blocks: actuate a slide, never the cube."""

import math


class MovingPickup:
    def __init__(self, robot, cfg):
        self.robot = robot
        self.enabled = cfg.get("enabled", False)
        if not isinstance(self.enabled, bool):
            raise ValueError("simulation.moving_pickup.enabled must be true or false")

        model = robot.model
        if not self.enabled:
            # Older models have no slide. New models recover the fixed-pickup floor.
            try:
                surface = model.geom("pickup_slide_surface").id
            except KeyError:
                return
            model.geom_contype[surface] = model.geom_conaffinity[surface] = 0
            model.geom_rgba[surface, 3] = 0.0
            return

        body = model.body("pickup_slide")
        joint = model.joint("pickup_slide_joint")
        actuator = model.actuator("pickup_slide_act")
        self.body_id = body.id
        self.joint_id = joint.id
        self.actuator_id = actuator.id
        self.dof = int(model.jnt_dofadr[self.joint_id])
        self.amplitude = float(cfg.get("amplitude", 0.04))
        self.period = float(cfg.get("period", 8.0))
        low, high = model.actuator_ctrlrange[self.actuator_id]
        if not (math.isfinite(self.amplitude) and 0 < self.amplitude <= min(-low, high)):
            raise ValueError("moving_pickup.amplitude must be positive and within actuator ctrlrange")
        if not math.isfinite(self.period) or self.period <= 0:
            raise ValueError("moving_pickup.period must be finite and positive")

    @property
    def position(self):
        return self.robot.data.xpos[self.body_id]

    @property
    def axis(self):
        return self.robot.data.xaxis[self.joint_id]

    @property
    def center(self):
        qpos = self.robot.model.jnt_qposadr[self.joint_id]
        return self.position - self.axis * self.robot.data.qpos[qpos]

    @property
    def velocity(self):
        return self.axis * self.robot.data.qvel[self.dof]

    def command(self):
        if self.enabled:
            d = self.robot.data
            d.ctrl[self.actuator_id] = self.amplitude * math.sin(math.tau * d.time / self.period)
