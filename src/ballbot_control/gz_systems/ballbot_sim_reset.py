"""
Gazebo (gz-sim 8) Python system: put models back upright at rest, for gui_bridge's "Release E-stop".

`gz service .../set_pose` only moves a model: its velocities survive the teleport, so a ball that was
still rolling after a fall rolls away at once and the robot drops off it (and can end up inside the floor).
This system moves the models AND brings them to rest: for a short hold time it re-sends the pose and
applies a damping wrench (-m v / dt, -I w / dt, one time step at a time) to every link, and resets all
joint velocities. Link.set_linear_velocity is NOT used on purpose: that command stays on the link after
the hold and keeps overriding the physics (the robot can no longer be pushed or move).

Loaded into the running world by gui_bridge (entity/system/add, PythonSystemLoader, module_name
ballbot_sim_reset); GZ_SIM_SYSTEM_PLUGIN_PATH must contain this folder (gazebo_sim.launch.py sets it).

  request : /world/<world>/ballbot/reset       gz.msgs.Pose_V  one pose per model (name + pose)
  reply   : /world/<world>/ballbot/reset_done  gz.msgs.Boolean true when done, false if a model is missing
"""
import threading

from gz.math7 import Pose3d
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.sim8 import Joint, Link, Model, World, world_entity
from gz.transport13 import Node

HOLD_S = 0.5    # [s] sim time the models are pinned and damped
GAIN = 0.1      # fraction of each link's momentum removed per time step (higher is unstable:
                # velocities reach the system a step late)


class BallbotSimReset:
    def __init__(self):
        self.lock = threading.Lock()
        self.request = None   # list of (name, Pose3d) waiting for pre_update
        self.active = None    # (models, end_time) while holding
        self.node = Node()
        self.pub = None

    def configure(self, entity, sdf, ecm, event_mgr):
        self.world = World(world_entity(ecm))
        base = f'/world/{self.world.name(ecm) or "empty"}/ballbot'
        self.pub = self.node.advertise(f'{base}/reset_done', Boolean)
        self.node.subscribe(Pose_V, f'{base}/reset', self.on_request)

    def on_request(self, msg):
        poses = []
        for p in msg.pose:
            q = p.orientation
            w = q.w if (q.w or q.x or q.y or q.z) else 1.0
            poses.append((p.name, Pose3d(p.position.x, p.position.y, p.position.z, w, q.x, q.y, q.z)))
        with self.lock:
            self.request = poses

    def damp(self, ecm, model, dt):
        for le in model.links(ecm):
            link = Link(le)
            link.enable_velocity_checks(ecm, True)   # velocities are reported from the next step on
            v = link.world_linear_velocity(ecm)
            w = link.world_angular_velocity(ecm)
            inertial = link.world_inertial(ecm)
            inertia = link.world_inertia_matrix(ecm)
            if v is None or w is None or inertial is None or inertia is None:
                continue
            mass = inertial.mass_matrix().mass()
            link.add_world_wrench(ecm, v * (-GAIN * mass / dt), (inertia * w) * (-GAIN / dt))
        for je in model.joints(ecm):
            Joint(je).reset_velocity(ecm, [0.0])

    def pre_update(self, info, ecm):
        if info.paused:
            return
        t = info.sim_time.total_seconds()
        with self.lock:
            req, self.request = self.request, None
        if req is not None:
            models = []
            for name, pose in req:
                e = self.world.model_by_name(ecm, name)
                if not e:
                    self.pub.publish(Boolean(data=False))
                    return
                models.append((Model(e), pose))
            self.active = (models, t + HOLD_S)
        if self.active is None:
            return
        models, end = self.active
        dt = max(info.dt.total_seconds(), 1e-4)
        for model, pose in models:
            model.set_world_pose_cmd(ecm, pose)
            self.damp(ecm, model, dt)
        if t >= end:
            self.active = None
            self.pub.publish(Boolean(data=True))


def get_system():
    return BallbotSimReset()
