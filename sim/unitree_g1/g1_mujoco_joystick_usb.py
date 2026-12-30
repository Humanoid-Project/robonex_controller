"""Walk the Unitree G1 (VR-teleop model) in MuJoCo with the RadioMaster Pocket.

Policy: unitree_rl_gym pre-trained G1 walker (12 leg joints, 47 obs, 50 Hz).
Model:  g1_29dof_mode_15_with_dex1_1.urdf from the VR teleop. Waist, arm and gripper joints are
        removed so those links stay rigid at zero pose, like the g1_12dof model the policy was
        trained on.

Env:  G1_URDF         g1_29dof_mode_15_with_dex1_1.urdf (Unitree asset, meshes/ beside it)
      UNITREE_RL_GYM  unitree_rl_gym checkout (policy deploy/pre_train/g1/motion.pt, config g1.yaml)
      JOYSTICK        joystick device, default /dev/input/js0
"""
import os
import struct
import time

import mujoco
import mujoco.viewer
import numpy as np
import torch
import yaml

G1_URDF = os.environ.get("G1_URDF")
GYM = os.environ.get("UNITREE_RL_GYM")
JOYSTICK = os.environ.get("JOYSTICK", "/dev/input/js0")

LEGS = [f"{s}_{j}_joint" for s in ("left", "right")
        for j in ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")]
TORQUE_LIMIT = np.array([88, 139, 88, 139, 50, 50] * 2, dtype=np.float32)   # g1_12dof.xml actuatorfrcrange

# Pocket USB joystick, EdgeTX Classic AETR: a0 right X, a1 right Y, a2 left Y (throttle), a3 left X.
# (axis, sign, max): flip a sign if the robot goes the wrong way. Policy trained on +-1 for all three.
STICKS = {"vx": (1, +1, 0.8), "vy": (0, -1, 0.5), "wz": (3, -1, 0.8)}
DEADBAND = 0.05


class Joystick:
    """Linux joystick API (struct js_event), non-blocking. Any read error zeroes the command."""
    lost = "JOYSTICK LOST"

    def __init__(self, path):
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        self.axes = [0.0] * 8
        self.alive = True

    def poll(self):
        try:
            while True:
                _, value, kind, number = struct.unpack("IhBB", os.read(self.fd, 8))
                if kind & 0x02 and number < len(self.axes):
                    self.axes[number] = value / 32767.0
        except BlockingIOError:
            pass
        except OSError:   # unplugged
            self.alive = False

    def command(self):
        self.poll()
        if not self.alive:
            return np.zeros(3, dtype=np.float32)
        out = []
        for axis, sign, limit in STICKS.values():
            v = sign * self.axes[axis]
            v = 0.0 if abs(v) < DEADBAND else (v - np.copysign(DEADBAND, v)) / (1 - DEADBAND)
            out.append(v * limit)
        return np.array(out, dtype=np.float32)


def load_model(dt):
    spec = mujoco.MjSpec.from_file(G1_URDF)
    spec.meshdir = os.path.dirname(G1_URDF)
    for joint in list(spec.joints):
        if joint.name not in LEGS:
            spec.delete(joint)
    for joint in spec.joints:   # g1_12dof.xml joint defaults
        joint.damping, joint.armature, joint.frictionloss = [0.001, 0, 0], 0.01, 0.1
    spec.body("pelvis").add_freejoint()
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05], rgba=[0.3, 0.35, 0.4, 1])
    spec.worldbody.add_light(pos=[0, 0, 3], dir=[0, 0, -1], type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
    spec.option.timestep = dt
    model = spec.compile()
    names = [model.joint(i).name for i in range(1, model.njnt)]
    assert names == LEGS, names
    return model


def gravity_in_body(q):
    w, x, y, z = q
    return np.array([2 * (-z * x + w * y), -2 * (z * y + w * x), 1 - 2 * (w * w + z * z)])


def hold(qpos, anchor):
    """Small velocity command back to anchor (x, y, yaw): with a zero command the policy steps in place and drifts."""
    yaw = yaw_of(qpos)
    dx, dy = anchor[:2] - qpos[:2]
    error = [np.cos(yaw) * dx + np.sin(yaw) * dy, -np.sin(yaw) * dx + np.cos(yaw) * dy,
             (anchor[2] - yaw + np.pi) % (2 * np.pi) - np.pi]
    return np.clip(error, -0.3, 0.3).astype(np.float32)


def yaw_of(qpos):
    w, x, y, z = qpos[3:7]
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def main():
    if not (G1_URDF and GYM):
        raise SystemExit("set G1_URDF=/path/to/g1_29dof_mode_15_with_dex1_1.urdf and "
                         "UNITREE_RL_GYM=/path/to/unitree_rl_gym")
    with open(os.path.join(GYM, "deploy/deploy_mujoco/configs/g1.yaml")) as f:
        cfg = yaml.safe_load(f)
    dt, decimation = cfg["simulation_dt"], cfg["control_decimation"]
    kps, kds = np.array(cfg["kps"], np.float32), np.array(cfg["kds"], np.float32)
    default = np.array(cfg["default_angles"], np.float32)
    cmd_scale = np.array(cfg["cmd_scale"], np.float32)
    policy = torch.jit.load(os.path.join(GYM, "deploy/pre_train/g1/motion.pt"))

    model = load_model(dt)
    data = mujoco.MjData(model)
    data.qpos[2] = 0.793   # g1_12dof.xml pelvis height
    data.qpos[7:] = default
    pad = Joystick(JOYSTICK)

    action = np.zeros(12, np.float32)
    target = default.copy()
    obs = np.zeros(cfg["num_obs"], np.float32)
    cmd = np.zeros(3, np.float32)
    step = 0
    anchor = None   # where the sticks were released
    with mujoco.viewer.launch_passive(model, data) as viewer:
        due = time.time()
        while viewer.is_running():
            tau = kps * (target - data.qpos[7:]) - kds * data.qvel[6:]
            data.qfrc_applied[6:] = np.clip(tau, -TORQUE_LIMIT, TORQUE_LIMIT)
            mujoco.mj_step(model, data)
            step += 1
            if step % decimation == 0:
                cmd = pad.command()
                if cmd.any():
                    anchor, walk = None, cmd
                else:
                    if anchor is None:
                        anchor = np.array([*data.qpos[:2], yaw_of(data.qpos)])
                    walk = hold(data.qpos, anchor)
                phase = (step * dt) % 0.8 / 0.8
                obs[0:3] = data.qvel[3:6] * cfg["ang_vel_scale"]
                obs[3:6] = gravity_in_body(data.qpos[3:7])
                obs[6:9] = walk * cmd_scale
                obs[9:21] = (data.qpos[7:] - default) * cfg["dof_pos_scale"]
                obs[21:33] = data.qvel[6:] * cfg["dof_vel_scale"]
                obs[33:45] = action
                obs[45:47] = np.sin(2 * np.pi * phase), np.cos(2 * np.pi * phase)
                action = policy(torch.from_numpy(obs).unsqueeze(0)).detach().numpy().squeeze()
                target = action * cfg["action_scale"] + default
                if step % (decimation * 10) == 0:
                    print(f"\rvx {cmd[0]:+.2f}  vy {cmd[1]:+.2f}  wz {cmd[2]:+.2f}"
                          f"{'' if pad.alive else '  ' + pad.lost}\033[K", end="", flush=True)
                viewer.sync()
            # fixed schedule, so oversleeping one step is made up in the next; after a stall (> 0.1 s) start over
            due = max(due + dt, time.time() - 0.1)
            time.sleep(max(0.0, due - time.time()))


if __name__ == "__main__":
    main()
