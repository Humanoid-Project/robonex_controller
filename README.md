# robonex_controller

A RadioMaster Pocket (EdgeTX, ELRS) drives humanoid walking policies: first the Unitree G1 in MuJoCo, then RoboNex
in MuJoCo, then the real robot. The radio's sticks set the velocity command (vx, vy, wz) the policy follows.

## Setup
```bash
# Example
cd ~/humanoid_project
git clone https://github.com/unitreerobotics/unitree_rl_gym.git third_party/unitree_rl_gym   # G1 walking policy
git clone https://github.com/Humanoid-Project/robonex_controller.git
cd robonex_controller
python3 -m venv .venv
source .venv/bin/activate
pip install --extra-index-url https://download.pytorch.org/whl/cpu -r sim/unitree_g1/requirements.txt
```

Radio: power it on first, then connect the top USB port and choose **USB Joystick (HID)**. Plugged in while off,
the Pocket enters DFU (firmware) mode instead. Linux shows it as `EdgeTX Radiomaster Pocket Joystick` on
`/dev/input/js0`. Wireless: ExpressLRS Lua > **BLE Joystick**, then pair `ExpressLRS Joystick` over Bluetooth.

<br>

## Run
```bash
cd sim/unitree_g1
export G1_URDF=/path/to/g1_dex1_urdf/g1_29dof_mode_15_with_dex1_1.urdf   # Unitree asset, meshes/ beside it
export UNITREE_RL_GYM=~/humanoid_project/third_party/unitree_rl_gym
python g1_mujoco_joystick_usb.py   # JOYSTICK=/dev/input/js1 for another device
python test_g1_walk.py         # headless: 10 s at vx 0.5 m/s, must not fall
```

| Stick | Command | Max |
| :--- | :--- | :--- |
| Right stick up/down | vx (forward) | 0.8 m/s |
| Right stick left/right | vy (sideways) | 0.5 m/s |
| Left stick left/right | wz (turn) | 0.8 rad/s |

The left stick's up/down axis is the throttle and may not self-center, so it is not used. A wrong direction is a
sign flip in `STICKS`. Losing the joystick (unplugged) zeroes the command.

The policy is Unitree's pre-trained G1 walker (`unitree_rl_gym` `motion.pt`, 12 leg joints, 47 observations, 50 Hz).
The model is the G1 + Dex1 URDF used by `robonex_xr_teleoperate`; its waist, arm and gripper joints are removed so
those links stay rigid at zero pose, like the `g1_12dof` model the policy was trained on.

Switches SA-SE and the S1 pot are not on the USB joystick yet: the default radio model mixes only CH1-4. Mix them to
CH5-8 on the radio to use them.

<br>

## Structure

```text
robonex_controller/
├── README.md
├── docs/
│   └── pocket_manual_ko.md     # RadioMaster Pocket quick start guide, Korean
└── sim/
    └── unitree_g1/
        ├── g1_mujoco_joystick_usb.py   # joystick -> velocity command -> G1 policy in MuJoCo
        ├── test_g1_walk.py             # headless walk check
        └── requirements.txt
```

# License
Licensed under the [Apache License 2.0](LICENSE). Copyright 2026 RoboNex. See [NOTICE](NOTICE).
