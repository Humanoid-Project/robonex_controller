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

Receiver (RadioMaster RP3 V2) on a Jetson Orin NX, simulation on the laptop:
- Power the NX off, then wire `-` to pin 6, `5V` to pin 4, `T` to pin 10 and `R` to pin 8 of its 40-pin header. The NX user
  must be in the `dialout` group. Radio and receiver need the same ExpressLRS binding phrase.
- Connect the NX and the laptop with an Ethernet cable and let the laptop hand out the address (laptop `10.42.0.1`):
  `nmcli con modify "<wired connection>" ipv4.method shared && nmcli con up "<wired connection>"`.

<br>

## Run
```bash
cd sim/unitree_g1
export G1_URDF=/path/to/g1_dex1_urdf/g1_29dof_mode_15_with_dex1_1.urdf   # Unitree asset, meshes/ beside it
export UNITREE_RL_GYM=~/humanoid_project/third_party/unitree_rl_gym
python g1_mujoco_joystick_usb.py    # JOYSTICK=/dev/input/js1 for another device
python g1_mujoco_joystick_crsf.py   # receiver on the NX; there run: python3 nx/crsf_to_udp.py 10.42.0.1
python test_g1_walk.py              # headless: 10 s at vx 0.5 m/s, must not fall
python test_crsf.py                 # receiver input with fake packets, no hardware
```

| Stick | Command | Max |
| :--- | :--- | :--- |
| Right stick up/down | vx (forward) | 0.8 m/s |
| Right stick left/right | vy (sideways) | 0.5 m/s |
| Left stick left/right | wz (turn) | 0.8 rad/s |

The left stick's up/down axis is the throttle and may not self-center, so it is not used. A wrong direction is a
sign flip in `STICKS`. Losing the joystick (unplugged) or the
receiver data (0.5 s: radio off, cable out) zeroes the command.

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
├── nx/
│   └── crsf_to_udp.py          # runs on the Orin NX: receiver UART -> UDP to the laptop
└── sim/
    └── unitree_g1/
        ├── g1_mujoco_joystick_crsf.py  # same walker, sticks from the receiver on the NX
        ├── g1_mujoco_joystick_usb.py   # USB joystick -> velocity command -> G1 policy in MuJoCo
        ├── test_crsf.py                # receiver input check
        ├── test_g1_walk.py             # headless walk check
        └── requirements.txt
```

# License
Licensed under the [Apache License 2.0](LICENSE). Copyright 2026 RoboNex. See [NOTICE](NOTICE).
