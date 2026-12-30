<div align="center">
  <h1 align="center">RoboNex Controller</h1>
  <p align="center">
    <strong>Drive humanoid walking policies with a RadioMaster Pocket radio, over USB or a wireless ELRS receiver.</strong>
  </p>
  <p align="center">
    <img src="https://img.shields.io/badge/Python-3.12-blue.svg" alt="Python 3.12">
    <img src="https://img.shields.io/badge/MuJoCo-4.1.0-silver.svg" alt="MuJoCo 4.1.0">
    <a href="LICENSE"><img src="https://img.shields.io/badge/license-Apache2.0-yellow.svg" alt="License"></a>
  </p>
</div>

---

## 📖 Introduction

The radio's sticks set the velocity command (vx, vy, wz) that a walking policy follows.

| Robot | MuJoCo | Physical |
| :---: | :---: | :---: |
| Unitree G1 | ✅ Supported | - |
| RoboNex | Planned | Planned |

There are two ways to connect the radio:

```text
usb   Pocket ── USB ──> laptop (MuJoCo + policy)
crsf  Pocket ── ELRS 2.4 GHz ──> RP3 V2 receiver ── UART ──> Orin NX ── UDP ──> laptop (MuJoCo + policy)
```

### Directory Structure

- `controller`: Stick input (USB joystick, CRSF receiver) and its conversion to a velocity command
- `deploy/deploy_mujoco`: Walking policy in MuJoCo, with one configuration file per robot in `configs`
- `deploy/orin`: Program that runs on the Orin NX and forwards the receiver to the laptop
- `test`: Receiver input check that needs no hardware
- `doc`: [RadioMaster Pocket quick start guide (Korean)](doc/pocket_manual_ko.md)

## 📦 Installation

### 1. Create an environment

Python 3.10 cannot install the pinned MuJoCo version; use Python 3.12.

```bash
conda create -n robonex_controller python=3.12
conda activate robonex_controller
```

### 2. Install this repository

```bash
cd ~/humanoid_project
git clone https://github.com/Humanoid-Project/robonex_controller.git
cd robonex_controller
pip install --extra-index-url https://download.pytorch.org/whl/cpu -r requirements.txt
```

### 3. Download the G1 policy and model

Both come from [unitree_rl_gym](https://github.com/unitreerobotics/unitree_rl_gym).

```bash
git clone https://github.com/unitreerobotics/unitree_rl_gym.git ~/unitree_rl_gym
export UNITREE_RL_GYM=~/unitree_rl_gym
export G1_URDF=$UNITREE_RL_GYM/resources/robots/g1_description/g1_29dof_rev_1_0.urdf
```

`G1_URDF` can also point to the G1 + Dex1 model used by `robonex_xr_teleoperate`
(`g1_29dof_mode_15_with_dex1_1.urdf`, with `meshes/` beside it).

## 🔌 Hardware Setup

### USB joystick

1. Power the radio on **first**. Plugged in while off, it enters DFU (firmware) mode instead.
2. Connect the top USB port and choose **USB Joystick (HID)**.
3. The radio appears as `/dev/input/js0`.

For a wireless joystick without the receiver, select ExpressLRS Lua > **BLE Joystick** on the radio and pair
`ExpressLRS Joystick` over Bluetooth.

### ELRS receiver on the Orin NX

1. Power the Orin NX **off** and wire the receiver to its 40-pin header:

   | RP3 V2 | Orin NX pin |
   | :---: | :---: |
   | `-` | 6 (GND) |
   | `5V` | 4 (5V) |
   | `T` | 10 (RX) |
   | `R` | 8 (TX) |

2. Give the radio and the receiver the same ExpressLRS binding phrase.
3. Add the Orin NX user to the `dialout` group.
4. Connect the Orin NX and the laptop with an Ethernet cable. On the laptop, share the wired connection; the laptop
   becomes `10.42.0.1`:

   ```bash
   nmcli con modify "<wired connection>" ipv4.method shared && nmcli con up "<wired connection>"
   ```

## 🎮 Usage

### 1. Run with the USB joystick

```bash
python deploy/deploy_mujoco/deploy_mujoco.py
```

### 2. Run with the receiver

On the Orin NX (Python standard library only, nothing to install):

```bash
python3 deploy/orin/crsf_to_udp.py 10.42.0.1
```

On the laptop:

```bash
python deploy/deploy_mujoco/deploy_mujoco.py --input crsf
```

### Parameter Description

| Parameter | Default | Description |
| :--- | :--- | :--- |
| `config` | `g1.yaml` | Configuration file in `deploy/deploy_mujoco/configs/` |
| `--input` | `usb` | `usb`: joystick on the laptop, `crsf`: receiver on the Orin NX |
| `UNITREE_RL_GYM` | Required | Path to `unitree_rl_gym` (environment variable) |
| `G1_URDF` | Required | Path to the G1 URDF (environment variable) |
| `JOYSTICK` | `/dev/input/js0` | USB joystick device (environment variable) |
| `CRSF_PORT` | `/dev/ttyTHS1` | Receiver UART on the Orin NX (environment variable) |

### Stick Mapping

| Stick | Command | Max |
| :--- | :--- | :---: |
| Right stick up / down | vx (forward / backward) | 0.8 m/s |
| Right stick left / right | vy (sideways) | 0.5 m/s |
| Left stick left / right | wz (turn) | 0.8 rad/s |

- Change the axis, direction or maximum speed under `sticks` in `deploy/deploy_mujoco/configs/g1.yaml`.
- The left stick's up / down axis (throttle) and the switches are not used.
- The command becomes zero when the USB joystick is unplugged, or after 0.5 s without receiver data.

### 3. Test without hardware

```bash
python test/test_crsf.py
```

It feeds fake receiver packets and prints `PASS` when the stick directions and the signal-loss stop are correct.

## 🎉 Acknowledgements

- [unitree_rl_gym](https://github.com/unitreerobotics/unitree_rl_gym): Pre-trained G1 walking policy and robot model
- [MuJoCo](https://github.com/google-deepmind/mujoco): Physics simulation
- [EdgeTX](https://github.com/EdgeTX/edgetx) and [ExpressLRS](https://github.com/ExpressLRS/ExpressLRS): Radio firmware and wireless link

## 🔖 License

Licensed under the [Apache License 2.0](LICENSE). Copyright 2026 RoboNex. See [NOTICE](NOTICE).
