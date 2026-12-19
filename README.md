# TeleCap-DAQ: General-Purpose Robot Teleoperation Framework

<p align="center">
  <img src="scripts/imgs/pipeline.jpg" width="95%" alt="TeleCap-DAQ Data Acquisition Pipeline" />
</p>

**TeleCap-DAQ** is a decoupled, high-throughput robotic teleoperation and multimodal data acquisition framework built for VLA (Vision-Language-Action) model training. It cleanly separates hardware teleoperation and capture (`telerig`) from raw single-file MCAP serialization and storage (`epivault`), enabling **"collect once, convert to any training format."**

---

## Supported Robots

- **Robot Arms**: Universal Robots **UR5** (`ur-rtde` with joint-limit, velocity, and tracking-lag safety clamping)
- **Grippers**: **Robotiq 2F-85** (`pyrobotiqgripper`, Modbus RTU)
- **Teleoperation Leaders**: **GELLO** (`gello_software` & `dynamixel-sdk`)
- **Cameras**:
  - **ZED Mini** (wrist view, right-eye rectified BGR via `pyzed`)
  - **Intel RealSense D455** (top view, interface slot reserved)

---

## Quick Start

### Installation
#### Virtual Environment
1. **Install `uv`** (skip if already installed):
   ```bash
   curl -LsSf https://astral.sh/uv/install.sh | sh
   ```

2. **Clone and sync dependencies** 
   ```bash
   cd telecap-daq
   uv sync
   source .venv/bin/activate
   ```
---

### Usage

1. **Generate `schema_pb2.py`** (required once, or whenever `schema.proto` changes):
   ```bash
   cd /home/ygg/ygg_ws/telecap-daq/src/epivault
   python -m grpc_tools.protoc -I. --python_out=. schema.proto
   ```

2. **Launch Teleoperation (Terminal 1)**:
   ```bash
   cd /home/ygg/ygg_ws/telecap-daq
   source .venv/bin/activate
   python src/telerig/robot_teleop/gello/gello_ur5_teleop.py
   ```
   
3. **Launch Data Collection (Terminal 2)**:
   ```bash
   cd /home/ygg/ygg_ws/telecap-daq
   source .venv/bin/activate
   python src/telerig/record_datasets/record_datsets.py
   ```
   Control recording directly in the terminal with instant single-key commands (no extra `Enter` needed for `s` / `d` / `e`):

   | Key | Action |
   | :--- | :--- |
   | **`s`** | Start recording the current episode into RAM |
   | **`Enter`** | Lock current episode in RAM and flush the previous locked episode to disk in a background thread *(press `Enter` again on the final episode or after `e` to save all remaining data and exit)* |
   | **`d`** | Abort the in-progress recording, or delete the just-locked episode before starting the next one |
   | **`e`** | Trigger early exit *(available only after finishing an episode with `Enter`)*; press `Enter` next to flush and exit |

---
