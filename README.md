# TeleCap-DAQ: Decoupled Teleoperation & VLA Data Acquisition Framework

<p align="center">
  <img src="imgs/pipeline.jpg" width="95%" alt="TeleCap-DAQ Data Acquisition Pipeline" />
</p>

**TeleCap-DAQ** is a decoupled, high-throughput robotic teleoperation and multimodal data acquisition framework built for VLA (Vision-Language-Action) model training. It cleanly separates hardware teleoperation and capture (`telerig`) from raw single-file MCAP serialization and storage (`epivault`), enabling **"collect once, convert to any training format."**

### Why TeleCap-DAQ?

- **Collect Once, Convert Anywhere (`MCAP` + `Protobuf`)**: Every episode is archived as a single, crash-safe `.mcap` file (`episode_xxxxxx.mcap`) using compact Protobuf binary serialization and dual nanosecond timestamps (`publish_time` / `log_time`), making offline conversion to **LeRobot**, **RLDS**, **HDF5**, or **Zarr** straightforward.
- **Parallel Non-Blocking Teleop & Recording (`ZeroMQ`)**: Teleoperation and data recording run in independent processes linked via non-blocking `ZMQ PUB/SUB`, preventing USB serial / RTDE port conflicts and protecting real-time control frequency.
- **Zero-Jitter Double-Buffer & Async Disk I/O**: Live frames are buffered purely in RAM with a 1-episode locked undo buffer, single-key instant controls (`s` / `Enter` / `d` / `e`), and background multithreaded JPEG encoding & MCAP writing.
- **Modular & Extensible**: Built on a reusable `BaseRecorder` + hardware-combo subclass pattern and `uv` dependency groups (`common`, `gello`, `epivault`, `telerig`) so new arms, grippers, or cameras can be integrated with minimal boilerplate.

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

This project uses **`uv`** with grouped dependencies (`common`, `gello`, `epivault`, `telerig`) and a `src/` package layout (Python 3.11).

1. **Install `uv`** (skip if already installed):
   ```bash
   curl -LsSf https://astral.sh/uv/install.sh | sh
   ```

2. **Clone and sync dependencies** (automatically installs `common`, `gello`, `epivault`, and `telerig`, including `pyzed` for ZED SDK 5.6 / Python 3.11 / Linux `x86_64`):
   ```bash
   git clone <your-repo-url> telecap-daq
   cd telecap-daq
   uv sync
   source .venv/bin/activate
   ```
   *(For storage/conversion-only machines without robot hardware, run `uv sync --only-group epivault`. If your machine uses a different ZED SDK version or architecture, update the `pyzed` wheel URL in `pyproject.toml` or run `python /usr/local/zed/get_python_api.py`.)*

---

### Quick Usage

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
   Squeeze and release the GELLO gripper to calibrate its min/max range and press `Enter`. The UR5 arm will smoothly align to GELLO via `moveJ`, then enter live `servoJ` teleoperation while broadcasting state over ZeroMQ.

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

## Parameter Configuration

### 1. Low-Level Storage Framework: `epivault`

**`epivault`** is the hardware-agnostic low-level data engine that serializes multimodal sensor streams with Protobuf and writes single-file MCAP episode archives.

**How to add a new data interface:**
1. Add a new `message` definition in `src/epivault/schema.proto`.
2. Recompile `schema_pb2.py`:
   ```bash
   cd /home/ygg/ygg_ws/telecap-daq/src/epivault
   python -m grpc_tools.protoc -I. --python_out=. schema.proto
   ```
3. Import the generated message in `src/epivault/organize_data.py` and add a corresponding `write_<name>` method inside `DataOrganizer` (`src/epivault/mcap_recorder.py` requires no modification).

---

### 2. Upper-Level Teleoperation & Capture Framework: `telerig`

**`telerig`** is the modular hardware orchestration framework for robot control, camera capture, teleoperation, and interactive dataset collection.

**Where to configure each device:**

| Module / Device | Configuration File | Key Parameters |
| :--- | :--- | :--- |
| **UR5 Arm** | `src/telerig/robot/ur5/ur_rc.py` | `ROBOT_IP`, `HZ`, `MAX_VEL`, `MAX_LAG`, `JOINT_LIMIT_MIN` / `JOINT_LIMIT_MAX`, `LOOKAHEAD_TIME`, `GAIN`, `MOVEJ_VEL`, `MOVEJ_ACC` |
| **Robotiq Gripper** | `src/telerig/robot/robotiq/gripper_control.py` | `COM_PORT`, `BAUDRATE`, `DEVICE_ID` |
| **GELLO Teleop** | `src/telerig/robot_teleop/gello/gello_ur5_teleop.py` | `GELLO_PORT`, `ZMQ_PUB_ADDR`, `GELLO_CONFIG` (`joint_ids`, `joint_offsets`, `joint_signs`, `gripper_config`), `INIT_SPEED`, `INIT_ACCEL`, `GRIPPER_DEADBAND` |
| **ZED Mini Camera** | `src/telerig/camera/zed/zed_mini.py` | `IMAGE_WIDTH`, `IMAGE_HEIGHT`, `CAMERA_FPS` |
| **Recording Session** | `src/telerig/record_datasets/record.yaml` | Device combo (`robot`, `gripper`, `teleop`, `wrist_cam`, `top_cam`), `num_episodes`, `save_dir`, `zmq_addr`, `task_prompt`, `robot_type`, `topics` |
