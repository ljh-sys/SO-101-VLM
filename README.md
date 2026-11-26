<div align="center">

# SO-101 Embodied AI Robotic Arm Console

**Web Control Console & Multimodal Visual Closed-Loop Grasping System for the SO-101 6-Axis Robotic Arm**

[![FastAPI](https://img.shields.io/badge/Backend-FastAPI-009688?style=flat-square&logo=fastapi&logoColor=white)](https://fastapi.tiangolo.com/)
[![Vue 3](https://img.shields.io/badge/Frontend-Vue%203-4FC08D?style=flat-square&logo=vue.js&logoColor=white)](https://vuejs.org/)
[![TypeScript](https://img.shields.io/badge/Language-TypeScript-3178C6?style=flat-square&logo=typescript&logoColor=white)](https://www.typescriptlang.org/)
[![Three.js](https://img.shields.io/badge/3D%20Sim-Three.js%20%2B%20URDF-000000?style=flat-square&logo=three.js&logoColor=white)](https://threejs.org/)
[![GStreamer](https://img.shields.io/badge/Video-GStreamer-orange?style=flat-square)](https://gstreamer.freedesktop.org/)
[![SQLite](https://img.shields.io/badge/Database-SQLite%20WAL-003B57?style=flat-square&logo=sqlite&logoColor=white)](https://www.sqlite.org/)

**English** | [简体中文](./README.zh-CN.md)

[Features](#key-features) | [Tech Stack](#tech-stack) | [Hardware](#hardware--default-configuration) | [Quick Start](#quick-start) | [Web Console](#web-console-modules) | [Structure](#project-structure) | [Safety](#safety-guidelines)

</div>

---

## Overview

This project is a full-stack web control console and embodied AI visual closed-loop grasping system for the **SO-101 6-axis robotic arm (5-DOF arm + 1 gripper)**, built with **FastAPI + pyserial + GStreamer + Vue 3 + TypeScript + Three.js**.

It unifies **low-latency serial bus servo control**, **hand-guided teach & playback**, **25Hz 3D URDF digital twin visualization**, **conflict-free camera stream multiplexing**, and **autonomous Vision-Language Model (VLM) closed-loop grasping** into a single platform. All configurations, motion sequences, and agent session logs are persisted in a local SQLite database (WAL mode).

---

## Key Features

- **Low-Latency Serial Bus Control**: Communicates directly with Feetech STS3215 servos (`1 Mbps`) using `Sync Write` broadcasts and 8-byte block reads starting at `0x38`, backed by a high-frequency polling thread and WebSocket telemetry streaming.
- **Hand-Guided Teach & Playback**: Supports full-axis torque release for manual kinesthetic teaching, pose recording, sequence saving/overwriting/reordering, and variable-speed playback.
- **3D Digital Twin & Per-Axis Calibration**: Powered by Three.js and `urdf-loader` for 25Hz real-time 3D pose simulation, multi-angle camera presets, and 6-axis slider previews. Supports per-axis direction/zero-offset calibration for J1-J5 and gripper tick mapping (calibration affects 3D rendering only, without altering TCP forward kinematics or hardware commands).
- **Conflict-Free CameraHub**: Uses `gst-launch-1.0` single-pipeline multiplexing so live MJPEG streaming and high-resolution frame snapshots never contend for the UVC device.
- **Kinematics & Gravity Compensation**: Built-in SO-101 URDF forward kinematics (FK) and damped least-squares inverse kinematics (DLS-IK), featuring outer-loop gravity compensation and negative-Z desktop reaching (`Z in [-160, 260] mm`) for mobile-base mounts.
- **Multimodal VLM Closed-Loop Agent**: Supports natural-language task execution, live camera + TCP monitoring, tool-calling closed-loop control, simulation dry-runs, and fixed safe homing.

---

## Tech Stack

| Layer | Technologies |
|---|---|
| **Backend** | Python 3.12 · FastAPI · Pydantic · SQLite (WAL) |
| **Hardware & Video** | `pyserial` (Feetech STS3215) · GStreamer (`gst-launch-1.0`) |
| **Frontend** | Vue 3 · TypeScript · Vite · Vue Router · Ant Design Vue |
| **3D Visualization** | Three.js · `urdf-loader` |

---

## Hardware & Default Configuration

| Item | Specification / Default |
|---|---|
| **Robotic Arm** | SO-101 (desktop or mobile chassis mount), 6x Feetech STS3215 bus servos (ID `1-6`) |
| **Serial Port** | `/dev/ttyACM0` or `/dev/ttyUSB*` (auto-detection and hot-reconnection supported) |
| **Serial Protocol** | `1000000` baud, frame header `FF FF`, single 8-byte block read from `0x38` |
| **Gripper Range** | `2850` ticks (100% open) to `1450` ticks (0% closed); object-held detection zone `[1535, 2730]` |
| **Camera** | USB UVC camera (`/dev/video*`), captured and shared via GStreamer |
| **Workspace Z-Range** | Cartesian `Z in [-160, 260] mm` (supports negative Z probing below chassis mount) |

---

## Quick Start

### 1. Frontend Dependencies & Build

The repository includes a local Node toolchain (`.toolchain/node-v24.22.3-linux-x64`). Run the following on initial setup or after frontend changes:

```bash
export PATH="/home/ljh/robot_ljh/.toolchain/node-v24.22.3-linux-x64/bin:$PATH"
cd /home/ljh/robot_ljh/frontend
npm install      # First-time dependency install
npm run build    # Runs vue-tsc --noEmit typecheck and builds to frontend/dist
```

> To run TypeScript type checking only: `npm run typecheck`

### 2. Production Mode (Start / Stop)

```bash
cd /home/ljh/robot_ljh
./shell/start.sh   # Stops stale uvicorn processes, starts FastAPI (:8000) in background, writes PID to /tmp/robot_ljh.pid
./shell/stop.sh    # Stops the background FastAPI service
```

- Backend log file: `/tmp/robot_ljh.log`
- In production mode, FastAPI serves `frontend/dist` directly at `http://<HOST_IP>:8000`.

### 3. Development Mode (HMR)

```bash
./shell/start.sh           # Ensure backend is running on :8000
./shell/start-frontend.sh  # Starts Vite dev server (:5173) with /api and /ws proxied to 127.0.0.1:8000
```

Open `http://localhost:5173` in your browser.

---

## Web Console Modules

| Route | Page | Capabilities |
|---|---|---|
| `/` | **Teach** | Real-time 6-axis pose read/write, full-axis torque release teaching, sequence save/overwrite/reorder, and speed-adjustable playback |
| `/agent` | **Agent** | Live camera + TCP monitor, fixed safe homing, manual jog drawer, natural-language visual closed-loop control, and simulation dry-runs |
| `/arm` | **Arm** | 25Hz real-time 3D pose simulation, multi-view presets, joint telemetry & gripper status, pose freeze with 6-axis slider preview, and per-axis 3D calibration |
| `/camera` | **Camera** | UVC device discovery, resolution/rotation switching, low-latency MJPEG preview, and local snapshot export |
| `/settings` | **Settings** | Serial port management, height calibration (safe home + vertical jog + live camera), and VLM model configuration |

---

## Project Structure

```text
robot_ljh/
├── backend/
│   ├── database/
│   │   └── teach.db          # Unified SQLite database (WAL mode: sequences, settings, agent logs)
│   ├── src/
│   │   └── so101/
│   │       ├── api/              # App factory, routers, request schemas, error mapping
│   │       ├── services/         # Use cases: teach playback, agent lifecycle, preset motion
│   │       ├── domain/           # Pure constants, value objects, calibration math
│   │       ├── repositories/     # SQLite connection, migrations, and repositories
│   │       ├── integrations/     # OpenAI-compatible chat completion client
│   │       ├── hardware/         # Feetech serial driver, runtime polling, CameraHub
│   │       ├── kinematics/       # Transforms, forward/inverse kinematics, gripper mapping
│   │       ├── motion/           # Closed-loop trajectories, gripper control, presets, commands
│   │       ├── agent/            # VLM prompts, tool schemas, dry-run arm, worker, done verifier
│   │       ├── core/             # AppError hierarchy and cross-cutting guards
│   │       ├── container.py      # Composition root wiring singletons and services
│   │       ├── config.py         # Deployment paths, defaults, legacy settings.json migration
│   │       ├── main.py           # ASGI entrypoint
│   │       └── __main__.py       # python -m so101
│   ├── tests/
│   │   ├── unit/             # Pure kinematics, protocol, and verifier regression tests
│   │   └── integration/      # API contract tests
│   └── pyproject.toml        # Dependency declaration, ruff, mypy, and pytest configuration
├── frontend/
│   ├── public/robot/         # SO-101 URDF model and STL assets
│   ├── src/
│   │   ├── components/       # AppHeader.vue, RobotLogo.vue, RobotViewer.vue
│   │   ├── composables/      # useLog.ts
│   │   ├── views/            # TeachView.vue, AgentView.vue, ArmView.vue, CameraView.vue, SettingsView.vue
│   │   ├── api.ts            # REST API client and error handling
│   │   ├── armCalibration.ts # Per-axis 3D display calibration model and tick mapping
│   │   ├── joints.ts         # Joint 1-6 labels and center tick definitions
│   │   ├── router.ts         # Vue Router configuration
│   │   ├── servoError.ts     # Hardware servo alarm bit decoder
│   │   ├── styles.css        # Global CSS variables
│   │   └── types.ts          # Shared TypeScript interfaces
│   └── dist/                 # Production build output
├── docs/
│   ├── 系统架构与核心技术文档.md
│   └── 产品设计与接口文档.md
├── shell/
│   ├── start.sh              # Start backend service
│   ├── start-frontend.sh     # Start Vite dev server
│   └── stop.sh               # Stop backend service
├── .toolchain/               # Local Node v24.22.3 toolchain
└── .venv/                    # Python 3.12 virtual environment
```

---

## Safety Guidelines

1. **Anti-Snapback Protection**: Before re-enabling torque after teach mode, the system reads each servo's live position and writes it to the goal register to prevent sudden snapback to stale targets.
2. **Teach-Bound Safe Homing**: Safe Home uses the initial pose saved on the Teach page (`home` action). If the end-effector `Z < 35 mm`, the arm first lifts vertically to a safe clearance (`>= 55 mm`) before moving, preventing sweeping collisions. Falls back to the built-in safe pose when the `home` action is missing.
3. **Stall Protection & Emergency Stop**: Motion trajectories clamp lookahead to `LEAD_TICKS = 240` and halt with `blocked` status when load `>= 620` or displacement stalls. Click the red **Emergency Stop** button in the console at any time to freeze motion immediately.
4. **Hardware Fault Recovery**: If a servo triggers overload or overheat protection (API returns `502`/`409`), clear the physical obstruction first, then use single-servo **Recover** or power-cycle the bus.

---

## Documentation

| Document | Description |
|---|---|
| [System Architecture & Core Tech (zh-CN)](./docs/系统架构与核心技术文档.md) | FK / DLS-IK kinematics, outer-loop gravity compensation, zero-latency serial reads, CameraHub, and VLM tool loop |
| [Product Design & API Reference (zh-CN)](./docs/产品设计与接口文档.md) | Frontend module workflows, SQLite schema, and full REST / WebSocket API specification |
