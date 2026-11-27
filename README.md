<h1 align="center">SO-101 VLM</h1>

<p align="center"><strong>Vision-language control for the SO-101 robot arm</strong></p>
<p align="center">
  <strong>English</strong> · <a href="./README.zh-CN.md">简体中文</a><br>
  <a href="#task-demos">Task demos</a> · <a href="#quick-start">Quick start</a> · <a href="#console-guide">Console guide</a> · <a href="#documentation">Technical documentation</a>
</p>

Give the arm a task in natural language, then follow what the model sees, which tool it selects, and how the arm moves. The same browser console supports hands-on motion teaching and a MuJoCo workspace for trying a grasp in simulation.

## Task demos

### Tennis ball pickup

Two recordings of the physical SO-101 grasping a tennis ball and lifting it clear of the table. Select a preview to open the full recording. The `deepseek-flash` recording also shows the agent’s execution log.

| API model ID | Hardware preview | Full recording |
|---|:---:|---|
| `gpt-6.2-astra` | <a href="./docs/media/so101-tennis-ball.mp4?raw=1"><img src="./docs/media/so101-tennis-ball.webp" width="300" alt="SO-101 grasping and lifting the tennis ball with gpt-6.2-astra"></a> | [Watch · 0:21](./docs/media/so101-tennis-ball.mp4?raw=1) |
| `deepseek-flash` | <a href="./docs/media/tennis-ball-deepseek-flash.mp4?raw=1"><img src="./docs/media/tennis-ball-deepseek-flash.webp" width="300" alt="SO-101 grasping and lifting the tennis ball with deepseek-flash"></a> | [Watch · 0:23](./docs/media/tennis-ball-deepseek-flash.mp4?raw=1) |

## Console home

<p align="center">
  <a href="./docs/media/so101-console-home.png"><img src="./docs/media/so101-console-home.png" width="960" alt="SO-101 home screen with joint telemetry and tool pose on the left, a 3D arm in the center, and a recorded motion sequence on the right"></a>
</p>

The home view pairs live joint readings with a 3D model of the arm. Record a pose in the sequence panel, then replay it at a chosen speed.

## Quick start

The quickest way to try the console is the **MuJoCo ball-to-cup demo**. It runs locally with a simulated arm, ball and cup. You can run it before connecting hardware or configuring a vision-language model (VLM).

**1. Install and build.** On Linux, use Python 3.12 and Node.js 24 with npm. The simulator uses EGL for offscreen rendering by default.

```bash
git clone https://github.com/ljh-sys/SO-101-VLM.git
cd SO-101-VLM
python3.12 -m venv .venv
.venv/bin/python -m pip install -e ./backend
npm --prefix frontend ci
npm --prefix frontend run build
```

**2. Start the console.** Run this from the repository root. Use Ctrl+C in the same terminal to stop the server.

```bash
.venv/bin/python -m uvicorn so101.main:app --host 127.0.0.1 --port 8000
```

**3. Try a grasp.** Open `http://127.0.0.1:8000/sim`, choose **运行抓球入杯** (run ball-to-cup), and watch the global and wrist views together. Select **随机球位重抓** to try a different starting position.

<details>
<summary>Background service and frontend development</summary>

To run the built console in the background, use `./shell/start.sh`. Diagnostics go to `/tmp/robot_ljh.log` and the process ID is stored in `/tmp/robot_ljh.pid`. Use `./shell/stop.sh` to stop it.

For frontend changes, keep the backend running on port 8000 and run `npm --prefix frontend run dev` in a second terminal. Open `http://localhost:5173`. Vite forwards API and WebSocket requests to the backend.

</details>

## Console guide

| Task | Where | What to do |
|---|---|---|
| Try the physics demo | Simulation · `/sim` | Follow the ball from above and from the wrist. Inspect the gripper opening and end-effector pose as the simulation runs. |
| Give a task in natural language | Settings · `/settings` → Agent · `/agent` | Save the model, API endpoint and key. Enter a task, select **MuJoCo 仿真试跑** for a dry run, then follow the camera frames and tool calls. |
| Teach and replay a motion | Home · `/` | Release torque, guide the arm by hand, record a series of poses and replay them at an adjustable speed. |
| Inspect the arm and camera | Home · `/` and Camera · `/camera` | Compare the Three.js arm model with joint telemetry. Check the camera orientation and capture a reference frame. |
| Calibrate a tabletop grasp | Hand–eye · `/calibration` → Grasp calibration · `/grasp-calib` | Pair image targets with measured tabletop coordinates, then tune the ball grasp height and offsets. |

## Hardware

The SO-101 has five positioning joints and one actuated gripper. The backend drives six Feetech STS3215 servos over a 1 Mbps serial bus. For live vision on Linux, connect a UVC camera and install GStreamer with `gst-launch-1.0`.

For a first physical run, select the serial port in **Settings**, inspect the feed in **Camera**, and record a home pose with sufficient clearance on the **Home** page. Start at low playback speed with the workspace clear. The console provides an emergency stop during motion.

## Documentation

The Vue 3 and TypeScript frontend talks to FastAPI over REST and WebSocket. Three.js displays joint poses, MuJoCo runs the physics scene, and SQLite stores taught motions, settings and agent sessions in `backend/database/teach.db`.

- [System architecture (Chinese)](./docs/系统架构与核心技术文档.md) covers kinematics, servo control, camera streaming and the VLM tool loop.
- [Product and API reference (Chinese)](./docs/产品设计与接口文档.md) describes the console workflows, data model and API endpoints.
- [Project license](./LICENSE) is MulanPSL-2.0. The bundled MuJoCo arm model has its own [source and license notes](./backend/src/so101/assets/so101/README.md).
