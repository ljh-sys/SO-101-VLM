<h1 align="center">SO-101 VLM</h1>

<p align="center"><strong>Vision-language control for the SO-101 robot arm</strong></p>
<p align="center">
  <strong>English</strong> · <a href="./README.zh-CN.md">Simplified Chinese</a><br>
  <a href="#task-demos">Task demos</a> · <a href="#quick-start">Quick start</a> · <a href="#console-guide">Console guide</a> · <a href="#documentation">Technical documentation</a>
</p>

Connect a physical SO-101 to teach a motion by hand or give the arm a grasping task in natural language. The agent chooses actions from the wrist camera view. Its timeline pairs each image with the tool call and execution result.

<p align="center">
  <a href="./docs/media/so101-console-home-light.png"><img src="./docs/media/so101-console-home-light.png" width="1100" alt="Connected SO-101 home screen showing tool pose and six joint readings on the left, the 3D arm in the center, and one home pose in the teaching sequence on the right."></a>
</p>

On Home, the 3D arm sits beside live joint angles, temperatures and voltages for J1–J6. The upper-left panel shows the tool pose and gripper ticks. To record a motion, select **Teach Mode**, guide the arm to a pose and select the **+** button in the sequence on the right. Leave teach mode to set the speed, interval and repeat count and play back the sequence.

## Task demos

### Place a ball in a cup

The SO-101 picks up the yellow ball, carries it over the red cup and opens its gripper to drop the ball inside. The preview shows the final grasp and release. [Watch the full 51-second recording](./docs/media/so101-ball-in-cup.mp4?raw=1).

<a href="./docs/media/so101-ball-in-cup.mp4?raw=1"><img src="./docs/media/so101-ball-in-cup.webp" width="480" alt="The gripper lifts the yellow ball from the table and releases it into the red cup."></a>

### Tennis ball pickup

Two recordings of the physical SO-101 grasping a tennis ball and lifting it clear of the table. Select a preview to open the full recording. The `deepseek-flash` recording also shows the agent’s execution log.

| API model ID | Hardware preview | Full recording |
|---|:---:|---|
| `gpt-6.2-astra` | <a href="./docs/media/so101-tennis-ball.mp4?raw=1"><img src="./docs/media/so101-tennis-ball.webp" width="300" alt="SO-101 grasping and lifting the tennis ball with gpt-6.2-astra"></a> | [Watch · 0:21](./docs/media/so101-tennis-ball.mp4?raw=1) |
| `deepseek-flash` | <a href="./docs/media/tennis-ball-deepseek-flash.mp4?raw=1"><img src="./docs/media/tennis-ball-deepseek-flash.webp" width="300" alt="SO-101 grasping and lifting the tennis ball with deepseek-flash"></a> | [Watch · 0:23](./docs/media/tennis-ball-deepseek-flash.mp4?raw=1) |

## Quick start

**1. Install and build.** On Linux, use Python 3.12 and Node.js 24 with npm.

```bash
git clone https://github.com/ljh-sys/SO-101-VLM.git
cd SO-101-VLM
python3.12 -m venv .venv
.venv/bin/python -m pip install -e ./backend websockets
npm --prefix frontend ci
npm --prefix frontend run build
```

**2. Start the console.** Run this from the repository root. Use Ctrl+C in the same terminal to stop the server.

```bash
.venv/bin/python -m uvicorn so101.main:app --host 127.0.0.1 --port 8000
```

**3. Connect the arm.** Open `http://127.0.0.1:8000`. In **Settings → Arm Serial Port**, select the serial port and click **Connect**. On **Home**, look for the green **Robot Connected** badge and readings for all six joints. For visual grasping, select the color feed under **Settings → Wrist Camera**, then add and activate a model profile under **Settings → Model Connections**.

<details>
<summary>Background service and frontend development</summary>

To run the built console in the background, use `./shell/start.sh`. Diagnostics go to `/tmp/robot_ljh.log` and the process ID is stored in `/tmp/robot_ljh.pid`. Use `./shell/stop.sh` to stop it.

For frontend changes, keep the backend running on port 8000 and run `npm --prefix frontend run dev` in a second terminal. Open `http://localhost:5173`. Vite forwards API and WebSocket requests to the backend.

</details>

## Console guide

### Agent · `/agent`

Check the wrist view on the left to see whether the target is in frame. Select a suggested task, such as “Put the ball in the cup,” to fill the input, then press Enter to send it. Each conversation runs one task. Select a recent run in the sidebar to review its images, tool calls and execution results step by step.

<p align="center">
  <a href="./docs/media/so101-console-agent.png"><img src="./docs/media/so101-console-agent.png" width="1100" alt="Agent screen with a tennis ball and two colored blocks in the wrist view, recent runs below, and suggested instructions above the task input."></a>
</p>

### Calibration · `/calibration`

Hand–eye calibration pairs image points P1–P4 with tabletop coordinates and checks the mapping at P0. The saved calibration shown below has a table height of −5.08 mm and a mean fit error of 1.32 mm. End-effector calibration sets the gripper travel and tool center point (TCP) offset. Select either module to import or export its calibration as JSON.

<p align="center">
  <a href="./docs/media/so101-console-calibration.png"><img src="./docs/media/so101-console-calibration.png" width="1100" alt="Completed hand–eye calibration with a live wrist view, table height and fit error. Both calibration modules are marked complete in the sidebar."></a>
</p>

### Settings · `/settings`

Use **Arm Serial Port** to connect the arm and **Wrist Camera** to select the camera, resolution and rotation. For an Intel RealSense D405, choose the color interface marked **[RGB]**. Under **Model Connections**, save model profiles, test image-input connectivity and select the profile the agent should use. The active profile has a green **In Use** label.

<p align="center">
  <a href="./docs/media/so101-console-settings.png"><img src="./docs/media/so101-console-settings.png" width="1100" alt="Model profiles in Settings with Qwen Flash marked active. Serial and wrist-camera settings are available in the left sidebar."></a>
</p>

## Hardware

The SO-101 has five positioning joints and one actuated gripper. The backend drives six Feetech STS3215 servos over a 1 Mbps serial bus. For live vision on Linux, connect a UVC camera and install GStreamer with `gst-launch-1.0`.

Before the first playback, record a home pose with sufficient clearance, clear the workspace and start at low speed. The **Emergency Stop** button is in the upper-right corner.

## Documentation

The Vue 3 and TypeScript frontend talks to FastAPI over REST and WebSocket. Three.js displays joint poses, and SQLite stores taught motions, settings and agent sessions in `backend/database/teach.db`.

- [System architecture (Chinese)](./docs/%E7%B3%BB%E7%BB%9F%E6%9E%B6%E6%9E%84%E4%B8%8E%E6%A0%B8%E5%BF%83%E6%8A%80%E6%9C%AF%E6%96%87%E6%A1%A3.md) covers kinematics, servo control, camera streaming and the VLM tool loop.
- [Product and API reference (Chinese)](./docs/%E4%BA%A7%E5%93%81%E8%AE%BE%E8%AE%A1%E4%B8%8E%E6%8E%A5%E5%8F%A3%E6%96%87%E6%A1%A3.md) describes the console workflows, data model and API endpoints.
- [Project license](./LICENSE) is MulanPSL-2.0.
