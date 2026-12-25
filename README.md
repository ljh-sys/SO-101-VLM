<div align="center">

<h1>
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="./docs/media/so101-vlm-logo-dark.png">
    <img src="./docs/media/so101-vlm-logo.webp" width="360" alt="SO-101 VLM">
  </picture>
</h1>

<p><strong>Give a tabletop arm a task in words. Turn its movements into LeRobot demonstrations.</strong></p>

<p><a href="./docs/i18n/README.zh-CN.md">中文</a> · <a href="http://82.156.246.216:8010/"><strong>Datasets ↗</strong></a> · <a href="#block-stacking">Replay</a> · <a href="#act-tennis-pick">ACT</a> · <a href="#quick-start">Setup</a> · <a href="#documentation">Docs</a></p>

</div>

<a name="capabilities"></a>
<a name="task-demos"></a>

| Fruit sorting | Parcel sorting | Toy cleanup |
|:---:|:---:|:---:|
| [![The arm moves a banana to the orange plate beside a tomato on a pink plate.](./docs/media/fruit-sorting.webp)](./docs/media/fruit-sorting.mp4?raw=1) | [![The gripper moves the green and yellow boxes to separate plates.](./docs/media/parcel-sorting.webp)](./docs/media/parcel-sorting.mp4?raw=1) | [![The arm transfers a toy carrot and a pink toy into a bin.](./docs/media/toy-cleanup.webp)](./docs/media/toy-cleanup.mp4?raw=1) |
| [Play · 1:27](./docs/media/fruit-sorting.mp4?raw=1) | [Play · 1:25](./docs/media/parcel-sorting.mp4?raw=1) | [Play · 0:57](./docs/media/toy-cleanup.mp4?raw=1) |

**SO-101 VLM** connects a wrist camera, a physical SO-101 arm and a vision-language model (VLM) in a browser. The model chooses tools using the latest image and joint readings. The local controller executes the move, and the recorder pairs the footage with the arm’s measured state. You can also guide the arm by hand and replay saved poses.

These sped-up previews come from the project’s dataset gallery. Select any preview for the full video at normal speed, without audio.

<a href="http://82.156.246.216:8010/"><img src="./docs/media/dataset-portal.png" width="1100" alt="SO-101 VLM dataset portal with a 3D arm holding a blue block and collection totals for 11 datasets."></a>

*Portal snapshot · 25 December 2026 · 3,046 episodes across 11 datasets · 62.3 hours recorded, including 21.8 hours of motion.* [Open the live gallery](http://82.156.246.216:8010/)

<a name="block-stacking"></a>

## What goes into a demonstration?

> Place the blue block on top of the red block.

Watch the **same wrist camera** on both sides. On the left the arm waits for the model to plan. On the right the gripper is already closing on the blue block. The recorder skips planning time and trims long pauses while keeping the grasp, lift and release.

<p align="center">
  <img src="./docs/media/block-stacking-compare.webp" width="774" alt="Side-by-side wrist replay of block stacking episode 339. The processed track completes the stack while the raw track is still approaching the blue block.">
  <br>
  <strong>Episode #339 · 3× preview</strong> &nbsp; · &nbsp; <a href="./docs/media/block-stacking-raw.mp4?raw=1">Raw MP4 · 20.6 s</a> &nbsp; · &nbsp; <a href="./docs/media/block-stacking-processed.mp4?raw=1">Processed MP4 · 10.4 s</a>
</p>

In the [collection screenshot](./docs/media/so101-console-dataset.png), **#339** maps to `episode_000338.mp4` in LeRobot v2.1 because file numbering starts at zero. Use either replay to inspect a grasp, then run **Data quality** before exporting **LeRobot v2.1 or v3.0**. The training export uses the processed wrist track. The continuous recording and third-person gallery videos stay out of the training set.

<details>
<summary>See the collection screen and exported fields</summary>

[![Collection screen with the task instruction, live wrist view and original and processed durations for each episode.](./docs/media/so101-console-dataset.png)](./docs/media/so101-console-dataset.png)

| Field | What the policy sees or predicts |
|---|---|
| `observation.images.wrist` | Wrist RGB, 640 × 480 at a target 30 Hz by default |
| `observation.state` | Five measured joint angles in degrees and gripper opening in percent |
| `action` | Next joint positions and a gripper target that preserves closing pressure during a grasp |

The [recorder](./backend/src/so101/dataset/recorder.py) rejects failed runs, insufficient motion samples and invalid frames. The [quality report](./backend/src/so101/dataset/quality.py) flags long idle stretches, uneven sampling and little gripper movement. See the [state and action definitions](./backend/src/so101/dataset/schema.py) and [v3.0 exporter](./backend/src/so101/dataset/export_v30.py).

</details>

<a name="act-tennis-pick"></a>

## From VLM demonstrations to an ACT policy

We trained an **Action Chunking Transformer (ACT)** offline on **50 tennis ball pickups** collected by the VLM agent. On the physical arm, the local policy predicts 50 actions from one wrist image and the current joint state. In this run it executed up to 25 actions before looking again.

| [ACT pickup · 8.5 s clip](./docs/media/act-tennis-pick.mp4?raw=1) | [Policy console · full resolution](./docs/media/act-tennis-pick-console.png) |
|:---:|:---:|
| <a href="./docs/media/act-tennis-pick.mp4?raw=1"><img src="./docs/media/act-tennis-pick.webp" width="500" alt="The trained policy closes the gripper around a tennis ball and lifts it."></a> | <a href="./docs/media/act-tennis-pick-console.png"><img src="./docs/media/act-tennis-pick-console.png" width="500" alt="The policy console shows a stable grasp and 241 executed steps."></a> |

- **Validation.** On 10 held-out episodes, the `tennis_pick_act` checkpoint at step 30,000 achieved a normalized action L1 error of **0.1280**.
- **Run in the screenshot.** The controller detected a stable grasp after **241 steps in 20.0 s**. Inference averaged **38 ms per chunk** across 10 chunks. [Policy runner](./backend/src/so101/policy/runner.py)

<a name="cover-object-demo"></a>
<a name="ball-to-cup-workflow"></a>

<details>
<summary>More VLM runs · cup placement, covering an object and two tennis ball pickups</summary>

| Cover an object · Qwen 3.8 Flash | Drop a ball into a cup |
|:---:|:---:|
| [![The arm sets an inverted red cup over a white object.](./docs/media/qwen3.8-flash-cover-object.webp)](./docs/media/qwen3.8-flash-cover-object.mp4?raw=1) | [![The gripper releases a yellow ball over the red cup.](./docs/media/so101-ball-in-cup.webp)](./docs/media/so101-ball-in-cup.mp4?raw=1) |
| [Play · 0:57](./docs/media/qwen3.8-flash-cover-object.mp4?raw=1) | [Play · 0:51](./docs/media/so101-ball-in-cup.mp4?raw=1) |

For the [ball-in-cup sequence](./docs/media/so101-wrist-grasp-overview.webp), the agent can locate the ball and cup rim in the same scan before the ball obscures the camera. The controller checks the [grip after lifting](./backend/src/so101/motion/pick_primitives.py) and the [reached position before release](./backend/src/so101/motion/place_primitives.py).

| Tennis ball · `gpt-6.2-astra` | Tennis ball · `deepseek-flash` |
|:---:|:---:|
| [![Tennis ball pickup from an external camera.](./docs/media/so101-tennis-ball.webp)](./docs/media/so101-tennis-ball.mp4?raw=1) | [![The agent log beside the arm during a tennis ball pickup.](./docs/media/tennis-ball-deepseek-flash.webp)](./docs/media/tennis-ball-deepseek-flash.mp4?raw=1) |
| [Play · 0:21](./docs/media/so101-tennis-ball.mp4?raw=1) | [Play · 0:23](./docs/media/tennis-ball-deepseek-flash.mp4?raw=1) |

</details>

<a name="quick-start"></a>

## Quick start

To browse recordings, open the [public gallery](http://82.156.246.216:8010/). The steps below start the **local control console** on port **8000**.

### 1. Install on Linux

Install Python 3.12+, Node.js and npm. We recommend Node.js 24. For local ACT inference, use `./shell/setup.sh --with-policy` in the last step.

```bash
git clone https://github.com/ljh-sys/SO-101-VLM.git
cd SO-101-VLM
./shell/setup.sh
```

[Setup](./shell/setup.sh) creates `.venv`, builds `frontend/dist` and initializes `.env`. Keep the generated `SO101_AUTH_SECRET` across restarts.

### 2. Connect PostgreSQL 16

Set `SO101_DATABASE_URL` in the root `.env` to an existing database, or use the [Docker Compose configuration](./deploy/docker-compose.postgres.yml) below. Replace `YOUR_PASSWORD` in both places with the same URL-safe password.

```bash
POSTGRES_PASSWORD=YOUR_PASSWORD docker compose -f deploy/docker-compose.postgres.yml up -d
```

```dotenv
SO101_DATABASE_URL=postgresql://so101_vlm:YOUR_PASSWORD@127.0.0.1:8432/so101_vlm
```

### 3. Sign in

Self-registration is [disabled](./backend/src/so101/api/routers/auth.py). For an existing installation, ask an administrator to create a device account in **Settings → Account management**.

<details>
<summary><strong>New installation with an empty database? Create the first administrator here.</strong></summary>

Wait for PostgreSQL to be ready. Check that `SO101_DATABASE_URL` points to your new database, then run this from the repository root in an interactive terminal. The first connection applies [database migrations](./backend/src/so101/repositories/database.py).

```bash
.venv/bin/python - <<'PY'
from getpass import getpass
from so101.repositories import user_repo

if user_repo.count():
    raise SystemExit("Accounts already exist. Use an existing administrator.")
password = getpass("New admin password (6-128 characters): ")
if password != getpass("Confirm password: "):
    raise SystemExit("Passwords do not match.")
user_repo.create_user(username="admin", password=password, is_admin=True)
PY
```

Sign in as `admin` with the password you chose. [Account implementation](./backend/src/so101/repositories/user_repo.py)

</details>

```bash
./shell/start.sh
```

Open [the local console](http://127.0.0.1:8000/) and sign in. Stop the service with `./shell/stop.sh`.

<details>
<summary>Logs, foreground mode and frontend development</summary>

- Logs are in `/tmp/so101-vlm.log` and `/tmp/so101-vlm.log.uvicorn`. The PID file is `/tmp/so101-vlm.pid`.
- The [start script](./shell/start.sh) stops matching Uvicorn and GStreamer processes first. To start in the foreground without that cleanup, run `.venv/bin/python -m uvicorn so101.main:app --app-dir backend/src --host 127.0.0.1 --port 8000`.
- Keep the backend running on port 8000, then run `npm --prefix frontend run dev` in another terminal. [Vite](./frontend/vite.config.ts) forwards API and WebSocket traffic from [localhost:5173](http://localhost:5173/).

</details>

<a name="console-guide"></a>
<a name="hardware"></a>
<a name="model-integration"></a>

## Set up the arm and run a task

The SO-101 uses five positioning joints and one gripper, driven by six Feetech STS3215 servos on a 1 Mbps serial bus. For a UVC wrist camera on Linux, install GStreamer with `gst-launch-1.0`.

| [Home · hand-guided teaching](./docs/media/so101-console-home-light.png) | [Calibration · wrist-to-arm alignment](./docs/media/so101-console-calibration.png) |
|:---:|:---:|
| [![The 3D arm, six live joint readings and a saved starting pose.](./docs/media/so101-console-home-light.png)](./docs/media/so101-console-home-light.png) | [![The ChArUco calibration results, sag correction and point test alongside the wrist camera.](./docs/media/so101-console-calibration.png)](./docs/media/so101-console-calibration.png) |
| **[Agent · tool calls and wrist images](./docs/media/so101-console-agent.png)** | **[Collection · replay and export](./docs/media/so101-console-dataset.png)** |
| [![A tennis ball grasp with a step-by-step execution log.](./docs/media/so101-console-agent.png)](./docs/media/so101-console-agent.png) | [![Block stacking episodes with separate raw and processed replays.](./docs/media/so101-console-dataset.png)](./docs/media/so101-console-dataset.png) |

1. **Connect** in [Settings](./docs/media/so101-console-settings.png) (`/settings`). Select the serial port and wrist camera. For a RealSense D405, choose the RGB interface. Add an image-capable [Chat Completions or Responses endpoint](./backend/src/so101/integrations/llm.py), test it and activate the profile. Enable OSS/S3 storage for collection and policy uploads.
2. **Teach** on Home (`/`). Enable teach mode, guide the arm to a clear starting pose and press **+** to save it. Exit teach mode before automatic motion. Clear the workspace and start playback at low speed. **Emergency Stop** is at the top right.
3. **Calibrate** in `/calibration`. Run posture calibration, set gripper travel, then calibrate the wrist camera against the [ChArUco board](./docs/calibration/so101_charuco_A4.pdf). Print it in landscape on A4 at 100% scale. Check sag compensation and test a point in the wrist image. The [five-point mat](./docs/calibration/so101_calibration_mat_A4.pdf) is for the legacy workflow.
4. **Run and inspect** in `/agent`. Try “Put the ball in the cup.” Review the wrist image, tool arguments and measured result for each step. Use `/dataset` to collect and export demonstrations, then load an offline-trained ACT model in `/policy`.

<a name="framework-overview"></a>
<a name="repository-structure"></a>

## How the control loop works

[![The VLM chooses tools from wrist observations. The arm feeds back its state. Recorded demonstrations feed offline ACT training and local policy inference.](./docs/media/framework-overview-en.webp)](./docs/media/framework-overview-en.webp)

The [Vue and Three.js console](./frontend/src/views/) talks to [FastAPI](./backend/src/so101/api/) over REST and WebSocket. The [agent](./backend/src/so101/agent/) selects a tool. Local [kinematics](./backend/src/so101/kinematics/) and [motion control](./backend/src/so101/motion/) turn the target into servo commands. The next observation includes [hardware feedback](./backend/src/so101/hardware/).

<details>
<summary>What happens if the model requests an invalid move?</summary>

- [Observation](./backend/src/so101/agent/observe.py) combines a fresh wrist frame, joint readings and recent tool results.
- [Validation](./backend/src/so101/agent/harness.py) checks arguments. [Dispatch](./backend/src/so101/agent/dispatch.py) can reject a valid target if, for example, the gripper is empty when the model calls `place_pixel`.
- `LoopGuard` detects repeated calls and stalled motion. The [completion check](./backend/src/so101/agent/verifier.py) can reject `done` when a requested placement is still outstanding.
- A [hardware-free test](./backend/tests/unit/test_harness.py) exercises recovery after two out-of-reach requests.

</details>

<a name="documentation"></a>

## Documentation

[Documentation index](./docs/README.md) · [Architecture and control (中文)](./docs/specs/系统架构与核心技术文档.md) · [Product and API reference (中文)](./docs/specs/产品设计与接口文档.md) · [MulanPSL-2.0 license](./LICENSE)
