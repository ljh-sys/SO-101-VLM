<div align="center">

<img src="./docs/media/so101-vlm-logo.webp" width="760" alt="SO-101 VLM logo featuring a minimalist navy robotic arm with a blue wrist joint beside the italic SO-101 VLM wordmark">

<h1>SO-101 VLM · Vision-guided control and teaching for a tabletop robot arm</h1>
<p><strong><a href="#capabilities">Highlights</a> &nbsp;|&nbsp; <a href="#framework-overview">Architecture</a> &nbsp;|&nbsp; <a href="#task-demos">Demos</a> &nbsp;|&nbsp; <a href="#quick-start">Quick start</a> &nbsp;|&nbsp; <a href="#documentation">Docs</a></strong></p>
<p><strong>English</strong> · <a href="./docs/i18n/README.zh-CN.md">Simplified Chinese</a></p>

</div>

SO-101 VLM connects a wrist camera, a physical arm and a vision-language model in one browser console. Guide the arm by hand to teach a sequence, or give it a task in words. The agent can scan the table, align the gripper, pick up or place an object and return home. As it works, the timeline pairs its tool calls with wrist images and measured joint positions so you can see where a motion went off course.

<a name="capabilities"></a>

## Highlights

- **Teach and replay.** Guide the arm through a sequence of poses, then set the speed, interval and repeat count for playback.
- **Locate visual targets.** Scan the tabletop from a calibrated pose and map a target in the wrist image into the arm’s base coordinates.
- **Compose a task.** The model can combine scans, relative moves, grasping, placement and homing. The local controller handles inverse kinematics, joint trajectories and servo feedback.
- **Review a run.** Inspect the image, tool arguments and result for each step to see where a request was rejected, motion was blocked or a grasp slipped.

<p align="center">
  <a href="./docs/media/so101-console-home-light.png"><img src="./docs/media/so101-console-home-light.png" width="1100" alt="Connected SO-101 home screen showing tool pose and six joint readings on the left, the 3D arm in the center, and three taught poses (home, extended and rest) on the right."></a>
</p>

<a name="framework-overview"></a>

## Framework overview

<p align="center">
  <a href="./docs/media/framework-overview-en.webp"><img src="./docs/media/framework-overview-en.webp" width="1100" alt="Wrist observations guide VLM tool calls, and measured arm state feeds the next decision. Recorded LeRobot demonstrations feed offline ACT training, followed by closed-loop inference on the arm. Hand-guided poses can also be saved and replayed."></a>
</p>

The wrist camera and joint sensors show the VLM where the object and gripper are. The VLM chooses one tool, the agent checks its arguments against the current arm state, and the local controller drives the servos. The next decision uses a fresh observation. For manual teaching, the operator guides the arm through a sequence of poses and can replay the saved sequence from Home.

The same agent can collect demonstrations. The recorder pairs wrist frames with measured joint positions, and the exporter writes the video, states and actions as a LeRobot v2.1 or v3.0 dataset. After offline training, the Policy page runs ACT locally. It takes a new wrist image and joint state, predicts a block of actions and executes part of that block before observing again. [Tennis ball training and real-arm run](#act-tennis-pick)

<details>
<summary>Inside the agent harness</summary>

| Question at runtime | How the backend answers it |
|---|---|
| What changed after the last move? | The next observation requests a fresh wrist frame and includes joint angles, gripper state and recent steps. [Observation](./backend/src/so101/agent/observe.py) |
| Is the request valid, and can the arm do it now? | The validator checks tool arguments. The dispatcher checks session state. Valid destination coordinates still lead to a refusal if the gripper is empty and the model calls `place_pixel`. [Validation](./backend/src/so101/agent/harness.py) · [Dispatch](./backend/src/so101/agent/dispatch.py) |
| Is the arm making progress? | `LoopGuard` tracks repeated calls, blocked moves and fingertip displacement. It can prompt another approach or end a stalled run. Failure tags and `HarnessMetrics` record what happened and how much time went into model decisions and motion. [Loop guard and metrics](./backend/src/so101/agent/harness.py) |
| What counts as done? | When the model calls `done`, the server checks the evidence for the instruction. For a placement task it can reject a success claim while the placement is still outstanding. [Completion checks](./backend/src/so101/agent/verifier.py) |

The hardware-free integration test demonstrates recovery. A scripted model requests an out-of-reach target twice, the harness blocks the move, and the simulated arm completes a subsequent valid pick-and-place call. [Closed-loop test](./backend/tests/unit/test_harness.py)

</details>

<a name="task-demos"></a>

## Task demos

### Tasks driven by vision-language models

<a name="cover-object-demo"></a>

#### Cover an object with a cup · Qwen 3.8 Flash

The SO-101 grips an upside-down cup, moves it over the small white object and lowers it to cover the object. The gripper opens and withdraws, leaving the cup on the table. The preview shows the pickup and placement from the `qwen3.8-flash` run. [Watch the full 57-second recording](./docs/media/qwen3.8-flash-cover-object.mp4?raw=1)

<a href="./docs/media/qwen3.8-flash-cover-object.mp4?raw=1"><img src="./docs/media/qwen3.8-flash-cover-object.webp" width="512" alt="The SO-101 lifts an inverted red cup and sets it down over the white object."></a>

#### Place a ball in a cup

The SO-101 picks up the yellow ball, carries it over the red cup and opens its gripper to drop the ball inside. The preview shows the final grasp and release. [Watch the full 51-second recording](./docs/media/so101-ball-in-cup.mp4?raw=1).

<a href="./docs/media/so101-ball-in-cup.mp4?raw=1"><img src="./docs/media/so101-ball-in-cup.webp" width="480" alt="The gripper lifts the yellow ball from the table and releases it into the red cup."></a>

<a name="ball-to-cup-workflow"></a>

<details>
<summary>How scanning, grip checks and placement work in this demo</summary>

<img src="./docs/media/so101-wrist-grasp-overview.webp" width="760" alt="Illustration of the wrist view of a ball and cup and the gripper carrying the ball above the rim">

1. **Locate both targets while the view is clear.** At the calibrated scan pose, the model can mark the ball and the cup rim in one RGB image. The backend can retain that image and refine the rim coordinates from a crop even after the ball obscures the camera. [Target refinement](./backend/src/so101/agent/dispatch.py)
2. **Turn image coordinates into a grasp.** Hand–eye calibration maps the image to the tabletop. The controller uses the estimated target height to correct for perspective, approaches the ball and closes the gripper. It reads the gripper encoder again after the lift to detect a slip. [Pixel mapping](./backend/src/so101/domain/vision.py) · [Grasp execution](./backend/src/so101/motion/calibrated_pick.py)
3. **Check the release position.** On the calibrated placement path the controller checks the achieved horizontal position above the cup and again after descent. If it encounters an obstruction or misses the target by more than 25 mm, it keeps the gripper closed. The server records the placement outcome. The hardware video above shows where the ball lands. [Placement checks](./backend/src/so101/motion/calibrated_pick.py)

</details>

#### Tennis ball pickup

Two recordings of the physical SO-101 grasping a tennis ball and lifting it clear of the table. Select a preview to open the full recording. The `deepseek-flash` recording also shows the agent’s execution log.

| API model ID | Hardware preview | Full recording |
|---|:---:|---|
| `gpt-6.2-astra` | <a href="./docs/media/so101-tennis-ball.mp4?raw=1"><img src="./docs/media/so101-tennis-ball.webp" width="300" alt="SO-101 grasping and lifting the tennis ball with gpt-6.2-astra"></a> | [Watch · 0:21](./docs/media/so101-tennis-ball.mp4?raw=1) |
| `deepseek-flash` | <a href="./docs/media/tennis-ball-deepseek-flash.mp4?raw=1"><img src="./docs/media/tennis-ball-deepseek-flash.webp" width="300" alt="SO-101 grasping and lifting the tennis ball with deepseek-flash"></a> | [Watch · 0:23](./docs/media/tennis-ball-deepseek-flash.mp4?raw=1) |

<a name="act-tennis-pick"></a>

### Training ACT on VLM demonstrations to pick up a tennis ball

**We trained ACT on tennis ball pickups that our VLM agent performed on the physical SO-101.** As the agent guided the arm through each grasp, the framework paired wrist-camera frames with measured joint positions and gripper opening to build the demonstration trajectories. The video below shows the trained policy performing the same task on the arm. [Demonstration recorder](./backend/src/so101/dataset/recorder.py)

During deployment, the local Action Chunking Transformer (ACT) predicts 50 action steps from the wrist image and measured arm and gripper state. With the replan interval set to 25, the arm executes up to 25 steps before using a new observation to predict the next chunk. [Policy runner](./backend/src/so101/policy/runner.py)

| [Watch the 8.5-second recording](./docs/media/act-tennis-pick.mp4?raw=1) | [Open the policy console screenshot](./docs/media/act-tennis-pick-console.png) |
|:---:|:---:|
| <a href="./docs/media/act-tennis-pick.mp4?raw=1"><img src="./docs/media/act-tennis-pick.webp" width="480" alt="The gripper approaches the yellow tennis ball on the table, closes around it and lifts it."></a> | <a href="./docs/media/act-tennis-pick-console.png"><img src="./docs/media/act-tennis-pick-console.png" width="560" alt="The wrist camera shows the tennis ball between the fingers. The ACT console reports 241 steps and a stable grasp."></a> |

- **Training and validation.** The `tennis_pick_act` policy trained on 50 trajectories. Its best checkpoint at step 30,000 reached a normalized action L1 error of **0.1280** on 10 held-out trajectories.
- **Run shown in the screenshot.** The arm executed **241 steps** across **10 action chunks** in **20.0 s**. Inference averaged **38 ms per chunk**. The run ended when the controller detected a steady grasp above the table.

<a name="quick-start"></a>

## Quick start

**1. Clone and run one-click setup.** On Linux, prepare Python 3.12+, Node.js 20+ (24 recommended), and npm:

```bash
git clone https://github.com/ljh-sys/SO-101-VLM.git
cd SO-101-VLM
./shell/setup.sh
# Add --with-policy if you also want local PyTorch ACT policy inference:
# ./shell/setup.sh --with-policy
```

`./shell/setup.sh` creates `.venv`, installs backend dependencies, builds `frontend/dist`, and generates `.env` with a persistent random 64-hex `SO101_AUTH_SECRET`.

**2. Configure PostgreSQL 16.**

- **Existing PostgreSQL**: set `SO101_DATABASE_URL` in `.env` (tables and migrations auto-initialize on first start; you can also pre-initialize manually with [`deploy/sql/init_pg16.sql`](./deploy/sql/init_pg16.sql)).
- **Start PostgreSQL 16 via Docker** (automatically mounts `deploy/sql/init_pg16.sql`):

```bash
POSTGRES_PASSWORD=your_strong_password docker compose -f deploy/docker-compose.postgres.yml up -d
```

Then set in `.env`:

```env
SO101_DATABASE_URL=postgresql://so101_vlm:your_strong_password@127.0.0.1:8432/so101_vlm
```

**3. Start the console and register an account.**

```bash
./shell/start.sh
```

Open `http://127.0.0.1:8000`, click **Register** to create your device account, then configure **Settings → Arm Serial Port / Wrist Camera / Model Connections / Cloud Storage**.

<details>
<summary>Foreground mode, background logs, and frontend development</summary>

- Background logs are written to `/tmp/so101-vlm.log`, PID to `/tmp/so101-vlm.pid`. Stop with `./shell/stop.sh`.
- Foreground run: `.venv/bin/python -m uvicorn so101.main:app --app-dir backend/src --host 127.0.0.1 --port 8000` (press Ctrl+C to stop).
- For frontend changes, keep the backend running on port 8000 and run `npm --prefix frontend run dev` in a second terminal. Open `http://localhost:5173`. Vite forwards API and WebSocket requests to the backend.

</details>

<a name="console-guide"></a>

## Console guide

### Home · `/`

On Home, the 3D arm sits beside live joint angles, temperatures and voltages for J1–J6. The upper-left panel shows the tool pose and gripper ticks. To record a motion, select **Teach Mode**, guide the arm to a pose and select the **+** button in the sequence on the right. Leave teach mode to set the speed, interval and repeat count and play back the sequence.

### Agent · `/agent`

Check the wrist view on the left to see whether the target is in frame. Select a suggested task, such as “Put the ball in the cup,” to fill the input, then press Enter to send it. Each conversation runs one task. Select a recent run in the sidebar to review its images, tool calls and execution results step by step.

<p align="center">
  <a href="./docs/media/so101-console-agent.png"><img src="./docs/media/so101-console-agent.png" width="1100" alt="Qwen 3.8 Flash tennis ball pickup. The wrist view shows the grasped ball, and the timeline shows alignment, grasp and completion in three steps over 21.1 seconds."></a>
</p>

### Data collection · `/dataset`

Select a dataset to check recording progress. Open a trajectory to review the wrist-camera footage, or use the export menu to download the dataset.

<p align="center">
  <a href="./docs/media/so101-console-dataset.png"><img src="./docs/media/so101-console-dataset.png" width="1100" alt="Tennis ball pickup dataset with 52 recorded trajectories, 10,962 valid frames and 365.4 seconds of motion."></a>
</p>

### Policy · `/policy`

Select a trained ACT model to see its input resolution and action chunk size. During a run, compare the targets for all six axes with the measured values and watch the wrist view to see when the gripper closes on the ball. [Policy console screenshot](./docs/media/act-tennis-pick-console.png)

### Calibration · `/calibration`

Hand–eye calibration pairs image points P1–P4 with tabletop coordinates and checks the mapping at P0. The saved calibration shown below has a table height of −5.08 mm and a mean fit error of 1.32 mm. End-effector calibration sets the gripper travel and tool center point (TCP) offset. Select either module to import or export its calibration as JSON.

<p align="center">
  <a href="./docs/media/so101-console-calibration.png"><img src="./docs/media/so101-console-calibration.png" width="1100" alt="The wrist camera shows the five targets on the calibration mat. Both calibrations are marked complete, with a table height of −5.08 mm and a fit error of 1.32 mm."></a>
</p>

### Settings · `/settings`

Use **Arm Serial Port** to connect the arm and **Wrist Camera** to select the camera, resolution and rotation. For an Intel RealSense D405, choose the color interface marked **[RGB]**. Under **Model Connections**, save model profiles, test image-input connectivity and select the profile the agent should use. The active profile has a green **In Use** label.

<p align="center">
  <a href="./docs/media/so101-console-settings.png"><img src="./docs/media/so101-console-settings.png" width="1100" alt="Model profiles in Settings with qwen3.8-flash marked active. The sidebar also lists cloud storage and account management."></a>
</p>

<a name="hardware"></a>

## Hardware

The SO-101 has five positioning joints and one actuated gripper. The backend drives six Feetech STS3215 servos over a 1 Mbps serial bus. For live vision on Linux, connect a UVC camera and install GStreamer with `gst-launch-1.0`.

Before the first playback, record a home pose with sufficient clearance, clear the workspace and start at low speed. The **Emergency Stop** button is in the upper-right corner.

<a name="repository-structure"></a>

## Repository structure

```text
backend/src/so101/agent/        Observations, tool dispatch, loop guards and completion checks
backend/src/so101/kinematics/   Kinematics and coordinate transforms
backend/src/so101/motion/       Trajectory execution, gripper control and calibrated pick-and-place
backend/src/so101/hardware/     Servo bus and hardware state
backend/src/so101/dataset/      Demonstration recording and LeRobot export
backend/src/so101/policy/       ACT model loading and closed-loop inference
frontend/src/views/             Browser console pages
backend/tests/unit/             Backend unit tests and closed-loop dry runs
docs/                           Technical documentation, real-arm videos and console screenshots
```

<a name="model-integration"></a>

## Model integration

In **Settings → Model Connections**, enter the service URL, model ID and API key. Test image input, then activate the profile. The backend supports compatible Chat Completions and Responses endpoints. Each model receives the same tool definitions, so you can compare its choices in the task timeline. [Model client](./backend/src/so101/integrations/llm.py) · [Tool definitions](./backend/src/so101/agent/tools.py)

<a name="documentation"></a>

## Documentation

The Vue 3 and TypeScript frontend talks to FastAPI over REST and WebSocket. Three.js displays joint poses, while cloud PostgreSQL and S3/OSS store multi-account settings, taught motions, agent sessions, LeRobot datasets, and ACT policy models.

- [System architecture (Chinese)](./docs/specs/%E7%B3%BB%E7%BB%9F%E6%9E%B6%E6%9E%84%E4%B8%8E%E6%A0%B8%E5%BF%83%E6%8A%80%E6%9C%AF%E6%96%87%E6%A1%A3.md) covers kinematics, servo control, camera streaming and the VLM tool loop.
- [Product and API reference (Chinese)](./docs/specs/%E4%BA%A7%E5%93%81%E8%AE%BE%E8%AE%A1%E4%B8%8E%E6%8E%A5%E5%8F%A3%E6%96%87%E6%A1%A3.md) describes the console workflows, data model and API endpoints.
- [Project license](./LICENSE) is MulanPSL-2.0.
