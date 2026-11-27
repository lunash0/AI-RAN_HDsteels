# RESULT — AI Worker × YOLO

Last updated: **2026-08-04 05:55** (worker `ffw-SNPR48A1091`)
Image: **`ai-worker-yolo:1.0`** (from `robotis/ai-worker:1.1.20`)

> **Rotation mechanism was changed by the operator on 2026-08-04.**
> The scan is now driven by the **base (swerve)**, not the head. GOAL.md's
> "no base driving" clause was explicitly lifted, with tighter limits in
> exchange. The head-driven `person_scanner` is **kept and unmodified**;
> `base_scanner` is a separate new node.
> **Reason for the change:** when the base rotates the head rotates with it,
> so the head-mounted ZED's field of view follows the scan. The head-only
> version could not do this (head yaw is limited to ±20°, and the gripper
> cameras do not move with the head).

> **Gate 6 completed 2026-08-04 05:46: the base physically rotated and stopped
> on a confirmed person detection.** See §7a. Before that run, `/cmd_vel` had
> never been published.

---

## 1. Completion criteria (GOAL.md)

| # | Criterion | Status |
|---|---|---|
| 1 | `torch.cuda.is_available() == True` in `ai-worker-yolo:1.0` | ✅ **PASS** — `2.7.0 True Orin` |
| 2 | Subscribe to camera topic, YOLO ≥ 5 FPS | ✅ **PASS** — **27.1–28.2 FPS** on the real head ZED |
| 3 | scanner proves scan → detect → stop in the log | ✅ **PASS** — `base_scanner --execute`: the base physically rotated and stopped on a confirmed person (§7a) |
| 4 | RESULT.md with logs, FPS, screenshot paths | ✅ **PASS** (this file) |

**All four criteria pass.** The remaining risk is not software: the dynamixel
buses are intermittently faulty (§8) and produced another error 2 minutes after
the successful run, while idle.

---

## 2. Final RMW / domain — **corrected from the first session**

**`RMW_IMPLEMENTATION=rmw_fastrtps_cpp` (DDS), `ROS_DOMAIN_ID=30`.**

The first session concluded "Zenoh, domain 0". **That was wrong**, and it was
wrong because it was inferred from infrastructure while no ROS node was
running. Corrected by reading the live robot processes:

```
/proc/793/environ   (ros2_control_node)
/proc/1089/environ  (realsense2_camera_node)
/proc/970/environ   (zed container)
  -> RMW_IMPLEMENTATION is NOT SET  => ROS 2 Jazzy default = rmw_fastrtps_cpp
  -> ROS_DOMAIN_ID=30
  -> ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
```

The `rmw_zenohd` router is running but the robot's nodes do not use it.

**Two traps that made the first reading wrong:**
1. `ROS_DOMAIN_ID` was assumed 0; it is **30**. Nothing is visible on domain 0.
2. `ros2 topic list` is served by a **cached daemon**. After changing RMW or
   domain you must `ros2 daemon stop` first, or you get a stale answer. With
   the daemon cleared, the topic count went **10 → 88**.

All scripts now use fastrtps + domain 30: `run_yolo.sh`, both launch files,
`Dockerfile` ENV, `bench.sh`, `test_watchdog.sh`. Zero stale references remain.

---

## 3. Dynamixel bus architecture — verified, not guessed

Read from `ffw_description/ros2_control/ffw_sg2_rev1_follower/*.ros2_control.xacro`:

| Hardware component | Port | dxl IDs | Joints |
|---|---|---|---|
| `ffw_sg2_follower` | `/dev/follower` → **ttyUSB4** | 1‑8, 31‑38, 81, 61, 62, **101/103/105** | arms, grippers, lift, head, **wheel STEER** |
| `ffw_sg2_base` | **`/dev/ttyUSB0`** | **102, 104, 106** | wheel **DRIVE** |
| `ffw_sg2_sensor` | `/dev/ttyUSB1` | (no gpio declared) | — |

`/dev/ttyUSB0‑3` are one FT4232H (`ID_SERIAL=ROBOTIS_ORIN_BD_V0.2`);
`/dev/ttyUSB4` is a separate FT232H (`..._FOLLOWER`).
`ros2_control_node` (pid 793) holds ttyUSB0, ttyUSB1 and ttyUSB4 simultaneously.

### ⚠️ In-place rotation needs BOTH buses

Steering (101/103/105) lives in **`ffw_sg2_follower`**, drive (102/104/106) in
**`ffw_sg2_base`**. So swerve rotation requires *both* components active.
An earlier version of `base_safety.py` required only `ffw_sg2_base` — that was
a real defect, found while investigating the Wizard scan, and it is fixed:
`REQUIRED_HARDWARE_COMPONENTS = ('ffw_sg2_base', 'ffw_sg2_follower')`.

### Drive motors 102/104/106 are ALIVE

A Dynamixel Wizard 2 scan of **ttyUSB4** returned 22 IDs and did **not** show
102/104/106. That is **expected, not a fault** — those motors are on ttyUSB0.
The 22 IDs found on ttyUSB4 match the follower component's declaration exactly
(8 + 8 + 2 + 1 + 3 = 22).

Positive evidence the drive motors work:
```
02:01:25  [comm_id:200][ID:102] Torque ON
02:01:25  [comm_id:200][ID:104] Torque ON
02:01:25  [comm_id:200][ID:106] Torque ON
03:08:01  Successful 'activate' of hardware 'ffw_sg2_base'
```
(`comm_id:200` is the ttyUSB0 bus.)

---

## 4. Base interface — verified live

| Item | Value |
|---|---|
| Controller | `swerve_drive_controller` / `ffw_swerve_drive_controller/SwerveDriveController` |
| Command topic | `/cmd_vel`, `geometry_msgs/msg/Twist` |
| **Remap** | **none** — unlike the head, no `-r` argument exists in any launch file |
| Subscriber (live) | `Subscription count: 1`, node `swerve_drive_controller`, QoS **BEST_EFFORT/VOLATILE** |
| Dead-man | `cmd_vel_timeout: 1.0` — controller stops itself if we stop publishing |
| Feedback | `/odom` (measured **~100 Hz** while active), `odom_source: feedback`, `enable_odom_tf: true` |
| IMU | **none on this robot** (`ffw_g40_imu` not installed) |
| Steering alignment | handled **internally** by the controller (`steering_alignment_*`, `enabled_steering_flip: true`) — no pre-alignment needed from us |

### ⚠️ The controller does NOT limit velocity

```yaml
enabled_speed_limits: false
enabled_steering_angular_limit: false
angular.z:
  has_velocity_limits: false     # max_velocity 1.7 is declared but NOT enforced
```

Whatever Twist we publish goes straight through. **`base_safety.py` is the only
limiter.** This is why every constant there is module-level and un-overridable.

---

## 5. Camera — head ZED, and why it had looked broken

**The ZED was never faulty.** It failed to open because **two launches were
running at once**:

| pid | started by | duplicated |
|---|---|---|
| 756 | s6 service `ffw_sg2_follower_ai.launch.py` | — |
| 5268 | `ffw_sg2_ai.launch.py`, **parent = `bash`** (started by hand) | zed container, 2× realsense, lidars, rsp, leader stack |

Two `zed_node` instances contended for one camera → `CAMERA STREAM FAILED TO
START` → `Camera detection timeout` → **SIGSEGV**.

After killing the duplicate (`kill -INT 5268`) the ZED opened on the first try:
```
[ZED][INFO] [Init]  Camera successfully opened.
[ZED][INFO] [Init]  Serial Number: S/N 17126123
[zed.zed_node]:  * Camera Model  -> ZED-M
Advertised on topic: /zed/zed_node/rgb/image_rect_color
```
Zero `CAMERA STREAM FAILED TO START`.

Also confirmed: `zed_x_daemon`, `nvargus-daemon` and `Cannot find TENSORT`
warnings are **irrelevant noise**. `zed_x_daemon` serves GMSL **ZED X**
cameras; the ZED **Mini is USB**, so it never needs that daemon.

**Confirmed camera topic:**

| | |
|---|---|
| Topic | **`/zed/zed_node/rgb/image_rect_color`** |
| Type / encoding | `sensor_msgs/Image`, **bgra8** |
| Resolution | **672 × 376** (`grab_resolution: VGA`) |
| Rate | **~29.6–30.0 Hz** |
| QoS | RELIABLE / VOLATILE (compatible with our BEST_EFFORT subscriber) |

Gripper RealSense cameras (`/camera_left/...`, `rgb8`, 424×240, ~30 Hz) work
but are **no longer used**: they point down at the workbench and do not turn
with the head.

---

## 6. Measured performance

| Measurement | Result |
|---|---|
| `yolo predict` bus.jpg (offline) | 4 persons + 1 bus, **18.1 ms** |
| `/yolo/detections` on **ZED** | **27.1 – 28.2 FPS** (camera itself 29 Hz) |
| `/yolo/detections` on gripper RealSense | 29.5 – 30.2 FPS |
| `/yolo/detections` on synthetic camera | 34.4 Hz |
| tegrastats under load | 1 CPU core ~94 %, GPU (GR3D) 15–27 %, RAM ~4.1 GB |

Requirement was ≥5 FPS. On the real head ZED we measure ~28 FPS — **5.5×**.
YOLO is not the bottleneck; it keeps up with the camera.

---

## 7. Gate results (operator-defined)

| Gate | Subject | Result |
|---|---|---|
| 1 | RMW / domain | ✅ `rmw_fastrtps_cpp`, domain 30 (first-session answer corrected) |
| 2 | Camera topic | ✅ `/zed/zed_node/rgb/image_rect_color`, 672×376 bgra8, 30 Hz |
| 3 | `head_controller` active | ✅ was active 02:01–03:10, ❌ **now inactive** (bus down) |
| 4 | FPS on real camera | ✅ **27.1–28.2 FPS** |
| 5 | scan → detect → stop, dry-run | ✅ on gripper camera (below); ❌ on ZED — nobody in frame |
| 6 | real motion | ✅ **PASSED** — see §7a |

### Gate 5 evidence (gripper camera, `person_scanner`, DRY-RUN)

```
DETECT person x1 best_conf=0.63 streak=1/3
no person -- streak reset (1 -> 0)          <- single-frame blip correctly rejected
DETECT person x1 best_conf=0.60 streak=1/3
DETECT person x1 best_conf=0.64 streak=2/3
DETECT person x1 best_conf=0.56 streak=3/3
PERSON CONFIRMED after 3 consecutive frames -- STOPPING NOW
    conf=0.558 xyxy=[204.2, 0.4, 378.1, 80.1]
    head yaw at stop: -7.73 deg
STOP issued (reason: person detected) -- holding head_joint2 at -7.73 deg
  [DRY-RUN] would cancel the active goal and hold -0.1350 rad -- NOT PUBLISHED
run summary: state=STOPPED reason=person detected frames_in=1643 last_fps=30.31
```

This run is the strongest single piece of evidence in the project: on a **real**
camera it rejected a one-frame false positive, then confirmed on a genuine
3-frame streak, and stopped **mid-leg** (−7.73°) rather than at a waypoint.

Honest limitation: the detected object was the operator's **feet** at the top
edge of frame (conf 0.558, just over the 0.5 threshold), because the gripper
camera looks down. Valid as a `person` detection, but partial-body.

On the ZED the same run detected nothing (1413 frames, 0 hits; a separate
12 s aim check saw 0/182) — the operator was not inside the ZED's field of
view. Head pitch was verified to be **0.0 rad (neutral)**, so this is framing,
not a tilted head.

### Detection screenshots

```
/home/robotis/yolo/runs/person_scanner/detection_20260804_024044.jpg      (annotated)
/home/robotis/yolo/runs/person_scanner/detection_20260804_024044_raw.jpg
/home/robotis/yolo/runs/person_scanner/detection_20260803_110414.jpg
/home/robotis/yolo/runs/person_scanner/detection_20260803_105041.jpg
/home/robotis/yolo/runs/zed_view.jpg          (ZED field of view)
/home/robotis/yolo/runs/gate5_view_annot.jpg  (gripper field of view)
/home/robotis/yolo/runs/bus_offline/bus.jpg   (offline CUDA proof)
```

### Head pitch adjustment — approved, but never executed

The operator approved lowering the head pitch. `head_pitch.py` read
`head_joint1 = -2.07e-13` (already neutral), then **aborted before sending any
goal** because `/head_controller/controller_state` had stopped publishing —
the controller had gone inactive. The precondition "do not move if the current
angle is unknown" worked as designed. **The head did not move.**

---

## 7a. GATE 6 — real base rotation, stopped by person detection ✅

Run at 2026-08-04 05:45–05:46, `base_scanner --execute`, camera = head ZED.

```
PREFLIGHT controller swerve_drive_controller: active -> OK
PREFLIGHT hardware ffw_sg2_base: active -> OK
PREFLIGHT hardware ffw_sg2_follower: active -> OK
PREFLIGHT PASSED
camera is live -- beginning base scan 0 -> +80.0 -> -80.0 -> 0 deg
SCAN target heading +80.0 deg (current +0.00)
DETECT person x1 best_conf=0.92 streak=1/3
DETECT person x1 best_conf=0.82 streak=2/3
DETECT person x1 best_conf=0.84 streak=3/3
PERSON CONFIRMED after 3 consecutive frames -- STOPPING BASE NOW
    conf=0.837 xyxy=[472.1, 238.3, 654.6, 372.1]
    heading at stop: +25.35 deg
STOP issued (reason: person detected) -- 15 zero Twists, final heading +25.35 deg
run summary: state=STOPPED reason=person detected frames_in=1974 fps=26.18
             odom_seen=True heading=+25.35deg
```

| Check | Result |
|---|---|
| Rotation actually happened | ✅ 0° → **+25.35°** in place |
| Stopped on person, not on a timer | ✅ `reason=person detected`, mid-leg (target was +80°) |
| Detection quality on ZED | **conf 0.92 / 0.82 / 0.84** — far above the gripper camera's 0.56, as expected for a full upper body |
| Speed | 0.15 rad/s commanded, ≤0.20 limit |
| Stop actually issued | ✅ 15 zero Twists |
| After the run | `/cmd_vel` publishers **0**, `/odom` twist **all zeros** — robot at rest |
| Hardware after the run | `ffw_sg2_base` + `ffw_sg2_follower` still **active** |
| YOLO throughput during motion | **26.18 FPS** |

Screenshots:
```
/home/robotis/yolo/runs/base_scanner/base_detection_20260804_054613.jpg
/home/robotis/yolo/runs/base_scanner/base_detection_20260804_054613_raw.jpg
```

**Caveat:** a `FastBulkRead Rx Fail [-3002]` / `Communication Fail --> BULK_READ_FAIL`
occurred at 05:48:05, ~2 minutes **after** the run finished, while idle. The
component survived, but the bus is still intermittently faulty. Do not treat
this run as proof the bus is fixed.

## 7b. Live viewer (read-only)

`live_view.py` shows the ZED image with person boxes plus a HUD carrying the
heading gauge (−90…+90 with the ±80 turnaround marks) and the detection streak,
so the scan and the detection can be watched together.

```bash
# GUI -- view in a browser through the existing noVNC server
docker run -d --name yolo_view --runtime nvidia --network host --ipc host \
  -v /home/robotis/yolo:/workspace -w /workspace/ros2_ws ai-worker-yolo:1.0 bash -lc \
  'export HOME=/root RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=30 \
     YOLO_CONFIG_DIR=/workspace/.ultralytics DISPLAY=localhost:99; \
   source /opt/ros/jazzy/setup.bash; source install/setup.bash; \
   exec python3 /workspace/live_view.py'
#   then open  http://192.168.6.2:8090/vnc.html

# terminal only, no X needed
python3 /workspace/live_view.py --no-gui
```

It subscribes only — it never publishes and cannot move the robot, so it is
safe to run alongside `base_scanner`.

## 8. Robot-side hardware: three bus collapses

| Time | Component | Port | Error |
|---|---|---|---|
| 02:45:39 | `ffw_sg2_base` | ttyUSB0 | `BulkRead Rx Fail [-3001]` |
| 02:57:52 | `ffw_sg2_sensor` | ttyUSB1 | `BulkRead Rx Fail [-3001]` |
| 03:10:12 | `ffw_sg2_follower` | ttyUSB4 | `FastBulkRead Tx Fail [Dxl Size:22] [-1001]` |

Current state: `ffw_sg2_follower` and `ffw_sg2_sensor` **unconfigured**,
**all seven controllers inactive**, `/odom` and
`/head_controller/controller_state` silent.

**Wizard bus-contention hypothesis — NOT supported as the cause of these
three, but a real risk going forward.** Three *different* ports failed at three
different times; a Wizard attached to one port cannot explain the other two.
Wizard connection times were not recorded, so this cannot be fully excluded.
Right now only `ros2_control_node` (pid 793) holds the ports — clean.
See the warning added to README.md §Operational cautions.

**Honest note on my own contribution:** I set `ffw_sg2_base` to `active` at
03:08:01, and `ffw_sg2_follower` died at 03:10:12 — about two minutes later.
Re-adding a bus's traffic may have contributed. However `ffw_sg2_base`
(02:45) and `ffw_sg2_sensor` (02:57) had already died *before* I touched
anything, so the buses were unstable beforehand. I am not claiming either way.

Three repeated failures across two different FTDI chips look like a physical
matter (connector seating, power, or bus load) rather than something to paper
over in software. Per the operator's rule, no repeated re-activation was
attempted.

---

## 9. `base_scanner` — written, built, never run

Safety envelope, all hard-coded in `base_safety.py` and not overridable:

| Limit | Value |
|---|---|
| Max angular speed | **0.20 rad/s** (commands 0.15) |
| linear.x / y / z | **hard-zeroed** in `make_twist()` — in-place rotation only |
| Accumulated rotation | stop beyond **±90°** from start heading |
| Scan turnaround | **±80°** (10° margin so normal operation never rides the trip point) |
| cmd_vel rate | 20 Hz (≥10 Hz required) |
| Stop | **15 consecutive zero Twists**, attempted even if the controller is dead |
| Camera watchdog | 1.0 s |
| **Odom watchdog** | **0.5 s** — added because rotating without `/odom` is rotating blind |
| Absolute timeout | **60 s** (base is riskier than the head's 600 s) |
| Preflight | `ffw_sg2_base` **and** `ffw_sg2_follower` **and** `swerve_drive_controller` all active, else **refuse to start** |
| Detection | person, conf ≥ 0.5, **3 consecutive frames** |
| Default mode | `--dry-run`; `--execute` required to publish |

Heading estimate uses **odom as primary and open-loop integration as a
cross-check, taking the larger magnitude**, so a failure of either estimator
can only make the robot stop *earlier*. In `--execute`, if `/odom` is absent
the node refuses to move rather than dead-reckon blind.

### A defect this session caught, and the fix

`_stop()` originally logged *before* issuing the stop commands. On SIGINT the
logger raised inside rclpy and the process aborted (`Fatal Python error:
Aborted`, exit −6) — harmless in dry-run, but in `--execute` the hold command
would never have been sent. Fixed by: **commands first, logging second**,
`_safe_log()` with a `print` fallback, and SIGINT/SIGTERM masked for the
duration of the stop. Re-verified: the run summary now completes.

---

## 10. What a human should do next

1. **Physically check the dynamixel chain** — connector seating and power on
   the ttyUSB0 (base) and ttyUSB4 (follower) chains. Three collapses in
   25 minutes across two FTDI chips is the open question.
2. **Do not leave Dynamixel Wizard connected** while `ros2_control` runs
   (README §Operational cautions).
3. Re-activate, in this order, and stop at the first failure:
   ```bash
   ros2 control set_hardware_component_state ffw_sg2_follower active
   ros2 control set_hardware_component_state ffw_sg2_base     active
   ros2 control set_controller_state head_controller          active
   ros2 control set_controller_state swerve_drive_controller  active
   ros2 topic hz /odom          # expect ~100 Hz
   ```
4. **Re-run gate 5 on the ZED** with a person 3–5 m in front, in the open
   area — not adjacent to the robot, where they fall below the frame.
5. **`base_scanner` dry-run** (still no motion):
   ```bash
   ./run_yolo.sh base_scanner.launch.py \
       input_topic:=/zed/zed_node/rgb/image_rect_color
   ```
   Check: preflight passes, `/odom` heading stays ≈0 while stationary
   (report drift), sequence logs `0 → +80 → −80 → 0`, every Twist prints
   `NOT PUBLISHED`.
6. **Only then**, with a hand on the e-stop and a clear floor radius, gate 6:
   ```bash
   ./run_yolo.sh base_scanner.launch.py execute:=true \
       input_topic:=/zed/zed_node/rgb/image_rect_color
   ```
   Expect ≤ ±80° of in-place rotation at ≤0.15 rad/s and nothing else moving.

---

## 11. Files

```
/home/robotis/yolo/
├── Dockerfile  run_yolo.sh  README.md  RESULT.md
├── models/{yolo11n.pt,yolo11s.pt}  assets/bus.jpg  .ultralytics/
├── logs/            all tee'd command logs (01_* … F1*)
├── runs/            predictions, detection screenshots, camera views
├── head_pitch.py  capture_frame.py  aimcheck.py  zed_test.py   (diagnostics)
└── ros2_ws/src/yolo_detector/
    ├── yolo_detector/safety.py         head limits      (person_scanner)
    ├── yolo_detector/person_scanner.py head scan  — PRESERVED, unmodified
    ├── yolo_detector/base_safety.py    base limits      (base_scanner)
    ├── yolo_detector/base_scanner.py   base scan  — NEW, never run
    ├── yolo_detector/yolo_node.py      Detection2DArray publisher
    ├── yolo_detector/image_utils.py    Image↔numpy, no cv_bridge
    ├── yolo_detector/fake_camera.py    synthetic camera for self-test
    └── launch/{person_scanner,base_scanner,yolo_detector}.launch.py
```
