# AI Worker × YOLO

YOLO11 person detection on the ROBOTIS AI Worker (FFW / Jetson AGX Orin),
running in its own container so the robot's own containers are never touched.

---

## 1. RMW choice: `rmw_fastrtps_cpp`, domain 30

**Decision: `rmw_fastrtps_cpp` (DDS), `ROS_DOMAIN_ID=30`.**

> Corrected 2026-08-04. An earlier version of this file said "Zenoh, domain 0".
> That was inferred while no ROS node was running, and it was wrong. Reading
> `/proc/<pid>/environ` of the live robot processes shows `RMW_IMPLEMENTATION`
> is **unset** (so the Jazzy default `rmw_fastrtps_cpp` applies) and
> `ROS_DOMAIN_ID=30`. See RESULT.md §2.

Evidence, read from the live robot processes (`/proc/<pid>/environ` of
`ros2_control_node`, `realsense2_camera_node`, the zed container):

| Probe | Result |
|---|---|
| `RMW_IMPLEMENTATION` in the robot's processes | **not set** → Jazzy default `rmw_fastrtps_cpp` |
| `ROS_DOMAIN_ID` | **30** |
| `ROS_AUTOMATIC_DISCOVERY_RANGE` | `SUBNET` |
| `ros2 topic list` on fastrtps + domain 30 | **88 topics**, all robot nodes visible |

A `rmw_zenohd` router is running, but the robot's own nodes do not use it.

**Trap:** `ros2 topic list` is served by a cached daemon. After changing RMW or
domain you must `ros2 daemon stop` first, or you get a stale answer. Clearing
the daemon took the visible topic count from 10 to 88.

## 2. Robot stack state

The ROS services are **not** in the s6 auto-start bundle
(`/etc/s6-overlay/s6-rc.d/user/contents.d/` holds only `s6-agent`); a human
brings them up via the Talos UI. When they are up you should see
`/controller_manager`, `/zed/zed_node` and the RealSense nodes on domain 30.

As of 2026-08-04 the stack is up but the **dynamixel buses have collapsed
three times**, leaving hardware components `unconfigured` and all controllers
`inactive`. See RESULT.md §8 before assuming the robot is ready.

## 3. Camera topics

Read from `ffw_bringup/launch/camera*.launch.py` + `config/common/zedm.yaml`:

* **ZED Mini (head)** — `camera.launch.py` includes `camera_zed.launch.py`
  with `camera_model:=zedm`. `camera_name` defaults to `zed`, `node_name`
  defaults to `zed_node`, and namespace falls back to the camera name, so the
  wrapper runs as `/zed/zed_node`. Default used here:
  **`/zed/zed_node/rgb/image_rect_color`**
* **RealSense D405 ×2 (grippers)** — `camera_realsense.launch.py`, serials
  `335122271709` / `335122272694` from `config/common/rs_serial.yaml`.

**Confirmed live (2026-08-04):** `/zed/zed_node/rgb/image_rect_color`,
`sensor_msgs/Image`, **bgra8, 672×376, ~30 Hz**, QoS RELIABLE/VOLATILE.
The gripper RealSense topics are `/camera_left/camera_left/color/image_rect_raw`
(`rgb8`, 424×240, ~30 Hz) — they work, but they do **not** turn with the head,
so `base_scanner` uses the ZED only.

## 4. Rotation mechanism — TWO nodes

The operator changed the design on 2026-08-04: the scan is now driven by the
**base**, because when the base turns the head turns with it and the
head-mounted ZED's field of view follows the scan. The head-only version could
not do that (head yaw is limited to ±20°).

Both nodes exist; `person_scanner` is kept unmodified.

### `person_scanner` — head yaw (original)

| | |
|---|---|
| Controller | `head_controller` (JointTrajectoryController) |
| Joint | **`head_joint2`**, `axis 0 0 1` (yaw), URDF limit **±0.35 rad (±20.05°)** |
| `head_joint1` | `axis 0 1 0` → pitch, **never commanded** |
| Command path | action `/head_controller/follow_joint_trajectory` |
| Effective limit | **±0.315 rad (±18.05°)** = min(GOAL ±90°, URDF) × 0.9 |

**±90° is impossible on this head** — the URDF allows ±20.05°. GOAL.md states
±90° as a ceiling never to exceed, not a target to reach, so the code takes the
minimum of the two and clamps, logging a warning.

**The action, not the topic.** `ffw_sg2_follower_ai.launch.py` remaps
`/head_controller/joint_trajectory` → `/leader/joystick_controller_left/joint_trajectory`,
so that topic belongs to the leader-arm teleop path. The action is not remapped
and supports cancel, which is what makes an immediate stop possible.

### `base_scanner` — swerve in-place rotation (current design)

| | |
|---|---|
| Controller | `swerve_drive_controller` |
| Command | `/cmd_vel`, `geometry_msgs/msg/Twist`, **no remap** (verified) |
| Needs | `ffw_sg2_base` **and** `ffw_sg2_follower` both active (drive and steer are on different buses) |
| Feedback | `/odom` ~100 Hz |
| Max angular speed | **0.20 rad/s** hard ceiling (commands 0.15) |
| linear x/y/z | hard-zeroed — in-place rotation only |
| Scan / abort | turnaround **±80°**, hard abort beyond **±90°** |
| Watchdogs | camera 1.0 s, **odom 0.5 s** |
| Absolute timeout | **disabled** — see "Continuous scanning" below |
| Person stop | holds, then **resumes** after the person is gone 2.0 s |
| Stop | 15 consecutive zero Twists |

**The controller does not limit velocity** (`enabled_speed_limits: false`,
`angular.z.has_velocity_limits: false`), so `base_safety.py` is the only
limiter. Every constant there is module-level and cannot be overridden.

## 5. Measured performance

Model `yolo11n.pt`, 640×640, CUDA on Orin (`torch 2.7.0`, `cuda.is_available() == True`).

| Camera | `/yolo/detections` rate |
|---|---|
| **head ZED** (672×376 bgra8) | **27.1 – 28.2 FPS** |
| gripper RealSense (424×240 rgb8) | 29.5 – 30.2 FPS |
| synthetic camera | 34.4 FPS |
| `yolo predict` on bus.jpg | 4 persons + 1 bus, **18.1 ms** |
| tegrastats under load | 1 CPU core ~94%, **GR3D (GPU) 15–27%**, RAM ~4.1 GB |

Requirement was ≥5 FPS; on the real head ZED we measure ~28 FPS (5.5×).
YOLO keeps up with the camera — it is not the bottleneck.

## 6. Reproduce

### Needs the internet (once — laptop reverse tunnel must be up)

```bash
# laptop, every session
ssh -R 8888:localhost:8888 WORKER

docker build --network host \
  --build-arg http_proxy=http://127.0.0.1:8888 \
  --build-arg https_proxy=http://127.0.0.1:8888 \
  -t ai-worker-yolo:1.0 /home/robotis/yolo
```

The Dockerfile installs **`ultralytics` only** (never `ultralytics[export]`)
and contains an assert that **fails the build** if `torch` or `torchvision`
changed version. Observed: `GUARD OK torch 2.7.0 tv 0.22.0 cv2 5.0.0`.

Weights and assets are already stored and need no network again:
`models/yolo11n.pt`, `models/yolo11s.pt`, `assets/bus.jpg`, `.ultralytics/`.

### Fully offline from here on

```bash
./run_yolo.sh --build                              # colcon build
./run_yolo.sh yolo_detector.launch.py              # detector only
./run_yolo.sh person_scanner.launch.py             # DRY-RUN (safe default)

# self-test with a synthetic camera, no robot needed:
./run_yolo.sh person_scanner.launch.py fake_camera:=true person_after:=20.0
```

Base scan (current design), still DRY-RUN:

```bash
./run_yolo.sh base_scanner.launch.py \
    input_topic:=/zed/zed_node/rgb/image_rect_color
```

To actually move the robot (**a human must be present, hand on the e-stop**):

```bash
./run_yolo.sh base_scanner.launch.py execute:=true \
    input_topic:=/zed/zed_node/rgb/image_rect_color
```

`base_scanner` refuses to start in `--execute` unless `ffw_sg2_base`,
`ffw_sg2_follower` and `swerve_drive_controller` are all active, and refuses to
move at all if `/odom` is absent.

## 7. Two container gotchas worth knowing

1. **Two Python interpreters.** `/usr/bin/python3` has numpy 1.26 + a working
   `cv_bridge` but no torch. `/opt/venv/bin/python3` has torch 2.7.0 +
   ultralytics + numpy 2.4.3. Nodes must run under the venv, so the workspace
   is built with `/opt/venv/bin/python3 -m colcon build` to make colcon emit
   `#!/opt/venv/bin/python3` shebangs.
2. **No `cv_bridge`.** Its compiled extension is built against NumPy 1.x and
   dies under the venv's NumPy 2.4.3 (`KeyError: 16`). Rather than downgrade
   numpy — which would put torch 2.7.0 at risk, the one thing we must not
   disturb — `yolo_detector/image_utils.py` does the Image↔numpy conversion
   directly. It is a reshape; cv_bridge bought us nothing here.

Also: `--network host` is mandatory on this host (the docker bridge is broken:
`iptables ... can't initialize iptables table 'raw'`), and s6-overlay drops
container env unless `S6_KEEP_ENV=1`, which the image now sets.

## 8. Layout

```
/home/robotis/yolo/
├── Dockerfile              ultralytics-only + torch guard
├── run_yolo.sh             container launcher
├── README.md  RESULT.md
├── models/                 yolo11n.pt, yolo11s.pt      (offline)
├── assets/bus.jpg          (offline)
├── .ultralytics/           font/config cache           (offline)
├── logs/                   every command's tee output
├── runs/                   predictions + detection screenshots
└── ros2_ws/src/yolo_detector/
    ├── yolo_detector/safety.py         hard-coded limits
    ├── yolo_detector/person_scanner.py scan → detect → stop
    ├── yolo_detector/yolo_node.py      Detection2DArray publisher
    ├── yolo_detector/image_utils.py    Image↔numpy, no cv_bridge
    ├── yolo_detector/fake_camera.py    synthetic camera for self-test
    └── launch/{person_scanner,yolo_detector}.launch.py
```


---

## Continuous scanning and the person hold

The scan does not end when it finds someone. On a confirmed detection the base
stops and **holds**; once the person has been absent continuously for
**2.0 s** it resumes sweeping from wherever it stopped, toward the waypoint it
was heading for.

```
PERSON CONFIRMED after 3 consecutive frames -- STOPPING BASE NOW
STOP issued (reason: person detected) -- 15 zero Twists, final heading +33.91 deg
no person -- streak reset (3 -> 0)
PERSON CLEAR for 2.0s -- RESUMING SCAN at heading +33.91 deg, target -80.0 deg
```

The 2.0 s clear time is deliberately much longer than the 3-frame confirmation
so the robot cannot flap between stop and go on a detection that flickers at
the edge of the confidence threshold.

**Only the person stop is resumable.** A camera watchdog, odom watchdog,
accumulated-limit trip, signal or exception is terminal — the robot never
restarts itself after a fault. If a fault happens *while* holding for a person,
the hold is escalated to terminal and logged as
`FAULT while holding (...) -- now TERMINAL, will NOT resume`.

### There is no absolute time limit

`ABSOLUTE_TIMEOUT_SEC = None`. The run ends only on: the person hold, a
watchdog, or Ctrl-C. Note what this does **not** leave in place — the ±90°
accumulated limit does not bound runtime either, because the sweep oscillates
inside ±80° and never reaches that trip point. The startup banner states this
on every run:

```
absolute timeout   : *** DISABLED -- NO TIME BOUND ***
                     run ends only on: person hold, camera
                     watchdog, odom watchdog, or SIGINT
resume after       : person absent 2.0 s -> scanning restarts
```

---

## Live viewer — `run_view.sh`

Watch the scan and the detection at the same time. The viewer only
**subscribes** — it never publishes and cannot move the robot, so it is safe to
run alongside `base_scanner` or `person_scanner`.

The viewer also comes up **automatically with every `base_scanner` run** —
`base_scanner.launch.py` starts it unless you pass `gui:=false`. If there is no
X display it prints to the terminal instead of failing, so a missing noVNC can
never take the scan down. `run_view.sh` is for running the viewer on its own.

```bash
./run_view.sh                        # GUI (default)
./run_view.sh --no-gui               # live status line in this terminal
./run_view.sh --input-topic /cam/x   # any live_view.py flag is passed through
```

**GUI mode** draws on the Xvfb display `:99` that the already-running
`novnc-server` container provides, so you view it in a browser:

> **http://192.168.6.2:8090**

The window shows the ZED image with person boxes plus a HUD carrying the two
things you cannot otherwise see together — how far the base has turned
(`/odom`) and how close the detector is to its 3-frame confirmation:

| Element | Meaning |
|---|---|
| Banner | green `SCANNING`, amber `PERSON SEEN streak n/3`, red `PERSON CONFIRMED -- BASE STOPPED` |
| Heading gauge | `-90 … +90` with the `±80` turnaround marks; yellow dot is the current heading |
| Status line | `odom OK` / `NO ODOM`, YOLO FPS, image encoding, confidence threshold |

The container name is fixed to `yolo_view`; the script removes any existing one
first, so re-running it always restarts cleanly. GUI mode runs detached and
prints the URL; `--no-gui` runs in the foreground (Ctrl-C to stop) and leaves no
container behind.

```bash
docker rm -f yolo_view      # stop the GUI viewer
docker logs -f yolo_view    # follow its output
```

The model takes ~20 s to load before the first frame is drawn — the script
waits for that and only then prints the address.

---

## Operational cautions

### Do NOT leave Dynamixel Wizard 2 connected while `ros2_control` is running

`ros2_control_node` holds **three** serial ports at once:

| Port | Hardware component | dxl IDs |
|---|---|---|
| `/dev/ttyUSB0` | `ffw_sg2_base` | 102, 104, 106 (wheel drive) |
| `/dev/ttyUSB1` | `ffw_sg2_sensor` | — |
| `/dev/ttyUSB4` (`/dev/follower`) | `ffw_sg2_follower` | 1-8, 31-38, 61, 62, 81, 101/103/105 (arms, head, lift, wheel steer) |

If a second master (Wizard, a custom script, a second `ros2_control_node`)
opens one of these while the robot stack is live, the two talk over each other
and you get packet loss that surfaces as:

```
BulkRead Rx Fail [Dxl Size : N] [Error code : -3001]
FastBulkRead Tx Fail [Dxl Size : N] [Error code : -1001]
Communication Fail --> BULK_READ_FAIL
-> controller_manager deactivates the hardware component and its controllers
```

Once a component is deactivated its command interfaces vanish, so controllers
silently refuse to activate (`command interface 'left_wheel_drive/velocity' is
not available`). Recover with
`ros2 control set_hardware_component_state <component> active`.

**Before connecting Wizard, stop the robot stack. After using Wizard,
Disconnect before restarting the stack.**

### A Wizard scan of one port does not see the other ports

Scanning `/dev/ttyUSB4` returns 22 IDs and shows **no** 102/104/106. That is
correct and expected — the wheel drive motors are on `/dev/ttyUSB0`. Do not
read their absence as a fault.

### In-place base rotation needs BOTH buses

Steering (101/103/105) belongs to `ffw_sg2_follower`, drive (102/104/106) to
`ffw_sg2_base`. `swerve_drive_controller` cannot work unless **both** hardware
components are active. `base_scanner`'s preflight enforces this and refuses to
start otherwise.

### Only one bringup launch at a time

`ffw_sg2_follower_ai.launch.py` runs as an s6 service. Starting
`ffw_sg2_ai.launch.py` by hand alongside it duplicates the ZED container, both
RealSense nodes and the lidars; the two ZED instances then fight over one
camera and it fails with `CAMERA STREAM FAILED TO START` -> SIGSEGV. Check with:

```bash
docker exec ai_worker ps -eo pid,ppid,args | grep 'ros2 launch ffw_bringup'
```
