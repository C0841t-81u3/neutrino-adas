# Neutrino ADAS — QNX 8.0 Neutrino RTOS Autonomous Vehicle OS & Native Rust 3D Simulator

[![QNX Neutrino 8.0](https://img.shields.io/badge/RTOS-QNX%20Neutrino%208.0-00A0DF?style=flat-square)](qnx-adas-os/)
[![C++](https://img.shields.io/badge/Kernel%20OS-C%2B%2B-00599C?style=flat-square)](qnx-adas-os/)
[![Rust](https://img.shields.io/badge/Simulator-Rust-DEA584?style=flat-square)](adas-3d-sim/)
[![Bevy 3D](https://img.shields.io/badge/Engine-Bevy%200.15%20%2B%20egui-232326?style=flat-square)](adas-3d-sim/Cargo.toml)
[![Arch](https://img.shields.io/badge/Targets-x86__64%20%7C%20aarch64-4C566A?style=flat-square)](qnx-adas-os/common.mk)
[![License: MIT](https://img.shields.io/badge/License-MIT-2EA44F?style=flat-square)](LICENSE)

A deterministic autonomous driving stack split across a **4-process BlackBerry QNX Neutrino 8.0 microkernel RTOS** (`SCHED_FIFO` real-time scheduling, `MsgSend`/`MsgReceive`/`MsgReply` IPC, and live `kill -9` supervisor recovery) and a **native Rust / Bevy `0.15` 3D simulator** (`TCP_NODELAY` CRC-32 binary framing, 360° 180-ray LiDAR, ScenarioNet Waymo HD maps, and a ~10+ km procedural network). Engineered to run closed-loop at **50–60 FPS on an Intel Core i3-6100U + Intel HD Graphics 520** host alongside a live QNX 8.0 QEMU-KVM target.

![Neutrino ADAS Live QNX 8.0 + 360° LiDAR Demo](adas-3d-sim/assets/demo.gif)

---

## System Architecture

```text
+----------------------------------------------------------------------------------------------------------+
|                    QNX 8.0 NEUTRINO MICROKERNEL MULTI-PROCESS ADAS OS (192.168.122.62:9090)              |
|                                                                                                          |
|  +----------------------------------------------------------------------------------------------------+  |
|  | [1] adas_safety_supervisor (SCHED_FIFO prio 28)       channel: /dev/name/local/adas/safety         |  |
|  |     - posix_spawn/waitpid process-tree supervision, 10 ms timer pulse & <=230 ms heartbeat timeout |  |
|  |     - Independent NaN/bounds/AEB/BSM vetting & live kill -9 hot-restart (180 ms Safe Fail-Stop)    |  |
|  +--------------------------------^------------------------------------------^------------------------+  |
|                                   | MsgSend(MSG_HEARTBEAT, 50 ms)            | MsgSend(MSG_SAFETY_VET_REQ)
|  +--------------------------------+---------------+   MsgSend    +-----------+------------------------+  |
|  | [4] adas_gateway (SCHED_FIFO prio 18)          +------------->+ [2] adas_perception (prio 22)      |  |
|  |     - TCP_NODELAY Binary ADSB (1376 B) /       |              |     /dev/name/local/adas/perception|  |
|  |       ADSR (148 B) v2 + JSON fallback          |              |     - 180-ray LidarClusterer       |  |
|  |     - IEEE 802.3 CRC-32 verify + resync        |              |     - 32-track KalmanObjectTracker |  |
|  |     - 3-hop IPC timing -> qnx_proc_us          |              |     - ForwardRadar & BSM Scan      |  |
|  +--------------------------------+---------------+              +------------------+-----------------+  |
|                                   |                                                 |                    |
|                                   | MsgSend(MSG_CONTROL_REQ)                        | tracked_obstacles  |
|                                   v                                                 v                    |
|  +----------------------------------------------------------------------------------------------------+  |
|  | [3] adas_control (SCHED_FIFO prio 20)                 channel: /dev/name/local/adas/control        |  |
|  |     - BehaviorPlanner (pre-turn lane selection, overtake, +/-0.35 m nudge, cornering cap)          |  |
|  |     - LateralController (Ackermann FF + Stanley + damping + 3.2 s quintic S-curve lane change)     |  |
|  |     - LongitudinalController (IDM ACC + parabolic stop-bar + AEB) & JerkLimiter (1-frame AEB bypass)|  |
|  +----------------------------------------------------------------------------------------------------+  |
+-----------------------------------------------------+----------------------------------------------------+
                                                      |
            TCP_NODELAY Packed Binary (ADSB 1,376 B -> / <- ADSR 148 B) + IEEE 802.3 CRC-32
                                                      |
+-----------------------------------------------------v----------------------------------------------------+
|                          NATIVE RUST BEVY 3D SIMULATOR (adas-3d-sim/)                                    |
|  - VirtualLidar (lidar.rs): 180-ray 360 deg @ 2 deg analytical OBB slab raycaster (0.0025 ms/frame)      |
|  - RoadNetwork (road_network.rs): >=10.5 km Grand Tour procedural network & Waymo ScenarioNet HD loader  |
|  - VehiclePhysics (physics.rs): dynamic bicycle model (L=2.75 m, 80 ms steer lag, DRY 0.95 / WET 0.55)   |
|  - Scene3dPlugin (scene_3d.rs): MetaDrive .gltf actors, 228 m chunk culling, 1-draw-call LineList LiDAR |
|  - UiHudPlugin (ui_hud.rs): egui telemetry sidebar & [M] interactive Point A -> Point B A* nav map       |
|  - QnxTcpClient / TelemetryRecorder: p50/p95 RTT, 450 ms watchdog, JSON/CSV scorecard export             |
+----------------------------------------------------------------------------------------------------------+
```

---

## Key Engineering Highlights

### 1. Microkernel Fault Isolation & Live `kill -9` Recovery
- **Memory-Isolated Process Tree:** [`adas_safety_supervisor`](qnx-adas-os/src/apps/adas_safety_supervisor_main.cpp) (`SCHED_FIFO` 28) spawns [`adas_perception`](qnx-adas-os/src/apps/adas_perception_main.cpp) (`22`), [`adas_control`](qnx-adas-os/src/apps/adas_control_main.cpp) (`20`), and [`adas_gateway`](qnx-adas-os/src/apps/adas_gateway_main.cpp) (`18`) via `posix_spawn` with explicit scheduler policies and fixed-priority QNX channels (`_NTO_CHF_FIXED_PRIORITY | _NTO_CHF_DISCONNECT | _NTO_CHF_UNBLOCK`).
- **Deterministic Crash Detection & Hot-Restart:** A `sigwaitinfo` monitor thread forwards `SIGCHLD` pulses (`PULSE_CHILD_EXIT`) alongside a `10 ms` `CLOCK_MONOTONIC` timer (`PULSE_WATCHDOG_TICK`) and `50 ms` child heartbeats (`MSG_HEARTBEAT`, `230 ms` timeout). Killing `adas_control` with `kill -9` trips Safe Fail-Stop (`AEB_EMERGENCY`, `brake=1.0`, `FAULT_SUPERVISOR_PROC`) on the very next frame (`+1.5 ms`), latches Safe Stop for `180 ms` (`RECOVERY_HOLD_NS`), reaps and hot-respawns the crashed binary, and resumes `CRUISING` in **`187.7 ms`** without dropping the TCP link or restarting sibling processes.
- **Independent Final Vetting:** Every actuator command passes through `MSG_SAFETY_VET_REQ` in `adas_safety_supervisor`, which clamps NaNs/bounds, forbids simultaneous `throttle > 0 && brake > 0.05`, and independently enforces AEB and BSM lane-change steering locks.

### 2. Zero-Allocation Real-Time Perception & Control
- **On-QNX 180-Ray Clustering + 32-Track Kalman Filter:** [`LidarClusterer`](qnx-adas-os/src/perception/LidarClusterer.cpp) precomputes 180 `cos`/`sin` LUT entries, scans from a circular seam break so vehicles dead-ahead (`0°`) never split across array wrap-around, clusters adjacent returns with adaptive range-scaled thresholds (`max(1.20 m, r * 0.038)`), and classifies Cars, Trucks, and VRUs. [`KalmanObjectTracker`](qnx-adas-os/src/perception/KalmanObjectTracker.cpp) maintains 32 stack/pool slots of decoupled `(x, vx)` / `(z, vz)` constant-velocity filters with `2.50 m` nearest-neighbor gating, M-of-N (`4/4`) single-ray long-range (`>= 24 m`) tracking, 4-frame occlusion coasting, and static cone vs. crossing pedestrian velocity discrimination.
- **Path Tracking, Longitudinal Control & Safety Interlocks:** [`LateralController`](qnx-adas-os/src/LateralController.cpp) combines Ackermann curvature feedforward ($\arctan(L \cdot \kappa_{\text{preview}})$), Stanley heading + cross-track error feedback, filtered $\dot{e}_{\text{lat}}$ damping, and 3.2 s quintic minimum-jerk S-curve lane changes. [`LongitudinalController`](qnx-adas-os/src/LongitudinalController.cpp) pairs Intelligent Driver Model (IDM) ACC (`60 m` range) with a `1.75 m/s²` parabolic stop-bar approach (`1.5 m` target bumper gap) and hysteresis-latched AEB. [`JerkLimiter`](qnx-adas-os/src/JerkLimiter.cpp) smooths acceleration and steering rate with a **1-frame hard bypass** on `DriveMode::AEB_EMERGENCY`, while [`BlindSpotMonitor`](qnx-adas-os/src/BlindSpotMonitor.cpp) enforces `-12.0 m .. +4.0 m` longitudinal / `1.3 m .. 4.8 m` curved-corridor lateral lane-change locks.

### 3. Deterministic Binary Protocol & IEEE 802.3 CRC-32
- **Compile-Time C++ ↔ Rust Layout Parity:** Both [`BinaryProtocol.hpp`](qnx-adas-os/include/ipc/BinaryProtocol.hpp) (`#pragma pack(push, 1)`) and [`protocol.rs`](adas-3d-sim/rust_sim/src/protocol.rs) (`#[repr(C, packed)]`) enforce identical little-endian wire sizes and offsets at compile time (`BinaryObstacle` = `29 B`, `TelemetryFrame` `"ADSB"` v2 = `1,376 B` with `crc32` at offset `1372`, `ActuatorFrame` `"ADSR"` v2 = `148 B` with `crc32` at offset `144`).
- **Corruption Rejection & Stream Resync:** Both endpoints validate IEEE 802.3 CRC-32 (`0xEDB88320`) on every packet. Single-bit flips return `FAULT_CRC_SINGLE` (`brake = 1.0`), consecutive mismatches escalate to `FAULT_CRC_CONSECUTIVE` (clearing `ACT_FLAG_WATCHDOG_OK`), corrupted headers trigger byte-level stream resynchronization (`findNextSyncOffset`), and valid frames recover immediately on the same `TCP_NODELAY` socket.

### 4. Low-Spec Performance Engineering (Core i3 + Intel HD 520)
- Designed and verified on an **Intel Core i3-6100U (2.30 GHz) + Intel HD Graphics 520** host running the QEMU-KVM QNX 8.0 VM simultaneously:
  - **Render Budget:** `Msaa::Off`, `shadows_enabled: false`, `PresentMode::AutoVsync`, `155–222 m` linear fog, `180 m` road chunks culled outside `228 m`, and a single-mesh batched `LineList` LiDAR overlay (`1` draw call).
  - **Compute Budget:** Pre-allocated reusable QNX IPC structs on the gateway hot loop, analytical ego-frame OBB slab LiDAR raycasting (`0.0025 ms/frame`), and `0.1350 ms/tick` pure-Rust 60 Hz world stepping.

---

## Empirical Benchmarks & Verification

All metrics below were measured directly on **Intel Core i3-6100U (2.30 GHz) + Intel HD Graphics 520** against the live QNX 8.0 x86_64 QEMU-KVM target (`192.168.122.62:9090`):

| Metric / Verification Suite | Measured Result | Scope & Reference |
| :--- | :--- | :--- |
| **QNX Internal 3-Hop `MsgSend` IPC (`qnx_proc_us`)** | **`80 µs` p50 / `161 µs` p95** (min `21 µs`, max `659 µs`) | 280 steady-state binary frames (`gateway -> perception -> control -> safety`); max `2,552 µs` across 600-frame suite |
| **Live QNX Binary Wire RTT (`ADSB` ↔ `ADSR`)** | **`712 µs` p50 / `2,363 µs` p95** (`610 µs` p50 in cruise) | 600-frame `test_qnx_binary_roundtrip_and_crc_corruption_rejection` & 2,400-tick cruise (`0` CRC errors) |
| **Live `kill -9` (`adas_control`) Recovery** | **Fail-Stop `+1.5 ms` / Recovered `+187.7 ms`** | `SIGKILL` injected mid-stream; `brake=1.0`, `180 ms` hold latch, `posix_spawn` respawn (`pid 692247 -> 761884`) |
| **180-Ray 360° `VirtualLidar` Raycast** | **`0.0025 ms/frame`** (`2.5 µs`, `400` total hits) | 200-frame dense traffic (`density=0.30`), `< 0.25 ms` budget |
| **Pure-Rust 60 Hz Simulation Step** | **`0.1350 ms/tick`** | 1,000-tick benchmark (`< 0.50 ms` budget) |
| **RMS Lane-Centering Error (`mega10km`)** | **`0.0000 m`** cruise / **`0.0017 m`** S-Arch (`max 0.0107 m`) | 2,400-tick cruise (`424.2 m`), 1,200-tick Pure-LiDAR (`243.7 m`), 3,000-tick S-Arch (`690.7 m`) |
| **RMS Lane-Centering Error (`waymo` live)** | **`0.0938 m`** (`< 0.15 m` target) | 720 ticks across clip `2a1e44d405a6833f` → `8a346109094cd5aa` (`1` rollover, `104.8 m`) |
| **Safety Score (Collisions / False AEB / WD Trips)** | **`0` / `0` / `0`** | Across all Mega-10km, Pure-LiDAR (`density=0.45`), ACC, Jaywalker AEB, Red-Light (`1.36 m` gap), & Waymo runs |
| **Rendering Target Profile (Core i3 + HD 520)** | **`50–60 FPS` `AutoVsync` design** | `Msaa::Off`, no shadows, `228 m` chunk culling, `0.1350 ms` CPU sim step leaving `>15 ms` frame budget |
| **Automated Test Suites** | **QNX: 4/4 ELF (0 warn) + PASS / Rust: 17/17 PASS** | `make clean && make` (`x86_64` + `aarch64`), `adas_perception --self-test` (`max_vel_err=0.356 m/s`), `cargo test --release` (`1` unit + `16` integration) |

---

## Quickstart & Build Guide

### 1. Build All 4 QNX 8.0 RTOS Binaries (`qnx-adas-os/`)
Requires QNX Software Development Platform 8.0 (`qnxsdp-env.sh`):
```bash
source /home/aauel/qnx800/qnxsdp-env.sh
cd qnx-adas-os && make clean && make
```
Stages 4 memory-isolated ELFs (`adas_safety_supervisor`, `adas_perception`, `adas_control`, `adas_gateway`) for both `x86_64` (`qnx-adas-os/nto/x86_64/o/`) and `aarch64` (`qnx-adas-os/nto/aarch64/o-le/`) with zero warnings under `-Wc,-Wall -Wc,-Wextra -Wc,-Werror`.

Run the on-QNX C++ LiDAR clustering & Kalman tracker verification directly on target:
```bash
ssh qnxuser@192.168.122.62 "/tmp/qnx_adas/adas_perception --self-test"
```

### 2. Build & Test the Native Rust 3D Simulator (`adas-3d-sim/`)
```bash
cd adas-3d-sim
cargo build --release
cargo test --release -- --nocapture
```
> **Note:** 12 tests (`1` unit + `11` integration) run completely offline; the `5` `test_qnx_*` end-to-end tests require the QNX 8.0 ADAS OS running at `192.168.122.62:9090`. To run offline tests only: `cargo test --release -- --skip test_qnx_`.

### 3. Launch the Full QNX 8.0 + Bevy 3D System
[`launch_qnx_autonomous_car.sh`](launch_qnx_autonomous_car.sh) boots the QNX 8.0 QEMU-KVM VM if offline, deploys all 4 QNX binaries to `/tmp/qnx_adas/`, starts `adas_safety_supervisor --port 9090`, builds `qnx_rust_sim` if stale, and launches the simulator:
```bash
# Default: Pure-LiDAR + 3D Chase-Cam on continuous ~10+ km procedural network
./launch_qnx_autonomous_car.sh --map mega10km --view 3d

# Exported ScenarioNet Waymo HD scenes & dynamic track replay
./launch_qnx_autonomous_car.sh --map waymo --view 3d

# Debug ground-truth perception in 2D FSD top-down mode with wet asphalt & sensor noise
./launch_qnx_autonomous_car.sh --perception gt --view 2d --wet --noise
```

#### Simulator CLI Flags
| Flag | Values / Default | Description |
| :--- | :--- | :--- |
| `--map` | `mega10km` \| `waymo` (`mega10km`) | Continuous ~10+ km procedural network or exported ScenarioNet Waymo HD scenes |
| `--view` | `3d` \| `2d` (`3d`) | Initial camera view (`[V]` toggles live between 3D and 2D) |
| `--seed` | integer (`1000`) | Deterministic procedural map seed or starting Waymo clip index |
| `--traffic-density` | `0.0`–`0.5` (`0.20`) | Ambient IDM+MOBIL traffic density (`mega10km` mode) |
| `--qnx-host` | string (`192.168.122.62`) | QNX 8.0 target IP or hostname |
| `--qnx-port` | integer (`9090`) | QNX 8.0 `adas_gateway` TCP port |
| `--profile` | `chill` \| `standard` \| `hurry` (`standard`) | FSD longitudinal/lateral aggressiveness profile |
| `--perception` | `lidar` \| `gt` (`lidar`) | Pure 360° 180-ray Virtual LiDAR + QNX Kalman or ground-truth obstacle feed |
| `--noise` | flag | Enable seeded Gaussian LiDAR (`±0.05 m`) / radar noise & LOS occlusion |
| `--wet` | flag | Start on low-friction wet asphalt (`mu=0.55` vs `0.95`) |
| `--scenarios-dir` | path (`assets/scenarios`) | Directory containing exported ScenarioNet JSON scenes |
| `--report-prefix` | string (`qnx_rust_scorecard`) | Filename prefix for exported `.json` and `.csv` scorecards |
| `-h`, `--help` | flag | Print CLI help and exit |

#### Offline ScenarioNet Converter (`adas-3d-sim/tools/export_scenarionet.py`)
Convert Waymo, nuScenes, or nuPlan ScenarioNet `.pkl` datasets into self-contained JSON files (zero Python required at runtime):
```bash
cd adas-3d-sim
python3 tools/export_scenarionet.py --input-dir /path/to/scenarionet_pkls --output-dir assets/scenarios
```

### 4. Live `kill -9` QNX Crash-Recovery Demonstration
While the simulator is driving live against QNX 8.0, kill `adas_control` (or `adas_perception`) inside the QNX target and inspect `pidin` before and after:
```bash
# 1. Inspect running SCHED_FIFO processes (28f, 22f, 20f, 18f)
ssh qnxuser@192.168.122.62 "pidin -F '%a %b %p %H %n' | grep -E 'pid|adas_'"

# 2. Inject hard SIGKILL into adas_control mid-drive
ssh qnxuser@192.168.122.62 'kill -9 $(pidin -F "%a %40n" | awk "/adas_control/{print \$1}" | head -n1)'

# 3. Observe Safe Fail-Stop in HUD -> 180 ms latch -> respawned adas_control with new PID
ssh qnxuser@192.168.122.62 "pidin -F '%a %b %p %H %n' | grep -E 'pid|adas_'"
ssh qnxuser@192.168.122.62 "tail -n 10 /tmp/qnx_adas/supervisor.log"
```

---

## Interactive Controls & Hotkeys

| Hotkey | Action |
| :--- | :--- |
| **`V`** | Toggle live between **3D Chase-Cam** and **2D FSD Top-Down** |
| **`M`** | Open / close **Full-Screen Interactive Point A → Point B Navigation Map** (click road to snap/preview Point B, scroll zoom, drag pan, `ENTER` / double-click / **DRIVE HERE** to commit A* route; also opens via sidebar minimap click) |
| **`C`** | Clear Point B arrival hold / active route & resume continuous **Free Cruise** |
| **`G`** | Generate next deterministic ~10+ km map seed (or cycle to next Waymo clip) |
| **`P`** | Cycle FSD driving profile (`CHILL` → `STANDARD` → `HURRY`) |
| **`L`** | Toggle **360° Live LiDAR Scan Rays** overlay (`cyan-green` returns / `red` `< 15 m` close hazards) |
| **`T`** | Spawn slow/braking traffic jam + roadside safety cones ahead |
| **`J`** | Spawn crossing jaywalker ahead (triggers AEB emergency braking test) |
| **`W`** | Toggle asphalt friction (`DRY mu=0.95` ↔ `WET mu=0.55`) |
| **`N`** | Toggle seeded Gaussian LiDAR/radar noise (`±0.05 m`) |
| **`SPACE`** | Pause / Resume simulation |
| **`R`** | Export JSON & CSV telemetry scorecard immediately (`<report-prefix>.{json,csv}`) |
| **`Q` / `ESC`** | `ESC` closes the Interactive Map if open; otherwise `Q` / `ESC` exports scorecard and exits cleanly |

---

## Repository Structure

```text
.
├── qnx-adas-os/                            # QNX 8.0 Neutrino 4-process C++ RTOS safety kernel
│   ├── Makefile                            # Recursive multi-target QNX build (4 ELFs)
│   ├── common.mk                           # Shared SDP flags (-Wc,-Wall -Wc,-Wextra -Wc,-Werror)
│   ├── adas_safety_supervisor/             # SCHED_FIFO 28 supervisor sub-build & .use metadata
│   ├── adas_perception/                    # SCHED_FIFO 22 perception sub-build & .use metadata
│   ├── adas_control/                       # SCHED_FIFO 20 control sub-build & .use metadata
│   ├── adas_gateway/                       # SCHED_FIFO 18 TCP gateway sub-build & .use metadata
│   ├── include/
│   │   ├── adas/                           # Domain types, planners, controllers, ForwardRadar, BSM
│   │   ├── ipc/                            # BinaryProtocol.hpp, QnxIpcMessages.hpp, QnxIpcCommon.hpp, QnxTcpServer.hpp
│   │   ├── perception/                     # LidarClusterer.hpp, KalmanObjectTracker.hpp, PerceptionSelfTest.hpp
│   │   └── sim/                            # ConsoleSelfTest.hpp
│   ├── src/
│   │   ├── apps/                           # 4 process entrypoints (adas_*_main.cpp)
│   │   ├── perception/                     # On-QNX clustering, Kalman tracking, and --self-test
│   │   └── *.cpp                           # QnxTcpServer, controllers, planners, ForwardRadar, BSM, JerkLimiter
│   └── nto/                                # Staged QNX binaries (x86_64/o & aarch64/o-le)
├── adas-3d-sim/                            # Native Rust + Bevy 0.15 3D ADAS simulator
│   ├── README.md                           # Standalone simulator documentation (for asterisk mirror)
│   ├── Cargo.toml                          # Crate manifest (qnx_rust_sim)
│   ├── Cargo.lock                          # Locked dependency graph
│   ├── assets/
│   │   ├── demo.gif                        # Live QNX 8.0 + 360° LiDAR 3D/2D/Nav demo capture
│   │   ├── models/                         # MetaDrive .gltf vehicles, pedestrian, bicycle, cone, lights
│   │   ├── textures/                       # Asphalt, grass, and sidewalk textures
│   │   └── scenarios/                      # Exported Waymo ScenarioNet JSON clips
│   ├── tools/
│   │   └── export_scenarionet.py           # Offline ScenarioNet .pkl -> JSON converter
│   └── rust_sim/
│       ├── src/                            # Bevy app, VirtualLidar, protocol, physics, MegaMap, Waymo, HUD
│       └── tests/integration_tests.rs      # Offline unit/perf/rendering + live QNX E2E test suite
├── launch_qnx_autonomous_car.sh            # Unified QNX VM boot + 4-ELF deploy + Bevy 3D launcher
├── .gitignore
├── LICENSE
└── README.md
```

### Git Branch & Standalone Mirror Layout
- `main`: Full unified workspace (`qnx-adas-os/` + `adas-3d-sim/` + launcher).
- `qnx-adas-os`: Subtree branch tracking `qnx-adas-os/` independently.
- `adas-3d-sim`: Subtree branch tracking `adas-3d-sim/` independently, mirrored as a standalone repository at [`C0841t-8lu3/asterisk`](https://github.com/C0841t-8lu3/asterisk).

---

## Acknowledgements & License

- **BlackBerry QNX Neutrino 8.0** — Microkernel RTOS, `SCHED_FIFO` real-time scheduler, QNX SDP 8.0 toolchain, and native `MsgSend`/`MsgReceive`/`MsgReply` IPC.
- **Bevy Engine (`0.15`) & `bevy_egui` (`0.33`)** — Data-oriented Rust ECS renderer and immediate-mode HUD/map UI.
- **MetaDrive & ScenarioNet** — Open-source `.gltf` 3D vehicle/VRU/signal assets (retaining individual CC-BY-4.0 `license.txt` attributions under `adas-3d-sim/assets/models/`) and the ScenarioNet Waymo scenario schema.

Licensed under the [MIT License](LICENSE).
