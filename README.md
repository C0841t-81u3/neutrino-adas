# QNX 8.0 Neutrino RTOS <-> Native Bevy 3D Autonomous Driving Simulator

A native 60 FPS **Bevy `0.15` + `bevy_egui`** 3D autonomous driving simulator wired to a **true multi-process BlackBerry QNX Neutrino 8.0 microkernel RTOS ADAS architecture** over a deterministic **IEEE 802.3 CRC-32 packed binary automotive wire protocol** (`192.168.122.62:9090`), featuring a **360° 180-ray Virtual LiDAR** and **on-QNX real-time Euclidean clustering + 2D constant-velocity Kalman multi-object tracker**, rendering **real extracted MetaDrive `.gltf` 3D models**, **ScenarioNet Waymo HD maps & tracks** (`--map waymo`), and a continuous **~10+ km procedural multi-lane city/highway network** (`--map mega10km`).

---

## System Architecture

```text
+---------------------------------------------------------------------------------------------------+
|               QNX 8.0 NEUTRINO MICROKERNEL MULTI-PROCESS ADAS OS (192.168.122.62:9090)            |
|                                                                                                   |
|  +---------------------------------------------------------------------------------------------+  |
|  | [1] adas_safety_supervisor (SCHED_FIFO prio 28 — Highest)     channel: /dev/name/local/adas/safety
|  |     - posix_spawn/waitpid process-tree supervision & <=250 ms heartbeat watchdog            |  |
|  |     - Independent NaN/bounds actuator vetting & kill -9 live hot-restart (<500 ms Fail-Stop)|  |
|  +------------------------------^------------------------------------^-------------------------+  |
|                                 | MsgSend(MSG_HEARTBEAT)             | MsgSend(MSG_SAFETY_VET_REQ)|
|  +------------------------------+-------------+   MsgSend   +--------+-------------------------+  |
|  | [4] adas_gateway (SCHED_FIFO prio 18)      +------------>+ [2] adas_perception (prio 22)   |  |
|  |     - TCP_NODELAY Binary ADSB/ADSR v2      |             |     /dev/name/local/adas/perception
|  |     - IEEE 802.3 CRC-32 verify + JSON f/b  |             |     - 180-ray LidarClusterer     |  |
|  |     - Pipeline timing -> qnx_proc_us       |             |     - 32-track KalmanObjectTracker|  |
|  +------------------------------+-------------+             |     - ForwardRadar & BSM Scan    |  |
|                                 |                           +-----------------+----------------+  |
|                                 | MsgSend(MSG_CONTROL_REQ)                    | tracked_obstacles |
|                                 v                                             v                   |
|  +---------------------------------------------------------------------------------------------+  |
|  | [3] adas_control (SCHED_FIFO prio 20)                  channel: /dev/name/local/adas/control |  |
|  |     - BehaviorPlanner, LateralController (Ackermann+Stanley), LongitudinalController (IDM+AEB)|
|  |     - JerkLimiter & SignalActuatorManager (CHILL / STANDARD / HURRY profiles)                |
|  +---------------------------------------------------------------------------------------------+  |
+---------------------------------------------------+-----------------------------------------------+
                                                    | TCP_NODELAY Packed Binary (ADSB 1376B / ADSR 148B + CRC-32)
+---------------------------------------------------v-----------------------------------------------+
|                     NATIVE BEVY 3D + BEVY_EGUI SIMULATOR (adas-3d-sim/)                           |
|  - VirtualLidar (lidar.rs): 180-ray 360° @ 2° analytical OBB raycaster (<0.01 ms, ±0.05 m noise) |
|  - SimConfig (config.rs): --perception lidar|gt, --map mega10km|waymo, --view 3d|2d, --profile    |
|  - MegaMapGenerator / ScenarioLoader: ~10+ km procedural loops & exported Waymo HD JSON maps      |
|  - Scene3dPlugin (scene_3d.rs): MetaDrive glTF models, batched LineList LiDAR overlay [L], ribbon |
|  - UiHudPlugin (ui_hud.rs): egui telemetry HUD (QNX RTT/IPC/CRC/Tracked count) & [M] A->B nav map |
|  - QnxTcpClient / TelemetryRecorder: p50/p95 RTT, 450 ms watchdog, JSON/CSV scorecard export     |
+---------------------------------------------------------------------------------------------------+
```

---

## Build & Usage

### 1. Build the 4-Process QNX 8.0 Safety Kernel (`qnx-adas-os/`)
```bash
source /home/aauel/qnx800/qnxsdp-env.sh
cd qnx-adas-os && make clean && make
```
Produces 4 memory-isolated QNX ELF binaries (`adas_safety_supervisor`, `adas_perception`, `adas_control`, `adas_gateway`) for both `x86_64` and `aarch64` (`qnx-adas-os/nto/{x86_64/o,aarch64/o-le}/`) with `0` compiler warnings (`-Wc,-Wall -Wc,-Wextra -Wc,-Werror`), plus on-QNX C++ LiDAR/Kalman verification via `/tmp/qnx_adas/adas_perception --self-test`.

### 2. Launch the Bevy 3D Simulator (`adas-3d-sim/`)
```bash
# Default: Pure-LiDAR + 3D Chase-Cam on continuous ~10+ km road network
./launch_qnx_autonomous_car.sh --view 3d --map mega10km --perception lidar

# Switch to Ground-Truth debug perception or ScenarioNet Waymo HD maps
./launch_qnx_autonomous_car.sh --map waymo --view 3d
./launch_qnx_autonomous_car.sh --perception gt --view 2d
```

### Offline ScenarioNet Importer (`adas-3d-sim/tools/export_scenarionet.py`)
Any Waymo, nuScenes, or nuPlan ScenarioNet `.pkl` dataset can be converted once offline into self-contained JSON files under `adas-3d-sim/assets/scenarios/`:
```bash
cd adas-3d-sim
python3 tools/export_scenarionet.py --input-dir /path/to/scenarionet_pkls --output-dir assets/scenarios
```

### CLI Flags
| Flag | Values / Default | Description |
| :--- | :--- | :--- |
| `--perception` | `lidar` \| `gt` (`lidar`) | 360° Virtual LiDAR + QNX Kalman tracking or debug ground-truth obstacles |
| `--map` | `mega10km` \| `waymo` (`mega10km`) | Procedural ~10+ km map or exported ScenarioNet Waymo HD scenes |
| `--view` | `3d` \| `2d` (`3d`) | Initial camera view (`[V]` toggles live between 3D and 2D) |
| `--seed` | integer (`1000`) | Deterministic road network or starting scenario index |
| `--traffic-density` | `0.0` – `0.5` (`0.20`) | Ambient IDM+MOBIL traffic density (`mega10km` mode) |
| `--qnx-host` | string (`192.168.122.62`) | QNX 8.0 target IP address |
| `--qnx-port` | integer (`9090`) | QNX 8.0 TCP gateway port |
| `--profile` | `chill` \| `standard` \| `hurry` (`standard`) | QNX FSD driving profile |
| `--noise` | flag | Enable seeded Gaussian LiDAR (`±0.05m`) / radar noise |
| `--wet` | flag | Start on wet low-friction asphalt (`mu=0.55` vs `0.95`) |
| `--scenarios-dir` | path (`assets/scenarios`) | Directory of exported ScenarioNet JSON scenes |
| `--report-prefix` | string (`qnx_rust_scorecard`) | Prefix for exported `.json` and `.csv` scorecards |

### Interactive Hotkeys (`3d` & `2d`)
- **`L`**: Toggle **360° Live LiDAR Scan Rays** overlay (cyan-green hits / red `< 15 m` hazard returns)
- **`V`**: Toggle live between **3D Chase-Cam** and **2D FSD Top-Down**
- **`M`**: Open / Close **Interactive Full-Screen Navigation Map** (click any road to set **Point B**, scroll zoom, drag pan, double-click / `ENTER` / **Drive Here** to route Point A -> B; also opens by clicking the sidebar minimap)
- **`C`**: Clear Point B arrival hold & resume continuous Free Cruise
- **`G`**: Generate next ~10+ km map seed (or advance to next Waymo clip)
- **`P`**: Cycle driving profile (`CHILL` -> `STANDARD` -> `HURRY`)
- **`T`**: Spawn slow/braking traffic jam + roadside safety cones ahead
- **`J`**: Spawn crossing jaywalker ahead
- **`W`**: Toggle road surface (`DRY mu=0.95` <-> `WET mu=0.55`)
- **`N`**: Toggle seeded Gaussian LiDAR/radar noise
- **`SPACE`**: Pause / Resume simulation
- **`R`**: Export JSON & CSV telemetry scorecard immediately
- **`ESC` / `Q`**: Close Interactive Map if open (`ESC`), or export scorecard and exit cleanly

---

## Verification Suite

Build release binary and run wire layout, CRC-32 corruption rejection, 180-ray LiDAR perf, Waymo HD, A* routing, and live QNX Pure-LiDAR closed-loop tests:
```bash
cd adas-3d-sim
cargo build --release && cargo test --release -- --nocapture
```

---

## Repository Structure

```text
helloworld/
├── qnx-adas-os/                        # QNX 8.0 Neutrino Multi-Process C++ ADAS Safety Kernel
│   ├── Makefile                        # Recursive QNX 8.0 build (4 isolated ELF binaries)
│   ├── common.mk                       # Shared QNX SDP flags (-Wall -Wextra -Werror)
│   ├── adas_safety_supervisor/         # SCHED_FIFO 28 supervisor sub-build & .use metadata
│   ├── adas_perception/                # SCHED_FIFO 22 perception sub-build & .use metadata
│   ├── adas_control/                   # SCHED_FIFO 20 control sub-build & .use metadata
│   ├── adas_gateway/                   # SCHED_FIFO 18 TCP gateway sub-build & .use metadata
│   ├── include/                        # Headers (adas/, ipc/QnxIpcMessages + BinaryProtocol, perception/)
│   ├── src/
│   │   ├── apps/                       # Process entrypoints (adas_{safety_supervisor,perception,control,gateway}_main.cpp)
│   │   ├── perception/                 # On-QNX LidarClusterer, KalmanObjectTracker, PerceptionSelfTest
│   │   └── *.cpp                       # QNX TCP gateway, planners, controllers, ForwardRadar, BSM
│   └── nto/                            # Compiled QNX binaries (x86_64/o & aarch64/o-le)
├── adas-3d-sim/                        # Native Bevy 3D Autonomous Driving Simulator
│   ├── Cargo.toml                      # Native Bevy 3D simulator crate configuration
│   ├── Cargo.lock                      # Locked Rust dependency graph
│   ├── assets/
│   │   ├── models/                     # Extracted MetaDrive glTF models (ferra, 130, lada, truck, pedestrian, bicycle, cone, lights)
│   │   ├── textures/                   # Asphalt, grass, and sidewalk surface textures
│   │   └── scenarios/                  # Self-contained exported Waymo ScenarioNet JSON scenes
│   ├── tools/
│   │   └── export_scenarionet.py       # Offline ScenarioNet (.pkl) -> JSON map/track/light exporter
│   └── rust_sim/
│       ├── src/
│       │   ├── lib.rs                  # Crate module exports
│       │   ├── main.rs                 # Bevy App entrypoint & CLI parsing
│       │   ├── config.rs               # CLI parser (--perception, --map, --view, --profile, --wet)
│       │   ├── lidar.rs                # 180-ray 360° analytical OBB VirtualLidar
│       │   ├── protocol.rs             # Packed ADSB/ADSR binary protocol & IEEE 802.3 CRC-32
│       │   ├── coordinate_mapper.rs    # Frame projections, BSM zones & RNG
│       │   ├── road_network.rs         # ~10+ km MegaMapGenerator, Waymo HD builder, Frenet & A*
│       │   ├── scenario_loader.rs      # ScenarioNet JSON loader & track interpolator
│       │   ├── physics.rs              # Dynamic bicycle model (80 ms lag, DRY/WET)
│       │   ├── traffic.rs              # Signals, IDM+MOBIL traffic, Waymo replay & cones
│       │   ├── perception.rs           # V2I stop-line & Ground-Truth scanner
│       │   ├── qnx_client.rs           # TCP_NODELAY binary client, p50/p95 RTT & watchdog
│       │   ├── recorder.rs             # Telemetry stats & JSON/CSV export
│       │   ├── simulation.rs           # Headless-testable closed-loop SimWorld
│       │   ├── map_overlay.rs          # Interactive map viewport projection & A* preview math
│       │   ├── render_setup.rs         # Bevy Core i3/Intel HD setup (Msaa::Off, no shadows, fog)
│       │   ├── scene_3d.rs             # Real glTF actors, batched LineList LiDAR overlay, ribbon & cams
│       │   └── ui_hud.rs               # bevy_egui HUD (Perception toggle, Tracked count) & [M] map UI
│       └── tests/
│           └── integration_tests.rs    # Binary protocol, LiDAR perf, Waymo, MegaMap & live QNX tests
├── launch_qnx_autonomous_car.sh        # 4-process QNX VM deploy + Bevy 3D unified launcher
├── .gitignore
├── LICENSE
└── README.md
```
