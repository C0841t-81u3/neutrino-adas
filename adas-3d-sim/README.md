# Asterisk (`adas-3d-sim`) — Native Rust & Bevy 3D Autonomous Driving Simulator

[![Rust](https://img.shields.io/badge/Language-Rust-DEA584?style=flat-square)](Cargo.toml)
[![Bevy 0.15](https://img.shields.io/badge/Engine-Bevy%200.15-232326?style=flat-square)](Cargo.toml)
[![bevy_egui 0.33](https://img.shields.io/badge/UI-bevy__egui%200.33-38BDF8?style=flat-square)](Cargo.toml)
[![Protocol](https://img.shields.io/badge/Wire-ADSB%2FADSR%20CRC--32-00A0DF?style=flat-square)](rust_sim/src/protocol.rs)
[![Maps](https://img.shields.io/badge/Maps-Mega10km%20%7C%20Waymo%20HD-10B981?style=flat-square)](rust_sim/src/road_network.rs)
[![License: MIT](https://img.shields.io/badge/License-MIT-2EA44F?style=flat-square)](https://github.com/C0841t-8lu3/neutrino-adas/blob/main/LICENSE)

A native **Rust + Bevy `0.15` + `bevy_egui`** closed-loop 3D autonomous driving simulator engineered to maintain **50–60 FPS on integrated graphics (Intel Core i3-6100U + Intel HD Graphics 520)**. Built as the real-time visualization, vehicle dynamics, sensor, and ScenarioNet environment client for the **4-process QNX Neutrino 8.0 RTOS safety kernel** in [`C0841t-8lu3/neutrino-adas`](https://github.com/C0841t-8lu3/neutrino-adas).

![Asterisk Live QNX 8.0 + 360° LiDAR Demo](assets/demo.gif)

---

## Core Capabilities

- **Low-Spec Integrated-GPU Rendering (`render_setup.rs`, `scene_3d.rs`):**
  - `PresentMode::AutoVsync`, `Msaa::Off`, `shadows_enabled: false`, `155–222 m` linear distance fog, `180 m` road chunks visibility-culled beyond `228 m`, and a single-draw-call batched `LineList` LiDAR scan overlay (`[L]`).
  - Real extracted MetaDrive `.gltf` actors: ego `ferra` chassis + 4 steering/rolling tires, `130` sedans, `lada` SUVs, `truck` heavy vehicles, animated-pose `pedestrian`, `bicycle`, `traffic_cone`, and `red`/`yellow`/`green` traffic lights.
- **360° 180-Ray Virtual LiDAR (`lidar.rs`):**
  - Analytical ego-frame oriented-bounding-box (OBB) slab raycaster at `2°` angular spacing (`85 m` max visual range, `65.534 m` millimeter wire range with `0xFFFF` no-return).
  - Measured **`0.0025 ms/frame`** (`2.5 µs`) in dense traffic (`density=0.30`), with optional seeded Gaussian noise (`±0.05 m`, `[N]` / `--noise`).
- **Dual Map & Traffic Backends (`road_network.rs`, `scenario_loader.rs`, `traffic.rs`):**
  - **`--map mega10km`:** Deterministic G1-tangent-continuous 3-lane-per-direction network (`>= 10.5 km` Grand Tour, ~15 km corridors on a 4×3 480 m grid) with signalized 4-way intersections, 2 deterministic roundabouts, 4 sweeping perimeter S-arches, zebra crosswalks, and ambient IDM+MOBIL traffic + jaywalkers.
  - **`--map waymo`:** Zero-Python runtime loader for exported ScenarioNet Waymo HD scenes ([`assets/scenarios/`](assets/scenarios/)) with lane centerlines, road markings, crosswalks, dynamic signal timelines, and interpolated multi-agent replay. Includes [`tools/export_scenarionet.py`](tools/export_scenarionet.py) for offline `.pkl` → JSON conversion.
- **Interactive `[M]` Point A → Point B Navigation & HUD (`ui_hud.rs`, `map_overlay.rs`):**
  - Full-screen zoomable/pannable map overlay: click any road to snap and preview the A* shortest path (`Point A -> Point B`), press `ENTER` or double-click to commit mid-drive, arrive with automatic destination hold, and press `[C]` to resume continuous Free Cruise.
  - Live `bevy_egui` sidebar displaying speed, drive mode, lane centering error (`cm` & RMS), QNX `p50`/`p95` RTT, QNX internal IPC `qnx_proc_us`, CRC-32 error counters, tracked object count, and a clickable minimap.
- **Dynamic Bicycle Vehicle Physics (`physics.rs`):**
  - Wheelbase `L = 2.75 m`, `80 ms` first-order steering actuator lag (`2.4 rad/s` mechanical rate cap), midpoint pose integration, aerodynamic/rolling drag, and live `DRY (mu=0.95)` ↔ `WET (mu=0.55)` traction switching (`[W]`).

---

## Binary Wire Protocol (`protocol.rs` & `qnx_client.rs`)

The simulator communicates over persistent `TCP_NODELAY` (default `192.168.122.62:9090`) using packed little-endian C-ABI frames (`#[repr(C, packed)]`, `align = 1`) protected by IEEE 802.3 CRC-32 (`0xEDB88320`) and a `450 ms` client-side watchdog Fail-Stop:

| Frame | Magic | Version | Size | CRC-32 Offset | Payload Highlights |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `TelemetryFrame` (Sim → ADAS) | `0x41445342` (`"ADSB"`) | `2` | **1,376 B** | `1372` | Ego pose/speed/heading/steer, Frenet route & preview curvatures, lane/turn hints, up to `32` × `29 B` `BinaryObstacle`, `180` × `u16` `lidar_ranges_mm` |
| `ActuatorFrame` (ADAS → Sim) | `0x41445352` (`"ADSR"`) | `2` | **148 B** | `144` | `throttle`, `brake`, `steer_cmd`, `lateral_nudge`, `drive_mode`, `active_fault_code`, `qnx_proc_us`, `tracked_objects`, signal/BSM/watchdog flags, `96 B` `status_msg` |

> **QNX 8.0 RTOS Backend:** This simulator is designed to connect to the 4-process QNX Neutrino 8.0 ADAS OS (`adas_safety_supervisor`, `adas_perception`, `adas_control`, `adas_gateway`) in [`C0841t-8lu3/neutrino-adas`](https://github.com/C0841t-8lu3/neutrino-adas). When no ADAS server is reachable on `--qnx-host:--qnx-port`, the `450 ms` watchdog holds the vehicle in Safe Fail-Stop (`brake = 1.0`, hazards active).

---

## Build, Run & Verification

### Build & Run
```bash
# Build release binary (opt-level=3, thin LTO, codegen-units=1)
cargo build --release

# Launch against a live QNX 8.0 target on 192.168.122.62:9090
./target/release/qnx_rust_sim --map mega10km --view 3d --perception lidar

# Waymo ScenarioNet HD map mode
./target/release/qnx_rust_sim --map waymo --view 3d

# 2D FSD top-down view on wet asphalt with sensor noise
./target/release/qnx_rust_sim --map mega10km --view 2d --wet --noise
```
(`BEVY_ASSET_ROOT` may be set if invoking the binary outside the crate root; [`resolve_assets_dir`](rust_sim/src/render_setup.rs) also resolves `assets/` automatically from CWD or executable ancestors.)

### Offline ScenarioNet Exporter (`tools/export_scenarionet.py`)
Convert Waymo, nuScenes, or nuPlan ScenarioNet `.pkl` datasets into self-contained JSON files under [`assets/scenarios/`](assets/scenarios/):
```bash
python3 tools/export_scenarionet.py --input-dir /path/to/scenarionet_pkls --output-dir assets/scenarios
```

### Verification Suite
```bash
# Run offline unit, physics, MegaMap G1, A*, asset, mesh, and LiDAR perf tests (12/12 offline)
cargo test --release -- --skip test_qnx_ --nocapture

# Run full suite including all 5 live QNX 8.0 E2E tests (requires target at 192.168.122.62:9090; 17/17 total)
cargo test --release -- --nocapture
```
Verified on **Intel Core i3-6100U + Intel HD Graphics 520**:
- `test_virtual_lidar_raycast_accuracy_and_perf`: **`0.0025 ms/frame`** (`180` rays)
- `test_pure_rust_simulation_tick_latency_budget`: **`0.1350 ms/tick`** (`1,000`-tick average)
- `test_qnx_binary_roundtrip_and_crc_corruption_rejection`: **`712 µs` p50 / `2,363 µs` p95** RTT, `0` CRC errors, 1-bit flip rejection & recovery verified
- `test_qnx_pro_driver_cruise_accuracy_and_perf`: **`0.0000 m`** cruise RMS lateral error, **`0.0017 m`** S-Arch RMS lateral error, `0` collisions
- `test_qnx_waymo_live_closed_loop_and_rollover`: **`0.0938 m`** RMS lateral error across live scenario rollover, `0` collisions

---

## CLI Flags & Interactive Hotkeys

### CLI Options
| Flag | Values / Default | Description |
| :--- | :--- | :--- |
| `--map` | `mega10km` \| `waymo` (`mega10km`) | Procedural ~10+ km road network or exported ScenarioNet Waymo HD clips |
| `--view` | `3d` \| `2d` (`3d`) | Initial camera view (`[V]` toggles live) |
| `--seed` | integer (`1000`) | Deterministic map seed or starting Waymo clip index |
| `--traffic-density` | `0.0`–`0.5` (`0.20`) | Ambient IDM+MOBIL traffic density (`mega10km` mode) |
| `--qnx-host` | string (`192.168.122.62`) | ADAS gateway IP address or hostname |
| `--qnx-port` | integer (`9090`) | ADAS gateway TCP port |
| `--profile` | `chill` \| `standard` \| `hurry` (`standard`) | FSD driving profile sent to QNX planner |
| `--perception` | `lidar` \| `gt` (`lidar`) | Pure 360° Virtual LiDAR or ground-truth obstacle mode |
| `--noise` | flag | Enable seeded Gaussian LiDAR (`±0.05 m`) / radar noise |
| `--wet` | flag | Start on low-friction wet asphalt (`mu=0.55` vs `0.95`) |
| `--scenarios-dir` | path (`assets/scenarios`) | Directory of exported ScenarioNet JSON clips |
| `--report-prefix` | string (`qnx_rust_scorecard`) | Prefix for exported `.json` and `.csv` scorecards |
| `-h`, `--help` | flag | Print help and exit |

### Interactive Hotkeys
| Key | Action | Key | Action |
| :--- | :--- | :--- | :--- |
| **`V`** | Toggle **3D Chase-Cam** ↔ **2D FSD Top-Down** | **`W`** | Toggle **DRY (`0.95`)** ↔ **WET (`0.55`)** asphalt |
| **`M`** | Open / close **`[M]` Interactive Nav Map** (Point A → B) | **`N`** | Toggle Gaussian LiDAR/radar noise (`±0.05 m`) |
| **`C`** | Clear Point B hold & resume **Free Cruise** | **`L`** | Toggle **360° Live LiDAR Rays** overlay |
| **`G`** | Next procedural map seed / next Waymo clip | **`SPACE`** | Pause / Resume simulation |
| **`P`** | Cycle driving profile (`CHILL` / `STANDARD` / `HURRY`) | **`R`** | Export `.json` & `.csv` telemetry scorecard |
| **`T`** | Spawn slow traffic jam + cones ahead | **`Q` / `ESC`** | Close Nav Map (`ESC`), or export & exit |
| **`J`** | Spawn crossing jaywalker ahead | | |

---

## Crate Structure

```text
.
├── Cargo.toml                              # Crate manifest (qnx_rust_sim, Bevy 0.15, bevy_egui 0.33)
├── Cargo.lock                              # Locked dependency versions
├── assets/
│   ├── demo.gif                            # Live QNX 8.0 + 360° LiDAR 3D/2D/Nav demo capture
│   ├── models/                             # MetaDrive .gltf vehicles, pedestrian, bicycle, cone, lights
│   ├── textures/                           # Asphalt, grass, and sidewalk textures
│   └── scenarios/                          # Exported Waymo ScenarioNet JSON scenes
├── tools/
│   └── export_scenarionet.py               # Offline ScenarioNet .pkl -> JSON exporter
└── rust_sim/
    ├── src/
    │   ├── lib.rs                          # Crate module exports
    │   ├── main.rs                         # Bevy App entrypoint & CLI parsing
    │   ├── config.rs                       # CLI flags & runtime config
    │   ├── protocol.rs                     # Packed ADSB/ADSR structs & IEEE 802.3 CRC-32
    │   ├── qnx_client.rs                   # TCP_NODELAY binary client, p50/p95 RTT & 450 ms watchdog
    │   ├── lidar.rs                        # 180-ray 360° analytical OBB VirtualLidar
    │   ├── perception.rs                   # V2I stop-line & debug ground-truth scanner
    │   ├── coordinate_mapper.rs            # QNX <-> Ego projections, BSM zones & SplitMix64 RNG
    │   ├── road_network.rs                 # MegaMapGenerator (~10+ km), Waymo HD builder, Frenet & A*
    │   ├── scenario_loader.rs              # ScenarioNet JSON loader & track interpolator
    │   ├── physics.rs                      # Dynamic bicycle physics (80 ms lag, DRY/WET grip)
    │   ├── traffic.rs                      # Traffic signals, IDM+MOBIL traffic, Waymo replay & hazards
    │   ├── recorder.rs                     # Ring-buffer telemetry & JSON/CSV scorecard export
    │   ├── simulation.rs                   # Headless-testable closed-loop SimWorld
    │   ├── map_overlay.rs                  # Interactive map viewport math & A* preview
    │   ├── render_setup.rs                 # Core i3 / Intel HD Bevy setup (Msaa::Off, no shadows)
    │   ├── scene_3d.rs                     # glTF actors, chunked roads, FSD ribbon, batched LiDAR & cams
    │   └── ui_hud.rs                       # bevy_egui telemetry HUD & [M] navigation map UI
    └── tests/
        └── integration_tests.rs            # Offline unit/perf/rendering + live QNX E2E test suite
```

---

## Acknowledgements & License

- **Bevy Engine (`0.15`) & `bevy_egui` (`0.33`)** — Rust ECS 3D rendering engine and immediate-mode HUD.
- **MetaDrive & ScenarioNet** — Open-source `.gltf` 3D models (retaining per-model CC-BY-4.0 `license.txt` files under [`assets/models/`](assets/models/)) and the Waymo ScenarioNet scenario format.
- **QNX 8.0 ADAS Backend** — Multi-process Neutrino RTOS safety supervisor, LiDAR perception, and control kernel in [`C0841t-8lu3/neutrino-adas`](https://github.com/C0841t-8lu3/neutrino-adas).

Licensed under the MIT License (see [`LICENSE`](https://github.com/C0841t-8lu3/neutrino-adas/blob/main/LICENSE) in `neutrino-adas`).
