//! Comprehensive unit, integration, pro-driver QNX accuracy, and performance tests.

use qnx_rust_sim::config::{MapMode, PerceptionMode, SimConfig, DT_60HZ, MU_DRY, MU_WET, WHEELBASE_M};
use qnx_rust_sim::coordinate_mapper::{
    curved_corridor_offset, is_in_bsm_zone, normalize_angle_rad, project_relative,
};
use qnx_rust_sim::lidar::{VirtualLidar, LIDAR_RAY_COUNT};
use qnx_rust_sim::map_overlay::MapViewport;
use qnx_rust_sim::physics::VehiclePhysics;
use qnx_rust_sim::road_network::{MegaMapGenerator, RoadNetwork};
use qnx_rust_sim::scenario_loader::load_scenarios_from_dir;
use std::path::Path;
use qnx_rust_sim::simulation::SimWorld;
use qnx_rust_sim::traffic::LightColor;
use std::sync::Mutex;
use std::time::Instant;

/// Serialize live TCP tests against QNX VM (192.168.122.62:9090) so parallel Cargo workers
/// do not interleave stateful ADAS sessions on port 9090.
static QNX_LOCK: Mutex<()> = Mutex::new(());

#[test]
fn test_mega_map_length_g1_continuity_and_non_overlap() {
    for seed in [1000u64, 1001, 1002] {
        let net = MegaMapGenerator::generate(seed);
        assert!(
            net.grand_tour_length_m >= 10_000.0,
            "Seed {} tour length {:.1}m < 10,000m",
            seed,
            net.grand_tour_length_m
        );
        assert!(
            net.unique_corridor_length_m >= 10_000.0,
            "Seed {} unique corridor {:.1}m < 10,000m",
            seed,
            net.unique_corridor_length_m
        );
        assert!(net.grand_tour_edges.len() >= 12);

        // Verify G1 continuity (position + heading) across every edge transition in the tour
        for i in 0..net.grand_tour_edges.len() {
            let ea = &net.edges[net.grand_tour_edges[i]];
            let eb = &net.edges[net.grand_tour_edges[(i + 1) % net.grand_tour_edges.len()]];
            assert_eq!(
                ea.to_node, eb.from_node,
                "Seed {} tour edge {} -> {} disconnected graph node",
                seed, ea.id, eb.id
            );
            let (ax, az, ah, _) = ea.sample_ref(ea.total_length);
            let (bx, bz, bh, _) = eb.sample_ref(0.0);
            let gap = ((ax - bx).powi(2) + (az - bz).powi(2)).sqrt();
            let d_h = normalize_angle_rad(ah - bh).abs();
            assert!(
                gap <= 0.35,
                "Seed {} tour step {} (edge {}->{}) position gap {:.3}m > 0.35m",
                seed,
                i,
                ea.id,
                eb.id,
                gap
            );
            assert!(
                d_h <= 0.10,
                "Seed {} tour step {} (edge {}->{}) heading jump {:.3} rad",
                seed,
                i,
                ea.id,
                eb.id,
                d_h
            );
        }

        // Verify distinct non-adjacent physical corridors never cross/overlap unintentionally
        let phys: Vec<usize> = net
            .edges
            .iter()
            .filter(|e| e.feature.is_physical_corridor())
            .map(|e| e.id)
            .collect();
        for &id_a in &phys {
            let ea = &net.edges[id_a];
            for &id_b in &phys {
                if id_b <= id_a {
                    continue;
                }
                let eb = &net.edges[id_b];
                // Skip opposing carriageway / shared junction edges
                if ea.from_node == eb.to_node
                    || ea.to_node == eb.from_node
                    || ea.from_node == eb.from_node
                    || ea.to_node == eb.to_node
                {
                    continue;
                }
                let samples_a = (ea.total_length / 25.0).ceil() as usize;
                let samples_b = (eb.total_length / 25.0).ceil() as usize;
                for ka in 1..samples_a {
                    let (ax, az, ah, _) = ea.sample_ref((ka as f32 / samples_a as f32) * ea.total_length);
                    if net
                        .junctions
                        .iter()
                        .any(|j| ((ax - j.center_x).powi(2) + (az - j.center_z).powi(2)).sqrt() < 55.0)
                    {
                        continue;
                    }
                    for kb in 1..samples_b {
                        let (bx, bz, bh, _) =
                            eb.sample_ref((kb as f32 / samples_b as f32) * eb.total_length);
                        let d = ((ax - bx).powi(2) + (az - bz).powi(2)).sqrt();
                        // Divided two-way corridors place opposite carriageways at 10.50m (5.25+5.25) with opposite headings;
                        // flag any closer overlap (< 9.5m) or non-opposing crossing (< 18m).
                        let opposite_lanes = normalize_angle_rad(ah - bh).abs() > 2.80;
                        let legal_divided_median = opposite_lanes && d >= 9.5;
                        assert!(
                            d > 18.0 || legal_divided_median,
                            "Seed {} edges {} and {} mid-corridor overlap d={:.2}m (opposite={}) at ({:.1},{:.1})",
                            seed,
                            id_a,
                            id_b,
                            d,
                            opposite_lanes,
                            ax,
                            az
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn test_coordinate_curvature_and_bsm_parity() {
    let (fwd, lat) = project_relative(0.0, 0.0, 0.0, 12.0, 30.0);
    assert!((fwd - 30.0).abs() < 1e-4);
    assert!((lat - 12.0).abs() < 1e-4);

    // Facing East (+X -> heading = +PI/2): target (+20, -5) is 20m forward and +5m to the right
    let (fwd_e, lat_e) =
        project_relative(0.0, 0.0, std::f32::consts::FRAC_PI_2, 20.0, -5.0);
    assert!((fwd_e - 20.0).abs() < 1e-3);
    assert!((lat_e - 5.0).abs() < 1e-3);

    // Curved corridor offset matching ForwardRadar.cpp
    let off = curved_corridor_offset(0.01, 20.0);
    assert!((off - 1.99334).abs() < 0.02);

    assert_eq!(is_in_bsm_zone(-4.0, -3.5), (true, false));
    assert_eq!(is_in_bsm_zone(-4.0, 3.5), (false, true));
    assert_eq!(is_in_bsm_zone(10.0, 3.5), (false, false));
}

#[test]
fn test_physics_bicycle_circle_and_wet_braking() {
    let mut veh = VehiclePhysics::new(0.0, 0.0, 0.0);
    veh.speed = 10.0;
    let r_target = 40.0f32;
    let steer = (WHEELBASE_M / r_target).atan();
    for _ in 0..300 {
        veh.step(steer, 0.20, 0.0, MU_DRY, DT_60HZ);
    }
    assert!(veh.speed > 5.0 && veh.x > 5.0, "Vehicle should turn right cleanly");

    let mut dry = VehiclePhysics::new(0.0, 0.0, 0.0);
    dry.speed = 16.0;
    let mut d_dry = 0.0f32;
    while dry.speed > 0.05 && d_dry < 200.0 {
        d_dry += dry.step(0.0, 0.0, 1.0, MU_DRY, DT_60HZ);
    }

    let mut wet = VehiclePhysics::new(0.0, 0.0, 0.0);
    wet.speed = 16.0;
    let mut d_wet = 0.0f32;
    while wet.speed > 0.05 && d_wet < 200.0 {
        d_wet += wet.step(0.0, 0.0, 1.0, MU_WET, DT_60HZ);
    }

    assert!(
        d_wet > d_dry * 1.25,
        "Wet stopping distance {:.2}m should be substantially longer than dry {:.2}m",
        d_wet,
        d_dry
    );
}

#[test]
fn test_interactive_map_viewport_and_astar_routing() {
    let net = MegaMapGenerator::generate(1000);
    let mut vp = MapViewport::fit_network(&net, 1280.0, 800.0);

    let (sx, sy) = vp.world_to_screen(120.0, -340.0);
    let (wx, wz) = vp.screen_to_world(sx, sy);
    assert!((wx - 120.0).abs() < 1e-2 && (wz + 340.0).abs() < 1e-2);

    let before_z = vp.screen_to_world(640.0, 400.0);
    vp.zoom_at(640.0, 400.0, 0.5);
    let after_z = vp.screen_to_world(640.0, 400.0);
    assert!((before_z.0 - after_z.0).abs() < 1e-2 && (before_z.1 - after_z.1).abs() < 1e-2);

    // A* routing between non-trivial distant edges on tour
    let start_e = net.grand_tour_edges[0];
    let goal_e = net.grand_tour_edges[net.grand_tour_edges.len() / 2];
    let goal_s = net.edges[goal_e].total_length * 0.5;
    let plan = net
        .plan_a_star(start_e, 15.0, goal_e, goal_s)
        .expect("A* must find path between grand tour edges");
    assert!(plan.total_distance_m > 500.0);
    assert!(plan.polyline.len() >= 20);
    for w in plan.edge_ids.windows(2) {
        assert_eq!(net.edges[w[0]].to_node, net.edges[w[1]].from_node);
    }

    // A* routing when target is behind ego on the exact same edge (must loop cleanly without truncating)
    let loop_plan = net
        .plan_a_star(start_e, 180.0, start_e, 45.0)
        .expect("A* must loop cleanly when goal is behind start_s on the same edge");
    assert!(loop_plan.edge_ids.len() >= 3);
    assert_eq!(loop_plan.edge_ids.first().copied(), Some(start_e));
    assert_eq!(loop_plan.edge_ids.last().copied(), Some(start_e));
    assert!(loop_plan.total_distance_m > 300.0);
    assert!(loop_plan.polyline.len() >= 10);
    for w in loop_plan.edge_ids.windows(2) {
        assert_eq!(net.edges[w[0]].to_node, net.edges[w[1]].from_node);
    }
}

#[test]
fn test_qnx_pro_driver_cruise_accuracy_and_perf() {
    let _guard = QNX_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut cfg = SimConfig::default();
    cfg.seed = 1000;
    cfg.traffic_density = 0.20;
    let mut world = SimWorld::new(cfg, true);

    assert!(
        world.qnx.connected,
        "QNX 8.0 server must be reachable on 192.168.122.62:9090"
    );

    // Let vehicle launch and cruise 2,400 ticks (~40s across straight & intersection turns)
    let mut rust_and_net_ns = 0u128;
    let total_ticks = 2400usize;
    for _ in 0..total_ticks {
        let t0 = Instant::now();
        world.tick_fixed(DT_60HZ);
        rust_and_net_ns += t0.elapsed().as_nanos();
    }

    let rtt = world.rtt_stats();
    let sum = world.recorder.summary(rtt);
    println!(
        "[PRO-DRIVER CRUISE] odom={:.1}m rms_lat={:.4}m max_lat={:.4}m collisions={} false_aeb={} wd_trips={} p50={:.0}us avg_loop={:.3}ms",
        sum.odometer_km * 1000.0,
        sum.rms_lateral_error_m,
        sum.max_abs_lateral_error_m,
        world.collision_count,
        world.false_aeb_count,
        sum.watchdog_trips,
        sum.qnx_rtt_p50_us,
        (rust_and_net_ns as f64 / total_ticks as f64) / 1e6
    );

    assert_eq!(sum.watchdog_trips, 0, "Watchdog tripped during cruise");
    assert_eq!(world.collision_count, 0, "Unexpected collision during cruise");
    assert_eq!(
        world.false_aeb_count, 0,
        "Unexpected false AEB stop during flowing cruise"
    );
    assert!(
        sum.odometer_km * 1000.0 > 220.0,
        "Ego barely moved: {:.1}m",
        sum.odometer_km * 1000.0
    );
    assert!(
        sum.rms_lateral_error_m < 0.15,
        "RMS lateral error {:.4}m exceeded 0.15m Pro-Driver budget!",
        sum.rms_lateral_error_m
    );

    // Also explicitly test Ackermann feedforward cornering through a full Sweeping Highway S-Arch
    world.regenerate_new_map(1000, false);
    if let Some((idx, &arch_eid)) = world
        .net
        .grand_tour_edges
        .iter()
        .enumerate()
        .find(|(_, &eid)| world.net.edges[eid].feature == qnx_rust_sim::road_network::RoadFeatureKind::CurveArch)
    {
        let p = world.net.edges[arch_eid].sample_ref(20.0);
        world.ego.reset(p.0, p.1, p.2);
        world.ego.speed = 12.0;
        world.route_cursor = idx;
        world.current_s_on_edge = 20.0;
        world.recorder = qnx_rust_sim::recorder::TelemetryRecorder::new(1000, world.net.grand_tour_length_m as f64, 8000);
        for _ in 0..3000 {
            world.tick_fixed(DT_60HZ);
        }
        let s2 = world.recorder.summary(world.rtt_stats());
        println!(
            "[PRO-DRIVER S-ARCH] odom={:.1}m rms_lat={:.4}m max_lat={:.4}m collisions={} false_aeb={}",
            s2.odometer_km * 1000.0, s2.rms_lateral_error_m, s2.max_abs_lateral_error_m,
            world.collision_count, world.false_aeb_count
        );
        assert_eq!(world.collision_count, 0, "Collision on sweeping S-arch!");
        assert_eq!(world.false_aeb_count, 0, "False AEB on sweeping S-arch!");
        assert!(s2.odometer_km * 1000.0 > 450.0, "Should traverse S-arch cleanly: {:.1}m", s2.odometer_km * 1000.0);
        assert!(
            s2.rms_lateral_error_m < 0.15,
            "S-Arch RMS lateral error {:.4}m exceeded 0.15m Pro-Driver target!",
            s2.rms_lateral_error_m
        );
    }
}

#[test]
fn test_qnx_smooth_acc_following_red_light_jaywalker_and_point_b() {
    let _guard = QNX_LOCK.lock().unwrap_or_else(|e| e.into_inner());

    // 1. Smooth IDM ACC following behind slow moving lead vehicle (no yo-yo, gap > 12m)
    {
        let mut cfg = SimConfig::default();
        cfg.seed = 1000;
        cfg.traffic_density = 0.0;
        let mut world = SimWorld::new(cfg, true);
        // Accelerate cleanly first
        for _ in 0..240 {
            world.tick_fixed(DT_60HZ);
        }
        world.trigger_traffic_jam();
        assert!(
            !world.traffic.vehicles.is_empty(),
            "Expected traffic jam vehicles ahead"
        );
        // Let slow lead vehicles flow steadily ~7.5 m/s without static breakdown cones on the curve
        world.traffic.cones.clear();
        for v in &mut world.traffic.vehicles {
            v.speed = 7.5;
            v.desired_speed = 7.5;
            v.hold_timer_s = 0.0;
        }
        let mut min_gap_settled = f32::MAX;
        let mut min_speed_kmh_settled = f32::MAX;
        for step in 0..480 {
            world.tick_fixed(DT_60HZ);
            if step >= 180 && world.last_adas.lead_distance < 80.0 {
                min_gap_settled = min_gap_settled.min(world.last_adas.lead_distance);
                min_speed_kmh_settled = min_speed_kmh_settled.min(world.ego.speed * 3.6);
            }
        }
        println!(
            "[ACC SMOOTH] min_gap={:.2}m min_speed={:.1}km/h collisions={}",
            min_gap_settled, min_speed_kmh_settled, world.collision_count
        );
        assert_eq!(world.collision_count, 0);
        assert!(
            min_gap_settled > 12.0,
            "ACC bumper gap {:.2}m too tight / tailgating (<12m)",
            min_gap_settled
        );
        assert!(
            min_speed_kmh_settled > 10.0,
            "ACC yo-yo brake check dropped speed to {:.1} km/h (<10 km/h) behind moving traffic",
            min_speed_kmh_settled
        );
    }

    // 2. Red-Light Stop [0.5, 2.5] m behind stop bar & clean Green Resume
    {
        let mut cfg = SimConfig::default();
        cfg.seed = 1000;
        cfg.traffic_density = 0.0;
        let mut world = SimWorld::new(cfg, true);
        // Position ego 48m ahead of the first traffic-signal intersection approach
        let first_eid = world.net.grand_tour_edges[0];
        let e_len = world.net.edges[first_eid].total_length;
        let s_pos = (e_len - 48.0).max(5.0);
        let p = world.net.edges[first_eid].sample_ref(s_pos);
        world.ego.reset(p.0, p.1, p.2);
        world.ego.speed = 11.5;
        world.current_s_on_edge = s_pos;

        assert!(world
            .traffic
            .force_upcoming_signal(&world.active_edges, world.route_cursor, LightColor::Red, 10.0));

        for _ in 0..420 {
            world.tick_fixed(DT_60HZ);
        }
        let stop_gap = world.last_signal_hud().map(|s| s.distance_m).unwrap_or(999.0);
        let bumper_gap = stop_gap - 2.2;
        println!(
            "[RED LIGHT] stopped speed={:.2}m/s center_to_bar={:.2}m bumper_gap={:.2}m",
            world.ego.speed, stop_gap, bumper_gap
        );
        assert!(
            world.ego.speed < 0.35,
            "Vehicle failed to stop for red light: speed={:.2}m/s",
            world.ego.speed
        );
        assert!(
            (0.5..=2.5).contains(&bumper_gap),
            "Front bumper stop distance {:.2}m outside [0.5, 2.5] m behind stop bar",
            bumper_gap
        );

        assert!(world.traffic.force_upcoming_signal(
            &world.active_edges,
            world.route_cursor,
            LightColor::Green,
            10.0
        ));
        for _ in 0..240 {
            world.tick_fixed(DT_60HZ);
        }
        println!("[GREEN RESUME] speed after green={:.2}m/s", world.ego.speed);
        assert!(
            world.ego.speed > 5.0,
            "Vehicle failed to resume on green light: speed={:.2}m/s",
            world.ego.speed
        );
    }

    // 3. Sudden Jaywalker AEB Stop (0 collisions)
    {
        let mut cfg = SimConfig::default();
        cfg.seed = 1000;
        cfg.traffic_density = 0.0;
        let mut world = SimWorld::new(cfg, true);
        for _ in 0..220 {
            world.tick_fixed(DT_60HZ);
        }
        world.trigger_jaywalker();
        let mut saw_hard_brake = false;
        for _ in 0..260 {
            world.tick_fixed(DT_60HZ);
            if world.last_adas.drive_mode == 5 || world.last_adas.brake > 0.65 {
                saw_hard_brake = true;
            }
        }
        println!(
            "[JAYWALKER AEB] saw_hard_brake={} collisions={} aeb_events={}",
            saw_hard_brake, world.collision_count, world.recorder.aeb_events
        );
        assert_eq!(world.collision_count, 0, "Hit spawned jaywalker!");
        assert!(saw_hard_brake, "QNX failed to brake hard for crossing jaywalker");
    }

    // 4. Interactive Point A -> Point B arrival & Free Cruise [C] resume without closing
    {
        let mut cfg = SimConfig::default();
        cfg.seed = 1000;
        cfg.traffic_density = 0.0;
        let mut world = SimWorld::new(cfg, true);
        let first_eid = world.net.grand_tour_edges[0];
        let dest = world.net.edges[first_eid].sample_ref(145.0);
        let plan = world
            .set_destination(dest.0, dest.1)
            .expect("Point B snap must succeed");
        assert!(plan.total_distance_m > 80.0);

        for _ in 0..950 {
            world.tick_fixed(DT_60HZ);
            if world.is_arrived_point_b() {
                break;
            }
        }
        assert!(world.is_arrived_point_b(), "Did not arrive cleanly at Point B");
        for _ in 0..30 {
            world.tick_fixed(DT_60HZ);
        }
        assert!(world.ego.speed < 0.25, "Did not hold stopped at Point B");

        world.resume_free_cruise();
        assert!(!world.is_arrived_point_b());
        for _ in 0..200 {
            world.tick_fixed(DT_60HZ);
        }
        assert!(
            world.ego.speed > 4.0,
            "Failed to resume cruising after [C]: speed={:.2}m/s",
            world.ego.speed
        );
    }
}

#[test]
fn test_pure_rust_simulation_tick_latency_budget() {
    // Measure non-GL simulation step cost cleanly (without sleeping for GL swap or blocking network)
    let net = MegaMapGenerator::generate(1000);
    let mut cfg = SimConfig::default();
    cfg.seed = 1000;
    cfg.traffic_density = 0.20;
    let mut traffic = qnx_rust_sim::traffic::TrafficDirector::new(cfg.seed, cfg.traffic_density, &net);
    let mut perc = qnx_rust_sim::perception::PerceptionEngine::new(85.0, false, cfg.seed);
    let mut ego = VehiclePhysics::new(net.edges[net.grand_tour_edges[0]].sample_ref(15.0).0, net.edges[net.grand_tour_edges[0]].sample_ref(15.0).1, net.edges[net.grand_tour_edges[0]].sample_ref(15.0).2);
    let mut cursor = 0usize;

    let t0 = Instant::now();
    for _ in 0..1000 {
        let (nc, s_on, _cue) =
            net.compute_route_cue(ego.x, ego.z, ego.heading, &net.grand_tour_edges, cursor, None);
        cursor = nc;
        let _obs = perc.scan(&traffic, ego.x, ego.z, ego.heading, ego.speed);
        traffic.step(&net, (ego.x, ego.z), ego.heading, ego.speed, &net.grand_tour_edges, cursor, s_on, DT_60HZ);
        ego.step(0.0, 0.3, 0.0, MU_DRY, DT_60HZ);
    }
    let avg_ms = (t0.elapsed().as_secs_f64() * 1000.0) / 1000.0;
    println!("[PERF] 1,000-tick pure Rust sim step avg = {:.4} ms/tick", avg_ms);
    assert!(
        avg_ms < 0.50,
        "Pure Rust simulation step {:.4} ms exceeds 0.50 ms budget",
        avg_ms
    );
}

#[test]
fn test_extracted_assets_and_waymo_scenario_loading() {
    let required_gltfs = [
        "assets/models/ferra/vehicle.gltf",
        "assets/models/ferra/right_tire_front.gltf",
        "assets/models/ferra/right_tire_back.gltf",
        "assets/models/130/vehicle.gltf",
        "assets/models/lada/vehicle.gltf",
        "assets/models/truck/vehicle.gltf",
        "assets/models/pedestrian/scene.gltf",
        "assets/models/bicycle/scene.gltf",
        "assets/models/traffic_cone/scene.gltf",
        "assets/models/traffic_light/red.gltf",
        "assets/models/traffic_light/yellow.gltf",
        "assets/models/traffic_light/green.gltf",
    ];
    for gltf_rel in required_gltfs {
        let p = Path::new(gltf_rel);
        assert!(p.is_file(), "Missing extracted glTF asset: {}", gltf_rel);
        let dir = p.parent().unwrap();
        let txt = std::fs::read_to_string(p).unwrap();
        let val: serde_json::Value = serde_json::from_str(&txt).unwrap();
        for key in ["buffers", "images"] {
            if let Some(arr) = val.get(key).and_then(|v| v.as_array()) {
                for item in arr {
                    if let Some(uri) = item.get("uri").and_then(|u| u.as_str()) {
                        if !uri.is_empty() && !uri.starts_with("data:") {
                            let target = dir.join(uri);
                            assert!(
                                target.is_file(),
                                "{} references missing URI {}",
                                gltf_rel,
                                target.display()
                            );
                        }
                    }
                }
            }
        }
    }

    for tex in [
        "assets/textures/asphalt/diff_2k.png",
        "assets/textures/grass2/color.jpg",
        "assets/textures/sidewalk/color.png",
    ] {
        assert!(Path::new(tex).is_file(), "Missing extracted texture: {}", tex);
    }

    let scenarios = load_scenarios_from_dir(Path::new("assets/scenarios"))
        .expect("Failed reading assets/scenarios JSON files");
    assert!(
        scenarios.len() >= 3,
        "Expected >= 3 exported Waymo ScenarioNet clips, got {}",
        scenarios.len()
    );

    for sc in &scenarios {
        assert!(!sc.lanes.is_empty(), "{} missing lanes", sc.scenario_id);
        assert!(!sc.tracks.is_empty(), "{} missing tracks", sc.scenario_id);
        assert!(!sc.traffic_lights.is_empty(), "{} missing traffic lights", sc.scenario_id);
        let net = RoadNetwork::from_waymo_scenario(sc);
        assert!(net.is_single_lane_hd);
        assert!(net.edges.len() >= sc.lanes.len().min(10));
        assert!(net.grand_tour_length_m > 20.0);
        let snap = net.find_snap(sc.ego.goal_pose[0], sc.ego.goal_pose[1]);
        assert!(snap.is_some(), "Waymo {} goal snap failed", sc.scenario_id);
    }
}

#[test]
fn test_qnx_waymo_live_closed_loop_and_rollover() {
    let _guard = QNX_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let mut cfg = SimConfig::default();
    cfg.map_mode = MapMode::Waymo;
    cfg.seed = 0; // Start on first Waymo clip cleanly
    let mut world = SimWorld::new(cfg, true);

    assert!(world.qnx.connected);
    let first_id = world
        .waymo_scenario_id()
        .expect("Waymo scenario must be loaded")
        .to_string();

    // Run 720 ticks (~12.0s) so clip (~9.0s) completes and rolls seamlessly into scenario #2
    for _ in 0..720 {
        world.tick_fixed(DT_60HZ);
    }

    let second_id = world
        .waymo_scenario_id()
        .expect("Waymo scenario must still be active after rollover")
        .to_string();
    let rtt = world.rtt_stats();
    let sum = world.recorder.summary(rtt);
    println!(
        "[WAYMO LIVE] {} -> {} rollovers={} odom={:.1}m rms_lat={:.4}m collisions={} false_aeb={} wd_trips={}",
        first_id,
        second_id,
        world.recorder.rollovers,
        sum.odometer_km * 1000.0,
        sum.rms_lateral_error_m,
        world.collision_count,
        world.false_aeb_count,
        sum.watchdog_trips
    );

    assert_ne!(
        first_id, second_id,
        "Waymo mode must roll over seamlessly onto next clip without closing"
    );
    assert_eq!(sum.watchdog_trips, 0);
    assert_eq!(world.collision_count, 0, "Collision during live Waymo clip");
    assert_eq!(world.false_aeb_count, 0, "False AEB panic during Waymo clip");
    assert!(
        sum.odometer_km * 1000.0 > 45.0,
        "Waymo ego barely moved: {:.1}m",
        sum.odometer_km * 1000.0
    );
    assert!(
        sum.rms_lateral_error_m < 0.15,
        "Waymo RMS lateral error {:.4}m exceeded 0.15m",
        sum.rms_lateral_error_m
    );
}

#[test]
fn test_bevy_scene_ecs_and_asset_resolution() {
    use bevy::prelude::*;
    use bevy::render::primitives::Aabb;
    use bevy::render::view::NoFrustumCulling;
    use qnx_rust_sim::config::ViewMode;
    use qnx_rust_sim::render_setup::{resolve_assets_dir, MainDriveCamera, SimWorldRes};
    use qnx_rust_sim::scene_3d::{
        EgoAssetsReady, FsdRibbonEntity, GroundFollower, LoadedAssets, RoadChunk, Scene3dPlugin,
        StopBarEntity,
    };

    let assets_dir = resolve_assets_dir();
    let assets_path = Path::new(&assets_dir);
    assert!(
        assets_path.is_absolute(),
        "resolve_assets_dir must return an absolute path so binaries outside repo root work: {assets_dir}"
    );
    assert!(assets_path.join("models/ferra/vehicle.gltf").is_file());
    assert!(assets_path.join("textures/asphalt/diff_2k.png").is_file());

    let mut cfg = SimConfig::default();
    cfg.qnx_host = "127.0.0.1".to_string();
    cfg.qnx_port = 19999; // Fast fail-stop without touching QNX lock
    let world = SimWorld::new(cfg, true);

    let mut app = App::new();
    app.add_plugins((
        MinimalPlugins,
        AssetPlugin {
            file_path: assets_dir,
            ..default()
        },
        bevy::scene::ScenePlugin,
    ))
    .init_asset::<Image>()
    .init_asset::<Mesh>()
    .init_asset::<StandardMaterial>()
    .init_asset::<bevy::gltf::Gltf>()
    .insert_resource(SimWorldRes(world))
    .add_plugins(Scene3dPlugin);

    // Spawn MainDriveCamera needed by update_camera_system
    app.world_mut()
        .spawn((MainDriveCamera, Transform::IDENTITY));

    // Verify EgoAssetsReady starts false while async glTF asset loads
    assert!(
        !app.world().resource::<EgoAssetsReady>().0,
        "Ego motion must stay paused until ego glTF assets finish loading"
    );

    // Step across 3D Mega10km, 2D Mega10km, and Waymo rollover to validate every ECS schedule & query
    app.update();

    // Verify FSD ribbon, ground plane, and stop bar have NoFrustumCulling attached
    {
        use qnx_rust_sim::scene_3d::EgoAssetScene;
        let w = app.world_mut();
        let mut q_ego_assets = w.query_filtered::<Entity, With<EgoAssetScene>>();
        assert_eq!(
            q_ego_assets.iter(w).count(),
            5,
            "Expected 5 EgoAssetScene entities (chassis + 4 tires)"
        );
        let mut q_rib = w.query_filtered::<Entity, (With<FsdRibbonEntity>, With<NoFrustumCulling>)>();
        assert_eq!(q_rib.iter(w).count(), 1, "FsdRibbonEntity must have NoFrustumCulling");
        let mut q_gnd = w.query_filtered::<Entity, (With<GroundFollower>, With<NoFrustumCulling>)>();
        assert_eq!(q_gnd.iter(w).count(), 1, "GroundFollower must have NoFrustumCulling");
        let mut q_stop = w.query_filtered::<Entity, (With<StopBarEntity>, With<NoFrustumCulling>)>();
        assert_eq!(q_stop.iter(w).count(), 1, "StopBarEntity must have NoFrustumCulling");

        // Verify RoadChunks are spawned with Mesh3d children carrying valid Aabbs
        let mut q_chunks = w.query_filtered::<Entity, With<RoadChunk>>();
        assert!(q_chunks.iter(w).count() >= 4, "Expected RoadChunk entities in active world");
        let mut q_chunk_meshes = w.query_filtered::<(&Mesh3d, &Aabb), Without<NoFrustumCulling>>();
        assert!(
            q_chunk_meshes.iter(w).count() >= 4,
            "Expected road chunk child meshes with computed Aabb"
        );

        // Verify cull_mode == None on all road/marking/ribbon/stop-bar StandardMaterials
        let loaded = w.resource::<LoadedAssets>();
        let mats = w.resource::<Assets<StandardMaterial>>();
        for (name, h) in [
            ("asphalt", &loaded.mat_asphalt),
            ("grass", &loaded.mat_grass),
            ("sidewalk", &loaded.mat_sidewalk),
            ("yellow", &loaded.mat_yellow_line),
            ("white", &loaded.mat_white_line),
            ("ribbon", &loaded.mat_ribbon),
            ("stop_bar", &loaded.mat_stop_bar),
        ] {
            let m = mats.get(h).expect("Road material must exist");
            assert!(
                m.cull_mode.is_none(),
                "Material '{name}' must have cull_mode: None for 3D + 2D top-down visibility"
            );
        }
    }

    app.world_mut().resource_mut::<SimWorldRes>().0.config.view = ViewMode::View2D;
    app.update();
    {
        let mut sw = app.world_mut().resource_mut::<SimWorldRes>();
        sw.0.config.map_mode = MapMode::Waymo;
        sw.0.regenerate_new_map(0, false);
    }
    app.update();
}

#[test]
fn test_road_mesh_normals_and_vertical_layering() {
    use bevy::math::Vec3;
    use bevy::render::mesh::{Indices, Mesh, VertexAttributeValues};
    use qnx_rust_sim::scene_3d::{
        build_fsd_ribbon_mesh, build_network_chunk_meshes, build_tiled_plane_mesh, Y_ASPHALT,
        Y_CURB, Y_FSD_RIBBON, Y_GRASS, Y_MARKING, Y_STOP_BAR,
    };

    fn assert_mesh_upward_ccw_and_height(
        label: &str,
        mesh: &Mesh,
        expected_y: f32,
        y_tol: f32,
    ) -> usize {
        let Some(VertexAttributeValues::Float32x3(pos)) = mesh.attribute(Mesh::ATTRIBUTE_POSITION)
        else {
            panic!("{label}: missing Float32x3 positions");
        };
        let Some(VertexAttributeValues::Float32x3(nrm)) = mesh.attribute(Mesh::ATTRIBUTE_NORMAL)
        else {
            panic!("{label}: missing Float32x3 normals");
        };
        let Some(Indices::U32(idx)) = mesh.indices() else {
            panic!("{label}: missing U32 indices");
        };
        assert!(!idx.is_empty(), "{label}: mesh must not be empty");
        assert_eq!(idx.len() % 3, 0, "{label}: triangle list index count not divisible by 3");

        for (vi, (p, n)) in pos.iter().zip(nrm.iter()).enumerate() {
            assert!(
                (p[1] - expected_y).abs() <= y_tol,
                "{label}: vertex {vi} y={:.4} expected {:.4}",
                p[1],
                expected_y
            );
            assert!(
                n[1] > 0.99 && n[0].abs() < 1e-4 && n[2].abs() < 1e-4,
                "{label}: vertex {vi} ATTRIBUTE_NORMAL={n:?} does not point +Y"
            );
        }

        let mut tris = 0usize;
        for tri in idx.chunks_exact(3) {
            let p0 = Vec3::from_array(pos[tri[0] as usize]);
            let p1 = Vec3::from_array(pos[tri[1] as usize]);
            let p2 = Vec3::from_array(pos[tri[2] as usize]);
            let cross = (p1 - p0).cross(p2 - p0);
            let len = cross.length();
            assert!(len > 1e-6, "{label}: degenerate triangle encountered");
            let geo_n = cross / len;
            assert!(
                geo_n.y > 0.99,
                "{label}: triangle geometric normal {geo_n:?} must point +Y (CCW viewed from +Y)"
            );
            tris += 1;
        }
        tris
    }

    // 1. Verify strict vertical height ordering constants
    assert!(
        Y_GRASS < Y_CURB
            && Y_CURB < Y_ASPHALT
            && Y_ASPHALT < Y_MARKING
            && Y_MARKING < Y_FSD_RIBBON
            && Y_FSD_RIBBON < Y_STOP_BAR,
        "Vertical layers must satisfy grass < curb < asphalt < markings < fsd_ribbon < stop_bar"
    );
    assert!((Y_GRASS - (-0.15)).abs() < 1e-5);
    assert!((Y_CURB - 0.00).abs() < 1e-5);
    assert!((Y_ASPHALT - 0.02).abs() < 1e-5);
    assert!((Y_MARKING - 0.05).abs() < 1e-5);
    assert!((Y_FSD_RIBBON - 0.08).abs() < 1e-5);
    assert!((Y_STOP_BAR - 0.10).abs() < 1e-5);

    // 2. Verify ground terrain plane
    let grass_mesh = build_tiled_plane_mesh(620.0, 620.0, 48.0);
    assert_eq!(assert_mesh_upward_ccw_and_height("grass_plane", &grass_mesh, 0.0, 1e-5), 2);

    // 3. Verify Mega10km road chunks (curbs, asphalt, yellow centerline, white lines & crosswalks)
    let mega_net = MegaMapGenerator::generate(1000);
    let mega_chunks = build_network_chunk_meshes(&mega_net);
    assert!(!mega_chunks.is_empty());
    let mut mega_asphalt_tris = 0usize;
    let mut mega_white_tris = 0usize;
    let mut mega_yellow_tris = 0usize;
    let mut mega_curb_tris = 0usize;
    for ((gx, gz), ch) in &mega_chunks {
        if let Some(ref m) = ch.sidewalk {
            mega_curb_tris += assert_mesh_upward_ccw_and_height(&format!("mega_curb({gx},{gz})"), m, Y_CURB, 1e-4);
        }
        if let Some(ref m) = ch.asphalt {
            mega_asphalt_tris += assert_mesh_upward_ccw_and_height(&format!("mega_asphalt({gx},{gz})"), m, Y_ASPHALT, 1e-4);
        }
        if let Some(ref m) = ch.white {
            mega_white_tris += assert_mesh_upward_ccw_and_height(&format!("mega_white({gx},{gz})"), m, Y_MARKING, 1e-4);
        }
        if let Some(ref m) = ch.yellow {
            mega_yellow_tris += assert_mesh_upward_ccw_and_height(&format!("mega_yellow({gx},{gz})"), m, Y_MARKING, 1e-4);
        }
    }
    assert!(mega_asphalt_tris > 1000 && mega_white_tris > 500 && mega_yellow_tris > 500 && mega_curb_tris > 500);

    // 4. Verify Waymo HD road chunks (asphalt, lane markings, zebra crosswalks, curbs)
    let scenarios = load_scenarios_from_dir(Path::new("assets/scenarios")).unwrap();
    for sc in &scenarios {
        let wnet = RoadNetwork::from_waymo_scenario(sc);
        let wchunks = build_network_chunk_meshes(&wnet);
        assert!(!wchunks.is_empty());
        let mut w_asphalt = 0usize;
        let mut w_white = 0usize;
        for ((gx, gz), ch) in &wchunks {
            if let Some(ref m) = ch.sidewalk {
                assert_mesh_upward_ccw_and_height(&format!("waymo_curb({gx},{gz})"), m, Y_CURB, 1e-4);
            }
            if let Some(ref m) = ch.asphalt {
                w_asphalt += assert_mesh_upward_ccw_and_height(&format!("waymo_asphalt({gx},{gz})"), m, Y_ASPHALT, 1e-4);
            }
            if let Some(ref m) = ch.white {
                w_white += assert_mesh_upward_ccw_and_height(&format!("waymo_white({gx},{gz})"), m, Y_MARKING, 1e-4);
            }
            if let Some(ref m) = ch.yellow {
                assert_mesh_upward_ccw_and_height(&format!("waymo_yellow({gx},{gz})"), m, Y_MARKING, 1e-4);
            }
        }
        assert!(w_asphalt > 50 && w_white > 10, "Waymo {} missing road/crosswalk triangles", sc.scenario_id);
    }

    // 5. Verify live FSD Trajectory Ribbon mesh (+Y normals & Y_FSD_RIBBON = 0.08)
    let mut cfg = SimConfig::default();
    cfg.qnx_host = "127.0.0.1".to_string();
    cfg.qnx_port = 19999;
    let world = SimWorld::new(cfg, true);
    let ribbon_mesh = build_fsd_ribbon_mesh(&world);
    let rib_tris = assert_mesh_upward_ccw_and_height("fsd_ribbon", &ribbon_mesh, Y_FSD_RIBBON, 1e-4);
    assert!(rib_tris >= 16, "Expected multi-segment FSD ribbon, got {rib_tris} triangles");
}

#[test]
fn test_npc_intersection_yield_no_overlap() {
    use qnx_rust_sim::road_network::JunctionType;
    use qnx_rust_sim::traffic::{vehicles_overlap, DriverStyle, NpcVehicle, TrafficDirector, VehicleClass};

    let net = MegaMapGenerator::generate(1000);
    let mut dir = TrafficDirector::new(1000, 0.0, &net);
    dir.disable_random_events = true;
    dir.vehicles.clear();

    // Pick a Signal4Way intersection with orthogonal approaches (one N/S, one E/W)
    let sig_idx = dir
        .signals
        .iter()
        .position(|s| {
            net.junctions[s.junction_id].kind == JunctionType::Signal4Way
                && s.approaches.iter().any(|a| a.is_ns)
                && s.approaches.iter().any(|a| !a.is_ns)
        })
        .expect("Expected Signal4Way intersection with orthogonal approaches");

    let ns_app = dir.signals[sig_idx].approaches.iter().find(|a| a.is_ns).unwrap().clone();
    let ew_app = dir.signals[sig_idx].approaches.iter().find(|a| !a.is_ns).unwrap().clone();

    // Put a Truck inside/entering from N/S approach and a Sedan approaching perpendicular on E/W
    // Force E/W green right as the N/S Truck enters the intersection box!
    dir.signals[sig_idx].force_ns(LightColor::Red, 15.0);

    let ns_edge = &net.edges[ns_app.edge_id];
    let ns_s = (ns_edge.total_length - 1.0).max(5.0);
    let (nx, nz, nh, _) = ns_edge.sample_lane(ns_s, 1);

    let ew_edge = &net.edges[ew_app.edge_id];
    let ew_s = (ew_edge.total_length - 12.0).max(5.0);
    let (ex, ez, eh, _) = ew_edge.sample_lane(ew_s, 1);

    dir.vehicles.push(NpcVehicle {
        id: 1,
        edge_id: ns_app.edge_id,
        s: ns_s,
        lane_id: 1,
        lane_f: 1.0,
        speed: 10.0,
        desired_speed: 11.0,
        class: VehicleClass::Truck,
        style: DriverStyle::Normal,
        x: nx,
        z: nz,
        heading: nh,
        color_rgb: (200, 200, 200),
        hold_timer_s: 0.0,
        lc_cooldown_s: 10.0,
        lifetime_s: 0.0,
        is_temp_event: false,
    });
    dir.vehicles.push(NpcVehicle {
        id: 2,
        edge_id: ew_app.edge_id,
        s: ew_s,
        lane_id: 1,
        lane_f: 1.0,
        speed: 12.0,
        desired_speed: 13.0,
        class: VehicleClass::Sedan,
        style: DriverStyle::Aggressive,
        x: ex,
        z: ez,
        heading: eh,
        color_rgb: (78, 124, 178),
        hold_timer_s: 0.0,
        lc_cooldown_s: 10.0,
        lifetime_s: 0.0,
        is_temp_event: false,
    });

    let jx = dir.signals[sig_idx].center_x;
    let jz = dir.signals[sig_idx].center_z;

    for tick in 0..480 {
        dir.step(&net, (10_000.0, 10_000.0), 0.0, 0.0, &net.grand_tour_edges, 0, 0.0, DT_60HZ);
        assert_eq!(dir.vehicles.len(), 2);
        assert!(
            !vehicles_overlap(&dir.vehicles[0], &dir.vehicles[1], 0.0),
            "Cross-street NPCs overlapped at tick {tick}: truck=({:.2},{:.2}) sedan=({:.2},{:.2})",
            dir.vehicles[0].x,
            dir.vehicles[0].z,
            dir.vehicles[1].x,
            dir.vehicles[1].z
        );
    }

    // Both vehicles must clear the intersection without deadlocking
    for v in &dir.vehicles {
        let d_j = ((v.x - jx).powi(2) + (v.z - jz).powi(2)).sqrt();
        assert!(
            d_j > 22.0,
            "Vehicle {} deadlocked inside intersection at dist {:.1}m",
            v.id,
            d_j
        );
    }
}

#[test]
fn test_binary_protocol_layout_and_crc32_vectors() {
    use qnx_rust_sim::protocol::{
        crc32_ieee, ActuatorFrame, BinaryObstacle, TelemetryFrame, ACTUATOR_FRAME_SIZE,
        ACT_FLAG_WATCHDOG_OK, BINARY_ACTUATOR_MAGIC, BINARY_MAX_LIDAR_RAYS,
        BINARY_MAX_OBSTACLES, BINARY_PROTOCOL_VERSION, BINARY_TELEMETRY_MAGIC,
        TELEMETRY_FRAME_SIZE,
    };
    use qnx_rust_sim::qnx_client::QnxTcpClient;
    use std::mem::{offset_of, size_of};

    // Exact packed sizes & offsets matching qnx-adas-os/include/ipc/BinaryProtocol.hpp
    assert_eq!(size_of::<BinaryObstacle>(), 29);
    assert_eq!(size_of::<TelemetryFrame>(), TELEMETRY_FRAME_SIZE);
    assert_eq!(TELEMETRY_FRAME_SIZE, 1376);
    assert_eq!(size_of::<ActuatorFrame>(), ACTUATOR_FRAME_SIZE);
    assert_eq!(ACTUATOR_FRAME_SIZE, 148);
    assert_eq!(offset_of!(TelemetryFrame, obstacles), 82);
    assert_eq!(offset_of!(TelemetryFrame, lidar_ray_count), 1010);
    assert_eq!(offset_of!(TelemetryFrame, lidar_ranges_mm), 1012);
    assert_eq!(offset_of!(TelemetryFrame, crc32), 1372);
    assert_eq!(offset_of!(ActuatorFrame, tracked_objects), 19);
    assert_eq!(offset_of!(ActuatorFrame, status_msg), 48);
    assert_eq!(offset_of!(ActuatorFrame, crc32), 144);
    assert_eq!(BINARY_MAX_OBSTACLES, 32);
    assert_eq!(BINARY_MAX_LIDAR_RAYS, 180);

    // IEEE 802.3 CRC-32 test vectors (verified against C++ BinaryProtocol.hpp)
    assert_eq!(crc32_ieee(b"123456789"), 0xCBF4_3926);
    assert_eq!(crc32_ieee(b"ADSB"), 0x7C3B_EB73);
    assert_eq!(crc32_ieee(b"ADSR"), 0x618C_FB17);

    // TelemetryFrame CRC-32 verify + 1-bit flip rejection
    let mut tf = TelemetryFrame::default();
    tf.seq = 42;
    tf.speed = 13.5;
    tf.finalize_crc();
    assert_eq!({ tf.magic }, BINARY_TELEMETRY_MAGIC);
    assert_eq!({ tf.version }, BINARY_PROTOCOL_VERSION);
    assert!(tf.verify_crc());

    let mut corrupted_tf = tf;
    corrupted_tf.as_bytes_mut()[24] ^= 0x04;
    assert!(!corrupted_tf.verify_crc());

    // ActuatorFrame CRC-32 verify + client-side 1-bit flip rejection
    let mut af = ActuatorFrame::default();
    af.magic = BINARY_ACTUATOR_MAGIC;
    af.flags = ACT_FLAG_WATCHDOG_OK;
    af.ack_seq = 42;
    af.throttle = 0.45;
    af.finalize_crc();
    assert!(af.verify_crc());

    let mut client = QnxTcpClient::new("127.0.0.1", 19999, 450);
    let ok_out = client.decode_actuator_bytes(af.as_bytes(), 42, 120.0);
    assert!(ok_out.watchdog_ok && !ok_out.crc_fault);
    assert_eq!(client.crc_errors, 0);

    let mut bad_bytes = *af.as_bytes();
    bad_bytes[20] ^= 0x01; // 1-bit flip in throttle
    let bad_out = client.decode_actuator_bytes(&bad_bytes, 42, 120.0);
    assert!(bad_out.crc_fault);
    assert!(!bad_out.watchdog_ok);
    assert_eq!(bad_out.brake, 1.0);
    assert_eq!(client.crc_errors, 1);
}

#[test]
fn test_qnx_binary_roundtrip_and_crc_corruption_rejection() {
    use qnx_rust_sim::protocol::{
        ActuatorFrame, TelemetryFrame, ACTUATOR_FRAME_SIZE, ACT_FLAG_CRC_FAULT,
        ACT_FLAG_WATCHDOG_OK, FAULT_CRC_CONSECUTIVE, FAULT_CRC_SINGLE, FAULT_NONE,
    };
    use qnx_rust_sim::qnx_client::{QnxTcpClient, TelemetryObstacle, TelemetryPacket};
    use std::io::{Read, Write};
    use std::net::TcpStream;
    use std::time::{Duration, Instant};

    let _guard = QNX_LOCK.lock().unwrap_or_else(|e| e.into_inner());

    // 1. Live binary round-trip via QnxTcpClient (brief warmup then sustained 600-frame benchmark)
    let obs = [TelemetryObstacle {
        x: 3.6,
        z: 45.0,
        speed: 11.0,
        vx: 0.0,
        vz: 11.0,
        obs_type: 0,
    }];
    let make_pkt = |seq: u64| TelemetryPacket {
        x: 3.6,
        y: 0.0,
        z: seq as f32 * 0.2,
        speed: 10.0,
        heading: 0.0,
        steer_angle: 0.0,
        current_lane: 1,
        target_lane: 1,
        has_route: 0,
        ref_x: 0.0,
        ref_z: 0.0,
        ref_heading: 0.0,
        path_curvature: 0.0,
        next_curvature: 0.0,
        dist_to_goal: 99999.0,
        turn_signal_hint: 0,
        dist_to_next_turn: 999.0,
        pre_turn_lane_hint: 0,
        in_intersection: 0,
        dt: 0.016,
        seq,
        drive_profile: 1,
        obs: &obs,
        has_lidar: false,
        lidar_ranges_mm: None,
    };

    let mut warmup_client = QnxTcpClient::new("192.168.122.62", 9090, 450);
    assert!(warmup_client.connect(), "QNX warmup connect failed");
    for seq in 1u64..=120 {
        let _ = warmup_client.send_telemetry(&make_pkt(seq));
    }
    warmup_client.disconnect();

    let mut client = QnxTcpClient::new("192.168.122.62", 9090, 450);
    assert!(
        client.connect(),
        "QNX 8.0 binary gateway must be reachable on 192.168.122.62:9090"
    );

    let mut max_qnx_proc_us = 0u32;
    for seq in 1u64..=600 {
        let pkt = make_pkt(seq);
        let out = client.send_telemetry(&pkt);
        assert_eq!(out.ack_seq, seq, "Binary ack_seq mismatch");
        assert!(out.watchdog_ok, "Watchdog tripped during binary roundtrip");
        assert!(!out.crc_fault, "Unexpected CRC fault on valid frame");
        assert_eq!(out.active_fault_code, FAULT_NONE);
        max_qnx_proc_us = max_qnx_proc_us.max(out.qnx_proc_us);
    }
    let stats = client.rtt_stats();
    println!(
        "[BINARY WIRE] samples={} p50={:.0}us p95={:.0}us max_qnx_proc={}us crc_errors={} gw_crc_errors={}",
        stats.samples, stats.p50_us, stats.p95_us, max_qnx_proc_us, client.crc_errors, client.gateway_crc_errors
    );
    assert_eq!(client.crc_errors, 0);
    assert_eq!(client.gateway_crc_errors, 0);
    assert!(max_qnx_proc_us > 0, "Expected non-zero measured QNX IPC latency");
    assert!(
        stats.p50_us < 1000.0,
        "Binary p50 RTT {:.1}us exceeded 1000us sub-millisecond budget",
        stats.p50_us
    );
    client.disconnect();

    // 2. Intentional 1-bit flip corruption test against live adas_gateway
    let mut raw = TcpStream::connect("192.168.122.62:9090").expect("connect raw tcp");
    raw.set_nodelay(true).unwrap();
    raw.set_read_timeout(Some(Duration::from_millis(500))).unwrap();

    let send_raw_and_read = |stream: &mut TcpStream, bytes: &[u8]| -> ActuatorFrame {
        stream.write_all(bytes).unwrap();
        let mut resp_buf = [0u8; ACTUATOR_FRAME_SIZE];
        stream.read_exact(&mut resp_buf).unwrap();
        let af = ActuatorFrame::from_bytes(&resp_buf);
        assert!(af.verify_crc(), "Gateway reply ActuatorFrame CRC must be valid");
        af
    };

    // Single 1-bit flip in payload
    let mut tf1 = TelemetryFrame::default();
    tf1.seq = 9001;
    tf1.speed = 12.0;
    tf1.finalize_crc();
    let mut bad1 = *tf1.as_bytes();
    bad1[24] ^= 0x01; // flip 1 bit in y field
    let af1 = send_raw_and_read(&mut raw, &bad1);
    assert_ne!({ af1.flags } & ACT_FLAG_CRC_FAULT, 0, "Gateway must flag CRC fault");
    assert_eq!(af1.active_fault_code, FAULT_CRC_SINGLE);
    assert_eq!({ af1.brake }, 1.0);
    assert_eq!({ af1.throttle }, 0.0);

    // Consecutive 1-bit flip in payload -> escalates fault & clears WATCHDOG_OK
    let mut tf2 = TelemetryFrame::default();
    tf2.seq = 9002;
    tf2.speed = 12.0;
    tf2.finalize_crc();
    let mut bad2 = *tf2.as_bytes();
    bad2[40] ^= 0x80; // flip 1 bit in steer_angle field
    let af2 = send_raw_and_read(&mut raw, &bad2);
    assert_ne!({ af2.flags } & ACT_FLAG_CRC_FAULT, 0);
    assert_eq!(af2.active_fault_code, FAULT_CRC_CONSECUTIVE);
    assert_eq!({ af2.flags } & ACT_FLAG_WATCHDOG_OK, 0);

    // Immediate valid frame on the same socket -> gateway recovers cleanly with zero crash
    let mut tf3 = TelemetryFrame::default();
    tf3.seq = 9003;
    tf3.speed = 10.0;
    tf3.finalize_crc();
    let t0 = Instant::now();
    let af3 = send_raw_and_read(&mut raw, tf3.as_bytes());
    let rtt_us = t0.elapsed().as_secs_f64() * 1_000_000.0;
    assert_eq!({ af3.ack_seq }, 9003);
    assert_eq!({ af3.flags } & ACT_FLAG_CRC_FAULT, 0);
    assert_ne!({ af3.flags } & ACT_FLAG_WATCHDOG_OK, 0);
    assert_eq!(af3.active_fault_code, FAULT_NONE);
    println!("[CRC-32 CORRUPTION TEST] single=fault({}) consec=fault({}) valid_recovery_rtt={:.0}us", af1.active_fault_code, af2.active_fault_code, rtt_us);
}

#[test]
fn test_virtual_lidar_raycast_accuracy_and_perf() {
    use qnx_rust_sim::protocol::BINARY_LIDAR_NO_RETURN;
    use qnx_rust_sim::traffic::{DriverStyle, NpcVehicle, TrafficDirector, VehicleClass};

    let net = MegaMapGenerator::generate(1000);
    let mut lidar = VirtualLidar::new(false, 42);

    // 1. Geometric accuracy: Sedan at 18.0 m dead ahead (half_len = 2.25 m -> rear bumper = 15.75 m)
    let mut dir = TrafficDirector::new(1000, 0.0, &net);
    dir.vehicles.clear();
    dir.pedestrians.clear();
    dir.cyclists.clear();
    dir.cones.clear();
    dir.vehicles.push(NpcVehicle {
        id: 1,
        edge_id: net.grand_tour_edges[0],
        s: 20.0,
        lane_id: 1,
        lane_f: 1.0,
        speed: 0.0,
        desired_speed: 0.0,
        class: VehicleClass::Sedan,
        style: DriverStyle::Normal,
        x: 0.0,
        z: 18.0,
        heading: 0.0,
        color_rgb: (100, 120, 140),
        hold_timer_s: 0.0,
        lc_cooldown_s: 5.0,
        lifetime_s: 0.0,
        is_temp_event: false,
    });
    // Distant vehicle beyond 65.534 m wire range (rear bumper at 72.75 m)
    dir.vehicles.push(NpcVehicle {
        id: 2,
        edge_id: net.grand_tour_edges[0],
        s: 75.0,
        lane_id: 2,
        lane_f: 2.0,
        speed: 0.0,
        desired_speed: 0.0,
        class: VehicleClass::Sedan,
        style: DriverStyle::Normal,
        x: 75.0,
        z: 0.0,
        heading: std::f32::consts::FRAC_PI_2,
        color_rgb: (100, 120, 140),
        hold_timer_s: 0.0,
        lc_cooldown_s: 5.0,
        lifetime_s: 0.0,
        is_temp_event: false,
    });

    let scan = lidar.scan(&dir, 0.0, 0.0, 0.0);
    assert!(
        (scan.ranges_m[0] - 15.75).abs() < 0.05,
        "Ray 0 expected ~15.75 m rear bumper hit, got {:.3} m",
        scan.ranges_m[0]
    );
    assert!((scan.ranges_mm[0] as f32 - 15750.0).abs() < 50.0);
    assert!(
        (scan.ranges_m[45] - 72.75).abs() < 0.08,
        "Ray 45 (+90 deg) expected ~72.75 m visual hit, got {:.3} m",
        scan.ranges_m[45]
    );
    assert_eq!(
        scan.ranges_mm[45], BINARY_LIDAR_NO_RETURN,
        "Ranges > 65.534 m must encode as 0xFFFF no-return on wire"
    );

    // 2. Dense-traffic 200-frame raycast latency benchmark (< 0.25 ms / frame)
    let mut dense = TrafficDirector::new(1000, 0.30, &net);
    dense.rebuild_for_network(1000, 0.30, &net, (0.0, 0.0));
    let p0 = net.edges[net.grand_tour_edges[0]].sample_ref(20.0);
    // Warm up caches
    for _ in 0..10 {
        let _ = lidar.scan(&dense, p0.0, p0.1, p0.2);
    }

    let t0 = Instant::now();
    let mut total_hits = 0usize;
    for _ in 0..200 {
        let s = lidar.scan(&dense, p0.0, p0.1, p0.2);
        total_hits += s.hit_count;
    }
    let avg_ms = (t0.elapsed().as_secs_f64() * 1000.0) / 200.0;
    println!(
        "[LIDAR PERF] {} rays avg={:.4} ms/frame (total_hits={})",
        LIDAR_RAY_COUNT, avg_ms, total_hits
    );
    assert!(total_hits > 0);
    assert!(
        avg_ms < 0.25,
        "VirtualLidar avg raycast time {:.4} ms exceeded 0.25 ms budget",
        avg_ms
    );
}

#[test]
fn test_qnx_pure_lidar_e2e_navigation_and_hazards() {
    use qnx_rust_sim::traffic::{DriverStyle, NpcVehicle, VehicleClass};
    use std::net::TcpStream;
    use std::time::Duration;

    if TcpStream::connect_timeout(&"192.168.122.62:9090".parse().unwrap(), Duration::from_millis(300))
        .is_err()
    {
        panic!("QNX VM at 192.168.122.62:9090 is required for test_qnx_pure_lidar_e2e_navigation_and_hazards");
    }

    let _guard = QNX_LOCK.lock().unwrap_or_else(|e| e.into_inner());

    // Helper: create clean Pure-LiDAR SimWorld (PerceptionMode::Lidar sends ZERO GT obstacles)
    let make_lidar_world = |density: f32, disable_random: bool| {
        let mut cfg = SimConfig::default();
        cfg.map_mode = MapMode::Mega10km;
        cfg.seed = 1000;
        cfg.traffic_density = density;
        cfg.perception_mode = PerceptionMode::Lidar;
        let w = SimWorld::new(cfg, disable_random);
        assert!(w.qnx.connected, "Expected live QNX TCP connection");
        assert_eq!(w.config.perception_mode, PerceptionMode::Lidar);
        w
    };

    // 1. Pure-LiDAR Mega-10km 1200-tick dense autonomous cruise (0 collisions, RMS < 0.15 m, QNX tracking active)
    let mut world = make_lidar_world(0.45, true);
    let mut max_tracked = 0u8;
    for _ in 0..1200 {
        world.tick_fixed(DT_60HZ);
        assert!(
            world.last_obs.iter().all(|o| o.obs_type == 3),
            "Pure-LiDAR mode must never send GT vehicles/pedestrians in TelemetryFrame.obs"
        );
        max_tracked = max_tracked.max(world.last_adas.tracked_objects);
        assert!(world.last_adas.watchdog_ok, "Watchdog tripped during Pure-LiDAR cruise");
    }
    let rms = world.recorder.rms_lateral_error_m();
    println!(
        "[PURE LIDAR CRUISE] odom={:.1}m rms_lat={:.4}m collisions={} max_tracked={}",
        world.recorder.cumulative_odometer_m, rms, world.collision_count, max_tracked
    );
    assert_eq!(world.collision_count, 0, "Collision during Pure-LiDAR cruise");
    assert!(rms < 0.15, "RMS lateral error {:.4}m >= 0.15m in Pure-LiDAR cruise", rms);
    assert!(max_tracked >= 1, "QNX Kalman tracker detected 0 LiDAR objects during dense cruise");
    world.qnx.disconnect();

    // 2. Pure-LiDAR ACC following behind a slower vehicle (tracked purely via LiDAR + Kalman)
    let mut acc_world = make_lidar_world(0.0, true);
    acc_world.traffic.vehicles.clear();
    acc_world.traffic.pedestrians.clear();
    acc_world.traffic.cyclists.clear();
    acc_world.traffic.cones.clear();
    acc_world.traffic.signals.clear();
    acc_world.ego.speed = 13.0;
    let lead_s = acc_world.current_s_on_edge + 26.0;
    let eid = acc_world.active_edges[acc_world.route_cursor];
    let (lx, lz, lh, _) = acc_world.net.edges[eid].sample_at(lead_s, 0.0);
    acc_world.traffic.vehicles.push(NpcVehicle {
        id: 101,
        edge_id: eid,
        s: lead_s,
        lane_id: 1,
        lane_f: 1.0,
        speed: 6.0,
        desired_speed: 6.0,
        class: VehicleClass::Sedan,
        style: DriverStyle::Normal,
        x: lx,
        z: lz,
        heading: lh,
        color_rgb: (100, 140, 200),
        hold_timer_s: 0.0,
        lc_cooldown_s: 99.0,
        lifetime_s: 0.0,
        is_temp_event: false,
    });

    let mut saw_acc_mode = false;
    let mut min_lead_dist = 999.0f32;
    for _ in 0..240 {
        // Keep lead vehicle excluded from lane-changing while advancing cleanly down its lane
        if let Some(v) = acc_world.traffic.vehicles.get_mut(0) {
            v.lc_cooldown_s = 99.0;
        }
        acc_world.tick_fixed(DT_60HZ);
        assert!(acc_world.last_obs.is_empty(), "ACC test must only use LiDAR");
        if matches!(acc_world.last_adas.drive_mode, 2 | 5 | 6) {
            saw_acc_mode = true;
        }
        min_lead_dist = min_lead_dist.min(acc_world.last_adas.lead_distance);
    }
    println!(
        "[PURE LIDAR ACC] final_speed={:.2}m/s min_lead_dist={:.1}m tracked={}",
        acc_world.ego.speed, min_lead_dist, acc_world.last_adas.tracked_objects
    );
    assert_eq!(acc_world.collision_count, 0, "Collision during Pure-LiDAR ACC");
    assert!(saw_acc_mode, "Expected ACC/braking response to LiDAR-tracked lead car");
    assert!(
        acc_world.ego.speed < 10.5,
        "Ego did not slow for 6 m/s lead vehicle (speed={:.2})",
        acc_world.ego.speed
    );
    acc_world.qnx.disconnect();

    // 3. Pure-LiDAR Blind-Spot Monitor (right & left adjacent lane vehicles)
    let mut bsm_world = make_lidar_world(0.0, true);
    bsm_world.traffic.vehicles.clear();
    bsm_world.traffic.pedestrians.clear();
    bsm_world.traffic.cyclists.clear();
    bsm_world.traffic.cones.clear();
    bsm_world.traffic.signals.clear();
    bsm_world.ego.speed = 10.0;
    let eid_b = bsm_world.active_edges[bsm_world.route_cursor];
    let (bx, bz, bh, _) = bsm_world
        .net
        .edges[eid_b]
        .sample_at(bsm_world.current_s_on_edge - 2.0, 3.5);
    bsm_world.traffic.vehicles.push(NpcVehicle {
        id: 201,
        edge_id: eid_b,
        s: bsm_world.current_s_on_edge - 2.0,
        lane_id: 2,
        lane_f: 2.0,
        speed: 10.0,
        desired_speed: 10.0,
        class: VehicleClass::Sedan,
        style: DriverStyle::Normal,
        x: bx,
        z: bz,
        heading: bh,
        color_rgb: (200, 120, 80),
        hold_timer_s: 0.0,
        lc_cooldown_s: 99.0,
        lifetime_s: 0.0,
        is_temp_event: true,
    });
    let mut saw_right_bsm = false;
    for _ in 0..25 {
        bsm_world.tick_fixed(DT_60HZ);
        if bsm_world.last_adas.right_mirror_blind_spot {
            saw_right_bsm = true;
            break;
        }
    }
    assert!(saw_right_bsm, "Expected right BSM warning from Pure-LiDAR side cluster");
    bsm_world.qnx.disconnect();

    // 4. Pure-LiDAR Jaywalker [J] AEB Emergency Stop (0 collisions)
    let mut jw_world = make_lidar_world(0.0, true);
    jw_world.traffic.vehicles.clear();
    jw_world.traffic.pedestrians.clear();
    jw_world.traffic.cyclists.clear();
    jw_world.traffic.cones.clear();
    jw_world.traffic.signals.clear();
    for _ in 0..270 {
        jw_world.tick_fixed(DT_60HZ);
    }
    assert!(
        jw_world.ego.speed > 10.0,
        "Ego did not accelerate before jaywalker event (speed={:.2})",
        jw_world.ego.speed
    );
    jw_world.trigger_jaywalker();

    let mut saw_ped_aeb = false;
    let mut min_speed_after = jw_world.ego.speed;
    for _ in 0..320 {
        jw_world.tick_fixed(DT_60HZ);
        assert!(jw_world.last_obs.is_empty(), "Jaywalker test must be 100% Pure-LiDAR");
        if matches!(jw_world.last_adas.drive_mode, 5 | 6) || jw_world.last_adas.brake > 0.6 {
            saw_ped_aeb = true;
        }
        min_speed_after = min_speed_after.min(jw_world.ego.speed);
    }
    println!(
        "[PURE LIDAR JAYWALKER] saw_aeb={} min_speed={:.2}m/s collisions={}",
        saw_ped_aeb, min_speed_after, jw_world.collision_count
    );
    assert_eq!(jw_world.collision_count, 0, "Hit jaywalker in Pure-LiDAR mode!");
    assert!(saw_ped_aeb, "AEB did not trigger for LiDAR-tracked jaywalker");
    assert!(
        min_speed_after < 2.5,
        "Ego failed to brake hard for jaywalker (min_speed={:.2})",
        min_speed_after
    );
}
