//! Bevy 3D world builder & dynamic actor synchronizer using real MetaDrive `.gltf`
//! vehicle/pedestrian/cyclist/cone/traffic-light models, chunked 220 m visibility-culled
//! roads (for both `mega10km` and `waymo` HD maps), live FSD ribbons, and 3D/2D camera switching.

use crate::config::{ViewMode, LANE_WIDTH_M};
use crate::coordinate_mapper::{forward_vec, normalize_angle_rad, right_vec};
use crate::lidar::{LIDAR_CLOSE_ALERT_M, LIDAR_RAY_COUNT};
use crate::render_setup::{to_bevy_pos, MainDriveCamera, SimWorldRes};
use crate::road_network::{JunctionType, RoadFeatureKind, RoadNetwork, INTERSECTION_HALF_SIZE_M};
use crate::simulation::SimWorld;
use crate::traffic::{LightColor, VehicleClass};
use bevy::asset::RecursiveDependencyLoadState;
use bevy::image::{ImageAddressMode, ImageSampler, ImageSamplerDescriptor};
use bevy::prelude::*;
use bevy::render::mesh::{Indices, MeshAabb, PrimitiveTopology};
use bevy::render::render_asset::RenderAssetUsages;
use bevy::render::view::NoFrustumCulling;
use bevy::scene::SceneInstance;
use std::collections::{HashMap, HashSet};
use std::f32::consts::{FRAC_PI_2, PI};

const CHUNK_SIZE_M: f32 = 180.0;
const VISIBILITY_RADIUS_M: f32 = 228.0;

pub const Y_GRASS: f32 = -0.15;
pub const Y_CURB: f32 = 0.00;
pub const Y_ASPHALT: f32 = 0.02;
pub const Y_MARKING: f32 = 0.05;
pub const Y_FSD_RIBBON: f32 = 0.08;
pub const Y_STOP_BAR: f32 = 0.10;

#[derive(Clone, Copy)]
pub struct VehicleGltfSpec {
    chassis_offset: Vec3,
    chassis_scale: f32,
    front_wheel_z: f32, // glTF -Z = forward
    rear_wheel_z: f32,  // glTF +Z = rear
    lateral_x: f32,
    tire_radius: f32,
}

#[derive(Resource)]
pub struct LoadedAssets {
    ferra_chassis: Handle<Scene>,
    ferra_tire_f: Handle<Scene>,
    ferra_tire_b: Handle<Scene>,
    sedan_chassis: Handle<Scene>,
    sedan_tire_f: Handle<Scene>,
    sedan_tire_b: Handle<Scene>,
    suv_chassis: Handle<Scene>,
    suv_tire_f: Handle<Scene>,
    suv_tire_b: Handle<Scene>,
    truck_chassis: Handle<Scene>,
    truck_tire_f: Handle<Scene>,
    truck_tire_b: Handle<Scene>,
    pedestrian_scene: Handle<Scene>,
    bicycle_scene: Handle<Scene>,
    cone_scene: Handle<Scene>,
    light_red_scene: Handle<Scene>,
    light_yellow_scene: Handle<Scene>,
    light_green_scene: Handle<Scene>,

    asphalt_tex: Handle<Image>,
    grass_tex: Handle<Image>,
    sidewalk_tex: Handle<Image>,
    sampler_configured: [bool; 3],

    pub mat_asphalt: Handle<StandardMaterial>,
    pub mat_grass: Handle<StandardMaterial>,
    pub mat_sidewalk: Handle<StandardMaterial>,
    pub mat_yellow_line: Handle<StandardMaterial>,
    pub mat_white_line: Handle<StandardMaterial>,
    mat_tree_trunk: Handle<StandardMaterial>,
    mat_tree_leaf: Handle<StandardMaterial>,
    mat_pole: Handle<StandardMaterial>,
    pub mat_ribbon: Handle<StandardMaterial>,
    pub mat_stop_bar: Handle<StandardMaterial>,
    pole_mesh: Handle<Mesh>,
    arm_mesh: Handle<Mesh>,
}

#[derive(Resource, Default)]
pub struct EgoAssetsReady(pub bool);

#[derive(Component)]
pub struct EgoAssetScene;

#[derive(Component)]
pub struct RoadChunk {
    pub center_x: f32,
    pub center_z: f32,
    pub generation: u64,
}

#[derive(Component)]
pub struct GroundFollower;

#[derive(Component)]
pub struct EgoRoot;

#[derive(Component)]
pub struct EgoWheel {
    pub is_front: bool,
    pub is_left: bool,
    pub radius: f32,
}

#[derive(Component)]
pub struct EgoBrakeLight;

#[derive(Component)]
pub struct EgoTurnSignal {
    pub is_left: bool,
}

#[derive(Component)]
pub struct EgoOverlay2D;

#[derive(Component)]
pub struct EgoBsmArc {
    pub is_left: bool,
}

#[derive(Component)]
pub struct FsdRibbonEntity;

#[derive(Component)]
pub struct LidarScanEntity;

#[derive(Component)]
pub struct StopBarEntity;

#[derive(Component)]
pub struct GoalBeaconEntity;

#[derive(Resource, Default)]
pub struct DynamicPools {
    pub loaded_map_generation: u64,
    pub wheel_spin_rad: f32,
    pub npcs: HashMap<usize, (Entity, VehicleClass)>,
    pub peds: HashMap<usize, Entity>,
    pub cyclists: HashMap<usize, Entity>,
    pub cones: Vec<Entity>,
    pub signals: Vec<(Entity, LightColor)>,
    pub ribbon_mesh: Option<Handle<Mesh>>,
    pub lidar_mesh: Option<Handle<Mesh>>,
    pub cam_initialized: bool,
    pub cam_pos: Vec3,
    pub cam_target: Vec3,
}

pub struct Scene3dPlugin;

impl Plugin for Scene3dPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<DynamicPools>()
            .init_resource::<EgoAssetsReady>()
            .add_systems(Startup, setup_assets_and_ego)
            .add_systems(PreUpdate, update_ego_assets_ready)
            .add_systems(
                Update,
                (
                    configure_repeat_textures,
                    rebuild_static_world_on_map_change,
                    sync_ego_lights_and_overlays,
                    sync_ego_and_fsd_ribbon,
                    sync_lidar_visuals,
                    sync_npcs_peds_cyclists,
                    sync_cones_and_signals,
                    update_chunk_visibility_and_ground,
                    update_camera_system,
                )
                    .chain(),
            );
    }
}

fn spec_for_class(class: Option<VehicleClass>) -> VehicleGltfSpec {
    match class {
        None => VehicleGltfSpec {
            // DefaultVehicle (`ferra`)
            chassis_offset: Vec3::new(0.0, 0.02, -0.075),
            chassis_scale: 1.0,
            front_wheel_z: -1.052,
            rear_wheel_z: 1.417,
            lateral_x: 0.815,
            tire_radius: 0.313,
        },
        Some(VehicleClass::Sedan) => VehicleGltfSpec {
            // MVehicle (`130`)
            chassis_offset: Vec3::new(0.0, 0.06, 0.05),
            chassis_scale: 1.0,
            front_wheel_z: -1.285,
            rear_wheel_z: 1.203,
            lateral_x: 0.803,
            tire_radius: 0.39,
        },
        Some(VehicleClass::Suv) => VehicleGltfSpec {
            // LVehicle (`lada`)
            chassis_offset: Vec3::new(0.0, 0.06, 0.27),
            chassis_scale: 1.1,
            front_wheel_z: -1.530,
            rear_wheel_z: 1.218,
            lateral_x: 0.75,
            tire_radius: 0.429,
        },
        Some(VehicleClass::Truck) => VehicleGltfSpec {
            // XLVehicle (`truck`)
            chassis_offset: Vec3::new(0.0, 0.04, -0.25),
            chassis_scale: 1.0,
            front_wheel_z: -1.726,
            rear_wheel_z: 1.075,
            lateral_x: 0.931,
            tire_radius: 0.37,
        },
    }
}

fn setup_assets_and_ego(
    mut commands: Commands,
    asset_server: Res<AssetServer>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut pools: ResMut<DynamicPools>,
) {
    let asphalt_tex: Handle<Image> = asset_server.load("textures/asphalt/diff_2k.png");
    let grass_tex: Handle<Image> = asset_server.load("textures/grass2/color.jpg");
    let sidewalk_tex: Handle<Image> = asset_server.load("textures/sidewalk/color.png");

    let mat_asphalt = materials.add(StandardMaterial {
        base_color: Color::srgb(0.45, 0.50, 0.54),
        base_color_texture: Some(asphalt_tex.clone()),
        perceptual_roughness: 0.90,
        metallic: 0.02,
        cull_mode: None,
        ..default()
    });
    let mat_grass = materials.add(StandardMaterial {
        base_color: Color::srgb(0.68, 0.78, 0.62),
        base_color_texture: Some(grass_tex.clone()),
        perceptual_roughness: 0.96,
        metallic: 0.0,
        cull_mode: None,
        ..default()
    });
    let mat_sidewalk = materials.add(StandardMaterial {
        base_color: Color::srgb(0.75, 0.76, 0.78),
        base_color_texture: Some(sidewalk_tex.clone()),
        perceptual_roughness: 0.90,
        cull_mode: None,
        ..default()
    });
    let mat_yellow_line = materials.add(StandardMaterial {
        base_color: Color::srgb(0.95, 0.74, 0.12),
        unlit: true,
        cull_mode: None,
        ..default()
    });
    let mat_white_line = materials.add(StandardMaterial {
        base_color: Color::srgb(0.94, 0.96, 0.98),
        unlit: true,
        cull_mode: None,
        ..default()
    });
    let mat_tree_trunk = materials.add(StandardMaterial {
        base_color: Color::srgb(0.36, 0.25, 0.16),
        perceptual_roughness: 0.95,
        ..default()
    });
    let mat_tree_leaf = materials.add(StandardMaterial {
        base_color: Color::srgb(0.18, 0.48, 0.22),
        perceptual_roughness: 0.90,
        ..default()
    });
    let mat_brake_on = materials.add(StandardMaterial {
        base_color: Color::srgb(1.0, 0.15, 0.12),
        emissive: LinearRgba::rgb(4.5, 0.2, 0.1),
        unlit: true,
        ..default()
    });
    let mat_turn_on = materials.add(StandardMaterial {
        base_color: Color::srgb(1.0, 0.68, 0.08),
        emissive: LinearRgba::rgb(3.5, 1.6, 0.05),
        unlit: true,
        ..default()
    });
    let mat_pole = materials.add(StandardMaterial {
        base_color: Color::srgb(0.22, 0.25, 0.30),
        metallic: 0.6,
        perceptual_roughness: 0.5,
        ..default()
    });
    let mat_ribbon = materials.add(StandardMaterial {
        base_color: Color::srgba(0.18, 0.72, 1.0, 0.85),
        emissive: LinearRgba::rgb(0.15, 0.75, 1.4),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        cull_mode: None,
        ..default()
    });
    let mat_stop_bar = materials.add(StandardMaterial {
        base_color: Color::srgba(1.0, 0.18, 0.15, 0.92),
        emissive: LinearRgba::rgb(2.6, 0.15, 0.1),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        cull_mode: None,
        ..default()
    });
    let mat_goal_beacon = materials.add(StandardMaterial {
        base_color: Color::srgba(0.10, 0.92, 0.55, 0.82),
        emissive: LinearRgba::rgb(0.15, 1.8, 0.8),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        ..default()
    });
    let mat_radar_cone = materials.add(StandardMaterial {
        base_color: Color::srgba(0.22, 0.74, 0.98, 0.16),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        cull_mode: None,
        ..default()
    });
    let mat_bsm_arc = materials.add(StandardMaterial {
        base_color: Color::srgba(1.0, 0.25, 0.18, 0.85),
        emissive: LinearRgba::rgb(2.5, 0.3, 0.15),
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        ..default()
    });

    let loaded = LoadedAssets {
        ferra_chassis: asset_server.load("models/ferra/vehicle.gltf#Scene0"),
        ferra_tire_f: asset_server.load("models/ferra/right_tire_front.gltf#Scene0"),
        ferra_tire_b: asset_server.load("models/ferra/right_tire_back.gltf#Scene0"),
        sedan_chassis: asset_server.load("models/130/vehicle.gltf#Scene0"),
        sedan_tire_f: asset_server.load("models/130/right_tire_front.gltf#Scene0"),
        sedan_tire_b: asset_server.load("models/130/right_tire_back.gltf#Scene0"),
        suv_chassis: asset_server.load("models/lada/vehicle.gltf#Scene0"),
        suv_tire_f: asset_server.load("models/lada/right_tire_front.gltf#Scene0"),
        suv_tire_b: asset_server.load("models/lada/right_tire_back.gltf#Scene0"),
        truck_chassis: asset_server.load("models/truck/vehicle.gltf#Scene0"),
        truck_tire_f: asset_server.load("models/truck/right_tire_front.gltf#Scene0"),
        truck_tire_b: asset_server.load("models/truck/right_tire_back.gltf#Scene0"),
        pedestrian_scene: asset_server.load("models/pedestrian/scene.gltf#Scene0"),
        bicycle_scene: asset_server.load("models/bicycle/scene.gltf#Scene0"),
        cone_scene: asset_server.load("models/traffic_cone/scene.gltf#Scene0"),
        light_red_scene: asset_server.load("models/traffic_light/red.gltf#Scene0"),
        light_yellow_scene: asset_server.load("models/traffic_light/yellow.gltf#Scene0"),
        light_green_scene: asset_server.load("models/traffic_light/green.gltf#Scene0"),
        asphalt_tex,
        grass_tex,
        sidewalk_tex,
        sampler_configured: [false; 3],
        mat_asphalt: mat_asphalt.clone(),
        mat_grass: mat_grass.clone(),
        mat_sidewalk,
        mat_yellow_line,
        mat_white_line,
        mat_tree_trunk,
        mat_tree_leaf,
        mat_pole,
        mat_ribbon: mat_ribbon.clone(),
        mat_stop_bar: mat_stop_bar.clone(),
        pole_mesh: meshes.add(Cylinder::new(0.14, 5.2)),
        arm_mesh: meshes.add(Cuboid::new(4.2, 0.14, 0.14)),
    };

    // Moving textured ground plane snapped smoothly near ego every 48 m
    let ground_mesh = build_tiled_plane_mesh(620.0, 620.0, 48.0);
    commands.spawn((
        GroundFollower,
        Mesh3d(meshes.add(ground_mesh)),
        MeshMaterial3d(mat_grass),
        Transform::from_xyz(0.0, Y_GRASS, 0.0),
        NoFrustumCulling,
    ));

    // Dynamic FSD Trajectory Ribbon entity (NoFrustumCulling since vertices move in world space each frame)
    let rib_handle = meshes.add(Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    ));
    pools.ribbon_mesh = Some(rib_handle.clone());
    commands.spawn((
        FsdRibbonEntity,
        Mesh3d(rib_handle),
        MeshMaterial3d(mat_ribbon),
        Transform::IDENTITY,
        NoFrustumCulling,
    ));

    // Batched 180-ray 360-deg Live LiDAR Scan LineList mesh (1 draw call for 60 FPS Intel HD)
    let mat_lidar = materials.add(StandardMaterial {
        base_color: Color::WHITE,
        alpha_mode: AlphaMode::Blend,
        unlit: true,
        cull_mode: None,
        ..default()
    });
    let lidar_handle = meshes.add(Mesh::new(
        PrimitiveTopology::LineList,
        RenderAssetUsages::default(),
    ));
    pools.lidar_mesh = Some(lidar_handle.clone());
    commands.spawn((
        LidarScanEntity,
        Mesh3d(lidar_handle),
        MeshMaterial3d(mat_lidar),
        Transform::IDENTITY,
        Visibility::Visible,
        NoFrustumCulling,
    ));

    // Glowing Red Stop-Line Barrier Bar on asphalt (strictly above FSD ribbon at Y_STOP_BAR = 0.10)
    commands.spawn((
        StopBarEntity,
        Mesh3d(meshes.add(Cuboid::new(4.8, 0.02, 0.45))),
        MeshMaterial3d(mat_stop_bar),
        Transform::IDENTITY,
        Visibility::Hidden,
        NoFrustumCulling,
    ));

    // Point B Glowing Destination Beacon
    commands.spawn((
        GoalBeaconEntity,
        Mesh3d(meshes.add(Cylinder::new(1.3, 6.5))),
        MeshMaterial3d(mat_goal_beacon),
        Transform::IDENTITY,
        Visibility::Hidden,
    ));

    // Spawn Ego Real MetaDrive `ferra` vehicle + 4 rotating tires + brake/signal lamps + 2D FSD overlays
    let spec = spec_for_class(None);
    let lamp_sphere = meshes.add(Sphere::new(0.11));
    let radar_mesh = meshes.add(build_radar_wedge_mesh(52.0, 25.0f32.to_radians()));
    let bsm_mesh = meshes.add(Cuboid::new(0.28, 0.14, 4.2));

    commands
        .spawn((EgoRoot, Transform::IDENTITY, Visibility::Visible))
        .with_children(|parent| {
            parent.spawn((
                EgoAssetScene,
                SceneRoot(loaded.ferra_chassis.clone()),
                Transform::from_translation(spec.chassis_offset)
                    .with_scale(Vec3::splat(spec.chassis_scale)),
            ));
            for &(is_front, is_left, x, z, ref tire_h) in &[
                (true, false, spec.lateral_x, spec.front_wheel_z, loaded.ferra_tire_f.clone()),
                (true, true, -spec.lateral_x, spec.front_wheel_z, loaded.ferra_tire_f.clone()),
                (false, false, spec.lateral_x, spec.rear_wheel_z, loaded.ferra_tire_b.clone()),
                (false, true, -spec.lateral_x, spec.rear_wheel_z, loaded.ferra_tire_b.clone()),
            ] {
                let mut wheel_parent = parent.spawn((
                    EgoWheel {
                        is_front,
                        is_left,
                        radius: spec.tire_radius,
                    },
                    Transform::from_xyz(x, spec.tire_radius, z),
                ));
                wheel_parent.with_children(|wp| {
                    // Rotate left-side tire 180 deg around Y instead of negative scale to keep outward normals valid
                    let rot = if is_left {
                        Quat::from_rotation_y(PI)
                    } else {
                        Quat::IDENTITY
                    };
                    wp.spawn((
                        EgoAssetScene,
                        SceneRoot(tire_h.clone()),
                        Transform::from_rotation(rot),
                    ));
                });
            }

            // 3D Brake Lights (rear Z = +2.24)
            for bx in [-0.56f32, 0.56] {
                parent.spawn((
                    EgoBrakeLight,
                    Mesh3d(lamp_sphere.clone()),
                    MeshMaterial3d(mat_brake_on.clone()),
                    Transform::from_xyz(bx, 0.62, 2.24),
                    Visibility::Hidden,
                ));
            }
            // Blinking Left/Right Turn Signals (front & rear corners)
            for &(is_left, sx) in &[(true, -0.76f32), (false, 0.76)] {
                for sz in [-2.05f32, 2.18] {
                    parent.spawn((
                        EgoTurnSignal { is_left },
                        Mesh3d(lamp_sphere.clone()),
                        MeshMaterial3d(mat_turn_on.clone()),
                        Transform::from_xyz(sx, 0.56, sz),
                        Visibility::Hidden,
                    ));
                }
            }
            // Forward Radar FOV Wedge (visible in 2D top-down view)
            parent.spawn((
                EgoOverlay2D,
                Mesh3d(radar_mesh),
                MeshMaterial3d(mat_radar_cone),
                Transform::from_xyz(0.0, 0.06, -2.0),
                Visibility::Hidden,
            ));
            // Left & Right BSM Side Warning Strips
            for &(is_left, ax) in &[(true, -1.75f32), (false, 1.75)] {
                parent.spawn((
                    EgoBsmArc { is_left },
                    Mesh3d(bsm_mesh.clone()),
                    MeshMaterial3d(mat_bsm_arc.clone()),
                    Transform::from_xyz(ax, 0.25, 0.2),
                    Visibility::Hidden,
                ));
            }
        });

    commands.insert_resource(loaded);
}

fn update_ego_assets_ready(
    time: Res<Time>,
    asset_server: Res<AssetServer>,
    loaded: Option<Res<LoadedAssets>>,
    scene_spawner: Option<Res<SceneSpawner>>,
    q_ego_scenes: Query<Option<&SceneInstance>, With<EgoAssetScene>>,
    mut ego_ready: ResMut<EgoAssetsReady>,
) {
    if ego_ready.0 {
        return;
    }
    let Some(loaded) = loaded else {
        return;
    };

    let handles = [
        loaded.ferra_chassis.id(),
        loaded.ferra_tire_f.id(),
        loaded.ferra_tire_b.id(),
    ];
    let any_failed = handles.iter().any(|&id| {
        matches!(
            asset_server.get_recursive_dependency_load_state(id),
            Some(RecursiveDependencyLoadState::Failed(_))
        )
    });
    if any_failed || time.elapsed_secs() > 12.0 {
        ego_ready.0 = true;
        return;
    }

    let all_loaded = handles
        .iter()
        .all(|&id| asset_server.is_loaded_with_dependencies(id));
    if !all_loaded {
        return;
    }

    let instances_ready = match scene_spawner {
        Some(ref spawner) => {
            let mut count = 0usize;
            let mut ready = true;
            for inst in &q_ego_scenes {
                count += 1;
                match inst {
                    Some(si) if spawner.instance_is_ready(**si) => {}
                    _ => {
                        ready = false;
                        break;
                    }
                }
            }
            count >= 5 && ready
        }
        None => true,
    };

    if instances_ready {
        ego_ready.0 = true;
    }
}

fn configure_repeat_textures(
    mut loaded: ResMut<LoadedAssets>,
    mut images: ResMut<Assets<Image>>,
) {
    let handles = [
        loaded.asphalt_tex.clone(),
        loaded.grass_tex.clone(),
        loaded.sidewalk_tex.clone(),
    ];
    for (idx, h) in handles.iter().enumerate() {
        if loaded.sampler_configured[idx] {
            continue;
        }
        if let Some(img) = images.get_mut(h) {
            img.sampler = ImageSampler::Descriptor(ImageSamplerDescriptor {
                address_mode_u: ImageAddressMode::Repeat,
                address_mode_v: ImageAddressMode::Repeat,
                ..ImageSamplerDescriptor::linear()
            });
            loaded.sampler_configured[idx] = true;
        }
    }
}

pub struct BuiltChunkMeshes {
    pub asphalt: Option<Mesh>,
    pub yellow: Option<Mesh>,
    pub white: Option<Mesh>,
    pub sidewalk: Option<Mesh>,
    pub trunks: Option<Mesh>,
    pub leaves: Option<Mesh>,
}

struct ChunkBuffers {
    asphalt: MeshAccum,
    yellow: MeshAccum,
    white: MeshAccum,
    sidewalk: MeshAccum,
    trunks: MeshAccum,
    leaves: MeshAccum,
}

impl ChunkBuffers {
    fn new() -> Self {
        Self {
            asphalt: MeshAccum::default(),
            yellow: MeshAccum::default(),
            white: MeshAccum::default(),
            sidewalk: MeshAccum::default(),
            trunks: MeshAccum::default(),
            leaves: MeshAccum::default(),
        }
    }

    fn into_meshes(self) -> BuiltChunkMeshes {
        BuiltChunkMeshes {
            asphalt: (!self.asphalt.is_empty()).then(|| self.asphalt.build_mesh()),
            yellow: (!self.yellow.is_empty()).then(|| self.yellow.build_mesh()),
            white: (!self.white.is_empty()).then(|| self.white.build_mesh()),
            sidewalk: (!self.sidewalk.is_empty()).then(|| self.sidewalk.build_mesh()),
            trunks: (!self.trunks.is_empty()).then(|| self.trunks.build_mesh()),
            leaves: (!self.leaves.is_empty()).then(|| self.leaves.build_mesh()),
        }
    }
}

#[derive(Default)]
struct MeshAccum {
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    uvs: Vec<[f32; 2]>,
    indices: Vec<u32>,
}

impl MeshAccum {
    fn is_empty(&self) -> bool {
        self.indices.is_empty()
    }

    /// Push a horizontal triangle with explicit `+Y` normal and guaranteed CCW winding viewed from `+Y`.
    fn push_triangle_up(&mut self, p0: Vec3, p1: Vec3, p2: Vec3, uvs: [[f32; 2]; 3]) {
        let cross = (p1 - p0).cross(p2 - p0);
        if cross.length_squared() < 1e-10 {
            return;
        }
        let base = self.positions.len() as u32;
        self.positions
            .extend_from_slice(&[p0.to_array(), p1.to_array(), p2.to_array()]);
        let n = [0.0, 1.0, 0.0];
        self.normals.extend_from_slice(&[n, n, n]);
        self.uvs.extend_from_slice(&uvs);
        if cross.y >= 0.0 {
            self.indices.extend_from_slice(&[base, base + 1, base + 2]);
        } else {
            self.indices.extend_from_slice(&[base, base + 2, base + 1]);
        }
    }

    /// Push a horizontal quad with explicit `+Y` normals, custom UVs, and guaranteed CCW winding viewed from `+Y`.
    fn push_quad_up_uv(&mut self, p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3, uvs: [[f32; 2]; 4]) {
        let c1 = (p1 - p0).cross(p2 - p0);
        let c2 = (p2 - p0).cross(p3 - p0);
        if c1.length_squared() < 1e-10 && c2.length_squared() < 1e-10 {
            return;
        }
        let base = self.positions.len() as u32;
        self.positions.extend_from_slice(&[
            p0.to_array(),
            p1.to_array(),
            p2.to_array(),
            p3.to_array(),
        ]);
        let n = [0.0, 1.0, 0.0];
        self.normals.extend_from_slice(&[n, n, n, n]);
        self.uvs.extend_from_slice(&uvs);
        if c1.length_squared() >= 1e-10 {
            if c1.y >= 0.0 {
                self.indices.extend_from_slice(&[base, base + 1, base + 2]);
            } else {
                self.indices.extend_from_slice(&[base, base + 2, base + 1]);
            }
        }
        if c2.length_squared() >= 1e-10 {
            if c2.y >= 0.0 {
                self.indices.extend_from_slice(&[base, base + 2, base + 3]);
            } else {
                self.indices.extend_from_slice(&[base, base + 3, base + 2]);
            }
        }
    }

    fn push_quad_up(&mut self, p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3, u_span: f32, v_span: f32) {
        self.push_quad_up_uv(
            p0,
            p1,
            p2,
            p3,
            [[0.0, 0.0], [u_span, 0.0], [u_span, v_span], [0.0, v_span]],
        );
    }

    fn push_quad_world_uv(&mut self, p0: Vec3, p1: Vec3, p2: Vec3, p3: Vec3, uv_scale: f32) {
        let s = uv_scale.max(0.1);
        self.push_quad_up_uv(
            p0,
            p1,
            p2,
            p3,
            [
                [p0.x / s, -p0.z / s],
                [p1.x / s, -p1.z / s],
                [p2.x / s, -p2.z / s],
                [p3.x / s, -p3.z / s],
            ],
        );
    }

    fn push_tree(&mut self, x: f32, z: f32, scale: f32, is_trunk: bool) {
        if is_trunk {
            let r = 0.22 * scale;
            let h = 2.1 * scale;
            let b = self.positions.len() as u32;
            for side in 0..4usize {
                let a = (side as f32) * FRAC_PI_2;
                let a2 = ((side + 1) as f32) * FRAC_PI_2;
                let c0 = [x + a.cos() * r, 0.0, z + a.sin() * r];
                let c1 = [x + a2.cos() * r, 0.0, z + a2.sin() * r];
                let t0 = [x + a.cos() * r * 0.7, h, z + a.sin() * r * 0.7];
                let t1 = [x + a2.cos() * r * 0.7, h, z + a2.sin() * r * 0.7];
                let n = [a.cos(), 0.2, a.sin()];
                self.positions.extend_from_slice(&[c0, c1, t1, t0]);
                self.normals.extend_from_slice(&[n, n, n, n]);
                self.uvs.extend_from_slice(&[[0.0; 2]; 4]);
                let ib = b + (side as u32) * 4;
                self.indices
                    .extend_from_slice(&[ib, ib + 1, ib + 2, ib, ib + 2, ib + 3]);
            }
        } else {
            // Simple 4-sided pyramid crown at y = 1.8..5.6
            let y0 = 1.7 * scale;
            let y1 = 5.4 * scale;
            let r = 1.75 * scale;
            let b = self.positions.len() as u32;
            let pts = [
                [x - r, y0, z - r],
                [x + r, y0, z - r],
                [x + r, y0, z + r],
                [x - r, y0, z + r],
                [x, y1, z],
            ];
            let n = [0.0, 0.8, 0.6];
            for p in pts {
                self.positions.push(p);
                self.normals.push(n);
                self.uvs.push([0.0, 0.0]);
            }
            for s in 0..4u32 {
                let sn = (s + 1) % 4;
                self.indices.extend_from_slice(&[b + s, b + sn, b + 4]);
            }
        }
    }

    fn build_mesh(self) -> Mesh {
        let mut m = Mesh::new(
            PrimitiveTopology::TriangleList,
            RenderAssetUsages::default(),
        );
        m.insert_attribute(Mesh::ATTRIBUTE_POSITION, self.positions);
        m.insert_attribute(Mesh::ATTRIBUTE_NORMAL, self.normals);
        m.insert_attribute(Mesh::ATTRIBUTE_UV_0, self.uvs);
        m.insert_indices(Indices::U32(self.indices));
        m
    }
}

pub fn build_tiled_plane_mesh(w: f32, d: f32, tile_m: f32) -> Mesh {
    let mut acc = MeshAccum::default();
    let hw = 0.5 * w;
    let hd = 0.5 * d;
    // CCW order viewed from +Y: (-X,+Z) -> (+X,+Z) -> (+X,-Z) -> (-X,-Z)
    acc.push_quad_up(
        Vec3::new(-hw, 0.0, hd),
        Vec3::new(hw, 0.0, hd),
        Vec3::new(hw, 0.0, -hd),
        Vec3::new(-hw, 0.0, -hd),
        w / tile_m,
        d / tile_m,
    );
    acc.build_mesh()
}

fn build_radar_wedge_mesh(range: f32, half_fov: f32) -> Mesh {
    let mut acc = MeshAccum::default();
    let mut prev = Vec3::ZERO;
    let steps = 8usize;
    for k in 0..=steps {
        let ang = -half_fov + (k as f32 / steps as f32) * 2.0 * half_fov;
        let pt = Vec3::new(ang.sin() * range, 0.0, -ang.cos() * range);
        if k > 0 {
            acc.push_triangle_up(Vec3::ZERO, pt, prev, [[0.0, 0.0]; 3]);
        }
        prev = pt;
    }
    acc.build_mesh()
}

#[inline]
fn chunk_coord(wx: f32, wz: f32) -> (i32, i32) {
    (
        (wx / CHUNK_SIZE_M).floor() as i32,
        (wz / CHUNK_SIZE_M).floor() as i32,
    )
}

fn add_strip_segment(
    acc: &mut MeshAccum,
    p0: (f32, f32, f32),
    p1: (f32, f32, f32),
    lat_a: f32,
    lat_b: f32,
    y: f32,
    seg_len: f32,
    uv_scale: f32,
    use_world_uv: bool,
) {
    let (r0x, r0z) = right_vec(p0.2);
    let (r1x, r1z) = right_vec(p1.2);
    let v0 = to_bevy_pos(p0.0 + r0x * lat_a, y, p0.1 + r0z * lat_a);
    let v1 = to_bevy_pos(p0.0 + r0x * lat_b, y, p0.1 + r0z * lat_b);
    let v2 = to_bevy_pos(p1.0 + r1x * lat_b, y, p1.1 + r1z * lat_b);
    let v3 = to_bevy_pos(p1.0 + r1x * lat_a, y, p1.1 + r1z * lat_a);
    if use_world_uv {
        acc.push_quad_world_uv(v0, v1, v2, v3, uv_scale);
    } else {
        acc.push_quad_up(
            v0,
            v1,
            v2,
            v3,
            ((lat_b - lat_a) / uv_scale).abs(),
            seg_len / uv_scale,
        );
    }
}

fn add_line_polyline(
    chunks: &mut HashMap<(i32, i32), ChunkBuffers>,
    pts: &[[f32; 2]],
    half_w: f32,
    lat_offset: f32,
    y: f32,
    dashed: bool,
    is_yellow: bool,
    is_curb: bool,
) {
    let mut dist_acc = 0.0f32;
    for w in pts.windows(2) {
        let dx = w[1][0] - w[0][0];
        let dz = w[1][1] - w[0][1];
        let seg_len = (dx * dx + dz * dz).sqrt();
        if seg_len < 0.05 {
            continue;
        }
        let prev_acc = dist_acc;
        dist_acc += seg_len;
        if dashed && ((prev_acc / 3.5) as i32) % 2 != 0 {
            continue;
        }
        let rx = dz / seg_len;
        let rz = -dx / seg_len;
        let p0 = to_bevy_pos(
            w[0][0] + rx * (lat_offset - half_w),
            y,
            w[0][1] + rz * (lat_offset - half_w),
        );
        let p1 = to_bevy_pos(
            w[0][0] + rx * (lat_offset + half_w),
            y,
            w[0][1] + rz * (lat_offset + half_w),
        );
        let p2 = to_bevy_pos(
            w[1][0] + rx * (lat_offset + half_w),
            y,
            w[1][1] + rz * (lat_offset + half_w),
        );
        let p3 = to_bevy_pos(
            w[1][0] + rx * (lat_offset - half_w),
            y,
            w[1][1] + rz * (lat_offset - half_w),
        );
        let key = chunk_coord(0.5 * (w[0][0] + w[1][0]), 0.5 * (w[0][1] + w[1][1]));
        let buf = chunks.entry(key).or_insert_with(ChunkBuffers::new);
        let acc = if is_curb {
            &mut buf.sidewalk
        } else if is_yellow {
            &mut buf.yellow
        } else {
            &mut buf.white
        };
        if is_curb {
            acc.push_quad_world_uv(p0, p1, p2, p3, 8.0);
        } else {
            acc.push_quad_up(p0, p1, p2, p3, 1.0, seg_len / 6.0);
        }
    }
}

fn push_crosswalk_zebra_bars(
    acc: &mut MeshAccum,
    a0: [f32; 2],
    a1: [f32; 2],
    b0: [f32; 2],
    b1: [f32; 2],
    y: f32,
) {
    let len_a = ((a1[0] - a0[0]).powi(2) + (a1[1] - a0[1]).powi(2)).sqrt();
    let len_b = ((b1[0] - b0[0]).powi(2) + (b1[1] - b0[1]).powi(2)).sqrt();
    let span = 0.5 * (len_a + len_b);
    if span < 0.8 {
        return;
    }
    let pitch = 1.25f32;
    let n = ((span / pitch).floor() as usize).max(2);
    for i in 0..n {
        let t0 = (i as f32 + 0.22) / n as f32;
        let t1 = (i as f32 + 0.72) / n as f32;
        let q0 = [a0[0] + (a1[0] - a0[0]) * t0, a0[1] + (a1[1] - a0[1]) * t0];
        let q1 = [a0[0] + (a1[0] - a0[0]) * t1, a0[1] + (a1[1] - a0[1]) * t1];
        let q2 = [b0[0] + (b1[0] - b0[0]) * t1, b0[1] + (b1[1] - b0[1]) * t1];
        let q3 = [b0[0] + (b1[0] - b0[0]) * t0, b0[1] + (b1[1] - b0[1]) * t0];
        acc.push_quad_up(
            to_bevy_pos(q0[0], y, q0[1]),
            to_bevy_pos(q1[0], y, q1[1]),
            to_bevy_pos(q2[0], y, q2[1]),
            to_bevy_pos(q3[0], y, q3[1]),
            1.0,
            1.0,
        );
    }
}

fn push_waymo_crosswalk(chunks: &mut HashMap<(i32, i32), ChunkBuffers>, poly: &[[f32; 2]], y: f32) {
    if poly.len() < 3 {
        return;
    }
    let cx = poly.iter().map(|p| p[0]).sum::<f32>() / poly.len() as f32;
    let cz = poly.iter().map(|p| p[1]).sum::<f32>() / poly.len() as f32;
    let buf = chunks.entry(chunk_coord(cx, cz)).or_insert_with(ChunkBuffers::new);

    if poly.len() == 4 {
        let d01 = ((poly[1][0] - poly[0][0]).powi(2) + (poly[1][1] - poly[0][1]).powi(2)).sqrt();
        let d12 = ((poly[2][0] - poly[1][0]).powi(2) + (poly[2][1] - poly[1][1]).powi(2)).sqrt();
        if d01 >= d12 {
            push_crosswalk_zebra_bars(&mut buf.white, poly[0], poly[1], poly[3], poly[2], y);
        } else {
            push_crosswalk_zebra_bars(&mut buf.white, poly[1], poly[2], poly[0], poly[3], y);
        }
        return;
    }

    if poly.len() >= 6 && poly.len() % 2 == 0 {
        let half = poly.len() / 2;
        for k in 0..(half - 1) {
            let a0 = poly[k];
            let a1 = poly[k + 1];
            let b0 = poly[poly.len() - 1 - k];
            let b1 = poly[poly.len() - 2 - k];
            let seg = ((a1[0] - a0[0]).powi(2) + (a1[1] - a0[1]).powi(2)).sqrt();
            if seg >= 1.2 {
                push_crosswalk_zebra_bars(&mut buf.white, a0, a1, b0, b1, y);
            } else {
                buf.white.push_quad_up(
                    to_bevy_pos(a0[0], y, a0[1]),
                    to_bevy_pos(a1[0], y, a1[1]),
                    to_bevy_pos(b1[0], y, b1[1]),
                    to_bevy_pos(b0[0], y, b0[1]),
                    1.0,
                    1.0,
                );
            }
        }
        return;
    }

    let c_pos = to_bevy_pos(cx, y, cz);
    for i in 0..poly.len() {
        let p0 = poly[i];
        let p1 = poly[(i + 1) % poly.len()];
        buf.white.push_triangle_up(
            c_pos,
            to_bevy_pos(p0[0], y, p0[1]),
            to_bevy_pos(p1[0], y, p1[1]),
            [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]],
        );
    }
}

fn push_axis_aligned_rect(
    acc: &mut MeshAccum,
    x0: f32,
    x1: f32,
    z0: f32,
    z1: f32,
    y: f32,
    uv_scale: f32,
) {
    let min_x = x0.min(x1);
    let max_x = x0.max(x1);
    let min_z = z0.min(z1);
    let max_z = z0.max(z1);
    // In Bevy (+X, +Y, -Z): QNX +Z maps to -Z in Bevy, so (-Z_qnx -> +Z_bevy).
    // CCW viewed from +Y: (min_x, -min_z) -> (max_x, -min_z) -> (max_x, -max_z) -> (min_x, -max_z)
    acc.push_quad_world_uv(
        to_bevy_pos(min_x, y, min_z),
        to_bevy_pos(max_x, y, min_z),
        to_bevy_pos(max_x, y, max_z),
        to_bevy_pos(min_x, y, max_z),
        uv_scale,
    );
}

fn push_signal_intersection_geometry(
    buf: &mut ChunkBuffers,
    cx: f32,
    cz: f32,
) {
    let road_hw = 10.5f32;
    let box_hs = INTERSECTION_HALF_SIZE_M; // 18.0
    let curb_r_inner = box_hs - road_hw; // 7.5
    let curb_r_outer = (curb_r_inner - 1.95).max(3.5); // 5.55

    // Non-overlapping cross-shaped asphalt apron
    push_axis_aligned_rect(&mut buf.asphalt, cx - road_hw, cx + road_hw, cz - road_hw, cz + road_hw, Y_ASPHALT, 12.0);
    push_axis_aligned_rect(&mut buf.asphalt, cx - road_hw, cx + road_hw, cz + road_hw, cz + box_hs, Y_ASPHALT, 12.0);
    push_axis_aligned_rect(&mut buf.asphalt, cx - road_hw, cx + road_hw, cz - box_hs, cz - road_hw, Y_ASPHALT, 12.0);
    push_axis_aligned_rect(&mut buf.asphalt, cx + road_hw, cx + box_hs, cz - road_hw, cz + road_hw, Y_ASPHALT, 12.0);
    push_axis_aligned_rect(&mut buf.asphalt, cx - box_hs, cx - road_hw, cz - road_hw, cz + road_hw, Y_ASPHALT, 12.0);

    // 4 curved right-turn corner fillets (asphalt at Y_ASPHALT) + curved corner curbs (Y_CURB)
    let arc_segs = 6usize;
    for &(sx, sz, a_start) in &[
        (1.0f32, 1.0f32, PI),             // NE corner (cx+18, cz+18): sweep PI -> 1.5*PI
        (-1.0, 1.0, 1.5 * PI),            // NW corner (cx-18, cz+18): sweep 1.5*PI -> 2*PI
        (-1.0, -1.0, 0.0),                // SW corner (cx-18, cz-18): sweep 0 -> 0.5*PI
        (1.0, -1.0, 0.5 * PI),            // SE corner (cx+18, cz-18): sweep 0.5*PI -> PI
    ] {
        let corner_x = cx + sx * box_hs;
        let corner_z = cz + sz * box_hs;
        let inner_pt = to_bevy_pos(cx + sx * road_hw, Y_ASPHALT, cz + sz * road_hw);
        for k in 0..arc_segs {
            let t0 = a_start + (k as f32 / arc_segs as f32) * FRAC_PI_2;
            let t1 = a_start + ((k + 1) as f32 / arc_segs as f32) * FRAC_PI_2;
            let p0_x = corner_x + t0.cos() * curb_r_inner;
            let p0_z = corner_z + t0.sin() * curb_r_inner;
            let p1_x = corner_x + t1.cos() * curb_r_inner;
            let p1_z = corner_z + t1.sin() * curb_r_inner;
            let a0 = to_bevy_pos(p0_x, Y_ASPHALT, p0_z);
            let a1 = to_bevy_pos(p1_x, Y_ASPHALT, p1_z);
            buf.asphalt.push_triangle_up(
                inner_pt,
                a0,
                a1,
                [
                    [inner_pt.x / 12.0, -inner_pt.z / 12.0],
                    [a0.x / 12.0, -a0.z / 12.0],
                    [a1.x / 12.0, -a1.z / 12.0],
                ],
            );

            let c0_in = to_bevy_pos(p0_x, Y_CURB, p0_z);
            let c1_in = to_bevy_pos(p1_x, Y_CURB, p1_z);
            let c0_out = to_bevy_pos(
                corner_x + t0.cos() * curb_r_outer,
                Y_CURB,
                corner_z + t0.sin() * curb_r_outer,
            );
            let c1_out = to_bevy_pos(
                corner_x + t1.cos() * curb_r_outer,
                Y_CURB,
                corner_z + t1.sin() * curb_r_outer,
            );
            buf.sidewalk.push_quad_world_uv(c0_in, c1_in, c1_out, c0_out, 8.0);
        }
    }

    // Zebra crosswalks on all 4 arms + solid white stop bars on all 4 inbound carriageways
    let headings = [0.0f32, FRAC_PI_2, PI, -FRAC_PI_2];
    for &out_h in &headings {
        let (fx, fz) = (out_h.sin(), out_h.cos());
        let (rx, rz) = right_vec(out_h);

        // Crosswalk from d=14.4 to d=17.4 across full road [-9.8..+9.8]
        let cw_a0 = [cx + fx * 14.4 - rx * 9.8, cz + fz * 14.4 - rz * 9.8];
        let cw_a1 = [cx + fx * 14.4 + rx * 9.8, cz + fz * 14.4 + rz * 9.8];
        let cw_b0 = [cx + fx * 17.4 - rx * 9.8, cz + fz * 17.4 - rz * 9.8];
        let cw_b1 = [cx + fx * 17.4 + rx * 9.8, cz + fz * 17.4 + rz * 9.8];
        push_crosswalk_zebra_bars(&mut buf.white, cw_a0, cw_a1, cw_b0, cw_b1, Y_MARKING);

        // Inbound white stop bar at d = 19.0..19.4 across inbound lanes [-10.2..-0.25]
        let sb0 = to_bevy_pos(cx + fx * 19.0 - rx * 10.2, Y_MARKING, cz + fz * 19.0 - rz * 10.2);
        let sb1 = to_bevy_pos(cx + fx * 19.0 - rx * 0.25, Y_MARKING, cz + fz * 19.0 - rz * 0.25);
        let sb2 = to_bevy_pos(cx + fx * 19.4 - rx * 0.25, Y_MARKING, cz + fz * 19.4 - rz * 0.25);
        let sb3 = to_bevy_pos(cx + fx * 19.4 - rx * 10.2, Y_MARKING, cz + fz * 19.4 - rz * 10.2);
        buf.white.push_quad_up(sb0, sb1, sb2, sb3, 1.0, 1.0);
    }
}

pub fn build_network_chunk_meshes(net: &RoadNetwork) -> HashMap<(i32, i32), BuiltChunkMeshes> {
    let mut chunks: HashMap<(i32, i32), ChunkBuffers> = HashMap::new();
    let mut tree_cells: HashSet<(i32, i32)> = HashSet::new();

    if net.is_single_lane_hd {
        // Waymo HD urban road geometry
        for edge in &net.edges {
            let step_m = 4.5f32;
            let n = ((edge.total_length / step_m).ceil() as usize).max(2);
            let ds = edge.total_length / n as f32;
            let mut prev = edge.sample_ref(0.0);
            for k in 1..=n {
                let s = (k as f32 / n as f32) * edge.total_length;
                let cur = edge.sample_ref(s);
                let mx = 0.5 * (prev.0 + cur.0);
                let mz = 0.5 * (prev.1 + cur.1);
                let buf = chunks
                    .entry(chunk_coord(mx, mz))
                    .or_insert_with(ChunkBuffers::new);
                add_strip_segment(
                    &mut buf.asphalt,
                    (prev.0, prev.1, prev.2),
                    (cur.0, cur.1, cur.2),
                    -2.2,
                    2.2,
                    Y_ASPHALT,
                    ds,
                    12.0,
                    true,
                );
                prev = cur;
            }
        }

        if let Some(ref wv) = net.waymo_visuals {
            for rl in &wv.road_lines {
                match rl.line_type.as_str() {
                    "DOUBLE_YELLOW" => {
                        add_line_polyline(&mut chunks, &rl.polyline, 0.06, -0.10, Y_MARKING, false, true, false);
                        add_line_polyline(&mut chunks, &rl.polyline, 0.06, 0.10, Y_MARKING, false, true, false);
                    }
                    "SOLID_YELLOW" => {
                        add_line_polyline(&mut chunks, &rl.polyline, 0.09, 0.0, Y_MARKING, false, true, false);
                    }
                    "BROKEN_WHITE" => {
                        add_line_polyline(&mut chunks, &rl.polyline, 0.08, 0.0, Y_MARKING, true, false, false);
                    }
                    "SOLID_WHITE" => {
                        add_line_polyline(&mut chunks, &rl.polyline, 0.09, 0.0, Y_MARKING, false, false, false);
                    }
                    "MEDIAN" | "BOUNDARY" => {
                        add_line_polyline(&mut chunks, &rl.polyline, 0.55, 0.0, Y_CURB, false, false, true);
                    }
                    _ => {}
                }
            }

            // Zebra Crosswalks from Waymo polygons
            for cw in &wv.crosswalks {
                push_waymo_crosswalk(&mut chunks, &cw.polygon, Y_MARKING);
            }
        }
    } else {
        // Procedural Mega10km Multi-Lane Highway & City Blvd Network
        for edge in &net.edges {
            if !edge.feature.is_physical_corridor()
                && edge.feature != RoadFeatureKind::RoundaboutRing
                && edge.feature != RoadFeatureKind::RoundaboutFlare
            {
                continue;
            }
            let step_m = if edge.pieces.len() == 1 && edge.total_length > 220.0 {
                6.0
            } else {
                5.0
            };
            let n = ((edge.total_length / step_m).ceil() as usize).max(2);
            let ds = edge.total_length / n as f32;
            let mut prev = edge.sample_ref(0.0);

            for k in 1..=n {
                let s = (k as f32 / n as f32) * edge.total_length;
                let cur = edge.sample_ref(s);
                let mx = 0.5 * (prev.0 + cur.0);
                let mz = 0.5 * (prev.1 + cur.1);
                let buf = chunks
                    .entry(chunk_coord(mx, mz))
                    .or_insert_with(ChunkBuffers::new);

                let p0 = (prev.0, prev.1, prev.2);
                let p1 = (cur.0, cur.1, cur.2);

                // Main 3-lane carriageway surface (y=0.02) + outer curb/shoulder (y=0.00)
                add_strip_segment(&mut buf.asphalt, p0, p1, -5.25, 5.25, Y_ASPHALT, ds, 12.0, true);
                add_strip_segment(&mut buf.sidewalk, p0, p1, 5.25, 7.20, Y_CURB, ds, 8.0, true);
                // Solid white outer edge line (y=0.05)
                add_strip_segment(&mut buf.white, p0, p1, 5.06, 5.22, Y_MARKING, ds, 6.0, false);

                if edge.feature != RoadFeatureKind::RoundaboutFlare {
                    // Double yellow centerline divider (-5.20..-5.06 leaves crisp dark median gap across -5.25 spine)
                    add_strip_segment(&mut buf.yellow, p0, p1, -5.20, -5.06, Y_MARKING, ds, 6.0, false);
                    if k % 2 == 0 {
                        add_strip_segment(&mut buf.white, p0, p1, -1.82, -1.68, Y_MARKING, ds, 6.0, false);
                        add_strip_segment(&mut buf.white, p0, p1, 1.68, 1.82, Y_MARKING, ds, 6.0, false);
                    }
                }

                // Stylized 3D roadside trees spaced cleanly beyond curb (+11.8 m)
                if edge.feature.is_physical_corridor()
                    && k % 9 == 0
                    && s > 28.0
                    && s < edge.total_length - 28.0
                {
                    let (ux, uz) = right_vec(cur.2);
                    let tx = cur.0 + ux * 11.8;
                    let tz = cur.1 + uz * 11.8;
                    let cell = ((tx / 22.0).round() as i32, (tz / 22.0).round() as i32);
                    let near_junction = net.junctions.iter().any(|j| {
                        ((tx - j.center_x).powi(2) + (tz - j.center_z).powi(2)).sqrt() < 42.0
                    });
                    if !near_junction && tree_cells.insert(cell) {
                        let scale = 0.85 + ((edge.id * 17 + k) % 5) as f32 * 0.12;
                        let tbuf = chunks.entry(chunk_coord(tx, tz)).or_insert_with(ChunkBuffers::new);
                        let bpt = to_bevy_pos(tx, 0.0, tz);
                        tbuf.trunks.push_tree(bpt.x, bpt.z, scale, true);
                        tbuf.leaves.push_tree(bpt.x, bpt.z, scale, false);
                    }
                }

                prev = cur;
            }
        }

        // Intersection aprons, zebra crosswalks, stop bars, and roundabout central islands
        for j in &net.junctions {
            let buf = chunks
                .entry(chunk_coord(j.center_x, j.center_z))
                .or_insert_with(ChunkBuffers::new);
            match j.kind {
                JunctionType::Signal4Way => {
                    push_signal_intersection_geometry(buf, j.center_x, j.center_z);
                }
                JunctionType::Roundabout => {
                    let r_inner = 20.6f32;
                    let r_outer = 22.85f32;
                    let segs = 24usize;
                    let center_pt = to_bevy_pos(j.center_x, Y_CURB + 0.08, j.center_z);
                    for s in 0..segs {
                        let a0 = (s as f32 / segs as f32) * std::f32::consts::TAU;
                        let a1 = ((s + 1) as f32 / segs as f32) * std::f32::consts::TAU;
                        let p0_in = to_bevy_pos(
                            j.center_x + a0.cos() * r_inner,
                            Y_CURB,
                            j.center_z + a0.sin() * r_inner,
                        );
                        let p1_in = to_bevy_pos(
                            j.center_x + a1.cos() * r_inner,
                            Y_CURB,
                            j.center_z + a1.sin() * r_inner,
                        );
                        let p0_out = to_bevy_pos(
                            j.center_x + a0.cos() * r_outer,
                            Y_CURB,
                            j.center_z + a0.sin() * r_outer,
                        );
                        let p1_out = to_bevy_pos(
                            j.center_x + a1.cos() * r_outer,
                            Y_CURB,
                            j.center_z + a1.sin() * r_outer,
                        );
                        buf.sidewalk.push_quad_world_uv(p0_in, p0_out, p1_out, p1_in, 8.0);
                        buf.leaves.push_triangle_up(
                            center_pt,
                            p1_in,
                            p0_in,
                            [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]],
                        );
                    }
                }
            }
        }
    }

    chunks
        .into_iter()
        .map(|(k, buf)| (k, buf.into_meshes()))
        .collect()
}

fn spawn_chunk_mesh(
    parent: &mut ChildBuilder,
    meshes: &mut Assets<Mesh>,
    mesh: Mesh,
    material: Handle<StandardMaterial>,
) {
    let aabb = mesh.compute_aabb().map(|mut b| {
        b.half_extents.y = b.half_extents.y.max(0.25);
        b
    });
    let mut ec = parent.spawn((Mesh3d(meshes.add(mesh)), MeshMaterial3d(material)));
    if let Some(b) = aabb {
        ec.insert(b);
    }
}

fn rebuild_static_world_on_map_change(
    mut commands: Commands,
    world_res: Res<SimWorldRes>,
    loaded: Res<LoadedAssets>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut pools: ResMut<DynamicPools>,
    old_chunks: Query<Entity, With<RoadChunk>>,
) {
    let world = &world_res.0;
    if pools.loaded_map_generation == world.map_generation {
        return;
    }

    // Clear previous static chunks & pooled traffic light/cone/NPC entities on map rollover
    for e in &old_chunks {
        commands.entity(e).despawn_recursive();
    }
    for (_, (e, _)) in pools.npcs.drain() {
        commands.entity(e).despawn_recursive();
    }
    for (_, e) in pools.peds.drain() {
        commands.entity(e).despawn_recursive();
    }
    for (_, e) in pools.cyclists.drain() {
        commands.entity(e).despawn_recursive();
    }
    for e in pools.cones.drain(..) {
        commands.entity(e).despawn_recursive();
    }
    for (e, _) in pools.signals.drain(..) {
        commands.entity(e).despawn_recursive();
    }

    let chunks = build_network_chunk_meshes(&world.net);
    for ((gx, gz), built) in chunks {
        let cx = (gx as f32 + 0.5) * CHUNK_SIZE_M;
        let cz = (gz as f32 + 0.5) * CHUNK_SIZE_M;
        commands
            .spawn((
                RoadChunk {
                    center_x: cx,
                    center_z: cz,
                    generation: world.map_generation,
                },
                Transform::IDENTITY,
                Visibility::Visible,
            ))
            .with_children(|parent| {
                if let Some(m) = built.asphalt {
                    spawn_chunk_mesh(parent, &mut meshes, m, loaded.mat_asphalt.clone());
                }
                if let Some(m) = built.yellow {
                    spawn_chunk_mesh(parent, &mut meshes, m, loaded.mat_yellow_line.clone());
                }
                if let Some(m) = built.white {
                    spawn_chunk_mesh(parent, &mut meshes, m, loaded.mat_white_line.clone());
                }
                if let Some(m) = built.sidewalk {
                    spawn_chunk_mesh(parent, &mut meshes, m, loaded.mat_sidewalk.clone());
                }
                if let Some(m) = built.trunks {
                    spawn_chunk_mesh(parent, &mut meshes, m, loaded.mat_tree_trunk.clone());
                }
                if let Some(m) = built.leaves {
                    spawn_chunk_mesh(parent, &mut meshes, m, loaded.mat_tree_leaf.clone());
                }
            });
    }

    pools.loaded_map_generation = world.map_generation;
    pools.cam_initialized = false;
}

fn spawn_npc_vehicle_gltf(
    commands: &mut Commands,
    loaded: &LoadedAssets,
    class: VehicleClass,
) -> Entity {
    let spec = spec_for_class(Some(class));
    let (chassis, tire_f, tire_b) = match class {
        VehicleClass::Sedan => (
            loaded.sedan_chassis.clone(),
            loaded.sedan_tire_f.clone(),
            loaded.sedan_tire_b.clone(),
        ),
        VehicleClass::Suv => (
            loaded.suv_chassis.clone(),
            loaded.suv_tire_f.clone(),
            loaded.suv_tire_b.clone(),
        ),
        VehicleClass::Truck => (
            loaded.truck_chassis.clone(),
            loaded.truck_tire_f.clone(),
            loaded.truck_tire_b.clone(),
        ),
    };

    commands
        .spawn((Transform::IDENTITY, Visibility::Visible))
        .with_children(|parent| {
            parent.spawn((
                SceneRoot(chassis),
                Transform::from_translation(spec.chassis_offset)
                    .with_scale(Vec3::splat(spec.chassis_scale)),
            ));
            for &(is_left, x, z, ref th) in &[
                (false, spec.lateral_x, spec.front_wheel_z, tire_f.clone()),
                (true, -spec.lateral_x, spec.front_wheel_z, tire_f),
                (false, spec.lateral_x, spec.rear_wheel_z, tire_b.clone()),
                (true, -spec.lateral_x, spec.rear_wheel_z, tire_b),
            ] {
                let rot = if is_left {
                    Quat::from_rotation_y(PI)
                } else {
                    Quat::IDENTITY
                };
                parent.spawn((
                    SceneRoot(th.clone()),
                    Transform::from_xyz(x, spec.tire_radius, z).with_rotation(rot),
                ));
            }
        })
        .id()
}

fn sync_ego_lights_and_overlays(
    time: Res<Time>,
    world_res: Res<SimWorldRes>,
    mut q_lights: ParamSet<(
        Query<&mut Visibility, With<EgoBrakeLight>>,
        Query<(&EgoTurnSignal, &mut Visibility)>,
        Query<&mut Visibility, With<EgoOverlay2D>>,
        Query<(&EgoBsmArc, &mut Visibility)>,
    )>,
) {
    let world = &world_res.0;
    let now_s = time.elapsed_secs_f64();

    let brake_vis = if world.last_adas.brake_lights || world.last_adas.brake > 0.08 || world.is_arrived_point_b() {
        Visibility::Visible
    } else {
        Visibility::Hidden
    };
    for mut v in &mut q_lights.p0() {
        *v = brake_vis;
    }

    let blink_on = ((now_s * 3.0) as u64) % 2 == 0;
    for (ts, mut v) in &mut q_lights.p1() {
        let active = if ts.is_left {
            world.last_adas.left_turn_signal || world.last_adas.hazard_lights
        } else {
            world.last_adas.right_turn_signal || world.last_adas.hazard_lights
        };
        *v = if blink_on && active {
            Visibility::Visible
        } else {
            Visibility::Hidden
        };
    }

    let is_2d = world.config.view == ViewMode::View2D;
    for mut v in &mut q_lights.p2() {
        *v = if is_2d { Visibility::Visible } else { Visibility::Hidden };
    }
    for (bsm, mut v) in &mut q_lights.p3() {
        let warn = if bsm.is_left {
            world.last_adas.left_mirror_blind_spot
        } else {
            world.last_adas.right_mirror_blind_spot
        };
        *v = if warn { Visibility::Visible } else { Visibility::Hidden };
    }
}

pub fn build_fsd_ribbon_mesh(world: &SimWorld) -> Mesh {
    let mut acc = MeshAccum::default();
    if !world.active_edges.is_empty() {
        let mut cursor = world.route_cursor;
        let mut s_cur = world.current_s_on_edge;
        let target_lat = if world.net.is_single_lane_hd {
            world.last_adas.lateral_nudge
        } else {
            (world.last_cue.current_lane as f32 - 1.0) * LANE_WIDTH_M + world.last_adas.lateral_nudge
        };
        let mut remaining = if let Some(ref p2p) = world.p2p {
            if p2p.arrived {
                2.0
            } else {
                world.last_cue.dist_to_goal.clamp(4.0, 58.0)
            }
        } else {
            58.0
        };
        let mut prev: Option<(Vec3, Vec3)> = None;
        let half_w = 0.58f32;
        while remaining >= 0.0 && cursor < world.active_edges.len() {
            let e = &world.net.edges[world.active_edges[cursor]];
            while s_cur <= e.total_length {
                let (px, pz, ph, _) = e.sample_at(s_cur, target_lat);
                let (rx, rz) = right_vec(ph);
                let pl = to_bevy_pos(px - rx * half_w, Y_FSD_RIBBON, pz - rz * half_w);
                let pr = to_bevy_pos(px + rx * half_w, Y_FSD_RIBBON, pz + rz * half_w);
                if let Some((al, ar)) = prev {
                    acc.push_quad_up(al, ar, pr, pl, 1.0, 1.0);
                }
                prev = Some((pl, pr));
                if remaining <= 0.05 {
                    remaining = -1.0;
                    break;
                }
                let step = remaining.min(3.0);
                s_cur += step;
                remaining -= step;
            }
            s_cur -= e.total_length;
            cursor += 1;
        }
    }
    acc.build_mesh()
}

#[allow(clippy::too_many_arguments)]
fn sync_ego_and_fsd_ribbon(
    time: Res<Time>,
    world_res: Res<SimWorldRes>,
    loaded: Res<LoadedAssets>,
    ego_ready: Option<Res<EgoAssetsReady>>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    mut pools: ResMut<DynamicPools>,
    mut q_entities: ParamSet<(
        Query<&mut Transform, With<EgoRoot>>,
        Query<(&EgoWheel, &mut Transform)>,
        Query<(&mut Transform, &mut Visibility), With<StopBarEntity>>,
        Query<(&mut Transform, &mut Visibility), With<GoalBeaconEntity>>,
    )>,
) {
    let world = &world_res.0;
    let dt = time.delta_secs().min(0.05);
    let is_ready = ego_ready.as_ref().map(|r| r.0).unwrap_or(true);
    let ex = world.ego.x;
    let ez = world.ego.z;

    if let Ok(mut tf) = q_entities.p0().get_single_mut() {
        tf.translation = to_bevy_pos(ex, 0.0, ez);
        tf.rotation = Quat::from_rotation_y(-world.ego.heading);
    }
    if is_ready && !world.paused {
        pools.wheel_spin_rad += (world.ego.speed / 0.313) * dt;
    }
    for (ew, mut wtf) in &mut q_entities.p1() {
        let steer = if ew.is_front { -world.ego.steer_angle } else { 0.0 };
        let roll = if ew.is_left { pools.wheel_spin_rad } else { -pools.wheel_spin_rad };
        wtf.rotation = Quat::from_rotation_y(steer) * Quat::from_rotation_x(roll);
    }

    // Glowing 3D FSD Trajectory Ribbon
    if let Some(ref rib_h) = pools.ribbon_mesh {
        if let Some(mesh) = meshes.get_mut(rib_h) {
            *mesh = build_fsd_ribbon_mesh(world);
        }
        if let Some(mat) = materials.get_mut(&loaded.mat_ribbon) {
            if world.last_adas.drive_mode == 5
                || world
                    .perception
                    .last_signal_hud
                    .map(|s| s.color == LightColor::Red && s.distance_m < 32.0)
                    .unwrap_or(false)
            {
                mat.base_color = Color::srgba(1.0, 0.22, 0.18, 0.88);
                mat.emissive = LinearRgba::rgb(2.2, 0.25, 0.15);
            } else if matches!(world.last_adas.drive_mode, 2 | 3 | 4) {
                mat.base_color = Color::srgba(1.0, 0.72, 0.16, 0.85);
                mat.emissive = LinearRgba::rgb(1.6, 0.95, 0.1);
            } else {
                mat.base_color = Color::srgba(0.18, 0.72, 1.0, 0.85);
                mat.emissive = LinearRgba::rgb(0.15, 0.75, 1.4);
            }
        }
    }

    if let Ok((mut stf, mut svis)) = q_entities.p2().get_single_mut() {
        if let Some(ref bar) = world.perception.last_stop_line {
            let sig_h = world
                .traffic
                .iter_signals()
                .min_by(|a, b| {
                    let da = (a.0.stop_x - bar.x).powi(2) + (a.0.stop_z - bar.z).powi(2);
                    let db = (b.0.stop_x - bar.x).powi(2) + (b.0.stop_z - bar.z).powi(2);
                    da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
                })
                .map(|(a, _, _)| a.heading)
                .unwrap_or(world.ego.heading);
            stf.translation = to_bevy_pos(bar.x, Y_STOP_BAR, bar.z);
            stf.rotation = Quat::from_rotation_y(-sig_h);
            *svis = Visibility::Visible;
        } else {
            *svis = Visibility::Hidden;
        }
    }
    if let Ok((mut gtf, mut gvis)) = q_entities.p3().get_single_mut() {
        if let Some(ref p2p) = world.p2p {
            gtf.translation = to_bevy_pos(p2p.goal_world.0, 3.25, p2p.goal_world.1);
            *gvis = Visibility::Visible;
        } else {
            *gvis = Visibility::Hidden;
        }
    }
}

fn build_lidar_scan_mesh(world: &SimWorld) -> Mesh {
    let mut positions: Vec<[f32; 3]> = Vec::with_capacity(LIDAR_RAY_COUNT * 4);
    let mut normals: Vec<[f32; 3]> = Vec::with_capacity(LIDAR_RAY_COUNT * 4);
    let mut colors: Vec<[f32; 4]> = Vec::with_capacity(LIDAR_RAY_COUNT * 4);
    let mut indices: Vec<u32> = Vec::with_capacity(LIDAR_RAY_COUNT * 4);

    let y_ray = 0.72;
    let origin = to_bevy_pos(world.ego.x, y_ray, world.ego.z);
    let sin_h = world.ego.heading.sin();
    let cos_h = world.ego.heading.cos();

    for i in 0..LIDAR_RAY_COUNT {
        let (df, dl) = world.lidar.ray_dir(i);
        let dir_x = df * sin_h + dl * cos_h;
        let dir_z = df * cos_h - dl * sin_h;
        let r_m = world.last_lidar.ranges_m[i];

        if r_m.is_finite() {
            let hit = to_bevy_pos(world.ego.x + dir_x * r_m, y_ray, world.ego.z + dir_z * r_m);
            let col = if r_m < LIDAR_CLOSE_ALERT_M {
                [1.0, 0.14, 0.12, 0.92] // Critical close return (< 15 m) -> Red
            } else {
                [0.06, 0.95, 0.68, 0.68] // Normal return -> Cyan-Green
            };
            let base = positions.len() as u32;
            positions.push([origin.x, origin.y, origin.z]);
            positions.push([hit.x, hit.y, hit.z]);
            // Crisp vertical hit marker tick (+0.45 m) for clear visibility in 3D & 2D views
            positions.push([hit.x, y_ray - 0.15, hit.z]);
            positions.push([hit.x, y_ray + 0.40, hit.z]);
            normals.extend_from_slice(&[[0.0, 1.0, 0.0]; 4]);
            colors.extend_from_slice(&[col, col, col, col]);
            indices.extend_from_slice(&[base, base + 1, base + 2, base + 3]);
        } else if (i & 1) == 0 {
            // Subtle alternate sweep ring guides out to 14 m when no return is present
            let tip = to_bevy_pos(world.ego.x + dir_x * 14.0, y_ray, world.ego.z + dir_z * 14.0);
            let col = [0.10, 0.68, 0.85, 0.14];
            let base = positions.len() as u32;
            positions.push([origin.x, origin.y, origin.z]);
            positions.push([tip.x, tip.y, tip.z]);
            normals.extend_from_slice(&[[0.0, 1.0, 0.0]; 2]);
            colors.extend_from_slice(&[col, col]);
            indices.extend_from_slice(&[base, base + 1]);
        }
    }

    let mut mesh = Mesh::new(PrimitiveTopology::LineList, RenderAssetUsages::default());
    mesh.insert_attribute(Mesh::ATTRIBUTE_POSITION, positions);
    mesh.insert_attribute(Mesh::ATTRIBUTE_NORMAL, normals);
    mesh.insert_attribute(Mesh::ATTRIBUTE_COLOR, colors);
    mesh.insert_indices(Indices::U32(indices));
    mesh
}

fn sync_lidar_visuals(
    world_res: Res<SimWorldRes>,
    pools: Res<DynamicPools>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut q_lidar: Query<&mut Visibility, With<LidarScanEntity>>,
) {
    let world = &world_res.0;
    let Ok(mut vis) = q_lidar.get_single_mut() else {
        return;
    };
    if !world.config.show_lidar {
        *vis = Visibility::Hidden;
        return;
    }
    *vis = Visibility::Visible;
    if let Some(ref handle) = pools.lidar_mesh {
        if let Some(mesh) = meshes.get_mut(handle) {
            *mesh = build_lidar_scan_mesh(world);
        }
    }
}

fn sync_npcs_peds_cyclists(
    mut commands: Commands,
    world_res: Res<SimWorldRes>,
    loaded: Res<LoadedAssets>,
    mut pools: ResMut<DynamicPools>,
    mut q_tf: Query<&mut Transform>,
) {
    let world = &world_res.0;
    let ex = world.ego.x;
    let ez = world.ego.z;

    let mut active_npc_ids = HashSet::with_capacity(world.traffic.vehicles.len());
    for v in &world.traffic.vehicles {
        if (v.x - ex).powi(2) + (v.z - ez).powi(2) > VISIBILITY_RADIUS_M * VISIBILITY_RADIUS_M {
            continue;
        }
        active_npc_ids.insert(v.id);
        let entity = if let Some(&(ent, cls)) = pools.npcs.get(&v.id) {
            if cls == v.class {
                ent
            } else {
                commands.entity(ent).despawn_recursive();
                let ne = spawn_npc_vehicle_gltf(&mut commands, &loaded, v.class);
                pools.npcs.insert(v.id, (ne, v.class));
                ne
            }
        } else {
            let ne = spawn_npc_vehicle_gltf(&mut commands, &loaded, v.class);
            pools.npcs.insert(v.id, (ne, v.class));
            ne
        };
        if let Ok(mut tf) = q_tf.get_mut(entity) {
            tf.translation = to_bevy_pos(v.x, 0.0, v.z);
            tf.rotation = Quat::from_rotation_y(-v.heading);
        }
    }
    pools.npcs.retain(|id, (ent, _)| {
        if active_npc_ids.contains(id) {
            true
        } else {
            commands.entity(*ent).despawn_recursive();
            false
        }
    });

    let mut active_ped_ids = HashSet::with_capacity(world.traffic.pedestrians.len());
    for p in &world.traffic.pedestrians {
        if (p.x - ex).powi(2) + (p.z - ez).powi(2) > VISIBILITY_RADIUS_M * VISIBILITY_RADIUS_M {
            continue;
        }
        active_ped_ids.insert(p.id);
        let entity = *pools.peds.entry(p.id).or_insert_with(|| {
            commands
                .spawn((Transform::IDENTITY, Visibility::Visible))
                .with_children(|par| {
                    par.spawn((
                        SceneRoot(loaded.pedestrian_scene.clone()),
                        Transform::from_xyz(0.0, 0.01, 0.0)
                            .with_rotation(Quat::from_rotation_y(PI))
                            .with_scale(Vec3::splat(0.0096)),
                    ));
                })
                .id()
        });
        if let Ok(mut tf) = q_tf.get_mut(entity) {
            tf.translation = to_bevy_pos(p.x, 0.0, p.z);
            tf.rotation = Quat::from_rotation_y(-p.heading);
        }
    }
    pools.peds.retain(|id, ent| {
        if active_ped_ids.contains(id) {
            true
        } else {
            commands.entity(*ent).despawn_recursive();
            false
        }
    });

    let mut active_cyc_ids = HashSet::with_capacity(world.traffic.cyclists.len());
    for cyc in &world.traffic.cyclists {
        if (cyc.x - ex).powi(2) + (cyc.z - ez).powi(2) > VISIBILITY_RADIUS_M * VISIBILITY_RADIUS_M {
            continue;
        }
        active_cyc_ids.insert(cyc.id);
        let entity = *pools.cyclists.entry(cyc.id).or_insert_with(|| {
            commands
                .spawn((Transform::IDENTITY, Visibility::Visible))
                .with_children(|par| {
                    par.spawn((
                        SceneRoot(loaded.bicycle_scene.clone()),
                        Transform::from_xyz(0.0, 0.45, 0.0)
                            .with_rotation(Quat::from_rotation_y(-FRAC_PI_2))
                            .with_scale(Vec3::splat(0.11)),
                    ));
                })
                .id()
        });
        if let Ok(mut tf) = q_tf.get_mut(entity) {
            tf.translation = to_bevy_pos(cyc.x, 0.0, cyc.z);
            tf.rotation = Quat::from_rotation_y(-cyc.heading);
        }
    }
    pools.cyclists.retain(|id, ent| {
        if active_cyc_ids.contains(id) {
            true
        } else {
            commands.entity(*ent).despawn_recursive();
            false
        }
    });
}

fn sync_cones_and_signals(
    mut commands: Commands,
    world_res: Res<SimWorldRes>,
    loaded: Res<LoadedAssets>,
    mut pools: ResMut<DynamicPools>,
    mut q_tf: Query<&mut Transform>,
    mut q_vis: Query<&mut Visibility>,
) {
    let world = &world_res.0;
    let ex = world.ego.x;
    let ez = world.ego.z;

    while pools.cones.len() < world.traffic.cones.len() {
        let e = commands
            .spawn((
                SceneRoot(loaded.cone_scene.clone()),
                Transform::from_scale(Vec3::splat(0.028)),
                Visibility::Hidden,
            ))
            .id();
        pools.cones.push(e);
    }
    for (idx, ent) in pools.cones.iter().enumerate() {
        if let Some(cone) = world.traffic.cones.get(idx) {
            if let Ok(mut tf) = q_tf.get_mut(*ent) {
                tf.translation = to_bevy_pos(cone.x, 0.0, cone.z);
            }
            if let Ok(mut v) = q_vis.get_mut(*ent) {
                *v = Visibility::Visible;
            }
        } else if let Ok(mut v) = q_vis.get_mut(*ent) {
            *v = Visibility::Hidden;
        }
    }

    let nearby_sigs: Vec<(f32, f32, f32, LightColor)> = world
        .traffic
        .iter_signals()
        .filter(|(app, _, _)| {
            (app.stop_x - ex).powi(2) + (app.stop_z - ez).powi(2)
                <= VISIBILITY_RADIUS_M * VISIBILITY_RADIUS_M
        })
        .take(24)
        .map(|(app, col, _)| {
            let (rx, rz) = right_vec(app.heading);
            (app.stop_x + rx * 4.5, app.stop_z + rz * 4.5, app.heading, col)
        })
        .collect();

    for (idx, &(px, pz, h, col)) in nearby_sigs.iter().enumerate() {
        let need_spawn = match pools.signals.get(idx) {
            Some((_, prev_col)) => *prev_col != col,
            None => true,
        };
        if need_spawn {
            if let Some((old_e, _)) = pools.signals.get(idx) {
                commands.entity(*old_e).despawn_recursive();
            }
            let (head_scene, head_scale) = match col {
                LightColor::Red => (loaded.light_red_scene.clone(), Vec3::new(0.70, 1.15, 1.15)),
                LightColor::Yellow => (loaded.light_yellow_scene.clone(), Vec3::new(1.30, 1.30, 1.15)),
                LightColor::Green => (loaded.light_green_scene.clone(), Vec3::new(0.70, 1.15, 1.15)),
            };
            let new_e = commands
                .spawn((
                    Transform::from_translation(to_bevy_pos(px, 0.0, pz))
                        .with_rotation(Quat::from_rotation_y(-h)),
                    Visibility::Visible,
                ))
                .with_children(|par| {
                    par.spawn((
                        Mesh3d(loaded.pole_mesh.clone()),
                        MeshMaterial3d(loaded.mat_pole.clone()),
                        Transform::from_xyz(0.0, 2.6, 0.0),
                    ));
                    par.spawn((
                        Mesh3d(loaded.arm_mesh.clone()),
                        MeshMaterial3d(loaded.mat_pole.clone()),
                        Transform::from_xyz(-2.0, 5.05, 0.0),
                    ));
                    par.spawn((
                        SceneRoot(head_scene),
                        Transform::from_xyz(-3.8, 5.05, 0.0).with_scale(head_scale),
                    ));
                })
                .id();
            if idx < pools.signals.len() {
                pools.signals[idx] = (new_e, col);
            } else {
                pools.signals.push((new_e, col));
            }
        } else {
            let ent = pools.signals[idx].0;
            if let Ok(mut tf) = q_tf.get_mut(ent) {
                tf.translation = to_bevy_pos(px, 0.0, pz);
                tf.rotation = Quat::from_rotation_y(-h);
            }
            if let Ok(mut v) = q_vis.get_mut(ent) {
                *v = Visibility::Visible;
            }
        }
    }
    for &(ent, _) in pools.signals.iter().skip(nearby_sigs.len()) {
        if let Ok(mut v) = q_vis.get_mut(ent) {
            *v = Visibility::Hidden;
        }
    }
}

fn update_chunk_visibility_and_ground(
    world_res: Res<SimWorldRes>,
    mut q_chunks: Query<(&RoadChunk, &mut Visibility)>,
    mut q_ground: Query<&mut Transform, With<GroundFollower>>,
) {
    let world = &world_res.0;
    let ex = world.ego.x;
    let ez = world.ego.z;

    let max_d = VISIBILITY_RADIUS_M + CHUNK_SIZE_M * 0.90;
    let max_d2 = max_d * max_d;
    for (chunk, mut vis) in &mut q_chunks {
        let d2 = (chunk.center_x - ex).powi(2) + (chunk.center_z - ez).powi(2);
        *vis = if d2 <= max_d2 {
            Visibility::Visible
        } else {
            Visibility::Hidden
        };
    }

    // Snap textured ground plane in 48 m grid increments to match UV tile scale cleanly with zero swimming
    if let Ok(mut gtf) = q_ground.get_single_mut() {
        let sx = (ex / 48.0).round() * 48.0;
        let sz = (ez / 48.0).round() * 48.0;
        gtf.translation = to_bevy_pos(sx, Y_GRASS, sz);
    }
}

fn update_camera_system(
    time: Res<Time>,
    world_res: Res<SimWorldRes>,
    mut pools: ResMut<DynamicPools>,
    mut q_cam: Query<&mut Transform, With<MainDriveCamera>>,
) {
    let world = &world_res.0;
    let dt = time.delta_secs().clamp(0.001, 0.05);
    let Ok(mut cam_tf) = q_cam.get_single_mut() else {
        return;
    };

    let (efx, efz) = forward_vec(world.ego.heading);
    let _ = normalize_angle_rad;

    match world.config.view {
        ViewMode::View3D => {
            let desired_pos = to_bevy_pos(
                world.ego.x - efx * 11.8,
                4.85,
                world.ego.z - efz * 11.8,
            );
            let desired_tgt = to_bevy_pos(
                world.ego.x + efx * 18.5,
                1.25,
                world.ego.z + efz * 18.5,
            );
            if !pools.cam_initialized || pools.cam_pos.distance(desired_pos) > 45.0 {
                pools.cam_pos = desired_pos;
                pools.cam_target = desired_tgt;
                pools.cam_initialized = true;
            } else {
                let alpha = (1.0 - (-9.0 * dt).exp()).clamp(0.05, 0.45);
                pools.cam_pos = pools.cam_pos.lerp(desired_pos, alpha);
                pools.cam_target = pools.cam_target.lerp(desired_tgt, alpha);
            }
            *cam_tf = Transform::from_translation(pools.cam_pos).looking_at(pools.cam_target, Vec3::Y);
        }
        ViewMode::View2D => {
            // Crisp Tesla FSD Top-Down Bird's-Eye-View camera with ego facing straight up
            let pos = to_bevy_pos(
                world.ego.x + efx * 14.0,
                76.0,
                world.ego.z + efz * 14.0,
            );
            let tgt = to_bevy_pos(world.ego.x + efx * 14.5, 0.0, world.ego.z + efz * 14.5);
            let fwd_bev = to_bevy_pos(efx, 0.0, efz).normalize_or_zero();
            let up = if fwd_bev.length_squared() > 0.5 { fwd_bev } else { Vec3::NEG_Z };
            pools.cam_pos = pos;
            pools.cam_target = tgt;
            *cam_tf = Transform::from_translation(pos).looking_at(tgt, up);
        }
    }
}
