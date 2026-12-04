//! Builds and syncs render meshes from the simulation world.
//!
//! Static layers (terrain, zone overlay, roads) are rebuilt when the world's
//! revision counters change; buildings are diffed; vehicles are synced every
//! frame with interpolation between simulation ticks.

use crate::{Sim, to_bevy};
use bevy::asset::RenderAssetUsages;
use bevy::light::CascadeShadowConfigBuilder;
use bevy::mesh::{Indices, PrimitiveTopology};
use bevy::prelude::*;
use isopolis_sim::geom::{CELL, Cell, hash2};
use isopolis_sim::network::{LaneKind, Polyline};
use isopolis_sim::traffic::VehicleKind;
use isopolis_sim::{Building, Revisions, SEA_LEVEL, World, Zone};
use std::collections::HashMap;

#[derive(SystemSet, Debug, Clone, PartialEq, Eq, Hash)]
pub struct SceneSet;

pub struct ScenePlugin;

impl Plugin for ScenePlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<VehicleInterp>()
            .insert_resource(ClearColor(Color::srgb(0.55, 0.7, 0.85)))
            .insert_resource(GlobalAmbientLight { color: Color::srgb(0.75, 0.82, 1.0), brightness: 600.0, ..default() })
            .add_systems(Startup, setup_scene)
            .add_systems(Update, (rebuild_static, sync_buildings, sync_vehicles, update_sun).in_set(SceneSet));
    }
}

/// Previous-tick vehicle poses for interpolation.
#[derive(Resource, Default)]
pub struct VehicleInterp {
    prev: HashMap<u32, (Vec3, Vec3)>,
    pub alpha: f32,
}

impl VehicleInterp {
    pub fn capture(&mut self, world: &World) {
        self.prev.clear();
        let lanes = world.lanes();
        for v in &world.traffic.vehicles {
            self.prev.insert(v.id, v.pose(lanes));
        }
    }
}

#[derive(Resource)]
struct SceneAssets {
    terrain_mat: Handle<StandardMaterial>,
    overlay_mat: Handle<StandardMaterial>,
    road_mat: Handle<StandardMaterial>,
    marking_mat: Handle<StandardMaterial>,
    cube: Handle<Mesh>,
    building_mats: HashMap<(Zone, u8), Handle<StandardMaterial>>,
    roof_mat: Handle<StandardMaterial>,
    car_mesh: Handle<Mesh>,
    cabin_mesh: Handle<Mesh>,
    vehicle_mats: Vec<Handle<StandardMaterial>>,
    glass_mat: Handle<StandardMaterial>,
}

#[derive(Component)]
struct TerrainMesh;
#[derive(Component)]
struct OverlayMesh;
#[derive(Component)]
struct RoadMesh;
#[derive(Component)]
struct Sun;

#[derive(Default)]
struct BuildingEntry {
    entity: Option<Entity>,
    level: u8,
}

#[derive(Default)]
struct SyncState {
    rev: Option<Revisions>,
    buildings: HashMap<Cell, BuildingEntry>,
    vehicles: HashMap<u32, Entity>,
}

fn setup_scene(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut mats: ResMut<Assets<StandardMaterial>>,
    sim: Res<Sim>,
) {
    let mut building_mats = HashMap::new();
    let palettes: [(Zone, [(f32, f32, f32); 4]); 4] = [
        (Zone::Residential, [(0.80, 0.70, 0.58), (0.72, 0.50, 0.42), (0.86, 0.82, 0.74), (0.62, 0.60, 0.56)]),
        (Zone::Commercial, [(0.45, 0.62, 0.70), (0.80, 0.75, 0.62), (0.58, 0.66, 0.60), (0.70, 0.55, 0.48)]),
        (Zone::Office, [(0.42, 0.52, 0.62), (0.55, 0.62, 0.70), (0.35, 0.42, 0.50), (0.68, 0.72, 0.76)]),
        (Zone::Industrial, [(0.62, 0.60, 0.55), (0.70, 0.66, 0.50), (0.52, 0.55, 0.58), (0.66, 0.58, 0.50)]),
    ];
    for (zone, colors) in palettes {
        for (i, (r, g, b)) in colors.into_iter().enumerate() {
            let glassy = zone == Zone::Office;
            building_mats.insert(
                (zone, i as u8),
                mats.add(StandardMaterial {
                    base_color: Color::srgb(r, g, b),
                    perceptual_roughness: if glassy { 0.25 } else { 0.85 },
                    metallic: if glassy { 0.3 } else { 0.0 },
                    ..default()
                }),
            );
        }
    }
    let vehicle_colors = [
        (0.85, 0.85, 0.86),
        (0.12, 0.12, 0.13),
        (0.70, 0.10, 0.10),
        (0.15, 0.25, 0.55),
        (0.55, 0.56, 0.58),
        (0.92, 0.78, 0.20),
        (0.20, 0.42, 0.30),
        (0.95, 0.95, 0.95),
    ];
    let assets = SceneAssets {
        terrain_mat: mats.add(StandardMaterial { base_color: Color::WHITE, perceptual_roughness: 0.95, ..default() }),
        overlay_mat: mats.add(StandardMaterial {
            base_color: Color::WHITE,
            alpha_mode: AlphaMode::Blend,
            unlit: true,
            ..default()
        }),
        road_mat: mats.add(StandardMaterial { base_color: Color::srgb(0.22, 0.22, 0.24), perceptual_roughness: 0.9, ..default() }),
        marking_mat: mats.add(StandardMaterial { base_color: Color::srgb(0.95, 0.85, 0.45), perceptual_roughness: 0.6, ..default() }),
        cube: meshes.add(Cuboid::new(1.0, 1.0, 1.0)),
        building_mats,
        roof_mat: mats.add(StandardMaterial { base_color: Color::srgb(0.38, 0.38, 0.40), perceptual_roughness: 0.9, ..default() }),
        car_mesh: meshes.add(Cuboid::new(1.0, 1.0, 1.0)),
        cabin_mesh: meshes.add(Cuboid::new(1.0, 1.0, 1.0)),
        vehicle_mats: vehicle_colors
            .iter()
            .map(|&(r, g, b)| mats.add(StandardMaterial { base_color: Color::srgb(r, g, b), perceptual_roughness: 0.35, metallic: 0.4, ..default() }))
            .collect(),
        glass_mat: mats.add(StandardMaterial { base_color: Color::srgb(0.10, 0.13, 0.18), perceptual_roughness: 0.1, ..default() }),
    };

    // Water plane.
    let cfg = &sim.world.config;
    let (w, h) = (cfg.width as f32 * CELL, cfg.height as f32 * CELL);
    commands.spawn((
        Mesh3d(meshes.add(Plane3d::default().mesh().size(w * 3.0, h * 3.0))),
        MeshMaterial3d(mats.add(StandardMaterial {
            base_color: Color::srgba(0.16, 0.36, 0.48, 0.82),
            alpha_mode: AlphaMode::Blend,
            perceptual_roughness: 0.08,
            metallic: 0.1,
            ..default()
        })),
        Transform::from_translation(Vec3::new(w * 0.5, SEA_LEVEL, -h * 0.5)),
    ));

    // Sun.
    commands.spawn((
        Sun,
        DirectionalLight { illuminance: 9000.0, shadow_maps_enabled: true, ..default() },
        Transform::default(),
        CascadeShadowConfigBuilder {
            num_cascades: 1,
            // The ortho camera sits 3000 m from its focus; cover ±1600 m of depth around it.
            minimum_distance: 1400.0,
            maximum_distance: 4600.0,
            first_cascade_far_bound: 4600.0,
            overlap_proportion: 0.2,
        }
        .build(),
    ));
    commands.insert_resource(bevy::light::DirectionalLightShadowMap { size: 4096 });
    commands.insert_resource(assets);
}

// ---------------------------------------------------------------- mesh builders

struct MeshBuilder {
    pos: Vec<[f32; 3]>,
    nrm: Vec<[f32; 3]>,
    col: Vec<[f32; 4]>,
    idx: Vec<u32>,
}

impl MeshBuilder {
    fn new() -> Self {
        Self { pos: vec![], nrm: vec![], col: vec![], idx: vec![] }
    }
    fn vertex(&mut self, p: Vec3, n: Vec3, c: [f32; 4]) -> u32 {
        self.pos.push(p.to_array());
        self.nrm.push(n.to_array());
        self.col.push(c);
        self.pos.len() as u32 - 1
    }
    /// Quad from four Bevy-space corners in counter-clockwise order seen from above.
    fn quad(&mut self, c: [Vec3; 4], color: [f32; 4]) {
        let i = self.vertex(c[0], Vec3::Y, color);
        for &p in &c[1..] {
            self.vertex(p, Vec3::Y, color);
        }
        self.idx.extend_from_slice(&[i, i + 1, i + 2, i, i + 2, i + 3]);
    }
    fn build(self) -> Mesh {
        Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::default())
            .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, self.pos)
            .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, self.nrm)
            .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, self.col)
            .with_inserted_indices(Indices::U32(self.idx))
    }
}

fn lerp3(a: [f32; 3], b: [f32; 3], t: f32) -> [f32; 3] {
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]
}

fn terrain_mesh(world: &World) -> Mesh {
    let t = &world.terrain;
    let (w, h) = (t.width as i32, t.height as i32);
    let mut m = MeshBuilder::new();
    let seed = world.config.seed;
    for y in 0..=h {
        for x in 0..=w {
            let z = t.corner(x, y);
            let dx = (t.corner(x + 1, y) - t.corner(x - 1, y)) / (2.0 * CELL);
            let dy = (t.corner(x, y + 1) - t.corner(x, y - 1)) / (2.0 * CELL);
            let n_sim = Vec3::new(-dx, -dy, 1.0).normalize();
            let slope = 1.0 - n_sim.z;
            let noise = (hash2(seed, x, y) >> 40) as f32 / (1u64 << 24) as f32;
            let grass = lerp3([0.36, 0.50, 0.25], [0.44, 0.56, 0.30], noise);
            let mut c = if z < SEA_LEVEL + 1.5 {
                [0.76, 0.70, 0.52]
            } else if z > 110.0 {
                [0.93, 0.94, 0.96]
            } else if z > 60.0 {
                lerp3([0.48, 0.46, 0.42], [0.40, 0.44, 0.30], noise * 0.5)
            } else {
                grass
            };
            if slope > 0.12 && z > SEA_LEVEL + 1.5 {
                c = lerp3(c, [0.50, 0.47, 0.42], ((slope - 0.12) * 6.0).min(1.0));
            }
            if z < SEA_LEVEL {
                c = lerp3(c, [0.45, 0.42, 0.33], 0.5);
            }
            m.vertex(
                to_bevy(Vec3::new(x as f32 * CELL, y as f32 * CELL, z)),
                Vec3::new(n_sim.x, n_sim.z, -n_sim.y),
                [c[0], c[1], c[2], 1.0],
            );
        }
    }
    let stride = (w + 1) as u32;
    for y in 0..h as u32 {
        for x in 0..w as u32 {
            let i = y * stride + x;
            // Counter-clockwise seen from above in Bevy space (z flipped).
            m.idx.extend_from_slice(&[i, i + 1, i + stride, i + 1, i + stride + 1, i + stride]);
        }
    }
    m.build()
}

fn zone_color(z: Zone) -> [f32; 4] {
    match z {
        Zone::None => [0.0; 4],
        Zone::Residential => [0.30, 0.85, 0.35, 0.35],
        Zone::Commercial => [0.25, 0.50, 0.95, 0.35],
        Zone::Office => [0.70, 0.40, 0.95, 0.35],
        Zone::Industrial => [0.95, 0.80, 0.20, 0.35],
    }
}

fn overlay_mesh(world: &World) -> Mesh {
    let t = &world.terrain;
    let mut m = MeshBuilder::new();
    for c in world.bounds().cells() {
        let z = world.zone(c);
        if z == Zone::None || world.buildings.contains_key(&c) {
            continue;
        }
        let corner = |dx: i32, dy: i32| {
            let (x, y) = (c.x + dx, c.y + dy);
            to_bevy(Vec3::new(x as f32 * CELL, y as f32 * CELL, t.corner(x, y) + 0.25))
        };
        // Inset slightly so the grid reads.
        let k = 0.06;
        let ctr = (corner(0, 0) + corner(1, 0) + corner(1, 1) + corner(0, 1)) * 0.25;
        let q = [corner(0, 0), corner(1, 0), corner(1, 1), corner(0, 1)].map(|p| p + (ctr - p) * k);
        m.quad(q, zone_color(z));
    }
    m.build()
}

/// Ribbon along a polyline (sim coordinates), `half` = half width, raised by `lift`.
fn ribbon(m: &mut MeshBuilder, line: &Polyline, half: f32, lift: f32, color: [f32; 4], trim0: f32, trim1: f32) {
    let len = line.length();
    if len - trim0 - trim1 < 0.2 {
        return;
    }
    let mut samples: Vec<f32> = line.cum.iter().copied().filter(|&s| s > trim0 && s < len - trim1).collect();
    samples.insert(0, trim0);
    samples.push(len - trim1);
    let mut prev: Option<(Vec3, Vec3)> = None;
    for s in samples {
        let (p, d) = line.sample(s);
        let r = Vec3::new(d.y, -d.x, 0.0).normalize_or_zero() * half;
        let (l, rr) = (to_bevy(p - r + Vec3::Z * lift), to_bevy(p + r + Vec3::Z * lift));
        if let Some((pl, pr)) = prev {
            m.quad([pl, pr, rr, l], color);
        }
        prev = Some((l, rr));
    }
}

fn road_meshes(world: &World) -> (Mesh, Mesh) {
    let lanes = world.lanes();
    let mut asphalt = MeshBuilder::new();
    let mut marks = MeshBuilder::new();
    let white = [1.0; 4];
    for seg in &lanes.segments {
        let (ra, rb) = (lanes.junctions[seg.a as usize].radius, lanes.junctions[seg.b as usize].radius);
        ribbon(&mut asphalt, &seg.centerline, seg.kind.width() * 0.5, 0.35, white, 0.0, 0.0);
        // Dashed center line (solid double for avenues).
        let len = seg.centerline.length();
        let avenue = seg.kind.lanes_per_direction() > 1;
        let mut s = ra + 1.0;
        while s < len - rb - 1.0 {
            let e = if avenue { len - rb - 1.0 } else { (s + 3.0).min(len - rb - 1.0) };
            let pts: Vec<Vec3> = [s, e].iter().map(|&t| seg.centerline.sample(t).0).collect();
            let line = Polyline::new(pts);
            if avenue {
                for off in [-0.35f32, 0.35] {
                    let d = line.sample(0.0).1;
                    let o = Vec3::new(d.y, -d.x, 0.0) * off;
                    let shifted = Polyline::new(line.points.iter().map(|p| *p + o).collect());
                    ribbon(&mut marks, &shifted, 0.12, 0.4, white, 0.0, 0.0);
                }
                break;
            }
            ribbon(&mut marks, &line, 0.15, 0.4, white, 0.0, 0.0);
            s += 7.0;
        }
    }
    // Junction pads: octagons.
    for j in &lanes.junctions {
        let r = j.kind.width() * 0.5 / (std::f32::consts::PI / 8.0).cos();
        let c = to_bevy(j.pos + Vec3::Z * 0.37);
        let ci = asphalt.vertex(c, Vec3::Y, white);
        for k in 0..8 {
            let a = (k as f32 + 0.5) * std::f32::consts::TAU / 8.0;
            asphalt.vertex(c + Vec3::new(a.cos() * r, 0.0, -a.sin() * r), Vec3::Y, white);
        }
        for k in 0..8u32 {
            asphalt.idx.extend_from_slice(&[ci, ci + 1 + k, ci + 1 + (k + 1) % 8]);
        }
    }
    // Connector lanes give the curved inner shape of turns.
    for l in &lanes.lanes {
        if let LaneKind::Connector { .. } = l.kind {
            ribbon(&mut asphalt, &l.path, 1.9, 0.36, white, 0.0, 0.0);
        }
    }
    (asphalt.build(), marks.build())
}

// ---------------------------------------------------------------- systems

fn rebuild_static(
    mut commands: Commands,
    sim: Res<Sim>,
    assets: Res<SceneAssets>,
    mut meshes: ResMut<Assets<Mesh>>,
    mut state: Local<SyncState>,
    terrain_q: Query<Entity, With<TerrainMesh>>,
    overlay_q: Query<Entity, With<OverlayMesh>>,
    road_q: Query<Entity, With<RoadMesh>>,
) {
    let rev = sim.world.rev;
    let old = state.rev;
    if old == Some(rev) {
        return;
    }
    let world = &sim.world;
    if old.is_none_or(|o| o.terrain != rev.terrain) {
        terrain_q.iter().for_each(|e| commands.entity(e).despawn());
        commands.spawn((TerrainMesh, Mesh3d(meshes.add(terrain_mesh(world))), MeshMaterial3d(assets.terrain_mat.clone())));
    }
    if old.is_none_or(|o| o.zones != rev.zones || o.buildings != rev.buildings || o.terrain != rev.terrain) {
        overlay_q.iter().for_each(|e| commands.entity(e).despawn());
        commands.spawn((OverlayMesh, Mesh3d(meshes.add(overlay_mesh(world))), MeshMaterial3d(assets.overlay_mat.clone())));
    }
    if old.is_none_or(|o| o.network != rev.network) {
        road_q.iter().for_each(|e| commands.entity(e).despawn());
        let (asphalt, marks) = road_meshes(world);
        commands.spawn((RoadMesh, Mesh3d(meshes.add(asphalt)), MeshMaterial3d(assets.road_mat.clone())));
        commands.spawn((RoadMesh, Mesh3d(meshes.add(marks)), MeshMaterial3d(assets.marking_mat.clone())));
    }
    state.rev = Some(rev);
}

fn building_transform(world: &World, b: &Building) -> (Transform, Transform) {
    let c = b.cell.center();
    let ground = [(0, 0), (1, 0), (0, 1), (1, 1)]
        .iter()
        .map(|&(dx, dy)| world.terrain.corner(b.cell.x + dx, b.cell.y + dy))
        .fold(f32::MAX, f32::min);
    let h = b.height_m();
    let side = CELL - 2.0 * b.inset_m();
    let body = Transform::from_translation(to_bevy(Vec3::new(c.x, c.y, ground + h * 0.5)))
        .with_scale(Vec3::new(side, h, side));
    // Rooftop unit / parapet block for some texture at a distance.
    let roof_side = side * 0.4;
    let roof = Transform::from_translation(to_bevy(Vec3::new(c.x + side * 0.15, c.y - side * 0.1, ground + h + 1.0)))
        .with_scale(Vec3::new(roof_side, 2.0, roof_side * 0.8));
    (body, roof)
}

fn sync_buildings(
    mut commands: Commands,
    sim: Res<Sim>,
    assets: Res<SceneAssets>,
    mut state: Local<SyncState>,
    mut seen_rev: Local<Option<(u64, u64)>>,
) {
    let world = &sim.world;
    let key = (world.rev.buildings, world.rev.terrain);
    if *seen_rev == Some(key) {
        return;
    }
    let terrain_changed = seen_rev.is_none_or(|(_, t)| t != world.rev.terrain);
    *seen_rev = Some(key);
    // Remove vanished buildings.
    state.buildings.retain(|cell, entry| {
        let keep = world.buildings.contains_key(cell);
        if !keep
            && let Some(e) = entry.entity {
                commands.entity(e).despawn();
            }
        keep
    });
    for (cell, b) in &world.buildings {
        let entry = state.buildings.entry(*cell).or_default();
        if entry.entity.is_some() && entry.level == b.level && !terrain_changed {
            continue;
        }
        if let Some(e) = entry.entity.take() {
            commands.entity(e).despawn();
        }
        let (body, roof) = building_transform(world, b);
        let mat = assets.building_mats[&(b.zone, (b.variant % 4) as u8)].clone();
        let e = commands
            .spawn((Mesh3d(assets.cube.clone()), MeshMaterial3d(mat), body))
            .with_children(|p| {
                // Child transform is relative to the scaled body: undo scale.
                let inv = body.scale.recip();
                let local = Transform::from_translation((roof.translation - body.translation) * inv).with_scale(roof.scale * inv);
                p.spawn((Mesh3d(assets.cube.clone()), MeshMaterial3d(assets.roof_mat.clone()), local));
            })
            .id();
        entry.entity = Some(e);
        entry.level = b.level;
    }
}

fn vehicle_dims(kind: VehicleKind) -> (f32, f32, f32) {
    // (width, body height, length)
    match kind {
        VehicleKind::Car => (1.8, 1.0, kind.length() - 0.6),
        VehicleKind::Van => (2.0, 1.9, kind.length() - 0.5),
        VehicleKind::Truck => (2.4, 3.2, kind.length() - 0.5),
    }
}

fn sync_vehicles(
    mut commands: Commands,
    sim: Res<Sim>,
    assets: Res<SceneAssets>,
    interp: Res<VehicleInterp>,
    mut state: Local<SyncState>,
    mut q: Query<&mut Transform>,
) {
    let world = &sim.world;
    let lanes = world.lanes();
    let mut alive: HashMap<u32, Entity> = HashMap::with_capacity(world.traffic.vehicles.len());
    for v in &world.traffic.vehicles {
        let (mut p, mut d) = v.pose(lanes);
        if let Some(&(pp, pd)) = interp.prev.get(&v.id)
            && pp.distance(p) < 12.0 {
                p = pp.lerp(p, interp.alpha);
                d = pd.lerp(d, interp.alpha).normalize_or(d);
            }
        let (w, h, l) = vehicle_dims(v.kind);
        let pos = to_bevy(p + Vec3::Z * (0.45 + h * 0.5 + 0.35));
        let dir = to_bevy(d);
        let t = Transform::from_translation(pos).looking_to(dir, Vec3::Y).with_scale(Vec3::new(w, h, l));
        let e = match state.vehicles.remove(&v.id) {
            Some(e) => {
                if let Ok(mut tr) = q.get_mut(e) {
                    *tr = t;
                }
                e
            }
            None => {
                let mat = assets.vehicle_mats[v.variant as usize % assets.vehicle_mats.len()].clone();
                commands
                    .spawn((Mesh3d(assets.car_mesh.clone()), MeshMaterial3d(mat), t))
                    .with_children(|c| {
                        if v.kind == VehicleKind::Car {
                            // Cabin: narrower, set back; in body-local (unit) space.
                            c.spawn((
                                Mesh3d(assets.cabin_mesh.clone()),
                                MeshMaterial3d(assets.glass_mat.clone()),
                                Transform::from_xyz(0.0, 0.75, 0.05).with_scale(Vec3::new(0.85, 0.6, 0.5)),
                            ));
                        }
                    })
                    .id()
            }
        };
        alive.insert(v.id, e);
    }
    for (_, e) in state.vehicles.drain() {
        commands.entity(e).despawn();
    }
    state.vehicles = alive;
}

fn update_sun(
    sim: Res<Sim>,
    mut sun: Query<(&mut Transform, &mut DirectionalLight), With<Sun>>,
    mut ambient: ResMut<GlobalAmbientLight>,
    mut clear: ResMut<ClearColor>,
) {
    let t = sim.world.time_of_day();
    // Sun angle: rises at 06:00, sets at 18:00.
    let a = (t - 0.25) * std::f32::consts::TAU;
    let elevation = a.sin();
    let day = elevation.clamp(0.0, 1.0).powf(0.5);
    let warm = 1.0 - elevation.clamp(0.0, 0.5) * 2.0;
    let Ok((mut tr, mut light)) = sun.single_mut() else { return };
    // Sun path tilted to the south; direction from sun toward the ground.
    let sun_pos = Vec3::new(a.cos(), elevation.max(0.08) * 0.9, 0.45).normalize();
    *tr = Transform::from_translation(sun_pos).looking_at(Vec3::ZERO, Vec3::Y);
    light.illuminance = 400.0 + 9000.0 * day;
    light.color = Color::srgb(1.0, 0.92 - 0.25 * warm * day.min(1.0), 0.82 - 0.4 * warm * day.min(1.0));
    if elevation < 0.0 {
        light.color = Color::srgb(0.55, 0.62, 0.85);
    }
    ambient.brightness = 150.0 + 550.0 * day;
    let night = Vec3::new(0.04, 0.06, 0.12);
    let noon = Vec3::new(0.55, 0.70, 0.86);
    let dusk = Vec3::new(0.85, 0.55, 0.40);
    let sky = night.lerp(noon.lerp(dusk, warm * 0.6), day);
    clear.0 = Color::srgb(sky.x, sky.y, sky.z);
}
