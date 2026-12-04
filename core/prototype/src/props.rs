//! Road props from the world's prop list (`World::props`): lamps, trees,
//! shrubs, bollards, benches, signs and signals, built from simple shapes per
//! `PropModel`. Signal lamps follow the live cycle.

use crate::{Sim, to_bevy};
use bevy::prelude::*;
use isopolis_sim::network::catalog::PropModel;
use isopolis_sim::network::{Light, PropInstance};
use std::f32::consts::FRAC_PI_2;

pub struct PropsPlugin;

impl Plugin for PropsPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, setup_props).add_systems(Update, (rebuild_props, update_lamps).chain());
    }
}

#[derive(Resource)]
struct PropAssets {
    cube: Handle<Mesh>,
    cylinder: Handle<Mesh>,
    octagon: Handle<Mesh>,
    triangle: Handle<Mesh>,
    sphere: Handle<Mesh>,
    pole: Handle<StandardMaterial>,
    red: Handle<StandardMaterial>,
    white: Handle<StandardMaterial>,
    housing: Handle<StandardMaterial>,
    lamp_head: Handle<StandardMaterial>,
    trunk: Handle<StandardMaterial>,
    wood: Handle<StandardMaterial>,
    shrub: Handle<StandardMaterial>,
    /// Canopy per tree variant (round, tall, broad).
    canopy: [Handle<StandardMaterial>; 3],
    /// (dim, lit) per light colour: red, amber, green.
    lamps: [(Handle<StandardMaterial>, Handle<StandardMaterial>); 3],
}

#[derive(Component)]
struct Prop;

#[derive(Component)]
struct Lamp {
    junction: u32,
    leg: u8,
    color: Light,
    lit: bool,
}

fn setup_props(mut commands: Commands, mut meshes: ResMut<Assets<Mesh>>, mut mats: ResMut<Assets<StandardMaterial>>) {
    let flat = |mats: &mut Assets<StandardMaterial>, c: Color| {
        mats.add(StandardMaterial { base_color: c, perceptual_roughness: 0.7, ..default() })
    };
    let lamp = |mats: &mut Assets<StandardMaterial>, c: LinearRgba| {
        let dim = mats.add(StandardMaterial { base_color: Color::from(c * 0.15), perceptual_roughness: 0.4, ..default() });
        let lit = mats.add(StandardMaterial { base_color: Color::from(c), emissive: c * 6.0, ..default() });
        (dim, lit)
    };
    let assets = PropAssets {
        cube: meshes.add(Cuboid::new(1.0, 1.0, 1.0)),
        cylinder: meshes.add(Cylinder::new(0.5, 1.0).mesh().resolution(10)),
        octagon: meshes.add(Cylinder::new(0.5, 1.0).mesh().resolution(8)),
        triangle: meshes.add(Cylinder::new(0.5, 1.0).mesh().resolution(3)),
        sphere: meshes.add(Sphere::new(0.5).mesh().ico(2).unwrap()),
        pole: flat(&mut mats, Color::srgb(0.32, 0.33, 0.35)),
        red: flat(&mut mats, Color::srgb(0.78, 0.08, 0.08)),
        white: flat(&mut mats, Color::srgb(0.95, 0.95, 0.95)),
        housing: flat(&mut mats, Color::srgb(0.12, 0.13, 0.12)),
        lamp_head: mats.add(StandardMaterial {
            base_color: Color::srgb(1.0, 0.95, 0.8),
            emissive: LinearRgba::rgb(1.0, 0.85, 0.55) * 1.5,
            ..default()
        }),
        trunk: flat(&mut mats, Color::srgb(0.36, 0.26, 0.18)),
        wood: flat(&mut mats, Color::srgb(0.55, 0.38, 0.22)),
        shrub: flat(&mut mats, Color::srgb(0.2, 0.38, 0.16)),
        canopy: [
            flat(&mut mats, Color::srgb(0.24, 0.48, 0.2)),
            flat(&mut mats, Color::srgb(0.2, 0.4, 0.18)),
            flat(&mut mats, Color::srgb(0.3, 0.52, 0.22)),
        ],
        lamps: [
            lamp(&mut mats, LinearRgba::rgb(1.0, 0.08, 0.05)),
            lamp(&mut mats, LinearRgba::rgb(1.0, 0.6, 0.05)),
            lamp(&mut mats, LinearRgba::rgb(0.1, 1.0, 0.35)),
        ],
    };
    commands.insert_resource(assets);
}

/// Places the parts of one prop in its own frame (sim metres).
struct Builder<'a, 'w, 's> {
    commands: &'a mut Commands<'w, 's>,
    assets: &'a PropAssets,
    pos: Vec3,
    /// Facing direction and its left (sim ground plane).
    dir: Vec2,
    side: Vec2,
    /// Bevy rotation: local X across, Y up, Z along `dir`.
    frame: Quat,
}

impl Builder<'_, '_, '_> {
    /// World position `f` m forward, `s` m to the left and `h` m up.
    fn at(&self, f: f32, s: f32, h: f32) -> Vec3 {
        to_bevy((self.pos.truncate() + self.dir * f + self.side * s).extend(self.pos.z + h))
    }

    fn part(&mut self, mesh: &Handle<Mesh>, mat: &Handle<StandardMaterial>, at: Vec3, rot: Quat, scale: Vec3) -> Entity {
        self.commands
            .spawn((
                Prop,
                Mesh3d(mesh.clone()),
                MeshMaterial3d(mat.clone()),
                Transform::from_translation(at).with_rotation(rot).with_scale(scale),
            ))
            .id()
    }

    /// Vertical pole of height `h` at (f, s).
    fn pole(&mut self, f: f32, s: f32, h: f32, r: f32) {
        let (m, mat) = (self.assets.cylinder.clone(), self.assets.pole.clone());
        self.part(&m, &mat, self.at(f, s, h * 0.5), Quat::IDENTITY, Vec3::new(r, h, r));
    }

    /// Horizontal bar from (f0, s0) to (f1, s1) at height `h`.
    fn bar(&mut self, (f0, s0): (f32, f32), (f1, s1): (f32, f32), h: f32) {
        let (a, b) = (self.at(f0, s0, h), self.at(f1, s1, h));
        let len = a.distance(b);
        if len < 1e-3 {
            return;
        }
        let rot = Quat::from_rotation_arc(Vec3::X, (b - a) / len);
        let (m, mat) = (self.assets.cube.clone(), self.assets.pole.clone());
        self.part(&m, &mat, (a + b) * 0.5, rot, Vec3::new(len, 0.12, 0.12));
    }

    /// A sign plate (thin prism of `mesh`) facing `dir`.
    fn plate(&mut self, mesh: &Handle<Mesh>, mat: &Handle<StandardMaterial>, h: f32, size: f32, extra: Quat) {
        let rot = self.frame * Quat::from_rotation_x(FRAC_PI_2) * extra;
        self.part(mesh, mat, self.at(0.08, 0.0, h), rot, Vec3::new(size, 0.04, size));
    }

    /// A three-lamp signal head at (f, s, h) facing `dir`.
    fn signal_head(&mut self, f: f32, s: f32, h: f32, lamp: Option<(u32, u8)>) {
        let (cube, housing) = (self.assets.cube.clone(), self.assets.housing.clone());
        self.part(&cube, &housing, self.at(f, s, h), self.frame, Vec3::new(0.45, 1.25, 0.35));
        for (k, color) in [Light::Red, Light::Amber, Light::Green].into_iter().enumerate() {
            let mat = self.assets.lamps[k].0.clone();
            let e = self.part(&cube, &mat, self.at(f + 0.2, s, h + 0.38 - k as f32 * 0.38), self.frame, Vec3::splat(0.27));
            if let Some((junction, leg)) = lamp {
                self.commands.entity(e).insert(Lamp { junction, leg, color, lit: false });
            }
        }
    }
}

fn rebuild_props(
    mut commands: Commands,
    sim: Res<Sim>,
    assets: Res<PropAssets>,
    props: Query<Entity, With<Prop>>,
    mut seen: Local<Option<u64>>,
) {
    let world = &sim.world;
    if *seen == Some(world.rev.network) {
        return;
    }
    *seen = Some(world.rev.network);
    props.iter().for_each(|e| commands.entity(e).despawn());
    let cat = world.catalog();
    let lanes = world.lanes();
    for p in world.props() {
        let dir = Vec2::from_angle(p.heading);
        let fwd = to_bevy(dir.extend(0.0)).normalize();
        let frame = Quat::from_mat3(&Mat3::from_cols(Vec3::Y.cross(fwd), Vec3::Y, fwd));
        let mut b = Builder { commands: &mut commands, assets: &assets, pos: p.pos, dir, side: dir.perp(), frame };
        build_one(&mut b, cat.props[p.prop as usize].model, p, lanes);
    }
}

fn build_one(b: &mut Builder, model: PropModel, p: &PropInstance, lanes: &isopolis_sim::network::LaneGraph) {
    let a = b.assets;
    let (cube, sphere, cyl) = (a.cube.clone(), a.sphere.clone(), a.cylinder.clone());
    match model {
        PropModel::StreetLamp => {
            // Pole at the back of the sidewalk, arm reaching over the curb lane.
            b.pole(0.0, 0.0, 7.0, 0.16);
            b.bar((0.0, 0.0), (1.6, 0.0), 6.9);
            let head = a.lamp_head.clone();
            b.part(&cube, &head, b.at(1.7, 0.0, 6.8), b.frame, Vec3::new(0.35, 0.12, 0.6));
        }
        PropModel::MedianLamp => {
            // Double-armed pole: `dir` runs along the road, arms reach both ways.
            b.pole(0.0, 0.0, 8.0, 0.18);
            b.bar((0.0, -1.8), (0.0, 1.8), 7.9);
            let head = a.lamp_head.clone();
            for s in [-1.9, 1.9] {
                b.part(&cube, &head, b.at(0.0, s, 7.8), b.frame, Vec3::new(0.6, 0.12, 0.35));
            }
        }
        PropModel::Tree => {
            let canopy = a.canopy[(p.variant as usize).min(2)].clone();
            let trunk = a.trunk.clone();
            b.part(&cyl, &trunk, b.at(0.0, 0.0, 1.4), Quat::IDENTITY, Vec3::new(0.3, 2.8, 0.3));
            // Cosmetic variants: round, tall and narrow, broad and low.
            let (w, h, z) = [(3.4, 3.9, 3.9), (2.5, 4.6, 4.3), (4.0, 3.0, 3.6)][(p.variant as usize).min(2)];
            b.part(&sphere, &canopy, b.at(0.0, 0.0, z), Quat::IDENTITY, Vec3::new(w, h, w));
        }
        PropModel::Shrub => {
            let m = a.shrub.clone();
            b.part(&sphere, &m, b.at(0.0, 0.0, 0.4), Quat::IDENTITY, Vec3::new(1.2, 0.9, 1.2));
        }
        PropModel::Bollard => {
            let m = a.pole.clone();
            b.part(&cyl, &m, b.at(0.0, 0.0, 0.45), Quat::IDENTITY, Vec3::new(0.22, 0.9, 0.22));
        }
        PropModel::Bench => {
            let wood = a.wood.clone();
            let pole = a.pole.clone();
            b.part(&cube, &wood, b.at(0.0, 0.0, 0.45), b.frame, Vec3::new(1.7, 0.08, 0.5));
            b.part(&cube, &wood, b.at(-0.23, 0.0, 0.8), b.frame, Vec3::new(1.7, 0.4, 0.06));
            for s in [-0.7, 0.7] {
                b.part(&cube, &pole, b.at(0.0, s, 0.22), b.frame, Vec3::new(0.08, 0.45, 0.45));
            }
        }
        PropModel::StopSign => {
            b.pole(0.0, 0.0, 2.3, 0.12);
            let (m, mat) = (a.octagon.clone(), a.red.clone());
            b.plate(&m, &mat, 2.4, 0.9, Quat::IDENTITY);
        }
        PropModel::YieldSign => {
            b.pole(0.0, 0.0, 2.0, 0.12);
            // Point-down triangle: turn the prism's corner to the bottom.
            let (m, mat) = (a.triangle.clone(), a.white.clone());
            b.plate(&m, &mat, 2.35, 1.0, Quat::from_rotation_y(FRAC_PI_2));
        }
        PropModel::Signal => {
            let lamp = p.signal.and_then(|(node, leg)| {
                let j = lanes.junctions.iter().position(|j| j.node == node)?;
                Some((j as u32, leg))
            });
            if p.arm > 0.0 {
                // Near-side pole with a mast arm over the arriving lanes (to the drivers' left).
                b.pole(0.0, 0.0, 5.6, 0.16);
                b.bar((0.0, 0.0), (0.0, -p.arm), 5.5);
                b.signal_head(0.0, -p.arm, 4.6, lamp);
                b.signal_head(0.2, 0.0, 3.0, lamp);
            } else {
                b.pole(0.0, 0.0, 3.4, 0.14);
                b.signal_head(0.2, 0.0, 3.4, lamp);
            }
        }
    }
}

fn update_lamps(sim: Res<Sim>, assets: Res<PropAssets>, mut q: Query<(&mut Lamp, &mut MeshMaterial3d<StandardMaterial>)>) {
    let world = &sim.world;
    let lanes = world.lanes();
    for (mut lamp, mut mat) in &mut q {
        let on = world.traffic.light(lanes, lamp.junction, lamp.leg) == Some(lamp.color);
        if on != lamp.lit {
            lamp.lit = on;
            let k = match lamp.color {
                Light::Red => 0,
                Light::Amber => 1,
                Light::Green => 2,
            };
            mat.0 = if on { assets.lamps[k].1.clone() } else { assets.lamps[k].0.clone() };
        }
    }
}
