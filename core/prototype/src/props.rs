//! Traffic-control props: stop signs, yield signs and signal heads spawned
//! from each junction's resolved control. Signal lamps follow the live cycle.
//! (Prototype stand-ins for the prop system of road milestone 3.)

use crate::{Sim, to_bevy};
use bevy::prelude::*;
use isopolis_sim::network::geometry::CURB_HEIGHT;
use isopolis_sim::network::{LegControl, Light};

pub struct PropsPlugin;

impl Plugin for PropsPlugin {
    fn build(&self, app: &mut App) {
        app.add_systems(Startup, setup_props).add_systems(Update, (rebuild_props, update_lamps).chain());
    }
}

#[derive(Resource)]
struct PropAssets {
    cube: Handle<Mesh>,
    octagon: Handle<Mesh>,
    triangle: Handle<Mesh>,
    pole: Handle<StandardMaterial>,
    red: Handle<StandardMaterial>,
    white: Handle<StandardMaterial>,
    housing: Handle<StandardMaterial>,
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
        mats.add(StandardMaterial { base_color: c, perceptual_roughness: 0.6, ..default() })
    };
    let lamp = |mats: &mut Assets<StandardMaterial>, c: LinearRgba| {
        let dim = mats.add(StandardMaterial { base_color: Color::from(c * 0.15), perceptual_roughness: 0.4, ..default() });
        let lit = mats.add(StandardMaterial { base_color: Color::from(c), emissive: c * 6.0, ..default() });
        (dim, lit)
    };
    let assets = PropAssets {
        cube: meshes.add(Cuboid::new(1.0, 1.0, 1.0)),
        octagon: meshes.add(Cylinder::new(0.5, 1.0).mesh().resolution(8)),
        triangle: meshes.add(Cylinder::new(0.5, 1.0).mesh().resolution(3)),
        pole: flat(&mut mats, Color::srgb(0.32, 0.33, 0.35)),
        red: flat(&mut mats, Color::srgb(0.78, 0.08, 0.08)),
        white: flat(&mut mats, Color::srgb(0.95, 0.95, 0.95)),
        housing: flat(&mut mats, Color::srgb(0.12, 0.13, 0.12)),
        lamps: [
            lamp(&mut mats, LinearRgba::rgb(1.0, 0.08, 0.05)),
            lamp(&mut mats, LinearRgba::rgb(1.0, 0.6, 0.05)),
            lamp(&mut mats, LinearRgba::rgb(0.1, 1.0, 0.35)),
        ],
    };
    commands.insert_resource(assets);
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
    let geom = world.road_geometry();
    let lanes = world.lanes();
    for (ji, j) in lanes.junctions.iter().enumerate() {
        let Some(jg) = geom.nodes.get(&j.node) else {
            continue;
        };
        for (li, leg) in jg.legs.iter().enumerate() {
            if leg.lanes_in == 0 {
                continue;
            }
            // On the arriving driver's right, at the stop line.
            let right = leg.dir.perp();
            let base = jg.center.truncate() + leg.dir * (leg.lane_trim - 0.6) + right * (leg.paved.0 + 0.9);
            let z = jg.center.z + CURB_HEIGHT;
            let at = |p: Vec2, h: f32| to_bevy(p.extend(z + h));
            // Local frame: X across, Y up, Z towards the arriving drivers.
            let fwd = to_bevy(leg.dir.extend(0.0)).normalize();
            let frame = Quat::from_mat3(&Mat3::from_cols(Vec3::Y.cross(fwd), Vec3::Y, fwd));
            // Sign plates are thin cylinders: turn their axis to face the drivers.
            let facing = frame * Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
            let pole = |commands: &mut Commands, p: Vec2, h: f32| {
                commands.spawn((
                    Prop,
                    Mesh3d(assets.cube.clone()),
                    MeshMaterial3d(assets.pole.clone()),
                    Transform::from_translation(at(p, h * 0.5)).with_scale(Vec3::new(0.12, h, 0.12)),
                ));
            };
            match leg.control {
                LegControl::Stop => {
                    pole(&mut commands, base, 2.3);
                    commands.spawn((
                        Prop,
                        Mesh3d(assets.octagon.clone()),
                        MeshMaterial3d(assets.red.clone()),
                        Transform::from_translation(at(base + leg.dir * 0.08, 2.4))
                            .with_rotation(facing)
                            .with_scale(Vec3::new(0.9, 0.04, 0.9)),
                    ));
                }
                LegControl::Yield => {
                    pole(&mut commands, base, 2.0);
                    // Point-down triangle: turn the prism's corner to the bottom.
                    let rot = facing * Quat::from_rotation_y(std::f32::consts::FRAC_PI_2);
                    commands.spawn((
                        Prop,
                        Mesh3d(assets.triangle.clone()),
                        MeshMaterial3d(assets.white.clone()),
                        Transform::from_translation(at(base + leg.dir * 0.08, 2.35))
                            .with_rotation(rot)
                            .with_scale(Vec3::new(1.0, 0.04, 1.0)),
                    ));
                }
                LegControl::Signal => {
                    pole(&mut commands, base, 5.6);
                    // Mast arm over the arriving lanes.
                    let reach = (leg.paved.0 * 0.7).max(2.0);
                    let mid = base - right * (reach * 0.5);
                    let arm_dir = to_bevy((-right).extend(0.0)).normalize();
                    commands.spawn((
                        Prop,
                        Mesh3d(assets.cube.clone()),
                        MeshMaterial3d(assets.pole.clone()),
                        Transform::from_translation(at(mid, 5.5))
                            .with_rotation(Quat::from_rotation_arc(Vec3::X, arm_dir))
                            .with_scale(Vec3::new(reach, 0.12, 0.12)),
                    ));
                    let mut heads = vec![(base - right * reach, 4.6), (base + leg.dir * 0.2, 3.0)];
                    // Far-side head across the junction, on the drivers' right, facing them.
                    if let Some(o) = jg.legs.iter().find(|o| o.dir.dot(leg.dir) < -0.9) {
                        let far = jg.center.truncate() + o.dir * (o.trim + 1.2) + right * (o.paved.1 + 0.9);
                        pole(&mut commands, far, 3.4);
                        heads.push((far + leg.dir * 0.2, 3.4));
                    }
                    for (head, h) in heads {
                        commands.spawn((
                            Prop,
                            Mesh3d(assets.cube.clone()),
                            MeshMaterial3d(assets.housing.clone()),
                            Transform::from_translation(at(head, h)).with_rotation(frame).with_scale(Vec3::new(0.45, 1.25, 0.35)),
                        ));
                        for (k, color) in [Light::Red, Light::Amber, Light::Green].into_iter().enumerate() {
                            let p = head + leg.dir * 0.2;
                            commands.spawn((
                                Prop,
                                Lamp { junction: ji as u32, leg: li as u8, color, lit: false },
                                Mesh3d(assets.cube.clone()),
                                MeshMaterial3d(assets.lamps[k].0.clone()),
                                Transform::from_translation(at(p, h + 0.38 - k as f32 * 0.38))
                                    .with_rotation(frame)
                                    .with_scale(Vec3::splat(0.27)),
                            ));
                        }
                    }
                }
                LegControl::Priority => {}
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
