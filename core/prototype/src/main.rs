#![allow(clippy::too_many_arguments, clippy::type_complexity)] // Bevy systems and queries.
//! Isopolis prototype: a Bevy app driving the headless `isopolis-sim` world.
//!
//! Controls are listed in the on-screen help and in `core/README.md`.

mod camera;
mod props;
mod scene;
mod tools;

use bevy::diagnostic::FrameTimeDiagnosticsPlugin;
use bevy::prelude::*;
use isopolis_sim::{DT, World, WorldConfig};

/// Sim coordinates (x east, y north, z up) → Bevy (x right, y up, z toward viewer).
pub fn to_bevy(p: Vec3) -> Vec3 {
    Vec3::new(p.x, p.z, -p.y)
}

/// Bevy → sim ground point.
pub fn to_sim2(p: Vec3) -> Vec2 {
    Vec2::new(p.x, -p.z)
}

#[derive(Resource)]
pub struct Sim {
    pub world: World,
    pub paused: bool,
    /// Simulation speed multiplier (1 = real time).
    pub speed: f32,
    pub accumulator: f32,
}

/// `ISOPOLIS_STRESS=<lines>,<vehicles>`: a large grid city kept full of random trips.
#[derive(Resource, Clone, Copy)]
struct Stress {
    vehicles: usize,
}

fn main() {
    let stress = std::env::var("ISOPOLIS_STRESS").ok().map(|v| {
        let mut it = v.split(',').map(|x| x.trim().parse::<usize>().ok());
        let lines = it.next().flatten().unwrap_or(40);
        let vehicles = it.next().flatten().unwrap_or(20_000);
        (lines as u32, vehicles)
    });
    let world = match stress {
        Some((lines, vehicles)) => World::grid_city(lines, vehicles),
        None => World::demo(WorldConfig::default()),
    };
    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window { title: "Isopolis — prototype".into(), resolution: (1600, 1000).into(), ..default() }),
            ..default()
        }))
        .add_plugins(FrameTimeDiagnosticsPlugin::default())
        .insert_resource(Sim { world, paused: false, speed: 2.0, accumulator: 0.0 })
        .add_plugins((camera::CameraPlugin, scene::ScenePlugin, tools::ToolsPlugin, props::PropsPlugin))
        .add_systems(Update, step_sim.before(scene::SceneSet))
        .insert_resource(Stress { vehicles: stress.map_or(0, |s| s.1) })
        .add_systems(Update, top_up_trips.before(step_sim).run_if(|s: Res<Stress>| s.vehicles > 0))
        .add_systems(Update, autoshot.run_if(|| std::env::var_os("ISOPOLIS_SHOTS").is_some()))
        .run();
}

/// Scripted screenshots for automated visual checks: `ISOPOLIS_SHOTS=<dir> cargo run`.
fn autoshot(
    mut commands: Commands,
    mut frame: Local<u32>,
    mut cam: ResMut<camera::IsoCamera>,
    mut exit: MessageWriter<AppExit>,
    sim: Res<Sim>,
) {
    use bevy::render::view::screenshot::{Screenshot, save_to_disk};
    let dir = std::env::var("ISOPOLIS_SHOTS").unwrap_or_default();
    *frame += 1;
    let shot = |commands: &mut Commands, name: &str| {
        commands.spawn(Screenshot::primary_window()).observe(save_to_disk(format!("{dir}/{name}.png")));
    };
    match *frame {
        150 => shot(&mut commands, "1_overview"),
        160 => cam.set_zoom(170.0),
        280 => shot(&mut commands, "2_closeup"),
        290 => cam.angle += 1,
        380 => shot(&mut commands, "3_rotated"),
        390 => {
            // Diagonal avenue crossing streets mid-block, south-west of the center.
            let c = Vec3::new(80.0 * 16.0 - 12.0 * 16.0, 0.0, -(80.0 * 16.0 - 15.0 * 16.0));
            cam.focus = Vec3::new(c.x, cam.focus.y, c.z);
            cam.set_zoom(220.0);
        }
        480 => shot(&mut commands, "4_diagonal"),
        490 => {
            // The curved country road leaving town to the south.
            cam.focus = Vec3::new((80.0 - 12.0) * 16.0, cam.focus.y, -(80.0 - 40.0) * 16.0);
            cam.set_zoom(300.0);
        }
        580 => shot(&mut commands, "5_curve"),
        590 => {
            // A two-way dead end with its turning bulb.
            if let Some(j) = sim.world.road_geometry().nodes.values().find(|j| j.bulb.is_some()) {
                let c = to_bevy(j.center);
                cam.focus = Vec3::new(c.x, cam.focus.y, c.z);
                cam.set_zoom(90.0);
            }
        }
        680 => shot(&mut commands, "6_dead_end"),
        690 => {
            // A signalised junction with its props.
            use isopolis_sim::network::JunctionControl;
            if let Some(j) = sim.world.road_geometry().nodes.values().find(|j| j.control.control == JunctionControl::Signals) {
                let c = to_bevy(j.center);
                cam.focus = Vec3::new(c.x, cam.focus.y, c.z);
                cam.set_zoom(80.0);
            }
        }
        780 => shot(&mut commands, "7_props"),
        820 => {
            exit.write(AppExit::Success);
        }
        _ => {}
    }
}

/// Stress mode: keep the city at its vehicle target with random trips.
fn top_up_trips(
    mut sim: ResMut<Sim>,
    stress: Res<Stress>,
    time: Res<Time>,
    diagnostics: Res<bevy::diagnostic::DiagnosticsStore>,
    mut last_log: Local<f32>,
) {
    let missing = stress.vehicles.saturating_sub(sim.world.traffic.len());
    sim.world.spawn_random_trips(missing.min(300));
    if time.elapsed_secs() - *last_log > 5.0 {
        *last_log = time.elapsed_secs();
        let fps = diagnostics.get(&FrameTimeDiagnosticsPlugin::FPS).and_then(|d| d.smoothed()).unwrap_or(0.0);
        println!("stress: {} vehicles, {fps:.0} fps", sim.world.traffic.len());
    }
}

fn step_sim(time: Res<Time>, mut sim: ResMut<Sim>, mut interp: ResMut<scene::VehicleInterp>) {
    if sim.paused {
        return;
    }
    let sim = &mut *sim;
    sim.accumulator += time.delta_secs().min(0.1) * sim.speed;
    let mut steps = 0;
    while sim.accumulator >= DT && steps < 200 {
        if sim.accumulator < 2.0 * DT {
            // Last step this frame: remember poses for smooth interpolation.
            interp.capture(&sim.world);
        }
        sim.world.step();
        sim.accumulator -= DT;
        steps += 1;
    }
    if steps == 200 {
        sim.accumulator = 0.0;
    }
    interp.alpha = (sim.accumulator / DT).clamp(0.0, 1.0);
}
