//! Player tools (all go through `isopolis_sim::Command`) and the HUD.

use crate::camera::{IsoCamera, MainCamera};
use crate::{Sim, to_bevy, to_sim2};
use bevy::diagnostic::{DiagnosticsStore, FrameTimeDiagnosticsPlugin};
use bevy::prelude::*;
use isopolis_sim::geom::{CELL, Cell, CellRect};
use isopolis_sim::network::{RoadGraph, RoadKind};
use isopolis_sim::{Command, Zone};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tool {
    Inspect,
    Road(RoadKind),
    Zone(Zone),
    Bulldoze,
    Raise,
    Lower,
}

impl Tool {
    fn label(self) -> &'static str {
        match self {
            Tool::Inspect => "Inspect",
            Tool::Road(RoadKind::Street) => "Street",
            Tool::Road(RoadKind::Avenue) => "Avenue",
            Tool::Zone(Zone::Residential) => "Zone: Residential",
            Tool::Zone(Zone::Commercial) => "Zone: Commercial",
            Tool::Zone(Zone::Office) => "Zone: Office",
            Tool::Zone(Zone::Industrial) => "Zone: Industrial",
            Tool::Zone(Zone::None) => "De-zone",
            Tool::Bulldoze => "Bulldoze",
            Tool::Raise => "Raise terrain",
            Tool::Lower => "Lower terrain",
        }
    }
}

#[derive(Resource)]
struct ToolState {
    tool: Tool,
    drag_start: Option<Cell>,
    hover: Option<Cell>,
    message: String,
    terraform_cooldown: f32,
}

#[derive(Component)]
struct Hud;

pub struct ToolsPlugin;

impl Plugin for ToolsPlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(ToolState {
            tool: Tool::Inspect,
            drag_start: None,
            hover: None,
            message: "Welcome to Isopolis. Press H to toggle help.".into(),
            terraform_cooldown: 0.0,
        })
        .add_systems(Startup, spawn_hud)
        .add_systems(Update, (select_tool, pick, use_tool, draw_preview, update_hud).chain());
    }
}

const HELP: &str = "\
[1] Street  [2] Avenue  [3] Residential  [4] Commercial  [5] Office  [6] Industrial  [7] De-zone
[8] Bulldoze  [9] Raise  [0] Lower  [Esc] Inspect   — drag with left mouse to apply
[Q/E] Rotate view  [WASD / right-drag] Pan  [Scroll / +-] Zoom
[Space] Pause  [ [ / ] ] Sim speed  [Cmd/Ctrl+Z] Undo  [H] Help";

fn spawn_hud(mut commands: Commands) {
    commands.spawn((
        Hud,
        Text::new(""),
        TextFont { font_size: FontSize::Px(15.0), ..default() },
        TextColor(Color::WHITE),
        Node { position_type: PositionType::Absolute, top: px(10), left: px(12), ..default() },
        BackgroundColor(Color::srgba(0.0, 0.0, 0.0, 0.45)),
    ));
}

fn select_tool(keys: Res<ButtonInput<KeyCode>>, mut ts: ResMut<ToolState>, mut sim: ResMut<Sim>, mut help: Local<bool>) {
    let map = [
        (KeyCode::Digit1, Tool::Road(RoadKind::Street)),
        (KeyCode::Digit2, Tool::Road(RoadKind::Avenue)),
        (KeyCode::Digit3, Tool::Zone(Zone::Residential)),
        (KeyCode::Digit4, Tool::Zone(Zone::Commercial)),
        (KeyCode::Digit5, Tool::Zone(Zone::Office)),
        (KeyCode::Digit6, Tool::Zone(Zone::Industrial)),
        (KeyCode::Digit7, Tool::Zone(Zone::None)),
        (KeyCode::Digit8, Tool::Bulldoze),
        (KeyCode::Digit9, Tool::Raise),
        (KeyCode::Digit0, Tool::Lower),
        (KeyCode::Escape, Tool::Inspect),
    ];
    for (k, t) in map {
        if keys.just_pressed(k) {
            ts.tool = t;
            ts.drag_start = None;
        }
    }
    if keys.just_pressed(KeyCode::Space) {
        sim.paused = !sim.paused;
    }
    if keys.just_pressed(KeyCode::BracketRight) {
        sim.speed = (sim.speed * 2.0).min(64.0);
    }
    if keys.just_pressed(KeyCode::BracketLeft) {
        sim.speed = (sim.speed * 0.5).max(0.25);
    }
    let cmd = keys.pressed(KeyCode::SuperLeft) || keys.pressed(KeyCode::SuperRight) || keys.pressed(KeyCode::ControlLeft);
    if cmd && keys.just_pressed(KeyCode::KeyZ) {
        ts.message = if sim.world.undo() { "Undone.".into() } else { "Nothing to undo.".into() };
    }
    if keys.just_pressed(KeyCode::KeyH) {
        *help = !*help;
        ts.message = if *help { HELP.into() } else { String::new() };
    }
}

/// Ray-march the cursor ray against the terrain heightfield.
fn pick(
    sim: Res<Sim>,
    mut ts: ResMut<ToolState>,
    window: Single<&Window>,
    camera: Single<(&Camera, &GlobalTransform), With<MainCamera>>,
) {
    ts.hover = None;
    let (camera, cam_tf) = *camera;
    let Some(cursor) = window.cursor_position() else { return };
    let Ok(ray) = camera.viewport_to_world(cam_tf, cursor) else { return };
    let terrain = &sim.world.terrain;
    let h = |p: Vec3| p.y - terrain.height_at(to_sim2(p)).max(isopolis_sim::SEA_LEVEL);
    let dir = *ray.direction;
    let (mut t0, step) = (0.0f32, 4.0f32);
    let mut prev = ray.origin;
    let mut hit = None;
    for _ in 0..4000 {
        let t1 = t0 + step;
        let p = ray.origin + dir * t1;
        if h(p) <= 0.0 {
            // Bisection refine.
            let (mut a, mut b) = (t0, t1);
            for _ in 0..20 {
                let m = 0.5 * (a + b);
                if h(ray.origin + dir * m) > 0.0 { a = m } else { b = m }
            }
            hit = Some(ray.origin + dir * b);
            break;
        }
        prev = p;
        t0 = t1;
    }
    let _ = prev;
    if let Some(p) = hit {
        let c = Cell::from_world(to_sim2(p));
        if sim.world.bounds().contains(c) {
            ts.hover = Some(c);
        }
    }
}

fn use_tool(
    time: Res<Time>,
    mouse: Res<ButtonInput<MouseButton>>,
    mut ts: ResMut<ToolState>,
    mut sim: ResMut<Sim>,
) {
    let Some(hover) = ts.hover else {
        if mouse.just_released(MouseButton::Left) {
            ts.drag_start = None;
        }
        return;
    };
    let world = &mut sim.world;
    match ts.tool {
        Tool::Inspect => {
            if mouse.just_pressed(MouseButton::Left) {
                let b = world.buildings.get(&hover);
                ts.message = format!(
                    "Cell ({}, {})  height {:.1} m  zone {:?}  road {}  {}",
                    hover.x,
                    hover.y,
                    world.terrain.cell_height(hover),
                    world.zone(hover),
                    world.roads.is_road_cell(hover),
                    b.map(|b| format!("building L{} cap {}", b.level, b.capacity())).unwrap_or_default()
                );
            }
        }
        Tool::Raise | Tool::Lower => {
            ts.terraform_cooldown -= time.delta_secs();
            if mouse.pressed(MouseButton::Left) && ts.terraform_cooldown <= 0.0 {
                ts.terraform_cooldown = 0.12;
                let delta = if ts.tool == Tool::Raise { 2.0 } else { -2.0 };
                let r = world.apply(&Command::Terraform { center: hover, radius: 4.0, delta });
                ts.message = match r {
                    Ok(o) => format!("Terraform: -${}", o.cost),
                    Err(e) => format!("Cannot terraform: {e}"),
                };
            }
        }
        tool => {
            if mouse.just_pressed(MouseButton::Left) {
                ts.drag_start = Some(hover);
            }
            if mouse.just_released(MouseButton::Left)
                && let Some(start) = ts.drag_start.take() {
                    let cmd = match tool {
                        Tool::Road(kind) => Command::BuildRoad { from: start, to: hover, kind },
                        Tool::Zone(zone) => Command::Zone { rect: CellRect::from_corners(start, hover), zone },
                        _ => Command::Bulldoze { rect: CellRect::from_corners(start, hover) },
                    };
                    ts.message = match world.apply(&cmd) {
                        Ok(o) => format!("{}: {} cells, -${}", tool.label(), o.cells_changed, o.cost),
                        Err(e) => format!("Cannot do that: {e}"),
                    };
                }
        }
    }
}

fn cell_outline(gizmos: &mut Gizmos, sim: &Sim, rect: CellRect, color: Color) {
    let t = &sim.world.terrain;
    let p = |x: i32, y: i32| to_bevy(Vec3::new(x as f32 * CELL, y as f32 * CELL, t.corner(x, y).max(0.0) + 1.0));
    let (x0, y0, x1, y1) = (rect.min.x, rect.min.y, rect.max.x + 1, rect.max.y + 1);
    for x in x0..x1 {
        gizmos.line(p(x, y0), p(x + 1, y0), color);
        gizmos.line(p(x, y1), p(x + 1, y1), color);
    }
    for y in y0..y1 {
        gizmos.line(p(x0, y), p(x0, y + 1), color);
        gizmos.line(p(x1, y), p(x1, y + 1), color);
    }
}

fn draw_preview(mut gizmos: Gizmos, ts: Res<ToolState>, sim: Res<Sim>) {
    let Some(hover) = ts.hover else { return };
    let t = &sim.world.terrain;
    let center = |c: Cell| {
        let p = c.center();
        to_bevy(Vec3::new(p.x, p.y, t.height_at(p).max(0.0) + 1.5))
    };
    match (ts.tool, ts.drag_start) {
        (Tool::Road(_), Some(start)) => {
            let ok = sim.world.roads.plan_road(start, hover, sim.world.bounds()).is_ok();
            let color = if ok { Color::srgb(0.3, 0.9, 1.0) } else { Color::srgb(1.0, 0.3, 0.2) };
            let path = RoadGraph::octilinear_path(start, hover);
            for w in path.windows(2) {
                gizmos.line(center(w[0]), center(w[1]), color);
            }
        }
        (Tool::Zone(z), Some(start)) => {
            let color = match z {
                Zone::Residential => Color::srgb(0.3, 1.0, 0.4),
                Zone::Commercial => Color::srgb(0.3, 0.6, 1.0),
                Zone::Office => Color::srgb(0.8, 0.5, 1.0),
                Zone::Industrial => Color::srgb(1.0, 0.85, 0.2),
                Zone::None => Color::WHITE,
            };
            cell_outline(&mut gizmos, &sim, CellRect::from_corners(start, hover), color);
        }
        (Tool::Bulldoze, Some(start)) => {
            cell_outline(&mut gizmos, &sim, CellRect::from_corners(start, hover), Color::srgb(1.0, 0.3, 0.2));
        }
        (Tool::Raise | Tool::Lower, _) => {
            cell_outline(&mut gizmos, &sim, CellRect::from_corners(Cell::new(hover.x - 3, hover.y - 3), Cell::new(hover.x + 3, hover.y + 3)), Color::srgb(1.0, 0.8, 0.4));
        }
        _ => cell_outline(&mut gizmos, &sim, CellRect::from_corners(hover, hover), Color::WHITE),
    }
}

fn update_hud(
    sim: Res<Sim>,
    ts: Res<ToolState>,
    cam: Res<IsoCamera>,
    diagnostics: Res<DiagnosticsStore>,
    mut hud: Single<&mut Text, With<Hud>>,
) {
    let w = &sim.world;
    let fps = diagnostics
        .get(&FrameTimeDiagnosticsPlugin::FPS)
        .and_then(|d| d.smoothed())
        .unwrap_or(0.0);
    let tod = w.time_of_day() * 24.0;
    let speed = if sim.paused { "paused".to_string() } else { format!("{}x", sim.speed) };
    hud.0 = format!(
        "ISOPOLIS prototype   {:02}:{:02}   speed {}   view {}   fps {:.0}\n\
         Funds ${}   Population {}   Jobs {}   Demand R {:+.0} / Jobs {:+.0}\n\
         Vehicles {}   trips done {}   stuck {}   roads {} edges   buildings {}\n\
         Tool: {}\n{}",
        tod as u32,
        ((tod.fract()) * 60.0) as u32,
        speed,
        ["NE", "NW", "SW", "SE"][cam.angle.rem_euclid(4) as usize],
        fps,
        w.funds,
        w.population(),
        w.jobs(),
        w.residential_demand(),
        w.job_demand(),
        w.traffic.len(),
        w.traffic.stats.arrived,
        w.traffic.stats.removed_stuck,
        w.roads.edge_count(),
        w.buildings.len(),
        ts.tool.label(),
        ts.message,
    );
}
