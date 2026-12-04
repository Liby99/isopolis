//! Player tools (all go through `isopolis_sim::Command`) and the HUD.

use crate::camera::{IsoCamera, MainCamera};
use crate::{Sim, to_bevy, to_sim2};
use bevy::diagnostic::{DiagnosticsStore, FrameTimeDiagnosticsPlugin};
use bevy::prelude::*;
use isopolis_sim::geom::{CELL, Cell, CellRect};
use isopolis_sim::network::network::shape_centerline;
use isopolis_sim::network::{HalfPos, PresetId, RoadCatalog};
use isopolis_sim::{Command, RoadPlan, World, Zone};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tool {
    Inspect,
    /// Road of the given base width (1 or 2); the preset is chosen per width.
    Road(u8),
    Zone(Zone),
    Bulldoze,
    Raise,
    Lower,
}

/// Presets of a given base width, in catalog order.
fn presets_of_width(cat: &RoadCatalog, width: u8) -> Vec<PresetId> {
    (0..cat.presets.len() as PresetId).filter(|&p| cat.base_of(p).width == width).collect()
}

impl Tool {
    fn label(self) -> &'static str {
        match self {
            Tool::Inspect => "Inspect",
            Tool::Road(_) => "Road",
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
    /// Exact ground point under the cursor (sim meters).
    hover_world: Option<Vec2>,
    road_start: Option<HalfPos>,
    /// Selected preset index per width (1, 2).
    preset_idx: [usize; 2],
    /// `Some(size class)` for smooth curves, `None` for 45° bends.
    curve: Option<u8>,
    last_curve: u8,
    /// Cached preview: (from, to, preset, curve) → plan.
    plan: Option<((HalfPos, HalfPos, PresetId, Option<u8>), RoadPlan)>,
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
            hover_world: None,
            road_start: None,
            preset_idx: [0, 0],
            curve: None,
            last_curve: 2,
            plan: None,
            message: "Welcome to Isopolis. Press H to toggle help.".into(),
            terraform_cooldown: 0.0,
        })
        .add_systems(Startup, spawn_hud)
        .add_systems(Update, (select_tool, pick, use_tool, draw_preview, update_hud).chain());
    }
}

const HELP: &str = "\
[1] Road, 1 cell wide (press again to cycle)  [2] Road, 2 cells wide (cycle)  [C] Curves on/off  [V] Curve size
[3] Residential  [4] Commercial  [5] Office  [6] Industrial  [7] De-zone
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
        (KeyCode::Digit1, Tool::Road(1)),
        (KeyCode::Digit2, Tool::Road(2)),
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
            if let (Tool::Road(w), Tool::Road(cur)) = (t, ts.tool)
                && w == cur
            {
                let n = presets_of_width(sim.world.catalog(), w).len();
                let i = &mut ts.preset_idx[w as usize - 1];
                *i = (*i + 1) % n;
            }
            ts.tool = t;
            ts.drag_start = None;
            ts.road_start = None;
        }
    }
    if keys.just_pressed(KeyCode::KeyC) {
        ts.curve = if ts.curve.is_some() { None } else { Some(ts.last_curve) };
    }
    if keys.just_pressed(KeyCode::KeyV) {
        ts.last_curve = (ts.last_curve + 1) % 5;
        if ts.curve.is_some() {
            ts.curve = Some(ts.last_curve);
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
    ts.hover_world = None;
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
            ts.hover_world = Some(to_sim2(p));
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
                    world.is_road_cell(hover),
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
        Tool::Road(width) => {
            let hw = ts.hover_world.unwrap_or(hover.center());
            if mouse.just_pressed(MouseButton::Left) {
                ts.road_start = Some(HalfPos::round(hw));
            }
            let Some(start) = ts.road_start else { return };
            let preset = selected_preset(world, &ts, width);
            let key = (start, HalfPos::round(hw), preset, ts.curve);
            if ts.plan.as_ref().is_none_or(|(k, _)| *k != key) {
                let id = &world.catalog().preset(preset).id;
                let plan = world.plan_road(key.0, key.1, id, key.3);
                ts.plan = Some((key, plan));
            }
            if mouse.just_released(MouseButton::Left) {
                ts.road_start = None;
                ts.plan = None;
                let id = world.catalog().preset(preset).id.clone();
                let name = world.catalog().preset(preset).name.clone();
                ts.message = match world.apply(&Command::BuildRoad { from: key.0, to: key.1, preset: id, curve: key.3 }) {
                    Ok(o) => format!("{name}: {} cells, -${}", o.cells_changed, o.cost),
                    Err(e) => format!("Cannot build {name}: {e}"),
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

fn selected_preset(world: &World, ts: &ToolState, width: u8) -> PresetId {
    let list = presets_of_width(world.catalog(), width);
    list[ts.preset_idx[width as usize - 1] % list.len()]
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
        (Tool::Road(_), _) if ts.road_start.is_some() => {
            let Some((_, plan)) = &ts.plan else { return };
            let ok = plan.error.is_none();
            let color = if ok { Color::srgb(0.3, 0.9, 1.0) } else { Color::srgb(1.0, 0.3, 0.2) };
            let lift = |p: Vec2| to_bevy(Vec3::new(p.x, p.y, t.height_at(p).max(0.0) + 1.5));
            for piece in &plan.pieces {
                let line = shape_centerline(piece.a.world(), piece.b.world(), piece.shape);
                for w in line.windows(2) {
                    gizmos.line(lift(w[0].p), lift(w[1].p), color);
                }
            }
            let cell_color = color.with_alpha(0.45);
            for c in &plan.cells {
                cell_outline(&mut gizmos, &sim, CellRect::from_corners(*c, *c), cell_color);
            }
        }
        (Tool::Road(_), _) => {
            // Snap marker at the lattice point under the cursor.
            if let Some(hw) = ts.hover_world {
                let p = HalfPos::round(hw).world();
                let c = to_bevy(Vec3::new(p.x, p.y, t.height_at(p).max(0.0) + 1.5));
                gizmos.circle(Isometry3d::new(c, Quat::from_rotation_x(std::f32::consts::FRAC_PI_2)), 3.0, Color::srgb(0.3, 0.9, 1.0));
            }
            let _ = center(hover);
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
         Vehicles {}   trips done {}   stuck {}   roads {} segments   buildings {}\n\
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
        w.roads.segment_count(),
        w.buildings.len(),
        tool_label(w, &ts),
        ts.message,
    );
}

fn tool_label(w: &World, ts: &ToolState) -> String {
    match ts.tool {
        Tool::Road(width) => {
            let p = w.catalog().preset(selected_preset(w, ts, width));
            let curve = match ts.curve {
                Some(c) => format!("curves, radius {} cells", isopolis_sim::network::catalog::CURVE_RADII_CELLS[c as usize]),
                None => "45° bends".into(),
            };
            let plan = match &ts.plan {
                Some((_, pl)) if ts.road_start.is_some() => match &pl.error {
                    None => format!("   cost ${}", pl.cost),
                    Some(e) => format!("   {e}"),
                },
                _ => String::new(),
            };
            format!("{} (width {width}, {curve}){plan}", p.name)
        }
        t => t.label().into(),
    }
}
