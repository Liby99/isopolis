//! Player tools (all go through `isopolis_sim::Command`) and the HUD.

use crate::camera::{IsoCamera, MainCamera};
use crate::{Sim, to_bevy, to_sim2};
use bevy::diagnostic::{DiagnosticsStore, FrameTimeDiagnosticsPlugin};
use bevy::prelude::*;
use isopolis_sim::geom::Dir8;
use isopolis_sim::geom::{CELL, Cell, CellRect};
use isopolis_sim::network::catalog::{LaneDir, SectionKind};
use isopolis_sim::network::geometry::{NodeKind, sample_line};
use isopolis_sim::network::network::shape_centerline;
use isopolis_sim::network::rules::{self, LaneRestriction, UTURN};
use isopolis_sim::network::{Arrows, HalfPos, JunctionControl, NodeId, PresetId, RoadCatalog, SegmentId};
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
    /// Traffic rules at junctions: control, crosswalks, lane arrows.
    Junction,
    /// Per-road settings: speed limit, lane restrictions, zone contents.
    RoadSettings,
    /// Place and remove props.
    Props,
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
            Tool::Junction => "Junction rules",
            Tool::RoadSettings => "Road settings",
            Tool::Props => "Props",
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
    /// Selected placeable prop (index among placeable props) and its heading.
    prop_idx: usize,
    prop_heading: f32,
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
            prop_idx: 0,
            prop_heading: 0.0,
        })
        .add_systems(Startup, spawn_hud)
        .add_systems(Update, (select_tool, pick, use_tool, draw_preview, update_hud).chain());
    }
}

const HELP: &str = "\
[1] Road, 1 cell wide (press again to cycle)  [2] Road, 2 cells wide (cycle)  [C] Curves on/off  [V] Curve size
[3] Residential  [4] Commercial  [5] Office  [6] Industrial  [7] De-zone
[8] Bulldoze  [9] Raise  [0] Lower  [Esc] Inspect   — drag with left mouse to apply
[J] Junction rules: click = control, Shift+click = lane arrows, Alt+click = crosswalk, Cmd+click = priority, T = turn bans, Backspace = reset
[K] Road settings: click = speed limit, Shift+click = lane restriction, Alt+click = zone contents, Backspace = reset
[P] Props (press again to cycle): click = place, R = rotate, Backspace = remove near cursor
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
        (KeyCode::KeyJ, Tool::Junction),
        (KeyCode::KeyK, Tool::RoadSettings),
        (KeyCode::KeyP, Tool::Props),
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
            if t == Tool::Props && ts.tool == Tool::Props {
                ts.prop_idx += 1;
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
    let Some(cursor) = window.cursor_position() else {
        return;
    };
    let Ok(ray) = camera.viewport_to_world(cam_tf, cursor) else {
        return;
    };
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
    keys: Res<ButtonInput<KeyCode>>,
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
        Tool::Junction => {
            let Some(hw) = ts.hover_world else { return };
            let Some(t) = junction_target(world, hw) else {
                return;
            };
            let (shift, alt, cmd) = modifiers(&keys);
            let cmds: Vec<Command> = if keys.just_pressed(KeyCode::Backspace) {
                junction_reset(world, &t)
            } else if keys.just_pressed(KeyCode::KeyT) {
                const BANS: [Arrows; 6] = [0, rules::LEFT, rules::LEFT | UTURN, UTURN, rules::RIGHT, rules::STRAIGHT];
                let i = BANS.iter().position(|b| *b == t.banned).map_or(1, |i| (i + 1) % BANS.len());
                vec![Command::SetTurnRestrictions { node: t.pos, leg: t.leg, banned: BANS[i] }]
            } else if !mouse.just_pressed(MouseButton::Left) {
                vec![]
            } else if cmd {
                let next = match t.priority {
                    None => Some(true),
                    Some(true) => Some(false),
                    Some(false) => None,
                };
                vec![Command::SetLegPriority { node: t.pos, leg: t.leg, priority: next }]
            } else if alt {
                vec![Command::SetCrosswalk { node: t.pos, leg: t.leg, on: Some(!t.crosswalk) }]
            } else if shift {
                match t.lane {
                    Some((lane, cur, allowed)) => {
                        vec![Command::SetLaneArrows {
                            node: t.pos,
                            leg: t.leg,
                            lane,
                            arrows: next_arrows(cur, allowed, t.custom_arrow),
                        }]
                    }
                    None => vec![],
                }
            } else {
                let i = t.control_cfg.map(|c| JunctionControl::ALL.iter().position(|x| *x == c).unwrap() + 1).unwrap_or(0);
                vec![Command::SetJunctionControl { node: t.pos, control: JunctionControl::ALL.get(i).copied() }]
            };
            if !cmds.is_empty() {
                ts.message = match world.apply_plan(&cmds) {
                    Ok(_) => junction_summary(world, &t),
                    Err((_, e)) => format!("Cannot change junction: {e}"),
                };
            }
        }
        Tool::RoadSettings => {
            let Some(hw) = ts.hover_world else { return };
            let Some(t) = segment_target(world, hw) else { return };
            let (shift, alt, _) = modifiers(&keys);
            let cat = world.catalog();
            let cfg = world.roads.rules.segment(t.sid).cloned().unwrap_or_default();
            let cmds: Vec<Command> = if keys.just_pressed(KeyCode::Backspace) {
                let mut v = vec![];
                if cfg.speed_kmh.is_some() {
                    v.push(Command::SetSpeedLimit { from: t.a, to: t.b, kmh: None });
                }
                for &(fwd, lane) in cfg.restrictions.keys() {
                    let (from, to) = if fwd { (t.a, t.b) } else { (t.b, t.a) };
                    v.push(Command::SetLaneRestriction { from, to, lane, restriction: LaneRestriction::None });
                }
                for &zone in cfg.zones.keys() {
                    v.push(Command::SetZoneContents { from: t.a, to: t.b, zone, fill: None });
                }
                v
            } else if !mouse.just_pressed(MouseButton::Left) {
                vec![]
            } else if alt {
                match t.zone {
                    Some(z) => {
                        let options: Vec<&str> =
                            cat.fills.iter().filter(|f| cat.fill_fits(t.preset, z as usize, f)).map(|f| f.id.as_str()).collect();
                        let cur = cfg.zones.get(&z).and_then(|id| options.iter().position(|o| o == id));
                        let fill = match cur {
                            None => options.first().map(|s| s.to_string()),
                            Some(i) => options.get(i + 1).map(|s| s.to_string()),
                        };
                        vec![Command::SetZoneContents { from: t.a, to: t.b, zone: z, fill }]
                    }
                    None => vec![],
                }
            } else if shift {
                match t.lane {
                    Some((fwd, lane)) => {
                        let cur = cfg.restrictions.get(&(fwd, lane)).copied().unwrap_or_default();
                        let next = match cur {
                            LaneRestriction::None => LaneRestriction::BusOnly,
                            LaneRestriction::BusOnly => LaneRestriction::NoTrucks,
                            LaneRestriction::NoTrucks => LaneRestriction::None,
                        };
                        let (from, to) = if fwd { (t.a, t.b) } else { (t.b, t.a) };
                        vec![Command::SetLaneRestriction { from, to, lane, restriction: next }]
                    }
                    None => vec![],
                }
            } else {
                const SPEEDS: [Option<u16>; 5] = [None, Some(30), Some(50), Some(70), Some(90)];
                let cur = cfg.speed_kmh.map(|k| k.round() as u16);
                let i = SPEEDS.iter().position(|s| *s == cur).map_or(0, |i| (i + 1) % SPEEDS.len());
                vec![Command::SetSpeedLimit { from: t.a, to: t.b, kmh: SPEEDS[i] }]
            };
            if !cmds.is_empty() {
                ts.message = match world.apply_plan(&cmds) {
                    Ok(_) => segment_summary(world, t.a, t.b),
                    Err((_, e)) => format!("Cannot change road: {e}"),
                };
            }
        }
        Tool::Props => {
            let Some(hw) = ts.hover_world else { return };
            if keys.just_pressed(KeyCode::KeyR) {
                ts.prop_heading = (ts.prop_heading + std::f32::consts::FRAC_PI_4) % std::f32::consts::TAU;
            }
            let cmd = if keys.just_pressed(KeyCode::Backspace) {
                Some(Command::RemoveProps { center: hw, radius: 1.5 })
            } else if mouse.just_pressed(MouseButton::Left) {
                let id = selected_prop(world, &ts).map(|i| world.catalog().props[i].id.clone()).unwrap_or_default();
                Some(Command::PlaceProp { prop: id, pos: hw, heading: ts.prop_heading })
            } else {
                None
            };
            if let Some(cmd) = cmd {
                ts.message = match world.apply(&cmd) {
                    Ok(o) if matches!(cmd, Command::RemoveProps { .. }) => format!("Removed {} prop(s).", o.cells_changed),
                    Ok(o) => format!("Placed: -${}", o.cost),
                    Err(e) => format!("Cannot do that: {e}"),
                };
            }
        }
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
                    Ok(o) if o.notices.is_empty() => format!("{name}: {} cells, -${}", o.cells_changed, o.cost),
                    Ok(o) => format!("{name}: {} cells, -${}\n  {}", o.cells_changed, o.cost, o.notices.join("\n  ")),
                    Err(e) => format!("Cannot build {name}: {e}"),
                };
            }
        }
        tool => {
            if mouse.just_pressed(MouseButton::Left) {
                ts.drag_start = Some(hover);
            }
            if mouse.just_released(MouseButton::Left)
                && let Some(start) = ts.drag_start.take()
            {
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

/// The junction (and leg, lane) under the cursor.
struct JunctionTarget {
    node: NodeId,
    pos: HalfPos,
    leg: Dir8,
    crosswalk: bool,
    control_cfg: Option<JunctionControl>,
    /// (lane index from the curb, current arrows, arrows it may get)
    lane: Option<(u8, Arrows, Arrows)>,
    custom_arrow: bool,
    priority: Option<bool>,
    banned: Arrows,
}

fn modifiers(keys: &ButtonInput<KeyCode>) -> (bool, bool, bool) {
    let any = |a, b| keys.pressed(a) || keys.pressed(b);
    (
        any(KeyCode::ShiftLeft, KeyCode::ShiftRight),
        any(KeyCode::AltLeft, KeyCode::AltRight),
        any(KeyCode::SuperLeft, KeyCode::SuperRight) || any(KeyCode::ControlLeft, KeyCode::ControlRight),
    )
}

/// The road (and zone, lane) under the cursor.
struct SegmentTarget {
    sid: SegmentId,
    /// End nodes: `a → b` is the segment's forward direction.
    a: HalfPos,
    b: HalfPos,
    preset: PresetId,
    /// Zone index (left → right looking from `a` to `b`).
    zone: Option<u8>,
    /// (forward, lane index from the curb) of the car lane under the cursor.
    lane: Option<(bool, u8)>,
}

fn segment_target(world: &World, hw: Vec2) -> Option<SegmentTarget> {
    let geom = world.road_geometry();
    let (sid, s, dist) = geom
        .segs
        .iter()
        .flat_map(|(sid, sg)| {
            sg.line.windows(2).map(move |w| {
                let (a, b) = (w[0].p, w[1].p);
                let ab = b - a;
                let t = ((hw - a).dot(ab) / ab.length_squared().max(1e-6)).clamp(0.0, 1.0);
                (*sid, w[0].s + t * (w[1].s - w[0].s), (a + ab * t).distance(hw))
            })
        })
        .min_by(|x, y| x.2.total_cmp(&y.2))?;
    let sg = &geom.segs[&sid];
    let (p, d) = sample_line(&sg.line, s);
    let sec = geom.section_at(&world.roads, world.catalog(), sid, d);
    if dist > sec.total * 0.5 + 0.5 {
        return None;
    }
    let lat = (hw - p).dot(d.perp());
    let mid = |st: &isopolis_sim::network::catalog::SectionStrip| (st.left + st.right) * 0.5;
    let inside = |st: &isopolis_sim::network::catalog::SectionStrip| lat >= st.left.min(st.right) && lat <= st.left.max(st.right);
    let mut strips = sec.strips.clone();
    strips.sort_by(|x, y| mid(y).total_cmp(&mid(x)));
    // Zones are runs of fill strips between lanes, left to right.
    let (mut zone, mut runs, mut in_fill) = (None, 0u8, false);
    for st in &strips {
        if matches!(st.kind, SectionKind::Fill(..)) {
            if !in_fill {
                runs += 1;
                in_fill = true;
            }
            if inside(st) {
                zone = Some(runs - 1);
            }
        } else {
            in_fill = false;
        }
    }
    let preset = world.roads.segment(sid).preset;
    if runs as usize != world.catalog().zones_of(preset).len() {
        zone = None;
    }
    // Lanes count from the curb: forward lanes sit right (negative), backward left.
    let lane = [(true, LaneDir::Forward), (false, LaneDir::Backward)].into_iter().find_map(|(fwd, dir)| {
        let mut ls: Vec<_> = strips.iter().filter(|st| st.kind == SectionKind::Lane(dir)).collect();
        ls.sort_by(|x, y| if fwd { mid(x).total_cmp(&mid(y)) } else { mid(y).total_cmp(&mid(x)) });
        ls.iter().position(|st| inside(st)).map(|k| (fwd, k as u8))
    });
    let seg = world.roads.segment(sid);
    Some(SegmentTarget { sid, a: world.roads.node(seg.a).pos, b: world.roads.node(seg.b).pos, preset, zone, lane })
}

fn segment_summary(world: &World, a: HalfPos, b: HalfPos) -> String {
    let Some((sid, _)) = world.segment_between(a, b) else { return String::new() };
    let cat = world.catalog();
    let pid = world.roads.segment(sid).preset;
    let p = cat.preset(pid);
    let cfg = world.roads.rules.segment(sid).cloned().unwrap_or_default();
    let speed = match cfg.speed_kmh {
        Some(k) => format!("{k:.0} km/h (custom)"),
        None => format!("{:.0} km/h", cat.base_of(pid).speed_kmh),
    };
    let restr: Vec<String> =
        cfg.restrictions.iter().map(|((fwd, l), r)| format!("{} lane {l}: {r:?}", if *fwd { "fwd" } else { "back" })).collect();
    let zones: Vec<String> =
        cfg.zones.iter().map(|(z, id)| format!("zone {z}: {}", cat.fill(id).map(|f| f.name.as_str()).unwrap_or(id))).collect();
    format!("{}: {speed}\n  {}\n  {}", p.name, restr.join(", "), zones.join(", "))
}

fn selected_prop(world: &World, ts: &ToolState) -> Option<usize> {
    let list: Vec<usize> = world.catalog().props.iter().enumerate().filter(|(_, p)| p.placeable).map(|(i, _)| i).collect();
    (!list.is_empty()).then(|| list[ts.prop_idx % list.len()])
}

fn junction_target(world: &World, hw: Vec2) -> Option<JunctionTarget> {
    let geom = world.road_geometry();
    let (node, jg) = geom
        .nodes
        .iter()
        .filter(|(_, j)| j.legs.len() >= 2 && j.kind == NodeKind::Junction)
        .map(|(n, j)| (n, j, j.center.truncate().distance(hw)))
        .filter(|(_, j, d)| *d < j.legs.iter().map(|l| l.lane_trim + 8.0).fold(12.0, f32::max))
        .min_by(|a, b| a.2.total_cmp(&b.2))
        .map(|(n, j, _)| (*n, j))?;
    let rel = hw - jg.center.truncate();
    let li = (0..jg.legs.len()).max_by(|&a, &b| jg.legs[a].dir.dot(rel).total_cmp(&jg.legs[b].dir.dot(rel)))?;
    let leg = &jg.legs[li];
    let cfg = world.roads.rules.junction(node);
    let leg_cfg = world.roads.rules.leg(node, leg.dir8);
    // Arriving lanes sit on the arriving driver's right: `dir.perp()` side, curb lane outermost.
    let lateral = rel.dot(leg.dir.perp());
    let lane = (leg.lanes_in > 0 && lateral > 0.0).then(|| {
        // Junction legs in the lane graph share the geometry's order.
        let k = match world.lanes().junction_at(node).and_then(|j| j.legs.get(li)) {
            Some(l) => l
                .incoming
                .iter()
                .enumerate()
                .min_by(|a, b| {
                    let d = |id: u32| world.lanes().lane(id).path.points.last().unwrap().truncate().distance(hw);
                    d(*a.1).total_cmp(&d(*b.1))
                })
                .map(|(k, _)| k)
                .unwrap_or(0),
            None => 0,
        };
        let allowed = leg.available | if leg.lanes_out > 0 { UTURN } else { 0 };
        (k as u8, leg.arrows.get(k).copied().unwrap_or(0), allowed)
    });
    let custom_arrow = lane.is_some_and(|(k, ..)| leg_cfg.is_some_and(|c| c.lane_arrows.contains_key(&k)));
    Some(JunctionTarget {
        node,
        pos: world.roads.node(node).pos,
        leg: leg.dir8,
        crosswalk: leg.crosswalk,
        control_cfg: cfg.and_then(|c| c.control),
        lane,
        custom_arrow,
        priority: leg_cfg.and_then(|c| c.priority),
        banned: leg_cfg.map_or(0, |c| c.banned),
    })
}

/// Next arrow set in a fixed order of useful combinations; after the last, back to the default.
fn next_arrows(cur: Arrows, allowed: Arrows, custom: bool) -> Option<Arrows> {
    const ORDER: [Arrows; 9] = [
        rules::LEFT,
        rules::LEFT | rules::STRAIGHT,
        rules::STRAIGHT,
        rules::STRAIGHT | rules::RIGHT,
        rules::RIGHT,
        rules::LEFT | rules::RIGHT,
        rules::LEFT | rules::STRAIGHT | rules::RIGHT,
        rules::LEFT | UTURN,
        UTURN,
    ];
    let options: Vec<Arrows> = ORDER.iter().copied().filter(|a| a & !allowed == 0).collect();
    let i = options.iter().position(|a| *a == cur);
    match i {
        Some(i) if i + 1 < options.len() => Some(options[i + 1]),
        Some(_) if custom => None,
        Some(_) => options.first().copied(),
        None => options.first().copied(),
    }
}

fn junction_reset(world: &World, t: &JunctionTarget) -> Vec<Command> {
    let mut v = vec![];
    if t.control_cfg.is_some() {
        v.push(Command::SetJunctionControl { node: t.pos, control: None });
    }
    if let Some(cfg) = world.roads.rules.junction(t.node) {
        for (&d, leg) in &cfg.legs {
            let leg_dir = Dir8::from_index(d);
            if leg.crosswalk.is_some() {
                v.push(Command::SetCrosswalk { node: t.pos, leg: leg_dir, on: None });
            }
            if leg.priority.is_some() {
                v.push(Command::SetLegPriority { node: t.pos, leg: leg_dir, priority: None });
            }
            if leg.banned != 0 {
                v.push(Command::SetTurnRestrictions { node: t.pos, leg: leg_dir, banned: 0 });
            }
            for &lane in leg.lane_arrows.keys() {
                v.push(Command::SetLaneArrows { node: t.pos, leg: leg_dir, lane, arrows: None });
            }
        }
    }
    v
}

fn junction_summary(world: &World, t: &JunctionTarget) -> String {
    let Some(jg) = world.road_geometry().nodes.get(&t.node) else {
        return String::new();
    };
    let custom = if world.roads.rules.junction(t.node).is_some() { "custom" } else { "default" };
    let legs: Vec<String> = jg
        .legs
        .iter()
        .map(|l| {
            let arrows: Vec<String> = l.arrows.iter().map(|a| rules::arrows_label(*a)).collect();
            format!("{:?}: {:?}{} [{}]", l.dir8, l.control, if l.crosswalk { " +crosswalk" } else { "" }, arrows.join(" | "))
        })
        .collect();
    format!("Junction: {} ({custom})\n  {}", jg.control.control.name(), legs.join("\n  "))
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
                gizmos.circle(
                    Isometry3d::new(c, Quat::from_rotation_x(std::f32::consts::FRAC_PI_2)),
                    3.0,
                    Color::srgb(0.3, 0.9, 1.0),
                );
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
        (Tool::Junction, _) => {
            let Some(hw) = ts.hover_world else { return };
            let Some(tg) = junction_target(&sim.world, hw) else {
                return;
            };
            let jg = &sim.world.road_geometry().nodes[&tg.node];
            let up = |p: Vec2| to_bevy(p.extend(jg.center.z + 1.0));
            let c = jg.center.truncate();
            let flat = Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
            gizmos.circle(Isometry3d::new(up(c), flat), 6.0, Color::srgb(1.0, 0.85, 0.2));
            for l in &jg.legs {
                let color = if l.dir8 == tg.leg { Color::srgb(1.0, 0.85, 0.2) } else { Color::srgb(0.6, 0.6, 0.6) };
                gizmos.line(up(c + l.dir * 6.0), up(c + l.dir * (l.lane_trim + 4.0)), color);
            }
        }
        (Tool::RoadSettings, _) => {
            let Some(hw) = ts.hover_world else { return };
            let Some(tg) = segment_target(&sim.world, hw) else { return };
            let sg = &sim.world.road_geometry().segs[&tg.sid];
            let z = sim.world.roads.node(sim.world.roads.segment(tg.sid).a).elevation + 1.0;
            for w in sg.line.windows(2) {
                gizmos.line(to_bevy(w[0].p.extend(z)), to_bevy(w[1].p.extend(z)), Color::srgb(1.0, 0.85, 0.2));
            }
        }
        (Tool::Props, _) => {
            let Some(hw) = ts.hover_world else { return };
            let z = t.height_at(hw).max(0.0) + 0.5;
            let flat = Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
            let c = to_bevy(hw.extend(z));
            gizmos.circle(Isometry3d::new(c, flat), 1.5, Color::srgb(0.4, 1.0, 0.5));
            let tip = hw + Vec2::from_angle(ts.prop_heading) * 2.0;
            gizmos.line(c, to_bevy(tip.extend(z)), Color::srgb(0.4, 1.0, 0.5));
        }
        (Tool::Raise | Tool::Lower, _) => {
            cell_outline(
                &mut gizmos,
                &sim,
                CellRect::from_corners(Cell::new(hover.x - 3, hover.y - 3), Cell::new(hover.x + 3, hover.y + 3)),
                Color::srgb(1.0, 0.8, 0.4),
            );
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
    let fps = diagnostics.get(&FrameTimeDiagnosticsPlugin::FPS).and_then(|d| d.smoothed()).unwrap_or(0.0);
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
        Tool::Junction => match ts.hover_world.and_then(|hw| junction_target(w, hw)) {
            Some(t) => {
                let lane = t.lane.map(|(k, a, _)| format!("   lane {k}: {}", rules::arrows_label(a))).unwrap_or_default();
                format!("Junction rules — {} ({:?} leg){lane}", w.road_geometry().nodes[&t.node].control.control.name(), t.leg)
            }
            None => "Junction rules — hover a junction".into(),
        },
        Tool::RoadSettings => match ts.hover_world.and_then(|hw| segment_target(w, hw)) {
            Some(t) => {
                let zone = t.zone.map(|z| format!("   zone {z}")).unwrap_or_default();
                let lane = t.lane.map(|(f, l)| format!("   {} lane {l}", if f { "fwd" } else { "back" })).unwrap_or_default();
                format!("Road settings — {}{zone}{lane}", w.catalog().preset(t.preset).name)
            }
            None => "Road settings — hover a road".into(),
        },
        Tool::Props => match selected_prop(w, ts) {
            Some(i) => format!("Props — {} (heading {:.0}°)", w.catalog().props[i].name, ts.prop_heading.to_degrees()),
            None => "Props — none placeable".into(),
        },
        t => t.label().into(),
    }
}
