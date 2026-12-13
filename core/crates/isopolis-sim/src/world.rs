//! The simulated world: persistent state, derived state, ticking, commands.

use crate::command::{Command, CommandError, Outcome, PreviewReport, RoadPlan};
use crate::terrain::{SEA_LEVEL, Terrain};
use crate::zoning::{Building, Zone};
use glam::Vec2;
use isopolis_geom::{Cell, CellRect, Dir8, Rng, StableHasher};
use isopolis_network::{
    DragInput, HalfPos, LaneGraph, ManualProp, NetworkError, NetworkGeometry, NodeId, Piece, PropInstance, RoadCatalog,
    RoadNetwork, SegmentId, TrafficRules, build_props,
    catalog::LaneDir,
    geometry::{CURB_HEIGHT, GeometryChange},
    plan_drag,
    rules::{ALL_ARROWS, LaneRestriction, SegmentConfig, prune_overrides},
};
use isopolis_traffic::{Traffic, VehicleKind};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::collections::BTreeSet;
use std::sync::Arc;

/// Simulation time step in seconds.
pub const DT: f32 = 0.1;
/// Length of one in-game day in simulated seconds.
pub const DAY_SECONDS: f32 = 480.0;
/// Most cut or fill (m) the tool makes to put a diagonal or curved road on level ground.
const MAX_LEVELING: f32 = 4.0;
/// Undo history depth.
const HISTORY: usize = 64;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct WorldConfig {
    pub width: u32,
    pub height: u32,
    pub seed: u64,
    pub starting_funds: i64,
    /// Upper bound on simultaneously simulated vehicles.
    pub max_vehicles: usize,
}

impl Default for WorldConfig {
    fn default() -> Self {
        Self { width: 160, height: 160, seed: 1, starting_funds: 500_000, max_vehicles: 6000 }
    }
}

/// Monotonic change counters so renderers know what to rebuild.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Revisions {
    pub terrain: u64,
    pub network: u64,
    pub zones: u64,
    pub buildings: u64,
}

/// Persistent state that undo restores.
#[derive(Clone, Debug, Serialize, Deserialize)]
struct Snapshot {
    terrain: Terrain,
    roads: RoadNetwork,
    zones: Vec<Zone>,
    buildings: BTreeMap<Cell, Building>,
    funds: i64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct World {
    pub config: WorldConfig,
    pub terrain: Terrain,
    pub roads: RoadNetwork,
    zones: Vec<Zone>,
    pub buildings: BTreeMap<Cell, Building>,
    pub traffic: Traffic,
    pub funds: i64,
    pub tick: u64,
    rng: Rng,
    pub rev: Revisions,
    #[serde(skip)]
    history: Vec<Snapshot>,
    // ---- derived ----
    #[serde(skip, default = "RoadCatalog::builtin")]
    catalog: Arc<RoadCatalog>,
    #[serde(skip)]
    geometry: NetworkGeometry,
    /// The network the derived road state (geometry, lanes, props) was built
    /// from; edits are diffed against it to rebuild only what changed.
    #[serde(skip)]
    built: RoadNetwork,
    #[serde(skip)]
    lanes: LaneGraph,
    #[serde(skip)]
    props: Vec<PropInstance>,
    #[serde(skip)]
    homes: Vec<Cell>,
    #[serde(skip)]
    workplaces: Vec<Cell>,
    #[serde(skip)]
    population: u32,
    #[serde(skip)]
    jobs: u32,
}

impl World {
    pub fn new(config: WorldConfig) -> Self {
        let terrain = Terrain::generate(config.width, config.height, config.seed);
        let n = (config.width * config.height) as usize;
        let mut w = Self {
            terrain,
            roads: RoadNetwork::new(),
            zones: vec![Zone::None; n],
            buildings: BTreeMap::new(),
            traffic: Traffic::new(),
            funds: config.starting_funds,
            tick: 0,
            rng: Rng::new(config.seed ^ 0x5EED),
            rev: Revisions::default(),
            history: vec![],
            catalog: RoadCatalog::builtin(),
            geometry: NetworkGeometry::default(),
            built: RoadNetwork::new(),
            lanes: LaneGraph::default(),
            props: vec![],
            homes: vec![],
            workplaces: vec![],
            population: 0,
            jobs: 0,
            config,
        };
        w.rebuild_derived();
        w
    }

    // ------------------------------------------------------------------ queries

    pub fn bounds(&self) -> CellRect {
        CellRect::from_corners(Cell::new(0, 0), Cell::new(self.config.width as i32 - 1, self.config.height as i32 - 1))
    }

    pub fn lanes(&self) -> &LaneGraph {
        &self.lanes
    }

    /// Road props (generated and placed), derived with the geometry.
    pub fn props(&self) -> &[PropInstance] {
        &self.props
    }

    pub fn catalog(&self) -> &RoadCatalog {
        &self.catalog
    }

    /// Derived road geometry (junction shapes, footprints, meshes).
    pub fn road_geometry(&self) -> &NetworkGeometry {
        &self.geometry
    }

    pub fn is_road_cell(&self, c: Cell) -> bool {
        self.geometry.road_cells.contains(&c)
    }

    pub fn zone(&self, c: Cell) -> Zone {
        if self.bounds().contains(c) { self.zones[self.cell_index(c)] } else { Zone::None }
    }

    pub fn population(&self) -> u32 {
        self.population
    }

    pub fn jobs(&self) -> u32 {
        self.jobs
    }

    /// Time of day in `[0, 1)`; 0 = midnight, 0.5 = noon. The game starts at 08:00.
    pub fn time_of_day(&self) -> f32 {
        (self.tick as f32 * DT / DAY_SECONDS + 1.0 / 3.0).fract()
    }

    /// Residential demand (positive = people want to move in).
    pub fn residential_demand(&self) -> f32 {
        self.jobs as f32 * 1.25 + 400.0 - self.population as f32
    }

    /// Job demand (positive = businesses want to open).
    pub fn job_demand(&self) -> f32 {
        self.population as f32 * 0.65 + 150.0 - self.jobs as f32
    }

    fn cell_index(&self, c: Cell) -> usize {
        (c.y as u32 * self.config.width + c.x as u32) as usize
    }

    pub fn has_road_access(&self, c: Cell) -> bool {
        !self.is_road_cell(c) && Dir8::ALL.iter().filter(|d| !d.is_diagonal()).any(|&d| self.is_road_cell(c.step(d)))
    }

    /// Stable hash of the full simulation state (determinism checks).
    pub fn state_hash(&self) -> u64 {
        let mut h = StableHasher::default();
        h.u64(self.tick);
        h.u64(self.funds as u64);
        self.terrain.hash_into(&mut h);
        self.roads.hash_into(&mut h);
        for z in &self.zones {
            h.u32(*z as u32);
        }
        for b in self.buildings.values() {
            h.u32(b.cell.x as u32);
            h.u32(b.cell.y as u32);
            h.u32(b.level as u32);
            h.u32(b.variant);
        }
        for v in &self.traffic.vehicles {
            h.u32(v.id);
            h.u32(v.lane());
            h.f32(v.s);
            h.f32(v.v);
        }
        h.finish()
    }

    // ------------------------------------------------------------------ derived state

    fn rebuild_network(&mut self) {
        self.geometry = NetworkGeometry::build(&self.roads, &self.catalog);
        self.lanes = LaneGraph::build(&self.roads, &self.catalog, &self.geometry);
        self.props = build_props(&self.roads, &self.catalog, &self.geometry);
        self.built = self.roads.clone();
    }

    fn rebuild_census(&mut self) {
        self.homes.clear();
        self.workplaces.clear();
        self.population = 0;
        self.jobs = 0;
        for b in self.buildings.values() {
            if b.zone == Zone::Residential {
                self.homes.push(b.cell);
                self.population += b.capacity();
            } else if b.zone.is_job() {
                self.workplaces.push(b.cell);
                self.jobs += b.capacity();
            }
        }
    }

    /// Rebuild all derived state (after load or undo).
    pub fn rebuild_derived(&mut self) {
        self.rebuild_network();
        self.rebuild_census();
    }

    // ------------------------------------------------------------------ commands

    fn snapshot(&self) -> Snapshot {
        Snapshot {
            terrain: self.terrain.clone(),
            roads: self.roads.clone(),
            zones: self.zones.clone(),
            buildings: self.buildings.clone(),
            funds: self.funds,
        }
    }

    pub fn can_undo(&self) -> bool {
        !self.history.is_empty()
    }

    /// Undo the last command or plan. Vehicles follow their lanes where they still exist.
    pub fn undo(&mut self) -> bool {
        let Some(s) = self.history.pop() else {
            return false;
        };
        self.terrain = s.terrain;
        self.roads = s.roads;
        self.zones = s.zones;
        self.buildings = s.buildings;
        self.funds = s.funds;
        self.on_network_changed();
        self.rebuild_census();
        self.rev.terrain += 1;
        self.rev.zones += 1;
        self.rev.buildings += 1;
        true
    }

    fn push_history(&mut self, s: Snapshot) {
        self.history.push(s);
        if self.history.len() > HISTORY {
            self.history.remove(0);
        }
    }

    /// Validate and apply one command (undoable).
    pub fn apply(&mut self, cmd: &Command) -> Result<Outcome, CommandError> {
        let snap = self.snapshot();
        let out = self.apply_inner(cmd)?;
        self.push_history(snap);
        Ok(out)
    }

    /// Apply a plan atomically: either every command succeeds, or nothing changes.
    /// Returns the index of the failing command on error.
    pub fn apply_plan(&mut self, plan: &[Command]) -> Result<Vec<Outcome>, (usize, CommandError)> {
        let mut trial = self.clone();
        trial.history.clear();
        let mut outs = Vec::with_capacity(plan.len());
        for (i, c) in plan.iter().enumerate() {
            outs.push(trial.apply_inner(c).map_err(|e| (i, e))?);
        }
        let snap = self.snapshot();
        trial.history = std::mem::take(&mut self.history);
        *self = trial;
        self.push_history(snap);
        Ok(outs)
    }

    /// Fork the world, apply `plan`, simulate `ticks`, and report — without touching `self`.
    pub fn preview(&self, plan: &[Command], ticks: u64) -> Result<PreviewReport, (usize, CommandError)> {
        let mut fork = self.clone();
        fork.history.clear();
        let (pop0, jobs0) = (self.population, self.jobs);
        let (arr0, stuck0) = (self.traffic.stats.arrived, self.traffic.stats.removed_stuck);
        let outs = fork.apply_plan(plan)?;
        for _ in 0..ticks {
            fork.step();
        }
        Ok(PreviewReport {
            cost: outs.iter().map(|o| o.cost).sum(),
            ticks,
            funds_after: fork.funds,
            population_before: pop0,
            population_after: fork.population,
            jobs_before: jobs0,
            jobs_after: fork.jobs,
            vehicles_after: fork.traffic.len() as u32,
            trips_completed: fork.traffic.stats.arrived - arr0,
            trips_stuck: fork.traffic.stats.removed_stuck - stuck0,
        })
    }

    fn charge(&mut self, cost: i64) -> Result<(), CommandError> {
        if cost > self.funds {
            return Err(CommandError::InsufficientFunds { need: cost, have: self.funds });
        }
        self.funds -= cost;
        Ok(())
    }

    fn apply_inner(&mut self, cmd: &Command) -> Result<Outcome, CommandError> {
        match *cmd {
            Command::BuildRoad { from, to, ref preset, curve } => self.build_road(from, to, preset, curve),
            Command::Bulldoze { rect } => self.bulldoze(rect),
            Command::Zone { rect, zone } => self.zone_rect(rect, zone),
            Command::Terraform { center, radius, delta } => self.terraform(center, radius, delta),
            Command::SetJunctionControl { node, control } => self
                .configure(node, None, |r, n, _| r.edit_junction(n, |j| std::mem::replace(&mut j.control, control) != control)),
            Command::SetCrosswalk { node, leg, on } => {
                self.configure(node, Some(leg), |r, n, d| r.edit_leg(n, d, |l| std::mem::replace(&mut l.crosswalk, on) != on))
            }
            Command::SetLaneArrows { node, leg, lane, arrows } => self.configure(node, Some(leg), |r, n, d| {
                r.edit_leg(n, d, |l| match arrows {
                    Some(a) => l.lane_arrows.insert(lane, a) != Some(a),
                    None => l.lane_arrows.remove(&lane).is_some(),
                })
            }),
            Command::SetLegPriority { node, leg, priority } => self.configure(node, Some(leg), |r, n, d| {
                r.edit_leg(n, d, |l| std::mem::replace(&mut l.priority, priority) != priority)
            }),
            Command::SetTurnRestrictions { node, leg, banned } => self.configure(node, Some(leg), |r, n, d| {
                r.edit_leg(n, d, |l| std::mem::replace(&mut l.banned, banned & ALL_ARROWS) != banned & ALL_ARROWS)
            }),
            Command::SetSpeedLimit { from, to, kmh } => {
                if kmh.is_some_and(|k| !(10..=130).contains(&k)) {
                    return Err(CommandError::Invalid("speed limit must be 10..130 km/h".into()));
                }
                let v = kmh.map(|k| k as f32);
                self.configure_segment(from, to, |c, _, _| std::mem::replace(&mut c.speed_kmh, v) != v)
            }
            Command::SetLaneRestriction { from, to, lane, restriction } => {
                let cat = self.catalog.clone();
                let mut bad = false;
                let out = self.configure_segment(from, to, |c, pid, fwd| {
                    let dir = if fwd { LaneDir::Forward } else { LaneDir::Backward };
                    if lane as usize >= cat.lane_count(pid, dir) {
                        bad = true;
                        return false;
                    }
                    match restriction {
                        LaneRestriction::None => c.restrictions.remove(&(fwd, lane)).is_some(),
                        r => c.restrictions.insert((fwd, lane), r) != Some(r),
                    }
                });
                if bad {
                    return Err(CommandError::Invalid(format!("no lane {lane} in that direction")));
                }
                out
            }
            Command::SetZoneContents { from, to, zone, ref fill } => {
                let cat = self.catalog.clone();
                let mut bad = None;
                let out = self.configure_segment(from, to, |c, pid, fwd| {
                    let n = cat.zones_of(pid).len();
                    if zone as usize >= n {
                        bad = Some(format!("the road has {n} zones"));
                        return false;
                    }
                    // Zones are stored left → right looking from `a` to `b`.
                    let z = if fwd { zone } else { (n - 1) as u8 - zone };
                    match fill {
                        None => c.zones.remove(&z).is_some(),
                        Some(id) => match cat.fill(id) {
                            Some(f) if cat.fill_fits(pid, z as usize, f) => c.zones.insert(z, id.clone()).as_ref() != Some(id),
                            Some(_) => {
                                bad = Some(format!("\"{id}\" doesn't fit that zone"));
                                false
                            }
                            None => {
                                bad = Some(format!("unknown fill \"{id}\""));
                                false
                            }
                        },
                    }
                });
                if let Some(b) = bad {
                    return Err(CommandError::Invalid(b));
                }
                out
            }
            Command::PlaceProp { ref prop, pos, heading } => self.place_prop(prop, pos, heading),
            Command::RemoveProps { center, radius } => self.remove_props(center, radius),
        }
    }

    /// The segment joining the adjacent nodes at `from` and `to`, and whether
    /// `from → to` runs along it (`a → b`).
    pub fn segment_between(&self, from: HalfPos, to: HalfPos) -> Option<(SegmentId, bool)> {
        let (a, b) = (self.roads.node_at(from)?, self.roads.node_at(to)?);
        self.roads.node_segments(a).iter().find_map(|&s| {
            let seg = self.roads.segment(s);
            if seg.a == a && seg.b == b {
                Some((s, true))
            } else if seg.a == b && seg.b == a {
                Some((s, false))
            } else {
                None
            }
        })
    }

    /// Edit the configuration of one segment (free, undoable). The closure gets
    /// the segment's preset and whether `from → to` is its forward direction.
    fn configure_segment(
        &mut self,
        from: HalfPos,
        to: HalfPos,
        edit: impl FnOnce(&mut SegmentConfig, isopolis_network::PresetId, bool) -> bool,
    ) -> Result<Outcome, CommandError> {
        let (sid, fwd) =
            self.segment_between(from, to).ok_or_else(|| CommandError::Invalid("no road directly joins those nodes".into()))?;
        let pid = self.roads.segment(sid).preset;
        if !self.roads.rules.edit_segment(sid, |c| edit(c, pid, fwd)) {
            return Err(CommandError::NoEffect);
        }
        self.on_network_changed();
        Ok(Outcome::default())
    }

    fn place_prop(&mut self, prop: &str, pos: Vec2, heading: f32) -> Result<Outcome, CommandError> {
        let def = self
            .catalog
            .prop_id(prop)
            .map(|i| &self.catalog.props[i])
            .ok_or_else(|| CommandError::Invalid(format!("unknown prop \"{prop}\"")))?;
        if !def.placeable {
            return Err(CommandError::Invalid(format!("{} can't be placed by hand", def.name)));
        }
        let cell = Cell::from_world(pos);
        if !self.bounds().contains(cell) {
            return Err(CommandError::OutOfBounds(cell));
        }
        if self.terrain.is_underwater(cell) {
            return Err(CommandError::Underwater(cell));
        }
        if self.props.iter().any(|p| p.pos.truncate().distance(pos) < 0.5) {
            return Err(CommandError::Invalid("another prop is in the way".into()));
        }
        const PROP_COST: i64 = 20;
        self.charge(PROP_COST)?;
        // The ground under roads is graded to the road; sidewalks sit a curb higher.
        let lift = if self.is_road_cell(cell) { CURB_HEIGHT } else { 0.0 };
        let z = self.terrain.height_at(pos) + lift;
        self.roads.manual_props.push(ManualProp { prop: prop.to_string(), pos: pos.extend(z), heading });
        self.props = build_props(&self.roads, &self.catalog, &self.geometry);
        self.rev.network += 1;
        Ok(Outcome { cost: PROP_COST, cells_changed: 1, ..Default::default() })
    }

    fn remove_props(&mut self, center: Vec2, radius: f32) -> Result<Outcome, CommandError> {
        if !(0.1..=50.0).contains(&radius) {
            return Err(CommandError::Invalid("radius must be 0.1..50 m".into()));
        }
        let near = |p: glam::Vec3| p.truncate().distance(center) <= radius;
        let before = self.roads.manual_props.len();
        self.roads.manual_props.retain(|m| !near(m.pos));
        let mut n = (before - self.roads.manual_props.len()) as u32;
        for p in self.props.iter().filter(|p| !p.manual && near(p.pos)) {
            self.roads.hidden_props.push(p.pos.truncate());
            n += 1;
        }
        if n == 0 {
            return Err(CommandError::NoEffect);
        }
        self.props = build_props(&self.roads, &self.catalog, &self.geometry);
        self.rev.network += 1;
        Ok(Outcome { cost: 0, cells_changed: n, ..Default::default() })
    }

    /// Edit the traffic configuration of a junction (free, undoable).
    fn configure(
        &mut self,
        node: HalfPos,
        leg: Option<Dir8>,
        edit: impl FnOnce(&mut TrafficRules, NodeId, Dir8) -> bool,
    ) -> Result<Outcome, CommandError> {
        let n = self.roads.node_at(node).ok_or_else(|| CommandError::Invalid("no road junction there".into()))?;
        let jg = &self.geometry.nodes[&n];
        if jg.legs.len() < 2 {
            return Err(CommandError::Invalid("not a junction".into()));
        }
        let d = match leg {
            Some(d) if jg.legs.iter().any(|l| l.dir8 == d) => d,
            Some(_) => {
                return Err(CommandError::Invalid("no road leaves the junction in that direction".into()));
            }
            None => Dir8::E,
        };
        if !edit(&mut self.roads.rules, n, d) {
            return Err(CommandError::NoEffect);
        }
        self.on_network_changed();
        Ok(Outcome::default())
    }

    /// Plan a road drag against the current world without applying it.
    pub fn plan_road(&self, from: HalfPos, to: HalfPos, preset: &str, curve: Option<u8>) -> RoadPlan {
        match self.stage_road(from, to, preset, curve) {
            Ok(st) => RoadPlan { pieces: st.pieces, cells: st.cells, cost: st.cost, error: st.error },
            Err(e) => RoadPlan { error: Some(e), ..Default::default() },
        }
    }

    fn stage_road(&self, from: HalfPos, to: HalfPos, preset: &str, curve: Option<u8>) -> Result<StagedRoad, CommandError> {
        let cat = &self.catalog;
        let pid = cat.preset_id(preset).ok_or_else(|| NetworkError::UnknownPreset(preset.to_string()))?;
        let pieces = plan_drag(&self.roads, cat, &DragInput { start: from.world(), end: to.world(), preset: pid, curve })?;
        let mut net = self.roads.clone();
        // In-place upgrades of existing segments along the drag.
        let mut upgraded: BTreeSet<SegmentId> = BTreeSet::new();
        let mut cost = 0i64;
        for piece in &pieces {
            for sid in net.segments_along(piece) {
                if net.segment(sid).preset != pid {
                    upgraded.insert(sid);
                }
            }
        }
        let terrain = &self.terrain;
        let elev = |p: glam::Vec2| terrain.height_at(p).max(SEA_LEVEL + 0.5);
        let mut new_ids = net.add_pieces_graded(&pieces, pid, elev, |p| cat.base_of(p).max_grade)?;
        // Splits renumber segments: re-find upgrades on the new network.
        let mut changed: BTreeSet<SegmentId> = new_ids.iter().copied().collect();
        if !upgraded.is_empty() {
            for piece in &pieces {
                for sid in net.segments_along(piece) {
                    if net.segment(sid).preset != pid {
                        net.set_preset(sid, pid);
                        changed.insert(sid);
                    }
                }
            }
        }
        new_ids = changed.into_iter().collect();
        // Neighbours whose profiles were reshaped (flat zones at new junctions).
        let mut affected: BTreeSet<SegmentId> = new_ids.iter().copied().collect();
        for &sid in &new_ids {
            let seg = net.segment(sid);
            for n in [seg.a, seg.b] {
                affected.extend(net.node_segments(n).iter().copied());
            }
        }
        // Geometry of the staged network, updated from the current one.
        let mut geom = self.geometry.clone();
        let mut change = geom.update(&self.built, &net, cat);
        // Overrides that no longer fit the upgraded roads are dropped (with notices).
        let before = net.clone();
        let notices = prune_overrides(&mut net, cat, &geom);
        if !notices.is_empty() {
            change.merge(geom.update(&before, &net, cat));
        }
        let mut cells: BTreeSet<Cell> = BTreeSet::new();
        let base = cat.base_of(pid);
        for &sid in &new_ids {
            let sg = &geom.segs[&sid];
            cost += (sg.length * base.cost_per_m as f32).round() as i64;
            cells.extend(sg.footprint.iter().copied());
            let seg = net.segment(sid);
            for n in [seg.a, seg.b] {
                cells.extend(geom.nodes[&n].footprint.iter().copied());
            }
        }
        for sid in &affected {
            cells.extend(geom.segs[sid].footprint.iter().copied());
        }
        let cells: Vec<Cell> = cells.into_iter().collect();
        let mut error = None;
        if new_ids.is_empty() {
            error = Some(CommandError::NoEffect);
        }
        if error.is_none() {
            error = geom.validate(&net, &new_ids).err().map(CommandError::from);
        }
        if error.is_none() {
            let bounds = self.bounds();
            if let Some(c) = cells.iter().find(|c| !bounds.contains(**c)) {
                error = Some(CommandError::OutOfBounds(*c));
            } else if let Some(c) = cells.iter().find(|c| self.terrain.is_underwater(**c)) {
                error = Some(CommandError::Underwater(*c));
            }
        }
        if error.is_none() {
            // Level roads (diagonals, curves) may cut or fill only so much ground.
            'level: for &sid in &new_ids {
                if !net.must_be_level(sid) {
                    continue;
                }
                let sg = &geom.segs[&sid];
                for c in &sg.line {
                    let road = net.elevation_at(sid, c.s, sg.length);
                    if (self.terrain.height_at(c.p) - road).abs() > MAX_LEVELING {
                        error = Some(CommandError::NeedsLevelGround(Cell::from_world(c.p)));
                        break 'level;
                    }
                }
            }
        }
        if error.is_none() {
            for &sid in &affected {
                let seg = net.segment(sid);
                let len = geom.segs[&sid].length;
                if net.max_grade(sid, len) > cat.base_of(seg.preset).max_grade + 1e-3 {
                    error = Some(CommandError::TooSteep(Cell::from_world(net.node(seg.a).pos.world())));
                    break;
                }
            }
        }
        Ok(StagedRoad { pieces, net, geom, change, new_ids, cells, cost, error, notices })
    }

    fn build_road(&mut self, from: HalfPos, to: HalfPos, preset: &str, curve: Option<u8>) -> Result<Outcome, CommandError> {
        let st = self.stage_road(from, to, preset, curve)?;
        if let Some(e) = st.error {
            return Err(e);
        }
        self.charge(st.cost)?;
        for &c in &st.cells {
            // Roads replace buildings and zoning.
            if self.buildings.remove(&c).is_some() {
                self.rev.buildings += 1;
            }
            let i = self.cell_index(c);
            if self.zones[i] != Zone::None {
                self.zones[i] = Zone::None;
                self.rev.zones += 1;
            }
        }
        self.roads = st.net;
        self.geometry = st.geom;
        let change = st.change;
        self.grade_terrain(&st.cells, true);
        self.rebuild_census();
        self.network_changed_with(change);
        Ok(Outcome { cost: st.cost, cells_changed: st.cells.len() as u32, notices: st.notices })
    }

    /// Flatten terrain under roads to their grading targets. With `blend`, also
    /// ease a two-corner ring around the touched cells toward the road.
    fn grade_terrain(&mut self, cells: &[Cell], blend: bool) {
        if cells.is_empty() {
            return;
        }
        let targets = self.geometry.grading_targets(&self.roads, &self.catalog);
        let mut touched: BTreeSet<(i32, i32)> = BTreeSet::new();
        // Corners of the claimed cells plus two rings, since road edges can reach past them.
        for c in cells {
            for dy in -2..=3 {
                for dx in -2..=3 {
                    touched.insert((c.x + dx, c.y + dy));
                }
            }
        }
        for &k in &touched {
            if let Some(&z) = targets.get(&k) {
                self.terrain.set_corner(k.0, k.1, z);
            }
        }
        if blend {
            // Embankments: within a few cells of the road, limit the ground to a
            // side slope of 1:1.7 above or below the nearest graded corner, so
            // cuts and fills never form walls that hide the road.
            const REACH: i32 = 5;
            const SIDE_SLOPE: f32 = 0.6;
            let (w, h) = (self.config.width as i32, self.config.height as i32);
            let mut near: BTreeMap<(i32, i32), (f32, f32)> = BTreeMap::new(); // corner → (dist m, road z)
            for &(x, y) in &touched {
                let Some(&z) = targets.get(&(x, y)) else {
                    continue;
                };
                for dy in -REACH..=REACH {
                    for dx in -REACH..=REACH {
                        let k = (x + dx, y + dy);
                        if targets.contains_key(&k) || k.0 < 0 || k.1 < 0 || k.0 > w || k.1 > h {
                            continue;
                        }
                        let d = ((dx * dx + dy * dy) as f32).sqrt() * isopolis_geom::CELL;
                        let e = near.entry(k).or_insert((f32::MAX, z));
                        if d < e.0 {
                            *e = (d, z);
                        }
                    }
                }
            }
            for ((x, y), (d, z)) in near {
                let h0 = self.terrain.corner(x, y);
                let lim = SIDE_SLOPE * d;
                let h1 = h0.clamp(z - lim, z + lim);
                if h1 != h0 {
                    self.terrain.set_corner(x, y, h1);
                }
            }
        }
        self.rev.terrain += 1;
    }

    fn bulldoze(&mut self, rect: CellRect) -> Result<Outcome, CommandError> {
        let rect = self.clip(rect)?;
        let doomed: Vec<SegmentId> = self
            .geometry
            .segs
            .iter()
            .filter(|(_, sg)| sg.footprint.iter().any(|c| rect.contains(*c)))
            .map(|(id, _)| *id)
            .collect();
        let road_len: f32 = doomed.iter().map(|id| self.geometry.segs[id].length).sum();
        let mut changed = doomed.len() as u32;
        let mut bld = 0;
        for c in rect.cells() {
            if self.buildings.remove(&c).is_some() {
                bld += 1;
            }
            let i = self.cell_index(c);
            if self.zones[i] != Zone::None {
                self.zones[i] = Zone::None;
                changed += 1;
            }
        }
        changed += bld;
        let manual = self.roads.manual_props.len();
        self.roads.manual_props.retain(|m| !rect.contains(Cell::from_world(m.pos.truncate())));
        let props_gone = manual != self.roads.manual_props.len();
        changed += (manual - self.roads.manual_props.len()) as u32;
        if changed == 0 {
            return Err(CommandError::NoEffect);
        }
        let cost = (road_len * 0.6) as i64 + bld as i64 * 50;
        self.charge(cost)?;
        self.rev.zones += 1;
        if bld > 0 {
            self.rev.buildings += 1;
            self.rebuild_census();
        }
        if !doomed.is_empty() {
            for id in doomed {
                self.roads.remove_segment(id);
            }
            self.on_network_changed();
        } else if props_gone {
            self.props = build_props(&self.roads, &self.catalog, &self.geometry);
            self.rev.network += 1;
        }
        Ok(Outcome { cost, cells_changed: changed, ..Default::default() })
    }

    fn zone_rect(&mut self, rect: CellRect, zone: Zone) -> Result<Outcome, CommandError> {
        let rect = self.clip(rect)?;
        let mut changed = 0;
        let mut demolished = false;
        for c in rect.cells() {
            if self.is_road_cell(c) || self.terrain.is_underwater(c) {
                continue;
            }
            let i = self.cell_index(c);
            if self.zones[i] != zone {
                self.zones[i] = zone;
                changed += 1;
                demolished |= self.buildings.remove(&c).is_some();
            }
        }
        if changed == 0 {
            return Err(CommandError::NoEffect);
        }
        let cost = changed as i64 * zone.cost_per_cell();
        self.charge(cost)?;
        self.rev.zones += 1;
        if demolished {
            self.rev.buildings += 1;
            self.rebuild_census();
        }
        Ok(Outcome { cost, cells_changed: changed, ..Default::default() })
    }

    fn terraform(&mut self, center: Cell, radius: f32, delta: f32) -> Result<Outcome, CommandError> {
        if !self.bounds().contains(center) {
            return Err(CommandError::OutOfBounds(center));
        }
        if !(0.5..=24.0).contains(&radius) || delta == 0.0 || delta.abs() > 50.0 {
            return Err(CommandError::Invalid("radius must be 0.5..24 cells, delta non-zero and at most 50 m".into()));
        }
        let cost = (radius * radius * delta.abs() * 4.0) as i64;
        self.charge(cost)?;
        self.terrain.brush(center, radius, delta);
        self.rev.terrain += 1;
        // Roads keep their elevation: re-flatten the ground under them (no blend).
        let r = radius.ceil() as i32 + 2;
        let area: Vec<Cell> = self
            .geometry
            .road_cells
            .iter()
            .filter(|c| (c.x - center.x).abs() <= r && (c.y - center.y).abs() <= r)
            .copied()
            .collect();
        self.grade_terrain(&area, false);
        Ok(Outcome { cost, cells_changed: (radius * radius * std::f32::consts::PI) as u32, ..Default::default() })
    }

    fn clip(&self, rect: CellRect) -> Result<CellRect, CommandError> {
        let b = self.bounds();
        let min = Cell::new(rect.min.x.max(b.min.x), rect.min.y.max(b.min.y));
        let max = Cell::new(rect.max.x.min(b.max.x), rect.max.y.min(b.max.y));
        if min.x > max.x || min.y > max.y {
            return Err(CommandError::OutOfBounds(rect.min));
        }
        Ok(CellRect { min, max })
    }

    /// `self.roads` changed: bring geometry, lanes and props up to date,
    /// rebuilding only what the edit touched, and carry vehicles over.
    fn on_network_changed(&mut self) {
        let change = self.geometry.update(&self.built, &self.roads, &self.catalog);
        self.network_changed_with(change);
    }

    /// Like [`on_network_changed`](Self::on_network_changed), with the geometry
    /// already updated (`change` says what it recomputed).
    fn network_changed_with(&mut self, change: GeometryChange) {
        let lanes = LaneGraph::rebuild(&self.lanes, &self.roads, &self.catalog, &self.geometry, &change);
        let old = std::mem::replace(&mut self.lanes, lanes);
        self.traffic.remap(&old, &self.lanes);
        self.props = build_props(&self.roads, &self.catalog, &self.geometry);
        self.built = self.roads.clone();
        self.rev.network += 1;
    }

    // ------------------------------------------------------------------ simulation

    /// Advance the simulation by one tick ([`DT`] seconds).
    pub fn step(&mut self) {
        self.tick += 1;
        if self.tick.is_multiple_of(10) {
            self.grow(24);
        }
        if self.tick.is_multiple_of(600) {
            // Taxes: a crude monthly-ish income.
            self.funds += (self.population as i64 * 2 + self.jobs as i64 * 3) / 4;
        }
        self.spawn_trips();
        self.traffic.step(&self.lanes, DT);
    }

    /// Trip generation rate multiplier by time of day (rush hours).
    fn trip_intensity(&self) -> f32 {
        let t = self.time_of_day() * 24.0;
        let bump = |c: f32, w: f32| (-((t - c) / w).powi(2)).exp();
        let night = if !(6.0..22.0).contains(&t) { 0.15 } else { 0.45 };
        night + bump(8.0, 1.5) + 0.8 * bump(17.5, 2.0)
    }

    fn spawn_trips(&mut self) {
        if self.homes.is_empty() || self.workplaces.is_empty() || self.traffic.len() >= self.config.max_vehicles {
            return;
        }
        // Expected trips per tick.
        let rate = self.population.min(self.jobs) as f32 * 0.0009 * self.trip_intensity();
        let mut n = rate.floor() as u32;
        if self.rng.f32() < rate.fract() {
            n += 1;
        }
        for _ in 0..n.min(20) {
            let home = self.homes[self.rng.below(self.homes.len() as u64) as usize];
            let work = self.workplaces[self.rng.below(self.workplaces.len() as u64) as usize];
            let (a, b) = if self.rng.f32() < 0.5 { (home, work) } else { (work, home) };
            let la = self.lanes.lanes_near(a);
            let lb = self.lanes.lanes_near(b);
            if la.is_empty() || lb.is_empty() {
                continue;
            }
            let (from, s) = la[self.rng.below(la.len() as u64) as usize];
            let (to, _) = lb[self.rng.below(lb.len() as u64) as usize];
            let industrial = self.zone(a) == Zone::Industrial || self.zone(b) == Zone::Industrial;
            let r = self.rng.f32();
            let kind = if industrial && r < 0.35 {
                VehicleKind::Truck
            } else if r < 0.12 {
                VehicleKind::Van
            } else {
                VehicleKind::Car
            };
            let variant = self.rng.below(256) as u8;
            let desire = self.rng.range_f32(0.8, 1.05);
            self.traffic.try_spawn(&self.lanes, from, s, to, kind, variant, desire);
        }
    }

    /// Try to grow or upgrade `samples` random zoned cells.
    fn grow(&mut self, samples: u32) {
        let (w, h) = (self.config.width as u64, self.config.height as u64);
        let mut changed = false;
        let rd = self.residential_demand();
        let jd = self.job_demand();
        for _ in 0..samples {
            let c = Cell::new(self.rng.below(w) as i32, self.rng.below(h) as i32);
            let zone = self.zone(c);
            if zone == Zone::None {
                continue;
            }
            let demand = if zone == Zone::Residential { rd } else { jd };
            let p = (demand / 400.0).clamp(0.0, 0.9);
            if self.rng.f32() >= p {
                continue;
            }
            if let Some(b) = self.buildings.get_mut(&c) {
                // Upgrade: denser near other dense buildings and roads with more lanes.
                if b.level < zone.max_level() && self.rng.f32() < 0.15 {
                    b.level += 1;
                    changed = true;
                }
            } else if self.has_road_access(c) && self.terrain.cell_relief(c) < 6.0 {
                let variant = self.rng.next_u64() as u32;
                self.buildings.insert(c, Building { cell: c, zone, level: 1, variant });
                changed = true;
            }
        }
        if changed {
            self.rev.buildings += 1;
            self.rebuild_census();
        }
    }

    /// Run only the growth model (no traffic) — used to pre-grow demo cities.
    pub fn grow_fast(&mut self, iterations: u32) {
        for _ in 0..iterations {
            self.grow(64);
        }
    }

    // ------------------------------------------------------------------ demo

    /// A small starter town in the middle of the map, built entirely through commands.
    /// A flat, empty-lot grid city for stress tests: `lines` × `lines` roads 6
    /// cells apart, every 4th a boulevard, the rest streets.
    pub fn grid_city(lines: u32, max_vehicles: usize) -> Self {
        let size = 6 * lines + 8;
        let mut w = World::new(WorldConfig { width: size, height: size, seed: 1, starting_funds: 1 << 40, max_vehicles });
        w.terrain = Terrain::flat(size, size, 20.0);
        let (street, avenue) = (w.catalog.preset_id("street").unwrap(), w.catalog.preset_id("boulevard").unwrap());
        let span = 12 * (lines as i32 - 1) + 2;
        for i in 0..lines as i32 {
            let wide = i % 4 == 0;
            // Width-2 roads on even half-coordinates, width-1 on odd ones.
            let c = 12 * i + if wide { 2 } else { 1 };
            let (lo, hi) = if wide { (2, span + 2) } else { (1, span + 1) };
            let p = |a: (i32, i32), b: (i32, i32)| Piece {
                a: HalfPos::new(a.0, a.1),
                b: HalfPos::new(b.0, b.1),
                shape: isopolis_network::Shape::Straight,
            };
            let preset = if wide { avenue } else { street };
            w.roads.add_pieces(&[p((lo, c), (hi, c))], preset, |_: Vec2| 20.0).expect("grid road");
            w.roads.add_pieces(&[p((c, lo), (c, hi))], preset, |_: Vec2| 20.0).expect("grid road");
        }
        w.rebuild_derived();
        w
    }

    /// Spawn up to `n` random trips between car lanes (stress tests; no zoning needed).
    pub fn spawn_random_trips(&mut self, n: usize) -> usize {
        let cars: Vec<isopolis_network::LaneId> = (0..self.lanes.lanes.len() as isopolis_network::LaneId)
            .filter(|&l| {
                let lane = self.lanes.lane(l);
                !lane.is_connector() && lane.mode == isopolis_network::LaneMode::Car
            })
            .collect();
        if cars.is_empty() {
            return 0;
        }
        let mut spawned = 0;
        for _ in 0..n {
            if self.traffic.len() >= self.config.max_vehicles {
                break;
            }
            let a = cars[self.rng.below(cars.len() as u64) as usize];
            let b = cars[self.rng.below(cars.len() as u64) as usize];
            let s = self.lanes.lane(a).length() * self.rng.f32();
            let variant = self.rng.below(256) as u8;
            let desire = self.rng.range_f32(0.8, 1.05);
            if self.traffic.try_spawn(&self.lanes, a, s, b, VehicleKind::Car, variant, desire).is_some() {
                spawned += 1;
            }
        }
        spawned
    }

    pub fn demo(config: WorldConfig) -> Self {
        let mut w = World::new(config);
        let (cx, cy) = (w.config.width as i32 / 2, w.config.height as i32 / 2);
        let c = |dx: i32, dy: i32| Cell::new(cx + dx, cy + dy);
        // Width-1 roads run through cell centers (odd half-coordinates),
        // width-2 roads along cell boundaries (even half-coordinates).
        let mid = |dx: i32, dy: i32| HalfPos::new(2 * (cx + dx) + 1, 2 * (cy + dy) + 1);
        let edge = |dx: i32, dy: i32| HalfPos::new(2 * (cx + dx), 2 * (cy + dy));
        let road = |from, to, preset: &str| Command::BuildRoad { from, to, preset: preset.into(), curve: None };
        let r = |a: (i32, i32), b: (i32, i32)| CellRect::from_corners(c(a.0, a.1), c(b.0, b.1));
        let mut plan = vec![];
        // Two boulevards cross in the middle.
        plan.push(road(edge(-30, 0), edge(30, 0), "boulevard"));
        plan.push(road(edge(0, -30), edge(0, 30), "garden_boulevard"));
        // Street grid (blocks of 6 cells), leaving room for the boulevards.
        for k in [-24i32, -18, -12, -6, 6, 12, 18, 24] {
            let preset = if k.abs() == 12 { "street_trees" } else { "street" };
            plan.push(road(mid(-24, k), mid(24, k), preset));
            plan.push(road(mid(k, -24), mid(k, 24), preset));
        }
        // A diagonal avenue through mid-blocks into the core.
        // (x − y = 6 half-cells, so it crosses streets mid-block, never at intersections.)
        plan.push(road(edge(-24, -27), HalfPos::new(2 * cx - 5, 2 * cy - 11), "plain_avenue"));
        // A country road leaving town over flat land with a smooth curve (curves must be level).
        plan.push(Command::BuildRoad { from: mid(-18, -24), to: mid(-4, -44), preset: "country_road".into(), curve: Some(3) });
        // Zones.
        plan.push(Command::Zone { rect: r((-24, -24), (24, 24)), zone: Zone::Residential });
        plan.push(Command::Zone { rect: r((-12, -12), (12, 12)), zone: Zone::Commercial });
        plan.push(Command::Zone { rect: r((-6, -6), (6, 6)), zone: Zone::Office });
        plan.push(Command::Zone { rect: r((12, -24), (24, -12)), zone: Zone::Industrial });
        // Skip anything the terrain rejects (steep/underwater) — this is a demo.
        for cmd in plan {
            if let Err(e) = w.apply(&cmd)
                && std::env::var_os("ISOPOLIS_DEBUG_DEMO").is_some()
            {
                eprintln!("demo: {cmd:?} failed: {e}");
            }
        }
        w.history.clear();
        w.grow_fast(400);
        w
    }
}

/// A road drag applied to a copy of the network, ready to commit.
struct StagedRoad {
    pieces: Vec<Piece>,
    net: RoadNetwork,
    geom: NetworkGeometry,
    /// What `geom` recomputed relative to the world's current geometry.
    change: GeometryChange,
    #[allow(dead_code)]
    new_ids: Vec<SegmentId>,
    cells: Vec<Cell>,
    cost: i64,
    error: Option<CommandError>,
    notices: Vec<String>,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn small() -> WorldConfig {
        WorldConfig { width: 96, height: 96, seed: 3, ..Default::default() }
    }

    #[test]
    fn demo_city_grows_and_drives() {
        let mut w = World::demo(small());
        assert!(w.roads.segment_count() > 50, "segments {}", w.roads.segment_count());
        assert!(w.population() > 0 && w.jobs() > 0, "pop {} jobs {}", w.population(), w.jobs());
        for _ in 0..3000 {
            w.step();
        }
        assert!(w.traffic.stats.spawned > 50, "{:?}", w.traffic.stats);
        assert!(w.traffic.stats.arrived > 10, "{:?}", w.traffic.stats);
    }

    #[test]
    fn deterministic() {
        let run = || {
            let mut w = World::demo(small());
            w.apply(&Command::Terraform { center: Cell::new(10, 10), radius: 4.0, delta: 8.0 }).unwrap();
            for _ in 0..1500 {
                w.step();
            }
            w.state_hash()
        };
        assert_eq!(run(), run());
    }

    #[test]
    fn plans_are_atomic_and_undoable() {
        let mut w = World::demo(small());
        let h0 = w.state_hash();
        let bad = [
            Command::BuildRoad { from: HalfPos::new(81, 55), to: HalfPos::new(89, 55), preset: "street".into(), curve: None },
            Command::BuildRoad { from: HalfPos::new(3, 3), to: HalfPos::new(3, 3), preset: "street".into(), curve: None },
        ];
        let err = w.apply_plan(&bad).unwrap_err();
        assert_eq!(err.0, 1);
        assert_eq!(w.state_hash(), h0, "failed plan leaves no trace");

        let funds = w.funds;
        w.apply(&Command::Bulldoze { rect: CellRect::from_corners(Cell::new(46, 46), Cell::new(50, 50)) }).unwrap();
        assert!(w.funds < funds);
        assert!(w.undo());
        assert_eq!(w.funds, funds);
    }

    #[test]
    fn preview_does_not_mutate() {
        let w = World::demo(small());
        let h0 = w.state_hash();
        let report = w
            .preview(
                &[Command::Zone { rect: CellRect::from_corners(Cell::new(30, 30), Cell::new(34, 34)), zone: Zone::Industrial }],
                300,
            )
            .unwrap();
        assert_eq!(report.ticks, 300);
        assert_eq!(w.state_hash(), h0);
    }

    #[test]
    fn commands_roundtrip_through_ron() {
        let cmd =
            Command::BuildRoad { from: HalfPos::new(1, 2), to: HalfPos::new(5, 6), preset: "boulevard".into(), curve: Some(2) };
        let s = ron::to_string(&cmd).unwrap();
        assert_eq!(ron::from_str::<Command>(&s).unwrap(), cmd);
    }

    fn flat_world() -> World {
        let mut w = World::new(small());
        w.terrain = Terrain::flat(96, 96, 20.0);
        w.rebuild_derived();
        w
    }

    #[test]
    fn roads_upgrade_in_place_grade_and_bulldoze() {
        let mut w = flat_world();
        let road = |from, to, preset: &str, curve| Command::BuildRoad { from, to, preset: preset.into(), curve };
        let out = w.apply(&road(HalfPos::new(21, 41), HalfPos::new(101, 41), "street", None)).unwrap();
        assert!(out.cost > 0);
        assert_eq!(w.roads.segment_count(), 1);
        // Same drag again: nothing to do.
        assert_eq!(w.apply(&road(HalfPos::new(21, 41), HalfPos::new(101, 41), "street", None)), Err(CommandError::NoEffect));
        // Upgrade in place keeps the topology.
        w.apply(&road(HalfPos::new(21, 41), HalfPos::new(101, 41), "one_way", None)).unwrap();
        assert_eq!(w.roads.segment_count(), 1);
        let pid = w.catalog().preset_id("one_way").unwrap();
        assert!(w.roads.segments().all(|(_, s)| s.preset == pid));
        // Graded just below the road surface.
        let z = w.roads.nodes().next().unwrap().1.elevation;
        assert!((w.terrain.cell_height(Cell::new(30, 20)) - (z - 0.12)).abs() < 0.05);
        // A crossing street splits it into a junction.
        w.apply(&road(HalfPos::new(61, 21), HalfPos::new(61, 81), "street", None)).unwrap();
        assert_eq!(w.roads.segment_count(), 4);
        assert!(w.lanes().junctions.iter().any(|j| j.connectors.len() >= 4));
        // A curved boulevard elsewhere.
        let plan = w.plan_road(HalfPos::new(20, 120), HalfPos::new(120, 170), "boulevard", Some(2));
        assert!(plan.error.is_none(), "{:?}", plan.error);
        assert!(plan.pieces.iter().any(|p| matches!(p.shape, isopolis_network::Shape::Curve { .. })));
        w.apply(&road(HalfPos::new(20, 120), HalfPos::new(120, 170), "boulevard", Some(2))).unwrap();
        // Overlapping parallel road is rejected without changes.
        let h = w.state_hash();
        assert!(w.apply(&road(HalfPos::new(21, 43), HalfPos::new(101, 43), "street", None)).is_err());
        assert_eq!(w.state_hash(), h);
        // Bulldoze the crossing street.
        let n = w.roads.segment_count();
        w.apply(&Command::Bulldoze { rect: CellRect::from_corners(Cell::new(30, 35), Cell::new(30, 38)) }).unwrap();
        assert!(w.roads.segment_count() < n);
    }

    #[test]
    fn junction_configuration_keeps_traffic() {
        use isopolis_network::JunctionControl;
        use isopolis_network::rules::{LEFT, STRAIGHT};
        let mut w = World::demo(small());
        for _ in 0..600 {
            w.step();
        }
        // The busiest junction with 4 legs.
        let (node, jg) = w
            .geometry
            .nodes
            .iter()
            .find(|(_, j)| j.legs.len() == 4 && j.control.control != JunctionControl::Signals)
            .expect("a crossroads");
        let (node, jg) = (&node.clone(), jg.clone());
        let pos = w.roads.node(*node).pos;
        let leg = jg.legs[0].dir8;
        let before = w.traffic.len();
        assert!(before > 0);
        let cmd = Command::SetJunctionControl { node: pos, control: Some(JunctionControl::Signals) };
        w.apply(&cmd).unwrap();
        assert_eq!(w.apply(&cmd), Err(CommandError::NoEffect));
        assert_eq!(w.geometry.nodes[node].control.control, JunctionControl::Signals);
        assert_eq!(w.traffic.len(), before, "configuration changes keep vehicles");
        // Crosswalk off, lane arrows, all undoable.
        w.apply(&Command::SetCrosswalk { node: pos, leg, on: Some(false) }).unwrap();
        assert!(!w.geometry.nodes[node].legs.iter().find(|l| l.dir8 == leg).unwrap().crosswalk);
        w.apply(&Command::SetLaneArrows { node: pos, leg, lane: 0, arrows: Some(LEFT | STRAIGHT) }).unwrap();
        let l = w.geometry.nodes[node].legs.iter().find(|l| l.dir8 == leg).unwrap();
        assert_eq!(l.arrows[0] & (LEFT | STRAIGHT), l.arrows[0]);
        assert!(jg.legs.len() == 4);
        for _ in 0..200 {
            w.step();
        }
        while w.undo() {}
        assert!(w.roads.rules.junctions.is_empty());
        assert_ne!(w.geometry.nodes[node].control.control, JunctionControl::Signals);
        // Not a junction.
        assert!(matches!(
            w.apply(&Command::SetJunctionControl { node: HalfPos::new(1, 1), control: None }),
            Err(CommandError::Invalid(_))
        ));
    }

    #[test]
    fn segment_config_props_and_upgrades() {
        use isopolis_network::rules::LaneRestriction;
        let mut w = flat_world();
        let (a, b) = (HalfPos::new(20, 40), HalfPos::new(100, 40));
        let road = |preset: &str| Command::BuildRoad { from: a, to: b, preset: preset.into(), curve: None };
        w.apply(&road("garden_boulevard")).unwrap();
        let (sid, _) = w.segment_between(a, b).unwrap();
        // Speed limit reaches the lanes.
        w.apply(&Command::SetSpeedLimit { from: a, to: b, kmh: Some(30) }).unwrap();
        assert!(
            w.lanes()
                .lanes
                .iter()
                .filter(|l| l.mode == isopolis_network::LaneMode::Car)
                .all(|l| l.speed_limit < 30.0 / 3.6 + 0.01)
        );
        assert!(w.apply(&Command::SetSpeedLimit { from: a, to: b, kmh: Some(300) }).is_err());
        // Lane restriction, seen from b → a.
        w.apply(&Command::SetLaneRestriction { from: b, to: a, lane: 1, restriction: LaneRestriction::BusOnly }).unwrap();
        assert_eq!(w.roads.rules.segment(sid).unwrap().restrictions.get(&(false, 1)), Some(&LaneRestriction::BusOnly));
        assert!(
            w.apply(&Command::SetLaneRestriction { from: a, to: b, lane: 7, restriction: LaneRestriction::BusOnly }).is_err()
        );
        // Zone contents: the median (zone 1) gets bricks; an edge fill there is refused.
        w.apply(&Command::SetZoneContents { from: a, to: b, zone: 1, fill: Some("bricks".into()) }).unwrap();
        assert!(w.apply(&Command::SetZoneContents { from: a, to: b, zone: 1, fill: Some("sidewalk".into()) }).is_err());
        let trees = w.catalog().prop_id("tree").unwrap();
        assert!(!w.props().iter().any(|p| p.prop as usize == trees), "bricks replaced the garden median");
        // Upgrading to another preset of the same base keeps everything.
        let out = w.apply(&road("plain_avenue")).unwrap();
        assert!(out.notices.is_empty(), "{:?}", out.notices);
        let (sid, _) = w.segment_between(a, b).unwrap();
        let cfg = w.roads.rules.segment(sid).unwrap();
        assert_eq!(cfg.zones.get(&1).map(String::as_str), Some("bricks"));
        assert_eq!(cfg.speed_kmh, Some(30.0));
        // A different base drops what no longer fits, with notices.
        let out = w.apply(&road("one_way_wide_4")).unwrap();
        let (sid, _) = w.segment_between(a, b).unwrap();
        let cfg = w.roads.rules.segment(sid).cloned().unwrap_or_default();
        assert!(cfg.restrictions.is_empty(), "no lanes run b → a any more");
        assert!(!out.notices.is_empty());
        assert_eq!(cfg.speed_kmh, Some(30.0));
        // Props: place, refuse a duplicate, remove placed and generated ones.
        let pos = glam::Vec2::new(500.0, 300.0);
        w.apply(&Command::PlaceProp { prop: "bench".into(), pos, heading: 0.0 }).unwrap();
        assert!(w.apply(&Command::PlaceProp { prop: "bench".into(), pos, heading: 0.0 }).is_err());
        assert!(w.apply(&Command::PlaceProp { prop: "median_lamp".into(), pos: pos + 5.0, heading: 0.0 }).is_err());
        assert!(w.props().iter().any(|p| p.manual));
        w.apply(&Command::RemoveProps { center: pos, radius: 1.0 }).unwrap();
        assert!(!w.props().iter().any(|p| p.manual));
        let n = w.props().len();
        let gen_pos = w.props()[0].pos.truncate();
        w.apply(&Command::RemoveProps { center: gen_pos, radius: 0.5 }).unwrap();
        assert!(w.props().len() < n);
        // Hidden props stay hidden through an unrelated rebuild; undo restores them.
        w.apply(&Command::SetSpeedLimit { from: a, to: b, kmh: None }).unwrap();
        assert!(w.props().len() < n);
        w.undo();
        w.undo();
        assert_eq!(w.props().len(), n);
    }

    /// Incrementally maintained road state equals a full rebuild.
    fn assert_derived_fresh(w: &World) {
        let geom = NetworkGeometry::build(&w.roads, &w.catalog);
        assert!(w.geometry == geom, "geometry differs from a full rebuild");
        let lanes = LaneGraph::build(&w.roads, &w.catalog, &geom);
        assert_eq!(ron::to_string(&w.lanes).unwrap(), ron::to_string(&lanes).unwrap(), "lanes differ from a full rebuild");
        assert_eq!(w.props, build_props(&w.roads, &w.catalog, &geom));
    }

    #[test]
    fn incremental_edits_match_full_rebuild() {
        let mut w = flat_world();
        let road = |a: (i32, i32), b: (i32, i32), preset: &str, curve| Command::BuildRoad {
            from: HalfPos::new(a.0, a.1),
            to: HalfPos::new(b.0, b.1),
            preset: preset.into(),
            curve,
        };
        for (a, b) in [((21, 41), (101, 41)), ((21, 81), (101, 81)), ((61, 21), (61, 101)), ((21, 21), (21, 101))] {
            w.apply(&road(a, b, "street", None)).unwrap();
            assert_derived_fresh(&w);
        }
        // Some traffic to carry across edits.
        let g = w.lanes.clone();
        let cars: Vec<isopolis_network::LaneId> = (0..g.lanes.len() as isopolis_network::LaneId)
            .filter(|&l| !g.lane(l).is_connector() && g.lane(l).mode == isopolis_network::LaneMode::Car)
            .collect();
        for k in 0..cars.len() {
            let (a, b) = (cars[k], cars[(k * 7 + 3) % cars.len()]);
            w.traffic.try_spawn(&g, a, 5.0, b, VehicleKind::Car, 0, 1.0);
        }
        for _ in 0..50 {
            w.step();
        }
        let n0 = w.traffic.len();
        assert!(n0 > 5);
        let cmds = [
            road((20, 120), (120, 120), "boulevard", None),
            road((131, 141), (171, 181), "street", Some(2)),
            Command::SetSpeedLimit { from: HalfPos::new(21, 41), to: HalfPos::new(61, 41), kmh: Some(30) },
            Command::SetJunctionControl { node: HalfPos::new(61, 41), control: Some(isopolis_network::JunctionControl::Signals) },
            Command::SetZoneContents {
                from: HalfPos::new(61, 41),
                to: HalfPos::new(101, 41),
                zone: 0,
                fill: Some("verge".into()),
            },
            road((21, 81), (101, 81), "one_way", None),
            Command::Bulldoze { rect: CellRect::from_corners(Cell::new(30, 20), Cell::new(31, 20)) },
        ];
        for (k, cmd) in cmds.iter().enumerate() {
            let n = w.traffic.len();
            w.apply(cmd).unwrap_or_else(|e| panic!("{cmd:?}: {e}"));
            assert_derived_fresh(&w);
            // Edits that remove no lanes keep every vehicle.
            if k < 5 {
                assert_eq!(w.traffic.len(), n, "{cmd:?} kept vehicles");
            }
            w.step();
        }
        while w.undo() {
            assert_derived_fresh(&w);
            w.step();
        }
    }
}
