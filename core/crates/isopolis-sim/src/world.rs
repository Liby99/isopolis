//! The simulated world: persistent state, derived state, ticking, commands.

use crate::command::{Command, CommandError, Outcome, PreviewReport};
use crate::terrain::{SEA_LEVEL, Terrain};
use crate::zoning::{Building, Zone};
use isopolis_geom::{Cell, CellRect, Dir8, Rng, StableHasher};
use isopolis_network::{LaneGraph, RoadGraph, RoadKind};
use isopolis_traffic::{Traffic, VehicleKind};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Simulation time step in seconds.
pub const DT: f32 = 0.1;
/// Length of one in-game day in simulated seconds.
pub const DAY_SECONDS: f32 = 480.0;
/// Max steepness (rise / run) for a road edge.
const MAX_ROAD_GRADE: f32 = 0.22;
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
    roads: RoadGraph,
    zones: Vec<Zone>,
    buildings: BTreeMap<Cell, Building>,
    funds: i64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct World {
    pub config: WorldConfig,
    pub terrain: Terrain,
    pub roads: RoadGraph,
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
    #[serde(skip)]
    lanes: LaneGraph,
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
            roads: RoadGraph::new(),
            zones: vec![Zone::None; n],
            buildings: BTreeMap::new(),
            traffic: Traffic::new(),
            funds: config.starting_funds,
            tick: 0,
            rng: Rng::new(config.seed ^ 0x5EED),
            rev: Revisions::default(),
            history: vec![],
            lanes: LaneGraph::default(),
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
        Dir8::ALL.iter().filter(|d| !d.is_diagonal()).any(|&d| self.roads.is_road_cell(c.step(d)))
    }

    /// Stable hash of the full simulation state (determinism checks).
    pub fn state_hash(&self) -> u64 {
        let mut h = StableHasher::default();
        h.u64(self.tick);
        h.u64(self.funds as u64);
        self.terrain.hash_into(&mut h);
        for ((c, d), k) in self.roads.edges() {
            h.u32(c.x as u32);
            h.u32(c.y as u32);
            h.u32(d.index() as u32);
            h.u32(k as u32);
        }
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

    fn rebuild_lanes(&mut self) {
        let terrain = &self.terrain;
        self.lanes = LaneGraph::build(&self.roads, |p| terrain.height_at(p).max(SEA_LEVEL));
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
        self.rebuild_lanes();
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

    /// Undo the last command or plan. Vehicles are cleared since lanes may change.
    pub fn undo(&mut self) -> bool {
        let Some(s) = self.history.pop() else { return false };
        self.terrain = s.terrain;
        self.roads = s.roads;
        self.zones = s.zones;
        self.buildings = s.buildings;
        self.funds = s.funds;
        self.traffic.clear();
        self.rebuild_derived();
        self.rev.terrain += 1;
        self.rev.network += 1;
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
            Command::BuildRoad { from, to, kind } => self.build_road(from, to, kind),
            Command::Bulldoze { rect } => self.bulldoze(rect),
            Command::Zone { rect, zone } => self.zone_rect(rect, zone),
            Command::Terraform { center, radius, delta } => self.terraform(center, radius, delta),
        }
    }

    fn build_road(&mut self, from: Cell, to: Cell, kind: RoadKind) -> Result<Outcome, CommandError> {
        let keys = self.roads.plan_road(from, to, self.bounds())?;
        let mut cost = 0;
        for &(c, d) in &keys {
            let n = c.step(d);
            for cell in [c, n] {
                if self.terrain.is_underwater(cell) {
                    return Err(CommandError::Underwater(cell));
                }
            }
            let grade = (self.terrain.cell_height(n) - self.terrain.cell_height(c)).abs() / d.step_len();
            if grade > MAX_ROAD_GRADE {
                return Err(CommandError::TooSteep(c));
            }
            if self.roads.edge(c, d) != Some(kind) {
                cost += kind.cost_per_step();
            }
        }
        if cost == 0 {
            return Err(CommandError::NoEffect);
        }
        self.charge(cost)?;
        let path = RoadGraph::octilinear_path(from, to);
        for &c in &path {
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
        for k in &keys {
            self.roads.insert_edge(*k, kind);
        }
        self.on_network_changed();
        Ok(Outcome { cost, cells_changed: path.len() as u32 })
    }

    fn bulldoze(&mut self, rect: CellRect) -> Result<Outcome, CommandError> {
        let rect = self.clip(rect)?;
        let removed = self.roads.remove_in_rect(rect);
        let mut changed = removed.len() as u32;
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
        if changed == 0 {
            return Err(CommandError::NoEffect);
        }
        let cost = removed.len() as i64 * 10 + bld as i64 * 50;
        self.charge(cost)?;
        self.rev.zones += 1;
        if bld > 0 {
            self.rev.buildings += 1;
            self.rebuild_census();
        }
        if !removed.is_empty() {
            self.on_network_changed();
        }
        Ok(Outcome { cost, cells_changed: changed })
    }

    fn zone_rect(&mut self, rect: CellRect, zone: Zone) -> Result<Outcome, CommandError> {
        let rect = self.clip(rect)?;
        let mut changed = 0;
        let mut demolished = false;
        for c in rect.cells() {
            if self.roads.is_road_cell(c) || self.terrain.is_underwater(c) {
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
        Ok(Outcome { cost, cells_changed: changed })
    }

    fn terraform(&mut self, center: Cell, radius: f32, delta: f32) -> Result<Outcome, CommandError> {
        if !self.bounds().contains(center) {
            return Err(CommandError::OutOfBounds(center));
        }
        if !(0.5..=24.0).contains(&radius) || delta == 0.0 || delta.abs() > 50.0 {
            return Err(CommandError::Invalid("radius must be 0.5..24 cells, delta non-zero and at most 50 m"));
        }
        let cost = (radius * radius * delta.abs() * 4.0) as i64;
        self.charge(cost)?;
        self.terrain.brush(center, radius, delta);
        self.rev.terrain += 1;
        // Same road graph ⇒ identical lane ids, so vehicles can stay.
        self.rebuild_lanes();
        self.rev.network += 1;
        Ok(Outcome { cost, cells_changed: (radius * radius * std::f32::consts::PI) as u32 })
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

    fn on_network_changed(&mut self) {
        self.traffic.clear();
        self.rebuild_lanes();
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
    pub fn demo(config: WorldConfig) -> Self {
        let mut w = World::new(config);
        let (cx, cy) = (w.config.width as i32 / 2, w.config.height as i32 / 2);
        let c = |dx: i32, dy: i32| Cell::new(cx + dx, cy + dy);
        let r = |a: (i32, i32), b: (i32, i32)| CellRect::from_corners(c(a.0, a.1), c(b.0, b.1));
        let mut plan = vec![];
        // Street grid.
        for k in (-24..=24).step_by(6) {
            plan.push(Command::BuildRoad { from: c(-24, k), to: c(24, k), kind: RoadKind::Street });
            plan.push(Command::BuildRoad { from: c(k, -24), to: c(k, 24), kind: RoadKind::Street });
        }
        // Avenues through the middle, and a diagonal avenue into the core.
        plan.push(Command::BuildRoad { from: c(-30, 0), to: c(30, 0), kind: RoadKind::Avenue });
        plan.push(Command::BuildRoad { from: c(0, -30), to: c(0, 30), kind: RoadKind::Avenue });
        plan.push(Command::BuildRoad { from: c(-24, -24), to: c(0, 0), kind: RoadKind::Avenue });
        // Zones.
        plan.push(Command::Zone { rect: r((-24, -24), (24, 24)), zone: Zone::Residential });
        plan.push(Command::Zone { rect: r((-12, -12), (12, 12)), zone: Zone::Commercial });
        plan.push(Command::Zone { rect: r((-6, -6), (6, 6)), zone: Zone::Office });
        plan.push(Command::Zone { rect: r((12, -24), (24, -12)), zone: Zone::Industrial });
        // Skip anything the terrain rejects (steep/underwater) — this is a demo.
        for cmd in plan {
            let _ = w.apply(&cmd);
        }
        w.history.clear();
        w.grow_fast(400);
        w
    }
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
        assert!(w.roads.edge_count() > 100);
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
            Command::BuildRoad { from: Cell::new(40, 30), to: Cell::new(44, 30), kind: RoadKind::Street },
            Command::BuildRoad { from: Cell::new(1, 1), to: Cell::new(1, 1), kind: RoadKind::Street },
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
            .preview(&[Command::Zone { rect: CellRect::from_corners(Cell::new(30, 30), Cell::new(34, 34)), zone: Zone::Industrial }], 300)
            .unwrap();
        assert_eq!(report.ticks, 300);
        assert_eq!(w.state_hash(), h0);
    }

    #[test]
    fn commands_roundtrip_through_ron() {
        let cmd = Command::BuildRoad { from: Cell::new(1, 2), to: Cell::new(5, 6), kind: RoadKind::Avenue };
        let s = ron::to_string(&cmd).unwrap();
        assert_eq!(ron::from_str::<Command>(&s).unwrap(), cmd);
    }
}
