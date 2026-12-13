//! Microscopic traffic: vehicles on the lane graph.
//!
//! * Car-following with the Intelligent Driver Model (IDM).
//! * Leaders are found across lane boundaries along each vehicle's route.
//! * Junctions use reservations: a vehicle at the front of its lane may enter a
//!   connector only if no conflicting connector is reserved and the exit lane
//!   has room ("don't block the box"). Otherwise it stops at the stop line.
//! * Junction control decides who may ask: priority legs go, yield legs wait
//!   for a gap in conflicting priority traffic, stop legs first come to a
//!   full stop, all-way stops go in arrival order, and signals give green to
//!   one phase at a time (left turns yield to oncoming traffic).
//! * Lane changes: a route may step to a neighbouring lane of the same road;
//!   the vehicle moves over when the gap allows, or waits at the end of its lane.
//!
//! Deterministic: vehicles are processed in id order and stored sorted by id.

use glam::Vec3;
use isopolis_network::rules::LaneRestriction;
use isopolis_network::rules::{LEFT, Light, RIGHT, STRAIGHT, UTURN};
use isopolis_network::{JunctionControl, LaneGraph, LaneId, LaneKind, LaneMode, LegControl, route_with};
use serde::{Deserialize, Serialize};

/// IDM parameters.
const A_MAX: f32 = 1.6; // m/s²
const B_COMF: f32 = 2.5; // m/s²
const S0: f32 = 2.0; // m minimum gap
const T_HEADWAY: f32 = 1.2; // s
/// Distance before the stop line at which a vehicle asks for a reservation.
const REQUEST_DIST: f32 = 25.0;
/// Vehicles stuck longer than this (s) are removed (prototype gridlock breaker).
const MAX_WAIT: f32 = 90.0;
/// Range in which vehicles approaching a junction are seen by others.
const LOOKOUT: f32 = 60.0;
/// A yielding vehicle needs conflicting priority traffic to be this far away (s)…
const YIELD_GAP: f32 = 4.5;
/// …shrinking with its wait to this fraction (impatience), after `IMPATIENCE` s.
const MIN_GAP_FRACTION: f32 = 0.35;
const IMPATIENCE: f32 = 40.0;
/// After waiting this long (s) at a stop or yield line, priority traffic lets the vehicle in.
const COURTESY_WAIT: f32 = 60.0;
/// Left turners waiting at the line may still clear the junction this long (s)
/// after their light turns red, when nothing conflicting is reserved.
const LEFT_CLEARANCE: f64 = 8.0;

/// Whether a left or U-turn waiting at the line may still go at time `t` under
/// `program` although its light is red (it turned red less than `LEFT_CLEARANCE` ago).
pub fn left_may_clear(program: &isopolis_network::rules::SignalProgram, leg: u8, t: f64) -> bool {
    program.light(leg, t) == Light::Red && program.light(leg, t - LEFT_CLEARANCE) != Light::Red
}

/// Gap (s) a driver accepts after waiting `waited` s at the line.
fn accepted_gap(waited: f32) -> f32 {
    YIELD_GAP * (1.0 - waited / IMPATIENCE * (1.0 - MIN_GAP_FRACTION)).max(MIN_GAP_FRACTION)
}
/// Duration of the visual lane-change blend (s).
const CHANGE_TIME: f32 = 2.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum VehicleKind {
    Car,
    Van,
    Truck,
}

impl VehicleKind {
    pub fn length(self) -> f32 {
        match self {
            VehicleKind::Car => 4.5,
            VehicleKind::Van => 5.5,
            VehicleKind::Truck => 9.0,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Vehicle {
    pub id: u32,
    pub kind: VehicleKind,
    /// Cosmetic variant (color etc.).
    pub variant: u8,
    pub route: Vec<LaneId>,
    /// Index into `route` of the current lane.
    pub idx: usize,
    /// Arc length of the vehicle's front bumper along the current lane.
    pub s: f32,
    pub v: f32,
    /// Multiplier on the speed limit (driver temperament).
    pub desire: f32,
    /// Connector reserved (or currently occupied) by this vehicle.
    pub reserved: Option<LaneId>,
    pub waited: f32,
    /// Has come to a full stop at the current stop sign.
    #[serde(default)]
    pub stopped: bool,
    /// Simulation time of that stop (all-way-stop order).
    #[serde(default)]
    pub stop_time: f64,
    /// Lane just changed from and remaining blend (1 → 0), for drawing.
    #[serde(default)]
    pub change: Option<(LaneId, f32)>,
}

impl Vehicle {
    pub fn lane(&self) -> LaneId {
        self.route[self.idx]
    }
    pub fn length(&self) -> f32 {
        self.kind.length()
    }

    /// World position of the vehicle's center and its heading.
    pub fn pose(&self, g: &LaneGraph) -> (Vec3, Vec3) {
        let lane = g.lane(self.lane());
        let mid = self.s - self.length() * 0.5;
        let changed = self.idx > 0 && lane.is_sibling(self.route[self.idx - 1]);
        let (p, d) = if mid >= 0.0 || self.idx == 0 || changed {
            lane.path.sample(mid.max(0.0))
        } else {
            // Rear half is still on the previous lane.
            let prev = g.lane(self.route[self.idx - 1]);
            prev.path.sample(prev.length() + mid)
        };
        match self.change {
            Some((from, t)) if (from as usize) < g.lanes.len() => {
                let f = g.lane(from);
                let (q, _) = f.path.sample(mid.max(0.0) * f.length() / lane.length().max(0.1));
                let w = t * t * (3.0 - 2.0 * t);
                // Lean the heading towards the new lane while moving over.
                let side = (p - q).normalize_or_zero();
                (p.lerp(q, w), (d + side * (w * (1.0 - w) * 1.2)).normalize_or(d))
            }
            _ => (p, d),
        }
    }
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct TrafficStats {
    pub spawned: u64,
    pub arrived: u64,
    pub removed_stuck: u64,
    #[serde(default)]
    pub lane_changes: u64,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Traffic {
    pub vehicles: Vec<Vehicle>,
    /// Simulation time (s), drives signal cycles.
    #[serde(default)]
    pub time: f64,
    next_id: u32,
    /// Reservation count per lane (non-zero only for connectors).
    reservations: Vec<u16>,
    pub stats: TrafficStats,
    /// Wall-clock time (ms) spent per step phase since the last reset (benchmarks only).
    #[serde(skip)]
    profile: [f64; PHASES.len()],
    /// Vehicles per lane as left by the last step, plus later spawns (valid while `occ_ok`).
    #[serde(skip)]
    occ: Vec<Vec<usize>>,
    #[serde(skip)]
    occ_ok: bool,
    /// Lanes that received spawns since the last step (need re-sorting).
    #[serde(skip)]
    occ_dirty: Vec<LaneId>,
}

const PHASES: [&str; 5] = ["lanechg", "occ", "row", "accel", "move"];

fn idm(v: f32, v0: f32, gap: f32, dv: f32) -> f32 {
    let s_star = S0 + (v * T_HEADWAY + v * dv / (2.0 * (A_MAX * B_COMF).sqrt())).max(0.0);
    let free = 1.0 - (v / v0.max(0.1)).powi(4);
    let interact = if gap.is_finite() { (s_star / gap.max(0.1)).powi(2) } else { 0.0 };
    (A_MAX * (free - interact)).max(-9.0)
}

impl Traffic {
    pub fn new() -> Self {
        Self::default()
    }

    /// Accumulated wall-clock milliseconds per step phase.
    pub fn profile(&self) -> Vec<(&'static str, f64)> {
        PHASES.iter().copied().zip(self.profile.iter().copied()).collect()
    }

    pub fn reset_profile(&mut self) {
        self.profile = Default::default();
    }

    fn lap(&mut self, phase: usize, since: &mut std::time::Instant) {
        let now = std::time::Instant::now();
        self.profile[phase] += (now - *since).as_secs_f64() * 1e3;
        *since = now;
    }

    pub fn len(&self) -> usize {
        self.vehicles.len()
    }

    pub fn is_empty(&self) -> bool {
        self.vehicles.is_empty()
    }

    /// Drop all vehicles (e.g. after the lane graph was rebuilt).
    pub fn clear(&mut self) {
        self.vehicles.clear();
        self.reservations.clear();
        self.occ_ok = false;
    }

    /// The per-lane occupancy, reusing the cache left by the last step if still valid.
    fn take_occ(&mut self, g: &LaneGraph) -> Vec<Vec<usize>> {
        if !self.occ_ok || self.occ.len() != g.lanes.len() {
            self.occ_dirty.clear();
            return self.lane_occupancy(g);
        }
        self.occ_ok = false;
        let mut occ = std::mem::take(&mut self.occ);
        let vs = &self.vehicles;
        for l in self.occ_dirty.drain(..) {
            occ[l as usize].sort_by(|&a, &b| vs[a].s.total_cmp(&vs[b].s).then(a.cmp(&b)));
        }
        occ
    }

    /// Vehicles per lane, sorted by `s` ascending (indices into `self.vehicles`).
    fn lane_occupancy(&self, g: &LaneGraph) -> Vec<Vec<usize>> {
        let mut occ: Vec<Vec<usize>> = vec![vec![]; g.lanes.len()];
        for (i, v) in self.vehicles.iter().enumerate() {
            occ[v.lane() as usize].push(i);
        }
        for l in &mut occ {
            l.sort_by(|&a, &b| self.vehicles[a].s.total_cmp(&self.vehicles[b].s).then(a.cmp(&b)));
        }
        occ
    }

    /// Try to spawn a vehicle at `(from, s)` heading to `to`. Returns its id.
    #[allow(clippy::too_many_arguments)]
    pub fn try_spawn(
        &mut self,
        g: &LaneGraph,
        from: LaneId,
        s: f32,
        to: LaneId,
        kind: VehicleKind,
        variant: u8,
        desire: f32,
    ) -> Option<u32> {
        let path = route_with(g, from, to, |l| allowed(l, kind))?;
        let len = kind.length();
        let s = s.clamp(len, g.lane(from).length().max(len));
        let clearance = |v: &Vehicle| len + v.length() + 4.0;
        if !self.occ_ok || self.occ.len() != g.lanes.len() || g.prev.len() != g.lanes.len() {
            self.occ = self.lane_occupancy(g);
            self.occ_dirty.clear();
            self.occ_ok = true;
        }
        let vs = &self.vehicles;
        let on = |l: LaneId| self.occ[l as usize].iter().map(|&i| &vs[i]);
        // Vehicles on `from`, and up to two lanes upstream about to arrive on it.
        let mut blocked = on(from).any(|v| (v.s - s).abs() < clearance(v));
        let arriving = |v: &Vehicle, path: &[LaneId], dist: f32| {
            v.route.get(v.idx + 1..v.idx + 1 + path.len()) == Some(path) && dist - v.s + s < clearance(v) + 10.0
        };
        for &p in g.prev.get(from as usize).map_or(&[][..], |v| v.as_slice()) {
            let lp = g.lane(p).length();
            blocked = blocked || on(p).any(|v| arriving(v, &[from], lp));
            for &pp in &g.prev[p as usize] {
                let lpp = g.lane(pp).length();
                blocked = blocked || on(pp).any(|v| arriving(v, &[p, from], lpp + lp));
            }
        }
        if blocked {
            return None;
        }
        let id = self.next_id;
        self.next_id += 1;
        self.vehicles.push(Vehicle {
            id,
            kind,
            variant,
            route: path,
            idx: 0,
            s,
            v: 0.0,
            desire,
            reserved: None,
            waited: 0.0,
            stopped: false,
            stop_time: 0.0,
            change: None,
        });
        self.occ[from as usize].push(self.vehicles.len() - 1);
        self.occ_dirty.push(from);
        self.stats.spawned += 1;
        Some(id)
    }

    /// Light currently shown to `leg` of junction `j`, if it is signalised.
    pub fn light(&self, g: &LaneGraph, j: u32, leg: u8) -> Option<Light> {
        g.junctions.get(j as usize)?.signal.as_ref().map(|p| p.light(leg, self.time))
    }

    /// Carry vehicles over to a rebuilt lane graph. Lanes are matched by key;
    /// a vehicle whose route no longer exists is re-routed from its current
    /// lane, or removed if that lane is gone.
    pub fn remap(&mut self, old: &LaneGraph, new: &LaneGraph) {
        // Old id → new id, computed once per lane. After an incremental rebuild,
        // reused lanes map directly; only rebuilt ones are matched by key.
        let incremental = new.rebuilt_from(old);
        let mut index = None;
        let map: Vec<LaneId> = (0..old.lanes.len() as LaneId)
            .map(|l| match new.reused_id(old, l) {
                Some(n) => n,
                None => index.get_or_insert_with(|| new.key_index()).get(&old.key(l)).copied().unwrap_or(LaneId::MAX),
            })
            .collect();
        let tr = |l: LaneId| map.get(l as usize).copied().filter(|&n| n != LaneId::MAX);
        let mut kept = Vec::with_capacity(self.vehicles.len());
        for mut v in std::mem::take(&mut self.vehicles) {
            let Some(cur) = tr(v.lane()) else { continue };
            let mapped: Option<Vec<LaneId>> = v.route[v.idx..].iter().map(|&l| tr(l)).collect();
            // A route over reused lanes only keeps every link it had.
            let untouched = incremental && v.route[v.idx..].iter().all(|&l| new.reused_id(old, l).is_some());
            let valid = untouched
                || mapped.as_ref().is_some_and(|r| {
                    r.windows(2).all(|w| new.lane(w[0]).next.contains(&w[1]) || new.lane(w[0]).is_sibling(w[1]))
                });
            let route = if valid {
                mapped.unwrap()
            } else {
                let dest = v.route.last().and_then(|&l| tr(l));
                let Some(r) = dest.and_then(|d| route_with(new, cur, d, |l| allowed(l, v.kind))) else {
                    continue;
                };
                if v.reserved.is_some() && r.get(1) != v.reserved.and_then(tr).as_ref() {
                    v.reserved = None;
                }
                r
            };
            v.route = route;
            v.idx = 0;
            v.s = v.s.min(new.lane(cur).length());
            v.reserved = v.reserved.and_then(tr).filter(|r| v.route.get(1) == Some(r) || *r == cur);
            v.change = None;
            kept.push(v);
        }
        self.vehicles = kept;
        self.occ_ok = false;
        self.reservations = vec![0; new.lanes.len()];
        for v in &self.vehicles {
            if let Some(r) = v.reserved {
                self.reservations[r as usize] += 1;
            }
        }
    }

    fn can_enter(&self, g: &LaneGraph, occ: &[Vec<usize>], conn: LaneId, my_len: f32) -> bool {
        let lane = g.lane(conn);
        let LaneKind::Connector { junction, to, .. } = lane.kind else {
            return true;
        };
        let j = &g.junctions[junction as usize];
        let local = j.local(conn).expect("connector in junction");
        if j.conflicts[local].iter().any(|&k| self.reservations[j.connectors[k as usize] as usize] > 0) {
            return false;
        }
        // Room on the exit lane for this vehicle and those already on the same connector.
        let on_conn = self.reservations[conn as usize] as f32;
        let room_needed = (my_len + S0 + 1.0) * (1.0 + on_conn);
        let tail = occ[to as usize].first().map(|&i| self.vehicles[i].s - self.vehicles[i].length());
        match tail {
            Some(t) => t > room_needed.min(g.lane(to).length() * 0.9),
            None => true,
        }
    }

    /// Move vehicles whose route steps to a neighbouring lane, when the gap allows.
    fn lane_changes(&mut self, g: &LaneGraph, dt: f32, occ: &mut [Vec<usize>]) {
        for v in &mut self.vehicles {
            if let Some((_, t)) = &mut v.change {
                *t -= dt / CHANGE_TIME;
                if *t <= 0.0 {
                    v.change = None;
                }
            }
        }
        for i in 0..self.vehicles.len() {
            let v = &self.vehicles[i];
            if v.idx + 1 >= v.route.len() {
                continue;
            }
            let (cur, target) = (v.lane(), v.route[v.idx + 1]);
            if !g.lane(cur).is_sibling(target) {
                continue;
            }
            let (lc, lt) = (g.lane(cur).length(), g.lane(target).length());
            let s2 = (v.s * lt / lc.max(0.1)).min(lt);
            let urgent = lc - v.s < 15.0;
            let need_front = if urgent { 1.0 } else { S0 + 0.5 * v.v };
            let ok = occ[target as usize].iter().all(|&k| {
                let o = &self.vehicles[k];
                if o.s >= s2 {
                    o.s - o.length() - s2 >= need_front
                } else {
                    let need = if urgent { 1.0 + o.v * 0.4 } else { S0 + o.v * 1.0 };
                    s2 - v.length() - o.s >= need
                }
            });
            if !ok {
                continue;
            }
            self.stats.lane_changes += 1;
            let v = &mut self.vehicles[i];
            v.change = Some((cur, 1.0));
            v.idx += 1;
            v.s = s2;
            v.stopped = false;
            occ[cur as usize].retain(|&k| k != i);
            let list = &mut occ[target as usize];
            list.push(i);
            let vs = &self.vehicles;
            list.sort_by(|&a, &b| vs[a].s.total_cmp(&vs[b].s).then(a.cmp(&b)));
        }
    }

    /// Decide which vehicles may reserve their next junction connector.
    fn right_of_way(&mut self, g: &LaneGraph, occ: &[Vec<usize>]) {
        struct Approach {
            veh: usize,
            conn: LaneId,
            junction: u32,
            leg: u8,
            local: usize,
            dist: f32,
            eta: f32,
            turn: u8,
        }
        let mut approaches = vec![];
        for (i, v) in self.vehicles.iter().enumerate() {
            if v.idx + 1 >= v.route.len() {
                continue;
            }
            let (lane, next) = (v.lane(), v.route[v.idx + 1]);
            let LaneKind::Connector { junction, turn, .. } = g.lane(next).kind else {
                continue;
            };
            if occ[lane as usize].last() != Some(&i) {
                continue;
            }
            let dist = g.lane(lane).length() - v.s;
            if dist > LOOKOUT {
                continue;
            }
            let j = &g.junctions[junction as usize];
            let local = j.local(next).expect("connector in junction");
            approaches.push(Approach {
                veh: i,
                conn: next,
                junction,
                leg: j.conn_leg[local],
                local,
                dist,
                eta: dist / v.v.max(2.0),
                turn,
            });
        }
        // Approaches grouped by junction: conflicts only exist within one junction.
        let mut start = vec![0u32; g.junctions.len() + 1];
        for a in &approaches {
            start[a.junction as usize + 1] += 1;
        }
        for k in 1..start.len() {
            start[k] += start[k - 1];
        }
        let mut fill = start.clone();
        let mut grouped = vec![0usize; approaches.len()];
        for (i, a) in approaches.iter().enumerate() {
            grouped[fill[a.junction as usize] as usize] = i;
            fill[a.junction as usize] += 1;
        }
        let at = |j: u32| grouped[start[j as usize] as usize..start[j as usize + 1] as usize].iter().map(|&i| &approaches[i]);
        // Full stops at stop signs.
        for a in &approaches {
            let control = g.junctions[a.junction as usize].legs[a.leg as usize].control;
            let v = &mut self.vehicles[a.veh];
            if control == LegControl::Stop && !v.stopped && v.v < 0.3 && a.dist < 3.0 {
                v.stopped = true;
                v.stop_time = self.time;
            }
        }
        let conflicts = |a: &Approach, b: &Approach| {
            a.junction == b.junction
                && a.veh != b.veh
                && a.leg != b.leg
                && g.junctions[a.junction as usize].conflicts[a.local].contains(&(b.local as u16))
        };
        let light = |a: &Approach| g.junctions[a.junction as usize].signal.as_ref().map(|p| p.light(a.leg, self.time));
        for a in &approaches {
            let v = &self.vehicles[a.veh];
            if v.reserved.is_some() || a.dist >= REQUEST_DIST {
                continue;
            }
            let j = &g.junctions[a.junction as usize];
            let gap = accepted_gap(v.waited);
            // Priority traffic standing at its line without a reservation (blocked
            // exit, queued turn) is not coming; reservations keep it from colliding.
            let coming = |b: &Approach| {
                let o = &self.vehicles[b.veh];
                b.eta < gap && (o.v > 1.0 || o.reserved.is_some())
            };
            let priority_gap = || {
                !at(a.junction).any(|b| conflicts(a, b) && j.legs[b.leg as usize].control == LegControl::Priority && coming(b))
            };
            let ok = match j.legs[a.leg as usize].control {
                // Hold back for a vehicle that has waited very long on a minor leg.
                LegControl::Priority => !at(a.junction).any(|b| {
                    let o = &self.vehicles[b.veh];
                    conflicts(a, b)
                        && o.reserved.is_none()
                        && o.waited > COURTESY_WAIT
                        && b.dist < 3.0
                        && matches!(j.legs[b.leg as usize].control, LegControl::Yield | LegControl::Stop)
                        && self.can_enter(g, occ, b.conn, o.length())
                }),
                LegControl::Yield => priority_gap(),
                LegControl::Stop if !v.stopped => false,
                LegControl::Stop if j.control == JunctionControl::AllWayStop => {
                    // Arrival order: wait for conflicting vehicles that stopped first.
                    !at(a.junction).any(|b| {
                        let o = &self.vehicles[b.veh];
                        conflicts(a, b)
                            && o.stopped
                            && o.reserved.is_none()
                            && (o.stop_time, b.veh) < (v.stop_time, a.veh)
                            && self.can_enter(g, occ, b.conn, o.length())
                    })
                }
                LegControl::Stop => priority_gap(),
                LegControl::Signal => match light(a) {
                    Some(Light::Green) | None => {
                        // Turning across oncoming traffic yields to it.
                        a.turn & (LEFT | UTURN) == 0
                            || !at(a.junction).any(|b| {
                                conflicts(a, b)
                                    && b.turn & (STRAIGHT | RIGHT) != 0
                                    && b.eta < gap
                                    && matches!(light(b), Some(Light::Green | Light::Amber))
                            })
                    }
                    // Go on amber only if too close to stop comfortably, or when
                    // waiting at the line to turn across traffic that now stops.
                    Some(Light::Amber) => {
                        a.dist < v.v * v.v / (2.0 * B_COMF) + 1.0
                            || (a.turn & (LEFT | UTURN) != 0
                                && a.dist < 3.0
                                && v.v < 1.0
                                && !at(a.junction).any(|b| {
                                    let o = &self.vehicles[b.veh];
                                    conflicts(a, b) && b.eta < 2.5 && b.dist < o.v * o.v / (2.0 * B_COMF) + 1.0
                                }))
                    }
                    Some(Light::Red) => {
                        a.turn & (LEFT | UTURN) != 0
                            && a.dist < 3.0
                            && v.v < 1.0
                            && v.waited > 3.0
                            && j.signal.as_ref().is_some_and(|p| left_may_clear(p, a.leg, self.time))
                    }
                },
            };
            if ok && self.can_enter(g, occ, a.conn, v.length()) {
                self.reservations[a.conn as usize] += 1;
                self.vehicles[a.veh].reserved = Some(a.conn);
            }
        }
    }

    /// Advance all vehicles by `dt` seconds.
    pub fn step(&mut self, g: &LaneGraph, dt: f32) {
        if self.reservations.len() != g.lanes.len() {
            self.reservations = vec![0; g.lanes.len()];
        }
        self.time += dt as f64;

        let mut clock = std::time::Instant::now();
        let mut occ = self.take_occ(g);
        self.lap(1, &mut clock);
        // 0. Lane changes (keep `occ` current).
        self.lane_changes(g, dt, &mut occ);
        self.lap(0, &mut clock);

        // 1. Right of way at junctions (in id order).
        self.right_of_way(g, &occ);
        self.lap(2, &mut clock);

        // 2. Accelerations from the current state (Jacobi update ⇒ order-independent).
        let mut acc = vec![0.0f32; self.vehicles.len()];
        let mut rank = vec![0usize; self.vehicles.len()];
        for list in &occ {
            for (k, &i) in list.iter().enumerate() {
                rank[i] = k;
            }
        }
        for (i, v) in self.vehicles.iter().enumerate() {
            let lane = g.lane(v.lane());
            let mut v0 = lane.speed_limit * v.desire;
            let mut gap = f32::INFINITY;
            let mut dv = 0.0;
            let to_end = lane.length() - v.s;
            let changing = v.idx + 1 < v.route.len() && lane.is_sibling(v.route[v.idx + 1]);
            // Leader on the same lane.
            let list = &occ[v.lane() as usize];
            let pos = rank[i];
            if let Some(&k) = list.get(pos + 1) {
                let l = &self.vehicles[k];
                gap = l.s - l.length() - v.s;
                dv = v.v - l.v;
            } else if !changing {
                // Look ahead along the route.
                let mut dist = to_end;
                let mut j = v.idx + 1;
                while j < v.route.len() && dist < 120.0 {
                    let nl = v.route[j];
                    let next_lane = g.lane(nl);
                    if g.lane(v.route[j - 1]).is_sibling(nl) {
                        break;
                    }
                    if dist < 30.0 {
                        v0 = v0.min(next_lane.speed_limit * v.desire);
                    }
                    if next_lane.is_connector() && j == v.idx + 1 && v.reserved != Some(nl) {
                        // Stop line.
                        gap = dist - 0.5;
                        dv = v.v;
                        break;
                    }
                    if let Some(&k) = occ[nl as usize].first() {
                        let l = &self.vehicles[k];
                        gap = dist + l.s - l.length();
                        dv = v.v - l.v;
                        break;
                    }
                    dist += next_lane.length();
                    j += 1;
                }
                if j >= v.route.len() && gap.is_infinite() {
                    // Destination: come to a stop at the end of the route.
                    gap = dist + S0;
                    dv = v.v;
                }
            }
            if changing && to_end - 1.0 < gap {
                // Must move over before the lane ends.
                gap = (to_end - 1.0).max(0.0);
                dv = v.v;
            }
            acc[i] = idm(v.v, v0, gap, dv);
        }

        self.lap(3, &mut clock);

        // 3. Integrate and move across lanes.
        let mut keep = vec![true; self.vehicles.len()];
        for (i, v) in self.vehicles.iter_mut().enumerate() {
            let new_v = (v.v + acc[i] * dt).max(0.0);
            v.s += (v.v + new_v) * 0.5 * dt;
            v.v = new_v;
            v.waited = if v.v < 0.2 { v.waited + dt } else { 0.0 };
            loop {
                let len = g.lane(v.lane()).length();
                if v.s <= len {
                    break;
                }
                if v.idx + 1 >= v.route.len() {
                    keep[i] = false;
                    self.stats.arrived += 1;
                    break;
                }
                let next = v.route[v.idx + 1];
                let blocked = (g.lane(next).is_connector() && v.reserved != Some(next)) || g.lane(v.lane()).is_sibling(next);
                if blocked {
                    v.s = len;
                    v.v = 0.0;
                    break;
                }
                // Leaving a connector releases its reservation.
                if g.lane(v.lane()).is_connector()
                    && let Some(r) = v.reserved.take()
                {
                    self.reservations[r as usize] -= 1;
                }
                v.s -= len;
                v.idx += 1;
                v.stopped = false;
            }
            if keep[i] && v.waited > MAX_WAIT {
                keep[i] = false;
                self.stats.removed_stuck += 1;
            }
            if !keep[i]
                && let Some(r) = v.reserved.take()
            {
                self.reservations[r as usize] -= 1;
            }
        }
        let mut k = keep.into_iter();
        self.vehicles.retain(|_| k.next().unwrap());

        // 4. Safety: never let a follower overlap its leader on the same lane
        //    (guards against integration overshoot with large time steps).
        let occ = self.lane_occupancy(g);
        for list in &occ {
            for w in list.windows(2).rev() {
                let (lead_rear, lead_v) = {
                    let l = &self.vehicles[w[1]];
                    (l.s - l.length() - 0.2, l.v)
                };
                let f = &mut self.vehicles[w[0]];
                if f.s > lead_rear {
                    f.s = lead_rear;
                    f.v = f.v.min(lead_v);
                }
            }
        }
        // Safety only moves followers back behind their leaders: the order holds.
        self.occ = occ;
        self.occ_ok = true;
        self.lap(4, &mut clock);
    }
}

/// Whether a vehicle of `kind` may use lane `l`.
pub fn allowed(l: &isopolis_network::Lane, kind: VehicleKind) -> bool {
    l.mode == LaneMode::Car
        && match l.restriction {
            LaneRestriction::None => true,
            LaneRestriction::BusOnly => false,
            LaneRestriction::NoTrucks => kind != VehicleKind::Truck,
        }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec2;
    use isopolis_geom::Cell;
    use isopolis_network::{HalfPos, NetworkGeometry, Piece, RoadCatalog, RoadNetwork, Shape};
    use isopolis_network::{JunctionControl, LegControl};

    /// Grid of `preset` roads with blocks of 6 cells, optionally forcing one junction control.
    fn grid_with(preset: &str, control: Option<JunctionControl>) -> LaneGraph {
        let cat = RoadCatalog::builtin();
        let id = cat.preset_id(preset).unwrap();
        let w = cat.base_of(id).width;
        let mut net = RoadNetwork::new();
        for i in [0, 6, 12, 18] {
            // Width-1 roads run through cell centers (odd), width-2 along cell edges (even).
            let c = 2 * i + if w == 1 { 1 } else { 2 };
            let h = |a: (i32, i32), b: (i32, i32)| Piece {
                a: HalfPos::new(a.0, a.1),
                b: HalfPos::new(b.0, b.1),
                shape: Shape::Straight,
            };
            let lo = if w == 1 { 1 } else { 2 };
            let hi = 2 * 18 + lo;
            net.add_pieces(&[h((lo, c), (hi, c))], id, |_: Vec2| 0.0).unwrap();
            net.add_pieces(&[h((c, lo), (c, hi))], id, |_: Vec2| 0.0).unwrap();
        }
        if let Some(ctl) = control {
            let nodes: Vec<_> = net.nodes().map(|(n, _)| n).collect();
            for n in nodes {
                net.rules.edit_junction(n, |j| j.control = Some(ctl));
            }
        }
        let geom = NetworkGeometry::build(&net, &cat);
        LaneGraph::build(&net, &cat, &geom)
    }

    fn grid() -> LaneGraph {
        grid_with("street", None)
    }

    /// Random trips every `every` steps for `steps` steps; checks for overlaps.
    fn run_flow(g: &LaneGraph, every: u32, steps: u32, seed: u64) -> Traffic {
        let mut t = Traffic::new();
        let mut rng = isopolis_geom::Rng::new(seed);
        let seg_lanes: Vec<LaneId> =
            (0..g.lanes.len() as u32).filter(|&l| !g.lane(l).is_connector() && g.lane(l).mode == LaneMode::Car).collect();
        for step in 0..steps {
            if step % every == 0 {
                let a = seg_lanes[rng.below(seg_lanes.len() as u64) as usize];
                let b = seg_lanes[rng.below(seg_lanes.len() as u64) as usize];
                t.try_spawn(g, a, 5.0, b, VehicleKind::Car, 0, 0.9);
            }
            let before: Vec<(u32, Option<LaneId>)> = t.vehicles.iter().map(|v| (v.id, v.reserved)).collect();
            t.step(g, 0.1);
            // Nobody enters on red.
            for v in &t.vehicles {
                let Some(r) = v.reserved else { continue };
                if before.iter().any(|(id, was)| *id == v.id && was.is_some()) {
                    continue;
                }
                let LaneKind::Connector { junction, .. } = g.lane(r).kind else {
                    continue;
                };
                let j = &g.junctions[junction as usize];
                let leg = j.conn_leg[j.local(r).unwrap()];
                let LaneKind::Connector { turn, .. } = g.lane(r).kind else { unreachable!() };
                let clearing = turn & (LEFT | UTURN) != 0 && j.signal.as_ref().is_some_and(|p| left_may_clear(p, leg, t.time));
                assert!(
                    t.light(g, junction, leg) != Some(Light::Red) || clearing,
                    "entered on red at step {step} (turn {turn}, light 8 s ago {:?}): {v:?}",
                    j.signal.as_ref().map(|p| p.light(leg, t.time - LEFT_CLEARANCE))
                );
            }
            // No two vehicles on the same lane overlap.
            let occ = t.lane_occupancy(g);
            for list in occ {
                for w in list.windows(2) {
                    let (a, b) = (&t.vehicles[w[0]], &t.vehicles[w[1]]);
                    assert!(b.s - b.length() - a.s > -0.5, "overlap at step {step}: {a:?} {b:?}");
                }
            }
        }
        eprintln!("stats: {:?}, active {}", t.stats, t.len());
        t
    }

    #[test]
    fn single_vehicle_arrives() {
        let g = grid();
        let mut t = Traffic::new();
        let (from, s) = g.lanes_at(Cell::new(3, 0))[0];
        let (to, _) = g.lanes_at(Cell::new(15, 18))[0];
        t.try_spawn(&g, from, s, to, VehicleKind::Car, 0, 1.0).expect("spawn");
        for _ in 0..3000 {
            t.step(&g, 0.1);
        }
        assert_eq!(t.stats.arrived, 1);
        assert!(t.is_empty());
    }

    #[test]
    fn uncontrolled_grid_flows() {
        let t = run_flow(&grid_with("street", Some(JunctionControl::Uncontrolled)), 5, 6000, 7);
        assert!(t.stats.arrived > 400 && t.stats.arrived * 10 > t.stats.spawned * 7, "traffic should flow: {:?}", t.stats);
        assert!(t.stats.removed_stuck * 20 < t.stats.arrived, "little gridlock: {:?}", t.stats);
    }

    #[test]
    fn all_way_stop_grid_flows() {
        let g = grid();
        assert!(g.junctions.iter().any(|j| j.control == JunctionControl::AllWayStop));
        let t = run_flow(&g, 15, 6000, 7);
        assert!(t.stats.arrived > 200 && t.stats.arrived * 10 > t.stats.spawned * 7, "traffic should flow: {:?}", t.stats);
        assert!(t.stats.removed_stuck * 20 < t.stats.arrived, "little gridlock: {:?}", t.stats);
    }

    #[test]
    fn signalised_avenues_flow_and_change_lanes() {
        let g = grid_with("boulevard", None);
        assert!(g.junctions.iter().any(|j| j.control == JunctionControl::Signals && j.signal.is_some()));
        let t = run_flow(&g, 10, 6000, 11);
        assert!(t.stats.arrived > 300 && t.stats.arrived * 10 > t.stats.spawned * 7, "traffic should flow: {:?}", t.stats);
        assert!(t.stats.removed_stuck * 20 < t.stats.arrived, "little gridlock: {:?}", t.stats);
        assert!(t.stats.lane_changes > 50, "vehicles change lanes to reach turn lanes: {:?}", t.stats);
    }

    #[test]
    fn stop_sign_means_full_stop() {
        // T junction: the stem (from the south) stops, the through road has priority.
        let cat = RoadCatalog::builtin();
        let street = cat.preset_id("street").unwrap();
        let mut net = RoadNetwork::new();
        let h =
            |a: (i32, i32), b: (i32, i32)| Piece { a: HalfPos::new(a.0, a.1), b: HalfPos::new(b.0, b.1), shape: Shape::Straight };
        net.add_pieces(&[h((1, 21), (41, 21))], street, |_: Vec2| 0.0).unwrap();
        net.add_pieces(&[h((21, 1), (21, 21))], street, |_: Vec2| 0.0).unwrap();
        let geom = NetworkGeometry::build(&net, &cat);
        let g = LaneGraph::build(&net, &cat, &geom);
        let j = g.junctions.iter().find(|j| j.legs.len() == 3).unwrap();
        assert_eq!(j.control, JunctionControl::Stop);
        let stem = j.legs.iter().find(|l| l.control == LegControl::Stop).expect("stem stops");
        assert_eq!(j.legs.iter().filter(|l| l.control == LegControl::Priority).count(), 2);
        let from = stem.incoming[0];
        let (to, _) = g.lanes_at(Cell::new(18, 10))[0];
        let mut t = Traffic::new();
        t.try_spawn(&g, from, 5.0, to, VehicleKind::Car, 0, 1.0).expect("spawn");
        let mut min_v = f32::MAX;
        for _ in 0..2000 {
            t.step(&g, 0.1);
            if let Some(v) = t.vehicles.first()
                && v.lane() == from
                && g.lane(from).length() - v.s < 4.0
            {
                min_v = min_v.min(v.v);
            }
        }
        assert_eq!(t.stats.arrived, 1);
        assert!(min_v < 0.3, "stopped at the line (min speed {min_v})");
    }
}
