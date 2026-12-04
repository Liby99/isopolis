//! Microscopic traffic: vehicles on the lane graph.
//!
//! * Car-following with the Intelligent Driver Model (IDM).
//! * Leaders are found across lane boundaries along each vehicle's route.
//! * Junctions use reservations: a vehicle at the front of its lane may enter a
//!   connector only if no conflicting connector is reserved and the exit lane
//!   has room ("don't block the box"). Otherwise it stops at the stop line.
//!
//! Deterministic: vehicles are processed in id order and stored sorted by id.

use glam::Vec3;
use isopolis_network::{LaneGraph, LaneId, route};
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
        if mid >= 0.0 || self.idx == 0 {
            lane.path.sample(mid.max(0.0))
        } else {
            // Rear half is still on the previous lane.
            let prev = g.lane(self.route[self.idx - 1]);
            prev.path.sample(prev.length() + mid)
        }
    }
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct TrafficStats {
    pub spawned: u64,
    pub arrived: u64,
    pub removed_stuck: u64,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Traffic {
    pub vehicles: Vec<Vehicle>,
    next_id: u32,
    /// Reservation count per lane (non-zero only for connectors).
    reservations: Vec<u16>,
    pub stats: TrafficStats,
}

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
        let path = route(g, from, to)?;
        let len = kind.length();
        let s = s.clamp(len, g.lane(from).length().max(len));
        let clearance = |v: &Vehicle| len + v.length() + 4.0;
        let blocked = self.vehicles.iter().any(|v| {
            if v.lane() == from {
                return (v.s - s).abs() < clearance(v);
            }
            // Vehicles up to two lanes upstream that are about to arrive on `from`.
            let mut dist = g.lane(v.lane()).length() - v.s;
            for j in (v.idx + 1)..(v.idx + 3).min(v.route.len()) {
                if v.route[j] == from {
                    return dist + s < clearance(v) + 10.0;
                }
                dist += g.lane(v.route[j]).length();
            }
            false
        });
        if blocked {
            return None;
        }
        let id = self.next_id;
        self.next_id += 1;
        self.vehicles.push(Vehicle { id, kind, variant, route: path, idx: 0, s, v: 0.0, desire, reserved: None, waited: 0.0 });
        self.stats.spawned += 1;
        Some(id)
    }

    fn can_enter(&self, g: &LaneGraph, occ: &[Vec<usize>], conn: LaneId, my_len: f32) -> bool {
        let lane = g.lane(conn);
        let isopolis_network::LaneKind::Connector { junction, to, .. } = lane.kind else { return true };
        let j = &g.junctions[junction as usize];
        let local = j.connectors.iter().position(|&c| c == conn).expect("connector in junction");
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

    /// Advance all vehicles by `dt` seconds.
    pub fn step(&mut self, g: &LaneGraph, dt: f32) {
        if self.reservations.len() != g.lanes.len() {
            self.reservations = vec![0; g.lanes.len()];
        }
        let occ = self.lane_occupancy(g);

        // 1. Reservations, in id order. Only the front vehicle of each lane may request.
        for i in 0..self.vehicles.len() {
            let v = &self.vehicles[i];
            if v.reserved.is_some() || v.idx + 1 >= v.route.len() {
                continue;
            }
            let lane = v.lane();
            let next = v.route[v.idx + 1];
            if !g.lane(next).is_connector() {
                continue;
            }
            let is_front = occ[lane as usize].last() == Some(&i);
            let dist = g.lane(lane).length() - v.s;
            if is_front && dist < REQUEST_DIST && self.can_enter(g, &occ, next, v.length()) {
                self.reservations[next as usize] += 1;
                self.vehicles[i].reserved = Some(next);
            }
        }

        // 2. Accelerations from the current state (Jacobi update ⇒ order-independent).
        let mut acc = vec![0.0f32; self.vehicles.len()];
        for (i, v) in self.vehicles.iter().enumerate() {
            let lane = g.lane(v.lane());
            let mut v0 = lane.speed_limit * v.desire;
            let mut gap = f32::INFINITY;
            let mut dv = 0.0;
            // Leader on the same lane.
            let list = &occ[v.lane() as usize];
            let pos = list.iter().position(|&k| k == i).expect("vehicle listed");
            if let Some(&k) = list.get(pos + 1) {
                let l = &self.vehicles[k];
                gap = l.s - l.length() - v.s;
                dv = v.v - l.v;
            } else {
                // Look ahead along the route.
                let mut dist = lane.length() - v.s;
                let mut j = v.idx + 1;
                while j < v.route.len() && dist < 120.0 {
                    let nl = v.route[j];
                    let next_lane = g.lane(nl);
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
            acc[i] = idm(v.v, v0, gap, dv);
        }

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
                if g.lane(next).is_connector() && v.reserved != Some(next) {
                    v.s = len;
                    v.v = 0.0;
                    break;
                }
                // Leaving a connector releases its reservation.
                if g.lane(v.lane()).is_connector()
                    && let Some(r) = v.reserved.take() {
                        self.reservations[r as usize] -= 1;
                    }
                v.s -= len;
                v.idx += 1;
            }
            if keep[i] && v.waited > MAX_WAIT {
                keep[i] = false;
                self.stats.removed_stuck += 1;
            }
            if !keep[i]
                && let Some(r) = v.reserved.take() {
                    self.reservations[r as usize] -= 1;
                }
        }
        let mut k = keep.into_iter();
        self.vehicles.retain(|_| k.next().unwrap());

        // 4. Safety: never let a follower overlap its leader on the same lane
        //    (guards against integration overshoot with large time steps).
        let occ = self.lane_occupancy(g);
        for list in occ {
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
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec2;
    use isopolis_geom::Cell;
    use isopolis_network::{HalfPos, NetworkGeometry, Piece, RoadCatalog, RoadNetwork, Shape};

    /// Street grid with blocks of 6 cells (lines through cell centers 0, 6, 12, 18).
    fn grid() -> LaneGraph {
        let cat = RoadCatalog::builtin();
        let street = cat.preset_id("street").unwrap();
        let mut net = RoadNetwork::new();
        for i in [0, 6, 12, 18] {
            let c = 2 * i + 1;
            let h = |a: (i32, i32), b: (i32, i32)| Piece { a: HalfPos::new(a.0, a.1), b: HalfPos::new(b.0, b.1), shape: Shape::Straight };
            net.add_pieces(&[h((1, c), (37, c))], street, |_: Vec2| 0.0).unwrap();
            net.add_pieces(&[h((c, 1), (c, 37))], street, |_: Vec2| 0.0).unwrap();
        }
        let geom = NetworkGeometry::build(&net, &cat);
        LaneGraph::build(&net, &cat, &geom)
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
    fn many_vehicles_flow_without_overlap() {
        let g = grid();
        let mut t = Traffic::new();
        let mut rng = isopolis_geom::Rng::new(7);
        let seg_lanes: Vec<LaneId> =
            (0..g.lanes.len() as u32).filter(|&l| !g.lane(l).is_connector()).collect();
        for step in 0..6000 {
            if step % 5 == 0 {
                let a = seg_lanes[rng.below(seg_lanes.len() as u64) as usize];
                let b = seg_lanes[rng.below(seg_lanes.len() as u64) as usize];
                t.try_spawn(&g, a, 5.0, b, VehicleKind::Car, 0, 0.9);
            }
            t.step(&g, 0.1);
            // No two vehicles on the same lane overlap.
            let occ = t.lane_occupancy(&g);
            for list in occ {
                for w in list.windows(2) {
                    let (a, b) = (&t.vehicles[w[0]], &t.vehicles[w[1]]);
                    assert!(b.s - b.length() - a.s > -0.5, "overlap at step {step}: {a:?} {b:?}");
                }
            }
        }
        eprintln!("stats: {:?}, active {}", t.stats, t.len());
        assert!(t.stats.arrived > 400 && t.stats.arrived * 10 > t.stats.spawned * 7, "traffic should flow: {:?}", t.stats);
        assert!(t.stats.removed_stuck * 20 < t.stats.arrived, "little gridlock: {:?}", t.stats);
    }
}
