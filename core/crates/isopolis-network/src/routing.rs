//! A* routing over the lane graph (cost = free-flow travel time).
//!
//! Long routes are found in two passes: first over the [`RoadGraph`] (one node
//! per segment direction), then over lanes restricted to that corridor. If the
//! corridor has no allowed lane path (lane restrictions), the full lane graph
//! is searched.

use crate::{LaneGraph, LaneId, LaneKind, LaneMode};
use glam::Vec3;
use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap};

const MAX_SPEED: f32 = 17.0;
/// Extra cost (s) of a lane change.
pub const LANE_CHANGE_COST: f32 = 4.0;

/// Shortest-time route from lane `from` to lane `to`, inclusive of both, over
/// any lane. See [`route_with`].
pub fn route(g: &LaneGraph, from: LaneId, to: LaneId) -> Option<Vec<LaneId>> {
    route_with(g, from, to, |_| true)
}

/// Shortest-time route over lanes accepted by `allow`. Consecutive route
/// entries are either `next` links or lane changes to a sibling lane (which
/// replaces the rest of the current lane). Deterministic: ties are broken by lane id.
pub fn route_with(g: &LaneGraph, from: LaneId, to: LaneId, allow: impl Fn(&crate::Lane) -> bool) -> Option<Vec<LaneId>> {
    let n = g.lanes.len();
    if from as usize >= n || to as usize >= n {
        return None;
    }
    if from == to {
        return Some(vec![from]);
    }
    let rg = &g.roads;
    let (a, b) = (rg.node_of(from), rg.node_of(to));
    if let (Some(a), Some(b)) = (a, b)
        && a != b
        && let Some(corridor) = ROAD_SCRATCH.with_borrow_mut(|sc| sc.search(rg, a, b))
    {
        let has = |n: u32| corridor.binary_search(&n).is_ok();
        let inside = |id: LaneId, l: &crate::Lane| match l.kind {
            LaneKind::Segment { .. } => has(rg.lane_node[id as usize]),
            LaneKind::Connector { from, to, .. } => has(rg.lane_node[from as usize]) && has(rg.lane_node[to as usize]),
        };
        let found = SCRATCH.with_borrow_mut(|sc| sc.search(g, from, to, &|id, l: &crate::Lane| inside(id, l) && allow(l)));
        if found.is_some() {
            return found;
        }
    }
    SCRATCH.with_borrow_mut(|sc| sc.search(g, from, to, &|_, l: &crate::Lane| allow(l)))
}

/// Coarse routing graph: one node per (segment, direction) carrying car lanes,
/// linked where a car connector joins them. Derived from the lane graph.
#[derive(Clone, Debug, Default)]
pub struct RoadGraph {
    /// Node of each lane (car segment lanes only; `u32::MAX` otherwise).
    pub lane_node: Vec<u32>,
    pub nodes: Vec<RoadNode>,
    /// Highest speed (m/s), for the heuristic.
    pub vmax: f32,
}

#[derive(Clone, Debug)]
pub struct RoadNode {
    pub end: Vec3,
    /// Free-flow travel time (s) of the fastest lane.
    pub time: f32,
    /// Successors with the cost (s) of getting onto them: the junction
    /// movement's travel time plus a turn penalty.
    pub next: Vec<(u32, f32)>,
}

/// Extra routing cost (s) of a movement: drivers prefer going straight.
fn turn_penalty(turn: crate::Arrows) -> f32 {
    use crate::rules::{LEFT, RIGHT, UTURN};
    if turn & UTURN != 0 {
        12.0
    } else if turn & LEFT != 0 {
        6.0
    } else if turn & RIGHT != 0 {
        3.0
    } else {
        0.0
    }
}

impl RoadGraph {
    pub fn build(g: &LaneGraph) -> Self {
        let mut ids: BTreeMap<(crate::SegmentId, bool), u32> = BTreeMap::new();
        let mut lane_node = vec![u32::MAX; g.lanes.len()];
        let mut nodes: Vec<RoadNode> = vec![];
        for (i, l) in g.lanes.iter().enumerate() {
            if l.mode != LaneMode::Car {
                continue;
            }
            if let LaneKind::Segment { segment, forward, .. } = l.kind {
                let id = *ids.entry((segment, forward)).or_insert_with(|| {
                    nodes.push(RoadNode { end: Vec3::ZERO, time: f32::INFINITY, next: vec![] });
                    nodes.len() as u32 - 1
                });
                lane_node[i] = id;
                let n = &mut nodes[id as usize];
                n.time = n.time.min(l.length() / l.speed_limit.max(1.0));
                n.end = *l.path.points.last().unwrap();
            }
        }
        for (i, l) in g.lanes.iter().enumerate() {
            let a = lane_node[i];
            if a == u32::MAX {
                continue;
            }
            for &c in &l.next {
                let conn = g.lane(c);
                let (targets, cost): (&[LaneId], f32) = match conn.kind {
                    LaneKind::Connector { turn, .. } => {
                        (&conn.next, conn.length() / conn.speed_limit.max(1.0) + turn_penalty(turn))
                    }
                    LaneKind::Segment { .. } => (std::slice::from_ref(&c), 0.0),
                };
                for &t in targets {
                    let b = lane_node[t as usize];
                    if b == u32::MAX || b == a {
                        continue;
                    }
                    let next = &mut nodes[a as usize].next;
                    match next.iter_mut().find(|(n, _)| *n == b) {
                        Some((_, c0)) => *c0 = c0.min(cost),
                        None => next.push((b, cost)),
                    }
                }
            }
        }
        for n in &mut nodes {
            n.next.sort_unstable_by_key(|x| x.0);
        }
        RoadGraph { lane_node, nodes, vmax: g.lanes.iter().map(|l| l.speed_limit).fold(1.0, f32::max) }
    }

    fn node_of(&self, l: LaneId) -> Option<u32> {
        self.lane_node.get(l as usize).copied().filter(|&n| n != u32::MAX)
    }
}

#[derive(Default)]
struct RoadScratch {
    best: Vec<f32>,
    prev: Vec<u32>,
    stamp: Vec<u32>,
    search: u32,
    open: BinaryHeap<Reverse<(u32, u32, u32)>>,
}

impl RoadScratch {
    /// Nodes of the fastest road path from `a` to `b` (sorted, for membership tests).
    fn search(&mut self, rg: &RoadGraph, a: u32, b: u32) -> Option<Vec<u32>> {
        let n = rg.nodes.len();
        if self.stamp.len() < n {
            self.best.resize(n, 0.0);
            self.prev.resize(n, 0);
            self.stamp.resize(n, 0);
        }
        self.search = self.search.wrapping_add(1).max(1);
        let id = self.search;
        let goal = rg.nodes[b as usize].end;
        let h = |x: u32| rg.nodes[x as usize].end.distance(goal) / rg.vmax;
        self.open.clear();
        self.best[a as usize] = 0.0;
        self.stamp[a as usize] = id;
        self.open.push(Reverse((h(a).to_bits(), h(a).to_bits(), a)));
        while let Some(Reverse((key, _, x))) = self.open.pop() {
            if x == b {
                let mut path = vec![b];
                let mut c = b;
                while c != a {
                    c = self.prev[c as usize];
                    path.push(c);
                }
                path.sort_unstable();
                return Some(path);
            }
            let gx = self.best[x as usize];
            if f32::from_bits(key) > gx + h(x) + 1e-3 {
                continue;
            }
            for &(y, step) in &rg.nodes[x as usize].next {
                let cost = gx + step + rg.nodes[y as usize].time;
                let k = y as usize;
                if self.stamp[k] != id || cost < self.best[k] {
                    self.stamp[k] = id;
                    self.best[k] = cost;
                    self.prev[k] = x;
                    let hy = h(y);
                    self.open.push(Reverse(((cost + hy).to_bits(), hy.to_bits(), y)));
                }
            }
        }
        None
    }
}

/// Per-thread search buffers, reused across searches: entries are valid only
/// when their stamp equals the current search's, so nothing is cleared.
#[derive(Default)]
struct Scratch {
    best: Vec<f32>,
    prev: Vec<u32>,
    stamp: Vec<u32>,
    search: u32,
    open: BinaryHeap<Reverse<(u32, u32, LaneId)>>,
}

thread_local! {
    /// Lanes expanded by searches on this thread (diagnostics).
    pub static EXPANDED: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
    static SCRATCH: std::cell::RefCell<Scratch> = std::cell::RefCell::new(Scratch::default());
    static ROAD_SCRATCH: std::cell::RefCell<RoadScratch> = std::cell::RefCell::new(RoadScratch::default());
}

impl Scratch {
    fn search(
        &mut self,
        g: &LaneGraph,
        from: LaneId,
        to: LaneId,
        allow: &impl Fn(LaneId, &crate::Lane) -> bool,
    ) -> Option<Vec<LaneId>> {
        let n = g.lanes.len();
        if self.stamp.len() < n {
            self.best.resize(n, 0.0);
            self.prev.resize(n, 0);
            self.stamp.resize(n, 0);
        }
        self.search = self.search.wrapping_add(1);
        if self.search == 0 {
            self.stamp.iter_mut().for_each(|s| *s = 0);
            self.search = 1;
        }
        let id = self.search;
        let goal = g.lane(to).path.points[0];
        let vmax = if g.max_speed > 0.0 { g.max_speed } else { MAX_SPEED };
        let h = |l: LaneId| g.lane(l).path.points.last().unwrap().distance(goal) / vmax;
        self.open.clear();
        self.best[from as usize] = 0.0;
        self.stamp[from as usize] = id;
        // Keys: positive floats compare correctly through their bit patterns.
        // Equal-cost ties go to the entry nearest the goal (fewer expansions on grids).
        self.open.push(Reverse((h(from).to_bits(), h(from).to_bits(), from)));
        let mut expanded = 0u32;
        while let Some(Reverse((key, _, l))) = self.open.pop() {
            expanded += 1;
            if l == to {
                EXPANDED.with(|e| e.set(e.get() + expanded as u64));
                let mut path = vec![to];
                let mut c = to;
                while c != from {
                    c = self.prev[c as usize];
                    path.push(c);
                }
                path.reverse();
                return Some(path);
            }
            let lane = g.lane(l);
            let g_here = self.best[l as usize];
            // Skip stale heap entries.
            if f32::from_bits(key) > g_here + h(l) + 1e-3 {
                continue;
            }
            let time = |x: &crate::Lane| x.length() / x.speed_limit.max(1.0);
            let changes = lane.left.into_iter().chain(lane.right).map(|nx| (nx, g_here - time(lane) + LANE_CHANGE_COST));
            let follows = lane.next.iter().map(|&nx| (nx, g_here));
            for (nx, base) in follows.chain(changes) {
                let next = g.lane(nx);
                if !allow(nx, next) {
                    continue;
                }
                let cost = base + time(next);
                let k = nx as usize;
                if self.stamp[k] != id || cost < self.best[k] {
                    self.stamp[k] = id;
                    self.best[k] = cost;
                    self.prev[k] = l;
                    let hn = h(nx);
                    self.open.push(Reverse(((cost + hn).to_bits(), hn.to_bits(), nx)));
                }
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{HalfPos, NetworkGeometry, Piece, RoadCatalog, RoadNetwork, Shape};
    use glam::Vec2;
    use isopolis_geom::Cell;

    #[test]
    fn routes_around_a_grid() {
        let cat = RoadCatalog::builtin();
        let street = cat.preset_id("street").unwrap();
        let mut net = RoadNetwork::new();
        let flat = |_: Vec2| 5.0;
        for i in [1, 13, 25] {
            net.add_pieces(&[Piece { a: HalfPos::new(1, i), b: HalfPos::new(25, i), shape: Shape::Straight }], street, flat)
                .unwrap();
            net.add_pieces(&[Piece { a: HalfPos::new(i, 1), b: HalfPos::new(i, 25), shape: Shape::Straight }], street, flat)
                .unwrap();
        }
        let geom = NetworkGeometry::build(&net, &cat);
        let g = LaneGraph::build(&net, &cat, &geom);
        let (from, _) = g.lanes_at(Cell::new(3, 0))[0];
        let (to, _) = g.lanes_at(Cell::new(9, 12))[0];
        let path = route(&g, from, to).expect("connected grid");
        assert_eq!(path[0], from);
        assert_eq!(*path.last().unwrap(), to);
        for w in path.windows(2) {
            assert!(g.lane(w[0]).next.contains(&w[1]) || g.lane(w[0]).is_sibling(w[1]));
        }
    }
}
