//! A* routing over the lane graph (cost = free-flow travel time).

use crate::{LaneGraph, LaneId};
use std::cmp::Reverse;
use std::collections::BinaryHeap;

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
    let goal = g.lane(to).path.points[0];
    let h = |l: LaneId| g.lane(l).path.points.last().unwrap().distance(goal) / MAX_SPEED;
    let mut best = vec![f32::INFINITY; n];
    let mut prev = vec![u32::MAX; n];
    // Keys: positive floats compare correctly through their bit patterns.
    let mut open = BinaryHeap::new();
    best[from as usize] = 0.0;
    open.push(Reverse((h(from).to_bits(), from)));
    while let Some(Reverse((_, l))) = open.pop() {
        if l == to {
            let mut path = vec![to];
            let mut c = to;
            while c != from {
                c = prev[c as usize];
                path.push(c);
            }
            path.reverse();
            return Some(path);
        }
        let lane = g.lane(l);
        let g_here = best[l as usize];
        let time = |x: &crate::Lane| x.length() / x.speed_limit.max(1.0);
        let changes = lane.left.into_iter().chain(lane.right).map(|nx| (nx, g_here - time(lane) + LANE_CHANGE_COST));
        let follows = lane.next.iter().map(|&nx| (nx, g_here));
        for (nx, base) in follows.chain(changes) {
            let next = g.lane(nx);
            if !allow(next) {
                continue;
            }
            let cost = base + time(next);
            if cost < best[nx as usize] {
                best[nx as usize] = cost;
                prev[nx as usize] = l;
                open.push(Reverse(((cost + h(nx)).to_bits(), nx)));
            }
        }
    }
    None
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
