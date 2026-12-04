//! A* routing over the lane graph (cost = free-flow travel time).

use crate::{LaneGraph, LaneId};
use std::cmp::Reverse;
use std::collections::BinaryHeap;

const MAX_SPEED: f32 = 17.0;

/// Shortest-time route from lane `from` to lane `to`, inclusive of both.
/// Deterministic: ties are broken by lane id.
pub fn route(g: &LaneGraph, from: LaneId, to: LaneId) -> Option<Vec<LaneId>> {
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
        for &nx in &lane.next {
            let next = g.lane(nx);
            let cost = g_here + next.length() / next.speed_limit.max(1.0);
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
    use crate::{RoadGraph, RoadKind};
    use isopolis_geom::{Cell, CellRect};

    #[test]
    fn routes_around_a_grid() {
        let b = CellRect::from_corners(Cell::new(0, 0), Cell::new(31, 31));
        let mut r = RoadGraph::new();
        for i in [0, 8, 16] {
            r.add_road(Cell::new(0, i), Cell::new(16, i), RoadKind::Street, b).unwrap();
            r.add_road(Cell::new(i, 0), Cell::new(i, 16), RoadKind::Street, b).unwrap();
        }
        let g = LaneGraph::build(&r, |_| 0.0);
        let (from, _) = g.lanes_at(Cell::new(4, 0))[0];
        let (to, _) = g.lanes_at(Cell::new(12, 16))[0];
        let path = route(&g, from, to).expect("connected grid");
        assert_eq!(path[0], from);
        assert_eq!(*path.last().unwrap(), to);
        for w in path.windows(2) {
            assert!(g.lane(w[0]).next.contains(&w[1]));
        }
    }
}
