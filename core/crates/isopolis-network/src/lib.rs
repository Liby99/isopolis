//! Transport networks on the grid.
//!
//! * [`RoadGraph`] — persistent state: undirected unit edges between a cell and
//!   one of its 8 neighbours, each with a [`RoadKind`].
//! * [`LaneGraph`] — derived state rebuilt from the road graph: junctions,
//!   straight segments, directed lanes (polylines in 3D), connector lanes
//!   through junctions and their conflict sets.
//! * [`route`] — A* routing over the lane graph.

mod lanes;
mod routing;

pub use lanes::{Junction, Lane, LaneGraph, LaneId, LaneKind, Polyline, Segment};
pub use routing::route;

use isopolis_geom::{Cell, CellRect, Dir8};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Road type. Determines lanes, speed and junction size.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum RoadKind {
    /// Two-lane street (one lane per direction).
    Street,
    /// Four-lane avenue (two lanes per direction).
    Avenue,
}

impl RoadKind {
    pub fn lanes_per_direction(self) -> usize {
        match self {
            RoadKind::Street => 1,
            RoadKind::Avenue => 2,
        }
    }

    /// Speed limit in m/s.
    pub fn speed_limit(self) -> f32 {
        match self {
            RoadKind::Street => 13.9,
            RoadKind::Avenue => 16.7,
        }
    }

    /// Paved width in meters.
    pub fn width(self) -> f32 {
        match self {
            RoadKind::Street => 8.0,
            RoadKind::Avenue => 14.0,
        }
    }

    /// Lateral offset of lane `i` (0 = inner lane next to the centerline) from the centerline.
    pub fn lane_offset(self, i: usize) -> f32 {
        1.75 + 3.5 * i as f32
    }

    /// Construction cost per edge step.
    pub fn cost_per_step(self) -> i64 {
        match self {
            RoadKind::Street => 100,
            RoadKind::Avenue => 250,
        }
    }
}

#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum NetworkError {
    #[error("road start and end are the same cell")]
    ZeroLength,
    #[error("cell {0:?} is outside the map")]
    OutOfBounds(Cell),
    #[error("diagonal road at {0:?} would cross another diagonal without a junction")]
    DiagonalCrossing(Cell),
}

/// Canonical key of an undirected unit edge: `(cell, dir)` with `dir` in E, NE, N, NW.
pub type EdgeKey = (Cell, Dir8);

pub fn edge_key(c: Cell, d: Dir8) -> EdgeKey {
    if d.index() < 4 { (c, d) } else { (c.step(d), d.opposite()) }
}

/// The diagonal edge that would cross `key` (only meaningful for diagonal keys).
fn crossing_diagonal(key: EdgeKey) -> Option<EdgeKey> {
    let (c, d) = key;
    match d {
        Dir8::NE => Some(edge_key(c.step(Dir8::E), Dir8::NW)),
        Dir8::NW => Some(edge_key(c.step(Dir8::W), Dir8::NE)),
        _ => None,
    }
}

/// Persistent road network state.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct RoadGraph {
    edges: BTreeMap<EdgeKey, RoadKind>,
}

impl RoadGraph {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn edge_count(&self) -> usize {
        self.edges.len()
    }

    pub fn edges(&self) -> impl Iterator<Item = (EdgeKey, RoadKind)> + '_ {
        self.edges.iter().map(|(k, v)| (*k, *v))
    }

    pub fn edge(&self, c: Cell, d: Dir8) -> Option<RoadKind> {
        self.edges.get(&edge_key(c, d)).copied()
    }

    /// Roads leaving `c`, in direction order.
    pub fn neighbors(&self, c: Cell) -> impl Iterator<Item = (Dir8, RoadKind)> + '_ {
        Dir8::ALL.into_iter().filter_map(move |d| self.edge(c, d).map(|k| (d, k)))
    }

    pub fn degree(&self, c: Cell) -> usize {
        self.neighbors(c).count()
    }

    pub fn is_road_cell(&self, c: Cell) -> bool {
        self.degree(c) > 0
    }

    /// All cells touched by at least one road, sorted.
    pub fn road_cells(&self) -> Vec<Cell> {
        let mut v: Vec<Cell> = self.edges.keys().flat_map(|&(c, d)| [c, c.step(d)]).collect();
        v.sort();
        v.dedup();
        v
    }

    /// Octilinear path from `from` to `to`: a diagonal run followed by a straight run.
    pub fn octilinear_path(from: Cell, to: Cell) -> Vec<Cell> {
        let (dx, dy) = (to.x - from.x, to.y - from.y);
        let (ax, ay) = (dx.abs(), dy.abs());
        let diag = ax.min(ay);
        let straight = ax.max(ay) - diag;
        let mut path = vec![from];
        let mut c = from;
        if diag > 0 {
            let d = Dir8::from_offset(dx, dy).expect("non-zero");
            for _ in 0..diag {
                c = c.step(d);
                path.push(c);
            }
        }
        if straight > 0 {
            let d = if ax > ay { Dir8::from_offset(dx, 0) } else { Dir8::from_offset(0, dy) }.expect("non-zero");
            for _ in 0..straight {
                c = c.step(d);
                path.push(c);
            }
        }
        path
    }

    /// Validate a road from `from` to `to` and return the unit edges it would add
    /// (edges that already exist are included; their kind would be overwritten).
    pub fn plan_road(&self, from: Cell, to: Cell, bounds: CellRect) -> Result<Vec<EdgeKey>, NetworkError> {
        if from == to {
            return Err(NetworkError::ZeroLength);
        }
        for c in [from, to] {
            if !bounds.contains(c) {
                return Err(NetworkError::OutOfBounds(c));
            }
        }
        let path = Self::octilinear_path(from, to);
        let mut keys = Vec::with_capacity(path.len() - 1);
        for w in path.windows(2) {
            let d = Dir8::from_offset(w[1].x - w[0].x, w[1].y - w[0].y).expect("adjacent");
            let key = edge_key(w[0], d);
            if let Some(cross) = crossing_diagonal(key)
                && self.edges.contains_key(&cross) {
                    return Err(NetworkError::DiagonalCrossing(w[0]));
                }
            keys.push(key);
        }
        Ok(keys)
    }

    /// Add a road. Returns the number of newly created edges.
    pub fn add_road(&mut self, from: Cell, to: Cell, kind: RoadKind, bounds: CellRect) -> Result<usize, NetworkError> {
        let keys = self.plan_road(from, to, bounds)?;
        let mut added = 0;
        for k in keys {
            if self.edges.insert(k, kind).is_none() {
                added += 1;
            }
        }
        Ok(added)
    }

    pub fn insert_edge(&mut self, key: EdgeKey, kind: RoadKind) -> Option<RoadKind> {
        self.edges.insert(edge_key(key.0, key.1), kind)
    }

    pub fn remove_edge(&mut self, key: EdgeKey) -> Option<RoadKind> {
        self.edges.remove(&edge_key(key.0, key.1))
    }

    /// Remove every edge touching a cell inside `rect`. Returns removed edges.
    pub fn remove_in_rect(&mut self, rect: CellRect) -> Vec<(EdgeKey, RoadKind)> {
        let doomed: Vec<EdgeKey> =
            self.edges.keys().filter(|&&(c, d)| rect.contains(c) || rect.contains(c.step(d))).copied().collect();
        doomed.into_iter().map(|k| (k, self.edges.remove(&k).expect("present"))).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bounds() -> CellRect {
        CellRect::from_corners(Cell::new(0, 0), Cell::new(63, 63))
    }

    #[test]
    fn octilinear_path_shapes() {
        let p = RoadGraph::octilinear_path(Cell::new(0, 0), Cell::new(5, 2));
        assert_eq!(p.len(), 6);
        assert_eq!(p[2], Cell::new(2, 2));
        assert_eq!(*p.last().unwrap(), Cell::new(5, 2));
    }

    #[test]
    fn rejects_diagonal_crossing() {
        let mut g = RoadGraph::new();
        g.add_road(Cell::new(0, 0), Cell::new(4, 4), RoadKind::Street, bounds()).unwrap();
        let err = g.add_road(Cell::new(0, 3), Cell::new(3, 0), RoadKind::Street, bounds()).unwrap_err();
        assert!(matches!(err, NetworkError::DiagonalCrossing(_)));
        // Crossing through a shared cell (a junction) is fine.
        g.add_road(Cell::new(0, 4), Cell::new(4, 0), RoadKind::Street, bounds()).unwrap();
        g.add_road(Cell::new(0, 2), Cell::new(4, 2), RoadKind::Street, bounds()).unwrap();
    }

    #[test]
    fn edges_are_undirected() {
        let mut g = RoadGraph::new();
        g.add_road(Cell::new(3, 3), Cell::new(1, 3), RoadKind::Avenue, bounds()).unwrap();
        assert_eq!(g.edge(Cell::new(1, 3), Dir8::E), Some(RoadKind::Avenue));
        assert_eq!(g.edge(Cell::new(2, 3), Dir8::W), Some(RoadKind::Avenue));
        assert_eq!(g.degree(Cell::new(2, 3)), 2);
        assert_eq!(g.edge_count(), 2);
    }
}
