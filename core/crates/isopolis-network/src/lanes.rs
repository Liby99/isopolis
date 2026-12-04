//! Derived lane graph: junctions, segments, lanes and connectors.

use crate::{RoadGraph, RoadKind, edge_key};
use glam::{Vec2, Vec3};
use isopolis_geom::{Cell, Dir8};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

pub type LaneId = u32;

/// A 3D polyline with cumulative arc length, used as lane geometry.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Polyline {
    pub points: Vec<Vec3>,
    /// `cum[i]` = arc length from `points[0]` to `points[i]`.
    pub cum: Vec<f32>,
}

impl Polyline {
    pub fn new(points: Vec<Vec3>) -> Self {
        let mut cum = Vec::with_capacity(points.len());
        let mut acc = 0.0;
        for (i, p) in points.iter().enumerate() {
            if i > 0 {
                acc += p.distance(points[i - 1]);
            }
            cum.push(acc);
        }
        Self { points, cum }
    }

    pub fn length(&self) -> f32 {
        *self.cum.last().unwrap_or(&0.0)
    }

    /// Position and unit tangent at arc length `s` (clamped).
    pub fn sample(&self, s: f32) -> (Vec3, Vec3) {
        let n = self.points.len();
        if n < 2 {
            return (self.points.first().copied().unwrap_or(Vec3::ZERO), Vec3::X);
        }
        let s = s.clamp(0.0, self.length());
        let i = match self.cum.binary_search_by(|c| c.partial_cmp(&s).unwrap()) {
            Ok(i) => i.min(n - 2),
            Err(i) => i.saturating_sub(1).min(n - 2),
        };
        let (a, b) = (self.points[i], self.points[i + 1]);
        let seg = self.cum[i + 1] - self.cum[i];
        let t = if seg > 1e-6 { (s - self.cum[i]) / seg } else { 0.0 };
        (a.lerp(b, t), (b - a).normalize_or(Vec3::X))
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LaneKind {
    /// A lane along a straight segment. `forward` = travels from segment end `a` to `b`.
    Segment { segment: u32, forward: bool, index: u8 },
    /// A turn/through lane inside a junction from lane `from` to lane `to`.
    Connector { junction: u32, from: LaneId, to: LaneId },
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Lane {
    pub kind: LaneKind,
    pub path: Polyline,
    pub speed_limit: f32,
    /// Lanes a vehicle may continue onto from the end of this lane.
    pub next: Vec<LaneId>,
    /// Junction this lane ends at (segment lanes only).
    pub end_junction: Option<u32>,
}

impl Lane {
    pub fn length(&self) -> f32 {
        self.path.length()
    }
    pub fn is_connector(&self) -> bool {
        matches!(self.kind, LaneKind::Connector { .. })
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Junction {
    pub cell: Cell,
    pub pos: Vec3,
    /// Radius of the paved junction area (lanes are trimmed by this).
    pub radius: f32,
    /// Widest road kind meeting here.
    pub kind: RoadKind,
    pub connectors: Vec<LaneId>,
    /// `conflicts[i]` lists indices into `connectors` that conflict with connector `i`.
    pub conflicts: Vec<Vec<u16>>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Segment {
    pub a: u32,
    pub b: u32,
    /// Cells from junction `a` to junction `b`, inclusive.
    pub cells: Vec<Cell>,
    pub dir: Dir8,
    pub kind: RoadKind,
    /// Centerline from `a` to `b` (untrimmed, at cell centers).
    pub centerline: Polyline,
    pub forward_lanes: Vec<LaneId>,
    pub backward_lanes: Vec<LaneId>,
}

/// Derived lane-level representation of the road network.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct LaneGraph {
    pub junctions: Vec<Junction>,
    pub segments: Vec<Segment>,
    pub lanes: Vec<Lane>,
    /// For each road cell, segment lanes passing it and the arc length at the cell center.
    pub cell_lanes: BTreeMap<Cell, Vec<(LaneId, f32)>>,
}

fn right_of(d: Vec2) -> Vec2 {
    Vec2::new(d.y, -d.x)
}

fn cubic(p0: Vec3, c1: Vec3, c2: Vec3, p3: Vec3, t: f32) -> Vec3 {
    let u = 1.0 - t;
    p0 * (u * u * u) + c1 * (3.0 * u * u * t) + c2 * (3.0 * u * t * t) + p3 * (t * t * t)
}

fn segments_intersect(a0: Vec2, a1: Vec2, b0: Vec2, b1: Vec2) -> bool {
    let d = |p: Vec2, q: Vec2, r: Vec2| (q - p).perp_dot(r - p);
    let (d1, d2) = (d(b0, b1, a0), d(b0, b1, a1));
    let (d3, d4) = (d(a0, a1, b0), d(a0, a1, b1));
    ((d1 > 0.0) != (d2 > 0.0)) && ((d3 > 0.0) != (d4 > 0.0))
}

fn polylines_cross(a: &Polyline, b: &Polyline) -> bool {
    for wa in a.points.windows(2) {
        for wb in b.points.windows(2) {
            if segments_intersect(wa[0].truncate(), wa[1].truncate(), wb[0].truncate(), wb[1].truncate()) {
                return true;
            }
        }
    }
    false
}

impl LaneGraph {
    /// Build the lane graph. `height` gives terrain height (m) at a world point.
    pub fn build(roads: &RoadGraph, height: impl Fn(Vec2) -> f32) -> Self {
        let mut g = LaneGraph::default();
        let cells = roads.road_cells();

        // 1. Junction cells: dead ends, branches, bends, and kind changes.
        let mut junction_of: BTreeMap<Cell, u32> = BTreeMap::new();
        for &c in &cells {
            let nb: Vec<(Dir8, RoadKind)> = roads.neighbors(c).collect();
            let is_junction = nb.len() != 2 || nb[0].0.opposite() != nb[1].0 || nb[0].1 != nb[1].1;
            if is_junction {
                let kind = nb.iter().map(|n| n.1).max().unwrap_or(RoadKind::Street);
                let lanes = kind.lanes_per_direction();
                let radius = if nb.len() == 1 { 6.0 } else if lanes > 1 { 9.0 } else { 6.0 };
                let p = c.center();
                junction_of.insert(c, g.junctions.len() as u32);
                g.junctions.push(Junction {
                    cell: c,
                    pos: p.extend(height(p)),
                    radius,
                    kind,
                    connectors: vec![],
                    conflicts: vec![],
                });
            }
        }

        // 2. Segments: walk straight from each junction until the next junction.
        let mut visited: BTreeSet<(Cell, Dir8)> = BTreeSet::new();
        for (ji, j) in g.junctions.clone().iter().enumerate() {
            for (d, kind) in roads.neighbors(j.cell).collect::<Vec<_>>() {
                if visited.contains(&edge_key(j.cell, d)) {
                    continue;
                }
                let mut seg_cells = vec![j.cell];
                let mut c = j.cell;
                loop {
                    visited.insert(edge_key(c, d));
                    c = c.step(d);
                    seg_cells.push(c);
                    if junction_of.contains_key(&c) {
                        break;
                    }
                }
                let pts: Vec<Vec3> = seg_cells.iter().map(|c| c.center().extend(height(c.center()))).collect();
                g.segments.push(Segment {
                    a: ji as u32,
                    b: junction_of[&c],
                    cells: seg_cells,
                    dir: d,
                    kind,
                    centerline: Polyline::new(pts),
                    forward_lanes: vec![],
                    backward_lanes: vec![],
                });
            }
        }

        // 3. Segment lanes, trimmed at both junctions.
        for si in 0..g.segments.len() {
            let (a, b, kind, dir) = {
                let s = &g.segments[si];
                (s.a, s.b, s.kind, s.dir)
            };
            let len = g.segments[si].centerline.length();
            let (mut ra, mut rb) = (g.junctions[a as usize].radius, g.junctions[b as usize].radius);
            let max_trim = (len - 2.0).max(0.0);
            if ra + rb > max_trim {
                let k = max_trim / (ra + rb);
                ra *= k;
                rb *= k;
            }
            for forward in [true, false] {
                for i in 0..kind.lanes_per_direction() {
                    let centers: Vec<Vec2> = {
                        let s = &g.segments[si];
                        let mut v: Vec<Vec2> = s.cells.iter().map(|c| c.center()).collect();
                        if !forward {
                            v.reverse();
                        }
                        v
                    };
                    let (r0, r1) = if forward { (ra, rb) } else { (rb, ra) };
                    let dvec = if forward { dir.vec() } else { dir.opposite().vec() };
                    let off = right_of(dvec) * kind.lane_offset(i);
                    let start = centers[0] + dvec * r0;
                    let end = *centers.last().unwrap() - dvec * r1;
                    let mut pts = vec![start];
                    for (k, c) in centers.iter().enumerate() {
                        let along = k as f32 * dir.step_len();
                        if along > r0 + 0.5 && along < len - r1 - 0.5 {
                            pts.push(*c);
                        }
                    }
                    pts.push(end);
                    let pts3: Vec<Vec3> = pts.iter().map(|p| (*p + off).extend(height(*p))).collect();
                    let id = g.lanes.len() as LaneId;
                    g.lanes.push(Lane {
                        kind: LaneKind::Segment { segment: si as u32, forward, index: i as u8 },
                        path: Polyline::new(pts3),
                        speed_limit: kind.speed_limit(),
                        next: vec![],
                        end_junction: Some(if forward { b } else { a }),
                    });
                    let s = &mut g.segments[si];
                    if forward { s.forward_lanes.push(id) } else { s.backward_lanes.push(id) }
                    // Map cells to arc positions.
                    for (k, c) in centers.iter().enumerate() {
                        let s_at = (k as f32 * dir.step_len() - r0).clamp(0.0, (len - r0 - r1).max(0.0));
                        g.cell_lanes.entry(Cell::from_world(*c)).or_default().push((id, s_at));
                    }
                }
            }
        }

        // 4. Connectors at each junction.
        let mut incoming: Vec<Vec<(LaneId, u32)>> = vec![vec![]; g.junctions.len()];
        let mut outgoing: Vec<Vec<(LaneId, u32)>> = vec![vec![]; g.junctions.len()];
        for (si, s) in g.segments.iter().enumerate() {
            for &l in &s.forward_lanes {
                incoming[s.b as usize].push((l, si as u32));
                outgoing[s.a as usize].push((l, si as u32));
            }
            for &l in &s.backward_lanes {
                incoming[s.a as usize].push((l, si as u32));
                outgoing[s.b as usize].push((l, si as u32));
            }
        }
        for ji in 0..g.junctions.len() {
            let dead_end = roads.degree(g.junctions[ji].cell) == 1;
            let mut conns: Vec<LaneId> = vec![];
            for &(lin, sin) in &incoming[ji] {
                let in_index = match g.lanes[lin as usize].kind {
                    LaneKind::Segment { index, .. } => index as usize,
                    _ => 0,
                };
                for &(lout, sout) in &outgoing[ji] {
                    let (p0, d0) = {
                        let p = &g.lanes[lin as usize].path;
                        (p.points[p.points.len() - 1], p.sample(p.length()).1)
                    };
                    let (p3, d3) = {
                        let p = &g.lanes[lout as usize].path;
                        (p.points[0], p.sample(0.0).1)
                    };
                    let (out_index, out_n) = match g.lanes[lout as usize].kind {
                        LaneKind::Segment { index, segment, .. } => {
                            (index as usize, g.segments[segment as usize].kind.lanes_per_direction())
                        }
                        _ => (0, 1),
                    };
                    if out_index != in_index.min(out_n - 1) {
                        continue;
                    }
                    let turn_dot = d0.truncate().normalize_or_zero().dot(d3.truncate().normalize_or_zero());
                    let u_turn = sin == sout;
                    if u_turn && !dead_end {
                        continue;
                    }
                    if !u_turn && turn_dot < -0.75 {
                        continue; // hairpin
                    }
                    let k = if u_turn { 7.0 } else { p0.distance(p3) * 0.5 };
                    let (c1, c2) = (p0 + d0 * k, p3 - d3 * k);
                    let pts: Vec<Vec3> = (0..=10).map(|i| cubic(p0, c1, c2, p3, i as f32 / 10.0)).collect();
                    let id = g.lanes.len() as LaneId;
                    let speed = if turn_dot > 0.95 { g.lanes[lin as usize].speed_limit } else { 7.0 + 4.0 * turn_dot.max(0.0) };
                    g.lanes.push(Lane {
                        kind: LaneKind::Connector { junction: ji as u32, from: lin, to: lout },
                        path: Polyline::new(pts),
                        speed_limit: speed,
                        next: vec![lout],
                        end_junction: None,
                    });
                    g.lanes[lin as usize].next.push(id);
                    conns.push(id);
                }
            }
            // Conflicts: merging into the same lane, or geometric crossings (not when diverging from the same lane).
            let mut conflicts = vec![vec![]; conns.len()];
            for i in 0..conns.len() {
                for k in (i + 1)..conns.len() {
                    let (LaneKind::Connector { from: fa, to: ta, .. }, LaneKind::Connector { from: fb, to: tb, .. }) =
                        (&g.lanes[conns[i] as usize].kind, &g.lanes[conns[k] as usize].kind)
                    else {
                        unreachable!()
                    };
                    let conflict = if fa == fb {
                        false
                    } else {
                        ta == tb || polylines_cross(&g.lanes[conns[i] as usize].path, &g.lanes[conns[k] as usize].path)
                    };
                    if conflict {
                        conflicts[i].push(k as u16);
                        conflicts[k].push(i as u16);
                    }
                }
            }
            g.junctions[ji].connectors = conns;
            g.junctions[ji].conflicts = conflicts;
        }
        g
    }

    pub fn lane(&self, id: LaneId) -> &Lane {
        &self.lanes[id as usize]
    }

    /// Segment lanes passing a road cell, with arc length at the cell center.
    pub fn lanes_at(&self, c: Cell) -> &[(LaneId, f32)] {
        self.cell_lanes.get(&c).map(|v| v.as_slice()).unwrap_or(&[])
    }

    /// Segment lanes reachable from any road cell adjacent to `c` (8-neighbourhood).
    pub fn lanes_near(&self, c: Cell) -> Vec<(LaneId, f32)> {
        let mut v: Vec<(LaneId, f32)> = Dir8::ALL.iter().flat_map(|d| self.lanes_at(c.step(*d)).iter().copied()).collect();
        v.extend_from_slice(self.lanes_at(c));
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use isopolis_geom::{CELL, CellRect};

    fn bounds() -> CellRect {
        CellRect::from_corners(Cell::new(0, 0), Cell::new(63, 63))
    }

    #[test]
    fn straight_road_has_two_lanes_and_uturns() {
        let mut r = RoadGraph::new();
        r.add_road(Cell::new(1, 1), Cell::new(6, 1), RoadKind::Street, bounds()).unwrap();
        let g = LaneGraph::build(&r, |_| 0.0);
        assert_eq!(g.junctions.len(), 2);
        assert_eq!(g.segments.len(), 1);
        // 2 segment lanes + one U-turn connector at each dead end.
        assert_eq!(g.lanes.len(), 4);
        for l in &g.lanes {
            assert_eq!(l.next.len(), 1, "every lane continues somewhere");
        }
        let fwd = &g.lanes[g.segments[0].forward_lanes[0] as usize];
        assert!((fwd.length() - (5.0 * CELL - 12.0)).abs() < 0.1);
    }

    #[test]
    fn crossroads_connectors_and_conflicts() {
        let mut r = RoadGraph::new();
        r.add_road(Cell::new(0, 5), Cell::new(10, 5), RoadKind::Street, bounds()).unwrap();
        r.add_road(Cell::new(5, 0), Cell::new(5, 10), RoadKind::Street, bounds()).unwrap();
        let g = LaneGraph::build(&r, |_| 0.0);
        let center = g.junctions.iter().find(|j| j.cell == Cell::new(5, 5)).unwrap();
        // 4 incoming × 3 outgoing (no U-turn) = 12 connectors.
        assert_eq!(center.connectors.len(), 12);
        // Every through movement conflicts with something.
        assert!(center.conflicts.iter().all(|c| !c.is_empty()));
    }

    #[test]
    fn diagonal_and_bend() {
        let mut r = RoadGraph::new();
        r.add_road(Cell::new(0, 0), Cell::new(8, 4), RoadKind::Avenue, bounds()).unwrap();
        let g = LaneGraph::build(&r, |_| 0.0);
        // Ends + the bend between the diagonal and straight runs.
        assert_eq!(g.junctions.len(), 3);
        assert_eq!(g.segments.len(), 2);
        assert!(g.lanes.iter().all(|l| l.length() > 0.5));
    }
}
