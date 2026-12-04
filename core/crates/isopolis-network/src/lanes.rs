//! Derived lane graph built from the road network and its geometry.

use crate::catalog::{LaneDir, RoadCatalog};
use crate::geometry::{NetworkGeometry, NodeKind, sample_line};
use crate::network::{RoadNetwork, SegmentId};
use glam::{Vec2, Vec3};
use isopolis_geom::{Cell, Dir8};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

pub type LaneId = u32;

/// A 3D polyline with cumulative arc length, used as lane geometry.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Polyline {
    pub points: Vec<Vec3>,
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
        let i = self.cum.partition_point(|c| *c <= s).clamp(1, n - 1) - 1;
        let (a, b) = (self.points[i], self.points[i + 1]);
        let seg = self.cum[i + 1] - self.cum[i];
        let t = if seg > 1e-6 { (s - self.cum[i]) / seg } else { 0.0 };
        (a.lerp(b, t), (b - a).normalize_or(Vec3::X))
    }

    /// Arc length of the point nearest to `q` (ground plane).
    pub fn project(&self, q: Vec2) -> f32 {
        let mut best = (f32::MAX, 0.0);
        for i in 0..self.points.len().saturating_sub(1) {
            let (a, b) = (self.points[i].truncate(), self.points[i + 1].truncate());
            let ab = b - a;
            let t = ((q - a).dot(ab) / ab.length_squared().max(1e-6)).clamp(0.0, 1.0);
            let d = (a + ab * t).distance_squared(q);
            if d < best.0 {
                best = (d, self.cum[i] + (self.cum[i + 1] - self.cum[i]) * t);
            }
        }
        best.1
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LaneKind {
    /// A lane along a segment. `forward` = travels from segment end `a` to `b`;
    /// `index` counts from the curb (0 = rightmost).
    Segment { segment: SegmentId, forward: bool, index: u8 },
    /// A turn/through lane inside a junction from lane `from` to lane `to`.
    Connector { junction: u32, from: LaneId, to: LaneId },
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Lane {
    pub kind: LaneKind,
    pub path: Polyline,
    pub speed_limit: f32,
    pub next: Vec<LaneId>,
    /// Junction (index into `LaneGraph::junctions`) this lane ends at.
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

/// Connector set at one junction node.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Junction {
    pub node: u32,
    pub pos: Vec3,
    pub connectors: Vec<LaneId>,
    /// `conflicts[i]` lists indices into `connectors` that conflict with connector `i`.
    pub conflicts: Vec<Vec<u16>>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct LaneGraph {
    pub junctions: Vec<Junction>,
    pub lanes: Vec<Lane>,
    /// For each road cell, segment lanes passing it and the arc length nearest the cell center.
    pub cell_lanes: BTreeMap<Cell, Vec<(LaneId, f32)>>,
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
    a.points.windows(2).any(|wa| {
        b.points.windows(2).any(|wb| segments_intersect(wa[0].truncate(), wa[1].truncate(), wb[0].truncate(), wb[1].truncate()))
    })
}

/// Lanes of a segment end, as seen from a node.
struct EndLanes {
    incoming: Vec<LaneId>, // index 0 = rightmost (curb)
    outgoing: Vec<LaneId>,
    dir: Vec2,             // away from node
}

impl LaneGraph {
    pub fn build(net: &RoadNetwork, cat: &RoadCatalog, geom: &NetworkGeometry) -> Self {
        let mut g = LaneGraph::default();
        // seg → (forward lanes, backward lanes), each from the curb.
        let mut seg_lanes: BTreeMap<SegmentId, (Vec<LaneId>, Vec<LaneId>)> = BTreeMap::new();
        for (&sid, sg) in &geom.segs {
            let seg = net.segment(sid);
            let base = cat.base_of(seg.preset);
            let speed = base.speed_kmh / 3.6;
            let (s0, s1) = (sg.lane_trim_a, sg.length - sg.lane_trim_b);
            if s1 - s0 < 0.5 {
                seg_lanes.insert(sid, (vec![], vec![]));
                continue;
            }
            let mut stops = vec![s0];
            stops.extend(sg.line.iter().map(|c| c.s).filter(|&s| s > s0 + 0.05 && s < s1 - 0.05));
            stops.push(s1);
            let mut entry = (vec![], vec![]);
            for dir in [LaneDir::Forward, LaneDir::Backward] {
                let count = geom.section_at(net, cat, sid, sg.line[0].dir).lanes(dir).len();
                for idx in 0..count {
                    let mut pts: Vec<Vec3> = stops
                        .iter()
                        .map(|&s| {
                            let (p, d) = sample_line(&sg.line, s);
                            let sec = geom.section_at(net, cat, sid, d);
                            let (l, r) = sec.lanes(dir)[idx];
                            (p + d.perp() * ((l + r) * 0.5)).extend(net.elevation_at(sid, s, sg.length))
                        })
                        .collect();
                    if dir == LaneDir::Backward {
                        pts.reverse();
                    }
                    let id = g.lanes.len() as LaneId;
                    let narrow = sg.content_f > 0.5;
                    g.lanes.push(Lane {
                        kind: LaneKind::Segment { segment: sid, forward: dir == LaneDir::Forward, index: idx as u8 },
                        path: Polyline::new(pts),
                        speed_limit: speed * if narrow { 0.9 } else { 1.0 },
                        next: vec![],
                        end_junction: None,
                    });
                    if dir == LaneDir::Forward { entry.0.push(id) } else { entry.1.push(id) }
                    let path = &g.lanes[id as usize].path;
                    for c in &sg.footprint {
                        let s = path.project(c.center());
                        g.cell_lanes.entry(*c).or_default().push((id, s));
                    }
                }
            }
            seg_lanes.insert(sid, entry);
        }
        // Map junction-area cells to the lanes of their legs too, so lots there can connect.
        for jg in geom.nodes.values() {
            for c in &jg.footprint {
                if g.cell_lanes.contains_key(c) {
                    continue;
                }
                let mut v = vec![];
                for leg in &jg.legs {
                    let (f, b) = &seg_lanes[&leg.seg];
                    for &l in f.iter().chain(b) {
                        v.push((l, g.lanes[l as usize].path.project(c.center())));
                    }
                }
                if !v.is_empty() {
                    g.cell_lanes.insert(*c, v);
                }
            }
        }

        // Connectors.
        for (&nid, jg) in &geom.nodes {
            let ends: Vec<EndLanes> = jg
                .legs
                .iter()
                .map(|leg| {
                    let (f, b) = &seg_lanes[&leg.seg];
                    // At `a`, backward lanes arrive and forward lanes leave; at `b` the reverse.
                    let (incoming, outgoing) = if leg.at_a { (b.clone(), f.clone()) } else { (f.clone(), b.clone()) };
                    EndLanes { incoming, outgoing, dir: leg.dir }
                })
                .collect();
            match jg.kind {
                NodeKind::Pass => {
                    for (i, e) in ends.iter().enumerate() {
                        let o = &ends[1 - i];
                        for (k, &lin) in e.incoming.iter().enumerate() {
                            if o.outgoing.is_empty() {
                                continue;
                            }
                            let lout = o.outgoing[k.min(o.outgoing.len() - 1)];
                            g.lanes[lin as usize].next.push(lout);
                        }
                    }
                }
                NodeKind::DeadEnd | NodeKind::Junction => {
                    let ji = g.junctions.len() as u32;
                    let mut conns = vec![];
                    for (i, e) in ends.iter().enumerate() {
                        let in_dir = -e.dir; // travel direction arriving
                        for (j, o) in ends.iter().enumerate() {
                            if o.outgoing.is_empty() || e.incoming.is_empty() {
                                continue;
                            }
                            let u_turn = i == j;
                            if u_turn && jg.kind != NodeKind::DeadEnd {
                                continue;
                            }
                            let turn = in_dir.angle_to(o.dir).to_degrees();
                            let (k_in, k_out) = (e.incoming.len(), o.outgoing.len());
                            let pairs: Vec<(usize, usize)> = if u_turn {
                                (0..k_in.min(k_out)).map(|k| (k, k)).collect()
                            } else if turn.abs() <= 50.0 {
                                (0..k_in).map(|k| (k, k.min(k_out - 1))).collect()
                            } else if turn < 0.0 {
                                vec![(0, 0)] // right turn: curb lane to curb lane
                            } else if turn.abs() < 150.0 {
                                vec![(k_in - 1, k_out - 1)] // left turn: inner lane to inner lane
                            } else {
                                vec![]
                            };
                            for (a, b) in pairs {
                                let (lin, lout) = (e.incoming[a], o.outgoing[b]);
                                let (p0, d0) = {
                                    let p = &g.lanes[lin as usize].path;
                                    (*p.points.last().unwrap(), p.sample(p.length()).1)
                                };
                                let (p3, d3) = {
                                    let p = &g.lanes[lout as usize].path;
                                    (p.points[0], p.sample(0.0).1)
                                };
                                let k = if u_turn { 7.0 } else { p0.distance(p3) * 0.4 };
                                let pts: Vec<Vec3> =
                                    (0..=10).map(|t| cubic(p0, p0 + d0 * k, p3 - d3 * k, p3, t as f32 / 10.0)).collect();
                                let dot = d0.truncate().normalize_or_zero().dot(d3.truncate().normalize_or_zero());
                                let speed = if dot > 0.95 {
                                    g.lanes[lin as usize].speed_limit
                                } else {
                                    6.0 + 5.0 * dot.max(0.0)
                                };
                                let id = g.lanes.len() as LaneId;
                                g.lanes.push(Lane {
                                    kind: LaneKind::Connector { junction: ji, from: lin, to: lout },
                                    path: Polyline::new(pts),
                                    speed_limit: speed,
                                    next: vec![lout],
                                    end_junction: None,
                                });
                                g.lanes[lin as usize].next.push(id);
                                g.lanes[lin as usize].end_junction = Some(ji);
                                conns.push(id);
                            }
                        }
                    }
                    let mut conflicts = vec![vec![]; conns.len()];
                    for a in 0..conns.len() {
                        for b in (a + 1)..conns.len() {
                            let (LaneKind::Connector { from: fa, to: ta, .. }, LaneKind::Connector { from: fb, to: tb, .. }) =
                                (&g.lanes[conns[a] as usize].kind, &g.lanes[conns[b] as usize].kind)
                            else {
                                unreachable!()
                            };
                            let conflict = fa != fb
                                && (ta == tb || polylines_cross(&g.lanes[conns[a] as usize].path, &g.lanes[conns[b] as usize].path));
                            if conflict {
                                conflicts[a].push(b as u16);
                                conflicts[b].push(a as u16);
                            }
                        }
                    }
                    g.junctions.push(Junction { node: nid, pos: jg.center, connectors: conns, conflicts });
                }
            }
        }
        g
    }

    pub fn lane(&self, id: LaneId) -> &Lane {
        &self.lanes[id as usize]
    }

    pub fn lanes_at(&self, c: Cell) -> &[(LaneId, f32)] {
        self.cell_lanes.get(&c).map(|v| v.as_slice()).unwrap_or(&[])
    }

    /// Segment lanes at `c` or any of its 8 neighbours.
    pub fn lanes_near(&self, c: Cell) -> Vec<(LaneId, f32)> {
        let mut v: Vec<(LaneId, f32)> = Dir8::ALL.iter().flat_map(|d| self.lanes_at(c.step(*d)).iter().copied()).collect();
        v.extend_from_slice(self.lanes_at(c));
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lattice::HalfPos;
    use crate::network::{Piece, Shape};

    #[test]
    fn crossroads_connectors() {
        let cat = RoadCatalog::builtin();
        let street = cat.preset_id("street").unwrap();
        let mut net = RoadNetwork::new();
        let flat = |_: Vec2| 5.0;
        net.add_pieces(&[Piece { a: HalfPos::new(1, 21), b: HalfPos::new(41, 21), shape: Shape::Straight }], street, flat).unwrap();
        net.add_pieces(&[Piece { a: HalfPos::new(21, 1), b: HalfPos::new(21, 41), shape: Shape::Straight }], street, flat).unwrap();
        let geom = NetworkGeometry::build(&net, &cat);
        let g = LaneGraph::build(&net, &cat, &geom);
        let center = g.junctions.iter().find(|j| j.pos.truncate().distance(HalfPos::new(21, 21).world()) < 0.1).unwrap();
        // 4 legs × (straight + left + right) = 12.
        assert_eq!(center.connectors.len(), 12);
        assert!(center.conflicts.iter().any(|c| !c.is_empty()));
        // Dead ends have U-turns, so every segment lane continues.
        for l in &g.lanes {
            assert!(!l.next.is_empty(), "lane {:?} is a dead end", l.kind);
        }
    }

    #[test]
    fn avenue_lane_mapping() {
        let cat = RoadCatalog::builtin();
        let avenue = cat.preset_id("boulevard").unwrap();
        let mut net = RoadNetwork::new();
        let flat = |_: Vec2| 5.0;
        net.add_pieces(&[Piece { a: HalfPos::new(0, 20), b: HalfPos::new(60, 20), shape: Shape::Straight }], avenue, flat).unwrap();
        net.add_pieces(&[Piece { a: HalfPos::new(30, 0), b: HalfPos::new(30, 60), shape: Shape::Straight }], avenue, flat).unwrap();
        let geom = NetworkGeometry::build(&net, &cat);
        let g = LaneGraph::build(&net, &cat, &geom);
        let j = g.junctions.iter().find(|j| j.connectors.len() > 4).unwrap();
        // 4 legs × (2 straight + 1 left + 1 right) = 16.
        assert_eq!(j.connectors.len(), 16);
    }
}
