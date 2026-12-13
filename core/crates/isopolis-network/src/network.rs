//! Persistent road network: nodes on the half-cell lattice and segments
//! (straight or curve) between them.

use crate::NetworkError;
use crate::catalog::{PresetId, RoadCatalog};
use crate::lattice::{HALF, HalfPos, on_centerline};
use crate::rules::TrafficRules;
use glam::Vec2;
use isopolis_geom::{CELL, Cell, Dir8};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

pub type NodeId = u32;
pub type SegmentId = u32;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Node {
    pub pos: HalfPos,
    /// Road surface elevation at the node (m).
    pub elevation: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Shape {
    Straight,
    /// Lead-in along `start_dir`, circular arc of `radius` m, lead-out along `end_dir`.
    Curve {
        start_dir: Dir8,
        end_dir: Dir8,
        radius: f32,
    },
}

/// Vertical level (reserved: elevated and underground come later).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Level {
    #[default]
    Ground,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Segment {
    pub a: NodeId,
    pub b: NodeId,
    pub shape: Shape,
    pub preset: PresetId,
    pub level: Level,
    /// Road surface elevation at evenly spaced points from `a` to `b`
    /// (first and last equal the node elevations). Empty = linear between nodes.
    #[serde(default)]
    pub profile: Vec<f32>,
}

/// Spacing of elevation profile samples (m).
pub const PROFILE_STEP: f32 = HALF;
/// Roads stay level this far (m) from a junction pad before climbing.
pub const JUNCTION_FLAT: f32 = 3.0 * HALF;
/// Elevation difference (m) still considered level.
pub const LEVEL_TOLERANCE: f32 = 0.05;

/// A road piece to add, in lattice coordinates.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Piece {
    pub a: HalfPos,
    pub b: HalfPos,
    pub shape: Shape,
}

/// A sample of a segment's centerline.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CenterPoint {
    pub p: Vec2,
    /// Unit tangent in the `a → b` direction.
    pub dir: Vec2,
    /// Arc length from `a`.
    pub s: f32,
}

/// Diagonality of a direction: 0 along the axes, 1 at 45°.
pub fn diagonality(dir: Vec2) -> f32 {
    let a = dir.y.atan2(dir.x);
    (2.0 * a).sin().abs()
}

/// Solve the lead lengths of a curve from `a` (heading `d0`) to `b` (heading `d1`).
pub fn curve_leads(a: Vec2, b: Vec2, d0: Vec2, d1: Vec2, radius: f32) -> Option<(f32, f32)> {
    let det = d0.perp_dot(d1);
    if det.abs() < 1e-4 {
        return None;
    }
    let s = det.signum();
    let chord = (d0.perp() - d1.perp()) * (s * radius);
    let v = b - a - chord;
    let l1 = v.perp_dot(d1) / det;
    let l2 = d0.perp_dot(v) / det;
    Some((l1, l2))
}

/// Find the end node of a curve starting at `a` heading `d0`, turning to `d1`,
/// so that both leads are non-negative and as short as possible.
pub fn curve_end(a: HalfPos, d0: Dir8, d1: Dir8, radius: f32, width: u8) -> Option<HalfPos> {
    let (v0, v1) = (d0.vec(), d1.vec());
    let det = v0.perp_dot(v1);
    if det.abs() < 1e-4 {
        return None;
    }
    let ideal = a.world() + (v0.perp() - v1.perp()) * (det.signum() * radius);
    let c = HalfPos::round(ideal);
    let mut best: Option<(f32, HalfPos)> = None;
    for dy in -6..=6 {
        for dx in -6..=6 {
            let e = HalfPos::new(c.x + dx, c.y + dy);
            if !on_centerline(e, width, d1) {
                continue;
            }
            let Some((l1, l2)) = curve_leads(a.world(), e.world(), v0, v1, radius) else {
                continue;
            };
            if l1 < -1e-3 || l2 < -1e-3 {
                continue;
            }
            let cost = l1 + l2;
            if best.is_none_or(|(bc, _)| cost < bc - 1e-4) {
                best = Some((cost, e));
            }
        }
    }
    best.map(|(_, e)| e)
}

/// Centerline samples of a shape between two world points.
pub fn shape_centerline(a: Vec2, b: Vec2, shape: Shape) -> Vec<CenterPoint> {
    let mut pts: Vec<(Vec2, Vec2)> = vec![];
    match shape {
        Shape::Straight => {
            let d = (b - a).normalize_or(Vec2::X);
            // Every lattice step, so the deck has a vertex at each profile knot.
            let n = ((b - a).length() / HALF).round().max(1.0) as usize;
            for i in 0..=n {
                pts.push((a.lerp(b, i as f32 / n as f32), d));
            }
        }
        Shape::Curve { start_dir, end_dir, radius } => {
            let (d0, d1) = (start_dir.vec(), end_dir.vec());
            let (l1, l2) = curve_leads(a, b, d0, d1, radius).unwrap_or((0.0, 0.0));
            let p1 = a + d0 * l1.max(0.0);
            let _p2 = b - d1 * l2.max(0.0);
            let s = d0.perp_dot(d1).signum();
            let center = p1 + d0.perp() * (s * radius);
            let a0 = (p1 - center).to_angle();
            let sweep = d0.angle_to(d1); // signed
            if l1 > 0.05 {
                pts.push((a, d0));
            }
            let steps = ((sweep.abs().to_degrees() / 4.0).ceil() as usize).max(2);
            for i in 0..=steps {
                let t = i as f32 / steps as f32;
                let ang = a0 + sweep * t;
                let p = center + Vec2::from_angle(ang) * radius;
                let dir = Vec2::from_angle(ang).perp() * s;
                pts.push((p, dir));
            }
            if l2 > 0.05 {
                pts.push((b, d1));
            }
            if let Some(first) = pts.first_mut() {
                first.0 = a;
            }
            if let Some(last) = pts.last_mut() {
                last.0 = b;
            }
        }
    }
    let mut out = Vec::with_capacity(pts.len());
    let mut s = 0.0;
    for (i, (p, dir)) in pts.iter().enumerate() {
        if i > 0 {
            s += p.distance(pts[i - 1].0);
        }
        out.push(CenterPoint { p: *p, dir: *dir, s });
    }
    out
}

/// Perpendicular claim half-width (m) for footprint rasterization.
pub fn claim_half_width(width: u8, f: f32) -> f32 {
    let orth = 8.0 * width as f32 - 0.5;
    let diag = if width == 1 { 10.2 } else { 15.8 };
    orth + (diag - orth) * f
}

/// Cells covered (≥ 25 % of 16 samples) by a band of per-point half-width around a polyline.
pub fn rasterize_band(points: &[(Vec2, f32)]) -> Vec<Cell> {
    if points.len() < 2 {
        return vec![];
    }
    let maxw = points.iter().map(|p| p.1).fold(0.0, f32::max);
    let (mut lo, mut hi) = (Vec2::splat(f32::MAX), Vec2::splat(f32::MIN));
    for (p, _) in points {
        lo = lo.min(*p);
        hi = hi.max(*p);
    }
    let c0 = Cell::from_world(lo - Vec2::splat(maxw));
    let c1 = Cell::from_world(hi + Vec2::splat(maxw));
    let inside = |q: Vec2| {
        points.windows(2).any(|w| {
            let (a, b) = (w[0].0, w[1].0);
            let ab = b - a;
            let l2 = ab.length_squared();
            if l2 < 1e-6 {
                return false;
            }
            let t = (q - a).dot(ab) / l2;
            if !(-1e-4..=1.0 + 1e-4).contains(&t) {
                return false;
            }
            let hw = w[0].1 + (w[1].1 - w[0].1) * t.clamp(0.0, 1.0);
            (q - (a + ab * t)).length() <= hw
        })
    };
    let mut cells = vec![];
    for y in c0.y..=c1.y {
        for x in c0.x..=c1.x {
            let mut n = 0;
            for sy in 0..4 {
                for sx in 0..4 {
                    let q = Vec2::new((x as f32 + (sx as f32 + 0.5) / 4.0) * CELL, (y as f32 + (sy as f32 + 0.5) / 4.0) * CELL);
                    if inside(q) {
                        n += 1;
                    }
                }
            }
            if n >= 4 {
                cells.push(Cell::new(x, y));
            }
        }
    }
    cells
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct RoadNetwork {
    nodes: BTreeMap<NodeId, Node>,
    pub(crate) segments: BTreeMap<SegmentId, Segment>,
    by_pos: BTreeMap<HalfPos, NodeId>,
    adj: BTreeMap<NodeId, Vec<SegmentId>>,
    next_node: NodeId,
    next_segment: SegmentId,
    /// Traffic configuration overrides.
    #[serde(default)]
    pub rules: TrafficRules,
    /// Props placed by hand.
    #[serde(default)]
    pub manual_props: Vec<crate::props::ManualProp>,
    /// Positions of generated props the player removed.
    #[serde(default)]
    pub hidden_props: Vec<Vec2>,
}

impl RoadNetwork {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn nodes(&self) -> impl Iterator<Item = (NodeId, &Node)> {
        self.nodes.iter().map(|(k, v)| (*k, v))
    }

    pub fn segments(&self) -> impl Iterator<Item = (SegmentId, &Segment)> {
        self.segments.iter().map(|(k, v)| (*k, v))
    }

    pub fn node(&self, id: NodeId) -> &Node {
        &self.nodes[&id]
    }

    pub fn segment(&self, id: SegmentId) -> &Segment {
        &self.segments[&id]
    }

    pub fn segment_count(&self) -> usize {
        self.segments.len()
    }

    pub fn has_node(&self, id: NodeId) -> bool {
        self.nodes.contains_key(&id)
    }

    pub fn node_at(&self, p: HalfPos) -> Option<NodeId> {
        self.by_pos.get(&p).copied()
    }

    /// Segments touching a node, in id order.
    pub fn node_segments(&self, n: NodeId) -> &[SegmentId] {
        self.adj.get(&n).map(|v| v.as_slice()).unwrap_or(&[])
    }

    pub fn width_of(&self, seg: SegmentId, catalog: &RoadCatalog) -> u8 {
        catalog.base_of(self.segments[&seg].preset).width
    }

    /// Lattice direction leaving `node` along `seg`.
    pub fn dir_from(&self, seg: SegmentId, node: NodeId) -> Dir8 {
        let s = &self.segments[&seg];
        let (pa, pb) = (self.nodes[&s.a].pos, self.nodes[&s.b].pos);
        match s.shape {
            Shape::Straight => {
                let (d, _) = pa.dir_to(pb).expect("straight segments are lattice-aligned");
                if node == s.a { d } else { d.opposite() }
            }
            Shape::Curve { start_dir, end_dir, .. } => {
                if node == s.a {
                    start_dir
                } else {
                    end_dir.opposite()
                }
            }
        }
    }

    pub fn centerline(&self, seg: SegmentId) -> Vec<CenterPoint> {
        let s = &self.segments[&seg];
        shape_centerline(self.nodes[&s.a].pos.world(), self.nodes[&s.b].pos.world(), s.shape)
    }

    /// Elevation along a segment at arc length `s` of total `len`.
    pub fn elevation_at(&self, seg: SegmentId, s: f32, len: f32) -> f32 {
        let sg = &self.segments[&seg];
        let t = (s / len.max(1e-3)).clamp(0.0, 1.0);
        let pr = &sg.profile;
        if pr.len() >= 2 {
            let x = t * (pr.len() - 1) as f32;
            let i = (x.floor() as usize).min(pr.len() - 2);
            return pr[i] + (pr[i + 1] - pr[i]) * (x - i as f32);
        }
        let (za, zb) = (self.nodes[&sg.a].elevation, self.nodes[&sg.b].elevation);
        za + (zb - za) * t
    }

    /// Steepest grade (rise / run) along a segment's elevation profile.
    pub fn max_grade(&self, seg: SegmentId, len: f32) -> f32 {
        let sg = &self.segments[&seg];
        let (za, zb) = (self.nodes[&sg.a].elevation, self.nodes[&sg.b].elevation);
        if sg.profile.len() < 2 {
            return (zb - za).abs() / len.max(1e-3);
        }
        let ds = len.max(1e-3) / (sg.profile.len() - 1) as f32;
        sg.profile.windows(2).map(|w| (w[1] - w[0]).abs() / ds).fold(0.0, f32::max)
    }

    /// Whether a segment must be level: diagonals and curves (see `docs/09-road-system.md`,
    /// "Slopes"). Only orthogonal straight roads may climb.
    pub fn must_be_level(&self, seg: SegmentId) -> bool {
        let sg = &self.segments[&seg];
        match sg.shape {
            Shape::Straight => self.nodes[&sg.a].pos.dir_to(self.nodes[&sg.b].pos).is_none_or(|(d, _)| d.is_diagonal()),
            Shape::Curve { .. } => true,
        }
    }

    /// Whether the geometry layer will build a junction pad at a node: 3+ legs,
    /// or 2 legs that bend or change preset.
    pub fn node_is_junction(&self, n: NodeId) -> bool {
        let segs = self.node_segments(n);
        match segs.len() {
            0 | 1 => false,
            2 => {
                let (s1, s2) = (segs[0], segs[1]);
                self.dir_from(s1, n) != self.dir_from(s2, n).opposite() || self.segments[&s1].preset != self.segments[&s2].preset
            }
            _ => true,
        }
    }

    /// Surface elevation of the road network at a lattice point, if a road is there.
    fn surface_at(&self, p: HalfPos) -> Option<f32> {
        if let Some(n) = self.by_pos.get(&p) {
            return Some(self.nodes[n].elevation);
        }
        let (sid, c, e, _) = self
            .straight_lines()
            .into_iter()
            .find(|&(_, c, e, m)| c.dir_to(p).is_some_and(|(dd, k)| dd == e && k > 0 && k < m))?;
        let len = self.centerline(sid).last().map(|c| c.s).unwrap_or(0.0);
        let s = c.world().distance(p.world());
        let _ = e;
        Some(self.elevation_at(sid, s, len))
    }

    /// First fit of a new segment's profile: the ground along it, smoothed,
    /// with the ends pinned to the node elevations. [`Self::shape_profile`]
    /// then applies the slope rules.
    fn fit_profile(&mut self, seg: SegmentId, ground: impl Fn(Vec2) -> f32) {
        let line = self.centerline(seg);
        let len = line.last().map(|c| c.s).unwrap_or(0.0);
        let n = ((len / PROFILE_STEP).round() as usize).max(1);
        let sg = &self.segments[&seg];
        let (za, zb) = (self.nodes[&sg.a].elevation, self.nodes[&sg.b].elevation);
        let mut z: Vec<f32> = (0..=n).map(|i| ground(crate::geometry::sample_line(&line, len * i as f32 / n as f32).0)).collect();
        z[0] = za;
        z[n] = zb;
        // Smooth (binomial filter, σ ≈ 2 cells), keeping the pinned ends.
        for _ in 0..32 {
            let prev = z.clone();
            for i in 1..n {
                z[i] = (prev[i - 1] + 2.0 * prev[i] + prev[i + 1]) * 0.25;
            }
        }
        self.segments.get_mut(&seg).expect("segment").profile = z;
    }

    /// Apply the slope rules to a segment's profile:
    /// - diagonal and curved segments are level;
    /// - orthogonal segments are level for [`JUNCTION_FLAT`] m next to junction
    ///   pads, climb at most `max_grade`, and bend only on cell-corner lines,
    ///   so the corner heightmap under them is exactly planar per cell.
    fn shape_profile(&mut self, seg: SegmentId, max_grade: f32) {
        let sg = &self.segments[&seg];
        let (za, zb) = (self.nodes[&sg.a].elevation, self.nodes[&sg.b].elevation);
        let len = self.centerline(seg).last().map(|c| c.s).unwrap_or(0.0);
        let n = ((len / PROFILE_STEP).round() as usize).max(1);
        let mut z = if sg.profile.len() == n + 1 {
            sg.profile.clone()
        } else {
            (0..=n).map(|i| za + (zb - za) * i as f32 / n as f32).collect()
        };
        if self.must_be_level(seg) {
            if (za - zb).abs() < LEVEL_TOLERANCE {
                z.iter_mut().for_each(|v| *v = za);
            }
            self.segments.get_mut(&seg).expect("segment").profile = z;
            return;
        }
        let ds = len / n as f32;
        let (pa, pb) = (self.nodes[&sg.a].pos, self.nodes[&sg.b].pos);
        let Some((dir, _)) = pa.dir_to(pb) else {
            return;
        };
        let (dx, dy) = dir.offset();
        // Lattice coordinate along the road of sample i; even = cell-corner line.
        let coord = |i: usize| {
            if dx != 0 { pa.x + dx * i as i32 } else { pa.y + dy * i as i32 }
        };
        let mut pinned = vec![false; n + 1];
        z[0] = za;
        z[n] = zb;
        pinned[0] = true;
        pinned[n] = true;
        // Level run next to each end: the junction pad's flat zone, or at least
        // up to the first cell-corner line, so grade changes never fall mid-cell.
        let base_flat = (JUNCTION_FLAT / ds).round() as usize;
        let run = |junction: bool, end_coord: i32| -> usize {
            let k = if junction { base_flat } else { 0 };
            // Extend to land on a corner line (even coordinate).
            if (end_coord + k as i32).rem_euclid(2) == 1 { k + 1 } else { k }
        };
        let ka = run(self.node_is_junction(sg.a), coord(0)).min(n);
        for i in 0..=ka {
            z[i] = za;
            pinned[i] = true;
        }
        // Coordinates count down from b, but parity is symmetric.
        let kb = run(self.node_is_junction(sg.b), coord(n)).min(n);
        for i in n - kb..=n {
            z[i] = zb;
            pinned[i] = true;
        }
        if max_grade.is_finite() {
            let dz = max_grade * ds;
            for i in 1..n {
                if !pinned[i] {
                    z[i] = z[i].clamp(z[i - 1] - dz, z[i - 1] + dz);
                }
            }
            for i in (1..n).rev() {
                if !pinned[i] {
                    z[i] = z[i].clamp(z[i + 1] - dz, z[i + 1] + dz);
                }
            }
        }
        // Kinks only on cell-corner lines (even lattice coordinate along the road):
        // samples between them lie on the straight line through their neighbours.
        for i in 1..n {
            if coord(i).rem_euclid(2) == 1 && !pinned[i] {
                z[i] = (z[i - 1] + z[i + 1]) * 0.5;
            }
        }
        self.segments.get_mut(&seg).expect("segment").profile = z;
    }

    /// Cells claimed by a segment (junction areas are added by the geometry layer).
    pub fn segment_footprint(&self, seg: SegmentId, catalog: &RoadCatalog) -> Vec<Cell> {
        let w = self.width_of(seg, catalog);
        let pts: Vec<(Vec2, f32)> = self.centerline(seg).iter().map(|c| (c.p, claim_half_width(w, diagonality(c.dir)))).collect();
        rasterize_band(&pts)
    }

    fn get_or_add_node(&mut self, p: HalfPos, elevation: impl Fn(Vec2) -> f32) -> NodeId {
        if let Some(n) = self.by_pos.get(&p) {
            return *n;
        }
        let id = self.next_node;
        self.next_node += 1;
        self.nodes.insert(id, Node { pos: p, elevation: elevation(p.world()) });
        self.by_pos.insert(p, id);
        id
    }

    fn insert_segment(&mut self, seg: Segment) -> SegmentId {
        let id = self.next_segment;
        self.next_segment += 1;
        self.adj.entry(seg.a).or_default().push(id);
        self.adj.entry(seg.b).or_default().push(id);
        self.segments.insert(id, seg);
        id
    }

    /// Remove a segment and any nodes it leaves orphaned.
    pub fn remove_segment(&mut self, id: SegmentId) -> Option<Segment> {
        let s = self.segments.remove(&id)?;
        self.rules.forget_segment(id);
        for n in [s.a, s.b] {
            let list = self.adj.get_mut(&n).expect("adjacency");
            list.retain(|x| *x != id);
            if list.is_empty() {
                self.adj.remove(&n);
                let node = self.nodes.remove(&n).expect("node");
                self.by_pos.remove(&node.pos);
                self.rules.forget_node(n);
            }
        }
        Some(s)
    }

    /// Split a straight segment at lattice point `p` (strictly inside it). Returns the new node.
    fn split_at(&mut self, seg: SegmentId, p: HalfPos) -> NodeId {
        let s = self.segments[&seg].clone();
        let (pa, pb) = (self.nodes[&s.a].pos.world(), self.nodes[&s.b].pos.world());
        let len = (pb - pa).length();
        let cut = (p.world() - pa).length();
        // Keep the road surface where it was: halves resample the old profile.
        let old = |d: f32| self.elevation_at(seg, d, len);
        let half = |from: f32, to: f32| -> Vec<f32> {
            let n = (((to - from) / PROFILE_STEP).ceil() as usize).max(1);
            (0..=n).map(|i| old(from + (to - from) * i as f32 / n as f32)).collect()
        };
        let (p1, p2) = (half(0.0, cut), half(cut, len));
        let zc = old(cut);
        let n = self.get_or_add_node(p, |_| zc);
        // Insert the halves first so the endpoints are never orphaned.
        let h1 = self.insert_segment(Segment { a: s.a, b: n, profile: p1, ..s.clone() });
        let h2 = self.insert_segment(Segment { a: n, b: s.b, profile: p2, ..s });
        let cfg = self.rules.segment(seg).cloned();
        self.remove_segment(seg);
        self.rules.copy_segment(cfg, &[h1, h2]);
        n
    }

    /// Split whichever straight segment strictly contains `p`, if any.
    fn split_line_at(&mut self, p: HalfPos) -> Option<NodeId> {
        let (sid, ..) = self
            .straight_lines()
            .into_iter()
            .find(|&(_, c, e, m)| c.dir_to(p).is_some_and(|(dd, k)| dd == e && k > 0 && k < m))?;
        Some(self.split_at(sid, p))
    }

    /// Straight segments as (id, start, dir, steps).
    fn straight_lines(&self) -> Vec<(SegmentId, HalfPos, Dir8, i32)> {
        self.segments
            .iter()
            .filter(|(_, s)| s.shape == Shape::Straight)
            .map(|(&id, s)| {
                let pa = self.nodes[&s.a].pos;
                let (d, n) = pa.dir_to(self.nodes[&s.b].pos).expect("aligned");
                (id, pa, d, n)
            })
            .collect()
    }

    /// Add road pieces, splitting at crossings, T-junctions and existing nodes.
    /// Returns the ids of the new segments. Geometric validity (overlaps,
    /// junction spacing) is checked separately by the geometry layer.
    pub fn add_pieces(
        &mut self,
        pieces: &[Piece],
        preset: PresetId,
        elevation: impl Fn(Vec2) -> f32 + Copy,
    ) -> Result<Vec<SegmentId>, NetworkError> {
        self.add_pieces_graded(pieces, preset, elevation, |_| f32::INFINITY)
    }

    /// [`Self::add_pieces`], applying the slope rules with each preset's grade
    /// limit (`grade(preset)`). Profiles of existing segments next to new
    /// junctions are reshaped too.
    pub fn add_pieces_graded(
        &mut self,
        pieces: &[Piece],
        preset: PresetId,
        ground: impl Fn(Vec2) -> f32 + Copy,
        grade: impl Fn(PresetId) -> f32 + Copy,
    ) -> Result<Vec<SegmentId>, NetworkError> {
        let mut new_ids = vec![];
        for piece in pieces {
            if piece.a == piece.b {
                return Err(NetworkError::ZeroLength);
            }
            // Diagonal and curved pieces are level: at an existing road's
            // surface if they start or end on one, otherwise at the mean ground.
            let orthogonal = piece.shape == Shape::Straight && piece.a.dir_to(piece.b).is_some_and(|(d, _)| !d.is_diagonal());
            let level = if orthogonal {
                None
            } else {
                let mean = {
                    let line = shape_centerline(piece.a.world(), piece.b.world(), piece.shape);
                    line.iter().map(|c| ground(c.p)).sum::<f32>() / line.len() as f32
                };
                Some(self.surface_at(piece.a).or_else(|| self.surface_at(piece.b)).unwrap_or(mean))
            };
            let elevation = move |p: Vec2| level.unwrap_or_else(|| ground(p));
            let first_new = new_ids.len();
            let first_new_node = self.next_node;
            match piece.shape {
                Shape::Straight => {
                    let (d, n) = piece.a.dir_to(piece.b).ok_or(NetworkError::NotAligned)?;
                    // Split existing segments where the new one crosses them or ends on them.
                    let mut cuts: Vec<i32> = vec![0, n];
                    for (sid, c, e, m) in self.straight_lines() {
                        let (dv, ev) = (d.offset(), e.offset());
                        let det = -dv.0 * ev.1 + ev.0 * dv.1;
                        let (rx, ry) = (c.x - piece.a.x, c.y - piece.a.y);
                        if det == 0 {
                            // Parallel: collinear nodes are handled via existing nodes below.
                            for k in [0, n] {
                                let p = piece.a.step(d, k);
                                if let Some((dd, kk)) = c.dir_to(p)
                                    && (dd == e)
                                    && kk > 0
                                    && kk < m
                                    && !self.by_pos.contains_key(&p)
                                {
                                    self.split_line_at(p);
                                }
                            }
                            continue;
                        }
                        // a + t·d = c + u·e  ⇒  t·d − u·e = r.
                        let t_num = rx * -ev.1 - (-ev.0) * ry;
                        let u_num = dv.0 * ry - dv.1 * rx;
                        if t_num % det != 0 || u_num % det != 0 {
                            // Crossing off-lattice: reject only if it actually happens inside both.
                            let (t, u) = (t_num as f32 / det as f32, u_num as f32 / det as f32);
                            if t > 0.0 && t < n as f32 && u > 0.0 && u < m as f32 {
                                return Err(NetworkError::OffLatticeCrossing);
                            }
                            continue;
                        }
                        let (t, u) = (t_num / det, u_num / det);
                        if t < 0 || t > n || u < 0 || u > m {
                            continue;
                        }
                        let p = piece.a.step(d, t);
                        if u > 0 && u < m && !self.by_pos.contains_key(&p) {
                            let _ = sid;
                            self.split_line_at(p);
                        }
                        cuts.push(t);
                    }
                    // Existing nodes on the new line.
                    for k in 1..n {
                        if self.by_pos.contains_key(&piece.a.step(d, k)) {
                            cuts.push(k);
                        }
                    }
                    cuts.sort();
                    cuts.dedup();
                    for w in cuts.windows(2) {
                        let a = self.get_or_add_node(piece.a.step(d, w[0]), elevation);
                        let b = self.get_or_add_node(piece.a.step(d, w[1]), elevation);
                        let exists = self.node_segments(a).iter().any(|s| {
                            let sg = &self.segments[s];
                            sg.shape == Shape::Straight && ((sg.a == a && sg.b == b) || (sg.a == b && sg.b == a))
                        });
                        if !exists {
                            let id = self.insert_segment(Segment {
                                a,
                                b,
                                shape: Shape::Straight,
                                preset,
                                level: Level::Ground,
                                profile: vec![],
                            });
                            self.fit_profile(id, elevation);
                            new_ids.push(id);
                        }
                    }
                }
                Shape::Curve { .. } => {
                    // Endpoints may land inside existing straight segments.
                    for p in [piece.a, piece.b] {
                        if self.by_pos.contains_key(&p) {
                            continue;
                        }
                        if let Some((sid, ..)) = self
                            .straight_lines()
                            .into_iter()
                            .find(|&(_, c, e, m)| c.dir_to(p).is_some_and(|(dd, k)| dd == e && k > 0 && k < m))
                        {
                            self.split_at(sid, p);
                        }
                    }
                    let a = self.get_or_add_node(piece.a, elevation);
                    let b = self.get_or_add_node(piece.b, elevation);
                    let id =
                        self.insert_segment(Segment { a, b, shape: piece.shape, preset, level: Level::Ground, profile: vec![] });
                    self.fit_profile(id, elevation);
                    new_ids.push(id);
                }
            }
            if let Some(level) = level {
                // Crossings this piece created take its level (the crossed road is
                // reshaped around them); pre-existing nodes must already match.
                for &id in &new_ids[first_new..] {
                    let sg = &self.segments[&id];
                    for n in [sg.a, sg.b] {
                        if n >= first_new_node {
                            self.nodes.get_mut(&n).expect("node").elevation = level;
                        }
                    }
                }
                for &id in &new_ids[first_new..] {
                    let sg = &self.segments[&id];
                    for n in [sg.a, sg.b] {
                        if (self.nodes[&n].elevation - level).abs() > LEVEL_TOLERANCE {
                            return Err(NetworkError::NotLevel);
                        }
                    }
                }
            }
        }
        // Slope rules for the new segments and everything meeting them.
        let mut reshape: BTreeSet<SegmentId> = BTreeSet::new();
        for &id in &new_ids {
            let sg = &self.segments[&id];
            for n in [sg.a, sg.b] {
                reshape.extend(self.node_segments(n).iter().copied());
            }
        }
        for id in reshape {
            let g = grade(self.segments[&id].preset);
            self.shape_profile(id, g);
        }
        Ok(new_ids)
    }

    /// Change the elevation of a node.
    /// Change a segment's preset (in-place upgrade). Returns the old preset.
    pub fn set_preset(&mut self, seg: SegmentId, preset: PresetId) -> Option<PresetId> {
        self.segments.get_mut(&seg).map(|s| std::mem::replace(&mut s.preset, preset))
    }

    /// Existing segments lying exactly along a piece (same line span, or the same curve).
    pub fn segments_along(&self, piece: &Piece) -> Vec<SegmentId> {
        let on_span = |p: HalfPos| -> bool {
            if p == piece.a {
                return true;
            }
            match (piece.a.dir_to(piece.b), piece.a.dir_to(p)) {
                (Some((d, n)), Some((dp, k))) => d == dp && k <= n,
                _ => false,
            }
        };
        self.segments
            .iter()
            .filter(|(_, s)| {
                let (pa, pb) = (self.nodes[&s.a].pos, self.nodes[&s.b].pos);
                match (piece.shape, s.shape) {
                    (Shape::Straight, Shape::Straight) => on_span(pa) && on_span(pb),
                    (Shape::Curve { .. }, Shape::Curve { .. }) => {
                        (pa == piece.a && pb == piece.b) || (pa == piece.b && pb == piece.a)
                    }
                    _ => false,
                }
            })
            .map(|(id, _)| *id)
            .collect()
    }

    pub fn set_elevation(&mut self, n: NodeId, z: f32) {
        if let Some(node) = self.nodes.get_mut(&n) {
            node.elevation = z;
        }
    }

    pub fn hash_into(&self, h: &mut isopolis_geom::StableHasher) {
        for (id, n) in &self.nodes {
            h.u32(*id);
            h.u32(n.pos.x as u32);
            h.u32(n.pos.y as u32);
            h.f32(n.elevation);
        }
        for (id, s) in &self.segments {
            h.u32(*id);
            h.u32(s.a);
            h.u32(s.b);
            h.u32(s.preset as u32);
            for z in &s.profile {
                h.f32(*z);
            }
        }
        self.rules.hash_into(h);
        for m in &self.manual_props {
            h.write(m.prop.as_bytes());
            h.f32(m.pos.x);
            h.f32(m.pos.y);
            h.f32(m.heading);
        }
        for p in &self.hidden_props {
            h.f32(p.x);
            h.f32(p.y);
        }
    }
}

/// World-space length of one lattice step in a direction.
pub fn lattice_step_len(d: Dir8) -> f32 {
    if d.is_diagonal() { HALF * std::f32::consts::SQRT_2 } else { HALF }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat(_: Vec2) -> f32 {
        5.0
    }

    #[test]
    fn curve_end_is_on_lattice_with_positive_leads() {
        for (d0, d1) in [(Dir8::E, Dir8::NE), (Dir8::E, Dir8::N), (Dir8::NE, Dir8::N), (Dir8::N, Dir8::NW), (Dir8::E, Dir8::SE)] {
            for width in [1u8, 2] {
                for r in [48.0, 64.0, 96.0] {
                    let a = HalfPos::new(if width == 1 { 1 } else { 0 }, if width == 1 { 1 } else { 0 });
                    // Start must be valid for d0.
                    let a = if on_centerline(a, width, d0) { a } else { HalfPos::new(a.x + 1, a.y) };
                    assert!(on_centerline(a, width, d0));
                    let e = curve_end(a, d0, d1, r, width).expect("curve end");
                    assert!(on_centerline(e, width, d1));
                    let (l1, l2) = curve_leads(a.world(), e.world(), d0.vec(), d1.vec(), r).unwrap();
                    assert!(l1 >= -1e-3 && l2 >= -1e-3 && l1 + l2 < 4.0 * HALF, "{d0:?}->{d1:?} w{width} r{r}: leads {l1} {l2}");
                    let line = shape_centerline(a.world(), e.world(), Shape::Curve { start_dir: d0, end_dir: d1, radius: r });
                    assert!((line[0].p - a.world()).length() < 1e-3);
                    assert!((line.last().unwrap().p - e.world()).length() < 1e-3);
                    // Smooth: consecutive tangents turn by at most ~5°.
                    for w in line.windows(2) {
                        assert!(w[0].dir.angle_to(w[1].dir).abs() < 0.1);
                    }
                }
            }
        }
    }

    #[test]
    fn crossing_splits_both_segments() {
        let mut n = RoadNetwork::new();
        let p = Piece { a: HalfPos::new(1, 11), b: HalfPos::new(21, 11), shape: Shape::Straight };
        n.add_pieces(&[p], 0, flat).unwrap();
        let q = Piece { a: HalfPos::new(11, 1), b: HalfPos::new(11, 21), shape: Shape::Straight };
        n.add_pieces(&[q], 0, flat).unwrap();
        assert_eq!(n.segment_count(), 4);
        let center = n.node_at(HalfPos::new(11, 11)).unwrap();
        assert_eq!(n.node_segments(center).len(), 4);
    }

    #[test]
    fn t_junction_and_duplicates() {
        let mut n = RoadNetwork::new();
        n.add_pieces(&[Piece { a: HalfPos::new(1, 11), b: HalfPos::new(21, 11), shape: Shape::Straight }], 0, flat).unwrap();
        n.add_pieces(&[Piece { a: HalfPos::new(11, 11), b: HalfPos::new(11, 21), shape: Shape::Straight }], 0, flat).unwrap();
        assert_eq!(n.segment_count(), 3);
        // Re-drawing an existing stretch adds nothing.
        let added =
            n.add_pieces(&[Piece { a: HalfPos::new(1, 11), b: HalfPos::new(21, 11), shape: Shape::Straight }], 0, flat).unwrap();
        assert!(added.is_empty());
        assert_eq!(n.segment_count(), 3);
    }

    #[test]
    fn off_lattice_diagonal_crossing_rejected() {
        let mut n = RoadNetwork::new();
        // y − x = 1 (width-1 NE line) and y + x = 22 (width-2 NW line) meet at x = 10.5.
        n.add_pieces(&[Piece { a: HalfPos::new(0, 1), b: HalfPos::new(20, 21), shape: Shape::Straight }], 0, flat).unwrap();
        let err = n.add_pieces(&[Piece { a: HalfPos::new(0, 22), b: HalfPos::new(20, 2), shape: Shape::Straight }], 0, flat);
        assert_eq!(err, Err(NetworkError::OffLatticeCrossing));
    }

    #[test]
    fn diagonal_footprint_is_staircase() {
        let cat = RoadCatalog::builtin();
        let street = cat.preset_id("street").unwrap();
        let avenue = cat.preset_id("boulevard").unwrap();
        let mut n = RoadNetwork::new();
        // Width-1 diagonal through edge midpoints: y − x odd.
        let ids = n
            .add_pieces(&[Piece { a: HalfPos::new(10, 11), b: HalfPos::new(30, 31), shape: Shape::Straight }], street, flat)
            .unwrap();
        let fp = n.segment_footprint(ids[0], &cat);
        // 2-cell staircase: ~2 cells per diagonal step (10 steps of a cell).
        assert!((18..=22).contains(&fp.len()), "width-1 diagonal staircase: {} cells", fp.len());
        let ids = n
            .add_pieces(&[Piece { a: HalfPos::new(40, 0), b: HalfPos::new(60, 20), shape: Shape::Straight }], avenue, flat)
            .unwrap();
        let fp = n.segment_footprint(ids[0], &cat);
        assert!((28..=32).contains(&fp.len()), "width-2 diagonal staircase: {} cells", fp.len());
    }

    #[test]
    fn slope_rules() {
        // Ground rising 5 % to the east.
        let ground = |p: Vec2| 10.0 + p.x * 0.05;
        let grade = |_: PresetId| 0.12;
        let mut n = RoadNetwork::new();
        // East-west road climbs; its knots bend only on cell-corner lines.
        let ids = n
            .add_pieces_graded(
                &[Piece { a: HalfPos::new(1, 21), b: HalfPos::new(41, 21), shape: Shape::Straight }],
                0,
                ground,
                grade,
            )
            .unwrap();
        let ew = ids[0];
        let pr = n.segment(ew).profile.clone();
        assert!(pr.last().unwrap() - pr[0] > 5.0, "climbs: {pr:?}");
        // A north-south road crosses it: level across, so the crossing is a level pad.
        n.add_pieces_graded(
            &[Piece { a: HalfPos::new(21, 1), b: HalfPos::new(21, 41), shape: Shape::Straight }],
            0,
            ground,
            grade,
        )
        .unwrap();
        let x = n.node_at(HalfPos::new(21, 21)).unwrap();
        let z0 = n.node(x).elevation;
        for &sid in n.node_segments(x) {
            let sg = n.segment(sid);
            let at_a = sg.a == x;
            let pr = &sg.profile;
            let k = (JUNCTION_FLAT / PROFILE_STEP) as usize;
            for i in 0..=k {
                let v = if at_a { pr[i] } else { pr[pr.len() - 1 - i] };
                assert!((v - z0).abs() < 1e-4, "flat next to the junction: {pr:?}");
            }
            assert!(n.max_grade(sid, n.centerline(sid).last().unwrap().s) <= 0.12 + 1e-4);
        }
        // Diagonal on the slope is level, at the height of the road it starts on.
        let ids = n
            .add_pieces_graded(
                &[Piece { a: HalfPos::new(9, 21), b: HalfPos::new(9 - 6, 21 + 6), shape: Shape::Straight }],
                0,
                ground,
                grade,
            )
            .unwrap();
        let d = n.segment(ids[0]);
        assert!(d.profile.iter().all(|v| (v - d.profile[0]).abs() < 1e-4), "{:?}", d.profile);
    }
}
