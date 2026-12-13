//! Derived road geometry: segment trims, junction shapes, footprints,
//! render meshes and terrain grading targets.

use crate::NetworkError;
use crate::catalog::{CenterLine, LaneDir, RoadCatalog, Section, SectionKind, StripKind, Surface, ZoneRole};
use crate::network::{CenterPoint, NodeId, RoadNetwork, SegmentId, Shape, diagonality};
use crate::rules::{self, Arrows, LegControl, LegInfo, ResolvedControl, UTURN};
use glam::{Vec2, Vec3};
use isopolis_geom::{CELL, Cell, Dir8};
use std::collections::{BTreeMap, BTreeSet};

/// Height of raised strips (sidewalks, medians) above the carriageway.
pub const CURB_HEIGHT: f32 = 0.15;
/// Terrain is graded this far below the road surface.
const GRADE_DROP: f32 = 0.12;
/// Space between the junction edge and the stop line when a crosswalk is present.
const CROSSWALK_ROOM: f32 = 5.5;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NodeKind {
    /// Two collinear legs of the same preset: lanes continue directly.
    Pass,
    DeadEnd,
    Junction,
}

/// One road arriving at a node, oriented away from the node.
#[derive(Clone, Debug, PartialEq)]
pub struct Leg {
    pub seg: SegmentId,
    /// The node is the segment's `a` end.
    pub at_a: bool,
    /// Unit direction away from the node.
    pub dir: Vec2,
    pub angle: f32,
    /// Paved (carriageway) and outer half-widths: (left, right) looking away from the node.
    pub paved: (f32, f32),
    pub outer: (f32, f32),
    pub trim: f32,
    pub lane_trim: f32,
    pub crosswalk: bool,
    /// Corner fill material on each side (looking away from the node).
    pub side_fill: (Option<StripKind>, Option<StripKind>),
    /// Lattice direction away from the node (configuration key).
    pub dir8: Dir8,
    /// Car lanes arriving at / leaving the node.
    pub lanes_in: usize,
    pub lanes_out: usize,
    /// Movements this leg may make (after turn restrictions).
    pub available: Arrows,
    /// Resolved arrows per arriving lane (index 0 = curb).
    pub arrows: Vec<Arrows>,
    /// Whether the arrows differ from the defaults (painted even on one-lane approaches).
    pub arrows_custom: bool,
    pub control: LegControl,
}

#[derive(Clone, Debug, PartialEq)]
pub struct JunctionGeom {
    pub node: NodeId,
    pub kind: NodeKind,
    pub center: Vec3,
    pub legs: Vec<Leg>,
    /// Paved polygon (counter-clockwise), empty for pass-through nodes.
    pub paved: Vec<Vec3>,
    /// Corner fills: (material, inner curve, outer curve) sampled with equal counts.
    pub corners: Vec<(StripKind, Vec<Vec3>, Vec<Vec3>)>,
    pub footprint: Vec<Cell>,
    /// Two-way dead end: the road keeps its width and ends in a rounded
    /// ("pill") cap with this corner radius; the cap's far edge is at the node.
    pub bulb: Option<f32>,
    /// Junction control resolved from defaults and configuration.
    pub control: ResolvedControl,
}

#[derive(Clone, Debug, PartialEq)]
pub struct SegGeom {
    pub line: Vec<CenterPoint>,
    pub length: f32,
    /// Max diagonality along the segment (decides which optional strips exist).
    pub content_f: f32,
    pub trim_a: f32,
    pub trim_b: f32,
    pub lane_trim_a: f32,
    pub lane_trim_b: f32,
    pub footprint: Vec<Cell>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct NetworkGeometry {
    pub segs: BTreeMap<SegmentId, SegGeom>,
    pub nodes: BTreeMap<NodeId, JunctionGeom>,
    /// All cells covered by roads.
    pub road_cells: BTreeSet<Cell>,
}

fn solve2(a: Vec2, b: Vec2, rhs: Vec2) -> Option<(f32, f32)> {
    // x·a + y·b = rhs
    let det = a.perp_dot(b);
    if det.abs() < 1e-5 {
        return None;
    }
    Some((rhs.perp_dot(b) / det, a.perp_dot(rhs) / det))
}

/// Intersection of two lines given as point + direction.
fn line_intersect(p: Vec2, d: Vec2, q: Vec2, e: Vec2) -> Option<Vec2> {
    let (t, _) = solve2(d, -e, q - p)?;
    Some(p + d * t)
}

fn quad_bezier(a: Vec3, c: Vec3, b: Vec3, n: usize) -> Vec<Vec3> {
    (0..=n)
        .map(|i| {
            let t = i as f32 / n as f32;
            a * (1.0 - t) * (1.0 - t) + c * 2.0 * t * (1.0 - t) + b * t * t
        })
        .collect()
}

/// `n + 1` points evenly spaced by arc length along a polyline.
fn polyline_samples(pts: &[Vec3], n: usize) -> Vec<Vec3> {
    let lens: Vec<f32> = pts.windows(2).map(|w| w[0].distance(w[1])).collect();
    let total: f32 = lens.iter().sum::<f32>().max(1e-6);
    (0..=n)
        .map(|k| {
            let mut s = total * k as f32 / n as f32;
            for (i, &l) in lens.iter().enumerate() {
                if s <= l || i == lens.len() - 1 {
                    return pts[i].lerp(pts[i + 1], (s / l.max(1e-6)).clamp(0.0, 1.0));
                }
                s -= l;
            }
            pts[pts.len() - 1]
        })
        .collect()
}

fn ccw_angle(from: f32, to: f32) -> f32 {
    let mut d = to - from;
    while d <= 1e-4 {
        d += std::f32::consts::TAU;
    }
    d
}

fn point_in_polygon(q: Vec2, poly: &[Vec2]) -> bool {
    let mut inside = false;
    let n = poly.len();
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        if (a.y > q.y) != (b.y > q.y) && q.x < (b.x - a.x) * (q.y - a.y) / (b.y - a.y) + a.x {
            inside = !inside;
        }
    }
    inside
}

fn rasterize_polygons(polys: &[Vec<Vec2>]) -> Vec<Cell> {
    let pts: Vec<Vec2> = polys.iter().flatten().copied().collect();
    if pts.is_empty() {
        return vec![];
    }
    let (mut lo, mut hi) = (Vec2::splat(f32::MAX), Vec2::splat(f32::MIN));
    for p in &pts {
        lo = lo.min(*p);
        hi = hi.max(*p);
    }
    let (c0, c1) = (Cell::from_world(lo), Cell::from_world(hi));
    let mut out = vec![];
    for y in c0.y..=c1.y {
        for x in c0.x..=c1.x {
            let mut n = 0;
            for sy in 0..4 {
                for sx in 0..4 {
                    let q = Vec2::new((x as f32 + (sx as f32 + 0.5) / 4.0) * CELL, (y as f32 + (sy as f32 + 0.5) / 4.0) * CELL);
                    if polys.iter().any(|p| p.len() >= 3 && point_in_polygon(q, p)) {
                        n += 1;
                    }
                }
            }
            if n >= 4 {
                out.push(Cell::new(x, y));
            }
        }
    }
    out
}

/// Sample a centerline at arc length `s`: position, unit tangent.
pub fn sample_line(line: &[CenterPoint], s: f32) -> (Vec2, Vec2) {
    let s = s.clamp(0.0, line.last().map(|c| c.s).unwrap_or(0.0));
    let i = line.partition_point(|c| c.s <= s).clamp(1, line.len().max(2) - 1);
    let (a, b) = (&line[i - 1], &line[i.min(line.len() - 1)]);
    let span = (b.s - a.s).max(1e-6);
    let t = ((s - a.s) / span).clamp(0.0, 1.0);
    (a.p.lerp(b.p, t), a.dir.lerp(b.dir, t).normalize_or(a.dir))
}

/// Segments and nodes whose geometry an update recomputed (present in the new network).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GeometryChange {
    pub segs: BTreeSet<SegmentId>,
    pub nodes: BTreeSet<NodeId>,
    /// Unchanged segments whose trims a recomputed node moved (their lanes change).
    pub trimmed: BTreeSet<SegmentId>,
}

impl GeometryChange {
    /// Combine with a later change (applied on top of this one).
    pub fn merge(&mut self, later: GeometryChange) {
        self.segs.extend(later.segs);
        self.nodes.extend(later.nodes);
        self.trimmed.extend(later.trimmed);
        self.trimmed.retain(|s| !self.segs.contains(s));
    }
}

impl NetworkGeometry {
    pub fn build(net: &RoadNetwork, cat: &RoadCatalog) -> Self {
        let mut g = NetworkGeometry::default();
        let segs: BTreeSet<SegmentId> = net.segments().map(|(id, _)| id).collect();
        let nodes: BTreeSet<NodeId> = net.nodes().map(|(id, _)| id).collect();
        g.rebuild_parts(net, cat, &mut GeometryChange { segs, nodes, ..Default::default() });
        g
    }

    /// Bring the geometry built for `old` up to date with `new`, recomputing only
    /// what changed: segments that differ (or whose configuration differs), nodes
    /// that differ, and the end nodes of changed or removed segments. A node's
    /// geometry depends only on the node, its configuration and its segments, so
    /// the result equals a full [`build`](Self::build) of `new`.
    pub fn update(&mut self, old: &RoadNetwork, new: &RoadNetwork, cat: &RoadCatalog) -> GeometryChange {
        let mut ch = GeometryChange::default();
        for (id, s) in &new.segments {
            if old.segments.get(id) != Some(s) || old.rules.segment(*id) != new.rules.segment(*id) {
                ch.segs.insert(*id);
                ch.nodes.extend([s.a, s.b]);
            }
        }
        for (id, s) in &old.segments {
            if !new.segments.contains_key(id) {
                self.segs.remove(id);
                ch.nodes.extend([s.a, s.b].into_iter().filter(|n| new.has_node(*n)));
            }
        }
        for (id, n) in new.nodes() {
            if !old.has_node(id)
                || old.node(id) != n
                || old.node_segments(id) != new.node_segments(id)
                || old.rules.junction(id) != new.rules.junction(id)
            {
                ch.nodes.insert(id);
            }
        }
        let gone: Vec<NodeId> = self.nodes.keys().copied().filter(|n| !new.has_node(*n)).collect();
        for n in gone {
            self.nodes.remove(&n);
        }
        self.rebuild_parts(new, cat, &mut ch);
        ch
    }

    /// Recompute the given segments and nodes (the end nodes of every listed
    /// segment must be listed too), then the road cells.
    fn rebuild_parts(&mut self, net: &RoadNetwork, cat: &RoadCatalog, ch: &mut GeometryChange) {
        for &id in &ch.segs {
            let line = net.centerline(id);
            let length = line.last().map(|c| c.s).unwrap_or(0.0);
            let content_f = line.iter().map(|c| diagonality(c.dir)).fold(0.0, f32::max);
            let footprint = net.segment_footprint(id, cat);
            self.segs.insert(
                id,
                SegGeom { line, length, content_f, trim_a: 0.0, trim_b: 0.0, lane_trim_a: 0.0, lane_trim_b: 0.0, footprint },
            );
        }
        for &nid in &ch.nodes {
            let jg = self.build_node(net, cat, nid, net.node(nid).elevation);
            self.nodes.insert(nid, jg);
        }
        // Write trims back to segments.
        for nid in &ch.nodes {
            for leg in &self.nodes[nid].legs {
                let sg = self.segs.get_mut(&leg.seg).expect("segment");
                let before = (sg.trim_a, sg.lane_trim_a, sg.trim_b, sg.lane_trim_b);
                if leg.at_a {
                    sg.trim_a = leg.trim;
                    sg.lane_trim_a = leg.lane_trim;
                } else {
                    sg.trim_b = leg.trim;
                    sg.lane_trim_b = leg.lane_trim;
                }
                if before != (sg.trim_a, sg.lane_trim_a, sg.trim_b, sg.lane_trim_b) && !ch.segs.contains(&leg.seg) {
                    ch.trimmed.insert(leg.seg);
                }
            }
        }
        // Junction shapes need final trims; build them now.
        for &nid in &ch.nodes {
            self.shape_node(net, nid);
        }
        self.road_cells.clear();
        for sg in self.segs.values() {
            self.road_cells.extend(sg.footprint.iter().copied());
        }
        for jg in self.nodes.values() {
            self.road_cells.extend(jg.footprint.iter().copied());
        }
    }

    /// Section of a segment at a centerline direction, relative to `a → b`.
    pub fn section_at(&self, net: &RoadNetwork, cat: &RoadCatalog, seg: SegmentId, dir: Vec2) -> Section {
        let sg = &self.segs[&seg];
        let empty = BTreeMap::new();
        let zones = net.rules.segment(seg).map(|c| &c.zones).unwrap_or(&empty);
        cat.section_with(net.segment(seg).preset, diagonality(dir), sg.content_f, zones)
    }

    fn build_node(&self, net: &RoadNetwork, cat: &RoadCatalog, nid: NodeId, elevation: f32) -> JunctionGeom {
        let node = net.node(nid);
        let mut legs = vec![];
        for &sid in net.node_segments(nid) {
            let seg = net.segment(sid);
            let sg = &self.segs[&sid];
            // A segment can touch the same node twice only if it's a loop; not allowed.
            let at_a = seg.a == nid;
            let dir = if at_a { sg.line[0].dir } else { -sg.line[sg.line.len() - 1].dir };
            let sec = self.section_at(net, cat, sid, dir);
            let (cl, cr) = sec.carriageway();
            let (ol, or) = sec.extents();
            let fill = |left: bool| {
                if sec.has_sidewalk(left) { Some(StripKind::Sidewalk) } else { sec.outer_strip(left) }
            };
            // Looking away from the node: at `a` that's the a→b direction; at `b` sides swap.
            let (into, out) = if at_a { (LaneDir::Backward, LaneDir::Forward) } else { (LaneDir::Forward, LaneDir::Backward) };
            let (lanes_in, lanes_out) = (sec.lanes(into).len(), sec.lanes(out).len());
            let (paved, outer, side_fill) = if at_a {
                ((cl, cr), (ol, or), (fill(true), fill(false)))
            } else {
                ((cr, cl), (or, ol), (fill(false), fill(true)))
            };
            legs.push(Leg {
                seg: sid,
                at_a,
                dir,
                angle: dir.y.atan2(dir.x),
                paved,
                outer,
                trim: 0.0,
                lane_trim: 0.0,
                crosswalk: false,
                side_fill,
                dir8: net.dir_from(sid, nid),
                lanes_in,
                lanes_out,
                available: 0,
                arrows: vec![],
                arrows_custom: false,
                control: LegControl::Priority,
            });
        }
        legs.sort_by(|a, b| a.angle.total_cmp(&b.angle).then(a.seg.cmp(&b.seg)));
        let n = legs.len();
        let kind = if n == 1 {
            NodeKind::DeadEnd
        } else if n == 2
            && legs[0].dir.dot(legs[1].dir) < -0.999
            && net.segment(legs[0].seg).preset == net.segment(legs[1].seg).preset
        {
            NodeKind::Pass
        } else {
            NodeKind::Junction
        };
        if kind == NodeKind::Junction {
            let mut trims = vec![1.0f32; n];
            for i in 0..n {
                let j = (i + 1) % n;
                let theta = ccw_angle(legs[i].angle, legs[j].angle);
                if theta >= 170f32.to_radians() {
                    continue;
                }
                let (ui, uj) = (legs[i].dir, legs[j].dir);
                let (ni, nj) = (ui.perp(), uj.perp());
                let radius = cat
                    .base_of(net.segment(legs[i].seg).preset)
                    .curb_radius
                    .max(cat.base_of(net.segment(legs[j].seg).preset).curb_radius);
                // Curb return tangent length. Obtuse/right corners use the full
                // radius (R / tan(θ/2) ≤ R); acute corners get a tighter return
                // (R · tan(θ/2)) instead of a fillet that grows without bound.
                let half = (theta * 0.5).tan();
                let tangent = if theta < std::f32::consts::FRAC_PI_2 { radius * half } else { radius / half };
                // Paved edges: leg i left, leg j right.
                let rhs = -nj * legs[j].paved.1 - ni * legs[i].paved.0;
                if let Some((si, sj)) = solve2(ui, -uj, rhs) {
                    trims[i] = trims[i].max(si + tangent);
                    trims[j] = trims[j].max(sj + tangent);
                }
                // Outer (sidewalk) edges must clear each other at right/obtuse
                // corners. At acute corners they meet far out; the corner fill
                // reaches that point instead (see `shape_node`).
                let rhs = -nj * legs[j].outer.1 - ni * legs[i].outer.0;
                if theta >= std::f32::consts::FRAC_PI_2 - 1e-3
                    && let Some((si, sj)) = solve2(ui, -uj, rhs)
                {
                    trims[i] = trims[i].max(si + 1.0);
                    trims[j] = trims[j].max(sj + 1.0);
                }
            }
            for (k, leg) in legs.iter_mut().enumerate() {
                leg.trim = trims[k];
                let default =
                    n >= 3 && leg.side_fill.0 == Some(StripKind::Sidewalk) && leg.side_fill.1 == Some(StripKind::Sidewalk);
                leg.crosswalk = net.rules.leg(nid, leg.dir8).and_then(|c| c.crosswalk).unwrap_or(default);
                leg.lane_trim = leg.trim + if leg.crosswalk { CROSSWALK_ROOM } else { 0.5 };
            }
        }
        // Two-way dead ends get a rounded end cap within the road's width
        // (a semicircle when symmetric); one-way roads just stop.
        let mut bulb = None;
        if kind == NodeKind::DeadEnd && legs[0].lanes_in > 0 && legs[0].lanes_out > 0 {
            let leg = &mut legs[0];
            let r = leg.paved.0.min(leg.paved.1);
            leg.trim = r;
            leg.lane_trim = r;
            bulb = Some(r);
        }
        let mut control = ResolvedControl::default();
        if kind != NodeKind::Pass {
            let cfg = net.rules.junction(nid);
            for i in 0..n {
                let mut avail = 0;
                for j in 0..n {
                    if legs[j].lanes_out == 0 {
                        continue;
                    }
                    if i == j {
                        if kind == NodeKind::DeadEnd {
                            avail |= UTURN;
                        }
                        continue;
                    }
                    avail |= rules::movement(-legs[i].dir, legs[j].dir, false);
                }
                let leg_cfg = cfg.and_then(|c| c.legs.get(&legs[i].dir8.index()));
                let banned = leg_cfg.map(|c| c.banned).unwrap_or(0);
                let can_u = if legs[i].lanes_out > 0 { UTURN } else { 0 };
                let leg = &mut legs[i];
                leg.available = avail & !banned;
                leg.arrows = rules::default_arrows(leg.lanes_in, leg.available);
                if let Some(c) = leg_cfg {
                    for (&k, &a) in &c.lane_arrows {
                        let a = a & (leg.available | can_u) & !banned;
                        if (k as usize) < leg.arrows.len() && a != 0 && leg.arrows[k as usize] != a {
                            leg.arrows[k as usize] = a;
                            leg.arrows_custom = true;
                        }
                    }
                }
            }
            let infos: Vec<LegInfo> = legs
                .iter()
                .map(|l| {
                    let base = cat.base_of(net.segment(l.seg).preset);
                    let rank = base.straight.iter().filter(|s| matches!(s, crate::catalog::Slot::Lane { .. })).count() as u32;
                    LegInfo { dir: l.dir, dir8: l.dir8, rank, lanes_in: l.lanes_in }
                })
                .collect();
            control = rules::resolve_control(&infos, cfg);
            for (leg, c) in legs.iter_mut().zip(&control.legs) {
                leg.control = *c;
            }
        }
        JunctionGeom {
            node: nid,
            kind,
            center: node.pos.world().extend(elevation),
            legs,
            paved: vec![],
            corners: vec![],
            footprint: vec![],
            bulb,
            control,
        }
    }

    /// Left/right edge points of a leg at its trim, at lateral offsets, with elevation.
    fn leg_points(&self, net: &RoadNetwork, leg: &Leg, offs: (f32, f32), at: f32) -> (Vec3, Vec3, Vec2) {
        let sg = &self.segs[&leg.seg];
        let s = if leg.at_a { at } else { sg.length - at };
        let (p, d) = sample_line(&sg.line, s);
        let away = if leg.at_a { d } else { -d };
        let n = away.perp();
        let z = net.elevation_at(leg.seg, s, sg.length);
        ((p + n * offs.0).extend(z), (p - n * offs.1).extend(z), away)
    }

    fn shape_node(&mut self, net: &RoadNetwork, nid: NodeId) {
        let mut jg = self.nodes.remove(&nid).expect("node");
        if jg.kind == NodeKind::Pass {
            self.nodes.insert(nid, jg);
            return;
        }
        let n = jg.legs.len();
        let pts: Vec<_> = jg.legs.iter().map(|l| self.leg_points(net, l, l.paved, l.trim)).collect();
        let outer: Vec<_> = jg.legs.iter().map(|l| self.leg_points(net, l, l.outer, l.trim)).collect();
        let mut paved = vec![];
        let mut corners = vec![];
        for i in 0..n {
            let j = (i + 1) % n;
            let (li, _ri, ui) = pts[i];
            let (_lj, rj, uj) = pts[j];
            paved.push(pts[i].1);
            paved.push(li);
            if n == 1 {
                let Some(r) = jg.bulb else {
                    // One-way dead end: the road simply stops, cut square at the node.
                    paved.push(li);
                    continue;
                };
                // Rounded end cap: left corner arc, the end line at the node, right corner arc.
                let leg = &jg.legs[0];
                let (away, side) = (leg.dir, leg.dir.perp());
                let c = jg.center.truncate();
                let band = (leg.outer.0 - leg.paved.0).max(leg.outer.1 - leg.paved.1).max(0.0);
                let k = 12;
                let edge = |off: f32| -> Vec<Vec3> {
                    let mut v = vec![];
                    // Corner centers sit `r` in from the end and from each curb.
                    let cl = c + away * r + side * (leg.paved.0 - r);
                    let cr = c + away * r - side * (leg.paved.1 - r);
                    let rad = r + off;
                    for t in 0..=k {
                        let a = std::f32::consts::FRAC_PI_2 * t as f32 / k as f32;
                        v.push(cl + (side * a.cos() - away * a.sin()) * rad);
                    }
                    for t in 0..=k {
                        let a = std::f32::consts::FRAC_PI_2 * t as f32 / k as f32;
                        v.push(cr + (-away * a.cos() - side * a.sin()) * rad);
                    }
                    v.into_iter().map(|p| p.extend(li.z)).collect()
                };
                let inner = edge(0.0);
                paved.extend_from_slice(&inner[1..inner.len() - 1]);
                if let Some(fill) = leg.side_fill.0.or(leg.side_fill.1)
                    && band > 0.1
                {
                    corners.push((fill, inner, edge(band)));
                }
                continue;
            }
            let theta = ccw_angle(jg.legs[i].angle, jg.legs[j].angle);
            let samples = 8;
            let (inner, outer_curve) = if theta < 170f32.to_radians() {
                let x = line_intersect(li.truncate(), ui, rj.truncate(), uj).unwrap_or((li.truncate() + rj.truncate()) * 0.5);
                let xz = x.extend((li.z + rj.z) * 0.5);
                let (ol, or) = (outer[i].0, outer[j].1);
                let xo = line_intersect(ol.truncate(), ui, or.truncate(), uj).unwrap_or((ol.truncate() + or.truncate()) * 0.5);
                let xoz = xo.extend((ol.z + or.z) * 0.5);
                let outer_curve = if (xo - ol.truncate()).dot(ui) > 0.0 {
                    // Acute corner: the outer edges meet beyond the trim, so fill
                    // the wedge straight out to their intersection.
                    polyline_samples(&[ol, xoz, or], samples)
                } else {
                    quad_bezier(ol, xoz, or, samples)
                };
                (quad_bezier(li, xz, rj, samples), outer_curve)
            } else {
                // Straight-through side (≈180°): the curb simply continues straight.
                (polyline_samples(&[li, rj], samples), polyline_samples(&[outer[i].0, outer[j].1], samples))
            };
            paved.extend_from_slice(&inner[1..inner.len() - 1]);
            let fill = jg.legs[i].side_fill.0.or(jg.legs[j].side_fill.1);
            if let Some(k) = fill {
                if inner.len() == outer_curve.len() {
                    corners.push((k, inner, outer_curve));
                } else {
                    // Resample to equal counts.
                    let m = inner.len().max(outer_curve.len());
                    let rs = |v: &Vec<Vec3>| -> Vec<Vec3> { (0..m).map(|k| v[(k * (v.len() - 1)) / (m - 1).max(1)]).collect() };
                    corners.push((k, rs(&inner), rs(&outer_curve)));
                }
            }
        }
        let mut polys: Vec<Vec<Vec2>> = vec![paved.iter().map(|p| p.truncate()).collect()];
        for (_, inner, outer) in &corners {
            let mut ring: Vec<Vec2> = inner.iter().map(|p| p.truncate()).collect();
            ring.extend(outer.iter().rev().map(|p| p.truncate()));
            polys.push(ring);
        }
        jg.footprint = rasterize_polygons(&polys);
        jg.paved = paved;
        jg.corners = corners;
        self.nodes.insert(nid, jg);
    }

    /// Check that the given (new) segments fit: junction spacing, no overlaps,
    /// no two legs leaving a node in the same direction.
    pub fn validate(&self, net: &RoadNetwork, new_segments: &[SegmentId]) -> Result<(), NetworkError> {
        let mut touched: BTreeSet<SegmentId> = new_segments.iter().copied().collect();
        for &s in new_segments {
            let sg = net.segment(s);
            for n in [sg.a, sg.b] {
                touched.extend(net.node_segments(n).iter().copied());
                let jg = &self.nodes[&n];
                for (i, a) in jg.legs.iter().enumerate() {
                    for b in &jg.legs[i + 1..] {
                        if a.dir.dot(b.dir) > 0.99 {
                            return Err(NetworkError::Overlap(Cell::from_world(jg.center.truncate())));
                        }
                    }
                }
            }
        }
        for &s in &touched {
            let sg = &self.segs[&s];
            if sg.trim_a + sg.trim_b + 1.0 > sg.length {
                return Err(NetworkError::JunctionTooClose(Cell::from_world(sg.line[sg.line.len() / 2].p)));
            }
        }
        // Cell ownership: segments and junction areas.
        let mut owners: BTreeMap<Cell, Vec<(bool, u32)>> = BTreeMap::new();
        for (id, sg) in &self.segs {
            for c in &sg.footprint {
                owners.entry(*c).or_default().push((false, *id));
            }
        }
        for (id, jg) in &self.nodes {
            for c in &jg.footprint {
                owners.entry(*c).or_default().push((true, *id));
            }
        }
        let touches = |seg: SegmentId, node: NodeId| {
            let s = net.segment(seg);
            s.a == node || s.b == node
        };
        let share = |x: SegmentId, y: SegmentId| {
            let (a, b) = (net.segment(x), net.segment(y));
            a.a == b.a || a.a == b.b || a.b == b.a || a.b == b.b
        };
        for &s in new_segments {
            for c in &self.segs[&s].footprint {
                for &(is_node, o) in &owners[c] {
                    let ok = if is_node { touches(s, o) || self.near_own_node(net, s, *c) } else { o == s || share(s, o) };
                    if !ok {
                        return Err(NetworkError::Overlap(*c));
                    }
                }
            }
        }
        Ok(())
    }

    /// Junction areas of nodes adjacent through a shared neighbour may graze each other at corners.
    fn near_own_node(&self, net: &RoadNetwork, seg: SegmentId, c: Cell) -> bool {
        let s = net.segment(seg);
        [s.a, s.b].iter().any(|n| self.nodes[n].footprint.contains(&c))
    }

    // ------------------------------------------------------------------ grading

    /// Target terrain heights at cell corners under roads (corner coordinates, height).
    /// Covers every corner within the road's full width (plus a shoulder margin),
    /// not just corners of claimed cells, so no ground pokes through road edges.
    pub fn grading_targets(&self, net: &RoadNetwork, cat: &RoadCatalog) -> BTreeMap<(i32, i32), f32> {
        const MARGIN: f32 = 3.0;
        let mut acc: BTreeMap<(i32, i32), (f32, f32)> = BTreeMap::new();
        for (id, sg) in &self.segs {
            let half = sg
                .line
                .iter()
                .map(|c| {
                    let (l, r) = self.section_at(net, cat, *id, c.dir).extents();
                    l.max(r)
                })
                .fold(0.0, f32::max)
                // Level roads (diagonals, curves) cross cells at an angle: level every
                // corner of every cell they touch, so no cell straddles the road edge.
                + if net.must_be_level(*id) { CELL * std::f32::consts::SQRT_2 } else { MARGIN };
            let (mut lo, mut hi) = (Vec2::splat(f32::MAX), Vec2::splat(f32::MIN));
            for c in &sg.line {
                lo = lo.min(c.p);
                hi = hi.max(c.p);
            }
            let (x0, y0) = (((lo.x - half) / CELL).floor() as i32, ((lo.y - half) / CELL).floor() as i32);
            let (x1, y1) = (((hi.x + half) / CELL).ceil() as i32, ((hi.y + half) / CELL).ceil() as i32);
            for y in y0..=y1 {
                for x in x0..=x1 {
                    let q = Vec2::new(x as f32 * CELL, y as f32 * CELL);
                    // Nearest point on the centerline polyline.
                    let mut best = (f32::MAX, 0.0f32);
                    for w in sg.line.windows(2) {
                        let (a, b) = (w[0].p, w[1].p);
                        let ab = b - a;
                        let t = ((q - a).dot(ab) / ab.length_squared().max(1e-6)).clamp(0.0, 1.0);
                        let d = q.distance(a + ab * t);
                        if d < best.0 {
                            best = (d, w[0].s + (w[1].s - w[0].s) * t);
                        }
                    }
                    if best.0 > half {
                        continue;
                    }
                    let z = net.elevation_at(*id, best.1, sg.length) - GRADE_DROP;
                    let e = acc.entry((x, y)).or_insert((0.0, 0.0));
                    e.0 += z;
                    e.1 += 1.0;
                }
            }
        }
        for jg in self.nodes.values() {
            for c in &jg.footprint {
                for (dx, dy) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                    let e = acc.entry((c.x + dx, c.y + dy)).or_insert((0.0, 0.0));
                    e.0 += (jg.center.z - GRADE_DROP) * 2.0;
                    e.1 += 2.0;
                }
            }
        }
        acc.into_iter().map(|(k, (s, n))| (k, s / n)).collect()
    }

    // ------------------------------------------------------------------ meshes

    pub fn mesh(&self, net: &RoadNetwork, cat: &RoadCatalog) -> RoadMesh {
        let mut m = RoadMesh::default();
        for (&id, sg) in &self.segs {
            self.mesh_segment(&mut m, net, cat, id, sg);
        }
        for jg in self.nodes.values() {
            self.mesh_node(&mut m, net, cat, jg);
        }
        m
    }

    fn mesh_segment(&self, m: &mut RoadMesh, net: &RoadNetwork, cat: &RoadCatalog, id: SegmentId, sg: &SegGeom) {
        let seg = net.segment(id);
        let base = cat.base_of(seg.preset);
        // Per-sample sections (same strip structure along the segment).
        let secs: Vec<Section> = sg.line.iter().map(|c| self.section_at(net, cat, id, c.dir)).collect();
        let at = |s: f32| -> (Vec2, Vec2, f32, usize, f32) {
            let s = s.clamp(0.0, sg.length);
            let i = sg.line.partition_point(|c| c.s <= s).clamp(1, sg.line.len() - 1);
            let span = (sg.line[i].s - sg.line[i - 1].s).max(1e-6);
            let t = ((s - sg.line[i - 1].s) / span).clamp(0.0, 1.0);
            let (p, d) = sample_line(&sg.line, s);
            (p, d.perp(), net.elevation_at(id, s, sg.length), i, t)
        };
        let strip_off = |k: usize, i: usize, t: f32| {
            let (a, b) = (secs[i - 1].strips[k], secs[i].strips[k]);
            (a.left + (b.left - a.left) * t, a.right + (b.right - a.right) * t)
        };
        let stops = |s0: f32, s1: f32| -> Vec<f32> {
            let mut v = vec![s0];
            v.extend(sg.line.iter().map(|c| c.s).filter(|&s| s > s0 + 0.05 && s < s1 - 0.05));
            v.push(s1);
            v
        };
        let (t0, t1) = (sg.trim_a, sg.length - sg.trim_b);
        let (l0, l1) = (sg.lane_trim_a.max(t0), sg.length - sg.lane_trim_b.max(sg.trim_b));
        if t1 <= t0 {
            return;
        }
        let nstrips = secs[0].strips.len();
        #[allow(clippy::needless_range_loop)] // k indexes the strips of every section at once.
        for k in 0..nstrips {
            let kind = secs[0].strips[k].kind;
            let (mat, raised) = strip_material(kind, base.surface);
            let (s0, s1) = if matches!(kind, SectionKind::Fill(_, ZoneRole::Median)) { (l0, l1) } else { (t0, t1) };
            if s1 <= s0 {
                continue;
            }
            let lift = if raised { CURB_HEIGHT } else { 0.0 };
            let rows: Vec<(Vec3, Vec3)> = stops(s0, s1)
                .into_iter()
                .map(|s| {
                    let (p, n, z, i, t) = at(s);
                    let (lo, ro) = strip_off(k, i, t);
                    ((p + n * lo).extend(z + lift), (p + n * ro).extend(z + lift))
                })
                .collect();
            m.part(mat).strip(&rows);
            if raised {
                let walls_l: Vec<(Vec3, Vec3)> = rows.iter().map(|(l, _)| (*l - Vec3::Z * CURB_HEIGHT, *l)).collect();
                let walls_r: Vec<(Vec3, Vec3)> = rows.iter().map(|(_, r)| (*r, *r - Vec3::Z * CURB_HEIGHT)).collect();
                m.part(RoadMaterial::Curb).wall(&walls_l);
                m.part(RoadMaterial::Curb).wall(&walls_r);
            }
            // Strip-specific details.
            if let SectionKind::Fill(sk, _) = kind {
                match sk {
                    StripKind::TramTracks => {
                        let width = secs[0].strips[k].left - secs[0].strips[k].right;
                        let tracks: &[f32] = if width >= 4.5 { &[-0.25, 0.25] } else { &[0.0] };
                        for &tc in tracks {
                            for rail in [-0.72f32, 0.72] {
                                let line = |s: f32| {
                                    let (p, n, z, i, t) = at(s);
                                    let (lo, ro) = strip_off(k, i, t);
                                    let mid = (lo + ro) * 0.5 + tc * (lo - ro) + rail;
                                    (p, n, z + lift + 0.05, mid)
                                };
                                ribbon_line(m.part(RoadMaterial::Rail), &stops(s0, s1), 0.12, line);
                            }
                        }
                    }
                    StripKind::Parking => {
                        let mut s = s0 + 3.0;
                        while s < s1 - 3.0 {
                            let (p, n, z, i, t) = at(s);
                            let (lo, ro) = strip_off(k, i, t);
                            let d = n.perp() * -1.0;
                            let a = p + n * lo;
                            let b = p + n * ro;
                            quad_line(m.part(RoadMaterial::MarkingWhite), a.extend(z + 0.03), b.extend(z + 0.03), d, 0.12);
                            s += 6.0;
                        }
                    }
                    _ => {}
                }
            }
        }
        // Lane markings.
        for k in 0..nstrips.saturating_sub(1) {
            let (a, b) = (secs[0].strips[k].kind, secs[0].strips[k + 1].kind);
            let line = |s: f32| {
                let (p, n, z, i, t) = at(s);
                (p, n, z + 0.03, strip_off(k, i, t).1)
            };
            match (a, b) {
                (SectionKind::Lane(x), SectionKind::Lane(y)) if x == y => {
                    dashed(m.part(RoadMaterial::MarkingWhite), l0, l1, 3.0, 6.0, 0.14, &line, &stops);
                }
                (SectionKind::Lane(_), SectionKind::Lane(_)) => match base.center_line {
                    CenterLine::Dashed => dashed(m.part(RoadMaterial::MarkingYellow), l0, l1, 3.0, 4.0, 0.14, &line, &stops),
                    CenterLine::DoubleSolid => {
                        for off in [-0.18f32, 0.18] {
                            let l2 = |s: f32| {
                                let (p, n, z, o) = line(s);
                                (p, n, z, o + off)
                            };
                            ribbon_line(m.part(RoadMaterial::MarkingYellow), &stops(l0, l1), 0.12, l2);
                        }
                    }
                    CenterLine::None => {}
                },
                (SectionKind::Lane(_), SectionKind::Fill(StripKind::Shoulder | StripKind::BikeLane | StripKind::Parking, _))
                | (SectionKind::Fill(StripKind::Shoulder | StripKind::BikeLane | StripKind::Parking, _), SectionKind::Lane(_)) => {
                    ribbon_line(m.part(RoadMaterial::MarkingWhite), &stops(l0, l1), 0.14, line);
                }
                _ => {}
            }
        }
        // Leftover staircase triangles on straight diagonals: paved over where the
        // edge is a sidewalk (urban plazas); elsewhere they stay graded ground.
        if seg.shape == Shape::Straight && sg.content_f > 0.9 {
            let a = sg.line[0].p;
            let d = sg.line[0].dir;
            let n = d.perp();
            let (ol, or) = secs[0].extents();
            let fill_l = secs[0].has_sidewalk(true).then_some(StripKind::Sidewalk);
            let fill_r = secs[0].has_sidewalk(false).then_some(StripKind::Sidewalk);
            for c in &sg.footprint {
                if self.nodes.values().any(|j| j.kind != NodeKind::Pass && j.footprint.contains(c)) {
                    continue;
                }
                let sq = [
                    Vec2::new(c.x as f32, c.y as f32) * CELL,
                    Vec2::new(c.x as f32 + 1.0, c.y as f32) * CELL,
                    Vec2::new(c.x as f32 + 1.0, c.y as f32 + 1.0) * CELL,
                    Vec2::new(c.x as f32, c.y as f32 + 1.0) * CELL,
                ];
                for (side, fill, off) in [(1.0f32, fill_l, ol), (-1.0, fill_r, or)] {
                    let Some(fk) = fill else { continue };
                    let mut poly = sq.to_vec();
                    poly = clip(&poly, |q| (q - a).dot(n) * side - off);
                    poly = clip(&poly, |q| (q - a).dot(d) - t0);
                    poly = clip(&poly, |q| t1 - (q - a).dot(d));
                    if poly.len() < 3 {
                        continue;
                    }
                    let (mat, raised) = strip_material(SectionKind::Fill(fk, ZoneRole::Edge), base.surface);
                    let lift = if raised { CURB_HEIGHT } else { 0.02 };
                    let pts: Vec<Vec3> =
                        poly.iter().map(|q| q.extend(net.elevation_at(id, (*q - a).dot(d), sg.length) + lift)).collect();
                    m.part(mat).fan(&pts);
                }
            }
        }
        // Stop lines and crosswalks at junction ends.
        for at_a in [true, false] {
            let Some(jg) = self.nodes.get(&if at_a { seg.a } else { seg.b }) else {
                continue;
            };
            let Some(leg) = jg.legs.iter().find(|l| l.seg == id && l.at_a == at_a) else {
                continue;
            };
            if jg.kind != NodeKind::Junction {
                continue;
            }
            let s_of = |x: f32| if at_a { x } else { sg.length - x };
            let sec = &secs[if at_a { 0 } else { secs.len() - 1 }];
            let (cl, cr) = sec.carriageway();
            if leg.crosswalk {
                let (s_in, s_out) = (s_of(leg.trim + 0.5), s_of(leg.trim + 3.5));
                let mut x = -cr + 0.3;
                while x + 0.5 < cl {
                    let (p0, n0, z0, ..) = at(s_in);
                    let (p1, n1, z1, ..) = at(s_out);
                    let quad = [
                        (p0 + n0 * x).extend(z0 + 0.03),
                        (p0 + n0 * (x + 0.55)).extend(z0 + 0.03),
                        (p1 + n1 * (x + 0.55)).extend(z1 + 0.03),
                        (p1 + n1 * x).extend(z1 + 0.03),
                    ];
                    m.part(RoadMaterial::MarkingWhite).fan(&quad);
                    x += 1.1;
                }
            }
            // Stop line across lanes heading into this node, by control.
            let into = if at_a { LaneDir::Backward } else { LaneDir::Forward };
            let lanes = sec.lanes(into);
            if !lanes.is_empty() {
                let lo = lanes.iter().map(|l| l.0).fold(f32::MIN, f32::max);
                let hi = lanes.iter().map(|l| l.1).fold(f32::MAX, f32::min);
                let s = s_of(leg.lane_trim - 0.5);
                let (p, n, z, ..) = at(s);
                // Unit vector along the road towards the node.
                let toward = if at_a { n.perp() } else { -n.perp() };
                let white = m.part(RoadMaterial::MarkingWhite);
                match leg.control {
                    LegControl::Stop | LegControl::Signal => {
                        quad_line(white, (p + n * lo).extend(z + 0.03), (p + n * hi).extend(z + 0.03), -n.perp(), 0.5);
                    }
                    LegControl::Yield => {
                        // A row of triangles pointing at approaching drivers.
                        let mut x = hi + 0.2;
                        while x + 0.7 <= lo {
                            let q = |off: f32, back: f32| (p + n * off - toward * back).extend(z + 0.03);
                            fan_up(white, &[q(x, 0.0), q(x + 0.35, 1.0), q(x + 0.7, 0.0)]);
                            x += 1.0;
                        }
                    }
                    LegControl::Priority => {}
                }
                // Lane arrows on multi-lane approaches (or where they were changed).
                if leg.lanes_in >= 2 || leg.arrows_custom {
                    let (p, n, z, ..) = at(s_of(leg.lane_trim + 6.0));
                    for (k, &(l, r)) in lanes.iter().enumerate() {
                        let a = leg.arrows.get(k).copied().unwrap_or(0);
                        let c = p + n * ((l + r) * 0.5);
                        // Local frame: `u` towards the node, `v` to the driver's left.
                        let v = toward.perp();
                        arrow_marking(white, c, toward, v, z + 0.03, a);
                    }
                }
            }
        }
    }

    fn mesh_node(&self, m: &mut RoadMesh, net: &RoadNetwork, cat: &RoadCatalog, jg: &JunctionGeom) {
        if jg.kind == NodeKind::Pass || jg.paved.len() < 3 {
            return;
        }
        let surface = jg
            .legs
            .iter()
            .map(|l| cat.base_of(net.segment(l.seg).preset).surface)
            .find(|s| *s == Surface::Asphalt)
            .unwrap_or(Surface::Dirt);
        let mat = if surface == Surface::Asphalt { RoadMaterial::Asphalt } else { RoadMaterial::Dirt };
        let center = jg.center;
        let part = m.part(mat);
        let ci = part.vertex(center, Vec3::Z);
        let base = part.positions.len() as u32;
        for p in &jg.paved {
            part.vertex(*p, Vec3::Z);
        }
        let n = jg.paved.len() as u32;
        for k in 0..n {
            part.indices.extend_from_slice(&[ci, base + k, base + (k + 1) % n]);
        }
        for (kind, inner, outer) in &jg.corners {
            let (mat, raised) = strip_material(SectionKind::Fill(*kind, ZoneRole::Edge), surface);
            let lift = if raised { CURB_HEIGHT } else { 0.02 };
            let rows: Vec<(Vec3, Vec3)> =
                inner.iter().zip(outer).map(|(a, b)| (*a + Vec3::Z * lift, *b + Vec3::Z * lift)).collect();
            m.part(mat).strip(&rows);
            if raised {
                let wall: Vec<(Vec3, Vec3)> = inner.iter().map(|a| (*a + Vec3::Z * lift, *a)).collect();
                m.part(RoadMaterial::Curb).wall(&wall);
            }
        }
    }
}

/// Clip a convex polygon to `f(q) >= 0`.
fn clip(poly: &[Vec2], f: impl Fn(Vec2) -> f32) -> Vec<Vec2> {
    let mut out = vec![];
    let n = poly.len();
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        let (fa, fb) = (f(a), f(b));
        if fa >= 0.0 {
            out.push(a);
        }
        if (fa >= 0.0) != (fb >= 0.0) {
            out.push(a + (b - a) * (fa / (fa - fb)));
        }
    }
    out
}

fn strip_material(kind: SectionKind, surface: Surface) -> (RoadMaterial, bool) {
    let road = if surface == Surface::Asphalt { RoadMaterial::Asphalt } else { RoadMaterial::Dirt };
    match kind {
        SectionKind::Lane(_) => (road, false),
        SectionKind::Fill(k, _) => match k {
            StripKind::Sidewalk => (RoadMaterial::Sidewalk, true),
            StripKind::Planting | StripKind::Trees | StripKind::GardenMedian => (RoadMaterial::Planting, true),
            StripKind::BikeLane => (RoadMaterial::BikeLane, false),
            StripKind::Parking => (road, false),
            StripKind::Shoulder => (RoadMaterial::Shoulder, false),
            StripKind::Verge => (RoadMaterial::Verge, false),
            StripKind::RaisedMedian => (RoadMaterial::Median, true),
            StripKind::TramTracks => (RoadMaterial::Bricks, false),
            StripKind::Bricks => (RoadMaterial::Bricks, true),
        },
    }
}

/// A thin line following lateral offset `line(s) = (p, normal, z, offset)`.
fn ribbon_line(part: &mut MeshPart, stops: &[f32], width: f32, line: impl Fn(f32) -> (Vec2, Vec2, f32, f32)) {
    let rows: Vec<(Vec3, Vec3)> = stops
        .iter()
        .map(|&s| {
            let (p, n, z, o) = line(s);
            ((p + n * (o + width * 0.5)).extend(z), (p + n * (o - width * 0.5)).extend(z))
        })
        .collect();
    part.strip(&rows);
}

#[allow(clippy::too_many_arguments)]
fn dashed(
    part: &mut MeshPart,
    s0: f32,
    s1: f32,
    on: f32,
    off: f32,
    width: f32,
    line: &impl Fn(f32) -> (Vec2, Vec2, f32, f32),
    stops: &impl Fn(f32, f32) -> Vec<f32>,
) {
    let mut s = s0 + off * 0.5;
    while s < s1 {
        let e = (s + on).min(s1);
        ribbon_line(part, &stops(s, e), width, line);
        s += on + off;
    }
}

/// Painted lane arrow (`a` = movement bits) centered at `c`; `u` points along
/// travel, `v` to the driver's left.
fn arrow_marking(part: &mut MeshPart, c: Vec2, u: Vec2, v: Vec2, z: f32, a: Arrows) {
    use crate::rules::{LEFT, RIGHT, STRAIGHT, UTURN};
    let q = |x: f32, y: f32| (c + u * x + v * y).extend(z);
    let w = 0.15;
    if a == 0 {
        return;
    }
    // Shaft.
    let top = if a & STRAIGHT != 0 { 0.9 } else { 0.15 };
    fan_up(part, &[q(-2.2, -w), q(top, -w), q(top, w), q(-2.2, w)]);
    if a & STRAIGHT != 0 {
        fan_up(part, &[q(0.9, -0.5), q(2.1, 0.0), q(0.9, 0.5)]);
    }
    for (bit, side) in [(LEFT, 1.0f32), (RIGHT, -1.0)] {
        if a & bit != 0 {
            fan_up(part, &[q(-0.15, 0.0), q(-0.15, side * 0.7), q(0.15, side * 0.7), q(0.15, 0.0)]);
            let tri = [q(-0.55, side * 0.7), q(0.0, side * 1.6), q(0.55, side * 0.7)];
            fan_up(part, &tri);
        }
    }
    if a & UTURN != 0 {
        // Hook back on the left.
        fan_up(part, &[q(0.0, w), q(0.0, 0.9), q(0.3, 0.9), q(0.3, w)]);
        fan_up(part, &[q(0.3, 0.6), q(-0.9, 0.6), q(-0.9, 0.9), q(0.3, 0.9)]);
        fan_up(part, &[q(-0.9, 0.3), q(-1.7, 0.75), q(-0.9, 1.2)]);
    }
}

/// Fan a convex polygon so it faces up (+z) whatever its winding.
fn fan_up(part: &mut MeshPart, pts: &[Vec3]) {
    let area: f32 = (0..pts.len()).map(|i| pts[i].truncate().perp_dot(pts[(i + 1) % pts.len()].truncate())).sum();
    if area >= 0.0 {
        part.fan(pts);
    } else {
        let rev: Vec<Vec3> = pts.iter().rev().copied().collect();
        part.fan(&rev);
    }
}

fn quad_line(part: &mut MeshPart, a: Vec3, b: Vec3, along: Vec2, width: f32) {
    let h = (along * width * 0.5).extend(0.0);
    fan_up(part, &[a - h, b - h, b + h, a + h]);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum RoadMaterial {
    Asphalt,
    Dirt,
    Sidewalk,
    Curb,
    Planting,
    Verge,
    Shoulder,
    Median,
    Bricks,
    BikeLane,
    Rail,
    MarkingWhite,
    MarkingYellow,
}

/// Triangle mesh in sim coordinates (z up).
#[derive(Clone, Debug, Default)]
pub struct MeshPart {
    pub positions: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub indices: Vec<u32>,
}

impl MeshPart {
    fn vertex(&mut self, p: Vec3, n: Vec3) -> u32 {
        self.positions.push(p);
        self.normals.push(n);
        self.positions.len() as u32 - 1
    }

    /// Strip of quads from rows of (left, right) points; faces up when rows run forward.
    fn strip(&mut self, rows: &[(Vec3, Vec3)]) {
        for w in rows.windows(2) {
            let (l0, r0) = w[0];
            let (l1, r1) = w[1];
            let i = self.vertex(l0, Vec3::Z);
            self.vertex(r0, Vec3::Z);
            self.vertex(r1, Vec3::Z);
            self.vertex(l1, Vec3::Z);
            // Ensure the face points up.
            let up = (r0 - l0).cross(r1 - l0).z >= 0.0;
            if up {
                self.indices.extend_from_slice(&[i, i + 1, i + 2, i, i + 2, i + 3]);
            } else {
                self.indices.extend_from_slice(&[i, i + 2, i + 1, i, i + 3, i + 2]);
            }
        }
    }

    /// Vertical wall from rows of (top, bottom) points, double-sided.
    fn wall(&mut self, rows: &[(Vec3, Vec3)]) {
        for w in rows.windows(2) {
            let (t0, b0) = w[0];
            let (t1, b1) = w[1];
            let along = (t1 - t0).truncate().normalize_or_zero();
            let n = along.perp().extend(0.0);
            let i = self.vertex(t0, n);
            self.vertex(b0, n);
            self.vertex(b1, n);
            self.vertex(t1, n);
            self.indices.extend_from_slice(&[i, i + 1, i + 2, i, i + 2, i + 3, i, i + 2, i + 1, i, i + 3, i + 2]);
        }
    }

    /// Convex polygon, triangulated as a fan, facing up.
    fn fan(&mut self, pts: &[Vec3]) {
        if pts.len() < 3 {
            return;
        }
        let base = self.positions.len() as u32;
        for p in pts {
            self.vertex(*p, Vec3::Z);
        }
        let up = (pts[1] - pts[0]).cross(pts[2] - pts[0]).z >= 0.0;
        for k in 1..pts.len() as u32 - 1 {
            if up {
                self.indices.extend_from_slice(&[base, base + k, base + k + 1]);
            } else {
                self.indices.extend_from_slice(&[base, base + k + 1, base + k]);
            }
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct RoadMesh {
    pub parts: BTreeMap<RoadMaterial, MeshPart>,
}

impl RoadMesh {
    fn part(&mut self, m: RoadMaterial) -> &mut MeshPart {
        self.parts.entry(m).or_default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lattice::HalfPos;
    use crate::network::Piece;

    fn flat(_: Vec2) -> f32 {
        5.0
    }

    fn straight(a: (i32, i32), b: (i32, i32)) -> Piece {
        Piece { a: HalfPos::new(a.0, a.1), b: HalfPos::new(b.0, b.1), shape: Shape::Straight }
    }

    #[test]
    fn crossroads_shape_and_validity() {
        let cat = RoadCatalog::builtin();
        let street = cat.preset_id("street").unwrap();
        let mut net = RoadNetwork::new();
        let mut ids = net.add_pieces(&[straight((1, 21), (41, 21))], street, flat).unwrap();
        ids.extend(net.add_pieces(&[straight((21, 1), (21, 41))], street, flat).unwrap());
        let g = NetworkGeometry::build(&net, &cat);
        let center = net.node_at(HalfPos::new(21, 21)).unwrap();
        let j = &g.nodes[&center];
        assert_eq!(j.kind, NodeKind::Junction);
        assert_eq!(j.legs.len(), 4);
        assert!(
            j.legs.iter().all(|l| l.crosswalk && l.trim > 7.0 && l.trim < 20.0),
            "{:?}",
            j.legs.iter().map(|l| l.trim).collect::<Vec<_>>()
        );
        assert_eq!(j.corners.len(), 4);
        assert!(!j.footprint.is_empty());
        let all: Vec<SegmentId> = net.segments().map(|(i, _)| i).collect();
        g.validate(&net, &all).expect("valid crossroads");
        let mesh = g.mesh(&net, &cat);
        assert!(mesh.parts.contains_key(&RoadMaterial::Asphalt));
        assert!(mesh.parts.contains_key(&RoadMaterial::Sidewalk));
        assert!(mesh.parts.contains_key(&RoadMaterial::MarkingWhite));
    }

    #[test]
    fn parallel_overlap_rejected_and_close_junctions_rejected() {
        let cat = RoadCatalog::builtin();
        let street = cat.preset_id("street").unwrap();
        let avenue = cat.preset_id("boulevard").unwrap();
        let mut net = RoadNetwork::new();
        net.add_pieces(&[straight((1, 21), (41, 21))], street, flat).unwrap();
        // Width-2 avenue along the boundary right next to it overlaps.
        let ids = net.add_pieces(&[straight((0, 22), (40, 22))], avenue, flat).unwrap();
        let g = NetworkGeometry::build(&net, &cat);
        assert!(matches!(g.validate(&net, &ids), Err(NetworkError::Overlap(_))));

        // Two cross streets one cell apart: junctions too close.
        let mut net = RoadNetwork::new();
        net.add_pieces(&[straight((1, 21), (41, 21))], street, flat).unwrap();
        let mut ids = net.add_pieces(&[straight((21, 1), (21, 41))], street, flat).unwrap();
        ids.extend(net.add_pieces(&[straight((23, 1), (23, 41))], street, flat).unwrap());
        let g = NetworkGeometry::build(&net, &cat);
        assert!(g.validate(&net, &ids).is_err());
    }

    #[test]
    fn diagonal_and_curve_meshes() {
        let cat = RoadCatalog::builtin();
        let street = cat.preset_id("street").unwrap();
        let mut net = RoadNetwork::new();
        let ids = net
            .add_pieces(
                &[
                    straight((1, 1), (21, 1)),
                    Piece {
                        a: HalfPos::new(21, 1),
                        b: crate::network::curve_end(
                            HalfPos::new(21, 1),
                            isopolis_geom::Dir8::E,
                            isopolis_geom::Dir8::NE,
                            64.0,
                            1,
                        )
                        .unwrap(),
                        shape: Shape::Curve { start_dir: isopolis_geom::Dir8::E, end_dir: isopolis_geom::Dir8::NE, radius: 64.0 },
                    },
                ],
                street,
                flat,
            )
            .unwrap();
        let g = NetworkGeometry::build(&net, &cat);
        g.validate(&net, &ids).expect("valid");
        // The straight-curve joint is a pass-through (tangent continuous, same preset).
        let joint = net.node_at(HalfPos::new(21, 1)).unwrap();
        assert_eq!(g.nodes[&joint].kind, NodeKind::Pass);
        let mesh = g.mesh(&net, &cat);
        assert!(mesh.parts[&RoadMaterial::Asphalt].indices.len() > 100);
    }
}

#[cfg(test)]
mod acute_junctions {
    use super::*;
    use crate::{HalfPos, Piece, Shape};

    #[test]
    fn diagonal_crossing_stays_compact() {
        let cat = RoadCatalog::builtin();
        let mut net = RoadNetwork::new();
        let flat = |_: Vec2| 5.0;
        let street = cat.preset_id("street").unwrap();
        let av = cat.preset_id("plain_avenue").unwrap();
        net.add_pieces(&[Piece { a: HalfPos::new(1, 21), b: HalfPos::new(41, 21), shape: Shape::Straight }], street, flat)
            .unwrap();
        net.add_pieces(&[Piece { a: HalfPos::new(6, 0), b: HalfPos::new(36, 30), shape: Shape::Straight }], av, flat).unwrap();
        let g = NetworkGeometry::build(&net, &cat);
        let jg = g.nodes.values().find(|j| j.kind == NodeKind::Junction).expect("crossing");
        assert_eq!(jg.legs.len(), 4);
        for l in &jg.legs {
            // Must at least clear the other road's paved width, but stay compact.
            assert!(l.trim > 8.0 && l.trim < 18.0, "trim {:.1} on leg {:?}", l.trim, l.dir);
        }
        assert!(g.validate(&net, &net.segments().map(|(id, _)| id).collect::<Vec<_>>()).is_ok());
    }
}

#[cfg(test)]
mod incremental_tests {
    use super::*;
    use crate::network::Piece;
    use crate::rules::JunctionControl;
    use crate::{HalfPos, LaneGraph};

    /// A sequence of edits; after each, the incremental geometry and lane graph
    /// must equal a full rebuild.
    #[test]
    fn incremental_rebuild_matches_full() {
        let cat = RoadCatalog::builtin();
        let (street, avenue, one_way) =
            (cat.preset_id("street").unwrap(), cat.preset_id("boulevard").unwrap(), cat.preset_id("one_way").unwrap());
        let flat = |_: Vec2| 5.0;
        let p =
            |a: (i32, i32), b: (i32, i32)| Piece { a: HalfPos::new(a.0, a.1), b: HalfPos::new(b.0, b.1), shape: Shape::Straight };
        let mut net = RoadNetwork::new();
        for i in [1, 13, 25, 37] {
            net.add_pieces(&[p((1, i), (37, i))], street, flat).unwrap();
            net.add_pieces(&[p((i, 1), (i, 37))], street, flat).unwrap();
        }
        let first = net.clone();
        let mut geom = NetworkGeometry::build(&net, &cat);
        let mut lanes = LaneGraph::build(&net, &cat, &geom);
        type Edit = Box<dyn Fn(&mut RoadNetwork)>;
        let edits: Vec<Edit> = vec![
            Box::new(move |n| {
                n.add_pieces(&[p((50, 2), (74, 2))], avenue, flat).unwrap();
            }),
            Box::new(move |n| {
                n.add_pieces(&[p((7, 13), (7, 25))], street, flat).unwrap();
            }),
            Box::new(move |n| {
                let sid = n.segments().map(|(id, _)| id).nth(3).unwrap();
                n.set_preset(sid, one_way);
            }),
            Box::new(|n| {
                let node = n.node_at(HalfPos::new(13, 13)).unwrap();
                n.rules.edit_junction(node, |j| j.control = Some(JunctionControl::Signals));
            }),
            Box::new(|n| {
                let sid = n.segments().map(|(id, _)| id).nth(5).unwrap();
                n.rules.edit_segment(sid, |c| c.zones.insert(0, "verge".into()));
                n.rules.edit_segment(sid, |c| c.speed_kmh = Some(30.0));
            }),
            Box::new(|n| {
                let sid = n.segments().map(|(id, _)| id).nth(2).unwrap();
                n.remove_segment(sid);
            }),
            Box::new(move |n| {
                n.add_pieces(&[p((49, 25), (61, 37))], street, flat).unwrap();
            }),
            // Undo: back to the very first network (ids reappear).
            Box::new(move |n| *n = first.clone()),
        ];
        for (k, edit) in edits.iter().enumerate() {
            let old = net.clone();
            edit(&mut net);
            let change = geom.update(&old, &net, &cat);
            assert_eq!(geom, NetworkGeometry::build(&net, &cat), "geometry after edit {k}");
            lanes = LaneGraph::rebuild(&lanes, &net, &cat, &geom, &change);
            let full = LaneGraph::build(&net, &cat, &geom);
            let (x, y) = (ron::to_string(&lanes).unwrap(), ron::to_string(&full).unwrap());
            if x != y {
                let i = x.bytes().zip(y.bytes()).position(|(a, b)| a != b).unwrap_or(0);
                let lo = i.saturating_sub(300);
                panic!(
                    "lanes after edit {k} differ at {i}:\n inc: {}\nfull: {}",
                    &x[lo..(i + 200).min(x.len())],
                    &y[lo..(i + 200).min(y.len())]
                );
            }
        }
    }
}
