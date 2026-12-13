//! Derived lane graph built from the road network and its geometry.

use crate::catalog::{LaneDir, RoadCatalog, Section, SectionKind, StripKind, ZoneRole};
use crate::geometry::{CURB_HEIGHT, GeometryChange, JunctionGeom, NetworkGeometry, NodeKind, sample_line};
use crate::network::{NodeId, RoadNetwork, SegmentId};
use crate::rules::{self, Arrows, JunctionControl, LaneRestriction, LegControl, RIGHT, STRAIGHT, SignalProgram, UTURN};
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

/// What travels on a lane.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum LaneMode {
    Car,
    Bike,
    Tram,
    Pedestrian,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LaneKind {
    /// A lane along a segment. `forward` = travels from segment end `a` to `b`;
    /// `index` counts lanes of the same mode and direction from the curb (0 = outermost).
    Segment { segment: SegmentId, forward: bool, index: u8 },
    /// A path inside a node from lane `from` to lane `to` (a turn, a crossing
    /// or a sidewalk corner). `turn` is the movement for car connectors.
    Connector { junction: u32, from: LaneId, to: LaneId, turn: Arrows },
}

/// Identifies a segment lane independently of its id.
pub type SegLaneKey = (SegmentId, LaneMode, bool, u8);

/// Identifies a lane independently of its id, so state can follow a rebuild.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum LaneKey {
    Seg(SegLaneKey),
    Conn(NodeId, SegLaneKey, SegLaneKey),
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Lane {
    pub kind: LaneKind,
    pub mode: LaneMode,
    pub restriction: LaneRestriction,
    pub path: Polyline,
    pub speed_limit: f32,
    pub next: Vec<LaneId>,
    /// Junction (index into `LaneGraph::junctions`) this lane ends at, for
    /// car lanes arriving at a controlled junction.
    pub end_junction: Option<u32>,
    /// Leg index within that junction.
    pub end_leg: u8,
    /// Neighbouring lanes of the same mode and direction (lane changes):
    /// `left` is one step away from the curb.
    pub left: Option<LaneId>,
    pub right: Option<LaneId>,
}

impl Lane {
    pub fn length(&self) -> f32 {
        self.path.length()
    }
    pub fn is_connector(&self) -> bool {
        matches!(self.kind, LaneKind::Connector { .. })
    }
    /// Whether `other` is a lane-change neighbour of this lane.
    pub fn is_sibling(&self, other: LaneId) -> bool {
        self.left == Some(other) || self.right == Some(other)
    }
}

/// One leg of a junction as traffic sees it.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct JunctionLeg {
    pub control: LegControl,
    /// Car lanes arriving on this leg, from the curb.
    pub incoming: Vec<LaneId>,
    pub arrows: Vec<Arrows>,
}

/// Connector set at one junction node.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Junction {
    pub node: NodeId,
    pub pos: Vec3,
    pub control: JunctionControl,
    pub legs: Vec<JunctionLeg>,
    pub signal: Option<SignalProgram>,
    /// Car connectors.
    pub connectors: Vec<LaneId>,
    /// Leg each car connector starts from.
    pub conn_leg: Vec<u8>,
    /// `conflicts[i]` lists indices into `connectors` that conflict with connector `i`.
    pub conflicts: Vec<Vec<u16>>,
    /// Bike, tram and pedestrian connectors.
    pub other: Vec<LaneId>,
}

impl Junction {
    pub fn local(&self, conn: LaneId) -> Option<usize> {
        self.connectors.iter().position(|&c| c == conn)
    }
}

/// A parking spot along a parking strip.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct ParkingSpot {
    pub segment: SegmentId,
    pub pos: Vec3,
    /// Unit direction the spot faces (along the road).
    pub dir: Vec3,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct LaneGraph {
    pub junctions: Vec<Junction>,
    pub lanes: Vec<Lane>,
    /// For each road cell, car lanes passing it and the arc length nearest the cell center.
    pub cell_lanes: BTreeMap<Cell, Vec<(LaneId, f32)>>,
    pub parking: Vec<ParkingSpot>,
    /// Highest speed limit of any lane (m/s), for routing heuristics.
    #[serde(default)]
    pub max_speed: f32,
    /// Coarse routing graph (derived).
    #[serde(skip)]
    pub roads: crate::routing::RoadGraph,
    /// Lanes whose `next` contains each lane (derived).
    #[serde(skip)]
    pub prev: Vec<Vec<LaneId>>,
    /// Where each segment's and node's lanes sit, for incremental rebuilds.
    #[serde(skip)]
    pieces: Pieces,
    #[serde(skip)]
    scratch_map: Vec<LaneId>,
    /// Unique id of this build (0 = not built).
    #[serde(skip)]
    generation: u64,
    /// For a [`rebuild`](Self::rebuild): the generation it started from and the
    /// new id of each old lane it reused unchanged (`LaneId::MAX` if rebuilt).
    #[serde(skip)]
    reused: Option<(u64, Vec<LaneId>)>,
}

static GENERATION: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);

#[derive(Clone, Debug, Default)]
struct Pieces {
    segs: BTreeMap<SegmentId, SegPiece>,
    nodes: BTreeMap<NodeId, NodePiece>,
}

#[derive(Clone, Debug)]
struct SegPiece {
    lanes: std::ops::Range<u32>,
    parking: std::ops::Range<u32>,
    groups: SegLanes,
    /// Cell → lane entries the segment added, in order.
    cells: Vec<(Cell, LaneId, f32)>,
}

#[derive(Clone, Debug)]
struct NodePiece {
    /// Connectors built at the node.
    lanes: std::ops::Range<u32>,
    junction: Option<u32>,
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

/// A lane to derive from a section strip: which strip, its lateral shift
/// within the strip, and the travel direction.
#[derive(Clone, Copy)]
struct LaneSpec {
    mode: LaneMode,
    forward: bool,
    strip: usize,
    shift: f32,
    lift: f32,
}

fn lane_specs(sec: &Section) -> (Vec<LaneSpec>, Vec<usize>) {
    let mut v = vec![];
    let mut parking = vec![];
    for (i, st) in sec.strips.iter().enumerate() {
        let c = (st.left + st.right) * 0.5;
        let w = st.left - st.right;
        let spec = |mode, forward, shift, lift| LaneSpec { mode, forward, strip: i, shift, lift };
        match st.kind {
            SectionKind::Lane(d) => v.push(spec(LaneMode::Car, d == LaneDir::Forward, 0.0, 0.0)),
            SectionKind::Fill(StripKind::BikeLane, _) => v.push(spec(LaneMode::Bike, c < 0.0, 0.0, 0.0)),
            SectionKind::Fill(StripKind::TramTracks, _) => {
                v.push(spec(LaneMode::Tram, true, -w * 0.25, 0.0));
                v.push(spec(LaneMode::Tram, false, w * 0.25, 0.0));
            }
            SectionKind::Fill(StripKind::Sidewalk, ZoneRole::Edge) => {
                v.push(spec(LaneMode::Pedestrian, true, 0.0, CURB_HEIGHT));
                v.push(spec(LaneMode::Pedestrian, false, 0.0, CURB_HEIGHT));
            }
            SectionKind::Fill(StripKind::Parking, _) => parking.push(i),
            _ => {}
        }
    }
    (v, parking)
}

/// Lanes of one segment, grouped by (mode, forward), each ordered from the curb.
#[derive(Clone, Debug, Default)]
struct SegLanes {
    groups: BTreeMap<(LaneMode, bool), Vec<LaneId>>,
    /// Sidewalk lanes: (offset from centerline at `a`, forward id, backward id).
    sidewalks: Vec<(f32, LaneId, LaneId)>,
}

impl SegLanes {
    fn get(&self, mode: LaneMode, forward: bool) -> &[LaneId] {
        self.groups.get(&(mode, forward)).map(|v| v.as_slice()).unwrap_or(&[])
    }
    /// (arriving, leaving) lanes of `mode` at the segment end `at_a`.
    fn at_end(&self, mode: LaneMode, at_a: bool) -> (&[LaneId], &[LaneId]) {
        if at_a { (self.get(mode, false), self.get(mode, true)) } else { (self.get(mode, true), self.get(mode, false)) }
    }
}

impl LaneGraph {
    pub fn build(net: &RoadNetwork, cat: &RoadCatalog, geom: &NetworkGeometry) -> Self {
        Self::assemble(net, cat, geom, None)
    }

    /// Rebuild after a network edit, reusing the lanes of every segment and node
    /// the geometry update left untouched (`change`). The result equals
    /// [`build`](Self::build): reused pieces are copied in the same order with
    /// renumbered ids.
    pub fn rebuild(
        old: &LaneGraph,
        net: &RoadNetwork,
        cat: &RoadCatalog,
        geom: &NetworkGeometry,
        change: &GeometryChange,
    ) -> Self {
        if old.pieces.segs.is_empty() && !old.lanes.is_empty() {
            return Self::build(net, cat, geom);
        }
        // Segments with moved trims get new lanes, so the nodes at their other ends
        // must rebuild their connectors too.
        let mut scope = change.clone();
        for &sid in &change.trimmed {
            let seg = net.segment(sid);
            scope.segs.insert(sid);
            scope.nodes.extend([seg.a, seg.b]);
        }
        let mut g = Self::assemble(net, cat, geom, Some((old, &scope)));
        g.reused = Some((old.generation, std::mem::take(&mut g.scratch_map)));
        g
    }

    /// If this graph was rebuilt from `old` and kept `lane` unchanged, its new id.
    /// `None` if the lane was rebuilt, or the graphs are unrelated.
    pub fn reused_id(&self, old: &LaneGraph, lane: LaneId) -> Option<LaneId> {
        match &self.reused {
            Some((gen_, map)) if *gen_ == old.generation && old.generation != 0 => {
                map.get(lane as usize).copied().filter(|&n| n != LaneId::MAX)
            }
            _ => None,
        }
    }

    /// Whether [`reused_id`](Self::reused_id) applies to lanes of `old`.
    pub fn rebuilt_from(&self, old: &LaneGraph) -> bool {
        matches!(&self.reused, Some((g, _)) if *g == old.generation && old.generation != 0)
    }

    fn assemble(
        net: &RoadNetwork,
        cat: &RoadCatalog,
        geom: &NetworkGeometry,
        reuse: Option<(&LaneGraph, &GeometryChange)>,
    ) -> Self {
        let mut g = LaneGraph::default();
        // Old lane id → new lane id, for reused pieces.
        let mut map = vec![LaneId::MAX; reuse.map_or(0, |(o, _)| o.lanes.len())];
        let mut seg_lanes: BTreeMap<SegmentId, SegLanes> = BTreeMap::new();
        for (&sid, sg) in &geom.segs {
            let (lanes0, parking0) = (g.lanes.len() as u32, g.parking.len() as u32);
            let reused = reuse.filter(|(old, ch)| !ch.segs.contains(&sid) && old.pieces.segs.contains_key(&sid));
            let (out, cells) = match reused {
                Some((old, _)) => g.copy_segment(old, sid, &mut map),
                None => g.build_segment(net, cat, geom, sid, sg),
            };
            let piece = SegPiece {
                lanes: lanes0..g.lanes.len() as u32,
                parking: parking0..g.parking.len() as u32,
                groups: out.clone(),
                cells,
            };
            g.pieces.segs.insert(sid, piece);
            seg_lanes.insert(sid, out);
        }
        // Map junction-area cells to the lanes of their legs too, so lots there can connect.
        for jg in geom.nodes.values() {
            for c in &jg.footprint {
                if g.cell_lanes.contains_key(c) {
                    continue;
                }
                let mut v = vec![];
                for leg in &jg.legs {
                    let sl = &seg_lanes[&leg.seg];
                    for &l in sl.get(LaneMode::Car, true).iter().chain(sl.get(LaneMode::Car, false)) {
                        if g.lanes[l as usize].restriction == LaneRestriction::None {
                            v.push((l, g.lanes[l as usize].path.project(c.center())));
                        }
                    }
                }
                if !v.is_empty() {
                    g.cell_lanes.insert(*c, v);
                }
            }
        }

        for (&nid, jg) in &geom.nodes {
            let (lanes0, junctions0) = (g.lanes.len() as u32, g.junctions.len() as u32);
            match reuse.filter(|(old, ch)| !ch.nodes.contains(&nid) && old.pieces.nodes.contains_key(&nid)) {
                Some((old, _)) => g.copy_node(old, net, nid, &mut map),
                None => g.build_node(nid, jg, &seg_lanes),
            }
            let junction = (g.junctions.len() as u32 > junctions0).then_some(junctions0);
            g.pieces.nodes.insert(nid, NodePiece { lanes: lanes0..g.lanes.len() as u32, junction });
        }
        g.max_speed = g.lanes.iter().map(|l| l.speed_limit).fold(1.0, f32::max);
        g.roads = crate::routing::RoadGraph::build(&g);
        g.generation = GENERATION.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        g.scratch_map = map;
        g.prev = vec![vec![]; g.lanes.len()];
        for (i, l) in g.lanes.iter().enumerate() {
            for &n in &l.next {
                g.prev[n as usize].push(i as LaneId);
            }
        }
        g
    }

    /// Lanes and parking spots of one segment (appended), its lane groups, and
    /// the cell → lane entries it added, in order.
    fn build_segment(
        &mut self,
        net: &RoadNetwork,
        cat: &RoadCatalog,
        geom: &NetworkGeometry,
        sid: SegmentId,
        sg: &crate::geometry::SegGeom,
    ) -> (SegLanes, Vec<(Cell, LaneId, f32)>) {
        let mut cells = vec![];
        let seg = net.segment(sid);
        let base = cat.base_of(seg.preset);
        let seg_cfg = net.rules.segment(sid);
        let speed = seg_cfg.and_then(|c| c.speed_kmh).unwrap_or(base.speed_kmh) / 3.6;
        let mut out = SegLanes::default();
        let sec0 = geom.section_at(net, cat, sid, sg.line[0].dir);
        let (specs, parking) = lane_specs(&sec0);
        // Curb order within each (mode, direction) group.
        let mut order: BTreeMap<(LaneMode, bool), Vec<usize>> = BTreeMap::new();
        for (k, sp) in specs.iter().enumerate() {
            order.entry((sp.mode, sp.forward)).or_default().push(k);
        }
        let offset = |sp: &LaneSpec| {
            let st = sec0.strips[sp.strip];
            (st.left + st.right) * 0.5 + sp.shift
        };
        for ((_, fwd), list) in order.iter_mut() {
            list.sort_by(|&a, &b| {
                let (oa, ob) = (offset(&specs[a]), offset(&specs[b]));
                if *fwd { oa.total_cmp(&ob) } else { ob.total_cmp(&oa) }
            });
        }
        // Sections depend only on the direction's diagonality: compute each once.
        let mut secs: Vec<(f32, crate::catalog::Section)> = vec![];
        let walk_range = (sg.trim_a, sg.length - sg.trim_b);
        let drive_range = (sg.lane_trim_a, sg.length - sg.lane_trim_b);
        for ((mode, fwd), list) in &order {
            let (s0, s1) = if *mode == LaneMode::Pedestrian { walk_range } else { drive_range };
            if s1 - s0 < 0.5 {
                continue;
            }
            let mut stops = vec![s0];
            stops.extend(sg.line.iter().map(|c| c.s).filter(|&s| s > s0 + 0.05 && s < s1 - 0.05));
            stops.push(s1);
            let samples: Vec<(Vec2, Vec2, usize, f32)> = stops
                .iter()
                .map(|&s| {
                    let (p, d) = sample_line(&sg.line, s);
                    let key = crate::network::diagonality(d);
                    let k = match secs.iter().position(|(x, _)| (x - key).abs() < 1e-4) {
                        Some(k) => k,
                        None => {
                            secs.push((key, geom.section_at(net, cat, sid, d)));
                            secs.len() - 1
                        }
                    };
                    (p, d, k, net.elevation_at(sid, s, sg.length))
                })
                .collect();
            let mut ids = vec![];
            for (idx, &k) in list.iter().enumerate() {
                let sp = specs[k];
                let mut pts: Vec<Vec3> = samples
                    .iter()
                    .map(|&(p, d, k, z)| {
                        let st = secs[k].1.strips.get(sp.strip).copied().unwrap_or(sec0.strips[sp.strip]);
                        let off = (st.left + st.right) * 0.5 + sp.shift;
                        (p + d.perp() * off).extend(z + sp.lift)
                    })
                    .collect();
                if !fwd {
                    pts.reverse();
                }
                let id = self.lanes.len() as LaneId;
                let narrow = sg.content_f > 0.5;
                let speed_limit = match mode {
                    LaneMode::Car | LaneMode::Tram => speed * if narrow { 0.9 } else { 1.0 },
                    LaneMode::Bike => speed.min(6.0),
                    LaneMode::Pedestrian => 1.4,
                };
                let restriction = if *mode == LaneMode::Car {
                    seg_cfg.and_then(|c| c.restrictions.get(&(*fwd, idx as u8)).copied()).unwrap_or_default()
                } else {
                    LaneRestriction::None
                };
                self.lanes.push(Lane {
                    kind: LaneKind::Segment { segment: sid, forward: *fwd, index: idx as u8 },
                    mode: *mode,
                    restriction,
                    path: Polyline::new(pts),
                    speed_limit,
                    next: vec![],
                    end_junction: None,
                    end_leg: 0,
                    left: None,
                    right: None,
                });
                if *mode == LaneMode::Car && restriction == LaneRestriction::None {
                    let path = &self.lanes[id as usize].path;
                    for c in &sg.footprint {
                        let s = path.project(c.center());
                        self.cell_lanes.entry(*c).or_default().push((id, s));
                        cells.push((*c, id, s));
                    }
                }
                ids.push(id);
            }
            if *mode == LaneMode::Car {
                for w in ids.windows(2) {
                    self.lanes[w[0] as usize].left = Some(w[1]);
                    self.lanes[w[1] as usize].right = Some(w[0]);
                }
            }
            out.groups.insert((*mode, *fwd), ids);
        }
        // Pair sidewalk lanes (same strip, both directions) by curb order.
        if let (Some(f), Some(b)) = (order.get(&(LaneMode::Pedestrian, true)), order.get(&(LaneMode::Pedestrian, false))) {
            let (fi, bi) = (out.get(LaneMode::Pedestrian, true).to_vec(), out.get(LaneMode::Pedestrian, false).to_vec());
            for (k, &fk) in f.iter().enumerate() {
                if let Some(kb) = b.iter().position(|&x| specs[x].strip == specs[fk].strip)
                    && k < fi.len()
                    && kb < bi.len()
                {
                    out.sidewalks.push((offset(&specs[fk]), fi[k], bi[kb]));
                }
            }
        }
        // Parking spots every 6 m along parking strips.
        for &pi in &parking {
            let mut s = drive_range.0 + 3.0;
            while s < drive_range.1 - 3.0 {
                let (p, d) = sample_line(&sg.line, s);
                let key = crate::network::diagonality(d);
                let k = match secs.iter().position(|(x, _)| (x - key).abs() < 1e-4) {
                    Some(k) => k,
                    None => {
                        secs.push((key, geom.section_at(net, cat, sid, d)));
                        secs.len() - 1
                    }
                };
                if let Some(st) = secs[k].1.strips.get(pi) {
                    let off = (st.left + st.right) * 0.5;
                    let fwd = off < 0.0;
                    let dir = if fwd { d } else { -d };
                    self.parking.push(ParkingSpot {
                        segment: sid,
                        pos: (p + d.perp() * off).extend(net.elevation_at(sid, s, sg.length)),
                        dir: dir.extend(0.0),
                    });
                }
                s += 6.0;
            }
        }
        (out, cells)
    }

    /// Copy an unchanged segment's lanes, parking and cell entries from `old`.
    /// `next` and junction ends are left for the end nodes to set.
    fn copy_segment(&mut self, old: &LaneGraph, sid: SegmentId, map: &mut [LaneId]) -> (SegLanes, Vec<(Cell, LaneId, f32)>) {
        let piece = &old.pieces.segs[&sid];
        let base = self.lanes.len() as LaneId;
        let shift = |id: LaneId| id - piece.lanes.start + base;
        for k in piece.lanes.clone() {
            map[k as usize] = shift(k);
            let mut l = old.lanes[k as usize].clone();
            l.next.clear();
            l.end_junction = None;
            l.end_leg = 0;
            l.left = l.left.map(shift);
            l.right = l.right.map(shift);
            self.lanes.push(l);
        }
        self.parking.extend_from_slice(&old.parking[piece.parking.start as usize..piece.parking.end as usize]);
        let cells: Vec<(Cell, LaneId, f32)> = piece.cells.iter().map(|&(c, id, s)| (c, shift(id), s)).collect();
        for &(c, id, s) in &cells {
            self.cell_lanes.entry(c).or_default().push((id, s));
        }
        let mut groups = piece.groups.clone();
        for ids in groups.groups.values_mut() {
            ids.iter_mut().for_each(|id| *id = shift(*id));
        }
        for sw in &mut groups.sidewalks {
            (sw.1, sw.2) = (shift(sw.1), shift(sw.2));
        }
        (groups, cells)
    }

    /// Copy an unchanged node's connectors and junction from `old`, and restore
    /// the links of the lanes arriving at it. Its segments are unchanged too
    /// (a changed segment marks both end nodes), so they were copied already.
    fn copy_node(&mut self, old: &LaneGraph, net: &RoadNetwork, nid: NodeId, map: &mut [LaneId]) {
        let piece = &old.pieces.nodes[&nid];
        let base = self.lanes.len() as LaneId;
        let ji = self.junctions.len() as u32;
        for k in piece.lanes.clone() {
            map[k as usize] = k - piece.lanes.start + base;
        }
        let m = |id: LaneId| map[id as usize];
        let mj = |j: u32| if Some(j) == piece.junction { ji } else { j };
        for k in piece.lanes.clone() {
            let mut l = old.lanes[k as usize].clone();
            if let LaneKind::Connector { junction, from, to, turn } = l.kind {
                l.kind = LaneKind::Connector { junction: mj(junction), from: m(from), to: m(to), turn };
            }
            l.next.iter_mut().for_each(|id| *id = m(*id));
            l.end_junction = l.end_junction.map(mj);
            l.left = l.left.map(m);
            l.right = l.right.map(m);
            self.lanes.push(l);
        }
        // Lanes of the node's segments that end here.
        for &sid in net.node_segments(nid) {
            let seg = net.segment(sid);
            for k in old.pieces.segs[&sid].lanes.clone() {
                let ol = &old.lanes[k as usize];
                let LaneKind::Segment { forward, .. } = ol.kind else { continue };
                if (if forward { seg.b } else { seg.a }) != nid {
                    continue;
                }
                let next: Vec<LaneId> = ol.next.iter().map(|&id| m(id)).collect();
                let l = &mut self.lanes[m(k) as usize];
                l.next = next;
                l.end_junction = ol.end_junction.map(mj);
                l.end_leg = ol.end_leg;
            }
        }
        if let Some(oj) = piece.junction {
            let mut j = old.junctions[oj as usize].clone();
            for leg in &mut j.legs {
                leg.incoming.iter_mut().for_each(|id| *id = m(*id));
            }
            j.connectors.iter_mut().for_each(|id| *id = m(*id));
            j.other.iter_mut().for_each(|id| *id = m(*id));
            self.junctions.push(j);
        }
    }

    fn connect(&mut self, ji: u32, from: LaneId, to: LaneId, turn: Arrows, shape: ConnShape) -> LaneId {
        let (p0, d0) = {
            let p = &self.lanes[from as usize].path;
            (*p.points.last().unwrap(), p.sample(p.length()).1)
        };
        let (p3, d3) = {
            let p = &self.lanes[to as usize].path;
            (p.points[0], p.sample(0.0).1)
        };
        let pts: Vec<Vec3> = match shape {
            ConnShape::Curve(k) => {
                let k = k.unwrap_or(p0.distance(p3) * 0.4);
                (0..=10).map(|t| cubic(p0, p0 + d0 * k, p3 - d3 * k, p3, t as f32 / 10.0)).collect()
            }
            ConnShape::Around(c, away, depth) => {
                // Half-ellipse from one side to the other, reaching `depth`
                // past `c` (against `away`).
                let side = away.perp();
                let (v0, v3) = ((p0 - c).truncate(), (p3 - c).truncate());
                let (u0, u3) = (v0.dot(side), v3.dot(side));
                let (s0, s3) = (v0.dot(away), v3.dot(away));
                let (mid, half) = ((u0 + u3) * 0.5, (u0 - u3) * 0.5);
                (0..=16)
                    .map(|t| {
                        let f = t as f32 / 16.0;
                        let a = std::f32::consts::PI * f;
                        let along = s0 + (s3 - s0) * f - depth * a.sin();
                        (c.truncate() + side * (mid + half * a.cos()) + away * along).extend(p0.z + (p3.z - p0.z) * f)
                    })
                    .collect()
            }
            ConnShape::Crossing(out) => {
                // Step off the curb onto the crosswalk, cross, step back up.
                let down = Vec3::Z * CURB_HEIGHT;
                vec![p0, p0 + out - down, p3 + out - down, p3]
            }
        };
        let from_lane = &self.lanes[from as usize];
        let dot = d0.truncate().normalize_or_zero().dot(d3.truncate().normalize_or_zero());
        let speed = match from_lane.mode {
            LaneMode::Pedestrian => from_lane.speed_limit,
            _ if dot > 0.95 => from_lane.speed_limit,
            _ => from_lane.speed_limit.min(6.0 + 5.0 * dot.max(0.0)),
        };
        let id = self.lanes.len() as LaneId;
        let (mode, restriction) = (from_lane.mode, from_lane.restriction);
        self.lanes.push(Lane {
            kind: LaneKind::Connector { junction: ji, from, to, turn },
            mode,
            restriction,
            path: Polyline::new(pts),
            speed_limit: speed,
            next: vec![to],
            end_junction: None,
            end_leg: 0,
            left: None,
            right: None,
        });
        self.lanes[from as usize].next.push(id);
        id
    }

    fn build_node(&mut self, nid: NodeId, jg: &JunctionGeom, seg_lanes: &BTreeMap<SegmentId, SegLanes>) {
        let ji = self.junctions.len() as u32;
        let n = jg.legs.len();
        let ends = |mode: LaneMode| -> Vec<(Vec<LaneId>, Vec<LaneId>)> {
            jg.legs
                .iter()
                .map(|leg| {
                    let (i, o) = seg_lanes[&leg.seg].at_end(mode, leg.at_a);
                    (i.to_vec(), o.to_vec())
                })
                .collect()
        };
        let mut junction = Junction {
            node: nid,
            pos: jg.center,
            control: jg.control.control,
            legs: vec![],
            signal: jg.control.signal.clone(),
            connectors: vec![],
            conn_leg: vec![],
            conflicts: vec![],
            other: vec![],
        };

        // Cars.
        let car = ends(LaneMode::Car);
        if jg.kind == NodeKind::Pass {
            for i in 0..2 {
                let (ins, outs) = (&car[i].0, &car[1 - i].1);
                for (k, &lin) in ins.iter().enumerate() {
                    if let Some(&lout) = outs.get(k.min(outs.len().saturating_sub(1))) {
                        self.lanes[lin as usize].next.push(lout);
                    }
                }
            }
        } else {
            for (i, leg) in jg.legs.iter().enumerate() {
                let ins = &car[i].0;
                junction.legs.push(JunctionLeg { control: leg.control, incoming: ins.clone(), arrows: leg.arrows.clone() });
                for (j, other) in jg.legs.iter().enumerate() {
                    let outs = &car[j].1;
                    if ins.is_empty() || outs.is_empty() {
                        continue;
                    }
                    let k_out = outs.len();
                    let pairs: Vec<(usize, usize, Arrows)> = if jg.kind == NodeKind::DeadEnd {
                        (0..ins.len().min(k_out)).map(|k| (k, k, UTURN)).collect()
                    } else {
                        let mv = rules::movement(-leg.dir, other.dir, i == j);
                        let with: Vec<usize> =
                            (0..ins.len()).filter(|&k| leg.arrows.get(k).is_some_and(|a| a & mv != 0)).collect();
                        match mv {
                            STRAIGHT => with.iter().map(|&k| (k, k.min(k_out - 1), mv)).collect(),
                            RIGHT => with.iter().enumerate().map(|(r, &k)| (k, r.min(k_out - 1), mv)).collect(),
                            _ => with.iter().rev().enumerate().map(|(r, &k)| (k, k_out - 1 - r.min(k_out - 1), mv)).collect(),
                        }
                    };
                    for (a, b, turn) in pairs {
                        let shape = match jg.bulb {
                            Some(r) if jg.kind == NodeKind::DeadEnd => {
                                ConnShape::Around(jg.center + (leg.dir * r).extend(0.0), leg.dir, r - 1.0)
                            }
                            _ => ConnShape::Curve(if turn == UTURN { Some(7.0) } else { None }),
                        };
                        let id = self.connect(ji, ins[a], outs[b], turn, shape);
                        let lin = &mut self.lanes[ins[a] as usize];
                        lin.end_junction = Some(ji);
                        lin.end_leg = i as u8;
                        junction.connectors.push(id);
                        junction.conn_leg.push(i as u8);
                    }
                }
            }
        }
        let conns = &junction.connectors;
        let mut conflicts = vec![vec![]; conns.len()];
        // Bounding boxes rule out most pairs before the segment-by-segment test.
        let boxes: Vec<(Vec2, Vec2)> = conns
            .iter()
            .map(|&c| {
                let pts = &self.lanes[c as usize].path.points;
                pts.iter().fold((Vec2::splat(f32::MAX), Vec2::splat(f32::MIN)), |(lo, hi), p| {
                    (lo.min(p.truncate()), hi.max(p.truncate()))
                })
            })
            .collect();
        for a in 0..conns.len() {
            for b in (a + 1)..conns.len() {
                let overlap = boxes[a].0.cmple(boxes[b].1).all() && boxes[b].0.cmple(boxes[a].1).all();
                let (LaneKind::Connector { from: fa, to: ta, .. }, LaneKind::Connector { from: fb, to: tb, .. }) =
                    (&self.lanes[conns[a] as usize].kind, &self.lanes[conns[b] as usize].kind)
                else {
                    unreachable!()
                };
                let conflict = fa != fb
                    && (ta == tb
                        || overlap && polylines_cross(&self.lanes[conns[a] as usize].path, &self.lanes[conns[b] as usize].path));
                if conflict {
                    conflicts[a].push(b as u16);
                    conflicts[b].push(a as u16);
                }
            }
        }
        junction.conflicts = conflicts;

        // Bikes and trams: lane 0 to lane 0 of every other leg (trams: no sharp turns).
        for mode in [LaneMode::Bike, LaneMode::Tram] {
            let e = ends(mode);
            for i in 0..n {
                for j in 0..n {
                    let (Some(&lin), Some(&lout)) = (e[i].0.first(), e[j].1.first()) else {
                        continue;
                    };
                    let mv = rules::movement(-jg.legs[i].dir, jg.legs[j].dir, i == j);
                    let ok = match jg.kind {
                        NodeKind::DeadEnd => mode == LaneMode::Bike,
                        NodeKind::Pass => i != j,
                        NodeKind::Junction => mv != UTURN && (mode == LaneMode::Bike || jg.legs[i].dir.dot(jg.legs[j].dir) < 0.1),
                    };
                    if ok {
                        let id = self.connect(ji, lin, lout, 0, ConnShape::Curve(None));
                        junction.other.push(id);
                    }
                }
            }
        }

        // Pedestrians: around each corner (leg i's left sidewalk to leg i+1's
        // right one) and across legs with a crosswalk.
        let side = |i: usize, left: bool| -> Option<(LaneId, LaneId)> {
            let leg = &jg.legs[i];
            let sl = &seg_lanes[&leg.seg];
            // Offsets are relative to a → b; looking away from the node at `b` the sides swap.
            let want_positive = left == leg.at_a;
            let pick =
                sl.sidewalks.iter().filter(|e| (e.0 > 0.0) == want_positive).max_by(|a, b| a.0.abs().total_cmp(&b.0.abs()))?;
            let (fwd, back) = (pick.1, pick.2);
            // (arriving at node, leaving node)
            Some(if leg.at_a { (back, fwd) } else { (fwd, back) })
        };
        for i in 0..n {
            let j = (i + 1) % n;
            if let (Some(l), Some(r)) = (side(i, true), side(j, false))
                && (n > 1 || jg.kind == NodeKind::DeadEnd)
            {
                let shape = match jg.bulb {
                    // Sidewalks end at the cap start and wrap round its far edge.
                    Some(r) => {
                        let band = (jg.legs[i].outer.0 - jg.legs[i].paved.0).max(0.0);
                        ConnShape::Around(jg.center + (jg.legs[i].dir * r).extend(0.0), jg.legs[i].dir, r + band * 0.5)
                    }
                    None => ConnShape::Curve(Some(1.0)),
                };
                junction.other.push(self.connect(ji, l.0, r.1, 0, shape));
                junction.other.push(self.connect(ji, r.0, l.1, 0, shape));
            }
            if jg.legs[i].crosswalk
                && let (Some(l), Some(r)) = (side(i, true), side(i, false))
            {
                let out = (jg.legs[i].dir * 2.0).extend(0.0);
                junction.other.push(self.connect(ji, l.0, r.1, 0, ConnShape::Crossing(out)));
                junction.other.push(self.connect(ji, r.0, l.1, 0, ConnShape::Crossing(out)));
            }
        }
        if !junction.connectors.is_empty() || !junction.other.is_empty() || jg.kind != NodeKind::Pass {
            self.junctions.push(junction);
        }
    }

    pub fn lane(&self, id: LaneId) -> &Lane {
        &self.lanes[id as usize]
    }

    pub fn lanes_at(&self, c: Cell) -> &[(LaneId, f32)] {
        self.cell_lanes.get(&c).map(|v| v.as_slice()).unwrap_or(&[])
    }

    /// Car lanes at `c` or any of its 8 neighbours.
    pub fn lanes_near(&self, c: Cell) -> Vec<(LaneId, f32)> {
        let mut v: Vec<(LaneId, f32)> = Dir8::ALL.iter().flat_map(|d| self.lanes_at(c.step(*d)).iter().copied()).collect();
        v.extend_from_slice(self.lanes_at(c));
        v
    }

    fn seg_key(&self, id: LaneId) -> Option<SegLaneKey> {
        let l = &self.lanes[id as usize];
        match l.kind {
            LaneKind::Segment { segment, forward, index } => Some((segment, l.mode, forward, index)),
            LaneKind::Connector { .. } => None,
        }
    }

    /// Id-independent key of a lane.
    pub fn key(&self, id: LaneId) -> LaneKey {
        match self.lanes[id as usize].kind {
            LaneKind::Segment { .. } => LaneKey::Seg(self.seg_key(id).expect("segment lane")),
            LaneKind::Connector { junction, from, to, .. } => LaneKey::Conn(
                self.junctions[junction as usize].node,
                self.seg_key(from).expect("connectors join segment lanes"),
                self.seg_key(to).expect("connectors join segment lanes"),
            ),
        }
    }

    /// Key → id for every lane.
    pub fn key_index(&self) -> std::collections::HashMap<LaneKey, LaneId> {
        // Lookups only (never iterated), so hash order can't affect results.
        (0..self.lanes.len() as LaneId).map(|id| (self.key(id), id)).collect()
    }

    /// Junction at a node, if it has one.
    pub fn junction_at(&self, node: NodeId) -> Option<&Junction> {
        self.junctions.iter().find(|j| j.node == node)
    }
}

#[derive(Clone, Copy)]
enum ConnShape {
    /// Cubic curve with this tangent length (default: 40 % of the chord).
    Curve(Option<f32>),
    /// Crosswalk: offset along the leg from the sidewalk ends.
    Crossing(Vec3),
    /// Around a dead-end cap: half-ellipse reaching this far past the lane ends.
    Around(Vec3, Vec2, f32),
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lattice::HalfPos;
    use crate::network::{Piece, Shape};
    use crate::rules::Arrows;

    #[test]
    fn crossroads_connectors() {
        let cat = RoadCatalog::builtin();
        let street = cat.preset_id("street").unwrap();
        let mut net = RoadNetwork::new();
        let flat = |_: Vec2| 5.0;
        net.add_pieces(&[Piece { a: HalfPos::new(1, 21), b: HalfPos::new(41, 21), shape: Shape::Straight }], street, flat)
            .unwrap();
        net.add_pieces(&[Piece { a: HalfPos::new(21, 1), b: HalfPos::new(21, 41), shape: Shape::Straight }], street, flat)
            .unwrap();
        let geom = NetworkGeometry::build(&net, &cat);
        let g = LaneGraph::build(&net, &cat, &geom);
        let center = g.junctions.iter().find(|j| j.pos.truncate().distance(HalfPos::new(21, 21).world()) < 0.1).unwrap();
        // 4 legs × (straight + left + right) = 12.
        assert_eq!(center.connectors.len(), 12);
        assert!(center.conflicts.iter().any(|c| !c.is_empty()));
        // Dead ends have U-turns, so every segment lane continues.
        for l in &g.lanes {
            assert!(
                !l.next.is_empty(),
                "lane {:?} {:?} {:?}..{:?} is a dead end",
                l.kind,
                l.mode,
                l.path.points.first(),
                l.path.points.last()
            );
        }
    }

    #[test]
    fn avenue_lane_mapping() {
        let cat = RoadCatalog::builtin();
        let avenue = cat.preset_id("boulevard").unwrap();
        let mut net = RoadNetwork::new();
        let flat = |_: Vec2| 5.0;
        net.add_pieces(&[Piece { a: HalfPos::new(0, 20), b: HalfPos::new(60, 20), shape: Shape::Straight }], avenue, flat)
            .unwrap();
        net.add_pieces(&[Piece { a: HalfPos::new(30, 0), b: HalfPos::new(30, 60), shape: Shape::Straight }], avenue, flat)
            .unwrap();
        let geom = NetworkGeometry::build(&net, &cat);
        let g = LaneGraph::build(&net, &cat, &geom);
        let j = g.junctions.iter().find(|j| j.connectors.len() > 4).unwrap();
        // 4 legs × (2 straight + 1 left + 1 right) = 16.
        assert_eq!(j.connectors.len(), 16);
    }

    fn cross(preset: &str, tweak: impl FnOnce(&mut RoadNetwork)) -> (RoadNetwork, NetworkGeometry, LaneGraph) {
        let cat = RoadCatalog::builtin();
        let p = cat.preset_id(preset).unwrap();
        let mut net = RoadNetwork::new();
        let flat = |_: Vec2| 5.0;
        net.add_pieces(&[Piece { a: HalfPos::new(0, 20), b: HalfPos::new(60, 20), shape: Shape::Straight }], p, flat).unwrap();
        net.add_pieces(&[Piece { a: HalfPos::new(30, 0), b: HalfPos::new(30, 60), shape: Shape::Straight }], p, flat).unwrap();
        tweak(&mut net);
        let geom = NetworkGeometry::build(&net, &cat);
        let g = LaneGraph::build(&net, &cat, &geom);
        (net, geom, g)
    }

    #[test]
    fn lane_arrows_drive_connectors() {
        use crate::rules::{LEFT, RIGHT, STRAIGHT};
        let center = |net: &RoadNetwork| net.node_at(HalfPos::new(30, 20)).unwrap();
        let (net, _, g) = cross("boulevard", |_| {});
        let n = center(&net);
        let j = g.junction_at(n).unwrap();
        assert_eq!(j.legs[0].arrows, vec![STRAIGHT | RIGHT, LEFT | STRAIGHT]);
        // Make the curb lane of the east leg right-only and the inner lane left + straight + right.
        let (net2, geom2, g2) = cross("boulevard", |net| {
            let n = center(net);
            net.rules.edit_leg(n, Dir8::E, |l| {
                l.lane_arrows.insert(0, RIGHT);
                l.lane_arrows.insert(1, LEFT | STRAIGHT | RIGHT);
            });
        });
        let n2 = center(&net2);
        let jg = &geom2.nodes[&n2];
        let li = jg.legs.iter().position(|l| l.dir8 == Dir8::E).unwrap();
        assert_eq!(jg.legs[li].arrows, vec![RIGHT, LEFT | STRAIGHT | RIGHT]);
        let j2 = g2.junction_at(n2).unwrap();
        let from_east: Vec<(LaneId, Arrows)> = j2
            .connectors
            .iter()
            .zip(&j2.conn_leg)
            .filter(|(_, l)| **l as usize == li)
            .map(|(&c, _)| match g2.lane(c).kind {
                LaneKind::Connector { from, turn, .. } => (from, turn),
                _ => unreachable!(),
            })
            .collect();
        let curb = j2.legs[li].incoming[0];
        assert!(from_east.iter().filter(|(f, _)| *f == curb).all(|(_, t)| *t == RIGHT));
        assert_eq!(from_east.len(), 4, "R from the curb lane, L+S+R from the inner lane");
        // Overrides survive a split of the leg's segment (keyed by node and direction).
        let mut net3 = net2.clone();
        let cat = RoadCatalog::builtin();
        net3.add_pieces(
            &[Piece { a: HalfPos::new(50, 0), b: HalfPos::new(50, 40), shape: Shape::Straight }],
            cat.preset_id("boulevard").unwrap(),
            |_: Vec2| 5.0,
        )
        .unwrap();
        assert!(net3.rules.leg(n2, Dir8::E).is_some());
    }

    #[test]
    fn modes_and_crosswalks() {
        let (net, _, g) = cross("bike_avenue", |_| {});
        let count = |g: &LaneGraph, m: LaneMode| g.lanes.iter().filter(|l| l.mode == m && !l.is_connector()).count();
        assert!(count(&g, LaneMode::Bike) >= 8, "a bike lane each way on 4 legs");
        assert!(count(&g, LaneMode::Pedestrian) >= 16, "two sidewalks, both directions, on 4 legs");
        let n = net.node_at(HalfPos::new(30, 20)).unwrap();
        let crossings = |g: &LaneGraph| {
            g.junction_at(n)
                .unwrap()
                .other
                .iter()
                .filter(|&&c| g.lane(c).mode == LaneMode::Pedestrian && g.lane(c).path.points.len() == 4)
                .count()
        };
        assert_eq!(crossings(&g), 8, "a crosswalk each way on each leg");
        let (_, _, g2) = cross("bike_avenue", |net| {
            let n = net.node_at(HalfPos::new(30, 20)).unwrap();
            net.rules.edit_leg(n, Dir8::N, |l| l.crosswalk = Some(false));
        });
        assert_eq!(crossings(&g2), 6);
        let (_, _, g3) = cross("trolley_avenue", |_| {});
        assert!(count(&g3, LaneMode::Tram) >= 8);
        assert!(g3.lanes.iter().any(|l| l.mode == LaneMode::Tram && l.is_connector()));
        let (_, _, g4) = cross("parking_avenue", |_| {});
        assert!(!g4.parking.is_empty());
    }
}
