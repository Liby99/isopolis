//! Traffic configuration (TM:PE-style): player overrides stored on top of
//! defaults derived from geometry. See `docs/09-road-system.md` §7.
//!
//! Junction settings are keyed by node and the lattice direction of the leg
//! leaving it, so they survive segment splits (node ids are never reused).

use glam::Vec2;
use isopolis_geom::Dir8;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

use crate::network::{NodeId, SegmentId};

/// Lane arrow / turn movement bit set.
pub type Arrows = u8;
pub const LEFT: Arrows = 1;
pub const STRAIGHT: Arrows = 2;
pub const RIGHT: Arrows = 4;
pub const UTURN: Arrows = 8;
pub const ALL_ARROWS: Arrows = LEFT | STRAIGHT | RIGHT | UTURN;

/// Short label such as `"L+S"`.
pub fn arrows_label(a: Arrows) -> String {
    let parts: Vec<&str> =
        [(LEFT, "L"), (STRAIGHT, "S"), (RIGHT, "R"), (UTURN, "U")].iter().filter(|(b, _)| a & b != 0).map(|(_, s)| *s).collect();
    if parts.is_empty() { "-".into() } else { parts.join("+") }
}

/// Movement from an arriving travel direction to a leaving direction.
/// `same_leg` marks a U-turn back onto the arrival leg.
pub fn movement(arrive: Vec2, leave: Vec2, same_leg: bool) -> Arrows {
    if same_leg {
        return UTURN;
    }
    let turn = arrive.angle_to(leave).to_degrees();
    if turn.abs() <= 50.0 {
        STRAIGHT
    } else if turn.abs() >= 170.0 {
        UTURN
    } else if turn < 0.0 {
        RIGHT
    } else {
        LEFT
    }
}

/// Default arrows for `n` incoming lanes (index 0 = curb) given the movements
/// the junction offers this leg: curb lane right + straight, inner lane left +
/// straight, middle lanes straight. Movements no lane would serve are added to
/// the nearest lane; lanes left without a movement take the nearer side's.
pub fn default_arrows(n: usize, available: Arrows) -> Vec<Arrows> {
    if n == 0 {
        return vec![];
    }
    if n == 1 {
        return vec![available];
    }
    let mut v: Vec<Arrows> = (0..n)
        .map(|k| {
            let mut a = STRAIGHT;
            if k == 0 {
                a |= RIGHT;
            }
            if k == n - 1 {
                a |= LEFT | UTURN;
            }
            a & available
        })
        .collect();
    if available & STRAIGHT == 0 {
        // No straight exit (e.g. the stem of a T): split the lanes between the turns.
        for (k, a) in v.iter_mut().enumerate() {
            if *a == 0 {
                let right_half = k * 2 < n;
                *a = if right_half && available & RIGHT != 0 {
                    RIGHT
                } else if available & LEFT != 0 {
                    LEFT
                } else {
                    available & RIGHT
                };
            }
        }
    }
    for (bit, k) in [(RIGHT, 0), (LEFT, n - 1), (STRAIGHT, 0)] {
        if available & bit != 0 && v.iter().all(|a| a & bit == 0) {
            v[k] |= bit;
        }
    }
    v
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum JunctionControl {
    /// No signs: first come, first served (as long as paths don't conflict).
    #[default]
    Uncontrolled,
    /// Minor legs yield to the priority road.
    Yield,
    /// Minor legs stop, then yield to the priority road.
    Stop,
    /// Every leg stops; then first come, first served.
    AllWayStop,
    /// Traffic lights.
    Signals,
}

impl JunctionControl {
    pub const ALL: [JunctionControl; 5] = [
        JunctionControl::Uncontrolled,
        JunctionControl::Yield,
        JunctionControl::Stop,
        JunctionControl::AllWayStop,
        JunctionControl::Signals,
    ];

    pub fn name(self) -> &'static str {
        match self {
            JunctionControl::Uncontrolled => "uncontrolled",
            JunctionControl::Yield => "yield",
            JunctionControl::Stop => "stop",
            JunctionControl::AllWayStop => "all-way stop",
            JunctionControl::Signals => "signals",
        }
    }
}

/// What a vehicle arriving on one leg must do.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum LegControl {
    #[default]
    Priority,
    Yield,
    Stop,
    Signal,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum LaneRestriction {
    #[default]
    None,
    BusOnly,
    NoTrucks,
}

/// Overrides for one junction leg.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct LegConfig {
    #[serde(default)]
    pub crosswalk: Option<bool>,
    /// Part of the priority road (for yield / stop control).
    #[serde(default)]
    pub priority: Option<bool>,
    /// Turn restrictions: movements banned from this leg.
    #[serde(default)]
    pub banned: Arrows,
    /// Arrows per incoming lane (index from the curb).
    #[serde(default)]
    pub lane_arrows: BTreeMap<u8, Arrows>,
}

impl LegConfig {
    pub fn is_empty(&self) -> bool {
        *self == LegConfig::default()
    }
}

/// Signal timings (seconds).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SignalTiming {
    pub green: f32,
    pub amber: f32,
    pub all_red: f32,
    /// Shift of this junction's cycle (for green waves).
    pub offset: f32,
}

impl Default for SignalTiming {
    fn default() -> Self {
        Self { green: 18.0, amber: 3.0, all_red: 1.5, offset: 0.0 }
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct JunctionConfig {
    #[serde(default)]
    pub control: Option<JunctionControl>,
    #[serde(default)]
    pub signal: Option<SignalTiming>,
    /// Keyed by the leg's direction away from the node (`Dir8::index`).
    #[serde(default)]
    pub legs: BTreeMap<u8, LegConfig>,
}

impl JunctionConfig {
    pub fn is_empty(&self) -> bool {
        self.control.is_none() && self.signal.is_none() && self.legs.values().all(LegConfig::is_empty)
    }
}

/// Overrides for one segment.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct SegmentConfig {
    #[serde(default)]
    pub speed_kmh: Option<f32>,
    /// Keyed by (forward, lane index from the curb).
    #[serde(default)]
    pub restrictions: BTreeMap<(bool, u8), LaneRestriction>,
    /// Zone contents: zone index (in the base's slot order, left → right
    /// looking from `a` to `b`) → fill id from the catalog.
    #[serde(default)]
    pub zones: BTreeMap<u8, String>,
}

impl SegmentConfig {
    pub fn is_empty(&self) -> bool {
        *self == SegmentConfig::default()
    }
}

/// All traffic configuration overrides of a network.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct TrafficRules {
    pub junctions: BTreeMap<NodeId, JunctionConfig>,
    pub segments: BTreeMap<SegmentId, SegmentConfig>,
}

impl TrafficRules {
    pub fn junction(&self, n: NodeId) -> Option<&JunctionConfig> {
        self.junctions.get(&n)
    }

    pub fn leg(&self, n: NodeId, d: Dir8) -> Option<&LegConfig> {
        self.junctions.get(&n)?.legs.get(&d.index())
    }

    /// Edit a junction's config; empty configs are dropped afterwards.
    pub fn edit_junction<R>(&mut self, n: NodeId, f: impl FnOnce(&mut JunctionConfig) -> R) -> R {
        let cfg = self.junctions.entry(n).or_default();
        let r = f(cfg);
        cfg.legs.retain(|_, l| !l.is_empty());
        if cfg.is_empty() {
            self.junctions.remove(&n);
        }
        r
    }

    pub fn edit_leg<R>(&mut self, n: NodeId, d: Dir8, f: impl FnOnce(&mut LegConfig) -> R) -> R {
        self.edit_junction(n, |j| f(j.legs.entry(d.index()).or_default()))
    }

    pub fn segment(&self, s: SegmentId) -> Option<&SegmentConfig> {
        self.segments.get(&s)
    }

    /// Edit a segment's config; an empty config is dropped afterwards.
    pub fn edit_segment<R>(&mut self, s: SegmentId, f: impl FnOnce(&mut SegmentConfig) -> R) -> R {
        let cfg = self.segments.entry(s).or_default();
        let r = f(cfg);
        if cfg.is_empty() {
            self.segments.remove(&s);
        }
        r
    }

    pub(crate) fn forget_node(&mut self, n: NodeId) {
        self.junctions.remove(&n);
    }

    pub(crate) fn forget_segment(&mut self, s: SegmentId) -> Option<SegmentConfig> {
        self.segments.remove(&s)
    }

    pub(crate) fn copy_segment(&mut self, cfg: Option<SegmentConfig>, to: &[SegmentId]) {
        if let Some(c) = cfg {
            for s in to {
                self.segments.insert(*s, c.clone());
            }
        }
    }

    pub fn hash_into(&self, h: &mut isopolis_geom::StableHasher) {
        // RON output is deterministic for BTreeMaps.
        h.write(ron::to_string(self).unwrap_or_default().as_bytes());
    }
}

/// Derived control for one junction.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ResolvedControl {
    pub control: JunctionControl,
    /// Per leg (same order as the geometry's legs).
    pub legs: Vec<LegControl>,
    pub signal: Option<SignalProgram>,
}

/// Fixed-time signal program: phases give green to groups of legs in turn.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct SignalProgram {
    /// Leg indices with green in each phase.
    pub phases: Vec<Vec<u8>>,
    pub timing: SignalTiming,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Light {
    Green,
    Amber,
    Red,
}

impl SignalProgram {
    pub fn phase_len(&self) -> f32 {
        self.timing.green + self.timing.amber + self.timing.all_red
    }

    pub fn cycle(&self) -> f32 {
        self.phase_len() * self.phases.len().max(1) as f32
    }

    /// Light shown to `leg` at simulation time `t` (s).
    pub fn light(&self, leg: u8, t: f64) -> Light {
        if self.phases.is_empty() {
            return Light::Green;
        }
        let cycle = self.cycle() as f64;
        let x = (t + self.timing.offset as f64).rem_euclid(cycle) as f32;
        let p = ((x / self.phase_len()) as usize).min(self.phases.len() - 1);
        if !self.phases[p].contains(&leg) {
            return Light::Red;
        }
        let into = x - p as f32 * self.phase_len();
        if into < self.timing.green {
            Light::Green
        } else if into < self.timing.green + self.timing.amber {
            Light::Amber
        } else {
            Light::Red
        }
    }
}

/// Inputs for resolving a junction's control, one per leg.
#[derive(Clone, Copy, Debug)]
pub struct LegInfo {
    /// Unit direction away from the node.
    pub dir: Vec2,
    pub dir8: Dir8,
    /// Road importance (lane count of its base).
    pub rank: u32,
    pub lanes_in: usize,
}

/// Default control from leg ranks, then apply overrides.
pub fn resolve_control(legs: &[LegInfo], cfg: Option<&JunctionConfig>) -> ResolvedControl {
    let n = legs.len();
    if n < 2 {
        return ResolvedControl { control: JunctionControl::Uncontrolled, legs: vec![LegControl::Priority; n], signal: None };
    }
    // Priority road: the highest-ranked legs, plus the leg straight across from a lone one.
    let top = legs.iter().map(|l| l.rank).max().unwrap_or(0);
    let mut major: Vec<bool> = legs.iter().map(|l| l.rank == top).collect();
    let opposite = |i: usize| {
        (0..n).filter(|&j| j != i).min_by(|&a, &b| legs[i].dir.dot(legs[a].dir).total_cmp(&legs[i].dir.dot(legs[b].dir)))
    };
    if major.iter().filter(|m| **m).count() == 1 {
        let i = major.iter().position(|m| *m).unwrap();
        if let Some(j) = opposite(i) {
            major[j] = true;
        }
    }
    let collinear_pair = (0..n).any(|i| (0..n).any(|j| j != i && major[i] && major[j] && legs[i].dir.dot(legs[j].dir) < -0.9));
    let all_major = major.iter().all(|m| *m);
    let default = if n == 2 {
        JunctionControl::Uncontrolled
    } else if legs.iter().filter(|l| l.rank >= 4).count() >= 3 {
        JunctionControl::Signals
    } else if all_major {
        if n == 3 && collinear_pair {
            // T of equal roads: the stem stops.
            for i in 0..n {
                major[i] = (0..n).any(|j| j != i && legs[i].dir.dot(legs[j].dir) < -0.9);
            }
            JunctionControl::Stop
        } else {
            JunctionControl::AllWayStop
        }
    } else {
        JunctionControl::Stop
    };
    let control = cfg.and_then(|c| c.control).unwrap_or(default);
    if let Some(c) = cfg {
        for (i, l) in legs.iter().enumerate() {
            if let Some(p) = c.legs.get(&l.dir8.index()).and_then(|x| x.priority) {
                major[i] = p;
            }
        }
    }
    let minor = match control {
        JunctionControl::Yield => LegControl::Yield,
        _ => LegControl::Stop,
    };
    let leg_ctl: Vec<LegControl> = (0..n)
        .map(|i| match control {
            JunctionControl::Uncontrolled => LegControl::Priority,
            JunctionControl::Yield | JunctionControl::Stop => {
                if major[i] {
                    LegControl::Priority
                } else {
                    minor
                }
            }
            JunctionControl::AllWayStop => LegControl::Stop,
            JunctionControl::Signals => LegControl::Signal,
        })
        .collect();
    let signal = (control == JunctionControl::Signals).then(|| {
        // Opposite legs share a phase; the rest get their own.
        let mut phases: Vec<Vec<u8>> = vec![];
        let mut used = vec![false; n];
        for i in 0..n {
            if used[i] || legs[i].lanes_in == 0 {
                continue;
            }
            used[i] = true;
            let mut p = vec![i as u8];
            if let Some(j) = (0..n).find(|&j| !used[j] && legs[j].lanes_in > 0 && legs[i].dir.dot(legs[j].dir) < -0.9) {
                used[j] = true;
                p.push(j as u8);
            }
            phases.push(p);
        }
        SignalProgram { phases, timing: cfg.and_then(|c| c.signal).unwrap_or_default() }
    });
    ResolvedControl { control, legs: leg_ctl, signal }
}

/// Drop overrides that no longer apply to the network as built (after an
/// upgrade changed a segment's preset): zone fills that no longer fit, lane
/// restrictions and arrows for lanes that are gone, and legs that no longer
/// exist. Returns a human-readable notice per dropped override.
pub fn prune_overrides(
    net: &mut crate::network::RoadNetwork,
    cat: &crate::catalog::RoadCatalog,
    geom: &crate::geometry::NetworkGeometry,
) -> Vec<String> {
    use crate::catalog::LaneDir;
    let mut notices = vec![];
    let presets: BTreeMap<SegmentId, crate::catalog::PresetId> = net.segments.iter().map(|(id, s)| (*id, s.preset)).collect();
    let rules = &mut net.rules;
    rules.segments.retain(|sid, cfg| {
        let Some(&pid) = presets.get(sid) else { return false };
        let name = &cat.preset(pid).name;
        cfg.zones.retain(|&z, fill| {
            let ok = cat.fill(fill).is_some_and(|f| cat.fill_fits(pid, z as usize, f));
            if !ok {
                notices.push(format!("{name}: zone {z} can't hold \"{fill}\" any more; using the road's own"));
            }
            ok
        });
        cfg.restrictions.retain(|&(fwd, lane), r| {
            let n = cat.lane_count(pid, if fwd { LaneDir::Forward } else { LaneDir::Backward });
            let ok = (lane as usize) < n;
            if !ok {
                notices.push(format!("{name}: lane {lane} is gone; dropped its {r:?} restriction"));
            }
            ok
        });
        !cfg.is_empty()
    });
    rules.junctions.retain(|nid, jc| {
        let Some(jg) = geom.nodes.get(nid) else { return false };
        jc.legs.retain(|&d, lc| {
            let Some(leg) = jg.legs.iter().find(|l| l.dir8.index() == d) else { return false };
            let before = lc.lane_arrows.len();
            lc.lane_arrows.retain(|&lane, _| (lane as usize) < leg.lanes_in);
            if lc.lane_arrows.len() != before {
                notices.push(format!("junction: lane arrows for {} removed lane(s) dropped", before - lc.lane_arrows.len()));
            }
            !lc.is_empty()
        });
        !jc.is_empty()
    });
    notices
}

#[cfg(test)]
mod tests {
    use super::*;

    fn leg(d: Dir8, rank: u32) -> LegInfo {
        LegInfo { dir: d.vec().normalize(), dir8: d, rank, lanes_in: (rank / 2).max(1) as usize }
    }

    #[test]
    fn default_arrow_rules() {
        assert_eq!(default_arrows(1, LEFT | STRAIGHT | RIGHT), vec![LEFT | STRAIGHT | RIGHT]);
        assert_eq!(default_arrows(2, LEFT | STRAIGHT | RIGHT), vec![STRAIGHT | RIGHT, LEFT | STRAIGHT]);
        assert_eq!(default_arrows(3, LEFT | STRAIGHT | RIGHT), vec![STRAIGHT | RIGHT, STRAIGHT, LEFT | STRAIGHT]);
        // Stem of a T: no straight.
        assert_eq!(default_arrows(2, LEFT | RIGHT), vec![RIGHT, LEFT]);
        assert_eq!(default_arrows(3, LEFT | RIGHT), vec![RIGHT, RIGHT, LEFT]);
        // Only straight.
        assert_eq!(default_arrows(2, STRAIGHT), vec![STRAIGHT, STRAIGHT]);
    }

    #[test]
    fn default_controls() {
        use Dir8::*;
        let four = |r: [u32; 4]| resolve_control(&[leg(E, r[0]), leg(N, r[1]), leg(W, r[2]), leg(S, r[3])], None);
        assert_eq!(four([2, 2, 2, 2]).control, JunctionControl::AllWayStop);
        let mixed = four([4, 2, 4, 2]);
        assert_eq!(mixed.control, JunctionControl::Stop);
        assert_eq!(mixed.legs, vec![LegControl::Priority, LegControl::Stop, LegControl::Priority, LegControl::Stop]);
        let big = four([4, 4, 4, 4]);
        assert_eq!(big.control, JunctionControl::Signals);
        assert_eq!(big.signal.as_ref().unwrap().phases, vec![vec![0, 2], vec![1, 3]]);
        let t = resolve_control(&[leg(E, 2), leg(N, 2), leg(W, 2)], None);
        assert_eq!(t.legs, vec![LegControl::Priority, LegControl::Stop, LegControl::Priority]);
        // Override.
        let mut cfg = JunctionConfig { control: Some(JunctionControl::Signals), ..Default::default() };
        cfg.legs.insert(N.index(), LegConfig { priority: Some(true), ..Default::default() });
        assert_eq!(resolve_control(&[leg(E, 2), leg(N, 2), leg(W, 2)], Some(&cfg)).control, JunctionControl::Signals);
    }

    #[test]
    fn signal_cycle() {
        let p = SignalProgram { phases: vec![vec![0, 2], vec![1]], timing: SignalTiming::default() };
        assert_eq!(p.light(0, 1.0), Light::Green);
        assert_eq!(p.light(1, 1.0), Light::Red);
        assert_eq!(p.light(0, 19.0), Light::Amber);
        assert_eq!(p.light(0, 22.0), Light::Red);
        assert_eq!(p.light(1, 23.0), Light::Green);
        assert_eq!(p.light(0, p.cycle() as f64 + 1.0), Light::Green);
    }
}
