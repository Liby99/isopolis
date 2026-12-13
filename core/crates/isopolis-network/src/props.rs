//! Props (see `docs/09-road-system.md` §8): generated from zone contents and
//! junction control, plus props placed by hand. Purely visual: traffic never
//! looks at them.
//!
//! Generated props are derived (rebuilt with the geometry). Manual props and
//! the positions of removed generated props are persistent and stored on the
//! [`RoadNetwork`]; removal points survive regeneration.

use crate::catalog::{Across, PropRule, RoadCatalog, SectionKind, ZoneRole};
use crate::geometry::{CURB_HEIGHT, NetworkGeometry, NodeKind, sample_line};
use crate::network::{NodeId, RoadNetwork};
use crate::rules::LegControl;
use glam::{Vec2, Vec3};
use serde::{Deserialize, Serialize};

/// Generated props within this distance (m) of a removal point stay hidden.
pub const HIDE_RADIUS: f32 = 1.0;

/// A prop placed by the player.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ManualProp {
    /// Catalog prop id.
    pub prop: String,
    pub pos: Vec3,
    /// Facing direction, radians from +x (sim ground plane).
    pub heading: f32,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PropInstance {
    /// Index into `RoadCatalog::props`.
    pub prop: u16,
    pub pos: Vec3,
    /// Facing direction, radians from +x (sim ground plane).
    pub heading: f32,
    pub variant: u8,
    /// Signal heads: the junction node and leg (geometry leg index) they serve.
    pub signal: Option<(NodeId, u8)>,
    /// Mast arm length (m) for signal poles reaching over the lanes; 0 = none.
    pub arm: f32,
    pub manual: bool,
}

fn variant_of(cat: &RoadCatalog, prop: usize, p: Vec3) -> u8 {
    let n = cat.props[prop].variants.len().max(1) as u64;
    (isopolis_geom::hash2(0x9e37, (p.x * 4.0) as i32, (p.y * 4.0) as i32) % n) as u8
}

/// All props of the network: generated ones (minus hidden) and manual ones.
pub fn build_props(net: &RoadNetwork, cat: &RoadCatalog, geom: &NetworkGeometry) -> Vec<PropInstance> {
    let mut out = vec![];
    let mut put = |prop: usize, pos: Vec3, heading: f32, signal: Option<(NodeId, u8)>, arm: f32| {
        out.push(PropInstance {
            prop: prop as u16,
            pos,
            heading,
            variant: variant_of(cat, prop, pos),
            signal,
            arm,
            manual: false,
        });
    };

    // Along strips.
    for (&sid, sg) in &geom.segs {
        let sec0 = geom.section_at(net, cat, sid, sg.line[0].dir);
        // Sections depend only on the direction's diagonality: compute each once.
        let mut secs: Vec<(f32, crate::catalog::Section)> = vec![];
        for (k, st0) in sec0.strips.iter().enumerate() {
            let SectionKind::Fill(kind, role) = st0.kind else { continue };
            for rule in &cat.prop_rules {
                let PropRule::Along { prop, strip, spacing, start, across, margin } = rule else { continue };
                if *strip != kind {
                    continue;
                }
                let Some(pi) = cat.prop_id(prop) else { continue };
                let (lo, hi) = match role {
                    ZoneRole::Edge => (sg.trim_a + 1.0, sg.length - sg.trim_b - 1.0),
                    ZoneRole::Median => (sg.lane_trim_a + 1.0, sg.length - sg.lane_trim_b - 1.0),
                };
                let mut s = *start;
                while s <= hi {
                    if s >= lo {
                        let (p, d) = sample_line(&sg.line, s);
                        let key = crate::network::diagonality(d);
                        let ki = match secs.iter().position(|(x, _)| (x - key).abs() < 1e-4) {
                            Some(ki) => ki,
                            None => {
                                secs.push((key, geom.section_at(net, cat, sid, d)));
                                secs.len() - 1
                            }
                        };
                        let sec = &secs[ki].1;
                        if let Some(st) = sec.strips.get(k).filter(|x| x.kind == st0.kind) {
                            let (inner, outer) =
                                if st.left.abs() < st.right.abs() { (st.left, st.right) } else { (st.right, st.left) };
                            let toward_outer = (outer - inner).signum();
                            let lat = match across {
                                Across::Inner => inner + toward_outer * margin,
                                Across::Center => (st.left + st.right) * 0.5,
                                Across::Outer => outer - toward_outer * margin,
                            };
                            let lift = if kind.raised() { CURB_HEIGHT } else { 0.02 };
                            let pos = (p + d.perp() * lat).extend(net.elevation_at(sid, s, sg.length) + lift);
                            // Face the carriageway (edge props) or along the road (medians).
                            let face = if role == ZoneRole::Edge { d.perp() * -lat.signum() } else { d };
                            put(pi, pos, face.y.atan2(face.x), None, 0.0);
                        }
                    }
                    s += spacing.max(1.0);
                }
            }
        }
    }

    // Junctions: control props and crosswalk bollards.
    let id = |name: &str| cat.prop_id(name);
    let bollard = cat.prop_rules.iter().find_map(|r| match r {
        PropRule::CrosswalkEnds { prop } => cat.prop_id(prop),
        _ => None,
    });
    for (&nid, jg) in &geom.nodes {
        if jg.kind != NodeKind::Junction {
            continue;
        }
        let z = jg.center.z + CURB_HEIGHT;
        let c = jg.center.truncate();
        for (li, leg) in jg.legs.iter().enumerate() {
            let facing = leg.dir.y.atan2(leg.dir.x);
            // Arriving drivers' right-hand curb, at the stop line.
            let right = leg.dir.perp();
            let base = c + leg.dir * (leg.lane_trim - 0.6) + right * (leg.paved.0 + 0.9);
            if leg.lanes_in > 0 {
                match leg.control {
                    LegControl::Stop => {
                        if let Some(p) = id("stop_sign") {
                            put(p, base.extend(z), facing, None, 0.0);
                        }
                    }
                    LegControl::Yield => {
                        if let Some(p) = id("yield_sign") {
                            put(p, base.extend(z), facing, None, 0.0);
                        }
                    }
                    LegControl::Signal => {
                        if let Some(p) = id("signal") {
                            let arm = (leg.paved.0 * 0.7).max(2.0);
                            put(p, base.extend(z), facing, Some((nid, li as u8)), arm);
                            // Far-side head across the junction.
                            if let Some(o) = jg.legs.iter().find(|o| o.dir.dot(leg.dir) < -0.9) {
                                let far = c + o.dir * (o.trim + 1.2) + right * (o.paved.1 + 0.9);
                                put(p, far.extend(z), facing, Some((nid, li as u8)), 0.0);
                            }
                        }
                    }
                    LegControl::Priority => {}
                }
            }
            if leg.crosswalk
                && let Some(b) = bollard
            {
                let at = c + leg.dir * (leg.trim + 2.0);
                // `right` (the arriving drivers' right) is the leg's left looking away from the node.
                let sides = [(leg.side_fill.0, right, leg.paved.0), (leg.side_fill.1, -right, leg.paved.1)];
                for (fill, n, half) in sides {
                    if fill == Some(crate::catalog::StripKind::Sidewalk) {
                        put(b, (at + n * (half + 0.35)).extend(z), facing, None, 0.0);
                    }
                }
            }
        }
    }

    out.retain(|p| !net.hidden_props.iter().any(|h| h.distance(p.pos.truncate()) < HIDE_RADIUS));
    for m in &net.manual_props {
        if let Some(pi) = cat.prop_id(&m.prop) {
            out.push(PropInstance {
                prop: pi as u16,
                pos: m.pos,
                heading: m.heading,
                variant: variant_of(cat, pi, m.pos),
                signal: None,
                arm: 0.0,
                manual: true,
            });
        }
    }
    out
}

/// Ground-plane distance helper for tools.
pub fn nearest(props: &[PropInstance], p: Vec2) -> Option<(usize, f32)> {
    props.iter().enumerate().map(|(i, x)| (i, x.pos.truncate().distance(p))).min_by(|a, b| a.1.total_cmp(&b.1))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lattice::HalfPos;
    use crate::network::{Piece, Shape};

    #[test]
    fn props_follow_zones_and_control() {
        let cat = RoadCatalog::builtin();
        let mut net = RoadNetwork::new();
        let flat = |_: Vec2| 5.0;
        let b = cat.preset_id("boulevard").unwrap();
        let t = cat.preset_id("street_trees").unwrap();
        net.add_pieces(&[Piece { a: HalfPos::new(0, 20), b: HalfPos::new(80, 20), shape: Shape::Straight }], b, flat).unwrap();
        net.add_pieces(&[Piece { a: HalfPos::new(41, 20), b: HalfPos::new(41, 61), shape: Shape::Straight }], t, flat).unwrap();
        let geom = NetworkGeometry::build(&net, &cat);
        let props = build_props(&net, &cat, &geom);
        let count = |id: &str| props.iter().filter(|p| p.prop as usize == cat.prop_id(id).unwrap()).count();
        assert!(count("median_lamp") >= 4, "boulevard median lamps");
        assert!(count("street_lamp") >= 4, "sidewalk lamps");
        assert!(count("shrub") >= 20, "planting strips");
        assert!(count("tree") >= 8, "street trees");
        assert_eq!(count("stop_sign"), 1, "the street stops at the boulevard");
        assert!(count("bollard") >= 2);
        // Hiding a generated prop survives a rebuild; manual props are added.
        let lamp = props.iter().find(|p| p.prop as usize == cat.prop_id("median_lamp").unwrap()).unwrap();
        net.hidden_props.push(lamp.pos.truncate());
        net.manual_props.push(ManualProp { prop: "bench".into(), pos: Vec3::new(100.0, 100.0, 5.0), heading: 0.0 });
        let geom = NetworkGeometry::build(&net, &cat);
        let props2 = build_props(&net, &cat, &geom);
        assert_eq!(
            props2.iter().filter(|p| p.prop as usize == cat.prop_id("median_lamp").unwrap()).count(),
            count("median_lamp") - 1
        );
        assert!(props2.iter().any(|p| p.manual));
    }
}
