//! Turn a drag gesture into road pieces: straight runs, a 45° bend, or a
//! smooth curve. Never produces staircase zig-zags.

use crate::NetworkError;
use crate::catalog::{CURVE_RADII_CELLS, PresetId, RoadCatalog};
use crate::lattice::{HalfPos, on_centerline, snap};
use crate::network::{Piece, RoadNetwork, Shape, curve_end};
use glam::Vec2;
use isopolis_geom::{CELL, Dir8};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DragInput {
    /// World-space start and end of the drag (meters).
    pub start: Vec2,
    pub end: Vec2,
    pub preset: PresetId,
    /// `Some(size class)` to join runs with a smooth curve instead of a sharp bend.
    pub curve: Option<u8>,
}

/// Octilinear decomposition of `v` into a diagonal and an axis run (both ≥ 0).
fn decompose(v: Vec2) -> (Dir8, f32, Dir8, f32) {
    let (ax, ay) = (v.x.abs(), v.y.abs());
    let diag = Dir8::from_offset(v.x.signum() as i32, v.y.signum() as i32).unwrap_or(Dir8::NE);
    let axis = if ax >= ay {
        Dir8::from_offset(v.x.signum() as i32, 0).unwrap_or(Dir8::E)
    } else {
        Dir8::from_offset(0, v.y.signum() as i32).unwrap_or(Dir8::N)
    };
    let diag_len = ax.min(ay) * std::f32::consts::SQRT_2;
    let axis_len = ax.max(ay) - ax.min(ay);
    (diag, diag_len, axis, axis_len)
}

/// Steps along `d` from `a` that best approach `target` (≥ 0).
fn steps_toward(a: HalfPos, d: Dir8, target: Vec2) -> i32 {
    let (dx, dy) = d.offset();
    let step = Vec2::new(dx as f32, dy as f32) * crate::lattice::HALF;
    ((target - a.world()).dot(step) / step.length_squared()).round().max(0.0) as i32
}

/// Start point: an existing node near the cursor if usable, otherwise the snapped lattice point.
fn start_point(net: &RoadNetwork, p: Vec2, width: u8, d: Dir8) -> HalfPos {
    let snapped = snap(p, width, d);
    let near = net
        .nodes()
        .filter(|(_, n)| n.pos.world().distance(p) < CELL * 0.6 && on_centerline(n.pos, width, d))
        .min_by(|a, b| a.1.pos.world().distance(p).total_cmp(&b.1.pos.world().distance(p)));
    near.map(|(_, n)| n.pos).unwrap_or(snapped)
}

/// Plan the pieces for a drag.
pub fn plan_drag(net: &RoadNetwork, catalog: &RoadCatalog, input: &DragInput) -> Result<Vec<Piece>, NetworkError> {
    let width = catalog.base_of(input.preset).width;
    let v = input.end - input.start;
    if v.length() < CELL * 0.5 {
        return Err(NetworkError::ZeroLength);
    }
    let (diag, dlen, axis, alen) = decompose(v);
    let tiny = CELL * 0.75;
    // Longer run first, unless the drag starts on an existing node that only
    // the other direction can leave from (so the new road stays connected).
    let (mut d0, mut d1, mut first_len) = if dlen >= alen { (diag, axis, dlen) } else { (axis, diag, alen) };
    let mut second_len = if dlen >= alen { alen } else { dlen };
    if second_len >= tiny {
        let near = net
            .nodes()
            .filter(|(_, n)| n.pos.world().distance(input.start) < CELL * 0.6)
            .min_by(|a, b| a.1.pos.world().distance(input.start).total_cmp(&b.1.pos.world().distance(input.start)));
        if let Some((_, n)) = near
            && !on_centerline(n.pos, width, d0)
            && on_centerline(n.pos, width, d1)
        {
            std::mem::swap(&mut d0, &mut d1);
            std::mem::swap(&mut first_len, &mut second_len);
        }
    }
    let a = start_point(net, input.start, width, d0);

    if second_len < tiny {
        let k = steps_toward(a, d0, input.end);
        if k == 0 {
            return Err(NetworkError::ZeroLength);
        }
        return Ok(vec![Piece { a, b: a.step(d0, k), shape: Shape::Straight }]);
    }

    match input.curve {
        None => {
            // Sharp 45° bend at a corner valid for both directions.
            let ideal = input.start + d0.vec() * first_len;
            let mut best: Option<(f32, HalfPos)> = None;
            let k0 = steps_toward(a, d0, ideal);
            for k in (k0 - 3).max(1)..=(k0 + 3) {
                let p = a.step(d0, k);
                if on_centerline(p, width, d1) {
                    let err = p.world().distance(ideal);
                    if best.is_none_or(|(e, _)| err < e - 1e-4) {
                        best = Some((err, p));
                    }
                }
            }
            let (_, corner) = best.ok_or(NetworkError::NotAligned)?;
            let k1 = steps_toward(corner, d1, input.end);
            let mut pieces = vec![Piece { a, b: corner, shape: Shape::Straight }];
            if k1 > 0 {
                pieces.push(Piece { a: corner, b: corner.step(d1, k1), shape: Shape::Straight });
            }
            Ok(pieces)
        }
        Some(class) => {
            let base = catalog.base_of(input.preset);
            let class = class.max(base.min_curve).min(CURVE_RADII_CELLS.len() as u8 - 1);
            let radius = CURVE_RADII_CELLS[class as usize] * CELL;
            // Try 45° and 90° turns toward the target; pick the best-fitting start offset.
            let candidates = [d0.index() as i32 + 1, d0.index() as i32 - 1, d0.index() as i32 + 2, d0.index() as i32 - 2];
            let max_k = steps_toward(a, d0, input.end) + 2;
            let mut best: Option<(f32, Vec<Piece>)> = None;
            for c in candidates {
                let e_dir = Dir8::from_index(c.rem_euclid(8) as u8);
                for k in 0..=max_k {
                    let s = a.step(d0, k);
                    let Some(e) = curve_end(s, d0, e_dir, radius, width) else { continue };
                    // Remaining straight run toward the target.
                    let along = (input.end - e.world()).dot(e_dir.vec());
                    if along < -CELL * 0.5 {
                        continue;
                    }
                    let lateral = (input.end - e.world()).perp_dot(e_dir.vec()).abs();
                    let k1 = steps_toward(e, e_dir, input.end);
                    let err = lateral + if c.abs_diff(d0.index() as i32) == 2 { 0.5 } else { 0.0 };
                    if best.as_ref().is_none_or(|(b, _)| err < *b - 1e-3) {
                        let mut pieces = vec![];
                        if k > 0 {
                            pieces.push(Piece { a, b: s, shape: Shape::Straight });
                        }
                        pieces.push(Piece { a: s, b: e, shape: Shape::Curve { start_dir: d0, end_dir: e_dir, radius } });
                        if k1 > 0 {
                            pieces.push(Piece { a: e, b: e.step(e_dir, k1), shape: Shape::Straight });
                        }
                        best = Some((err, pieces));
                    }
                }
            }
            best.map(|(_, p)| p).ok_or(NetworkError::NotAligned)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lattice::HALF;

    #[test]
    fn straight_and_bend() {
        let cat = RoadCatalog::builtin();
        let street = cat.preset_id("street").unwrap();
        let net = RoadNetwork::new();
        let p = plan_drag(
            &net,
            &cat,
            &DragInput { start: Vec2::new(24.0, 24.0), end: Vec2::new(200.0, 30.0), preset: street, curve: None },
        )
        .unwrap();
        assert_eq!(p.len(), 1);
        assert!(on_centerline(p[0].a, 1, Dir8::E));
        let p = plan_drag(
            &net,
            &cat,
            &DragInput { start: Vec2::new(24.0, 24.0), end: Vec2::new(300.0, 120.0), preset: street, curve: None },
        )
        .unwrap();
        assert_eq!(p.len(), 2);
        let (d0, _) = p[0].a.dir_to(p[0].b).unwrap();
        let (d1, _) = p[1].a.dir_to(p[1].b).unwrap();
        assert_eq!(d0, Dir8::E);
        assert_eq!(d1, Dir8::NE);
        // The corner shifts half a cell so both centerlines are valid.
        assert!(on_centerline(p[1].a, 1, Dir8::NE) && on_centerline(p[1].a, 1, Dir8::E));
    }

    #[test]
    fn curve_reaches_target() {
        let cat = RoadCatalog::builtin();
        let avenue = cat.preset_id("boulevard").unwrap();
        let net = RoadNetwork::new();
        let end = Vec2::new(400.0, 300.0);
        let p = plan_drag(&net, &cat, &DragInput { start: Vec2::new(0.0, 0.0), end, preset: avenue, curve: Some(2) }).unwrap();
        assert!(p.iter().any(|x| matches!(x.shape, Shape::Curve { .. })));
        for w in p.windows(2) {
            assert_eq!(w[0].b, w[1].a, "pieces chain");
        }
        let last = p.last().unwrap().b.world();
        assert!(last.distance(end) < 3.0 * CELL, "ends near the cursor: {last} vs {end}");
        let _ = HALF;
    }
}
