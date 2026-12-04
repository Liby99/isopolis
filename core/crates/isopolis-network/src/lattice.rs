//! The half-cell road lattice.
//!
//! Road nodes sit on points whose coordinates are multiples of half a cell
//! (8 m): cell centers, cell corners and cell edge midpoints. Which lattice
//! lines a road's centerline may follow depends on its footprint width and
//! direction (see `docs/09-road-system.md` §2).

use glam::Vec2;
use isopolis_geom::{CELL, Cell, Dir8};
use serde::{Deserialize, Serialize};

/// Half a cell in meters.
pub const HALF: f32 = CELL * 0.5;

/// A lattice position in half-cell units.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize, Default)]
pub struct HalfPos {
    pub x: i32,
    pub y: i32,
}

impl HalfPos {
    pub const fn new(x: i32, y: i32) -> Self {
        Self { x, y }
    }

    pub fn world(self) -> Vec2 {
        Vec2::new(self.x as f32 * HALF, self.y as f32 * HALF)
    }

    pub fn cell_center(c: Cell) -> Self {
        Self::new(2 * c.x + 1, 2 * c.y + 1)
    }

    pub fn cell_corner(c: Cell) -> Self {
        Self::new(2 * c.x, 2 * c.y)
    }

    /// Nearest lattice point to a world position.
    pub fn round(p: Vec2) -> Self {
        Self::new((p.x / HALF).round() as i32, (p.y / HALF).round() as i32)
    }

    pub fn step(self, d: Dir8, n: i32) -> Self {
        let (dx, dy) = d.offset();
        Self::new(self.x + dx * n, self.y + dy * n)
    }

    /// Direction and step count from `self` to `o` if they lie on one of the 8 lines.
    pub fn dir_to(self, o: HalfPos) -> Option<(Dir8, i32)> {
        let (dx, dy) = (o.x - self.x, o.y - self.y);
        if dx == 0 && dy == 0 {
            return None;
        }
        if dx != 0 && dy != 0 && dx.abs() != dy.abs() {
            return None;
        }
        Some((Dir8::from_offset(dx, dy)?, dx.abs().max(dy.abs())))
    }
}

/// The lattice coordinate that is constant along a line in direction `d`.
fn line_coord(p: HalfPos, d: Dir8) -> i32 {
    match d {
        Dir8::E | Dir8::W => p.y,
        Dir8::N | Dir8::S => p.x,
        Dir8::NE | Dir8::SW => p.y - p.x,
        Dir8::NW | Dir8::SE => p.y + p.x,
    }
}

/// Whether a road of footprint `width` heading `d` may have its centerline through `p`.
///
/// Width 1: straight along cell centers, diagonal through cell edge midpoints.
/// Width 2: straight along cell boundaries, diagonal through cell centers and corners.
pub fn on_centerline(p: HalfPos, width: u8, d: Dir8) -> bool {
    (line_coord(p, d).rem_euclid(2) == 1) == (width % 2 == 1)
}

/// Nearest lattice point to `p` that is a valid centerline point for (`width`, `d`).
pub fn snap(p: Vec2, width: u8, d: Dir8) -> HalfPos {
    let base = HalfPos::round(p);
    let mut best = base;
    let mut best_d = f32::MAX;
    for dy in -2..=2 {
        for dx in -2..=2 {
            let c = HalfPos::new(base.x + dx, base.y + dy);
            if on_centerline(c, width, d) {
                let dist = c.world().distance_squared(p);
                if dist < best_d - 1e-6 {
                    best_d = dist;
                    best = c;
                }
            }
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn centerline_parity() {
        let center = HalfPos::cell_center(Cell::new(3, 4));
        let corner = HalfPos::cell_corner(Cell::new(3, 4));
        assert!(on_centerline(center, 1, Dir8::E));
        assert!(on_centerline(center, 1, Dir8::N));
        assert!(!on_centerline(center, 1, Dir8::NE), "width-1 diagonals run through edge midpoints");
        assert!(on_centerline(HalfPos::new(6, 9), 1, Dir8::NE));
        assert!(on_centerline(corner, 2, Dir8::E));
        assert!(on_centerline(corner, 2, Dir8::NE));
        assert!(on_centerline(center, 2, Dir8::NE));
        assert!(!on_centerline(center, 2, Dir8::E));
    }

    #[test]
    fn snapping() {
        let p = snap(Vec2::new(50.0, 50.0), 2, Dir8::E);
        assert!(on_centerline(p, 2, Dir8::E));
        assert!(p.world().distance(Vec2::new(50.0, 50.0)) <= HALF * 1.5);
    }
}
