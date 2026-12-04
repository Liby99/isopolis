//! Heightmap terrain. Heights live at cell corners: `(w+1) × (h+1)` samples.

use glam::Vec2;
use isopolis_geom::{CELL, Cell, fbm};
use serde::{Deserialize, Serialize};

/// Sea level in meters.
pub const SEA_LEVEL: f32 = 0.0;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Terrain {
    /// Size in cells.
    pub width: u32,
    pub height: u32,
    heights: Vec<f32>,
}

fn smoothstep(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

impl Terrain {
    pub fn flat(width: u32, height: u32, h: f32) -> Self {
        Self { width, height, heights: vec![h; ((width + 1) * (height + 1)) as usize] }
    }

    /// Procedural terrain: a buildable plateau in the middle, hills, mountains and water around it.
    pub fn generate(width: u32, height: u32, seed: u64) -> Self {
        let mut t = Self::flat(width, height, 0.0);
        let center = Vec2::new(width as f32, height as f32) * 0.5;
        let flat_r = width.min(height) as f32 * 0.22;
        for y in 0..=height {
            for x in 0..=width {
                let p = Vec2::new(x as f32, y as f32);
                let n = fbm(seed, p / 28.0, 5);
                let ridge = 1.0 - (fbm(seed ^ 0xABCD, p / 60.0, 3) * 2.0 - 1.0).abs();
                let wild = n * 70.0 - 22.0 + ridge.powi(3) * 90.0;
                let base = 5.0 + (n - 0.5) * 6.0;
                let k = smoothstep(flat_r, flat_r * 2.1, p.distance(center));
                t.heights[(y * (width + 1) + x) as usize] = base + (wild - base) * k;
            }
        }
        t
    }

    fn idx(&self, x: i32, y: i32) -> usize {
        let x = x.clamp(0, self.width as i32);
        let y = y.clamp(0, self.height as i32);
        (y as u32 * (self.width + 1) + x as u32) as usize
    }

    /// Height at corner `(x, y)` (clamped to the map).
    pub fn corner(&self, x: i32, y: i32) -> f32 {
        self.heights[self.idx(x, y)]
    }

    pub fn set_corner(&mut self, x: i32, y: i32, h: f32) {
        let i = self.idx(x, y);
        self.heights[i] = h;
    }

    /// Bilinear height at a world-space point (meters).
    pub fn height_at(&self, p: Vec2) -> f32 {
        let g = p / CELL;
        let (x0, y0) = (g.x.floor(), g.y.floor());
        let (fx, fy) = (g.x - x0, g.y - y0);
        let (x0, y0) = (x0 as i32, y0 as i32);
        let a = self.corner(x0, y0) + (self.corner(x0 + 1, y0) - self.corner(x0, y0)) * fx;
        let b = self.corner(x0, y0 + 1) + (self.corner(x0 + 1, y0 + 1) - self.corner(x0, y0 + 1)) * fx;
        a + (b - a) * fy
    }

    pub fn cell_height(&self, c: Cell) -> f32 {
        self.height_at(c.center())
    }

    /// Max height difference between the corners of a cell.
    pub fn cell_relief(&self, c: Cell) -> f32 {
        let hs = [self.corner(c.x, c.y), self.corner(c.x + 1, c.y), self.corner(c.x, c.y + 1), self.corner(c.x + 1, c.y + 1)];
        let (lo, hi) = hs.iter().fold((f32::MAX, f32::MIN), |(l, h), &v| (l.min(v), h.max(v)));
        hi - lo
    }

    pub fn is_underwater(&self, c: Cell) -> bool {
        self.cell_height(c) < SEA_LEVEL + 0.5
    }

    /// Raise (positive `delta`) or lower terrain with a smooth falloff. `radius` in cells.
    pub fn brush(&mut self, center: Cell, radius: f32, delta: f32) {
        let r = radius.ceil() as i32 + 1;
        let c = Vec2::new(center.x as f32 + 0.5, center.y as f32 + 0.5);
        for y in (center.y - r)..=(center.y + r + 1) {
            for x in (center.x - r)..=(center.x + r + 1) {
                if x < 0 || y < 0 || x > self.width as i32 || y > self.height as i32 {
                    continue;
                }
                let d = Vec2::new(x as f32, y as f32).distance(c);
                let w = 1.0 - smoothstep(radius * 0.4, radius, d);
                if w > 0.0 {
                    let h = self.corner(x, y) + delta * w;
                    self.set_corner(x, y, h.clamp(-40.0, 400.0));
                }
            }
        }
    }

    pub fn hash_into(&self, h: &mut isopolis_geom::StableHasher) {
        for v in &self.heights {
            h.f32(*v);
        }
    }
}
