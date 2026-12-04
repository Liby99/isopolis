//! Grid geometry primitives shared by all Isopolis simulation crates.
//!
//! Conventions: cell `(x, y)` with `x` east and `y` north; world meters with
//! `z` up. Cell `(x, y)` covers `[x*CELL, (x+1)*CELL) × [y*CELL, (y+1)*CELL)`.

use glam::Vec2;
use serde::{Deserialize, Serialize};

/// Edge length of one grid cell in meters.
pub const CELL: f32 = 16.0;

/// A grid cell coordinate.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize, Default)]
pub struct Cell {
    pub x: i32,
    pub y: i32,
}

impl Cell {
    pub const fn new(x: i32, y: i32) -> Self {
        Self { x, y }
    }

    /// World-space center of the cell (meters, ground plane).
    pub fn center(self) -> Vec2 {
        Vec2::new((self.x as f32 + 0.5) * CELL, (self.y as f32 + 0.5) * CELL)
    }

    /// The cell containing a world-space point.
    pub fn from_world(p: Vec2) -> Self {
        Self::new((p.x / CELL).floor() as i32, (p.y / CELL).floor() as i32)
    }

    pub fn step(self, d: Dir8) -> Self {
        let (dx, dy) = d.offset();
        Self::new(self.x + dx, self.y + dy)
    }

    /// Chebyshev distance (number of 8-direction steps).
    pub fn chebyshev(self, o: Cell) -> i32 {
        (self.x - o.x).abs().max((self.y - o.y).abs())
    }
}

/// One of the 8 grid directions, counter-clockwise starting at east.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum Dir8 {
    E = 0,
    NE = 1,
    N = 2,
    NW = 3,
    W = 4,
    SW = 5,
    S = 6,
    SE = 7,
}

impl Dir8 {
    pub const ALL: [Dir8; 8] = [Dir8::E, Dir8::NE, Dir8::N, Dir8::NW, Dir8::W, Dir8::SW, Dir8::S, Dir8::SE];

    pub fn from_index(i: u8) -> Self {
        Self::ALL[(i & 7) as usize]
    }

    pub fn index(self) -> u8 {
        self as u8
    }

    pub fn offset(self) -> (i32, i32) {
        match self {
            Dir8::E => (1, 0),
            Dir8::NE => (1, 1),
            Dir8::N => (0, 1),
            Dir8::NW => (-1, 1),
            Dir8::W => (-1, 0),
            Dir8::SW => (-1, -1),
            Dir8::S => (0, -1),
            Dir8::SE => (1, -1),
        }
    }

    pub fn from_offset(dx: i32, dy: i32) -> Option<Self> {
        Self::ALL.into_iter().find(|d| d.offset() == (dx.signum(), dy.signum()) && (dx != 0 || dy != 0))
    }

    pub fn opposite(self) -> Self {
        Self::from_index(self.index() + 4)
    }

    pub fn is_diagonal(self) -> bool {
        self.index() % 2 == 1
    }

    /// Unit vector in world space.
    pub fn vec(self) -> Vec2 {
        let (dx, dy) = self.offset();
        Vec2::new(dx as f32, dy as f32).normalize()
    }

    /// Length of one step in this direction, in meters.
    pub fn step_len(self) -> f32 {
        if self.is_diagonal() { CELL * std::f32::consts::SQRT_2 } else { CELL }
    }
}

/// An inclusive axis-aligned rectangle of cells.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CellRect {
    pub min: Cell,
    pub max: Cell,
}

impl CellRect {
    /// Rectangle spanning two corner cells in any order.
    pub fn from_corners(a: Cell, b: Cell) -> Self {
        Self { min: Cell::new(a.x.min(b.x), a.y.min(b.y)), max: Cell::new(a.x.max(b.x), a.y.max(b.y)) }
    }

    pub fn contains(&self, c: Cell) -> bool {
        c.x >= self.min.x && c.x <= self.max.x && c.y >= self.min.y && c.y <= self.max.y
    }

    pub fn cells(&self) -> impl Iterator<Item = Cell> + '_ {
        (self.min.y..=self.max.y).flat_map(move |y| (self.min.x..=self.max.x).map(move |x| Cell::new(x, y)))
    }

    pub fn area(&self) -> i64 {
        (self.max.x - self.min.x + 1) as i64 * (self.max.y - self.min.y + 1) as i64
    }
}

/// Deterministic SplitMix64 PRNG. Simulation code must use this, never a
/// platform or thread RNG, so runs are reproducible.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Rng {
    state: u64,
}

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform float in `[0, 1)`.
    pub fn f32(&mut self) -> f32 {
        (self.next_u64() >> 40) as f32 / (1u64 << 24) as f32
    }

    /// Uniform integer in `[0, n)`; `n` must be > 0.
    pub fn below(&mut self, n: u64) -> u64 {
        self.next_u64() % n
    }

    pub fn range_f32(&mut self, lo: f32, hi: f32) -> f32 {
        lo + (hi - lo) * self.f32()
    }
}

/// Stable 64-bit FNV-1a hasher for state hashing (stable across builds and
/// platforms, unlike `std`'s `DefaultHasher`).
#[derive(Clone, Debug)]
pub struct StableHasher(u64);

impl Default for StableHasher {
    fn default() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }
}

impl StableHasher {
    pub fn write(&mut self, bytes: &[u8]) {
        for b in bytes {
            self.0 ^= *b as u64;
            self.0 = self.0.wrapping_mul(0x0000_0100_0000_01B3);
        }
    }
    pub fn u32(&mut self, v: u32) {
        self.write(&v.to_le_bytes());
    }
    pub fn u64(&mut self, v: u64) {
        self.write(&v.to_le_bytes());
    }
    pub fn f32(&mut self, v: f32) {
        self.u32(v.to_bits());
    }
    pub fn finish(&self) -> u64 {
        self.0
    }
}

/// Hash of integer coordinates, used for deterministic value noise.
pub fn hash2(seed: u64, x: i32, y: i32) -> u64 {
    let mut r = Rng::new(seed ^ ((x as u32 as u64) << 32 | y as u32 as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15));
    r.next_u64()
}

/// Smooth value noise in roughly `[0, 1]`.
pub fn value_noise(seed: u64, p: Vec2) -> f32 {
    let i = p.floor();
    let f = p - i;
    let u = f * f * (Vec2::splat(3.0) - 2.0 * f);
    let (x, y) = (i.x as i32, i.y as i32);
    let h = |dx: i32, dy: i32| (hash2(seed, x + dx, y + dy) >> 40) as f32 / (1u64 << 24) as f32;
    let a = h(0, 0) + (h(1, 0) - h(0, 0)) * u.x;
    let b = h(0, 1) + (h(1, 1) - h(0, 1)) * u.x;
    a + (b - a) * u.y
}

/// Fractal Brownian motion over [`value_noise`].
pub fn fbm(seed: u64, p: Vec2, octaves: u32) -> f32 {
    let (mut sum, mut amp, mut freq, mut norm) = (0.0, 0.5, 1.0, 0.0);
    for o in 0..octaves {
        sum += amp * value_noise(seed.wrapping_add(o as u64 * 1013), p * freq);
        norm += amp;
        amp *= 0.5;
        freq *= 2.0;
    }
    sum / norm
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dir_roundtrip() {
        for d in Dir8::ALL {
            let (dx, dy) = d.offset();
            assert_eq!(Dir8::from_offset(dx, dy), Some(d));
            assert_eq!(d.opposite().opposite(), d);
        }
        assert_eq!(Dir8::from_offset(0, 0), None);
    }

    #[test]
    fn rng_is_deterministic() {
        let mut a = Rng::new(42);
        let mut b = Rng::new(42);
        for _ in 0..100 {
            assert_eq!(a.next_u64(), b.next_u64());
        }
        let f = Rng::new(1).f32();
        assert!((0.0..1.0).contains(&f));
    }

    #[test]
    fn rect_cells() {
        let r = CellRect::from_corners(Cell::new(3, 1), Cell::new(1, 2));
        assert_eq!(r.cells().count(), 6);
        assert_eq!(r.area(), 6);
    }
}
