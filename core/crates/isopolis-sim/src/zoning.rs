//! Zones and grown buildings.

use isopolis_geom::Cell;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum Zone {
    #[default]
    None,
    Residential,
    Commercial,
    Office,
    Industrial,
}

impl Zone {
    pub fn is_job(self) -> bool {
        matches!(self, Zone::Commercial | Zone::Office | Zone::Industrial)
    }

    pub fn max_level(self) -> u8 {
        match self {
            Zone::None => 0,
            Zone::Residential => 4,
            Zone::Commercial => 4,
            Zone::Office => 6,
            Zone::Industrial => 3,
        }
    }

    /// Zoning cost per cell.
    pub fn cost_per_cell(self) -> i64 {
        if self == Zone::None { 0 } else { 5 }
    }
}

/// A grown building occupying one cell (placeholder until lots arrive).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Building {
    pub cell: Cell,
    pub zone: Zone,
    pub level: u8,
    /// Cosmetic variant seed.
    pub variant: u32,
}

impl Building {
    /// Residents (residential) or jobs (other zones).
    pub fn capacity(&self) -> u32 {
        let l = self.level as u32;
        match self.zone {
            Zone::None => 0,
            Zone::Residential => 8 * l * l,
            Zone::Commercial => 6 * l * l,
            Zone::Office => 10 * l * l,
            Zone::Industrial => 14 * l,
        }
    }

    /// Building height in meters (for rendering and shadows).
    pub fn height_m(&self) -> f32 {
        let l = self.level as f32;
        let jitter = (self.variant % 7) as f32 * 0.6;
        match self.zone {
            Zone::None => 0.0,
            Zone::Residential => 5.0 + l * l * 3.0 + jitter,
            Zone::Commercial => 6.0 + l * l * 4.0 + jitter,
            Zone::Office => 10.0 + l * l * 6.0 + jitter * 2.0,
            Zone::Industrial => 7.0 + l * 3.0 + jitter,
        }
    }

    /// Footprint inset (meters each side) so blocks read as separate buildings.
    pub fn inset_m(&self) -> f32 {
        match self.zone {
            Zone::Industrial => 1.0,
            Zone::Residential if self.level <= 1 => 3.5,
            _ => 1.5 + (self.variant % 3) as f32 * 0.5,
        }
    }
}
