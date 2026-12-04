//! Lot spec and asset package formats (see `docs/05-assets-and-lots.md`).
//!
//! A [`LotSpec`] is the contract between the game, the AI generation
//! pipeline and modders. Positions are in lot-local meters: origin at the
//! lot's south-west corner, `x` east, `y` north, `z` up.

use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LotSpec {
    pub id: String,
    pub name: String,
    #[serde(default)]
    pub tags: Vec<String>,
    pub footprint: Footprint,
    pub class: BuildingClass,
    pub stats: Stats,
    pub building: BuildingSpec,
    pub ground: GroundSpec,
    #[serde(default)]
    pub animated: Vec<AnimatedElement>,
    pub lighting: LightingSpec,
    #[serde(default)]
    pub upgrades: Vec<Upgrade>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Side {
    North,
    East,
    South,
    West,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Footprint {
    /// Size in grid cells.
    pub cells: (u32, u32),
    /// Sides that must face a road.
    pub frontage: Vec<Side>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum BuildingClass {
    Residential { density: u8 },
    Commercial { density: u8 },
    Office { density: u8 },
    Industrial { kind: IndustryKind },
    Civic { service: Service },
    Landmark,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum IndustryKind {
    General,
    Farm,
    Ranch,
    Forestry,
    Quarry,
    Steel,
    Chemical,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Service {
    Fire,
    Police,
    Health,
    Education,
    Sports,
    Park,
    Power,
    Water,
    Sewage,
    Garbage,
    Cemetery,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Stats {
    #[serde(default)]
    pub residents: u32,
    #[serde(default)]
    pub jobs: u32,
    pub power_mw: f32,
    pub water_m3_day: f32,
    pub build_cost: i64,
    #[serde(default)]
    pub land_value_effect: f32,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BuildingSpec {
    pub massing: Vec<Tier>,
    #[serde(default)]
    pub crown: Option<String>,
    pub facade: Facade,
}

/// One extruded block of the building massing.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Tier {
    /// Lot-local rectangle `(min_x, min_y, max_x, max_y)` in meters.
    pub rect: (f32, f32, f32, f32),
    pub base_z: f32,
    pub height: f32,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Facade {
    pub style: String,
    pub materials: Vec<String>,
    pub floor_height: f32,
    pub bay_width: f32,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct GroundSpec {
    #[serde(default)]
    pub parking: Vec<ParkingSpot>,
    #[serde(default)]
    pub driveways: Vec<Driveway>,
    #[serde(default)]
    pub entrances: Vec<Entrance>,
    /// Walkable polygons (counter-clockwise, lot-local meters).
    #[serde(default)]
    pub walkable: Vec<Vec<(f32, f32)>>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SpotKind {
    Car,
    Accessible,
    Ev,
    Loading,
    Taxi,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ParkingSpot {
    pub pos: (f32, f32, f32),
    /// Heading in degrees, counter-clockwise from east.
    pub heading: f32,
    pub kind: SpotKind,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Driveway {
    pub side: Side,
    /// Offset along the side, meters from its start (west or south end).
    pub offset: f32,
    pub entry: bool,
    pub exit: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum EntranceKind {
    Pedestrian,
    Vehicle,
    Loading,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Entrance {
    pub pos: (f32, f32, f32),
    pub kind: EntranceKind,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AnimatedElement {
    pub id: String,
    pub kind: String,
    pub states: Vec<String>,
    /// Event that triggers a state change, e.g. "vehicle_enter".
    pub trigger: String,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum OccupancyProfile {
    Residential,
    Office,
    Retail,
    Industrial,
    AlwaysOn,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LightingSpec {
    pub occupancy: OccupancyProfile,
    /// Number of windows with IDs in the baked window layer.
    pub window_count: u32,
    #[serde(default)]
    pub emissive_signs: Vec<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Upgrade {
    pub tier: u8,
    pub name: String,
    pub cost: i64,
    pub stats_delta: Stats,
}

#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum LotError {
    #[error("parse error: {0}")]
    Parse(String),
    #[error("{0}")]
    Invalid(String),
}

impl LotSpec {
    pub fn from_ron(s: &str) -> Result<Self, LotError> {
        ron::from_str(s).map_err(|e| LotError::Parse(e.to_string()))
    }

    /// Lot size in meters.
    pub fn size_m(&self, cell: f32) -> (f32, f32) {
        (self.footprint.cells.0 as f32 * cell, self.footprint.cells.1 as f32 * cell)
    }

    /// Structural validation of annotations against the footprint.
    pub fn validate(&self, cell: f32) -> Result<(), LotError> {
        let (w, h) = self.size_m(cell);
        let inside = |x: f32, y: f32| (0.0..=w).contains(&x) && (0.0..=h).contains(&y);
        let bad = |m: String| Err(LotError::Invalid(format!("{}: {m}", self.id)));
        if self.footprint.cells.0 == 0 || self.footprint.cells.1 == 0 {
            return bad("empty footprint".into());
        }
        if self.footprint.frontage.is_empty() {
            return bad("lot needs at least one frontage side".into());
        }
        for (i, t) in self.building.massing.iter().enumerate() {
            let (x0, y0, x1, y1) = t.rect;
            if !(inside(x0, y0) && inside(x1, y1)) || x0 >= x1 || y0 >= y1 || t.height <= 0.0 {
                return bad(format!("massing tier {i} is outside the lot or degenerate"));
            }
        }
        for (i, p) in self.ground.parking.iter().enumerate() {
            if !inside(p.pos.0, p.pos.1) {
                return bad(format!("parking spot {i} is outside the lot"));
            }
        }
        for (i, d) in self.ground.driveways.iter().enumerate() {
            if !self.footprint.frontage.contains(&d.side) {
                return bad(format!("driveway {i} is not on a frontage side"));
            }
            let side_len = match d.side {
                Side::North | Side::South => w,
                Side::East | Side::West => h,
            };
            if !(0.0..=side_len).contains(&d.offset) || !(d.entry || d.exit) {
                return bad(format!("driveway {i} has a bad offset or is neither entry nor exit"));
            }
        }
        if !self.ground.parking.is_empty() && self.ground.driveways.is_empty() {
            return bad("parking without a driveway".into());
        }
        for (i, e) in self.ground.entrances.iter().enumerate() {
            if !inside(e.pos.0, e.pos.1) {
                return bad(format!("entrance {i} is outside the lot"));
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const EXAMPLE: &str = include_str!("../../../assets/lots/meridian_tower.ron");

    #[test]
    fn example_lot_parses_and_validates() {
        let lot = LotSpec::from_ron(EXAMPLE).expect("parse");
        lot.validate(16.0).expect("valid");
        assert_eq!(lot.footprint.cells, (3, 3));
        assert!(lot.ground.parking.len() >= 10);
    }

    #[test]
    fn validation_catches_bad_parking() {
        let mut lot = LotSpec::from_ron(EXAMPLE).unwrap();
        lot.ground.parking[0].pos = (500.0, 0.0, 0.0);
        assert!(lot.validate(16.0).is_err());
    }
}
