//! The command layer: every state change goes through a [`Command`].

use crate::zoning::Zone;
use glam::Vec2;
use isopolis_geom::{Cell, CellRect, Dir8};
use isopolis_network::rules::LaneRestriction;
use isopolis_network::{Arrows, HalfPos, JunctionControl, NetworkError, Piece};
use serde::{Deserialize, Serialize};

/// A typed, validated, serializable player/AI action.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Command {
    /// Build (or upgrade in place) a road by dragging from `from` to `to` on the
    /// half-cell lattice. `preset` names a road preset from the catalog
    /// (e.g. `"street"`, `"boulevard"`). With `curve: Some(size)` the two runs
    /// are joined by a smooth curve (size class 0–4) instead of a 45° bend.
    BuildRoad { from: HalfPos, to: HalfPos, preset: String, curve: Option<u8> },
    /// Remove roads, buildings and zoning in a rectangle.
    Bulldoze { rect: CellRect },
    /// Zone a rectangle (road cells are skipped). `Zone::None` de-zones.
    Zone { rect: CellRect, zone: Zone },
    /// Raise (`delta > 0`) or lower terrain around `center`; `radius` in cells.
    Terraform { center: Cell, radius: f32, delta: f32 },
    /// Traffic configuration of the junction at `node`. `None` restores the default.
    SetJunctionControl { node: HalfPos, control: Option<JunctionControl> },
    /// Crosswalk on the junction leg leaving `node` in direction `leg`.
    SetCrosswalk { node: HalfPos, leg: Dir8, on: Option<bool> },
    /// Arrows of one arriving lane (`lane` counts from the curb) on a junction leg.
    SetLaneArrows { node: HalfPos, leg: Dir8, lane: u8, arrows: Option<Arrows> },
    /// Whether a leg belongs to the priority road (for yield and stop control).
    SetLegPriority { node: HalfPos, leg: Dir8, priority: Option<bool> },
    /// Movements banned from a leg (turn restrictions); 0 clears them.
    SetTurnRestrictions { node: HalfPos, leg: Dir8, banned: Arrows },
    /// Speed limit of the road between the adjacent nodes `from` and `to`. `None` restores the default.
    SetSpeedLimit { from: HalfPos, to: HalfPos, kmh: Option<u16> },
    /// Restriction of one lane of the road between `from` and `to`. `lane` counts from
    /// the curb among the lanes travelling `from → to`.
    SetLaneRestriction { from: HalfPos, to: HalfPos, lane: u8, restriction: LaneRestriction },
    /// Contents of one zone (sidewalk, verge, median…) of the road between `from` and `to`.
    /// `zone` counts the preset's zones left → right looking from `from` to `to`;
    /// `fill` is a catalog fill id, `None` restores the preset's own.
    SetZoneContents { from: HalfPos, to: HalfPos, zone: u8, fill: Option<String> },
    /// Place a catalog prop at a ground position (sim metres), facing `heading` (radians from +x).
    PlaceProp { prop: String, pos: Vec2, heading: f32 },
    /// Remove props within `radius` m of `center`: placed props are deleted, generated
    /// ones are hidden (and stay hidden when the road regenerates them).
    RemoveProps { center: Vec2, radius: f32 },
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, thiserror::Error)]
pub enum CommandError {
    #[error(transparent)]
    Network(#[from] NetworkError),
    #[error("cell {0:?} is outside the map")]
    OutOfBounds(Cell),
    #[error("cell {0:?} is under water")]
    Underwater(Cell),
    #[error("terrain too steep at {0:?}")]
    TooSteep(Cell),
    #[error("diagonal and curved roads need level ground (too much cut or fill near {0:?})")]
    NeedsLevelGround(Cell),
    #[error("not enough funds: need {need}, have {have}")]
    InsufficientFunds { need: i64, have: i64 },
    #[error("nothing to do")]
    NoEffect,
    #[error("invalid parameter: {0}")]
    Invalid(String),
}

/// What a successfully applied command did.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Outcome {
    pub cost: i64,
    pub cells_changed: u32,
    /// Things the player should know (e.g. overrides an upgrade had to drop).
    #[serde(default)]
    pub notices: Vec<String>,
}

/// Report from previewing a plan on a forked world.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PreviewReport {
    pub cost: i64,
    pub ticks: u64,
    pub funds_after: i64,
    pub population_before: u32,
    pub population_after: u32,
    pub jobs_before: u32,
    pub jobs_after: u32,
    pub vehicles_after: u32,
    pub trips_completed: u64,
    pub trips_stuck: u64,
}

/// Result of planning a road drag without applying it (tool previews, AI dry-runs).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RoadPlan {
    pub pieces: Vec<Piece>,
    /// Cells the new or upgraded road would claim.
    pub cells: Vec<Cell>,
    pub cost: i64,
    /// Why the road can't be built, if it can't.
    pub error: Option<CommandError>,
}
