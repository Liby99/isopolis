//! Ground-level road network (see `docs/09-road-system.md`).
//!
//! * [`RoadCatalog`] — road bases (geometry) and presets (zone contents).
//! * [`RoadNetwork`] — persistent nodes on the half-cell lattice and segments.
//! * [`plan_drag`] — turn a drag gesture into straight / bend / curve pieces.
//! * [`NetworkGeometry`] — derived trims, junction shapes, footprints, meshes, grading.
//! * [`LaneGraph`] — derived lanes and junction connectors for traffic.
//! * [`route`] — A* routing over the lane graph.

pub mod catalog;
pub mod geometry;
pub mod lanes;
pub mod lattice;
pub mod network;
pub mod planner;
pub mod props;
mod routing;
pub mod rules;

pub use catalog::{PresetId, RoadCatalog};
pub use geometry::{NetworkGeometry, RoadMaterial, RoadMesh};
pub use lanes::{Junction, JunctionLeg, Lane, LaneGraph, LaneId, LaneKey, LaneKind, LaneMode, ParkingSpot, Polyline};
pub use lattice::HalfPos;
pub use network::{NodeId, Piece, RoadNetwork, SegmentId, Shape};
pub use planner::{DragInput, plan_drag};
pub use props::{ManualProp, PropInstance, build_props};
pub use routing::{EXPANDED as ROUTE_EXPANSIONS, LANE_CHANGE_COST, RoadGraph, route, route_with};
pub use rules::{Arrows, JunctionControl, LegControl, Light, TrafficRules};

use isopolis_geom::Cell;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, thiserror::Error)]
pub enum NetworkError {
    #[error("road is too short")]
    ZeroLength,
    #[error("road must follow one of the 8 directions")]
    NotAligned,
    #[error("diagonals of different widths can't cross here (off the lattice)")]
    OffLatticeCrossing,
    #[error("overlaps another road near {0:?}")]
    Overlap(Cell),
    #[error("junctions are too close together near {0:?}")]
    JunctionTooClose(Cell),
    #[error("diagonal and curved roads must be level, but this one would meet roads at different heights")]
    NotLevel,
    #[error("unknown road preset {0}")]
    UnknownPreset(String),
}
