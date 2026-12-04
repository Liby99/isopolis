//! Isopolis simulation core: a headless, deterministic, engine-agnostic world.
//!
//! All state changes go through [`Command`]s ([`World::apply`],
//! [`World::apply_plan`], [`World::preview`]), the same layer that UI tools,
//! mods and AI agents (via MCP) use.

pub mod command;
pub mod terrain;
pub mod world;
pub mod zoning;

pub use command::{Command, CommandError, Outcome, PreviewReport, RoadPlan};
pub use isopolis_geom as geom;
pub use isopolis_network as network;
pub use isopolis_traffic as traffic;
pub use terrain::{SEA_LEVEL, Terrain};
pub use world::{DAY_SECONDS, DT, Revisions, World, WorldConfig};
pub use zoning::{Building, Zone};
