# Isopolis — Design Documents

*Isopolis* is the codename for a grid-based, 2.5D city-building game for macOS, written in Rust, with GPU-accelerated simulation and rendering, first-class modding, and AI-driven asset creation and city planning.

| Doc | Contents |
|---|---|
| [01 — Vision & scope](01-vision-and-scope.md) | What we are building, feature scope, non-goals |
| [02 — Architecture](02-architecture.md) | Crates, command/plan layer, determinism, CPU/GPU split, mods |
| [03 — Simulation](03-simulation.md) | Grid, terrain, transport networks, traffic, utilities, zoning, services, seasons |
| [04 — Rendering](04-rendering.md) | 2.5D pipeline, G-buffer sprites, shadows, voxels, depth of field, camera |
| [05 — Assets & lots](05-assets-and-lots.md) | Lot spec, asset packages, annotations (parking, windows, walkways) |
| [06 — AI & MCP](06-ai-and-mcp.md) | MCP server, in-game assistant, lot generation pipeline, district planner |
| [07 — Art style](07-art-style.md) | Style guide all generated and hand-made assets follow |
| [08 — Roadmap](08-roadmap.md) | Phases, milestones, current status |
| [09 — Road system](09-road-system.md) | Ground-level roads: lattice, footprints, bases/presets, junctions, lanes, TM:PE-style configuration, props |

Source code lives in [`../core`](../core).
