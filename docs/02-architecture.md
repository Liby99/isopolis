# 02 — Architecture

## Stack

| Layer | Choice | Why |
|---|---|---|
| Language | Rust | Performance, safety, good GPU ecosystem |
| Engine | Bevy (ECS, render graph, assets, hot reload) | Velocity; we add custom render passes and compute where needed |
| GPU API | wgpu → Metal | Portable, first-class Metal backend |
| Data formats | RON / JSON (serde), glTF, KTX2 textures (BC-compressed) | Human-editable, mod-friendly |
| Mod logic | WASM (wasmtime) | Sandboxed, any source language |
| AI integration | MCP server (`rmcp`), Claude API for the in-game assistant | Same tool surface for internal and external agents |

## Crate layout (`core/`)

```
core/
  crates/
    isopolis-geom      grid cells, 8 directions, deterministic RNG, stable hashing
    isopolis-network   road graph on the grid, octilinear placement, derived lane graph, routing
    isopolis-traffic   vehicles, IDM car-following, intersection reservation
    isopolis-sim       World: terrain, zoning, buildings, network, traffic; commands, plans, previews, undo
    isopolis-assets    lot spec and asset package formats
  prototype/           Bevy app driving the sim (current playable prototype)
  assets/              sample data (lot specs, …)
```

Planned crates: `isopolis-render` (custom passes: sprite G-buffer, shadow proxies, DoF), `isopolis-mcp` (MCP server), `isopolis-gen` (AI pipeline orchestration), `isopolis-mod` (mod loading, WASM host), `isopolis-app` (final game shell).

**Rule:** the simulation crates do not depend on Bevy. They are plain Rust, headless, testable, and usable from the MCP server, CLI tools and the render app alike.

## The command layer

Every state change is a `Command` (serde-serializable, validated, undoable):

```
BuildRoad { from, to, kind }      Bulldoze { min, max }
Zone { min, max, zone }           Terraform { center, radius, delta }
PlaceLot { … }   SetBudget { … }   UpgradeBuilding { … }   …
```

- `World::apply(cmd) -> Result<Outcome, CommandError>` — validates first, then mutates.
- **Plan** = ordered list of commands applied as one transaction (all or nothing).
- **Preview** = clone the world, apply the plan, run N ticks, return a report (cost, traffic, coverage, demand). The AI and the UI's "ghost overlay" both use this.
- **Undo** = history of pre-command snapshots of persistent state (later: per-command inverse deltas).

UI tools, scripts, mods and AI all go through this layer. Nothing else mutates the world.

## Determinism

The simulation is deterministic: same initial state + same command stream ⇒ same state, bit for bit, on the same build and platform.

- Fixed timestep (`DT = 0.1 s` sim time per tick).
- Own PRNG (SplitMix64) and stable hashing (FNV-1a); no `HashMap` iteration in simulation logic (use `BTreeMap`/`Vec`).
- Parallel phases compute from the previous state and write disjoint outputs; ordering-sensitive steps run in id order.
- A state hash (`World::state_hash`) is checked in tests.

This is what makes preview, replay, save reproducibility and AI plan evaluation possible.

## State: persistent vs. derived

| Persistent (saved) | Derived (rebuilt) |
|---|---|
| Terrain heights, water | Terrain meshes, GPU height textures |
| Road graph edges + kinds | Lane graph, intersection conflict sets, road meshes |
| Zones, buildings, lots | Coverage fields, land value |
| Vehicles, people, economy | Spatial indexes, render instances |

Derived state is rebuilt incrementally on change (dirty regions/chunks).

## CPU / GPU split

| Work | Where |
|---|---|
| Field diffusion: pollution, land value, crime, service & utility coverage, snow | GPU compute |
| Terrain editing, erosion, water | GPU compute |
| Network connectivity (power, water, sewage graphs) | CPU |
| Zoning, demand, economy, growth rules | CPU (data-driven) |
| Path finding (hierarchical, cached, congestion-aware) | CPU, multithreaded |
| Vehicle movement on lanes | CPU first; GPU later if profiling says so |
| Rendering | GPU (instancing, culling, LOD) |

Apple Silicon's unified memory makes CPU↔GPU exchange of fields cheap, so a hybrid is not a penalty.

## Scale targets

- Map: up to 2048² cells (≈32 km) per tile, chunked in 64² cell chunks.
- Vehicles: 100k–200k simulated, microscopic near camera, mesoscopic far away.
- 60 fps on M-series at 1440p with the full sprite G-buffer pipeline.

## Modding

- A mod is a folder: `mod.ron` manifest + data (zones, networks, district styles) + asset packages + optional WASM module.
- The base game content is itself a mod.
- WASM mods get a host API mirroring the command/query layer (no direct memory access to the world).
