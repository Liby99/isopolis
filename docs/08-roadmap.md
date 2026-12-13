# 08 — Roadmap

## Phase 0 — Prototype foundations ✅ (this commit)
- Cargo workspace with engine-agnostic sim crates and a Bevy prototype.
- Grid, terrain heightmap, 8-direction road graph, octilinear placement, derived lane graph with Bezier connectors.
- IDM traffic with intersection reservation, A* routing, home → job trips.
- Zoning (R/C/I/O) with simple growth into placeholder buildings.
- Command layer with validation, plans, previews (world fork), undo, and a deterministic state hash.
- Lot spec format with an example.
- Prototype: isometric camera (4 angles, zoom), terrain/road/vehicle/building rendering, day/night, tools (road, zone, bulldoze, terraform).

## Phase 1 — Technical spike (de-risk)
- **First: the ground-level road system** per [09 — Road system](09-road-system.md) (geometry → lanes & rules → zones & props).
  - Milestone 1 (geometry) — done: half-cell lattice and segment model, road catalog
    (`core/assets/roads/base_game.ron`), drag planner (straight, 45° bend, smooth curve, no zig-zags),
    footprints, cross-section meshes, junction shapes, elevation profiles and terrain grading.
  - Milestone 2 (lanes and rules) — done: car, bike, tram and pedestrian lanes plus parking spots from
    cross-sections; lane arrows and junction control derived from geometry, with overrides (control,
    crosswalks, arrows, priority road, turn restrictions); stop, yield, all-way stop and fixed-time
    signals in the traffic sim; lane changes; vehicles kept across road edits.
    Still open: simulating bikes, trams and pedestrians, pedestrian conflicts at crosswalks.
  - Milestone 3 (zones and props) — done: zone contents with fallbacks and per-segment overrides; prop
    catalog with procedural placement (lamps, trees, shrubs, bollards, signs, signals) and manual
    placement/removal; same-width upgrades keep the overrides that still fit and report the rest;
    commands and prototype tools for speed limits, lane restrictions, zone contents, priority roads and
    turn bans. Not planned for now: widening roads from 1 to 2 cells.
- **MCP server** over the command/plan layer; `render_view` via offscreen rendering.
- Lit sprite pipeline: bake a test building (procedural massing) into G-buffer layers; deferred lighting of sprites with 3D geometry; window lighting from occupancy.
- Shadow proxies; depth of field.
- Traffic at scale — done:
  - Edits rebuild only the touched segments and junctions; the result is checked against a full rebuild in tests.
  - Routing is two-level: a coarse search over (segment, direction) nodes with turn penalties picks a corridor, then lane-level A* runs inside it.
  - Stress benchmarks are `cargo run --release -p isopolis-traffic --example stress -- <lines> <vehicles> <seconds>` and `-p isopolis-sim --example edit_bench`.
  - The prototype's stress mode is `ISOPOLIS_STRESS=<lines>,<vehicles>`.
  - Results:
    - 50k vehicles step in about 4 ms (40×40 grid) or 5–6 ms (80×80) per 0.1 s tick, and a trip spawns in 0.06–0.25 ms.
    - An edit with 30k vehicles on the map takes 35–60 ms.
    - The prototype renders 30k vehicles at 60 fps.
  - Still open:
    - Routing ignores congestion, so dense random trips pile onto boulevards and spill back into gridlock. The gridlock breaker then removes those vehicles.
    - Congestion-aware routing and hierarchical routing are needed past about 15 vehicles per lane-km.
- Later in the phase: elevated & underground levels, bridges, tunnels.
- Chunked terrain + GPU height texture + terraform compute.
- Save/load (persistent state; derived state rebuilt).

## Phase 2 — First playable
- Demand/economy model, budgets, taxes.
- Utilities: power and water graphs; sewage, garbage.
- Services with GPU coverage fields.
- Lots with procedural ground (parking spots, driveways) and parked cars.
- Pedestrians on walkable areas.
- UI for tools, overlays, data views.

## Phase 3 — Breadth
- Transit (bus, taxi, trolley, subway, rail), ports and boats, airports.
- Specialized industry and resources; rural zoning.
- Seasons (snow field, foliage), weather.
- Upgrades / customization tiers.
- Mesoscopic traffic LOD, hierarchical routing.

## Phase 4 — AI content & mods
- `isopolis-gen`: lot generation pipeline (spec → ground → massing/facades → image-to-3D details → bake → validate → package).
- District planner (LLM program → generators → preview → approval).
- In-game assistant panel.
- Mod loader, WASM host API, hot reload, asset pack tooling.

## Phase 5 — Region & polish
- Regions of linked maps, neighbour trade.
- Voxel lighting, performance at 2048² maps.
- Audio, onboarding, balance.
