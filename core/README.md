# Isopolis core

Rust workspace. The simulation crates are headless and engine-agnostic; the prototype renders them with Bevy.

| Crate | Purpose |
|---|---|
| `crates/isopolis-geom` | Grid cells, 8 directions, deterministic RNG, stable hashing, noise |
| `crates/isopolis-network` | Road graph on the grid, octilinear placement, derived lane graph with Bezier connectors and conflict sets, A* routing |
| `crates/isopolis-traffic` | Vehicles, IDM car-following, junction reservations ("don't block the box") |
| `crates/isopolis-sim` | `World`: terrain, zoning, growth, trips. Command layer with atomic plans, forked previews, undo and a deterministic state hash |
| `crates/isopolis-assets` | Lot spec format and validator (example in `assets/lots/`) |
| `prototype` | Bevy app: isometric camera, terrain/roads/buildings/vehicles, day/night, tools |

## Run

```bash
cargo run --release -p isopolis-prototype
cargo test --workspace
```

`ISOPOLIS_SHOTS=<dir> cargo run -p isopolis-prototype` runs a scripted camera tour, saves screenshots, and exits (used for automated visual checks).

## Prototype controls

| Key | Action |
|---|---|
| `1` | Road 1 cell wide (drag); press again to cycle presets (dirt, country, street, one-way, …) |
| `2` | Road 2 cells wide (drag); press again to cycle presets (boulevards, 6-lane avenue, wide one-ways, …) |
| `C` / `V` | Toggle smooth curves (otherwise 45° bends) / cycle curve radius |
| `3` `4` `5` `6` | Zone residential / commercial / office / industrial (drag) |
| `7` / `8` | De-zone / bulldoze (drag) |
| `9` / `0` | Raise / lower terrain (hold) |
| `J` | Junction rules: click cycles control (default → uncontrolled → yield → stop → all-way stop → signals), `Shift`+click cycles the arrows of the lane under the cursor, `Alt`+click toggles the crosswalk, `Cmd`+click cycles the leg's priority-road setting, `T` cycles turn bans on the leg, `Backspace` resets |
| `K` | Road settings: click cycles the speed limit, `Shift`+click cycles the lane restriction (bus only, no trucks) of the lane under the cursor, `Alt`+click cycles the contents of the zone under the cursor (sidewalk, trees, verge, median type, …), `Backspace` resets |
| `P` | Props (press again to cycle): click places, `R` rotates, `Backspace` removes props near the cursor (generated ones stay hidden) |
| `Esc` | Inspect tool (click a cell) |
| `Q` / `E` | Rotate between the four view angles |
| `WASD`, arrows, right-drag | Pan |
| Scroll, `+` / `-` | Zoom |
| `Space`, `[` / `]` | Pause, simulation speed |
| `Cmd/Ctrl+Z` | Undo |
| `H` | Help |

## Known prototype limits

- Routing ignores congestion: at high densities queues spill back into gridlock, and vehicles waiting over 90 s are removed.
- Stress mode: `ISOPOLIS_STRESS=40,30000 cargo run --release -p isopolis-prototype` starts a 40×40 grid city with 30k random trips.
- Buildings are placeholder boxes; lit sprites, lots and parking come in Phase 1–2 (see `docs/08-roadmap.md`).
- Only cars are simulated; bike, tram and pedestrian lanes exist in the lane graph but nobody uses them yet.
- Props are built from simple shapes; real models come with the art pipeline.
- Bus-only and no-truck lanes are stored and shown in the lane graph, but there are no buses yet.
