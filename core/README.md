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
| `1` / `2` | Street / avenue tool (drag) |
| `3` `4` `5` `6` | Zone residential / commercial / office / industrial (drag) |
| `7` / `8` | De-zone / bulldoze (drag) |
| `9` / `0` | Raise / lower terrain (hold) |
| `Esc` | Inspect tool (click a cell) |
| `Q` / `E` | Rotate between the four view angles |
| `WASD`, arrows, right-drag | Pan |
| Scroll, `+` / `-` | Zoom |
| `Space`, `[` / `]` | Pause, simulation speed |
| `Cmd/Ctrl+Z` | Undo |
| `H` | Help |

## Known prototype limits

- Any road edit clears all vehicles: the lane graph is rebuilt and lane ids change.
- Buildings are placeholder boxes; lit sprites, lots and parking come in Phase 1–2 (see `docs/08-roadmap.md`).
- One lane per direction is used for routing on avenues (no lane changes yet); no signals.
