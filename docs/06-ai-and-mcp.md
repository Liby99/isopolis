# 06 — AI & MCP

## Principles
- AI uses the **same command/query/plan layer** as the player ([02](02-architecture.md#the-command-layer)).
- AI never mutates the city directly; it submits **plans** that the player reviews as ghost overlays, with a preview report, and accepts, edits or rejects.
- AI outputs that become content (buildings, district styles) are stored as assets, so saves stay deterministic.

## MCP server
An in-process MCP server (`rmcp`), crate `isopolis-mcp` (planned). Tool groups:

| Group | Tools (examples) |
|---|---|
| Query | `get_city_summary`, `query_cells(rect, layers)`, `get_demand`, `get_traffic(rect)`, `get_budget` |
| Command | `build_road`, `zone`, `bulldoze`, `terraform`, `place_lot`, `set_budget` |
| Plan | `create_plan`, `add_to_plan`, `preview_plan(ticks)`, `submit_plan` (awaits player approval) |
| Vision | `render_view(rect, angle, zoom, layers)` → image, for vision models to inspect results |
| Generation | `generate_lot(lot, notes, reference_images)`, `generate_district(rect, brief)`, `job_status` |

The in-game assistant panel uses the Claude API with exactly these tools. External agents (Claude Code, Claude Desktop) use them through MCP. During development, the MCP server lets agents drive the game for testing.

## Lot generation pipeline (in-house)
The player selects a lot, writes notes and attaches reference images. The job runs in the background; a placeholder massing block appears immediately.

1. **Context.** Collect the footprint, frontage, zone, neighbours, district style, height limits and the [style guide](07-art-style.md).
2. **Spec.** An LLM writes a `LotSpec` (structured output) from the notes, references and context. The game validates it.
3. **Ground.** Code generates parking, driveways, paths and landscaping, so annotations are correct by construction.
4. **Building.**
   - A parametric tower/building generator builds the massing; the window grid is known, so the window ID layer is exact.
   - AI facade textures follow that window grid.
   - Image-to-3D handles unique features (crowns, sculptural bases).
   - For fully freeform meshes, windows are detected by segmentation and flagged for review.
5. **Bake.** Render 4 angles × zoom levels × all G-buffer layers, plus the shadow proxy, optional voxels, and snow/night variants.
6. **Validate & iterate.** Automated checks ([05](05-assets-and-lots.md#annotation-guarantees-validator)), then an in-place preview. Feedback ("make the crown taller") re-runs only the affected stages.
7. **Package.** Write a content-addressed asset package with provenance (prompts, model versions, references).

**Model backends are pluggable.** LLMs and image models can run locally on Apple Silicon (MLX / Core ML). Most image-to-3D models need NVIDIA GPUs, so that stage likely runs on a remote GPU worker or an API. The orchestrator (`isopolis-gen`, planned) treats every stage as a job with typed inputs and outputs.

## District planner
"Make this a rural residential area":

1. **LLM decides** a district program: density, road style (winding collectors, cul-de-sacs, grid), lot sizes, use mix, needed services.
2. **Generators execute:**
   - a road-network generator (octilinear, terrain-aware);
   - a zoning painter;
   - a service placement optimizer using coverage fields;
   - lot generation for landmarks.
3. **The simulator verifies:** preview N ticks → traffic, coverage, cost, demand fit → the LLM iterates.
4. **The player approves** the final plan.

District styles ("rural residential", "downtown grid", "industrial park") are data, so mods can add more. Whether the AI plans *well* is a quality problem we iterate on. The architecture supports it from day one.
