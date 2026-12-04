# 03 — Simulation

## Grid & terrain
- Cell = 16 m × 16 m. Cell `(x, y)`, `x` east, `y` north; world meters `z` up.
- Terrain heights stored at cell **corners**: `(w+1) × (h+1)` `f32`. Sea level = 0 m.
- Terraforming brushes are commands; on GPU they become compute passes over a height texture.
- Slope rules: roads and lots need limited slope; building on a lot flattens it (foundation).
- Resource fields (fertility, ore, stone, timber, oil) are per-cell layers used by specialized industry.

## Transport networks

### Grid graph
- Networks live on the grid. A road is a set of undirected **unit edges** between a cell and one of its 8 neighbours.
- Placing a road from A to B produces an **octilinear path**: diagonal run, then straight run (or the reverse).
- Two diagonals may not cross without a junction (an X between four cells is rejected).
- Each edge has a kind (street, road, avenue, one-way, highway, rail, …) and a **level** (ground, elevated, underground), so crossings on different levels don't connect.

### Derived lane graph
- **Junction nodes** are cells where degree ≠ 2, or where the path bends.
- **Segments** are straight chains of edges between junctions.
- Each segment gets lanes per direction (right-hand traffic by default), offset from the centerline.
- At each junction, **connector lanes** link every incoming lane to every allowed outgoing lane, as Bezier curves, trimmed to the junction radius. U-turns only at dead ends.
- Each pair of connectors at a junction that intersect or merge are recorded as **conflicting**.
- Road cells map to `(lane, s)` positions, so lots can attach driveways.

### Routing
- A* over the lane graph (cost = travel time; later: live congestion).
- Later: hierarchical routing (contraction hierarchies over the junction graph), cached routes per OD pair, periodic re-costing.
- Multimodal graph: walking edges, transit lines with stop transfers, parking transitions.

## Traffic
- Vehicle = `(lane, s, v, route)`. Car-following uses the **Intelligent Driver Model** (IDM): acceleration from desired speed, gap to leader and closing speed.
- The leader is looked up along the route across lane boundaries.
- **Intersection reservation:** a vehicle may enter a connector only if no conflicting connector is occupied and the exit lane has room ("don't block the box"). Otherwise it stops at the stop line.
- Later: signals (phased per junction), lane changes on multi-lane segments, merges on highways, priority rules, LOD to mesoscopic queues away from the camera.
- **Trips:** residents generate home → work / shop / school trips; businesses generate freight. Prototype: vehicles spawn at residential buildings, drive to job buildings, despawn.

## Utilities
- Power, water and sewage are graphs (plants → lines/pipes → buildings), solved by connectivity + capacity each simulation month.
- Garbage and deaths are flows to landfills / incinerators / recycling and cemeteries, with service vehicles as traffic agents.

## Zoning & growth
- Zones per cell: Residential, Commercial, Office, Industrial (+ density) and specialized Farm, Ranch, Forestry, Quarry, Steel, Chemical; rural variants.
- Growth happens when a zoned cell has road access, utilities, and demand. A grown building is placed on a lot (single- or multi-cell) chosen from the asset catalog by zone, density, style, and season/era.
- Demand model: population ↔ jobs ↔ commerce, external trade, taxes; desirability fields (land value, pollution, crime, services, traffic noise).

## Services
- Fire, police (+ jail capacity), health, education, parks, sports.
- Coverage = travel-time-limited diffusion on the road network (GPU), modulated by capacity and budget.

## Time & seasons
- Sim tick = 0.1 s. A simulated day is compressed (configurable). Months drive the economy; seasons drive snow, foliage, heating/cooling demand, tourism.

## Determinism
See [02 — Architecture](02-architecture.md#determinism).
