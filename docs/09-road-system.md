# 09 — Road System (ground level)

Status: **spec, agreed**. Scope: ground-level roads only. Bridges, elevated roads, tunnels and rail come later, but the data model reserves room for them so they can be added without rework.

## 1. Principles

1. **Three separate layers.**

   | Layer | Owns | Changes when |
   |---|---|---|
   | **Network geometry** | Nodes, segments, footprints, cross-section geometry, junction shapes, lane geometry | The player draws, bulldozes or upgrades roads |
   | **Traffic configuration** | Lane arrows, turn restrictions, junction control (none / yield / stop / signals + programs), crosswalks on/off, speed limits, lane vehicle restrictions, zone contents | The player (or AI) edits rules, similar in spirit to TM:PE |
   | **Props** | Lamps, trees, planters, bollards, benches, signs, paint | Generated from configuration and zone contents, or placed manually |

   The traffic simulation reads lane geometry and configuration. It never reads props.
2. **Everything is data.** Road bases, presets, zone contents and props are RON files, namespaced by mod.
3. **No staircase roads.** Diagonals occupy a staircase of cells, but the road itself is always a true 45° line. A zig-zag path is never a valid road; the drawing tool snaps input to straight, diagonal or curve pieces.
4. **Reserved for later:** every segment carries `level: Ground`; elevated and underground levels reuse the same model.

## 2. Grid, lattice and footprints

- Cell = 16 m. Positions on the road lattice are measured in **half cells** (`HalfPos { x: i32, y: i32 }`, 8 m units). Lattice points are cell centers, cell corners and cell edge midpoints.
- A road segment has a **footprint width** of 1 or 2 cells. Its centerline position depends on width and direction:

| Width | Straight centerline | Diagonal staircase | Diagonal centerline | Usable diagonal width |
|---|---|---|---|---|
| 1 (16 m) | Through cell **centers** | 2 cells | Through cell **edge midpoints** (`y − x = k + ½`) | **11.3 m** |
| 2 (32 m) | Along cell **boundaries** | 3 cells | Through cell **centers and corners** (`y − x = k`) | **22.6 m** |

  In general, an n-cell staircase fully contains a 45° strip `(n − 1) × 16/√2` m wide.
- **Consequence:** at a 45° change of direction, the centerline shifts by half a cell. Junction and curve geometry absorbs this shift.
- **Footprint:** the set of cells a segment claims, buildings excluded. Straight: a 1- or 2-cell-wide strip. Diagonal: the 2- or 3-cell staircase. Curves: rasterized from the swept cross-section (any cell with more than a small fraction covered).
- **Leftover triangles:** the triangles inside a diagonal staircase that the road doesn't cover belong to the road. They are filled by the edge zones (sidewalk corners, planting, lamps).

## 3. Segment shapes

Segments connect two lattice nodes. A segment is one of:

- **Straight:** orthogonal or 45° diagonal.
- **Curve:** a smooth, wide-radius turn between two of the 8 directions (45° or 90° of turning), chosen from **discrete size classes** so endpoints always land on the lattice and footprints are known ahead of time. Geometry = straight lead-in + circular arc + straight lead-out. The leads absorb the lattice rounding, since a circular arc alone can't end on lattice points. Straight runs are only ever in the 8 directions; a curve is an opt-in connector between two of them (the default drag makes a sharp 45° bend).
  - Size classes (initial): radius ≈ 3, 4, 6, 8, 12 cells for width 1; 4, 6, 8, 12 cells for width 2. Each base type defines its minimum class.
  - A curve has no junctions inside it. A junction leg must be straight for at least the junction's trim distance.

**Drawing tool:** the player drags; the tool proposes a chain of straight, diagonal and curve pieces between lattice nodes (with modifiers to prefer curves or sharp 45° bends) and previews the footprint. It never produces staircase zig-zags.

## 4. Road bases and presets

A **base** defines geometry and the carriageway. A **preset** is a base plus default zone contents and default configuration. The player picks presets; switching presets on the same base only changes configuration and zone contents.

### Cross-section model

Each base defines two cross-sections, **straight** and **diagonal**. Each is an ordered list of *slots* across the road, from left edge to right edge (looking along the segment direction):

```
Slot = Lane { dir: Forward | Backward, width, kind: General }
     | Zone { role: Edge | Median, width }      // content comes from configuration
     | Curb { height }
```

- **Zones** are where configurable things live: sidewalk, planting strip, bike lane, parking lane, tram tracks, raised median with lamps, garden median with trees, bricks. Some contents are **functional**: bike lane, parking lane and tram tracks create lanes or parking spots in the lane graph. Others are **decorative** and only produce props.
- Zone contents declare a minimum width. If a content doesn't fit a zone (typically on diagonals), the preset declares a fallback (narrower content, a different content, or none).
- Lane widths: 3.5 m nominal; diagonal cross-sections may go down to 2.75 m (lower speed limit).

### Width 1 bases (16 m straight / 11.3 m diagonal)

| Base | Lanes | Notes |
|---|---|---|
| `dirt_road` | 1+1 | Unpaved, no curbs |
| `country_road` | 1+1 | Shoulders, no sidewalks |
| `street` | 1+1 | Sidewalks (edge zones) |
| `one_way` | 2 one-way | Sidewalks |
| `avenue_narrow` | 2+2 | Straight: 3.5 m lanes, minimal edge zones. Diagonal: 2.8 m lanes, no edge zones |

### Width 2 bases (32 m straight / 22.6 m diagonal)

| Base | Lanes | Zones | Presets (default zone contents) |
|---|---|---|---|
| `avenue` | 2+2 | Edge, Median, Edge | **Boulevard** (raised median + lamps, planted sidewalks), **Garden boulevard** (garden median + trees), **Bike avenue** (bike lanes in edge zones), **Parking avenue** (parking lanes), **Trolley avenue** (tram tracks in the median), **Plain avenue** |
| `avenue_6` | 3+3 | Edge, Edge (no median, double yellow line) | **Six-lane avenue** (sidewalks plus anything else that fits in the edges) |
| `one_way_wide` | 4–6 one-way (variants) | Edge, Edge | **Wide one-way** (New York style) |

**Example budget, `avenue` straight (32 m):** 4 × 3.5 lanes = 14, median 4, edges 2 × 7 (sidewalk 3 + bike/parking/planting up to 4).
**`avenue` diagonal (22.6 m):** 4 × 3.0 lanes = 12, median 2, edges 2 × 4.3. Parking fits on one side only; garden medians become narrow planters.

## 5. Junctions

- A **junction** is a node where 3 or more segments meet, or where two segments of different bases or presets meet. A 2-segment change of direction is a curve or a 45° bend node.
- Legs arrive at multiples of 45°. Any mix of width 1 and width 2 legs is allowed.
- **Shape generation:**
  - Each leg's left and right curb lines are intersected with the neighboring leg's.
  - The corner is rounded with the base's curb radius (dirt roads have soft edges).
  - Each leg is trimmed back to just beyond the rounded corner. That trim distance places the stop line and crosswalk.
  - The paved area is a polygon; sidewalk corners are polygons.
  - Leftover staircase triangles at diagonal legs are filled.
- **Dead ends:** a two-way road keeps its width and ends in a rounded "pill" cap at the end node (corner radius = the smaller carriageway half-width, so a semicircle on symmetric roads), with its edge strip wrapping around; cars U-turn inside it. A one-way road simply stops with a flat end and no U-turn.
- **Junction footprint:** the cells covered by the paved and sidewalk polygons.
- **Validity rules:** minimum leg length (a straight section at least as long as the trim, plus room for a stop line), at most 8 legs, no two legs in the same direction.
- **Geometry vs configuration:** geometry always computes crosswalk and stop-line positions. Configuration decides whether they exist and which control (none / yield / stop / signals) applies.

## 6. Lanes (derived)

- Each lane slot becomes a directed lane: a polyline offset from the centerline along the straight, diagonal or curve geometry, with modes `Car`, `Bus` (restriction), `Bike`, `Tram`. Parking zones produce parking spots along the edge instead of lanes. Sidewalks produce pedestrian paths.
- **Junction connectors:** created from each incoming lane to each outgoing lane allowed by the **lane arrows** and **turn restrictions**. Defaults are derived from geometry (rightmost lane: right + straight, leftmost lane: left + straight, middle lanes: straight). Configuration overrides them per lane.
- Conflict sets are computed from connector geometry, as today. Signals and priority rules come from configuration.
- **Incremental rebuild:** editing a segment rebuilds only that segment, its two end junctions and their lanes. Vehicles are not cleared.
  - *Status:* implemented.
    - `NetworkGeometry::update` diffs the old and new networks. It recomputes changed segments, their end nodes, and nodes whose legs or configuration changed, and reports which other segments got new trims.
    - `LaneGraph::rebuild` copies the lanes of everything else in the same order a full build would. The result is identical to a full build, which tests check after every kind of edit and undo.
    - Lane ids are renumbered. Vehicles on reused lanes map over directly; the others are matched by their id-independent key and re-routed if their path changed.

**Implemented (milestone 2):**

- Modes: car lanes from lane slots; bike lanes from bike strips; two tram tracks from a tram strip; pedestrian paths (both directions) along edge sidewalks; parking spots every 6 m along parking strips. Car lanes of one direction know their left/right neighbours for lane changes.
- Connectors: car connectors follow the resolved arrows (straight lanes map index to index; right turns from the curb out; left turns and U-turns from the inside out). Bikes connect bike lane to bike lane, trams avoid sharp turns. Pedestrians walk around each corner and across legs that have a crosswalk.
- Default junction control (overridable):
  - 2 legs (bend, preset change): uncontrolled;
  - 3+ legs, at least three of them with 4+ lanes: signals (opposite legs share a phase; 18 s green, 3 s amber, 1.5 s all-red);
  - equal roads: a T stops its stem, a crossroads gets an all-way stop;
  - mixed roads: the busiest road has priority, the others stop.
- Traffic behaviour: priority legs go when the junction box is clear; yield legs need a 4.5 s gap in conflicting priority traffic; stop legs first come to a full stop; all-way stops go in stopping order; signals let one phase go, with left turns yielding to oncoming traffic and amber only for drivers too close to stop. Anti-deadlock rules:
  - The accepted gap shrinks with waiting time, down to 35% after 40 s.
  - Priority traffic standing at its line without a reservation doesn't block the gap.
  - Priority traffic holds back for a stop or yield vehicle that has waited over 60 s and has room to enter.
  - Left turners waiting at the line may still clear for up to 8 s after their light turns red, once oncoming traffic has cleared.

  Routes may step to a neighbouring lane; the vehicle moves over when the gap allows, or waits at the end of its lane.
- Markings follow the configuration: solid stop lines for stop and signals, yield teeth for yield, none for priority; lane arrows on multi-lane approaches and wherever arrows were changed.

## 7. Traffic configuration (TM:PE-style)

Stored per segment end, lane or junction as **overrides on top of defaults**. Without overrides, everything comes from the preset.

| Setting | Scope |
|---|---|
| Lane arrows (left / straight / right / U) | Lane at a junction |
| Turn restrictions (no left, no U-turn, …) | Junction leg |
| Junction control: none, yield, stop, all-way stop, signals | Junction (priority per leg) |
| Signal program (phases, timings) | Junction |
| Crosswalk on/off | Junction leg |
| Speed limit | Segment |
| Lane vehicle restrictions (bus-only, no trucks) | Lane |
| Zone contents (sidewalk, bike, parking, planting, median type, tram) | Segment zone |
| Parking allowed / time-of-day rules | Parking zone |

Editable today: everything above except signal timings and parking rules, which have data but no command yet.

Junction settings are keyed by node and the 8-direction of the leg, not by segment id, so they survive when a new road splits a leg. Segment settings are copied to both halves of a split. Settings of removed nodes and segments are dropped. Commands: `SetJunctionControl`, `SetCrosswalk`, `SetLaneArrows`, `SetLegPriority`, `SetTurnRestrictions` (free, undoable). Segment settings are addressed by the two end nodes, and the direction `from → to` gives lanes and zones their meaning: `SetSpeedLimit` (10–130 km/h), `SetLaneRestriction` (lane counted from the curb among those travelling `from → to`), and `SetZoneContents` (zone counted left → right looking from `from`; the fill must have the zone's role and fit its width).

## 8. Props

- **Prop** = mesh or sprite + placement rules: spacing, offset, which zone contents spawn it, and seasonal variants.
- Zone contents spawn props procedurally (lamps every N m on a raised median, trees in a garden median, bollards at crosswalks). Junction control spawns signals and stop signs.
- Players can also place, move and remove props by hand. Manual props are stored separately and survive regeneration.
- Props are purely visual and never affect traffic.

Implemented (milestone 3):

- The catalog lists **fills** (named zone contents with a role, edge or median, and strips), **props** (id, model, cosmetic variants, whether players may place them) and **prop rules**: `Along` places a prop every N m on a strip kind (inner edge, center or outer edge of the strip), and `CrosswalkEnds` puts bollards where a crosswalk meets a sidewalk. Strips can have a **fallback** strip used when the zone is too narrow (on diagonals), before optional strips are dropped.
- Generated props are derived with the geometry. Junction control adds stop signs, yield signs, and signal poles with a mast arm over the arriving lanes plus a far-side head.
- `PlaceProp` (placeable props only, $20) stores a manual prop. `RemoveProps` deletes manual props near a point and hides generated ones: their positions are stored, and generated props within 1 m of a hidden position stay hidden through regeneration. Bulldozing removes manual props in the area.

## 9. Upgrades in place

- **Same base:** switching presets or zone contents is a configuration change. No rebuild.
- **Same width, different base** (e.g. `street` → `one_way`): segment geometry is regenerated; nodes stay.
- **Width 1 → 2 (not planned for now):** the centerline moves by half a cell (cell centers → cell boundary; on diagonals, 2- → 3-cell staircase). The tool asks which side to widen toward, claims the cells on that side (demolishing what's there, with cost and preview), and moves the affected nodes. **Width 2 → 1** releases cells.
- Upgrades keep configuration overrides where they still apply (matching lanes) and drop the rest, with a notice. Implemented: after an upgrade, zone fills that no longer fit, restrictions of lanes that are gone and arrows of junction lanes that are gone are dropped, and each drop is reported in `Outcome::notices`. Speed limits always carry over.

## 10. Terrain

The terrain is a heightmap on cell corners, so each cell is drawn from its four corner heights. Roads follow rules that keep every cell under them a true plane, so the ground never pokes through a road or leaves it floating:

- **Only orthogonal roads climb.** A straight road along an axis may slope along its own direction, never across it (the ground's slope under it is parallel to the road). Each segment stores an elevation profile: the ground along it, smoothed, limited to the base's max grade.
- **Grade changes only on cell-corner lines.** Profile kinks fall on the lines between cells, never mid-cell. Next to a node at a cell center, the road stays level for half a cell.
- **Diagonal and curved roads are level.** They take the height of the road they start from, or the mean ground height. The tool cuts or fills up to 4 m to level the ground; beyond that it refuses ("needs level ground"). Every corner of every cell they touch is leveled.
- **Junctions are level pads.** Roads stay level for 24 m from a junction (extended to the next cell-corner line) before climbing. A new crossing a level road creates takes that road's height, and the crossed road is reshaped around it.
- **Grading:** corners under a road's full width (plus a 3 m shoulder) are set just below the road surface. Within 5 cells, surrounding ground is limited to a 1:1.7 embankment slope above or below the road, so cuts and fills never form walls.

## 11. Persistence (sketch)

```
RoadNetwork {
  nodes:    Vec<Node { pos: HalfPos, elevation_offset: f32 }>,
  segments: Vec<Segment {
      a, b: NodeId,
      shape: Straight | Curve { size_class, turn: ±45 | ±90 },
      base: BaseId, preset: PresetId,
      level: Ground,                    // reserved: Elevated, Underground
      overrides: SegmentConfig,         // zone contents, speed, lane restrictions, arrows per end
  }>,
  junction_config: Map<NodeId, JunctionConfig>,
  manual_props:    Vec<PropInstance>,
}
```

Derived (never saved): footprints, cross-section meshes, junction polygons, lane graph, conflict sets, generated props.

## 12. Milestones

1. **Geometry:**
   - half-cell lattice and segment model;
   - base and preset data files;
   - drawing tool (straight, diagonal, curve snapping, no zig-zags);
   - footprints;
   - straight, diagonal and curve cross-section meshes;
   - junction shapes;
   - terrain grading.
2. **Lanes and rules:**
   - multi-mode lane graph from cross-sections;
   - default arrows and junction control;
   - configuration overrides;
   - signals and lane changes in the traffic simulation;
   - incremental rebuild (done with "traffic at scale").
3. **Zones and props:**
   - zone contents with fallbacks;
   - prop catalog, procedural and manual placement;
   - upgrades in place at the same width;
   - tools for editing configuration.
   - Done. Width changes (1 ↔ 2 cells) are left out for now.

## 13. Open questions

- Right-hand traffic by default. Should left-hand traffic be a map setting?
- Exact curve size classes and per-base minimums (to be tuned visually).
- Mid-block crosswalks (pedestrian-only nodes)?
- Should parking zones be modelled per spot (for lot-like realism) or as capacity per segment?
