# 04 — Rendering

## Presentation
- **2.5D.** Terrain, water, roads, rails, bridges, vehicles: real 3D meshes. Buildings, people and small props: 2D sprites with per-pixel 3D information.
- **Camera:** orthographic, fixed downward tilt (~30°), **four view angles** (yaw 45° + k·90°), several discrete zoom levels with smooth interpolation.

## Sprite G-buffer ("lit sprites")
Buildings are modeled in 3D (procedural massing + AI textures + image-to-3D details), then **baked offline** into one image stack per view angle and zoom level:

| Layer | Format (compressed) | Use |
|---|---|---|
| Albedo (unlit) | BC7 | Base color |
| Normal | BC5 | Sun/sky shading, snow on up-facing surfaces |
| Depth / height | R16 | World position reconstruction, correct overlap with 3D objects, shadow receiving, DoF |
| Roughness / metallic | BC4 / BC5 | Glass highlights, reflections |
| Emissive + window ID | BC4 + R16 | Night lighting, per-window occupancy lighting |
| Material ID | R8 | Season tinting, snow masks, glass vs. concrete |
| Sky occlusion | BC4 | Sun-independent ambient occlusion |

- **Lighting is not baked.** The sun, sky and color grading at runtime produce the warm "pre-rendered" look, and time of day and seasons come for free.
- Sprites write into the same G-buffer as 3D geometry; one deferred lighting pass lights everything.
- Edges: baked at higher resolution, alpha-tested, smoothed by TAA.

## Shadows
1. **Shadow proxy mesh** per building (few hundred to few thousand triangles, generated automatically). Rendered only into cascaded shadow maps → correct shadows from any sun angle, onto anything.
2. **Voxel volume** per building (0.5–1 m, sparse, compressed) for soft shadows, AO and light bounce between buildings (later).
3. **Screen-space contact shadows** against the depth buffer for fine detail.

Sprites **receive** shadows by reconstructing world position from their depth layer.

## Windows at night
Each window has an ID in the window layer. The shader hashes `(building, window ID)` and compares it with an occupancy curve (building population × time of day × building type) to decide lit/unlit and the light color. Occupancy comes from the simulation.

## Seasons
- Foliage material IDs tinted by season; deciduous trees swap sprite variants.
- Snow: normal · up × exposure (from sprite normals and terrain slope) × snow depth field (GPU simulated).

## Depth of field
- Full depth buffer ⇒ standard post-process DoF (half resolution, near/far layer separation, gather).
- Focus: cursor / selected lot / screen center, eased; strength scales with zoom (off when zoomed out).
- Tilt-shift look is depth-based (correct for tall buildings), not screen-space bands.
- Bonus: heavily blurred regions stream lower-resolution sprite mips.

## Performance
- GPU instancing for vehicles, trees, props; GPU culling per chunk.
- Sprite atlases streamed per (view angle, zoom level); only the current angle resident at full resolution.
- BC texture compression (supported on all Apple Silicon Macs).
- Target: 60 fps, 1440p, 100k vehicles simulated / ~20k visible.

## Prototype status
The current prototype renders terrain, water, roads, junctions, vehicles and placeholder building boxes with Bevy's PBR pipeline, directional-light shadows, a day/night sun, an isometric orthographic camera with four view angles and zoom. Lit sprites, shadow proxies and DoF come next (see roadmap).
