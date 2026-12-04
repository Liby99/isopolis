# 07 — Art Style Guide

Isopolis targets the **realistic, pre-rendered isometric** look of classic city builders: detailed, believable buildings, warm daylight, soft shadows, real-world clutter. It is an original style: we do not copy art, building designs, UI or the exact look of any existing game, including as prototype placeholders.

## Camera
- Orthographic projection, pitch ≈ 30° below horizontal, yaw 45° + k·90° (four views).
- Zoom levels (meters per pixel at 1×): 4, 2, 1, 0.5, 0.25. Sprites are baked for each.

## Light (runtime, never baked into albedo)
- Sun: warm white (≈ 5200 K) at midday, golden near dusk, cool moonlight at night.
- Default "beauty" sun for previews: from the upper left of the default view, elevation ≈ 45°.
- Sky: soft blue fill. Ambient occlusion gives contact grounding.

## Materials & palette
- Believable materials: brick, concrete, glass curtain walls, painted siding, asphalt, terracotta, metal roofs.
- Albedo stays in realistic ranges (no pure black or white; saturation is moderate).
- Glass: dark blue-grey tint, low roughness; reflections come from runtime specular.
- Vegetation: muted greens in summer, warm oranges in autumn, bare branches with snow in winter.

## Detail density
- Rooftops: AC units, water tanks, stair housings, antennas, parapets.
- Ground: painted parking lines, curbs, planters, benches, signs.
- Detail scales with zoom; the closest zoom shows mullions and balconies.

## Era & region
- Default: contemporary North American / European mix. Style tags (`era`, `region`, `style`) select assets, so mods can add Japanese, Mediterranean, etc.

## AI generation rules
- Every generation prompt includes this guide's camera, light and material constraints.
- Textures and albedo are generated **unlit** (flat lighting), then lit at runtime.
- Post-processing normalizes color and exposure to the palette ranges.
- Style-tuned image models (e.g. LoRAs) are trained only on our own approved assets.
