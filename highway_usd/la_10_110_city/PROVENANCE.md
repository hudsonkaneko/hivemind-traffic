# Provenance of this copy

- **Source.** `LA Freeway New.zip`, the teammate's environment build of the LA I-10 / I-110 interchange model
  (`la_10_110/build_all.py`, generated 2026-12-15 18:19 per the root layer), received in the user's Downloads
  folder on December 17, 2026.
  - Zip SHA-256: `e8b6dfcc08a45b7b678b86a13450c9da8dcad6a5fcfc4c717d9eea70dd9b942d`
- **Contents.** The zip's `la_10_110/dist/la_10_110/` folder, byte for byte, plus this file, except
  `la_10_110_flat.usdc` (28 MB, the same content flattened into one file). The live 3D view opens the layered
  `la_10_110.usda`, so the flattened copy is left out; the zip has it. The repository's `.gitattributes` keeps
  `highway_usd/**` byte-exact (`-text`).
- **What it adds** to the road model in `highway_usd/la_10_110/`: PBR textures on the roads and every surface
  (procedural, made by the build's own `tools/textures.py` with numpy and Pillow, nothing downloaded), a textured
  sky dome, detailed buildings, landscaping, landuse and fences (`layers/context.usda`), sidewalks, curbs and street
  paint (`layers/streetscape.usda`), and about 10,000 trees, lights, signals and street furniture
  (`layers/props.usda`). See [`README.md`](README.md), section "Environment detail".
- **Checked against `highway_usd/la_10_110`** (December 17, 2026, before it was added):
  - units and frame: `metersPerUnit = 1`, Z up, origin 34.038114, -118.274017 in every layer: the same;
  - lane graph: `layers/lanegraph.usda` byte-identical; `lanegraph.json` the same numbers (largest difference
    4e-11 m, a loop length printed with other rounding) with a byte-order mark added;
  - road layer: the same 1,039 prims. All 153 road decks have exactly the same points and faces (they only gained
    texture coordinates) and all 298 paint meshes are unchanged. The barriers, bridge structure, piers and light
    poles have new shapes (431 meshes) and textured materials;
  - `layers/sim.usda`: spawn and despawn points, cameras and physics scene the same; the materials gained textures
    and the sky dome became a textured sky (intensity 900 to 1000); `signs.usda` byte-identical;
  - lane clearance (every mesh except decks and paint, against every lane, 1.63 m either side of the centre and
    0.15 to 4.2 m above it): no building, tree, prop, sidewalk or landscape geometry inside. Only barrier corners
    at the same three places as the current model (22 points against its 62).
- **Licence.** The map data is (c) OpenStreetMap contributors, used under the Open Database License (ODbL). Keep this
  attribution in any copy or derived network.
- **Role.** A second look for the live 3D view only: `scripts/live_isaac_viewer.py --road-model city`. SUMO, the
  sweep and every test still use `highway_usd/la_10_110`, whose lane graph this copy shares exactly.
- **Not run.** The bundled `isaac/*.py` helpers come from the model package (byte-identical to the current
  model's). This project has not executed them.
