# V2 terrain textures: integration notes for racer_ground / V1

Branch `v2-terrain-tex`. Texture side only; `src/racer_ground.cpp` and
`inc/racer_ground.hpp` are untouched (V1 owns them).

## Files
- `scripts/gen_terrain_textures.py`: makes the textures (procedural, periodic
  noise), writes `res/textures/v2_*.png`, `inc/racer_terrain_tex_data.hpp`
  (8-bit indices + CSM1-swizzled RGBA32 CLUT, embedded in the ELF) and
  `shots/v2_contact_sheet.png`.
- `inc/racer_terrain_tex.hpp`, `src/gfx/racer_terrain_tex.cpp`: loader and API.
- `src/racer_game.cpp`: 6 lines, all inside `#ifdef RACER_V2_TEXDEMO`, calling
  the demo board after `Solid::drawAll`. Default build: no change.

## Textures and VRAM
| Id | Size | Format | Content | VRAM |
|---|---|---|---|---|
| Snow | 128x128 | 8-bit + 256 CLUT | fresh snow, soft drifts, faint wind ripples, sparkle | 16 KB + 1 KB |
| DugSnow | 128x128 | 8-bit | disturbed/packed snow, clods, broken scrape marks | 16 KB + 1 KB |
| Dirt | 128x128 | 8-bit | soil with pebbles | 16 KB + 1 KB |
| Rock | 128x128 | 8-bit | fractured grey-lavender rock | 16 KB + 1 KB |
| Detail | 64x64 | 8-bit | neutral grain, mean 128 | 8 KB (64x64 sits in a 128x64 page) + 1 KB |

Total about 79 KB. Plan budget was ~39 KB; the extra is DugSnow and Rock as
separate textures. If VRAM gets tight, Rock can be dropped (steep faces can use
Dirt tinted by vertex colour) and Detail can be a 32x32.

Mean colours match today's `matColor`: snow (226,220,236), soil (128,98,78),
rock (118,116,128). So textured ground keeps the current palette.

All five are periodic, so they tile with no seam (seam difference is about the
same as the difference between neighbouring texels inside the tile).

## What racer_ground must do

1. **Call `TerrainTex::init()` once** after the engine is up (next to `Solid::init()`).

2. **UVs, world-anchored, identical across rings.** For every terrain vertex,
   in fine patches, span detail, coarse ring, outer ring and edited-detail
   grids alike:
   `TerrainTex::uv(worldX, worldZ, TerrainTex::kTileUnits, &u, &v)`.
   Never use grid indices or ring-local coordinates: that is what makes the
   current grain jump at ring edges.
   Walls (cut faces, pile sides, span walls): use `wallUv(x, y, z, nx, nz, ...)`.
   Before sending, subtract a whole number of tiles with
   `wrapUv(u, anchorTiles)` where `anchorTiles` is the tile index of a nearby
   anchor (for example the fine-patch origin). The GS interpolates ST with
   limited precision, so keep |u|,|v| below a few hundred.

3. **The ground VU1 program needs UVs** (`src/gfx/racer_hf_vu1.vclpp`, owned by
   V2). Today it unpacks positions at 32 and colours after them, and emits
   RGBAQ + XYZ2 (giftag regs 0x51). A textured version unpacks a third array
   (ST) and emits ST + RGBAQ + XYZ2 with TME set in PRIM. VU1 memory: grid
   mode holds 289 positions + 289 colours + the mask; adding 289 STs
   (867 qwords) fits in the 1024-qword data memory only if the layout is
   repacked, otherwise grid packages must be split. Quad modes (128 or 120
   vertices per package) have room: 3 arrays x 128 = 384 qwords.
   GIF tag and GS TEX0/CLAMP setup go in the frame packet in `racer_hf.cpp`.
   This is the next V2 step; it was not started this session.

4. **Material weights per vertex:**
   `w = TerrainTex::weights(top.mat, top.flags, edited, cutDepth, slope, natural)`
   - `cutDepth` = generated height - current height (world units, > 0 dug down).
   - Blend rules: soil/rubble -> Dirt; rock -> Rock; untouched steep snow
     fades to Rock with the same thresholds as `litColor` (slope 0.75..1.15);
     edited/disturbed/packed snow -> DugSnow; cuts deeper than ~0.65 m fade
     to Dirt, fully Dirt by ~1.5 m.

5. **Blending snow and dirt.** PS2 draws one texture per pass, so:
   - **Single pass (cheap, recommended first):** group meshes by region:
     untouched snow uses Snow, edited chunks use DugSnow. Per-vertex weights
     then tint the vertex colour:
     `vertexColor(w, pass, lightR, lightG, lightB)`.
   - **Two passes (smooth blend):** pass 1 draws texture A opaque; pass 2 draws
     texture B with alpha = weight of B (vertex alpha, GS blend
     Cs*As + Cd*(1-As)). Doubles terrain fill and VU work for the blended
     area, so limit pass 2 to edited chunks.
   - Vertex colour must be **lighting only** (neutral), because the texture
     carries the colour. Compute `litColor` with a white base (255,255,255).
     `vertexColor` scales by 128/255 and multiplies by the weighted mean
     divided by the pass texture mean, so a single-texture pass still shows
     the blended material colour.

6. **Detail texture, close range.** Either a second blended pass with the
   detail texture (UV at 1/4 of the base tile, alpha from `detailFade(dist)`),
   or skip it and rely on the base textures. The detail pass costs another
   full terrain draw near the camera; measure before enabling.

7. **Distance.** No mipmaps: fade detail out between 12 and 40 units
   (`detailFade`), and let V3 fog hide remaining shimmer.

## Demo
Build with `EXTRA_CFLAGS=-DRACER_V2_TEXDEMO`. A board of five swatches, each
showing 3x3 repeats, floats 3.2 units in front of the camera. It uses Tyra
StaPip (textured, linear filtering, repeat wrap), so it also checks that the
textures upload and decode correctly on the GS.
