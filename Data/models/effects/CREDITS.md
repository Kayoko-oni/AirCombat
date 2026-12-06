# Explosion effect credits

## `timeframe_explosion/`

- Title: **Timeframe Explosion**
- Author: **Jorma Rysky (Joona Venäläinen)**
- Source: https://sketchfab.com/3d-models/timeframe-explosion-9e73437350dc4bcab9b2f3a4a044b16e
- License: **CC BY 4.0** (https://creativecommons.org/licenses/by/4.0/)
- Local modifications: extracted the 12 explosion layers from the GLB into
  textured `frame_00.obj` … `frame_11.obj` plus `explosion_texture.png`.
  The original UVs and hand-painted atlas are kept, so the layers are rendered
  with the source texture and no team-color tint.
- `frame_*.ply` files are kept only as a textureless fallback.

The original GLB animation reveals the layers at 0.25 s intervals; the
renderer reproduces that reveal with per-layer scale animation.
