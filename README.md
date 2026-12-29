# C2Rendering

Pure-C11, WebAssembly SIMD128 & WebGL2 real-time 3D anime character rendering studio (architecture inspired by [Robin-in-C](https://github.com/maracchi-konoenmuda/12-11-2026-Robin-in-C)).

## Key Architecture
- **Pure C11 Core (`core/`)**:
  - `c2_pack.c`: Zero-copy `C2PACK02` binary loader with topological skeleton & after-physics ordering.
  - `c2_vmd.c`: Native C11 MMD `.vmd` bone & facial morph parser with cubic Bezier interpolation and exact LH→RH coordinate conversion.
  - `c2_anim.c`: Full PMX Append-Rotate/Move (`grant_parent`), knee-hinge-limited CCD Foot IK, auto-calibrated natural relaxed idle & graceful showcase poses, organic blink & camera eye tracking.
  - `c2_physics.c`: Fixed-timestep substepped XPBD hair/skirt/ribbon/accessory physics with Sphere/Capsule/Oriented-Box animated colliders, symmetric PMX group-mask filtering, continuous midpoint+tip anti-clipping, lateral skirt ring constraints, gravity-draped hair targeting, and preroll settle.
- **WebGL2 Adaptive Renderer (`renderer/`)**:
  - `RGBA32F` GPU bone skinning texture (supports 1024+ bones without UBO limits).
  - 3-pass zero-Z-fighting material sorting (Opaque/Cutout → Welded Smooth-Normal Inverted-Hull Outlines → Coplanar Overlays with `GL_LEQUAL` + polygon offset & Translucent).
  - HoYoverse-grade multi-band cel shading, soft face lighting, hair angel-ring specular, studio rim lighting, PCF ground shadows, and 5-tier adaptive GPU profiles (`Ultra` / `High` / `Medium` / `Low` / `Eco`).
- **Asset Pipeline (`tools/pack_pmx.py`)**:
  - Universal PMX → `C2PACK02` + WebP converter with standing sole grounding, smooth outline normal welding, automatic coplanar overlay/hidden-mesh classification, and PMX rigid-body/joint physics extraction.

## Build
```sh
./web/build_web.sh
```
