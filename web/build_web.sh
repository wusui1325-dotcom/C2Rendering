#!/usr/bin/env sh
# Build C2Rendering pure-C11 WebAssembly SIMD128 + WebGL2 bundle (c2render.js + c2render.wasm).
set -eu

SCRIPT_DIR="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
ROOT_DIR="$(CDPATH= cd -- "$SCRIPT_DIR/.." && pwd)"

EXPORTS='["_malloc","_free","_c2_web_set_host_flags","_c2_web_set_hidden","_c2_web_load_model","_c2_web_tex_count","_c2_web_tex_file","_c2_web_tex_is_srgb","_c2_web_tex_is_toon","_c2_web_upload_tex_img","_c2_web_load_vmd","_c2_web_set_motion_mode","_c2_web_get_motion_mode","_c2_web_set_paused","_c2_web_get_paused","_c2_web_set_speed","_c2_web_seek","_c2_web_sync_time","_c2_web_get_time","_c2_web_get_duration","_c2_web_set_context_lost","_c2_web_resize","_c2_web_set_tier","_c2_web_get_tier","_c2_web_max_dpr","_c2_web_max_pixels","_c2_web_max_tex_dim","_c2_web_gpu_info","_c2_web_last_err","_c2_web_fps","_c2_web_orbit","_c2_web_pan","_c2_web_zoom","_c2_web_preset","_c2_web_set_light","_c2_web_set_bg_dark","_c2_web_set_option","_c2_web_model_verts","_c2_web_model_tris","_c2_web_model_bones"]'

echo "Compiling C2Rendering pure-C11 WASM SIMD128 + WebGL2..."
emcc -std=c11 -O3 -msimd128 -fno-math-errno -ffp-contract=fast -Wall -Wextra -Wno-unused-parameter \
  -I"$ROOT_DIR/core" -I"$ROOT_DIR/renderer" \
  "$ROOT_DIR/core/c2_pack.c" \
  "$ROOT_DIR/core/c2_vmd.c" \
  "$ROOT_DIR/core/c2_anim.c" \
  "$ROOT_DIR/core/c2_physics.c" \
  "$ROOT_DIR/renderer/c2_gl.c" \
  "$SCRIPT_DIR/main_web.c" -lm \
  -s USE_WEBGL2=1 -s FULL_ES3=1 -s ALLOW_MEMORY_GROWTH=1 \
  -s INITIAL_MEMORY=67108864 -s MAXIMUM_MEMORY=536870912 \
  -s EXPORTED_FUNCTIONS="$EXPORTS" \
  -s EXPORTED_RUNTIME_METHODS='["ccall","cwrap","UTF8ToString","HEAPU8"]' \
  -s MODULARIZE=1 -s EXPORT_NAME="createC2Module" \
  -o "$SCRIPT_DIR/c2render.js"

ls -lh "$SCRIPT_DIR/c2render.js" "$SCRIPT_DIR/c2render.wasm"
