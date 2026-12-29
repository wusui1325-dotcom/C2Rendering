/* c2_gl.h: Pure C11 WebGL2 renderer with RGBA32F GPU skinning & 3-pass zero-Z-fighting materials. */
#ifndef C2_GL_H
#define C2_GL_H

#include "c2_pack.h"
#include "c2_anim.h"
#include "c2_gpu_profile.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct C2RenderOpts {
    int draw_outline;
    int draw_floor;
    int rim_light;
    float light_yaw;
    float light_pitch;
    float bg_dark;
} C2RenderOpts;

typedef struct C2Renderer C2Renderer;

C2Renderer *c2_gl_create(const C2Pack *pk, int w, int h, C2GpuTier req_tier, int host_flags,
                         char *err, size_t errlen);
void c2_gl_destroy(C2Renderer *r);
void c2_gl_resize(C2Renderer *r, int w, int h);
void c2_gl_set_tier(C2Renderer *r, C2GpuTier req_tier);

const C2GpuCaps    *c2_gl_caps(const C2Renderer *r);
const C2GpuProfile *c2_gl_profile(const C2Renderer *r);

void c2_gl_bind_tex_for_upload(C2Renderer *r, int tex_idx);
void c2_gl_finish_tex_upload(C2Renderer *r, int tex_idx, int is_toon);

void c2_gl_render(C2Renderer *r, const C2Pack *pk, const C2AnimState *anim,
                  const float view[16], const float proj[16], const float cam_pos[3],
                  const C2RenderOpts *opts);

#ifdef __cplusplus
}
#endif
#endif /* C2_GL_H */
