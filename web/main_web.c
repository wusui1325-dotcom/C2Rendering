/* main_web.c: Emscripten WebAssembly + WebGL2 host for C2Rendering pure-C11 studio. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <emscripten.h>
#include <emscripten/html5.h>

#include "c2_math.h"
#include "c2_pack.h"
#include "c2_vmd.h"
#include "c2_anim.h"
#include "c2_physics.h"
#include "c2_gpu_profile.h"
#include "c2_gl.h"

typedef struct C2Cam {
    float yaw, pitch, dist;
    float tgt[3];
    float goal_yaw, goal_pitch, goal_dist;
    float goal_tgt[3];
    int easing;
} C2Cam;

static struct {
    int ready, loop_on, ctx_lost, hidden, host_flags, req_tier, w, h;
    EMSCRIPTEN_WEBGL_CONTEXT_HANDLE ctx;
    C2Pack pk;
    C2Vmd vmd;
    int has_vmd;
    C2AnimState anim;
    C2Physics phys;
    C2Renderer *gl;
    C2RenderOpts ropts;
    C2Cam cam;

    int motion_mode; /* 0=Idle, 1=Showcase, 2=VMD */
    int paused;
    float speed;
    float motion_time;

    double last_ms, fps_win_ms;
    int fps_win_frames;
    float fps;
    char last_err[512];
    char gpu_info[512];
} g = {
    .ropts = { .draw_outline = 1, .draw_floor = 1, .rim_light = 1,
               .light_yaw = 0.58f, .light_pitch = 0.62f, .bg_dark = 0.0f },
    .speed = 1.0f
};

static void set_cam_preset(int preset, int instant) {
    float H = (g.ready && g.pk.hdr && g.pk.hdr->model_height > 0.4f) ? g.pk.hdr->model_height : 1.65f;
    float R = (g.ready && g.pk.hdr && g.pk.hdr->radius_xz > 0.1f) ? g.pk.hdr->radius_xz : 0.35f;
    float head_y = (g.ready && g.pk.hdr && g.pk.hdr->head_y > 0.3f) ? g.pk.hdr->head_y : H * 0.86f;
    float chest_y = (g.ready && g.pk.hdr && g.pk.hdr->chest_y > 0.2f) ? g.pk.hdr->chest_y : H * 0.72f;

    /* Full-body distance comfortably shows crown/ears/horns + full shoes + wide wingspan */
    float dist_h = H * 1.98f;
    float dist_w = (R > 0.75f) ? (R * 2.55f) : 0.0f;
    float full_d = dist_h > dist_w ? dist_h : dist_w;

    float gy = 0.0f, gp = 0.06f, gd = full_d;
    float gt[3] = { 0.0f, H * 0.51f, 0.0f };

    if (preset == 1) { /* Half-body */
        gy = 0.08f; gp = 0.04f; gd = H * 0.98f;
        gt[1] = chest_y;
    } else if (preset == 2) { /* Face close-up */
        gy = 0.05f; gp = 0.02f; gd = H * 0.46f;
        gt[1] = head_y + 0.03f;
    } else if (preset == 3) { /* Back view */
        gy = (float)M_PI; gp = 0.08f; gd = full_d;
        gt[1] = H * 0.51f;
    }

    g.cam.goal_yaw = gy; g.cam.goal_pitch = gp; g.cam.goal_dist = gd;
    v3_copy(g.cam.goal_tgt, gt);
    if (instant) {
        g.cam.yaw = gy; g.cam.pitch = gp; g.cam.dist = gd;
        v3_copy(g.cam.tgt, gt);
        g.cam.easing = 0;
    } else {
        g.cam.easing = 1;
    }
}

static void refresh_gpu_info(void) {
    const C2GpuCaps *c = g.gl ? c2_gl_caps(g.gl) : NULL;
    const C2GpuProfile *p = g.gl ? c2_gl_profile(g.gl) : NULL;
    const char *rn = (c && c->renderer[0]) ? c->renderer : "WebGL2 GPU";
    if (!p) { snprintf(g.gpu_info, sizeof(g.gpu_info), "%s", rn); return; }
    snprintf(g.gpu_info, sizeof(g.gpu_info),
             "%s | %s (%dx MSAA, %s, %dpx shadow, GPU Skin, max %.2gx DPR)",
             rn, c2_gpu_tier_name(p->tier), p->msaa_samples,
             p->use_direct_fb ? "Direct FB" : (p->use_hdr_f16 ? "HDR" : "RGBA8"),
             p->shadow_size, (double)p->max_dpr);
}

static void compute_camera(float view[16], float proj[16], float cam_pos[3]) {
    float cp = cosf(g.cam.pitch), sp = sinf(g.cam.pitch);
    float cy = cosf(g.cam.yaw),   sy = sinf(g.cam.yaw);
    cam_pos[0] = g.cam.tgt[0] + g.cam.dist * cp * sy;
    cam_pos[1] = g.cam.tgt[1] + g.cam.dist * sp;
    cam_pos[2] = g.cam.tgt[2] + g.cam.dist * cp * cy;
    float up[3] = { 0.0f, 1.0f, 0.0f };
    m4_lookat(view, cam_pos, g.cam.tgt, up);
    float aspect = (float)(g.w > 0 ? g.w : 1) / (float)(g.h > 0 ? g.h : 1);
    m4_perspective(proj, 34.0f * (float)(M_PI / 180.0), aspect, 0.05f, 35.0f);
}

static void main_loop(void) {
    if (!g.ready || !g.gl || g.ctx_lost || g.hidden) return;
    double now = emscripten_get_now();
    const C2GpuProfile *p = c2_gl_profile(g.gl);
    int tfps = p ? p->target_fps : 0;
    if (tfps > 0 && g.last_ms > 0.0) {
        double el = now - g.last_ms;
        if (el < (1000.0 / (double)tfps) * 0.85) return;
    }

    double raw_dt = g.last_ms > 0.0 ? (now - g.last_ms) * 0.001 : (1.0 / 60.0);
    g.last_ms = now;

    if (g.fps_win_ms <= 0.0) { g.fps_win_ms = now; g.fps_win_frames = 0; }
    g.fps_win_frames++;
    double win_el = now - g.fps_win_ms;
    if (win_el >= 500.0) {
        float m = (float)((double)g.fps_win_frames * 1000.0 / win_el);
        g.fps = g.fps <= 0.1f ? m : (g.fps * 0.45f + m * 0.55f);
        g.fps_win_ms = now;
        g.fps_win_frames = 0;
    }

    float dt = (float)c2_clampf((float)raw_dt, 0.0f, 0.05f);

    /* Smooth camera easing */
    if (g.cam.easing) {
        float k = 1.0f - expf(-9.5f * dt);
        float dy = g.cam.goal_yaw - g.cam.yaw;
        while (dy >  (float)M_PI) dy -= 2.0f * (float)M_PI;
        while (dy < -(float)M_PI) dy += 2.0f * (float)M_PI;
        g.cam.yaw   += dy * k;
        g.cam.pitch += (g.cam.goal_pitch - g.cam.pitch) * k;
        g.cam.dist  += (g.cam.goal_dist  - g.cam.dist)  * k;
        for (int i = 0; i < 3; i++) g.cam.tgt[i] += (g.cam.goal_tgt[i] - g.cam.tgt[i]) * k;
        if (fabsf(dy) < 1e-3f && fabsf(g.cam.goal_pitch - g.cam.pitch) < 1e-3f &&
            fabsf(g.cam.goal_dist - g.cam.dist) < 1e-3f) {
            g.cam.easing = 0;
        }
    }

    if (!g.paused) {
        g.motion_time += dt * g.speed;
        if (g.motion_mode == 2 && g.has_vmd && g.vmd.duration > 0.01f) {
            if (g.motion_time >= g.vmd.duration) {
                g.motion_time = fmodf(g.motion_time, g.vmd.duration);
            }
        }
    }

    float view[16], proj[16], cam_pos[3];
    compute_camera(view, proj, cam_pos);

    c2_anim_evaluate(&g.anim, &g.pk, g.has_vmd ? &g.vmd : NULL,
                     g.motion_mode, g.motion_time, g.paused ? 0.0f : dt, cam_pos);

    float breeze = (g.motion_mode == 1) ? 0.55f : (g.motion_mode == 0 ? 0.22f : 0.15f);
    c2_phys_step(&g.phys, &g.pk, &g.anim, g.paused ? 0.0f : dt * g.speed, breeze);
    c2_anim_finalize_skin(&g.anim, &g.pk);

    c2_gl_render(g.gl, &g.pk, &g.anim, view, proj, cam_pos, &g.ropts);
}

EMSCRIPTEN_KEEPALIVE void c2_web_set_host_flags(int flags) { g.host_flags = flags; }
EMSCRIPTEN_KEEPALIVE void c2_web_set_hidden(int hidden) {
    g.hidden = hidden ? 1 : 0;
    if (!g.hidden) { g.last_ms = 0.0; g.fps_win_ms = 0.0; g.fps_win_frames = 0; }
}
EMSCRIPTEN_KEEPALIVE void c2_web_set_context_lost(int lost) { g.ctx_lost = lost ? 1 : 0; }

EMSCRIPTEN_KEEPALIVE int c2_web_load_model(uint8_t *pack_buf, int pack_len, int w, int h) {
    g.last_err[0] = '\0';
    if (!pack_buf || pack_len <= 0) {
        snprintf(g.last_err, sizeof(g.last_err), "Empty model pack buffer");
        return -1;
    }

    int prev_ik = g.ready ? g.anim.enable_ik : 1;
    int prev_bl = g.ready ? g.anim.enable_blink : 1;
    int prev_el = g.ready ? g.anim.enable_eye_look : 1;
    int prev_hl = g.ready ? g.anim.enable_head_look : 0;
    int prev_ex = g.ready ? g.anim.expr_preset : 0;
    int prev_ph = g.ready ? g.phys.enabled : 1;

    if (g.ready) {
        if (g.gl) { c2_gl_destroy(g.gl); g.gl = NULL; }
        c2_phys_free(&g.phys);
        c2_anim_free(&g.anim);
        c2_vmd_free(&g.vmd); g.has_vmd = 0;
        c2_pack_free(&g.pk);
        g.ready = 0;
    }

    g.w = w > 0 ? w : 1280;
    g.h = h > 0 ? h : 720;

    if (!g.ctx) {
        EmscriptenWebGLContextAttributes a;
        emscripten_webgl_init_context_attributes(&a);
        a.majorVersion = 2; a.minorVersion = 0;
        a.antialias = (g.host_flags & C2_HOST_SOFTWARE) ? 0 : 1;
        a.alpha = 0; a.stencil = 0; a.depth = 1;
        a.preserveDrawingBuffer = 0;
        a.powerPreference = (g.host_flags & C2_HOST_MOBILE)
            ? EM_WEBGL_POWER_PREFERENCE_DEFAULT
            : EM_WEBGL_POWER_PREFERENCE_HIGH_PERFORMANCE;
        g.ctx = emscripten_webgl_create_context("#canvas", &a);
        if (g.ctx <= 0) {
            g.ctx = 0;
            snprintf(g.last_err, sizeof(g.last_err), "Failed to create WebGL2 context");
            return -2;
        }
    }
    if (emscripten_webgl_make_context_current(g.ctx) != EMSCRIPTEN_RESULT_SUCCESS) {
        snprintf(g.last_err, sizeof(g.last_err), "Failed to bind WebGL2 context");
        return -3;
    }
    emscripten_webgl_enable_extension(g.ctx, "WEBGL_debug_renderer_info");

    if (c2_pack_load_mem(&g.pk, pack_buf, (size_t)pack_len, 1, g.last_err, sizeof(g.last_err)) != 0) {
        return -4;
    }
    if (c2_anim_init(&g.anim, &g.pk) != 0) {
        g.pk.owns_raw = 0; c2_pack_free(&g.pk);
        snprintf(g.last_err, sizeof(g.last_err), "Animation init failed");
        return -5;
    }
    if (c2_phys_init(&g.phys, &g.pk) != 0) {
        c2_anim_free(&g.anim); g.pk.owns_raw = 0; c2_pack_free(&g.pk);
        snprintf(g.last_err, sizeof(g.last_err), "Physics init failed");
        return -6;
    }

    g.anim.enable_ik        = prev_ik;
    g.anim.enable_blink     = prev_bl;
    g.anim.enable_eye_look  = prev_el;
    g.anim.enable_head_look = prev_hl;
    g.anim.expr_preset      = prev_ex;
    g.phys.enabled          = prev_ph;

    C2GpuTier tier = (g.req_tier >= C2_GPU_AUTO && g.req_tier <= C2_GPU_ECO) ? (C2GpuTier)g.req_tier : C2_GPU_AUTO;
    g.gl = c2_gl_create(&g.pk, g.w, g.h, tier, g.host_flags, g.last_err, sizeof(g.last_err));
    if (!g.gl) {
        c2_phys_free(&g.phys); c2_anim_free(&g.anim); g.pk.owns_raw = 0; c2_pack_free(&g.pk);
        return -7;
    }

    g.ready = 1;
    g.motion_mode = 0;
    g.motion_time = 0.0f;
    g.paused = 0;
    set_cam_preset(0, 1);

    /* Initial pose + 56-step physics preroll so Frame 0 is ALREADY gracefully draped! */
    float view[16], proj[16], cam_pos[3];
    compute_camera(view, proj, cam_pos);
    c2_anim_evaluate(&g.anim, &g.pk, NULL, 0, 0.0f, 0.0f, cam_pos);
    c2_phys_reset(&g.phys, &g.pk, &g.anim, 72);
    c2_anim_finalize_skin(&g.anim, &g.pk);

    refresh_gpu_info();
    g.last_ms = 0.0; g.fps_win_ms = 0.0; g.fps_win_frames = 0; g.fps = 60.0f;

    if (!g.loop_on) {
        g.loop_on = 1;
        emscripten_set_main_loop(main_loop, 0, 0);
    }
    return 0;
}

EMSCRIPTEN_KEEPALIVE int c2_web_tex_count(void) { return g.ready ? (int)g.pk.hdr->n_textures : 0; }
EMSCRIPTEN_KEEPALIVE const char *c2_web_tex_file(int i) {
    return (g.ready && i >= 0 && (uint32_t)i < g.pk.hdr->n_textures) ? g.pk.textures[i].file : "";
}
EMSCRIPTEN_KEEPALIVE int c2_web_tex_is_srgb(int i) {
    return (g.ready && i >= 0 && (uint32_t)i < g.pk.hdr->n_textures)
           ? ((g.pk.textures[i].flags & C2_TEX_SRGB) ? 1 : 0) : 1;
}
EMSCRIPTEN_KEEPALIVE int c2_web_tex_is_toon(int i) {
    return (g.ready && i >= 0 && (uint32_t)i < g.pk.hdr->n_textures)
           ? ((g.pk.textures[i].flags & C2_TEX_IS_TOON) ? 1 : 0) : 0;
}

EM_JS(int, js_upload_bound_tex, (int srgb), {
    var img = window.__c2UploadImg;
    var ctx = (typeof GL !== 'undefined' && GL.currentContext) ? GL.currentContext.GLctx : null;
    if (!img || !ctx) return -1;
    ctx.pixelStorei(ctx.UNPACK_ALIGNMENT, 1);
    ctx.pixelStorei(ctx.UNPACK_FLIP_Y_WEBGL, 0);
    ctx.pixelStorei(ctx.UNPACK_PREMULTIPLY_ALPHA_WEBGL, 0);
    ctx.pixelStorei(ctx.UNPACK_COLORSPACE_CONVERSION_WEBGL, ctx.NONE);
    while (ctx.getError() !== ctx.NO_ERROR) {}
    ctx.texImage2D(ctx.TEXTURE_2D, 0, srgb ? ctx.SRGB8_ALPHA8 : ctx.RGBA8, ctx.RGBA, ctx.UNSIGNED_BYTE, img);
    var err = ctx.getError();
    if (err !== ctx.NO_ERROR) {
        ctx.texImage2D(ctx.TEXTURE_2D, 0, ctx.RGBA8, ctx.RGBA, ctx.UNSIGNED_BYTE, img);
        err = ctx.getError();
        while (ctx.getError() !== ctx.NO_ERROR) {}
    }
    return err === ctx.NO_ERROR ? 0 : -2;
});

EMSCRIPTEN_KEEPALIVE int c2_web_upload_tex_img(int i, int srgb, int is_toon) {
    if (!g.ready || !g.gl || g.ctx_lost) return -1;
    c2_gl_bind_tex_for_upload(g.gl, i);
    int rc = js_upload_bound_tex(srgb);
    if (rc == 0) c2_gl_finish_tex_upload(g.gl, i, is_toon);
    return rc;
}

EMSCRIPTEN_KEEPALIVE int c2_web_load_vmd(const uint8_t *vbuf, int vlen, const uint8_t *fbuf, int flen) {
    if (!g.ready) return -1;
    c2_vmd_free(&g.vmd);
    g.has_vmd = 0;
    int rc = c2_vmd_load(&g.vmd, &g.pk, vbuf, (size_t)(vlen > 0 ? vlen : 0),
                         (fbuf && flen > 0) ? fbuf : NULL, (size_t)(flen > 0 ? flen : 0),
                         0.08f, g.last_err, sizeof(g.last_err));
    if (rc != 0) return rc;
    g.has_vmd = 1;
    g.motion_mode = 2;
    g.motion_time = 0.0f;
    float view[16], proj[16], cam_pos[3];
    compute_camera(view, proj, cam_pos);
    c2_anim_evaluate(&g.anim, &g.pk, &g.vmd, 2, 0.0f, 0.0f, cam_pos);
    c2_phys_reset(&g.phys, &g.pk, &g.anim, 36);
    c2_anim_finalize_skin(&g.anim, &g.pk);
    return 0;
}

EMSCRIPTEN_KEEPALIVE void c2_web_set_motion_mode(int mode) {
    if (!g.ready) return;
    if (mode == 2 && !g.has_vmd) mode = 0;
    g.motion_mode = mode;
    g.motion_time = 0.0f;
    float view[16], proj[16], cam_pos[3];
    compute_camera(view, proj, cam_pos);
    c2_anim_evaluate(&g.anim, &g.pk, g.has_vmd ? &g.vmd : NULL, g.motion_mode, 0.0f, 0.0f, cam_pos);
    c2_phys_reset(&g.phys, &g.pk, &g.anim, 40);
    c2_anim_finalize_skin(&g.anim, &g.pk);
}
EMSCRIPTEN_KEEPALIVE int c2_web_get_motion_mode(void) { return g.motion_mode; }
EMSCRIPTEN_KEEPALIVE void c2_web_set_paused(int p) { g.paused = p ? 1 : 0; }
EMSCRIPTEN_KEEPALIVE int c2_web_get_paused(void) { return g.paused; }
EMSCRIPTEN_KEEPALIVE void c2_web_set_speed(float sp) { g.speed = c2_clampf(sp, 0.1f, 3.0f); }
EMSCRIPTEN_KEEPALIVE void c2_web_seek(float t) {
    g.motion_time = fmaxf(0.0f, t);
    if (g.ready) {
        float view[16], proj[16], cam_pos[3];
        compute_camera(view, proj, cam_pos);
        c2_anim_evaluate(&g.anim, &g.pk, g.has_vmd ? &g.vmd : NULL, g.motion_mode, g.motion_time, 0.0f, cam_pos);
        c2_phys_reset(&g.phys, &g.pk, &g.anim, 24);
        c2_anim_finalize_skin(&g.anim, &g.pk);
    }
}
EMSCRIPTEN_KEEPALIVE void c2_web_sync_time(float t) {
    if (t >= 0.0f) g.motion_time = t;
}
EMSCRIPTEN_KEEPALIVE float c2_web_get_time(void) { return g.motion_time; }
EMSCRIPTEN_KEEPALIVE float c2_web_get_duration(void) { return g.has_vmd ? g.vmd.duration : 0.0f; }

EMSCRIPTEN_KEEPALIVE void c2_web_resize(int w, int h) {
    g.w = w > 0 ? w : 1; g.h = h > 0 ? h : 1;
    if (g.gl) c2_gl_resize(g.gl, g.w, g.h);
}
EMSCRIPTEN_KEEPALIVE void c2_web_set_tier(int t) {
    g.req_tier = t;
    if (g.gl) { c2_gl_set_tier(g.gl, (C2GpuTier)t); refresh_gpu_info(); }
}
EMSCRIPTEN_KEEPALIVE int c2_web_get_tier(void) {
    const C2GpuProfile *p = g.gl ? c2_gl_profile(g.gl) : NULL;
    return p ? (int)p->tier : 0;
}
EMSCRIPTEN_KEEPALIVE float c2_web_max_dpr(void) {
    const C2GpuProfile *p = g.gl ? c2_gl_profile(g.gl) : NULL;
    return p ? p->max_dpr : 2.0f;
}
EMSCRIPTEN_KEEPALIVE int c2_web_max_pixels(void) {
    const C2GpuProfile *p = g.gl ? c2_gl_profile(g.gl) : NULL;
    return p ? p->max_pixels : 0;
}
EMSCRIPTEN_KEEPALIVE int c2_web_max_tex_dim(void) {
    const C2GpuProfile *p = g.gl ? c2_gl_profile(g.gl) : NULL;
    return p ? p->max_tex_dim : 2048;
}
EMSCRIPTEN_KEEPALIVE const char *c2_web_gpu_info(void) { return g.gpu_info; }
EMSCRIPTEN_KEEPALIVE const char *c2_web_last_err(void) { return g.last_err; }
EMSCRIPTEN_KEEPALIVE float c2_web_fps(void) { return g.fps; }

EMSCRIPTEN_KEEPALIVE void c2_web_orbit(float dx, float dy) {
    g.cam.easing = 0;
    g.cam.yaw   -= dx * 0.0065f;
    g.cam.pitch  = c2_clampf(g.cam.pitch + dy * 0.0065f, -0.55f, 1.25f);
}
EMSCRIPTEN_KEEPALIVE void c2_web_pan(float dx, float dy, float css_h) {
    g.cam.easing = 0;
    float sc = (g.cam.dist * 0.62f) / fmaxf(css_h, 100.0f);
    float cy = cosf(g.cam.yaw), sy = sinf(g.cam.yaw);
    g.cam.tgt[0] -= dx * sc * cy;
    g.cam.tgt[2] += dx * sc * sy;
    g.cam.tgt[1] = c2_clampf(g.cam.tgt[1] + dy * sc, 0.05f, 2.5f);
}
EMSCRIPTEN_KEEPALIVE void c2_web_zoom(float dz) {
    g.cam.easing = 0;
    g.cam.dist = c2_clampf(g.cam.dist * expf(-dz * 0.14f), 0.35f, 6.0f);
}
EMSCRIPTEN_KEEPALIVE void c2_web_preset(int p) { set_cam_preset(p, 0); }
EMSCRIPTEN_KEEPALIVE void c2_web_set_light(float yaw, float pitch) {
    g.ropts.light_yaw = yaw; g.ropts.light_pitch = pitch;
}
EMSCRIPTEN_KEEPALIVE void c2_web_set_bg_dark(float d) { g.ropts.bg_dark = c2_clampf(d, 0.0f, 1.0f); }

EMSCRIPTEN_KEEPALIVE void c2_web_set_option(int opt, int val) {
    switch (opt) {
        case 0: g.ropts.draw_outline = val ? 1 : 0; break;
        case 1: g.ropts.draw_floor   = val ? 1 : 0; break;
        case 2: g.ropts.rim_light    = val ? 1 : 0; break;
        case 3:
            g.phys.enabled = val ? 1 : 0;
            if (g.ready && g.phys.enabled) c2_phys_reset(&g.phys, &g.pk, &g.anim, 36);
            break;
        case 4: g.anim.enable_ik        = val ? 1 : 0; break;
        case 5: g.anim.enable_blink     = val ? 1 : 0; break;
        case 6: g.anim.enable_eye_look  = val ? 1 : 0; break;
        case 7: g.anim.enable_head_look = val ? 1 : 0; break;
        case 8: g.anim.expr_preset      = val; break;
        case 9: if (val) c2_anim_trigger_blink(&g.anim); break;
        default: break;
    }
}

EMSCRIPTEN_KEEPALIVE int c2_web_model_verts(void) { return g.ready ? (int)g.pk.hdr->n_verts : 0; }
EMSCRIPTEN_KEEPALIVE int c2_web_model_tris(void)  { return g.ready ? (int)(g.pk.hdr->n_indices / 3) : 0; }
EMSCRIPTEN_KEEPALIVE int c2_web_model_bones(void) { return g.ready ? (int)g.pk.hdr->n_bones : 0; }
