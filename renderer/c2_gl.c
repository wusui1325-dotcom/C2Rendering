/* c2_gl.c: Pure C11 WebGL2 renderer with RGBA32F GPU skinning, 3-pass zero-Z-fighting sorting,
 * smooth inverted-hull toon outlines, PCF ground shadows, and 5-tier adaptive GPU profiles. */
#include "c2_gl.h"
#include "c2_math.h"
#include "c2_shaders.h"
#include <GLES3/gl3.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef GL_TEXTURE_MAX_ANISOTROPY_EXT
#define GL_TEXTURE_MAX_ANISOTROPY_EXT     0x84FE
#define GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT 0x84FF
#endif

struct C2Renderer {
    C2GpuCaps caps;
    C2GpuProfile profile;
    int w, h;
    uint32_t n_verts, n_bones, n_tex;
    uint32_t frame_idx;

    GLuint vao, vao_empty;
    GLuint vb_pos, vb_static, ib;
    GLuint tex_bones, tex_white;
    GLuint *texs;

    /* Programs */
    GLuint prog_surf, prog_outl, prog_shad, prog_bg, prog_floor, prog_res;

    /* Framebuffers */
    GLuint shadow_fbo, shadow_tex;
    GLuint msaa_fbo, msaa_color_rb, msaa_depth_rb;
    GLuint res_fbo, res_tex;
    int fbo_w, fbo_h, fbo_samples, fbo_hdr;
    int cur_shadow_size;

    /* CPU scratch for morph positions & RGBA32F bone texture */
    float *morph_pos;    /* n_verts * 3 */
    float *last_morph_w; /* n_morphs */
    int morph_dirty;
    float *bone_tex_buf; /* n_bones * 12 floats (3 vec4 rows per bone) */
};

typedef struct StaticVert {
    float nrm[3];
    float sdir[3];
    float uv[2];
    float edge;
    uint16_t bidx[4];
    uint16_t bwgt[4];
} StaticVert;

static int has_gl_ext(const char *ext) {
    GLint n = 0; glGetIntegerv(GL_NUM_EXTENSIONS, &n);
    for (GLint i = 0; i < n; i++) {
        const char *e = (const char *)glGetStringi(GL_EXTENSIONS, (GLuint)i);
        if (e && strcmp(e, ext) == 0) return 1;
    }
    return 0;
}

static void probe_caps(C2GpuCaps *c, int host_flags) {
    memset(c, 0, sizeof(*c));
    c->host_flags = host_flags;
    const char *v = NULL, *r = NULL;
#ifdef __EMSCRIPTEN__
    while (glGetError() != GL_NO_ERROR) {}
    v = (const char *)glGetString(0x9245);
    r = (const char *)glGetString(0x9246);
    while (glGetError() != GL_NO_ERROR) {}
#endif
    if (!v || !v[0]) v = (const char *)glGetString(GL_VENDOR);
    if (!r || !r[0]) r = (const char *)glGetString(GL_RENDERER);
    if (v) snprintf(c->vendor, sizeof(c->vendor), "%s", v);
    if (r) snprintf(c->renderer, sizeof(c->renderer), "%s", r);
    GLint ms = 0, mt = 2048;
    glGetIntegerv(GL_MAX_SAMPLES, &ms);
    glGetIntegerv(GL_MAX_TEXTURE_SIZE, &mt);
    c->max_samples = (int)ms;
    c->max_tex_size = (int)mt;
    int cbf = has_gl_ext("GL_EXT_color_buffer_float") || has_gl_ext("EXT_color_buffer_float");
    c->has_r11f_rt = cbf;
    c->has_rgba16f_rt = cbf || has_gl_ext("GL_EXT_color_buffer_half_float") || has_gl_ext("EXT_color_buffer_half_float");
    c->has_aniso = has_gl_ext("GL_EXT_texture_filter_anisotropic") || has_gl_ext("EXT_texture_filter_anisotropic");
    c->max_aniso = 1.0f;
    if (c->has_aniso) {
        glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT, &c->max_aniso);
        if (c->max_aniso > 8.0f) c->max_aniso = 8.0f;
    }
    c2_gpu_classify(c);
}

static GLuint compile_shader(GLenum type, const char *s0, const char *s1, char *err, size_t errlen) {
    GLuint sh = glCreateShader(type);
    const char *srcs[2] = { s0, s1 };
    glShaderSource(sh, s1 ? 2 : 1, srcs, NULL);
    glCompileShader(sh);
    GLint ok = 0; glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[512] = "";
        glGetShaderInfoLog(sh, sizeof(log), NULL, log);
        if (err && errlen) snprintf(err, errlen, "Shader compile error: %s", log);
        glDeleteShader(sh);
        return 0;
    }
    return sh;
}

static GLuint link_program(const char *vs0, const char *vs1, const char *fs0, char *err, size_t errlen) {
    GLuint vs = compile_shader(GL_VERTEX_SHADER, vs0, vs1, err, errlen);
    if (!vs) return 0;
    GLuint fs = compile_shader(GL_FRAGMENT_SHADER, fs0, NULL, err, errlen);
    if (!fs) { glDeleteShader(vs); return 0; }
    GLuint p = glCreateProgram();
    glAttachShader(p, vs);
    glAttachShader(p, fs);
    glLinkProgram(p);
    glDeleteShader(vs);
    glDeleteShader(fs);
    GLint ok = 0; glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[512] = "";
        glGetProgramInfoLog(p, sizeof(log), NULL, log);
        if (err && errlen) snprintf(err, errlen, "Program link error: %s", log);
        glDeleteProgram(p);
        return 0;
    }
    return p;
}

static void destroy_fbos(C2Renderer *r) {
    if (r->shadow_fbo) { glDeleteFramebuffers(1, &r->shadow_fbo); r->shadow_fbo = 0; }
    if (r->shadow_tex) { glDeleteTextures(1, &r->shadow_tex); r->shadow_tex = 0; }
    if (r->msaa_fbo)   { glDeleteFramebuffers(1, &r->msaa_fbo); r->msaa_fbo = 0; }
    if (r->msaa_color_rb) { glDeleteRenderbuffers(1, &r->msaa_color_rb); r->msaa_color_rb = 0; }
    if (r->msaa_depth_rb) { glDeleteRenderbuffers(1, &r->msaa_depth_rb); r->msaa_depth_rb = 0; }
    if (r->res_fbo)    { glDeleteFramebuffers(1, &r->res_fbo); r->res_fbo = 0; }
    if (r->res_tex)    { glDeleteTextures(1, &r->res_tex); r->res_tex = 0; }
    r->fbo_w = r->fbo_h = r->fbo_samples = r->fbo_hdr = r->cur_shadow_size = 0;
}

static void ensure_fbos(C2Renderer *r) {
    /* Shadow map */
    int ssz = r->profile.shadow_size;
    if (ssz != r->cur_shadow_size) {
        if (r->shadow_fbo) { glDeleteFramebuffers(1, &r->shadow_fbo); r->shadow_fbo = 0; }
        if (r->shadow_tex) { glDeleteTextures(1, &r->shadow_tex); r->shadow_tex = 0; }
        r->cur_shadow_size = 0;
        if (ssz > 0) {
            glGenTextures(1, &r->shadow_tex);
            glBindTexture(GL_TEXTURE_2D, r->shadow_tex);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, ssz, ssz, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, NULL);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            glGenFramebuffers(1, &r->shadow_fbo);
            glBindFramebuffer(GL_FRAMEBUFFER, r->shadow_fbo);
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, r->shadow_tex, 0);
            GLenum none = GL_NONE;
            glDrawBuffers(1, &none);
            glReadBuffer(GL_NONE);
            if (glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE) {
                r->cur_shadow_size = ssz;
            } else {
                glDeleteFramebuffers(1, &r->shadow_fbo); r->shadow_fbo = 0;
                glDeleteTextures(1, &r->shadow_tex); r->shadow_tex = 0;
            }
            glBindFramebuffer(GL_FRAMEBUFFER, 0);
        }
    }

    /* Offscreen MSAA/HDR FBO if not direct FB */
    int want_offscreen = !r->profile.use_direct_fb;
    int want_s = r->profile.msaa_samples;
    int want_h = r->profile.use_hdr_f16;
    if (!want_offscreen) {
        if (r->msaa_fbo) {
            glDeleteFramebuffers(1, &r->msaa_fbo); r->msaa_fbo = 0;
            glDeleteRenderbuffers(1, &r->msaa_color_rb); r->msaa_color_rb = 0;
            glDeleteRenderbuffers(1, &r->msaa_depth_rb); r->msaa_depth_rb = 0;
            glDeleteFramebuffers(1, &r->res_fbo); r->res_fbo = 0;
            glDeleteTextures(1, &r->res_tex); r->res_tex = 0;
            r->fbo_w = r->fbo_h = 0;
        }
        return;
    }
    if (r->msaa_fbo && r->fbo_w == r->w && r->fbo_h == r->h && r->fbo_samples == want_s && r->fbo_hdr == want_h)
        return;

    if (r->msaa_fbo) {
        glDeleteFramebuffers(1, &r->msaa_fbo); r->msaa_fbo = 0;
        glDeleteRenderbuffers(1, &r->msaa_color_rb); r->msaa_color_rb = 0;
        glDeleteRenderbuffers(1, &r->msaa_depth_rb); r->msaa_depth_rb = 0;
        glDeleteFramebuffers(1, &r->res_fbo); r->res_fbo = 0;
        glDeleteTextures(1, &r->res_tex); r->res_tex = 0;
    }

    GLenum col_fmt = want_h ? (r->caps.has_r11f_rt ? GL_R11F_G11F_B10F : GL_RGBA16F) : GL_RGBA8;
    GLenum tex_fmt = want_h ? (r->caps.has_r11f_rt ? GL_RGB : GL_RGBA) : GL_RGBA;
    GLenum tex_typ = want_h ? (r->caps.has_r11f_rt ? GL_UNSIGNED_INT_10F_11F_11F_REV : GL_HALF_FLOAT) : GL_UNSIGNED_BYTE;

    glGenFramebuffers(1, &r->msaa_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, r->msaa_fbo);
    glGenRenderbuffers(1, &r->msaa_color_rb);
    glBindRenderbuffer(GL_RENDERBUFFER, r->msaa_color_rb);
    if (want_s >= 2) glRenderbufferStorageMultisample(GL_RENDERBUFFER, want_s, col_fmt, r->w, r->h);
    else             glRenderbufferStorage(GL_RENDERBUFFER, col_fmt, r->w, r->h);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, r->msaa_color_rb);

    glGenRenderbuffers(1, &r->msaa_depth_rb);
    glBindRenderbuffer(GL_RENDERBUFFER, r->msaa_depth_rb);
    if (want_s >= 2) glRenderbufferStorageMultisample(GL_RENDERBUFFER, want_s, GL_DEPTH_COMPONENT24, r->w, r->h);
    else             glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, r->w, r->h);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, r->msaa_depth_rb);

    GLenum st1 = glCheckFramebufferStatus(GL_FRAMEBUFFER);

    glGenFramebuffers(1, &r->res_fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, r->res_fbo);
    glGenTextures(1, &r->res_tex);
    glBindTexture(GL_TEXTURE_2D, r->res_tex);
    glTexImage2D(GL_TEXTURE_2D, 0, (GLint)col_fmt, r->w, r->h, 0, tex_fmt, tex_typ, NULL);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, r->res_tex, 0);
    GLenum st2 = glCheckFramebufferStatus(GL_FRAMEBUFFER);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);

    if (st1 != GL_FRAMEBUFFER_COMPLETE || st2 != GL_FRAMEBUFFER_COMPLETE) {
        glDeleteFramebuffers(1, &r->msaa_fbo); r->msaa_fbo = 0;
        glDeleteRenderbuffers(1, &r->msaa_color_rb); r->msaa_color_rb = 0;
        glDeleteRenderbuffers(1, &r->msaa_depth_rb); r->msaa_depth_rb = 0;
        glDeleteFramebuffers(1, &r->res_fbo); r->res_fbo = 0;
        glDeleteTextures(1, &r->res_tex); r->res_tex = 0;
        r->profile.use_direct_fb = 1;
        return;
    }
    r->fbo_w = r->w; r->fbo_h = r->h; r->fbo_samples = want_s; r->fbo_hdr = want_h;
}

C2Renderer *c2_gl_create(const C2Pack *pk, int w, int h, C2GpuTier req_tier, int host_flags,
                         char *err, size_t errlen) {
    if (!pk || !pk->hdr) return NULL;
    C2Renderer *r = (C2Renderer *)calloc(1, sizeof(C2Renderer));
    if (!r) return NULL;

    r->w = w > 0 ? w : 1280;
    r->h = h > 0 ? h : 720;
    r->n_verts = pk->hdr->n_verts;
    r->n_bones = pk->hdr->n_bones;
    r->n_tex   = pk->hdr->n_textures;

    probe_caps(&r->caps, host_flags);
    r->profile = c2_gpu_build_profile(&r->caps, req_tier);

    r->prog_surf  = link_program(C2_VS_SKIN_COMMON, C2_VS_SURFACE, C2_FS_SURFACE, err, errlen);
    r->prog_outl  = link_program(C2_VS_SKIN_COMMON, C2_VS_OUTLINE, C2_FS_OUTLINE, err, errlen);
    r->prog_shad  = link_program(C2_VS_SKIN_COMMON, C2_VS_SHADOW,  C2_FS_SHADOW,  err, errlen);
    r->prog_bg    = link_program(C2_VS_BG,          NULL,          C2_FS_BG,      err, errlen);
    r->prog_floor = link_program(C2_VS_FLOOR,       NULL,          C2_FS_FLOOR,   err, errlen);
    r->prog_res   = link_program(C2_VS_BG,          NULL,          C2_FS_RESOLVE, err, errlen);
    if (!r->prog_surf || !r->prog_outl || !r->prog_shad || !r->prog_bg || !r->prog_floor || !r->prog_res) {
        c2_gl_destroy(r);
        return NULL;
    }

    /* Vertex buffers: split dynamic morphable positions (vb_pos) from static attributes (vb_static) */
    uint32_t nv = r->n_verts > 0 ? r->n_verts : 1;
    r->morph_pos    = (float *)malloc((size_t)nv * 3 * sizeof(float));
    r->last_morph_w = (float *)calloc(pk->hdr->n_morphs > 0 ? pk->hdr->n_morphs : 1, sizeof(float));
    r->bone_tex_buf = (float *)calloc((size_t)(r->n_bones > 0 ? r->n_bones : 1) * 12, sizeof(float));
    StaticVert *sv  = (StaticVert *)malloc((size_t)nv * sizeof(StaticVert));
    if (!r->morph_pos || !r->last_morph_w || !r->bone_tex_buf || !sv) {
        free(sv); c2_gl_destroy(r); return NULL;
    }

    for (uint32_t i = 0; i < r->n_verts; i++) {
        const C2Vertex *v = &pk->verts[i];
        r->morph_pos[i*3+0] = v->pos[0];
        r->morph_pos[i*3+1] = v->pos[1];
        r->morph_pos[i*3+2] = v->pos[2];
        v3_copy(sv[i].nrm,  v->nrm);
        v3_copy(sv[i].sdir, v->sdir);
        sv[i].uv[0] = v->uv[0]; sv[i].uv[1] = v->uv[1];
        sv[i].edge = v->edge_scale;
        for (int k = 0; k < 4; k++) {
            sv[i].bidx[k] = v->bidx[k];
            sv[i].bwgt[k] = v->bwgt[k];
        }
    }

    glGenVertexArrays(1, &r->vao);
    glBindVertexArray(r->vao);

    glGenBuffers(1, &r->vb_pos);
    glBindBuffer(GL_ARRAY_BUFFER, r->vb_pos);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)((size_t)nv * 3 * sizeof(float)), r->morph_pos, GL_DYNAMIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 0, (void *)0);

    glGenBuffers(1, &r->vb_static);
    glBindBuffer(GL_ARRAY_BUFFER, r->vb_static);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)((size_t)nv * sizeof(StaticVert)), sv, GL_STATIC_DRAW);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(StaticVert), (void *)offsetof(StaticVert, nrm));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(StaticVert), (void *)offsetof(StaticVert, sdir));
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 2, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(StaticVert), (void *)offsetof(StaticVert, uv));
    glEnableVertexAttribArray(4);
    glVertexAttribPointer(4, 1, GL_FLOAT, GL_FALSE, (GLsizei)sizeof(StaticVert), (void *)offsetof(StaticVert, edge));
    glEnableVertexAttribArray(5);
    glVertexAttribIPointer(5, 4, GL_UNSIGNED_SHORT, (GLsizei)sizeof(StaticVert), (void *)offsetof(StaticVert, bidx));
    glEnableVertexAttribArray(6);
    glVertexAttribPointer(6, 4, GL_UNSIGNED_SHORT, GL_TRUE, (GLsizei)sizeof(StaticVert), (void *)offsetof(StaticVert, bwgt));

    glGenBuffers(1, &r->ib);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, r->ib);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, (GLsizeiptr)((size_t)pk->hdr->n_indices * sizeof(uint32_t)), pk->indices, GL_STATIC_DRAW);

    glBindVertexArray(0);
    free(sv);

    glGenVertexArrays(1, &r->vao_empty);

    /* RGBA32F GPU Bone Texture (width = n_bones * 3, height = 1) */
    glGenTextures(1, &r->tex_bones);
    glBindTexture(GL_TEXTURE_2D, r->tex_bones);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    GLsizei bw = (GLsizei)((r->n_bones > 0 ? r->n_bones : 1) * 3);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA32F, bw, 1, 0, GL_RGBA, GL_FLOAT, NULL);

    /* Fallback 1x1 white texture */
    static const uint8_t white_px[4] = { 255, 255, 255, 255 };
    glGenTextures(1, &r->tex_white);
    glBindTexture(GL_TEXTURE_2D, r->tex_white);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, white_px);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

    /* Material textures (initialized to 1x1 white until JS streams WebP bitmaps) */
    if (r->n_tex > 0) {
        r->texs = (GLuint *)calloc(r->n_tex, sizeof(GLuint));
        glGenTextures((GLsizei)r->n_tex, r->texs);
        for (uint32_t i = 0; i < r->n_tex; i++) {
            glBindTexture(GL_TEXTURE_2D, r->texs[i]);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, white_px);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
        }
    }

    ensure_fbos(r);
    return r;
}

void c2_gl_destroy(C2Renderer *r) {
    if (!r) return;
    destroy_fbos(r);
    if (r->vao) glDeleteVertexArrays(1, &r->vao);
    if (r->vao_empty) glDeleteVertexArrays(1, &r->vao_empty);
    if (r->vb_pos) glDeleteBuffers(1, &r->vb_pos);
    if (r->vb_static) glDeleteBuffers(1, &r->vb_static);
    if (r->ib) glDeleteBuffers(1, &r->ib);
    if (r->tex_bones) glDeleteTextures(1, &r->tex_bones);
    if (r->tex_white) glDeleteTextures(1, &r->tex_white);
    if (r->texs) { glDeleteTextures((GLsizei)r->n_tex, r->texs); free(r->texs); }
    if (r->prog_surf)  glDeleteProgram(r->prog_surf);
    if (r->prog_outl)  glDeleteProgram(r->prog_outl);
    if (r->prog_shad)  glDeleteProgram(r->prog_shad);
    if (r->prog_bg)    glDeleteProgram(r->prog_bg);
    if (r->prog_floor) glDeleteProgram(r->prog_floor);
    if (r->prog_res)   glDeleteProgram(r->prog_res);
    free(r->morph_pos);
    free(r->last_morph_w);
    free(r->bone_tex_buf);
    free(r);
}

void c2_gl_resize(C2Renderer *r, int w, int h) {
    if (!r) return;
    r->w = w > 0 ? w : 1;
    r->h = h > 0 ? h : 1;
    ensure_fbos(r);
}

void c2_gl_set_tier(C2Renderer *r, C2GpuTier req_tier) {
    if (!r) return;
    r->profile = c2_gpu_build_profile(&r->caps, req_tier);
    ensure_fbos(r);
}

const C2GpuCaps *c2_gl_caps(const C2Renderer *r) { return r ? &r->caps : NULL; }
const C2GpuProfile *c2_gl_profile(const C2Renderer *r) { return r ? &r->profile : NULL; }

void c2_gl_bind_tex_for_upload(C2Renderer *r, int tex_idx) {
    if (!r || tex_idx < 0 || (uint32_t)tex_idx >= r->n_tex) return;
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, r->texs[tex_idx]);
}

void c2_gl_finish_tex_upload(C2Renderer *r, int tex_idx, int is_toon) {
    if (!r || tex_idx < 0 || (uint32_t)tex_idx >= r->n_tex) return;
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, r->texs[tex_idx]);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, is_toon ? GL_CLAMP_TO_EDGE : GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, is_toon ? GL_CLAMP_TO_EDGE : GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    if (!is_toon) {
        glGenerateMipmap(GL_TEXTURE_2D);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
        if (r->caps.has_aniso && r->caps.max_aniso > 1.0f) {
            glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY_EXT, r->caps.max_aniso);
        }
    } else {
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    }
}

static void update_morphs_and_bones(C2Renderer *r, const C2Pack *pk, const C2AnimState *anim) {
    /* 1. Upload bone skin matrices packed as 3 vec4 rows per bone (transpose of 4x3 affine) */
    uint32_t nb = r->n_bones;
    for (uint32_t i = 0; i < nb; i++) {
        const float *m = anim->skin_mat + (size_t)i * 16;
        float *o = r->bone_tex_buf + (size_t)i * 12;
        o[0] = m[0]; o[1] = m[4]; o[2] = m[8];  o[3] = m[12];
        o[4] = m[1]; o[5] = m[5]; o[6] = m[9];  o[7] = m[13];
        o[8] = m[2]; o[9] = m[6]; o[10] = m[10]; o[11] = m[14];
    }
    glActiveTexture(GL_TEXTURE3);
    glBindTexture(GL_TEXTURE_2D, r->tex_bones);
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, (GLsizei)(nb * 3), 1, GL_RGBA, GL_FLOAT, r->bone_tex_buf);

    /* 2. Apply vertex morphs only if weights changed */
    uint32_t nm = pk->hdr->n_morphs;
    int changed = 0;
    for (uint32_t i = 0; i < nm; i++) {
        if (fabsf(anim->morph_w[i] - r->last_morph_w[i]) > 1e-4f) { changed = 1; break; }
    }
    if (changed) {
        for (uint32_t i = 0; i < r->n_verts; i++) {
            r->morph_pos[i*3+0] = pk->verts[i].pos[0];
            r->morph_pos[i*3+1] = pk->verts[i].pos[1];
            r->morph_pos[i*3+2] = pk->verts[i].pos[2];
        }
        for (uint32_t mi = 0; mi < nm; mi++) {
            float w = anim->morph_w[mi];
            r->last_morph_w[mi] = w;
            if (w <= 1e-4f) continue;
            const C2Morph *mp = &pk->morphs[mi];
            const C2MorphDelta *ds = pk->morph_deltas + mp->delta_offset;
            for (uint32_t k = 0; k < mp->delta_count; k++) {
                uint32_t vi = ds[k].vert_idx;
                if (vi < r->n_verts) {
                    r->morph_pos[vi*3+0] += ds[k].d[0] * w;
                    r->morph_pos[vi*3+1] += ds[k].d[1] * w;
                    r->morph_pos[vi*3+2] += ds[k].d[2] * w;
                }
            }
        }
        glBindBuffer(GL_ARRAY_BUFFER, r->vb_pos);
        glBufferSubData(GL_ARRAY_BUFFER, 0, (GLsizeiptr)((size_t)r->n_verts * 3 * sizeof(float)), r->morph_pos);
    }
}

void c2_gl_render(C2Renderer *r, const C2Pack *pk, const C2AnimState *anim,
                  const float view[16], const float proj[16], const float cam_pos[3],
                  const C2RenderOpts *opts) {
    if (!r || !pk || !anim) return;
    r->frame_idx++;

    update_morphs_and_bones(r, pk, anim);

    float vp[16];
    m4_mul(vp, proj, view);

    /* Key studio light direction */
    float cy = cosf(opts->light_yaw), sy = sinf(opts->light_yaw);
    float cp = cosf(opts->light_pitch), sp = sinf(opts->light_pitch);
    float ldir[3] = { sy * cp, sp, cy * cp };

    /* Character center XZ (from pelvis/center bone) for shadow & floor AO */
    float foot_xz[2] = { 0.0f, 0.0f };
    int cbi = pk->std_bone[C2_STD_CENTER];
    if (cbi >= 0 && (uint32_t)cbi < anim->n_bones) {
        foot_xz[0] = anim->world_mat[cbi * 16 + 12];
        foot_xz[1] = anim->world_mat[cbi * 16 + 14];
    }

    /* Head forward vector for soft face shading */
    float head_fwd[3] = { 0.0f, 0.0f, 1.0f };
    int hbi = pk->std_bone[C2_STD_HEAD];
    if (hbi >= 0 && (uint32_t)hbi < anim->n_bones) {
        const float *hm = anim->world_mat + (size_t)hbi * 16;
        head_fwd[0] = hm[8]; head_fwd[1] = hm[9]; head_fwd[2] = hm[10];
        v3_norm(head_fwd, head_fwd);
    }

    /* Shadow VP matrix */
    float shadow_vp[16];
    float sc = pk->hdr->model_height * 0.55f;
    float s_ctr[3] = { foot_xz[0], sc, foot_xz[1] };
    float s_eye[3] = { s_ctr[0] + ldir[0] * 3.5f, s_ctr[1] + ldir[1] * 3.5f, s_ctr[2] + ldir[2] * 3.5f };
    float up[3] = { 0.0f, 1.0f, 0.0f };
    float sv[16], spm[16];
    m4_lookat(sv, s_eye, s_ctr, up);
    float ext = fmaxf(pk->hdr->model_height * 0.78f, 1.35f);
    m4_ortho(spm, -ext, ext, -ext, ext, 0.4f, 8.5f);
    m4_mul(shadow_vp, spm, sv);

    /* Shadow map pass */
    int use_shadow = (r->cur_shadow_size > 0 && r->shadow_fbo != 0 && opts->draw_floor);
    if (use_shadow && (r->profile.shadow_interval <= 1 || (r->frame_idx % (uint32_t)r->profile.shadow_interval) == 1)) {
        glBindFramebuffer(GL_FRAMEBUFFER, r->shadow_fbo);
        glViewport(0, 0, r->cur_shadow_size, r->cur_shadow_size);
        glEnable(GL_DEPTH_TEST);
        glDepthMask(GL_TRUE);
        glDepthFunc(GL_LESS);
        glDisable(GL_BLEND);
        glClearDepthf(1.0f);
        glClear(GL_DEPTH_BUFFER_BIT);
        glEnable(GL_CULL_FACE);
        glCullFace(GL_FRONT); /* Peter-panning reduction */

        glUseProgram(r->prog_shad);
        glUniformMatrix4fv(glGetUniformLocation(r->prog_shad, "u_shadow_vp"), 1, GL_FALSE, shadow_vp);
        glUniform1i(glGetUniformLocation(r->prog_shad, "u_bones"), 3);
        glBindVertexArray(r->vao);
        for (uint32_t i = 0; i < pk->hdr->n_materials; i++) {
            const C2Material *m = &pk->materials[i];
            if (m->flags & (C2_MAT_HIDDEN | C2_MAT_COPLANAR_OVERLAY | C2_MAT_ALPHA_BLEND | C2_MAT_ADDITIVE)) continue;
            if (m->index_count == 0) continue;
            glDrawElements(GL_TRIANGLES, (GLsizei)m->index_count, GL_UNSIGNED_INT,
                           (void *)(uintptr_t)((size_t)m->index_offset * sizeof(uint32_t)));
        }
        glCullFace(GL_BACK);
    }

    /* Bind main render target (offscreen MSAA/HDR or direct backbuffer) */
    int direct = r->profile.use_direct_fb || !r->msaa_fbo;
    int srgb_out = direct ? 1 : 0;
    glBindFramebuffer(GL_FRAMEBUFFER, direct ? 0 : r->msaa_fbo);
    glViewport(0, 0, r->w, r->h);
    glClearDepthf(1.0f);
    glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    /* 1. Studio Backdrop */
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glDisable(GL_CULL_FACE);
    glDisable(GL_BLEND);
    glUseProgram(r->prog_bg);
    glUniform1f(glGetUniformLocation(r->prog_bg, "u_bg_dark"), opts->bg_dark);
    glUniform1i(glGetUniformLocation(r->prog_bg, "u_srgb_out"), srgb_out);
    glBindVertexArray(r->vao_empty);
    glDrawArrays(GL_TRIANGLES, 0, 3);

    /* 2. Studio Floor Shadow */
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    if (opts->draw_floor) {
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
        glUseProgram(r->prog_floor);
        glUniformMatrix4fv(glGetUniformLocation(r->prog_floor, "u_vp"), 1, GL_FALSE, vp);
        glUniformMatrix4fv(glGetUniformLocation(r->prog_floor, "u_shadow_vp"), 1, GL_FALSE, shadow_vp);
        glUniform1f(glGetUniformLocation(r->prog_floor, "u_bg_dark"), opts->bg_dark);
        glUniform2fv(glGetUniformLocation(r->prog_floor, "u_foot_xz"), 1, foot_xz);
        glUniform1i(glGetUniformLocation(r->prog_floor, "u_shadow_taps"), use_shadow ? r->profile.shadow_taps : 0);
        glActiveTexture(GL_TEXTURE2);
        glBindTexture(GL_TEXTURE_2D, use_shadow ? r->shadow_tex : r->tex_white);
        glUniform1i(glGetUniformLocation(r->prog_floor, "u_shadow_map"), 2);
        glBindVertexArray(r->vao_empty);
        glDrawArrays(GL_TRIANGLES, 0, 6);
        glDisable(GL_BLEND);
    }

    /* Bind shared VAO & bone/shadow textures */
    glBindVertexArray(r->vao);
    glActiveTexture(GL_TEXTURE3);
    glBindTexture(GL_TEXTURE_2D, r->tex_bones);
    glActiveTexture(GL_TEXTURE2);
    glBindTexture(GL_TEXTURE_2D, use_shadow ? r->shadow_tex : r->tex_white);

    /* Setup surface shader frame uniforms */
    glUseProgram(r->prog_surf);
    glUniformMatrix4fv(glGetUniformLocation(r->prog_surf, "u_vp"), 1, GL_FALSE, vp);
    glUniformMatrix4fv(glGetUniformLocation(r->prog_surf, "u_view"), 1, GL_FALSE, view);
    glUniformMatrix4fv(glGetUniformLocation(r->prog_surf, "u_shadow_vp"), 1, GL_FALSE, shadow_vp);
    glUniform3fv(glGetUniformLocation(r->prog_surf, "u_light_dir"), 1, ldir);
    glUniform3fv(glGetUniformLocation(r->prog_surf, "u_cam_pos"), 1, cam_pos);
    glUniform3fv(glGetUniformLocation(r->prog_surf, "u_head_fwd"), 1, head_fwd);
    glUniform1i(glGetUniformLocation(r->prog_surf, "u_tex"), 0);
    glUniform1i(glGetUniformLocation(r->prog_surf, "u_sphere"), 1);
    glUniform1i(glGetUniformLocation(r->prog_surf, "u_shadow_map"), 2);
    glUniform1i(glGetUniformLocation(r->prog_surf, "u_bones"), 3);
    glUniform1i(glGetUniformLocation(r->prog_surf, "u_rim_on"), opts->rim_light ? 1 : 0);
    glUniform1i(glGetUniformLocation(r->prog_surf, "u_shadow_taps"), use_shadow ? r->profile.shadow_taps : 0);
    glUniform1f(glGetUniformLocation(r->prog_surf, "u_bg_dark"), opts->bg_dark);
    glUniform1i(glGetUniformLocation(r->prog_surf, "u_srgb_out"), srgb_out);

    GLint loc_diff  = glGetUniformLocation(r->prog_surf, "u_diffuse");
    GLint loc_spec  = glGetUniformLocation(r->prog_surf, "u_specular");
    GLint loc_amb   = glGetUniformLocation(r->prog_surf, "u_ambient");
    GLint loc_mflg  = glGetUniformLocation(r->prog_surf, "u_mat_flags");
    GLint loc_smode = glGetUniformLocation(r->prog_surf, "u_sphere_mode");
    GLint loc_htex  = glGetUniformLocation(r->prog_surf, "u_has_tex");

    /* 3. Pass A: Opaque & Alpha-Test Surfaces (render_order == 0) */
    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LESS);
    glDisable(GL_BLEND);
    glDisable(GL_POLYGON_OFFSET_FILL);

    for (uint32_t i = 0; i < pk->hdr->n_materials; i++) {
        const C2Material *m = &pk->materials[i];
        if ((m->flags & C2_MAT_HIDDEN) || m->render_order != 0 || m->index_count == 0) continue;

        if (m->flags & C2_MAT_DOUBLE_SIDED) glDisable(GL_CULL_FACE);
        else { glEnable(GL_CULL_FACE); glCullFace(GL_BACK); }

        glActiveTexture(GL_TEXTURE0);
        int has_t = (m->tex_idx >= 0 && (uint32_t)m->tex_idx < r->n_tex);
        glBindTexture(GL_TEXTURE_2D, has_t ? r->texs[m->tex_idx] : r->tex_white);
        glActiveTexture(GL_TEXTURE1);
        int has_s = (m->sphere_mode > 0 && m->sphere_idx >= 0 && (uint32_t)m->sphere_idx < r->n_tex);
        glBindTexture(GL_TEXTURE_2D, has_s ? r->texs[m->sphere_idx] : r->tex_white);

        glUniform4fv(loc_diff, 1, m->diffuse);
        glUniform4fv(loc_spec, 1, m->specular);
        glUniform3fv(loc_amb,  1, m->ambient);
        glUniform1i(loc_mflg, (GLint)m->flags);
        glUniform1i(loc_smode, has_s ? (GLint)m->sphere_mode : 0);
        glUniform1i(loc_htex, has_t ? 1 : 0);

        glDrawElements(GL_TRIANGLES, (GLsizei)m->index_count, GL_UNSIGNED_INT,
                       (void *)(uintptr_t)((size_t)m->index_offset * sizeof(uint32_t)));
    }

    /* 4. Pass B: Clean Smooth Inverted-Hull Toon Outlines (solid opaque parts only!) */
    if (opts->draw_outline && r->profile.draw_outline) {
        glUseProgram(r->prog_outl);
        glUniformMatrix4fv(glGetUniformLocation(r->prog_outl, "u_view"), 1, GL_FALSE, view);
        glUniformMatrix4fv(glGetUniformLocation(r->prog_outl, "u_proj"), 1, GL_FALSE, proj);
        glUniform1i(glGetUniformLocation(r->prog_outl, "u_bones"), 3);
        glUniform1i(glGetUniformLocation(r->prog_outl, "u_tex"), 0);
        glUniform1i(glGetUniformLocation(r->prog_outl, "u_srgb_out"), srgb_out);
        glUniform1f(glGetUniformLocation(r->prog_outl, "u_inv_h"), 1.0f / (float)(r->h > 0 ? r->h : 720));

        GLint loc_ew = glGetUniformLocation(r->prog_outl, "u_edge_width");
        GLint loc_ez = glGetUniformLocation(r->prog_outl, "u_edge_zbias");
        GLint loc_ec = glGetUniformLocation(r->prog_outl, "u_edge_color");
        GLint loc_ht = glGetUniformLocation(r->prog_outl, "u_has_tex");
        GLint loc_at = glGetUniformLocation(r->prog_outl, "u_alpha_test");

        glEnable(GL_CULL_FACE);
        glCullFace(GL_FRONT);
        glDepthMask(GL_TRUE);
        glDepthFunc(GL_LESS);
        glDisable(GL_BLEND);

        for (uint32_t i = 0; i < pk->hdr->n_materials; i++) {
            const C2Material *m = &pk->materials[i];
            if ((m->flags & C2_MAT_HIDDEN) || m->index_count == 0) continue;
            if (!(m->flags & C2_MAT_DRAW_EDGE)) continue;
            if (m->flags & (C2_MAT_COPLANAR_OVERLAY | C2_MAT_ALPHA_BLEND | C2_MAT_ADDITIVE | C2_MAT_IS_EYE)) continue;
            if (m->edge_size <= 0.01f) continue;

            glActiveTexture(GL_TEXTURE0);
            int has_t = (m->tex_idx >= 0 && (uint32_t)m->tex_idx < r->n_tex);
            glBindTexture(GL_TEXTURE_2D, has_t ? r->texs[m->tex_idx] : r->tex_white);

            float ew = c2_clampf(m->edge_size, 0.35f, 1.35f);
            if (m->flags & C2_MAT_IS_FACE) ew *= 0.65f;
            float zb = (m->flags & C2_MAT_THIN_CLOTH) ? 0.0045f : 0.0016f;

            glUniform1f(loc_ew, ew);
            glUniform1f(loc_ez, zb);
            glUniform4fv(loc_ec, 1, m->edge_color);
            glUniform1i(loc_ht, has_t ? 1 : 0);
            glUniform1i(loc_at, (m->flags & C2_MAT_ALPHA_TEST) ? 1 : 0);

            glDrawElements(GL_TRIANGLES, (GLsizei)m->index_count, GL_UNSIGNED_INT,
                           (void *)(uintptr_t)((size_t)m->index_offset * sizeof(uint32_t)));
        }
        glCullFace(GL_BACK);
    }

    /* 5. Pass C: Coplanar Overlays (render_order == 1, ZERO Z-fighting!) & Translucent (render_order == 2) */
    glUseProgram(r->prog_surf);
    glEnable(GL_BLEND);
    glDepthMask(GL_FALSE);

    for (uint32_t pass = 1; pass <= 2; pass++) {
        if (pass == 1) {
            glDepthFunc(GL_LEQUAL);
            glEnable(GL_POLYGON_OFFSET_FILL);
            glPolygonOffset(-1.5f, -1.5f);
        } else {
            glDepthFunc(GL_LESS);
            glDisable(GL_POLYGON_OFFSET_FILL);
        }

        for (uint32_t i = 0; i < pk->hdr->n_materials; i++) {
            const C2Material *m = &pk->materials[i];
            if ((m->flags & C2_MAT_HIDDEN) || m->render_order != pass || m->index_count == 0) continue;

            if (m->flags & C2_MAT_DOUBLE_SIDED) glDisable(GL_CULL_FACE);
            else { glEnable(GL_CULL_FACE); glCullFace(GL_BACK); }

            if (m->flags & C2_MAT_ADDITIVE) glBlendFunc(GL_SRC_ALPHA, GL_ONE);
            else                            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

            glActiveTexture(GL_TEXTURE0);
            int has_t = (m->tex_idx >= 0 && (uint32_t)m->tex_idx < r->n_tex);
            glBindTexture(GL_TEXTURE_2D, has_t ? r->texs[m->tex_idx] : r->tex_white);
            glActiveTexture(GL_TEXTURE1);
            int has_s = (m->sphere_mode > 0 && m->sphere_idx >= 0 && (uint32_t)m->sphere_idx < r->n_tex);
            glBindTexture(GL_TEXTURE_2D, has_s ? r->texs[m->sphere_idx] : r->tex_white);

            glUniform4fv(loc_diff, 1, m->diffuse);
            glUniform4fv(loc_spec, 1, m->specular);
            glUniform3fv(loc_amb,  1, m->ambient);
            glUniform1i(loc_mflg, (GLint)m->flags);
            glUniform1i(loc_smode, has_s ? (GLint)m->sphere_mode : 0);
            glUniform1i(loc_htex, has_t ? 1 : 0);

            glDrawElements(GL_TRIANGLES, (GLsizei)m->index_count, GL_UNSIGNED_INT,
                           (void *)(uintptr_t)((size_t)m->index_offset * sizeof(uint32_t)));
        }
    }

    glDisable(GL_POLYGON_OFFSET_FILL);
    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LESS);

    /* 6. Resolve MSAA/HDR offscreen target to backbuffer */
    if (!direct) {
        glBindFramebuffer(GL_READ_FRAMEBUFFER, r->msaa_fbo);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, r->res_fbo);
        glBlitFramebuffer(0, 0, r->w, r->h, 0, 0, r->w, r->h, GL_COLOR_BUFFER_BIT, GL_NEAREST);

        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        glViewport(0, 0, r->w, r->h);
        glDisable(GL_DEPTH_TEST);
        glDisable(GL_CULL_FACE);
        glUseProgram(r->prog_res);
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, r->res_tex);
        glUniform1i(glGetUniformLocation(r->prog_res, "u_src"), 0);
        glBindVertexArray(r->vao_empty);
        glDrawArrays(GL_TRIANGLES, 0, 3);
    }
}
