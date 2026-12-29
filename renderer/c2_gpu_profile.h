/* c2_gpu_profile.h: Adaptive 5-tier GPU capability probing & mobile/WebView guardrails.
 * Inspired by Robin-in-C (maracchi-konoenmuda/12-11-2026-Robin-in-C). */
#ifndef C2_GPU_PROFILE_H
#define C2_GPU_PROFILE_H

#include <ctype.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum C2GpuTier {
    C2_GPU_AUTO = 0, C2_GPU_ULTRA = 1, C2_GPU_HIGH = 2,
    C2_GPU_MEDIUM = 3, C2_GPU_LOW = 4, C2_GPU_ECO = 5
} C2GpuTier;

enum {
    C2_HOST_MOBILE     = 1 << 0,
    C2_HOST_LOW_SPEC   = 1 << 1,
    C2_HOST_SEVERE_MEM = 1 << 2,
    C2_HOST_CN_WEBVIEW = 1 << 3,
    C2_HOST_SOFTWARE   = 1 << 4
};

typedef struct C2GpuCaps {
    char vendor[128], renderer[256];
    int max_samples, max_tex_size;
    int has_r11f_rt, has_rgba16f_rt, has_aniso;
    float max_aniso;
    int is_mobile, is_budget_mobile, is_flagship_mobile, is_integrated, is_software;
    int host_flags;
} C2GpuCaps;

typedef struct C2GpuProfile {
    C2GpuTier tier;
    int msaa_samples, use_hdr_f16, shadow_size, shadow_taps;
    int draw_outline, draw_floor, use_direct_fb, shadow_interval;
    int max_tex_dim, target_fps, max_pixels;
    float max_dpr;
} C2GpuProfile;

static inline int c2_stristr(const char *h, const char *n) {
    if (!h || !n || !n[0]) return 0;
    size_t nl = strlen(n);
    int no_digit_after = 0;
    if (nl > 1 && n[nl - 1] == '$') { no_digit_after = 1; nl--; }
    for (; *h; h++) {
        size_t i = 0;
        while (i < nl && h[i] && tolower((unsigned char)h[i]) == tolower((unsigned char)n[i])) i++;
        if (i == nl && (!no_digit_after || !isdigit((unsigned char)h[i]))) return 1;
    }
    return 0;
}

static inline int c2_has_any(const char *s, const char *const *k) {
    for (int i = 0; k[i]; i++) if (c2_stristr(s, k[i])) return 1;
    return 0;
}

static inline void c2_gpu_classify(C2GpuCaps *c) {
    static const char *const SW[] = { "swiftshader", "llvmpipe", "software", "basic render", "softpipe", "lavapipe", NULL };
    static const char *const MOBR[] = { "adreno", "mali", "immortalis", "maleoon", "powervr", "img ", "apple a", "apple gpu", "xclipse", "tegra", NULL };
    static const char *const MOBV[] = { "huawei", "hisilicon", "qualcomm", "arm", "imagination", "unisoc", "mediatek", NULL };
    static const char *const MOB_HI[] = { "apple m", "immortalis-g715", "immortalis-g720", "immortalis-g925", "mali-g715", "mali-g720", "adreno (tm) 740", "adreno (tm) 750", "adreno (tm) 8", "adreno 740", "adreno 750", "adreno 8", "maleoon 910", "maleoon 920", NULL };
    static const char *const MOB_LO[] = { "mali-t", "mali-4", "mali-g3", "mali-g5", "mali-g68", "mali-g71$", "mali-g72$", "mali-g76", "mali-g610", "adreno 3", "adreno 4", "adreno 5", "adreno 61", "adreno 62", "adreno 630", "adreno 64", "adreno 710", "adreno 720", "powervr", NULL };
    static const char *const IGPU[] = { "intel", "uhd", "iris", "vega", "radeon(tm) graphics", "radeon graphics", "780m", "680m", "890m", "apple m", NULL };

    c->is_software        = c2_has_any(c->renderer, SW) || ((c->host_flags & C2_HOST_SOFTWARE) != 0);
    c->is_mobile          = c2_has_any(c->renderer, MOBR) || c2_has_any(c->vendor, MOBV) || ((c->host_flags & C2_HOST_MOBILE) != 0);
    c->is_flagship_mobile = c->is_mobile && c2_has_any(c->renderer, MOB_HI);
    c->is_budget_mobile   = c->is_mobile && !c->is_flagship_mobile && c2_has_any(c->renderer, MOB_LO);
    c->is_integrated      = c2_has_any(c->renderer, IGPU) || c2_stristr(c->vendor, "intel");
}

static inline C2GpuTier c2_gpu_auto_tier(const C2GpuCaps *c) {
    static const char *const FAST[] = { "apple m", "iris", "arc", "780m", "680m", "890m", NULL };
    static const char *const DGPU[] = { "nvidia", "geforce", "rtx", "gtx", "quadro", "radeon rx", "radeon pro", "arc a", "arc b", NULL };
    int hdr = c->has_r11f_rt || c->has_rgba16f_rt;
    if (c->is_software || (c->host_flags & C2_HOST_SEVERE_MEM)) return C2_GPU_ECO;
    if (c->is_mobile) {
        if (c->is_budget_mobile || (c->host_flags & C2_HOST_LOW_SPEC) || c->max_tex_size < 4096 || c->max_samples < 4)
            return C2_GPU_ECO;
        if (c->is_flagship_mobile && hdr && !(c->host_flags & C2_HOST_CN_WEBVIEW))
            return C2_GPU_MEDIUM;
        return C2_GPU_LOW;
    }
    if (c->host_flags & C2_HOST_LOW_SPEC) return C2_GPU_LOW;
    if (c2_has_any(c->renderer, DGPU))
        return (hdr && c->max_samples >= 4 && c->max_tex_size >= 4096) ? C2_GPU_ULTRA : C2_GPU_HIGH;
    if (c->is_integrated)
        return c2_has_any(c->renderer, FAST) ? C2_GPU_HIGH : C2_GPU_MEDIUM;
    return C2_GPU_HIGH;
}

static inline C2GpuProfile c2_gpu_build_profile(const C2GpuCaps *c, C2GpuTier req) {
    static const C2GpuProfile PRESETS[6] = {
        { C2_GPU_AUTO,   0, 0,  512,  4, 1, 1, 1, 2, 1024, 60,  850000, 1.0f },
        { C2_GPU_ULTRA,  4, 1, 2048,  9, 1, 1, 0, 1, 2048,  0,       0, 2.0f },
        { C2_GPU_HIGH,   4, 1, 2048,  9, 1, 1, 0, 1, 2048,  0,       0, 2.0f },
        { C2_GPU_MEDIUM, 2, 0, 1024,  4, 1, 1, 0, 1, 2048,  0, 2200000, 1.5f },
        { C2_GPU_LOW,    0, 0,  512,  4, 1, 1, 1, 2, 1024, 60,  950000, 1.25f },
        { C2_GPU_ECO,    0, 0,    0,  0, 1, 1, 1, 0, 1024, 60,  640000, 1.0f }
    };
    C2GpuTier t = (req == C2_GPU_AUTO) ? c2_gpu_auto_tier(c) : req;
    if (t < C2_GPU_ULTRA || t > C2_GPU_ECO) t = C2_GPU_ECO;
    C2GpuProfile p = PRESETS[t];

    if (c->is_mobile) {
        if (p.target_fps == 0 || p.target_fps > 60) p.target_fps = 60;
        if (t == C2_GPU_MEDIUM) {
            p.msaa_samples = 0; p.use_hdr_f16 = 0; p.use_direct_fb = 1;
            p.shadow_interval = 2; p.max_dpr = 1.35f; p.max_pixels = 1300000;
        }
    }
    if (c->is_software && t >= C2_GPU_LOW) {
        if (p.max_pixels == 0 || p.max_pixels > 480000) p.max_pixels = 480000;
        if (p.max_tex_dim > 1024) p.max_tex_dim = 1024;
    }
    if (!c->has_r11f_rt && !c->has_rgba16f_rt) p.use_hdr_f16 = 0;
    if (p.msaa_samples > c->max_samples) p.msaa_samples = c->max_samples;
    if (p.msaa_samples == 1) p.msaa_samples = 0;
    p.use_direct_fb = (p.msaa_samples < 2 && !p.use_hdr_f16) ? 1 : 0;
    if (p.max_tex_dim > c->max_tex_size) p.max_tex_dim = c->max_tex_size;
    if (p.shadow_size > c->max_tex_size) p.shadow_size = c->max_tex_size;
    return p;
}

static inline const char *c2_gpu_tier_name(C2GpuTier t) {
    static const char *const N[6] = { "Auto", "Ultra", "High", "Medium", "Low", "Eco" };
    return (t >= C2_GPU_AUTO && t <= C2_GPU_ECO) ? N[t] : "Auto";
}

#ifdef __cplusplus
}
#endif
#endif /* C2_GPU_PROFILE_H */
