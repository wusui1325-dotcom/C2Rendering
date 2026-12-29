/* c2_vmd.h: Pure C11 MMD VMD motion & facial parser with cubic Bezier interpolation. */
#ifndef C2_VMD_H
#define C2_VMD_H

#include "c2_pack.h"
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct C2VmdBoneKey {
    uint32_t frame;
    float pos[3]; /* RH meters */
    float rot[4]; /* RH quat xyzw */
    uint8_t interp[16]; /* X(4), Y(4), Z(4), R(4): x1,y1,x2,y2 in [0..127] */
} C2VmdBoneKey;

typedef struct C2VmdBoneTrack {
    int32_t bone_idx;
    uint32_t key_offset;
    uint32_t key_count;
} C2VmdBoneTrack;

typedef struct C2VmdMorphKey {
    uint32_t frame;
    float weight;
} C2VmdMorphKey;

typedef struct C2VmdMorphTrack {
    int32_t morph_idx;
    uint32_t key_offset;
    uint32_t key_count;
} C2VmdMorphTrack;

typedef struct C2Vmd {
    C2VmdBoneTrack *bone_tracks;
    uint32_t n_bone_tracks;
    C2VmdBoneKey *bone_keys;
    uint32_t n_bone_keys;

    C2VmdMorphTrack *morph_tracks;
    uint32_t n_morph_tracks;
    C2VmdMorphKey *morph_keys;
    uint32_t n_morph_keys;

    uint32_t max_frame;
    float duration; /* seconds at 30 fps */
} C2Vmd;

/* Load body VMD and optional separate facial VMD (fac_buf may be NULL).
 * scale_m is the PMX-to-meters scale (0.08f). */
int c2_vmd_load(C2Vmd *vmd, const C2Pack *pk,
                const uint8_t *body_buf, size_t body_len,
                const uint8_t *fac_buf, size_t fac_len,
                float scale_m, char *err, size_t errlen);
void c2_vmd_free(C2Vmd *vmd);

/* Sample VMD at time_sec into bone local pos[nb*3], bone local rot[nb*4], and morph_w[nm]. */
void c2_vmd_sample(const C2Vmd *vmd, float time_sec,
                   float *bone_pos, float *bone_rot, uint32_t n_bones,
                   float *morph_w, uint32_t n_morphs);

#ifdef __cplusplus
}
#endif
#endif /* C2_VMD_H */
