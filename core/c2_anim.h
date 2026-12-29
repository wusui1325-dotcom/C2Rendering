/* c2_anim.h: Skeleton posing, Append-Rotate/Move, Foot IK, Procedural Poses, Blink & Eye Gaze. */
#ifndef C2_ANIM_H
#define C2_ANIM_H

#include "c2_pack.h"
#include "c2_vmd.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct C2AnimState {
    uint32_t n_bones;
    uint32_t n_morphs;

    /* Per-bone local pose (RH meters & xyzw quat) */
    float *local_pos;   /* n_bones * 3 */
    float *local_rot;   /* n_bones * 4 */
    /* Per-bone combined rotation/pos after append-grant */
    float *eff_pos;     /* n_bones * 3 */
    float *eff_rot;     /* n_bones * 4 */
    /* World matrices (column-major 16 floats) and skin matrices (world * inv_bind) */
    float *world_mat;   /* n_bones * 16 */
    float *skin_mat;    /* n_bones * 16 */
    /* Morph weights [0..1] */
    float *morph_w;     /* n_morphs */

    /* Eye gaze & blink state */
    float blink_timer;
    float blink_phase;
    float blink_dur;
    float blink_weight;
    float eye_yaw;
    float eye_pitch;
    float head_yaw;
    float head_pitch;

    /* Options */
    int enable_ik;
    int enable_blink;
    int enable_eye_look;
    int enable_head_look;
    int expr_preset; /* 0=follow, 1=bright smile, 2=wink, 3=surprise, 4=soft smile */
} C2AnimState;

int  c2_anim_init(C2AnimState *st, const C2Pack *pk);
void c2_anim_free(C2AnimState *st);
void c2_anim_trigger_blink(C2AnimState *st);

/* Evaluate local pose (mode 0=Idle, 1=Showcase, 2=VMD), run FK + IK + Append.
 * cam_pos is world-space camera position for eye/head tracking. */
void c2_anim_evaluate(C2AnimState *st, const C2Pack *pk, const C2Vmd *vmd,
                      int motion_mode, float time_sec, float dt,
                      const float cam_pos[3]);

/* Recompute world_mat for after-physics bones and bake final skin_mat[n_bones*16]. */
void c2_anim_finalize_skin(C2AnimState *st, const C2Pack *pk);

#ifdef __cplusplus
}
#endif
#endif /* C2_ANIM_H */
