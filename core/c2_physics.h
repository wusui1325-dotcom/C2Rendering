/* c2_physics.h: Pure C11 XPBD cloth, hair, skirt & ribbon physics with multi-shape anti-clipping. */
#ifndef C2_PHYSICS_H
#define C2_PHYSICS_H

#include "c2_pack.h"
#include "c2_anim.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct C2WorldCol {
    uint8_t shape;
    uint8_t group;
    uint16_t col_mask;
    float p0[3];
    float p1[3];     /* capsule B or box half-extents */
    float rot[9];    /* box world 3x3 rotation (column-major cols 0,1,2) */
    float radius;
    float aabb_min[3];
    float aabb_max[3];
} C2WorldCol;

typedef struct C2Physics {
    uint32_t n_nodes;
    uint32_t n_cols;
    uint32_t n_links;

    float *pos;      /* n_nodes * 3: current tip world pos */
    float *prev_pos; /* n_nodes * 3: previous substep tip world pos */
    float *head_pos; /* n_nodes * 3: current head world pos */
    float *rest_w;   /* n_nodes * 3: animated rest world dir */
    uint8_t *is_phys_bone; /* pk->n_bones: 1 if driven by physics */
    C2WorldCol *wcols;     /* n_cols */

    int initialized;
    int enabled;
    float wind_phase;
    float accum;
} C2Physics;

int  c2_phys_init(C2Physics *ph, const C2Pack *pk);
void c2_phys_free(C2Physics *ph);

/* Reset physics particles to current animated pose and run preroll settling steps. */
void c2_phys_reset(C2Physics *ph, const C2Pack *pk, C2AnimState *anim, int preroll_steps);

/* Advance physics by dt seconds (substepped) and bake solved transforms into anim->world_mat. */
void c2_phys_step(C2Physics *ph, const C2Pack *pk, C2AnimState *anim, float dt, float breeze_amp);

#ifdef __cplusplus
}
#endif
#endif /* C2_PHYSICS_H */
