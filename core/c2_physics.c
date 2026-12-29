/* c2_physics.c: Pure C11 substepped XPBD hair/skirt/ribbon physics with multi-shape anti-clipping.
 * Features:
 *   - Sphere, Capsule, and Oriented-Box animated colliders with PMX group bitmask filtering
 *   - Continuous segment (midpoint + tip) collision projection to stop thin cloth cutting chords
 *   - Lateral cloth ring constraints (C2PhysLink) so pleated skirts move as a unified shell
 *   - Gravity-draped hair targeting (eliminates rest-pose horizontal wing splay!)
 *   - Cone angle limits, velocity clamping, floor contact, and minimal-twist bone baking
 */
#include "c2_physics.h"
#include "c2_math.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

int c2_phys_init(C2Physics *ph, const C2Pack *pk) {
    memset(ph, 0, sizeof(*ph));
    if (!pk || !pk->hdr) return -1;
    ph->n_nodes = pk->hdr->n_phys_nodes;
    ph->n_cols  = pk->hdr->n_colliders;
    ph->n_links = pk->hdr->n_phys_links;
    ph->enabled = 1;

    uint32_t nn = ph->n_nodes > 0 ? ph->n_nodes : 1;
    uint32_t nc = ph->n_cols  > 0 ? ph->n_cols  : 1;
    uint32_t nb = pk->hdr->n_bones > 0 ? pk->hdr->n_bones : 1;

    ph->pos      = (float *)calloc((size_t)nn * 3, sizeof(float));
    ph->prev_pos = (float *)calloc((size_t)nn * 3, sizeof(float));
    ph->head_pos = (float *)calloc((size_t)nn * 3, sizeof(float));
    ph->rest_w   = (float *)calloc((size_t)nn * 3, sizeof(float));
    ph->wcols    = (C2WorldCol *)calloc((size_t)nc, sizeof(C2WorldCol));
    ph->is_phys_bone = (uint8_t *)calloc((size_t)nb, 1);

    if (!ph->pos || !ph->prev_pos || !ph->head_pos || !ph->rest_w || !ph->wcols || !ph->is_phys_bone) {
        c2_phys_free(ph);
        return -2;
    }
    for (uint32_t i = 0; i < ph->n_nodes; i++) {
        int32_t bi = pk->phys_nodes[i].bone_idx;
        if (bi >= 0 && (uint32_t)bi < pk->hdr->n_bones) ph->is_phys_bone[bi] = 1;
    }
    return 0;
}

void c2_phys_free(C2Physics *ph) {
    if (!ph) return;
    free(ph->pos);
    free(ph->prev_pos);
    free(ph->head_pos);
    free(ph->rest_w);
    free(ph->wcols);
    free(ph->is_phys_bone);
    memset(ph, 0, sizeof(*ph));
}

static void update_world_colliders(C2Physics *ph, const C2Pack *pk, const C2AnimState *anim) {
    for (uint32_t i = 0; i < ph->n_cols; i++) {
        const C2Collider *c = &pk->colliders[i];
        C2WorldCol *wc = &ph->wcols[i];
        wc->shape    = c->shape;
        wc->group    = c->group;
        wc->col_mask = c->flags ? c->flags : 0xFFFFu;
        wc->radius   = c->radius;

        const float *bm = (c->bone_idx >= 0 && (uint32_t)c->bone_idx < anim->n_bones)
                          ? (anim->world_mat + (size_t)c->bone_idx * 16) : NULL;
        float idm[16];
        if (!bm) { m4_id(idm); bm = idm; }

        m4_xform_pt(wc->p0, bm, c->p0);
        if (c->shape == C2_COL_SPHERE) {
            v3_copy(wc->p1, wc->p0);
            for (int k = 0; k < 3; k++) {
                wc->aabb_min[k] = wc->p0[k] - wc->radius;
                wc->aabb_max[k] = wc->p0[k] + wc->radius;
            }
        } else if (c->shape == C2_COL_CAPSULE) {
            m4_xform_pt(wc->p1, bm, c->p1);
            for (int k = 0; k < 3; k++) {
                float lo = wc->p0[k] < wc->p1[k] ? wc->p0[k] : wc->p1[k];
                float hi = wc->p0[k] > wc->p1[k] ? wc->p0[k] : wc->p1[k];
                wc->aabb_min[k] = lo - wc->radius;
                wc->aabb_max[k] = hi + wc->radius;
            }
        } else { /* Oriented Box */
            v3_copy(wc->p1, c->p1); /* half-extents */
            float lm[16], wm[16], z3[3] = {0, 0, 0};
            m4_from_qt(lm, c->local_q, z3);
            m4_mul(wm, bm, lm);
            /* Extract normalized 3x3 columns */
            for (int col = 0; col < 3; col++) {
                float v[3] = { wm[col*4+0], wm[col*4+1], wm[col*4+2] };
                v3_norm(v, v);
                wc->rot[col*3+0] = v[0];
                wc->rot[col*3+1] = v[1];
                wc->rot[col*3+2] = v[2];
            }
            float r_bound = sqrtf(wc->p1[0]*wc->p1[0] + wc->p1[1]*wc->p1[1] + wc->p1[2]*wc->p1[2]) + wc->radius;
            for (int k = 0; k < 3; k++) {
                wc->aabb_min[k] = wc->p0[k] - r_bound;
                wc->aabb_max[k] = wc->p0[k] + r_bound;
            }
        }
    }
}

static int push_out_collider(float pt[3], float p_rad, const C2WorldCol *wc) {
    /* Fast AABB reject */
    if (pt[0] + p_rad < wc->aabb_min[0] || pt[0] - p_rad > wc->aabb_max[0] ||
        pt[1] + p_rad < wc->aabb_min[1] || pt[1] - p_rad > wc->aabb_max[1] ||
        pt[2] + p_rad < wc->aabb_min[2] || pt[2] - p_rad > wc->aabb_max[2]) {
        return 0;
    }

    if (wc->shape == C2_COL_SPHERE) {
        float d[3]; v3_sub(d, pt, wc->p0);
        float min_r = wc->radius + p_rad;
        float l2 = v3_len2(d);
        if (l2 < min_r * min_r) {
            float l = sqrtf(l2);
            if (l > 1e-6f) {
                float s = min_r / l;
                pt[0] = wc->p0[0] + d[0] * s;
                pt[1] = wc->p0[1] + d[1] * s;
                pt[2] = wc->p0[2] + d[2] * s;
            } else {
                pt[2] = wc->p0[2] + min_r;
            }
            return 1;
        }
        return 0;
    }

    if (wc->shape == C2_COL_CAPSULE) {
        float ab[3], ap[3];
        v3_sub(ab, wc->p1, wc->p0);
        v3_sub(ap, pt, wc->p0);
        float ab2 = v3_len2(ab);
        float t = ab2 > 1e-10f ? c2_clampf(v3_dot(ap, ab) / ab2, 0.0f, 1.0f) : 0.0f;
        float closest[3] = {
            wc->p0[0] + ab[0] * t,
            wc->p0[1] + ab[1] * t,
            wc->p0[2] + ab[2] * t
        };
        float d[3]; v3_sub(d, pt, closest);
        float min_r = wc->radius + p_rad;
        float l2 = v3_len2(d);
        if (l2 < min_r * min_r) {
            float l = sqrtf(l2);
            if (l > 1e-6f) {
                float s = min_r / l;
                pt[0] = closest[0] + d[0] * s;
                pt[1] = closest[1] + d[1] * s;
                pt[2] = closest[2] + d[2] * s;
            } else {
                pt[2] = closest[2] + min_r;
            }
            return 1;
        }
        return 0;
    }

    /* Oriented Box */
    float rel[3]; v3_sub(rel, pt, wc->p0);
    float loc[3] = {
        rel[0]*wc->rot[0] + rel[1]*wc->rot[1] + rel[2]*wc->rot[2],
        rel[0]*wc->rot[3] + rel[1]*wc->rot[4] + rel[2]*wc->rot[5],
        rel[0]*wc->rot[6] + rel[1]*wc->rot[7] + rel[2]*wc->rot[8]
    };
    float hx = wc->p1[0] + p_rad;
    float hy = wc->p1[1] + p_rad;
    float hz = wc->p1[2] + p_rad;
    if (fabsf(loc[0]) < hx && fabsf(loc[1]) < hy && fabsf(loc[2]) < hz) {
        float dx = hx - fabsf(loc[0]);
        float dy = hy - fabsf(loc[1]);
        float dz = hz - fabsf(loc[2]);
        if (dx <= dy && dx <= dz) loc[0] = loc[0] >= 0.0f ? hx : -hx;
        else if (dy <= dz)        loc[1] = loc[1] >= 0.0f ? hy : -hy;
        else                      loc[2] = loc[2] >= 0.0f ? hz : -hz;
        pt[0] = wc->p0[0] + wc->rot[0]*loc[0] + wc->rot[3]*loc[1] + wc->rot[6]*loc[2];
        pt[1] = wc->p0[1] + wc->rot[1]*loc[0] + wc->rot[4]*loc[1] + wc->rot[7]*loc[2];
        pt[2] = wc->p0[2] + wc->rot[2]*loc[0] + wc->rot[5]*loc[1] + wc->rot[8]*loc[2];
        return 1;
    }
    return 0;
}

static void compute_anchors_and_rest(C2Physics *ph, const C2Pack *pk, const C2AnimState *anim) {
    for (uint32_t i = 0; i < ph->n_nodes; i++) {
        const C2PhysNode *nd = &pk->phys_nodes[i];
        int32_t ab = nd->anchor_bone;
        const float *bm = (ab >= 0 && (uint32_t)ab < anim->n_bones)
                          ? (anim->world_mat + (size_t)ab * 16) : NULL;
        float idm[16];
        if (!bm) { m4_id(idm); bm = idm; }

        if (nd->parent_node < 0) {
            m4_xform_pt(ph->head_pos + (size_t)i * 3, bm, nd->bone_offset);
        } else {
            v3_copy(ph->head_pos + (size_t)i * 3, ph->pos + (size_t)nd->parent_node * 3);
        }
        float rw[3];
        m4_xform_dir(rw, bm, nd->rest_dir);
        if (v3_norm(rw, rw) < 1e-6f) { rw[0] = 0.0f; rw[1] = -1.0f; rw[2] = 0.0f; }
        v3_copy(ph->rest_w + (size_t)i * 3, rw);
    }
}

static void run_substep(C2Physics *ph, const C2Pack *pk, float dt_sub, float wind_x, float wind_z) {
    float dt2 = dt_sub * dt_sub;

    /* 1. Verlet integration + gravity + rest-pose recovery + gentle breeze */
    for (uint32_t i = 0; i < ph->n_nodes; i++) {
        const C2PhysNode *nd = &pk->phys_nodes[i];
        float *p  = ph->pos + (size_t)i * 3;
        float *pp = ph->prev_pos + (size_t)i * 3;
        const float *hd = ph->head_pos + (size_t)i * 3;
        const float *rw = ph->rest_w + (size_t)i * 3;

        float vel[3];
        v3_sub(vel, p, pp);
        /* Velocity cap prevents explosion on abrupt VMD jumps or teleports */
        float vlen = v3_len(vel);
        float max_v = 0.025f; /* max 2.5cm per 240Hz substep (~6 m/s) */
        if (vlen > max_v) {
            float sc = max_v / vlen;
            vel[0] *= sc; vel[1] *= sc; vel[2] *= sc;
        }
        float damp = 1.0f - nd->damping;
        v3_copy(pp, p);

        /* Acceleration: gravity + gentle spatial breeze */
        float ax = 0.0f, ay = -9.81f * nd->gravity_scale, az = 0.0f;
        if (nd->kind == C2_PHYS_HAIR || nd->kind == C2_PHYS_RIBBON || nd->kind == C2_PHYS_SKIRT) {
            float phase_off = sinf(p[0] * 5.0f + p[1] * 3.0f + ph->wind_phase);
            float wscale = (nd->kind == C2_PHYS_RIBBON) ? 1.25f : (nd->kind == C2_PHYS_HAIR ? 0.85f : 0.45f);
            ax += wind_x * wscale * (0.7f + 0.3f * phase_off);
            az += wind_z * wscale * (0.7f + 0.3f * phase_off);
        }

        p[0] += vel[0] * damp + ax * dt2;
        p[1] += vel[1] * damp + ay * dt2;
        p[2] += vel[2] * damp + az * dt2;

        /* Soft rest-pose recovery target:
         * For hair and ribbons with splayed/diagonal rest pose, blend target smoothly downward
         * so hair cascades gracefully and sleeve ribbons drape like silk instead of stiff wires! */
        float tgt_dir[3] = { rw[0], rw[1], rw[2] };
        if ((nd->kind == C2_PHYS_HAIR || nd->kind == C2_PHYS_RIBBON) && rw[1] > -0.88f) {
            float gain = (nd->kind == C2_PHYS_RIBBON) ? 1.15f : 1.05f;
            float max_m = (nd->kind == C2_PHYS_RIBBON) ? 0.92f : 0.88f;
            float down_mix = c2_clampf((rw[1] + 0.88f) * gain, 0.0f, max_m);
            tgt_dir[0] = rw[0] * (1.0f - down_mix * 0.78f);
            tgt_dir[1] = c2_lerpf(rw[1], -0.985f, down_mix);
            tgt_dir[2] = rw[2] * (1.0f - down_mix * 0.60f) - (nd->kind == C2_PHYS_HAIR ? down_mix * 0.06f : 0.0f);
            v3_norm(tgt_dir, tgt_dir);
        }
        float tgt[3] = {
            hd[0] + tgt_dir[0] * nd->rest_len,
            hd[1] + tgt_dir[1] * nd->rest_len,
            hd[2] + tgt_dir[2] * nd->rest_len
        };
        float k_pull = nd->stiffness;
        p[0] += (tgt[0] - p[0]) * k_pull;
        p[1] += (tgt[1] - p[1]) * k_pull;
        p[2] += (tgt[2] - p[2]) * k_pull;
    }

    /* 2. Multi-iteration XPBD constraint projection (distance + lateral cloth + cone + collision) */
    const int ITERS = 4;
    for (int it = 0; it < ITERS; it++) {
        /* 2a. Parent-child exact segment length + cone angle limit */
        for (uint32_t i = 0; i < ph->n_nodes; i++) {
            const C2PhysNode *nd = &pk->phys_nodes[i];
            float *p = ph->pos + (size_t)i * 3;
            float *hd = ph->head_pos + (size_t)i * 3;
            if (nd->parent_node >= 0) {
                v3_copy(hd, ph->pos + (size_t)nd->parent_node * 3);
            }

            float d[3]; v3_sub(d, p, hd);
            float l = v3_norm(d, d);
            if (l < 1e-6f) {
                v3_copy(d, ph->rest_w + (size_t)i * 3);
            }

            /* Cone limit around draped rest direction */
            const float *rw = ph->rest_w + (size_t)i * 3;
            float ref_d[3] = { rw[0], rw[1], rw[2] };
            float max_ang = nd->max_angle_rad;
            if ((nd->kind == C2_PHYS_HAIR || nd->kind == C2_PHYS_RIBBON) && rw[1] > -0.88f) {
                float gain = (nd->kind == C2_PHYS_RIBBON) ? 1.15f : 1.05f;
                float max_m = (nd->kind == C2_PHYS_RIBBON) ? 0.92f : 0.88f;
                float down_mix = c2_clampf((rw[1] + 0.88f) * gain, 0.0f, max_m);
                ref_d[0] = rw[0] * (1.0f - down_mix * 0.78f);
                ref_d[1] = c2_lerpf(rw[1], -0.985f, down_mix);
                ref_d[2] = rw[2] * (1.0f - down_mix * 0.60f) - (nd->kind == C2_PHYS_HAIR ? down_mix * 0.06f : 0.0f);
                v3_norm(ref_d, ref_d);
            }
            float cos_ang = c2_clampf(v3_dot(d, ref_d), -1.0f, 1.0f);
            float cos_lim = cosf(max_ang);
            if (cos_ang < cos_lim) {
                float ax[3]; v3_cross(ax, ref_d, d);
                if (v3_norm(ax, ax) > 1e-6f) {
                    float q[4];
                    q4_axis_angle(q, ax[0], ax[1], ax[2], max_ang);
                    q4_rot_v3(d, q, ref_d);
                    v3_norm(d, d);
                }
            }

            p[0] = hd[0] + d[0] * nd->rest_len;
            p[1] = hd[1] + d[1] * nd->rest_len;
            p[2] = hd[2] + d[2] * nd->rest_len;
        }

        /* 2b. Lateral cloth/skirt ring links (prevents skirt panels from separating or crossing!) */
        for (uint32_t li = 0; li < ph->n_links; li++) {
            const C2PhysLink *lk = &pk->phys_links[li];
            float *pa = ph->pos + (size_t)lk->a * 3;
            float *pb = ph->pos + (size_t)lk->b * 3;
            float d[3]; v3_sub(d, pb, pa);
            float dist = v3_len(d);
            if (dist < 1e-6f) continue;
            float min_d = lk->rest_dist * lk->min_ratio;
            float max_d = lk->rest_dist * lk->max_ratio;
            float target = dist < min_d ? min_d : (dist > max_d ? max_d : dist);
            if (fabsf(target - dist) > 1e-6f) {
                float corr = ((target - dist) / dist) * 0.5f * lk->stiffness;
                pa[0] -= d[0] * corr; pa[1] -= d[1] * corr; pa[2] -= d[2] * corr;
                pb[0] += d[0] * corr; pb[1] += d[1] * corr; pb[2] += d[2] * corr;
            }
        }

        /* 2c. Multi-shape collider anti-clipping (tip + segment midpoint) + floor plane */
        for (uint32_t i = 0; i < ph->n_nodes; i++) {
            const C2PhysNode *nd = &pk->phys_nodes[i];
            float *p  = ph->pos + (size_t)i * 3;
            const float *hd = ph->head_pos + (size_t)i * 3;
            uint16_t mask = nd->col_mask;
            float rad = nd->radius;

            if (mask != 0 && ph->n_cols > 0) {
                for (uint32_t ci = 0; ci < ph->n_cols; ci++) {
                    const C2WorldCol *wc = &ph->wcols[ci];
                    if ((mask & (uint16_t)(1u << wc->group)) == 0) continue;
                    if ((wc->col_mask & (uint16_t)(1u << nd->group)) == 0) continue;

                    /* Push tip out */
                    push_out_collider(p, rad, wc);

                    /* Push segment midpoint out (stops long skirt/ribbon segments cutting through thighs/arms!) */
                    if (nd->rest_len > 0.035f && (nd->kind == C2_PHYS_SKIRT || nd->kind == C2_PHYS_RIBBON || nd->kind == C2_PHYS_HAIR)) {
                        float mid[3] = {
                            (hd[0] + p[0]) * 0.5f,
                            (hd[1] + p[1]) * 0.5f,
                            (hd[2] + p[2]) * 0.5f
                        };
                        float mid_orig[3] = { mid[0], mid[1], mid[2] };
                        if (push_out_collider(mid, rad * 0.9f, wc)) {
                            p[0] += (mid[0] - mid_orig[0]) * 1.15f;
                            p[1] += (mid[1] - mid_orig[1]) * 1.15f;
                            p[2] += (mid[2] - mid_orig[2]) * 1.15f;
                        }
                    }
                }
            }

            /* Floor plane clearance */
            float min_y = rad + 0.008f;
            if (p[1] < min_y) p[1] = min_y;

            /* Re-enforce exact segment length after collision push */
            float d[3]; v3_sub(d, p, hd);
            if (v3_norm(d, d) > 1e-6f) {
                p[0] = hd[0] + d[0] * nd->rest_len;
                p[1] = hd[1] + d[1] * nd->rest_len;
                p[2] = hd[2] + d[2] * nd->rest_len;
            }
        }
    }
}

static void bake_physics_to_bones(const C2Physics *ph, const C2Pack *pk, C2AnimState *anim) {
    /* Bake solved tip directions back into bone world_mat in topological parent-before-child order */
    for (uint32_t i = 0; i < ph->n_nodes; i++) {
        const C2PhysNode *nd = &pk->phys_nodes[i];
        int32_t bi = nd->bone_idx;
        if (bi < 0 || (uint32_t)bi >= anim->n_bones) continue;

        int32_t pb = pk->bones[bi].parent;
        const float *pm = (pb >= 0 && (uint32_t)pb < anim->n_bones)
                          ? (anim->world_mat + (size_t)pb * 16) : NULL;
        float idm[16];
        if (!pm) { m4_id(idm); pm = idm; }

        /* Head world position strictly attached to solved parent bone */
        float head_w[3];
        m4_xform_pt(head_w, pm, nd->bone_offset);

        /* Rest direction transformed by parent bone rotation */
        float rest_dir_w[3];
        m4_xform_dir(rest_dir_w, pm, nd->rest_dir);
        if (v3_norm(rest_dir_w, rest_dir_w) < 1e-6f) {
            rest_dir_w[0] = 0.0f; rest_dir_w[1] = -1.0f; rest_dir_w[2] = 0.0f;
        }

        /* Solved direction */
        float cur_dir[3];
        v3_sub(cur_dir, ph->pos + (size_t)i * 3, head_w);
        if (v3_norm(cur_dir, cur_dir) < 1e-6f) v3_copy(cur_dir, rest_dir_w);

        /* Minimal-twist swing rotation from rest_dir_w to cur_dir */
        float q_swing[4], swing_m[16], z3[3] = {0, 0, 0};
        q4_from_to(q_swing, rest_dir_w, cur_dir);
        m4_from_qt(swing_m, q_swing, z3);

        /* Bone world rotation = swing_m * parent_rot, translation = head_w */
        float p_rot[16];
        memcpy(p_rot, pm, sizeof(p_rot));
        p_rot[12] = p_rot[13] = p_rot[14] = 0.0f; p_rot[15] = 1.0f;

        float *out_m = anim->world_mat + (size_t)bi * 16;
        m4_mul(out_m, swing_m, p_rot);
        out_m[12] = head_w[0];
        out_m[13] = head_w[1];
        out_m[14] = head_w[2];
        out_m[15] = 1.0f;
    }

    /* Propagate any non-physics child bones whose parent IS a physics bone (or descendant of one) */
    uint32_t nb = anim->n_bones;
    uint8_t *dirty = (uint8_t *)calloc(nb > 0 ? nb : 1, 1);
    if (!dirty) return;
    for (uint32_t i = 0; i < nb; i++) dirty[i] = ph->is_phys_bone[i];

    for (uint32_t k = 0; k < nb; k++) {
        int32_t bi = pk->bone_order[k];
        if (ph->is_phys_bone[bi]) continue;
        int32_t pb = pk->bones[bi].parent;
        if (pb >= 0 && (uint32_t)pb < nb && dirty[pb]) {
            const C2Bone *b = &pk->bones[bi];
            const C2Bone *p = &pk->bones[pb];
            float rel[3] = {
                (b->pos[0] - p->pos[0]) + anim->eff_pos[(size_t)bi * 3 + 0],
                (b->pos[1] - p->pos[1]) + anim->eff_pos[(size_t)bi * 3 + 1],
                (b->pos[2] - p->pos[2]) + anim->eff_pos[(size_t)bi * 3 + 2]
            };
            float loc_m[16];
            m4_from_qt(loc_m, anim->eff_rot + (size_t)bi * 4, rel);
            m4_mul(anim->world_mat + (size_t)bi * 16, anim->world_mat + (size_t)pb * 16, loc_m);
            dirty[bi] = 1;
        }
    }
    free(dirty);
}

void c2_phys_reset(C2Physics *ph, const C2Pack *pk, C2AnimState *anim, int preroll_steps) {
    if (!ph || !pk || !anim || ph->n_nodes == 0) return;
    update_world_colliders(ph, pk, anim);
    compute_anchors_and_rest(ph, pk, anim);

    /* Initialize particles to gravity-friendly starting positions */
    for (uint32_t i = 0; i < ph->n_nodes; i++) {
        const C2PhysNode *nd = &pk->phys_nodes[i];
        float *hd = ph->head_pos + (size_t)i * 3;
        if (nd->parent_node >= 0) {
            v3_copy(hd, ph->pos + (size_t)nd->parent_node * 3);
        }
        const float *rw = ph->rest_w + (size_t)i * 3;
        float dir[3] = { rw[0], rw[1], rw[2] };
        if ((nd->kind == C2_PHYS_HAIR || nd->kind == C2_PHYS_RIBBON) && rw[1] > -0.88f) {
            float gain = (nd->kind == C2_PHYS_RIBBON) ? 1.15f : 1.05f;
            float max_m = (nd->kind == C2_PHYS_RIBBON) ? 0.92f : 0.88f;
            float down_mix = c2_clampf((rw[1] + 0.88f) * gain, 0.0f, max_m);
            dir[0] = rw[0] * (1.0f - down_mix * 0.78f);
            dir[1] = c2_lerpf(rw[1], -0.985f, down_mix);
            dir[2] = rw[2] * (1.0f - down_mix * 0.60f) - (nd->kind == C2_PHYS_HAIR ? down_mix * 0.06f : 0.0f);
            v3_norm(dir, dir);
        }
        float *p = ph->pos + (size_t)i * 3;
        p[0] = hd[0] + dir[0] * nd->rest_len;
        p[1] = hd[1] + dir[1] * nd->rest_len;
        p[2] = hd[2] + dir[2] * nd->rest_len;
        v3_copy(ph->prev_pos + (size_t)i * 3, p);
    }

    ph->initialized = 1;
    ph->accum = 0.0f;

    if (ph->enabled && preroll_steps > 0) {
        const float dt_sub = 1.0f / 180.0f;
        for (int s = 0; s < preroll_steps; s++) {
            compute_anchors_and_rest(ph, pk, anim);
            run_substep(ph, pk, dt_sub, 0.0f, 0.0f);
        }
        /* Zero residual velocity after preroll settle */
        memcpy(ph->prev_pos, ph->pos, (size_t)ph->n_nodes * 3 * sizeof(float));
        bake_physics_to_bones(ph, pk, anim);
    }
}

void c2_phys_step(C2Physics *ph, const C2Pack *pk, C2AnimState *anim, float dt, float breeze_amp) {
    if (!ph || !pk || !anim || ph->n_nodes == 0 || !ph->enabled) return;
    if (!ph->initialized) {
        c2_phys_reset(ph, pk, anim, 48);
        return;
    }

    float clamped_dt = c2_clampf(dt, 0.0f, 0.05f);
    ph->wind_phase += clamped_dt * 2.1f;

    update_world_colliders(ph, pk, anim);
    compute_anchors_and_rest(ph, pk, anim);

    /* Fixed-timestep substeps for framerate-independent stability */
    const float dt_sub = 1.0f / 240.0f;
    ph->accum += clamped_dt;
    int max_steps = 8;
    int steps = 0;
    float wx = breeze_amp * (0.65f + 0.35f * sinf(ph->wind_phase * 0.7f));
    float wz = breeze_amp * 0.45f * cosf(ph->wind_phase * 0.53f);

    while (ph->accum >= dt_sub && steps < max_steps) {
        run_substep(ph, pk, dt_sub, wx, wz);
        ph->accum -= dt_sub;
        steps++;
    }
    if (steps == max_steps && ph->accum > dt_sub) ph->accum = 0.0f;
    if (steps == 0 && clamped_dt > 1e-5f) {
        run_substep(ph, pk, clamped_dt, wx, wz);
    }

    bake_physics_to_bones(ph, pk, anim);
}
