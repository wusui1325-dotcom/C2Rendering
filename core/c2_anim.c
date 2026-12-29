/* c2_anim.c: Pure C11 MMD skeleton FK, Append-Rotate/Move, CCD Foot IK, and Natural Poses. */
#include "c2_anim.h"
#include "c2_math.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define DEG2RAD(d) ((d) * (float)(M_PI / 180.0))

int c2_anim_init(C2AnimState *st, const C2Pack *pk) {
    memset(st, 0, sizeof(*st));
    if (!pk || !pk->hdr) return -1;
    uint32_t nb = pk->hdr->n_bones;
    uint32_t nm = pk->hdr->n_morphs;
    st->n_bones = nb;
    st->n_morphs = nm;
    st->local_pos = (float *)calloc((size_t)(nb > 0 ? nb : 1) * 3, sizeof(float));
    st->local_rot = (float *)calloc((size_t)(nb > 0 ? nb : 1) * 4, sizeof(float));
    st->eff_pos   = (float *)calloc((size_t)(nb > 0 ? nb : 1) * 3, sizeof(float));
    st->eff_rot   = (float *)calloc((size_t)(nb > 0 ? nb : 1) * 4, sizeof(float));
    st->world_mat = (float *)calloc((size_t)(nb > 0 ? nb : 1) * 16, sizeof(float));
    st->skin_mat  = (float *)calloc((size_t)(nb > 0 ? nb : 1) * 16, sizeof(float));
    st->morph_w   = (float *)calloc((size_t)(nm > 0 ? nm : 1), sizeof(float));
    if (!st->local_pos || !st->local_rot || !st->eff_pos || !st->eff_rot ||
        !st->world_mat || !st->skin_mat || !st->morph_w) {
        c2_anim_free(st);
        return -2;
    }
    for (uint32_t i = 0; i < nb; i++) {
        q4_id(st->local_rot + i * 4);
        q4_id(st->eff_rot + i * 4);
        m4_id(st->world_mat + i * 16);
        m4_id(st->skin_mat + i * 16);
    }
    st->blink_timer = 2.6f;
    st->blink_dur = 0.16f;
    st->enable_ik = 1;
    st->enable_blink = 1;
    st->enable_eye_look = 1;
    st->enable_head_look = 0;
    st->expr_preset = 0;
    return 0;
}

void c2_anim_free(C2AnimState *st) {
    if (!st) return;
    free(st->local_pos);
    free(st->local_rot);
    free(st->eff_pos);
    free(st->eff_rot);
    free(st->world_mat);
    free(st->skin_mat);
    free(st->morph_w);
    memset(st, 0, sizeof(*st));
}

void c2_anim_trigger_blink(C2AnimState *st) {
    if (!st) return;
    st->blink_timer = 0.0f;
    st->blink_phase = 0.001f;
    st->blink_dur = 0.15f;
}

static void add_std_rot(C2AnimState *st, const C2Pack *pk, C2StdBone sid, float rx, float ry, float rz) {
    int bi = pk->std_bone[sid];
    if (bi < 0 || (uint32_t)bi >= st->n_bones) return;
    float q[4], cur[4];
    q4_euler_yxz(q, rx, ry, rz);
    q4_copy(cur, st->local_rot + (size_t)bi * 4);
    q4_mul(st->local_rot + (size_t)bi * 4, cur, q);
    q4_norm(st->local_rot + (size_t)bi * 4, st->local_rot + (size_t)bi * 4);
}

static void add_std_pos(C2AnimState *st, const C2Pack *pk, C2StdBone sid, float tx, float ty, float tz) {
    int bi = pk->std_bone[sid];
    if (bi < 0 || (uint32_t)bi >= st->n_bones) return;
    float *p = st->local_pos + (size_t)bi * 3;
    p[0] += tx; p[1] += ty; p[2] += tz;
}

static void curl_fingers(C2AnimState *st, const C2Pack *pk, int is_left, float strength) {
    /* In RH GL space (+X=left, +Y=up, +Z=front):
     * Left hand fingers point along (+X, -Y); curling fingers inward toward palm rotates around -Z and slightly -Y.
     * Right hand fingers point along (-X, -Y); curling fingers inward toward palm rotates around +Z and slightly +Y. */
    float sgn = is_left ? -1.0f : 1.0f;
    const C2StdBone base = is_left ? C2_STD_THUMB_L0 : C2_STD_THUMB_R0;
    /* Thumb: subtle natural opposition */
    add_std_rot(st, pk, (C2StdBone)(base + 0), DEG2RAD(6.0f * strength), DEG2RAD(sgn * 14.0f * strength), DEG2RAD(sgn * 10.0f * strength));
    add_std_rot(st, pk, (C2StdBone)(base + 1), DEG2RAD(4.0f * strength), DEG2RAD(sgn * 10.0f * strength), DEG2RAD(sgn * 12.0f * strength));
    add_std_rot(st, pk, (C2StdBone)(base + 2), 0.0f, 0.0f, DEG2RAD(sgn * 10.0f * strength));

    /* Index, Middle, Ring, Pinky: progressive natural anime finger curl */
    static const float f_scale[4] = { 0.75f, 1.00f, 1.18f, 1.32f };
    for (int f = 0; f < 4; f++) {
        float k = f_scale[f] * strength;
        C2StdBone f0 = (C2StdBone)(base + 3 + f * 3);
        add_std_rot(st, pk, (C2StdBone)(f0 + 0), 0.0f, DEG2RAD(sgn * 2.0f * k), DEG2RAD(sgn * 14.0f * k));
        add_std_rot(st, pk, (C2StdBone)(f0 + 1), 0.0f, 0.0f,                    DEG2RAD(sgn * 22.0f * k));
        add_std_rot(st, pk, (C2StdBone)(f0 + 2), 0.0f, 0.0f,                    DEG2RAD(sgn * 14.0f * k));
    }
}

static void apply_natural_idle(C2AnimState *st, const C2Pack *pk, float t) {
    /* Auto-adapt arm drop angle to each model's measured rest arm slope (usually -35 to -40 deg).
     * Target relaxed hanging angle: ~-72 deg from horizontal, keeping hands safely clear of hips/skirt! */
    float rest_slope = pk->hdr->arm_slope_rad; /* negative radians, e.g. -0.68 */
    float target_slope = DEG2RAD(-65.0f);
    float drop = c2_clampf(rest_slope - target_slope, DEG2RAD(12.0f), DEG2RAD(38.0f));

    float breath = sinf(t * 1.45f);
    float sway   = sinf(t * 0.62f);
    float sway2  = sinf(t * 0.95f + 1.1f);

    /* Gentle contrapposto weight shift & breathing */
    add_std_pos(st, pk, C2_STD_CENTER, sway * 0.008f, breath * 0.0035f - 0.004f, 0.0f);
    add_std_rot(st, pk, C2_STD_LOWER,  DEG2RAD(1.2f), DEG2RAD(-3.5f + sway * 1.2f), DEG2RAD(1.4f + sway * 0.8f));
    add_std_rot(st, pk, C2_STD_UPPER,  DEG2RAD(-1.5f + breath * 1.3f), DEG2RAD(2.5f - sway * 0.8f), DEG2RAD(-1.2f - sway * 0.5f));
    add_std_rot(st, pk, C2_STD_UPPER2, DEG2RAD(-0.8f + breath * 1.4f), DEG2RAD(1.8f), DEG2RAD(-0.4f));
    add_std_rot(st, pk, C2_STD_NECK,   DEG2RAD(1.0f - breath * 0.8f), DEG2RAD(1.2f + sway2 * 1.0f), DEG2RAD(1.2f));
    add_std_rot(st, pk, C2_STD_HEAD,   DEG2RAD(1.8f - breath * 1.0f), DEG2RAD(2.2f + sway2 * 1.5f), DEG2RAD(2.0f + sway * 0.8f));

    /* Relaxed shoulders & arms:
     * Left arm (+X): negative Z lowers arm; negative Y swings arm forward (+Z).
     * Right arm (-X): positive Z lowers arm; positive Y swings arm forward (+Z). */
    add_std_rot(st, pk, C2_STD_SHOULDER_L, 0.0f, DEG2RAD(-2.0f), DEG2RAD(-3.0f - breath * 0.9f));
    add_std_rot(st, pk, C2_STD_SHOULDER_R, 0.0f, DEG2RAD( 2.0f), DEG2RAD( 3.0f + breath * 0.9f));

    add_std_rot(st, pk, C2_STD_ARM_L, DEG2RAD(3.0f), DEG2RAD(-4.5f + sway * 1.2f), -(drop + DEG2RAD(breath * 1.1f)));
    add_std_rot(st, pk, C2_STD_ARM_R, DEG2RAD(3.0f), DEG2RAD( 4.5f + sway * 1.2f),  (drop + DEG2RAD(breath * 1.1f)));

    /* Natural soft elbow flexion forward-inward (zero mannequin stiffness!) */
    add_std_rot(st, pk, C2_STD_ELBOW_L, DEG2RAD(-4.0f), DEG2RAD(-15.0f - breath * 1.2f), DEG2RAD(-3.0f));
    add_std_rot(st, pk, C2_STD_ELBOW_R, DEG2RAD(-4.0f), DEG2RAD( 15.0f + breath * 1.2f), DEG2RAD( 3.0f));

    /* Delicate relaxed wrists & fingers */
    add_std_rot(st, pk, C2_STD_WRIST_L, DEG2RAD(4.0f), DEG2RAD(-4.0f), DEG2RAD( 6.0f));
    add_std_rot(st, pk, C2_STD_WRIST_R, DEG2RAD(4.0f), DEG2RAD( 4.0f), DEG2RAD(-6.0f));
    curl_fingers(st, pk, 1, 0.95f);
    curl_fingers(st, pk, 0, 0.95f);

    /* Subtle natural stance: right foot slightly forward-outward, feet firmly planted */
    add_std_pos(st, pk, C2_STD_IK_LEG_L,  0.012f, 0.0f, -0.015f);
    add_std_pos(st, pk, C2_STD_IK_LEG_R, -0.012f, 0.0f,  0.018f);
    add_std_rot(st, pk, C2_STD_IK_LEG_L, 0.0f, DEG2RAD( 5.0f), 0.0f);
    add_std_rot(st, pk, C2_STD_IK_LEG_R, 0.0f, DEG2RAD(-6.0f), 0.0f);
}

static void apply_graceful_showcase(C2AnimState *st, const C2Pack *pk, float t) {
    /* Graceful anime heroine/idol showcase pose (verified RH axes, ZERO crane-arm!).
     * Left arm softly poised beside waist/skirt; right arm gracefully lifted near collarbone/chest. */
    float rest_slope = pk->hdr->arm_slope_rad;
    float drop_base = c2_clampf(rest_slope - DEG2RAD(-70.0f), DEG2RAD(16.0f), DEG2RAD(42.0f));

    float breath = sinf(t * 1.5f);
    float groove = sinf(t * 0.85f);
    float micro  = cosf(t * 1.15f);

    /* Elegant S-curve contrapposto torso */
    add_std_pos(st, pk, C2_STD_CENTER, 0.014f + groove * 0.012f, -0.008f + breath * 0.004f, 0.006f);
    add_std_rot(st, pk, C2_STD_LOWER,  DEG2RAD(2.0f),  DEG2RAD(-9.0f + groove * 2.5f), DEG2RAD( 2.8f + groove * 1.0f));
    add_std_rot(st, pk, C2_STD_UPPER,  DEG2RAD(-2.5f + breath * 1.6f), DEG2RAD( 6.5f - groove * 1.5f), DEG2RAD(-2.2f));
    add_std_rot(st, pk, C2_STD_UPPER2, DEG2RAD(-1.8f + breath * 1.5f), DEG2RAD( 5.5f), DEG2RAD(-1.4f));
    add_std_rot(st, pk, C2_STD_NECK,   DEG2RAD( 2.0f - breath * 0.8f), DEG2RAD(-2.0f + micro * 1.5f), DEG2RAD( 2.0f));
    add_std_rot(st, pk, C2_STD_HEAD,   DEG2RAD( 2.5f - breath * 1.0f), DEG2RAD(-4.0f + micro * 2.0f), DEG2RAD( 3.5f + groove * 1.2f));

    /* Left arm (viewer's right): softly lowered & slightly arched outward so sleeve/ribbon flows cleanly */
    add_std_rot(st, pk, C2_STD_SHOULDER_L, 0.0f, DEG2RAD(-3.0f), DEG2RAD(-3.5f - breath * 0.8f));
    add_std_rot(st, pk, C2_STD_ARM_L,      DEG2RAD(5.0f), DEG2RAD(-8.0f + groove * 2.5f), -(drop_base - DEG2RAD(5.0f) + DEG2RAD(breath * 1.2f)));
    add_std_rot(st, pk, C2_STD_ELBOW_L,    DEG2RAD(-6.0f), DEG2RAD(-26.0f - groove * 3.0f), DEG2RAD(-4.0f));
    add_std_rot(st, pk, C2_STD_WRIST_L,    DEG2RAD(8.0f), DEG2RAD(-8.0f), DEG2RAD(12.0f + micro * 2.0f));

    /* Right arm (viewer's left): gracefully curved forward & up toward collarbone/heart!
     * Right upper arm starts along (-X, -Y).
     * +Z lowers arm slightly, +Y swings arm forward toward +Z, +X tilts inward/up.
     * Right elbow: +Y bends forearm cleanly FORWARD-INWARD toward chest (NOT downward!). */
    add_std_rot(st, pk, C2_STD_SHOULDER_R, 0.0f, DEG2RAD(5.0f), DEG2RAD(2.0f + breath * 1.0f));
    add_std_rot(st, pk, C2_STD_ARM_R,      DEG2RAD(-14.0f), DEG2RAD(24.0f + groove * 2.5f), (drop_base - DEG2RAD(14.0f) - DEG2RAD(breath * 1.5f)));
    add_std_rot(st, pk, C2_STD_ELBOW_R,    DEG2RAD(-18.0f), DEG2RAD(68.0f + micro * 3.5f), DEG2RAD(-12.0f));
    add_std_rot(st, pk, C2_STD_WRIST_R,    DEG2RAD(12.0f),  DEG2RAD(10.0f), DEG2RAD(-14.0f - micro * 2.5f));

    curl_fingers(st, pk, 1, 0.85f);
    curl_fingers(st, pk, 0, 1.10f);

    /* Poised runway stance */
    add_std_pos(st, pk, C2_STD_IK_LEG_L,  0.020f, 0.0f, -0.032f);
    add_std_pos(st, pk, C2_STD_IK_LEG_R, -0.018f, 0.0f,  0.036f);
    add_std_rot(st, pk, C2_STD_IK_LEG_L, 0.0f, DEG2RAD( 8.0f), 0.0f);
    add_std_rot(st, pk, C2_STD_IK_LEG_R, 0.0f, DEG2RAD(-10.0f), 0.0f);
}

static void update_fk_one(C2AnimState *st, const C2Pack *pk, int bi, int apply_append) {
    const C2Bone *b = &pk->bones[bi];
    float rot[4], pos[3];
    q4_copy(rot, st->local_rot + (size_t)bi * 4);
    v3_copy(pos, st->local_pos + (size_t)bi * 3);

    if (apply_append && (b->flags & (C2_BONE_APPEND_ROT | C2_BONE_APPEND_MOVE)) &&
        b->grant_parent >= 0 && (uint32_t)b->grant_parent < st->n_bones) {
        int gp = b->grant_parent;
        float rate = b->grant_rate;
        if (b->flags & C2_BONE_APPEND_ROT) {
            float gq[4], idq[4], scaled[4];
            q4_id(idq);
            const float *src_q = (b->flags & C2_BONE_APPEND_LOCAL)
                                 ? (st->local_rot + (size_t)gp * 4)
                                 : (st->eff_rot + (size_t)gp * 4);
            if (rate < 0.0f) {
                q4_conj(gq, src_q);
                q4_slerp(scaled, idq, gq, c2_clampf(-rate, 0.0f, 1.0f));
            } else {
                q4_slerp(scaled, idq, src_q, c2_clampf(rate, 0.0f, 1.0f));
            }
            float tmp[4];
            q4_mul(tmp, scaled, rot);
            q4_norm(rot, tmp);
        }
        if (b->flags & C2_BONE_APPEND_MOVE) {
            const float *src_p = (b->flags & C2_BONE_APPEND_LOCAL)
                                 ? (st->local_pos + (size_t)gp * 3)
                                 : (st->eff_pos + (size_t)gp * 3);
            pos[0] += src_p[0] * rate;
            pos[1] += src_p[1] * rate;
            pos[2] += src_p[2] * rate;
        }
    }

    q4_copy(st->eff_rot + (size_t)bi * 4, rot);
    v3_copy(st->eff_pos + (size_t)bi * 3, pos);

    float rel_pos[3];
    if (b->parent >= 0 && (uint32_t)b->parent < st->n_bones) {
        const C2Bone *pb = &pk->bones[b->parent];
        rel_pos[0] = (b->pos[0] - pb->pos[0]) + pos[0];
        rel_pos[1] = (b->pos[1] - pb->pos[1]) + pos[1];
        rel_pos[2] = (b->pos[2] - pb->pos[2]) + pos[2];
        float loc_m[16];
        m4_from_qt(loc_m, rot, rel_pos);
        m4_mul(st->world_mat + (size_t)bi * 16, st->world_mat + (size_t)b->parent * 16, loc_m);
    } else {
        rel_pos[0] = b->pos[0] + pos[0];
        rel_pos[1] = b->pos[1] + pos[1];
        rel_pos[2] = b->pos[2] + pos[2];
        m4_from_qt(st->world_mat + (size_t)bi * 16, rot, rel_pos);
    }
}

static void update_chain_fk(C2AnimState *st, const C2Pack *pk, int root_bi, int end_bi) {
    /* Recompute world_mat along ancestor path from root_bi down to end_bi */
    int chain[16];
    int n = 0;
    int cur = end_bi;
    while (cur >= 0 && n < 16) {
        chain[n++] = cur;
        if (cur == root_bi) break;
        cur = pk->bones[cur].parent;
    }
    for (int i = n - 1; i >= 0; i--) {
        update_fk_one(st, pk, chain[i], 0);
    }
}

static void extract_euler_xyz(const float q[4], float out[3]) {
    float x = q[0], y = q[1], z = q[2], w = q[3];
    float m00 = 1.0f - 2.0f*(y*y + z*z);
    float m10 = 2.0f*(x*y + w*z);
    float m20 = 2.0f*(x*z - w*y);
    float m21 = 2.0f*(y*z + w*x);
    float m22 = 1.0f - 2.0f*(x*x + y*y);
    float sy = c2_clampf(-m20, -1.0f, 1.0f);
    out[1] = asinf(sy);
    if (fabsf(sy) < 0.9999f) {
        out[0] = atan2f(m21, m22);
        out[2] = atan2f(m10, m00);
    } else {
        out[0] = atan2f(-2.0f*(y*z - w*x), 1.0f - 2.0f*(x*x + z*z));
        out[2] = 0.0f;
    }
}

static void euler_xyz_to_quat(float o[4], float rx, float ry, float rz) {
    float qx[4], qy[4], qz[4], tmp[4];
    q4_axis_angle(qx, 1.0f, 0.0f, 0.0f, rx);
    q4_axis_angle(qy, 0.0f, 1.0f, 0.0f, ry);
    q4_axis_angle(qz, 0.0f, 0.0f, 1.0f, rz);
    q4_mul(tmp, qz, qy);
    q4_mul(o, tmp, qx);
}

static void solve_all_ik(C2AnimState *st, const C2Pack *pk) {
    for (uint32_t i = 0; i < pk->hdr->n_ik; i++) {
        const C2Ik *ik = &pk->iks[i];
        if (ik->bone_idx < 0 || ik->target_idx < 0 || ik->link_count == 0) continue;
        float target_w[3] = {
            st->world_mat[ik->bone_idx * 16 + 12],
            st->world_mat[ik->bone_idx * 16 + 13],
            st->world_mat[ik->bone_idx * 16 + 14]
        };
        uint32_t loops = ik->loop_count > 40 ? 40 : ik->loop_count;
        float max_step = ik->limit_rad > 1e-4f ? ik->limit_rad : 1.0f;

        for (uint32_t it = 0; it < loops; it++) {
            float eff_w[3] = {
                st->world_mat[ik->target_idx * 16 + 12],
                st->world_mat[ik->target_idx * 16 + 13],
                st->world_mat[ik->target_idx * 16 + 14]
            };
            float d[3]; v3_sub(d, target_w, eff_w);
            if (v3_len2(d) < 1e-8f) break;

            for (uint32_t li = 0; li < ik->link_count; li++) {
                const C2IkLink *lk = &pk->ik_links[ik->link_offset + li];
                int bi = lk->bone_idx;
                if (bi < 0 || (uint32_t)bi >= st->n_bones) continue;

                const float *bm = st->world_mat + (size_t)bi * 16;
                float bp[3] = { bm[12], bm[13], bm[14] };
                float ep[3] = {
                    st->world_mat[ik->target_idx * 16 + 12],
                    st->world_mat[ik->target_idx * 16 + 13],
                    st->world_mat[ik->target_idx * 16 + 14]
                };

                /* Transform target & effector into bone's local space using transpose of rotation */
                float to_e[3], to_t[3];
                v3_sub(to_e, ep, bp);
                v3_sub(to_t, target_w, bp);

                float le[3] = {
                    bm[0]*to_e[0] + bm[1]*to_e[1] + bm[2]*to_e[2],
                    bm[4]*to_e[0] + bm[5]*to_e[1] + bm[6]*to_e[2],
                    bm[8]*to_e[0] + bm[9]*to_e[1] + bm[10]*to_e[2]
                };
                float lt[3] = {
                    bm[0]*to_t[0] + bm[1]*to_t[1] + bm[2]*to_t[2],
                    bm[4]*to_t[0] + bm[5]*to_t[1] + bm[6]*to_t[2],
                    bm[8]*to_t[0] + bm[9]*to_t[1] + bm[10]*to_t[2]
                };

                if (v3_norm(le, le) < 1e-6f || v3_norm(lt, lt) < 1e-6f) continue;
                float dot = c2_clampf(v3_dot(le, lt), -1.0f, 1.0f);
                float ang = acosf(dot);
                if (ang < 1e-5f) continue;
                if (ang > max_step) ang = max_step;

                float ax[3]; v3_cross(ax, le, lt);
                if (v3_norm(ax, ax) < 1e-6f) {
                    /* Anti-parallel fallback: bend knee along +X */
                    v3_set(ax, 1.0f, 0.0f, 0.0f);
                }

                float dq[4], cur[4], next[4];
                q4_axis_angle(dq, ax[0], ax[1], ax[2], ang);
                q4_copy(cur, st->local_rot + (size_t)bi * 4);
                q4_mul(next, cur, dq);
                q4_norm(next, next);

                if (lk->has_limit) {
                    float e[3];
                    extract_euler_xyz(next, e);
                    e[0] = c2_clampf(e[0], lk->limit_min[0], lk->limit_max[0]);
                    e[1] = c2_clampf(e[1], lk->limit_min[1], lk->limit_max[1]);
                    e[2] = c2_clampf(e[2], lk->limit_min[2], lk->limit_max[2]);
                    /* Prevent knee straight-lock on first iteration */
                    if (it == 0 && lk->limit_min[0] >= -0.01f && lk->limit_max[0] > 0.5f && e[0] < 0.02f) {
                        e[0] = 0.04f;
                    }
                    euler_xyz_to_quat(next, e[0], e[1], e[2]);
                }

                q4_copy(st->local_rot + (size_t)bi * 4, next);
                update_chain_fk(st, pk, bi, ik->target_idx);
            }
        }
    }
}

static void update_blink_and_expr(C2AnimState *st, const C2Pack *pk, int motion_mode, float dt) {
    if (st->enable_blink) {
        if (st->blink_phase > 0.0f) {
            st->blink_phase += dt / (st->blink_dur > 0.05f ? st->blink_dur : 0.15f);
            if (st->blink_phase >= 1.0f) {
                st->blink_phase = 0.0f;
                st->blink_weight = 0.0f;
                /* Deterministic pseudo-organic interval 2.6..5.2s */
                static uint32_t rng = 0x5A17B321u;
                rng = rng * 1664525u + 1013904223u;
                float u = (float)(rng & 0xFFFFu) / 65535.0f;
                st->blink_timer = 2.6f + u * 2.6f;
            } else {
                float p = st->blink_phase;
                float w = (p < 0.42f) ? (p / 0.42f) : ((1.0f - p) / 0.58f);
                st->blink_weight = w * w * (3.0f - 2.0f * w);
            }
        } else {
            st->blink_timer -= dt;
            if (st->blink_timer <= 0.0f) {
                st->blink_phase = 0.001f;
                st->blink_dur = 0.15f;
            }
            st->blink_weight = 0.0f;
        }
    } else {
        st->blink_weight = 0.0f;
    }

    int mi_blink = pk->std_morph[C2_MORPH_BLINK];
    if (st->expr_preset == 0) {
        if (motion_mode != 2 && mi_blink >= 0) {
            st->morph_w[mi_blink] = fmaxf(st->morph_w[mi_blink], st->blink_weight);
        }
        /* Subtle serene default mouth in idle/showcase */
        if (motion_mode != 2 && pk->std_morph[C2_MORPH_MOUTH_SOFT] >= 0) {
            st->morph_w[pk->std_morph[C2_MORPH_MOUTH_SOFT]] = 0.22f;
        }
    } else {
        memset(st->morph_w, 0, st->n_morphs * sizeof(float));
        if (st->expr_preset == 1) { /* Bright Smile */
            if (pk->std_morph[C2_MORPH_SMILE_EYE] >= 0)   st->morph_w[pk->std_morph[C2_MORPH_SMILE_EYE]] = 0.65f;
            if (pk->std_morph[C2_MORPH_MOUTH_SMILE] >= 0) st->morph_w[pk->std_morph[C2_MORPH_MOUTH_SMILE]] = 0.85f;
            else if (pk->std_morph[C2_MORPH_MOUTH_A] >= 0) st->morph_w[pk->std_morph[C2_MORPH_MOUTH_A]] = 0.35f;
        } else if (st->expr_preset == 2) { /* Wink */
            if (pk->std_morph[C2_MORPH_BLINK_R] >= 0)      st->morph_w[pk->std_morph[C2_MORPH_BLINK_R]] = 1.0f;
            else if (pk->std_morph[C2_MORPH_BLINK_L] >= 0) st->morph_w[pk->std_morph[C2_MORPH_BLINK_L]] = 1.0f;
            if (pk->std_morph[C2_MORPH_MOUTH_SMILE] >= 0)  st->morph_w[pk->std_morph[C2_MORPH_MOUTH_SMILE]] = 0.55f;
        } else if (st->expr_preset == 3) { /* Surprised */
            if (pk->std_morph[C2_MORPH_SURPRISE_EYE] >= 0) st->morph_w[pk->std_morph[C2_MORPH_SURPRISE_EYE]] = 0.85f;
            if (pk->std_morph[C2_MORPH_MOUTH_O] >= 0)      st->morph_w[pk->std_morph[C2_MORPH_MOUTH_O]] = 0.55f;
        } else if (st->expr_preset == 4) { /* Soft Smile */
            if (pk->std_morph[C2_MORPH_MOUTH_SOFT] >= 0)   st->morph_w[pk->std_morph[C2_MORPH_MOUTH_SOFT]] = 0.60f;
            else if (pk->std_morph[C2_MORPH_MOUTH_SMILE] >= 0) st->morph_w[pk->std_morph[C2_MORPH_MOUTH_SMILE]] = 0.35f;
            if (mi_blink >= 0) st->morph_w[mi_blink] = st->blink_weight;
        }
    }
}

static void apply_eye_and_head_look(C2AnimState *st, const C2Pack *pk, const float cam_pos[3], float dt) {
    if (!cam_pos || (!st->enable_eye_look && !st->enable_head_look)) return;
    int head_bi = pk->std_bone[C2_STD_HEAD];
    if (head_bi < 0) return;

    float hp[3] = {
        st->world_mat[head_bi * 16 + 12],
        st->world_mat[head_bi * 16 + 13] + 0.06f,
        st->world_mat[head_bi * 16 + 14]
    };
    float to_cam[3];
    v3_sub(to_cam, cam_pos, hp);
    if (v3_norm(to_cam, to_cam) < 1e-4f) return;

    float yaw = atan2f(to_cam[0], to_cam[2]);
    float pitch = -asinf(c2_clampf(to_cam[1], -0.95f, 0.95f));
    /* Fade out tracking cleanly when camera orbits behind the character */
    float front_fade = c2_smoothstep(-0.15f, 0.35f, to_cam[2]);
    float tgt_ey = c2_clampf(yaw * 0.25f, DEG2RAD(-11.0f), DEG2RAD(11.0f)) * front_fade;
    float tgt_ep = c2_clampf(pitch * 0.22f, DEG2RAD(-7.0f), DEG2RAD(7.0f)) * front_fade;
    float tgt_hy = st->enable_head_look ? c2_clampf(yaw * 0.45f, DEG2RAD(-26.0f), DEG2RAD(26.0f)) * front_fade : 0.0f;
    float tgt_hp = st->enable_head_look ? c2_clampf(pitch * 0.35f, DEG2RAD(-16.0f), DEG2RAD(16.0f)) * front_fade : 0.0f;

    float alpha = 1.0f - expf(-8.0f * (dt > 0.0f ? dt : 0.016f));
    st->eye_yaw   += (tgt_ey - st->eye_yaw) * alpha;
    st->eye_pitch += (tgt_ep - st->eye_pitch) * alpha;
    st->head_yaw  += (tgt_hy - st->head_yaw) * alpha;
    st->head_pitch += (tgt_hp - st->head_pitch) * alpha;

    if (st->enable_head_look && (fabsf(st->head_yaw) > 1e-4f || fabsf(st->head_pitch) > 1e-4f)) {
        add_std_rot(st, pk, C2_STD_NECK, st->head_pitch * 0.35f, st->head_yaw * 0.35f, 0.0f);
        add_std_rot(st, pk, C2_STD_HEAD, st->head_pitch * 0.65f, st->head_yaw * 0.65f, 0.0f);
    }
    if (st->enable_eye_look && (fabsf(st->eye_yaw) > 1e-4f || fabsf(st->eye_pitch) > 1e-4f)) {
        add_std_rot(st, pk, C2_STD_EYE_L, st->eye_pitch, st->eye_yaw, 0.0f);
        add_std_rot(st, pk, C2_STD_EYE_R, st->eye_pitch, st->eye_yaw, 0.0f);
    }
}

void c2_anim_evaluate(C2AnimState *st, const C2Pack *pk, const C2Vmd *vmd,
                      int motion_mode, float time_sec, float dt,
                      const float cam_pos[3]) {
    if (!st || !pk || !pk->hdr) return;
    uint32_t nb = st->n_bones;
    memset(st->local_pos, 0, (size_t)nb * 3 * sizeof(float));
    for (uint32_t i = 0; i < nb; i++) q4_id(st->local_rot + (size_t)i * 4);
    memset(st->morph_w, 0, (size_t)st->n_morphs * sizeof(float));

    if (motion_mode == 2 && vmd && vmd->n_bone_tracks > 0) {
        c2_vmd_sample(vmd, time_sec, st->local_pos, st->local_rot, nb, st->morph_w, st->n_morphs);
    } else if (motion_mode == 1) {
        apply_graceful_showcase(st, pk, time_sec);
    } else {
        apply_natural_idle(st, pk, time_sec);
    }

    update_blink_and_expr(st, pk, motion_mode, dt);

    /* Pass 1: initial FK to get world head/IK target positions */
    for (uint32_t k = 0; k < nb; k++) {
        update_fk_one(st, pk, pk->bone_order[k], 0);
    }

    /* Eye & optional head look tracking */
    apply_eye_and_head_look(st, pk, cam_pos, dt);

    /* Pass 2: Foot IK */
    if (st->enable_ik && pk->hdr->n_ik > 0) {
        solve_all_ik(st, pk);
    }

    /* Pass 3: Full topological FK with Append Rotate & Append Move (handles 左足D, 補助, 捩!) */
    for (uint32_t k = 0; k < nb; k++) {
        update_fk_one(st, pk, pk->bone_order[k], 1);
    }
}

void c2_anim_finalize_skin(C2AnimState *st, const C2Pack *pk) {
    if (!st || !pk || !pk->hdr) return;
    uint32_t nb = st->n_bones;

    /* Re-evaluate any bones flagged AfterPhysics */
    for (uint32_t k = 0; k < pk->n_after_order; k++) {
        update_fk_one(st, pk, pk->after_order[k], 1);
    }

    /* Compute final GPU skin matrix = world_mat * translate(-rest_pos) */
    for (uint32_t i = 0; i < nb; i++) {
        const float *w = st->world_mat + (size_t)i * 16;
        const float *rp = pk->bones[i].pos;
        float *s = st->skin_mat + (size_t)i * 16;
        memcpy(s, w, 12 * sizeof(float));
        s[12] = w[12] - (w[0]*rp[0] + w[4]*rp[1] + w[8]*rp[2]);
        s[13] = w[13] - (w[1]*rp[0] + w[5]*rp[1] + w[9]*rp[2]);
        s[14] = w[14] - (w[2]*rp[0] + w[6]*rp[1] + w[10]*rp[2]);
        s[15] = 1.0f;
    }
}
