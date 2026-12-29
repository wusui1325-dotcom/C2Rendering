/* c2_vmd.c: Pure C11 MMD VMD parser with RH coordinate conversion and cubic Bezier sampling. */
#include "c2_vmd.h"
#include "c2_math.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint32_t rd_u32(const uint8_t *p) {
    uint32_t v; memcpy(&v, p, 4); return v;
}
static float rd_f32(const uint8_t *p) {
    float v; memcpy(&v, p, 4); return v;
}

typedef struct RawBoneRec {
    int32_t bone_idx;
    C2VmdBoneKey key;
} RawBoneRec;

typedef struct RawMorphRec {
    int32_t morph_idx;
    C2VmdMorphKey key;
} RawMorphRec;

static int cmp_bone_rec(const void *a, const void *b) {
    const RawBoneRec *ra = (const RawBoneRec *)a;
    const RawBoneRec *rb = (const RawBoneRec *)b;
    if (ra->bone_idx != rb->bone_idx) return ra->bone_idx < rb->bone_idx ? -1 : 1;
    if (ra->key.frame != rb->key.frame) return ra->key.frame < rb->key.frame ? -1 : 1;
    return 0;
}

static int cmp_morph_rec(const void *a, const void *b) {
    const RawMorphRec *ra = (const RawMorphRec *)a;
    const RawMorphRec *rb = (const RawMorphRec *)b;
    if (ra->morph_idx != rb->morph_idx) return ra->morph_idx < rb->morph_idx ? -1 : 1;
    if (ra->key.frame != rb->key.frame) return ra->key.frame < rb->key.frame ? -1 : 1;
    return 0;
}

static uint64_t hash_sjis15(const uint8_t *p) {
    size_t len = 0;
    while (len < 15 && p[len] != 0) len++;
    return c2_fnv1a64(p, len);
}

static int parse_one_vmd(const C2Pack *pk, const uint8_t *buf, size_t len, float scale_m,
                         RawBoneRec **b_arr, uint32_t *b_cnt, uint32_t *b_cap,
                         RawMorphRec **m_arr, uint32_t *m_cnt, uint32_t *m_cap,
                         uint32_t *max_frame, int read_bones, int read_morphs) {
    if (!buf || len < 54) return -1;
    if (memcmp(buf, "Vocaloid Motion Data", 20) != 0) return -2;
    size_t pos = 50;
    if (pos + 4 > len) return -3;
    uint32_t n_b = rd_u32(buf + pos); pos += 4;
    if (pos + (size_t)n_b * 111 > len) return -4;

    if (read_bones && n_b > 0) {
        if (*b_cnt + n_b > *b_cap) {
            uint32_t nc = *b_cnt + n_b;
            RawBoneRec *nr = (RawBoneRec *)realloc(*b_arr, nc * sizeof(RawBoneRec));
            if (!nr) return -5;
            *b_arr = nr; *b_cap = nc;
        }
        for (uint32_t i = 0; i < n_b; i++) {
            const uint8_t *r = buf + pos + (size_t)i * 111;
            uint64_t h = hash_sjis15(r);
            int bi = c2_pack_find_bone_hash(pk, h);
            if (bi < 0) continue;
            uint32_t fr = rd_u32(r + 15);
            if (fr > *max_frame) *max_frame = fr;
            float tx = rd_f32(r + 19) * scale_m;
            float ty = rd_f32(r + 23) * scale_m;
            float tz = -rd_f32(r + 27) * scale_m; /* PMX LH -> RH GL: negate Z */
            float qx = -rd_f32(r + 31);           /* q_gl = (-qx, -qy, +qz, +qw) */
            float qy = -rd_f32(r + 35);
            float qz =  rd_f32(r + 39);
            float qw =  rd_f32(r + 43);
            RawBoneRec rec;
            rec.bone_idx = bi;
            rec.key.frame = fr;
            rec.key.pos[0] = tx; rec.key.pos[1] = ty; rec.key.pos[2] = tz;
            float q[4] = {qx, qy, qz, qw};
            q4_norm(rec.key.rot, q);
            /* VMD interpolation matrix (64 bytes at r+47):
             * X: x1=p[0], y1=p[4], x2=p[8], y2=p[12]
             * Y: x1=p[1], y1=p[5], x2=p[9], y2=p[13]
             * Z: x1=p[2], y1=p[6], x2=p[10], y2=p[14]
             * R: x1=p[3], y1=p[7], x2=p[11], y2=p[15] */
            const uint8_t *ip = r + 47;
            for (int c = 0; c < 4; c++) {
                rec.key.interp[c*4 + 0] = ip[c + 0];
                rec.key.interp[c*4 + 1] = ip[c + 4];
                rec.key.interp[c*4 + 2] = ip[c + 8];
                rec.key.interp[c*4 + 3] = ip[c + 12];
            }
            (*b_arr)[(*b_cnt)++] = rec;
        }
    }
    pos += (size_t)n_b * 111;

    if (pos + 4 <= len) {
        uint32_t n_m = rd_u32(buf + pos); pos += 4;
        if (pos + (size_t)n_m * 23 <= len && read_morphs && n_m > 0) {
            if (*m_cnt + n_m > *m_cap) {
                uint32_t nc = *m_cnt + n_m;
                RawMorphRec *nr = (RawMorphRec *)realloc(*m_arr, nc * sizeof(RawMorphRec));
                if (!nr) return -6;
                *m_arr = nr; *m_cap = nc;
            }
            for (uint32_t i = 0; i < n_m; i++) {
                const uint8_t *r = buf + pos + (size_t)i * 23;
                uint64_t h = hash_sjis15(r);
                int mi = c2_pack_find_morph_hash(pk, h);
                if (mi < 0) continue;
                uint32_t fr = rd_u32(r + 15);
                if (fr > *max_frame) *max_frame = fr;
                RawMorphRec rec;
                rec.morph_idx = mi;
                rec.key.frame = fr;
                rec.key.weight = c2_clampf(rd_f32(r + 19), 0.0f, 1.0f);
                (*m_arr)[(*m_cnt)++] = rec;
            }
        }
    }
    return 0;
}

int c2_vmd_load(C2Vmd *vmd, const C2Pack *pk,
                const uint8_t *body_buf, size_t body_len,
                const uint8_t *fac_buf, size_t fac_len,
                float scale_m, char *err, size_t errlen) {
    memset(vmd, 0, sizeof(*vmd));
    if (!pk || !pk->hdr || !body_buf || body_len < 54) {
        if (err && errlen) snprintf(err, errlen, "Invalid VMD input");
        return -1;
    }

    RawBoneRec *b_arr = NULL; uint32_t b_cnt = 0, b_cap = 0;
    RawMorphRec *m_arr = NULL; uint32_t m_cnt = 0, m_cap = 0;
    uint32_t max_fr = 0;

    int rc = parse_one_vmd(pk, body_buf, body_len, scale_m,
                           &b_arr, &b_cnt, &b_cap, &m_arr, &m_cnt, &m_cap,
                           &max_fr, 1, fac_buf ? 0 : 1);
    if (rc != 0) {
        free(b_arr); free(m_arr);
        if (err && errlen) snprintf(err, errlen, "VMD parse error %d", rc);
        return rc;
    }
    if (fac_buf && fac_len >= 54) {
        parse_one_vmd(pk, fac_buf, fac_len, scale_m,
                      &b_arr, &b_cnt, &b_cap, &m_arr, &m_cnt, &m_cap,
                      &max_fr, 0, 1);
    }

    if (b_cnt > 0) {
        qsort(b_arr, b_cnt, sizeof(RawBoneRec), cmp_bone_rec);
        /* Count unique tracks and deduplicate same-frame keys */
        uint32_t nt = 0, nk = 0;
        for (uint32_t i = 0; i < b_cnt; i++) {
            if (i == 0 || b_arr[i].bone_idx != b_arr[i-1].bone_idx) nt++;
        }
        vmd->bone_tracks = (C2VmdBoneTrack *)malloc(nt * sizeof(C2VmdBoneTrack));
        vmd->bone_keys   = (C2VmdBoneKey *)malloc(b_cnt * sizeof(C2VmdBoneKey));
        if (!vmd->bone_tracks || !vmd->bone_keys) {
            free(b_arr); free(m_arr); c2_vmd_free(vmd); return -7;
        }
        uint32_t ti = 0;
        for (uint32_t i = 0; i < b_cnt; ) {
            int32_t bi = b_arr[i].bone_idx;
            uint32_t start = nk;
            while (i < b_cnt && b_arr[i].bone_idx == bi) {
                if (nk > start && vmd->bone_keys[nk - 1].frame == b_arr[i].key.frame) {
                    vmd->bone_keys[nk - 1] = b_arr[i].key;
                } else {
                    vmd->bone_keys[nk++] = b_arr[i].key;
                }
                i++;
            }
            vmd->bone_tracks[ti].bone_idx = bi;
            vmd->bone_tracks[ti].key_offset = start;
            vmd->bone_tracks[ti].key_count = nk - start;
            ti++;
        }
        vmd->n_bone_tracks = ti;
        vmd->n_bone_keys = nk;
    }

    if (m_cnt > 0) {
        qsort(m_arr, m_cnt, sizeof(RawMorphRec), cmp_morph_rec);
        uint32_t nt = 0, nk = 0;
        for (uint32_t i = 0; i < m_cnt; i++) {
            if (i == 0 || m_arr[i].morph_idx != m_arr[i-1].morph_idx) nt++;
        }
        vmd->morph_tracks = (C2VmdMorphTrack *)malloc(nt * sizeof(C2VmdMorphTrack));
        vmd->morph_keys   = (C2VmdMorphKey *)malloc(m_cnt * sizeof(C2VmdMorphKey));
        if (!vmd->morph_tracks || !vmd->morph_keys) {
            free(b_arr); free(m_arr); c2_vmd_free(vmd); return -8;
        }
        uint32_t ti = 0;
        for (uint32_t i = 0; i < m_cnt; ) {
            int32_t mi = m_arr[i].morph_idx;
            uint32_t start = nk;
            while (i < m_cnt && m_arr[i].morph_idx == mi) {
                if (nk > start && vmd->morph_keys[nk - 1].frame == m_arr[i].key.frame) {
                    vmd->morph_keys[nk - 1] = m_arr[i].key;
                } else {
                    vmd->morph_keys[nk++] = m_arr[i].key;
                }
                i++;
            }
            vmd->morph_tracks[ti].morph_idx = mi;
            vmd->morph_tracks[ti].key_offset = start;
            vmd->morph_tracks[ti].key_count = nk - start;
            ti++;
        }
        vmd->n_morph_tracks = ti;
        vmd->n_morph_keys = nk;
    }

    free(b_arr);
    free(m_arr);
    vmd->max_frame = max_fr;
    vmd->duration = (float)max_fr / 30.0f;
    return 0;
}

void c2_vmd_free(C2Vmd *vmd) {
    if (!vmd) return;
    free(vmd->bone_tracks);
    free(vmd->bone_keys);
    free(vmd->morph_tracks);
    free(vmd->morph_keys);
    memset(vmd, 0, sizeof(*vmd));
}

static float vmd_bezier(float x, uint8_t ix1, uint8_t iy1, uint8_t ix2, uint8_t iy2) {
    if (ix1 == iy1 && ix2 == iy2) return x;
    float x1 = (float)ix1 / 127.0f, y1 = (float)iy1 / 127.0f;
    float x2 = (float)ix2 / 127.0f, y2 = (float)iy2 / 127.0f;
    float t = x;
    for (int i = 0; i < 6; i++) {
        float u = 1.0f - t;
        float bx = 3.0f*u*u*t*x1 + 3.0f*u*t*t*x2 + t*t*t - x;
        float dx = 3.0f*u*u*x1 + 6.0f*u*t*(x2 - x1) + 3.0f*t*t*(1.0f - x2);
        if (fabsf(dx) < 1e-6f) break;
        t = c2_clampf(t - bx / dx, 0.0f, 1.0f);
    }
    float u = 1.0f - t;
    return 3.0f*u*u*t*y1 + 3.0f*u*t*t*y2 + t*t*t;
}

void c2_vmd_sample(const C2Vmd *vmd, float time_sec,
                   float *bone_pos, float *bone_rot, uint32_t n_bones,
                   float *morph_w, uint32_t n_morphs) {
    if (!vmd) return;
    float fr = time_sec * 30.0f;
    if (vmd->max_frame > 0) {
        fr = fmodf(fr, (float)vmd->max_frame);
        if (fr < 0.0f) fr += (float)vmd->max_frame;
    }

    for (uint32_t t = 0; t < vmd->n_bone_tracks; t++) {
        const C2VmdBoneTrack *tr = &vmd->bone_tracks[t];
        if (tr->bone_idx < 0 || (uint32_t)tr->bone_idx >= n_bones || tr->key_count == 0) continue;
        const C2VmdBoneKey *ks = vmd->bone_keys + tr->key_offset;
        uint32_t n = tr->key_count;
        float *dp = bone_pos + (size_t)tr->bone_idx * 3;
        float *dq = bone_rot + (size_t)tr->bone_idx * 4;

        if (n == 1 || fr <= (float)ks[0].frame) {
            v3_copy(dp, ks[0].pos);
            q4_copy(dq, ks[0].rot);
            continue;
        }
        if (fr >= (float)ks[n - 1].frame) {
            v3_copy(dp, ks[n - 1].pos);
            q4_copy(dq, ks[n - 1].rot);
            continue;
        }
        uint32_t lo = 0, hi = n - 1;
        while (lo + 1 < hi) {
            uint32_t mid = (lo + hi) >> 1;
            if ((float)ks[mid].frame <= fr) lo = mid; else hi = mid;
        }
        const C2VmdBoneKey *k0 = &ks[lo], *k1 = &ks[hi];
        float span = (float)(k1->frame - k0->frame);
        float s = span > 0.0f ? c2_clampf((fr - (float)k0->frame) / span, 0.0f, 1.0f) : 0.0f;
        const uint8_t *ip = k1->interp;
        float tx = vmd_bezier(s, ip[0], ip[1], ip[2], ip[3]);
        float ty = vmd_bezier(s, ip[4], ip[5], ip[6], ip[7]);
        float tz = vmd_bezier(s, ip[8], ip[9], ip[10], ip[11]);
        float tr_ = vmd_bezier(s, ip[12], ip[13], ip[14], ip[15]);
        dp[0] = c2_lerpf(k0->pos[0], k1->pos[0], tx);
        dp[1] = c2_lerpf(k0->pos[1], k1->pos[1], ty);
        dp[2] = c2_lerpf(k0->pos[2], k1->pos[2], tz);
        q4_slerp(dq, k0->rot, k1->rot, tr_);
    }

    for (uint32_t t = 0; t < vmd->n_morph_tracks; t++) {
        const C2VmdMorphTrack *tr = &vmd->morph_tracks[t];
        if (tr->morph_idx < 0 || (uint32_t)tr->morph_idx >= n_morphs || tr->key_count == 0) continue;
        const C2VmdMorphKey *ks = vmd->morph_keys + tr->key_offset;
        uint32_t n = tr->key_count;
        if (n == 1 || fr <= (float)ks[0].frame) {
            morph_w[tr->morph_idx] = ks[0].weight;
            continue;
        }
        if (fr >= (float)ks[n - 1].frame) {
            morph_w[tr->morph_idx] = ks[n - 1].weight;
            continue;
        }
        uint32_t lo = 0, hi = n - 1;
        while (lo + 1 < hi) {
            uint32_t mid = (lo + hi) >> 1;
            if ((float)ks[mid].frame <= fr) lo = mid; else hi = mid;
        }
        float span = (float)(ks[hi].frame - ks[lo].frame);
        float s = span > 0.0f ? c2_clampf((fr - (float)ks[lo].frame) / span, 0.0f, 1.0f) : 0.0f;
        morph_w[tr->morph_idx] = c2_lerpf(ks[lo].weight, ks[hi].weight, s);
    }
}
