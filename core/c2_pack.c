/* c2_pack.c: Zero-copy C2PACK02 loader with strict bounds checking and topological sort. */
#include "c2_pack.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void set_err(char *err, size_t n, const char *msg) {
    if (err && n) snprintf(err, n, "%s", msg);
}

static int check_slice(size_t total, uint32_t off, uint32_t count, size_t elem_sz) {
    if (count == 0) return 1;
    uint64_t end = (uint64_t)off + (uint64_t)count * (uint64_t)elem_sz;
    return end <= (uint64_t)total;
}

int c2_pack_load_mem(C2Pack *pk, uint8_t *buf, size_t len, int take_ownership, char *err, size_t errlen) {
    memset(pk, 0, sizeof(*pk));
    if (!buf || len < sizeof(C2PackHeader)) {
        set_err(err, errlen, "C2Pack buffer too small");
        return -1;
    }
    const C2PackHeader *h = (const C2PackHeader *)buf;
    if (memcmp(h->magic, C2_PACK_MAGIC, 8) != 0) {
        set_err(err, errlen, "Bad C2PACK02 magic");
        return -2;
    }
    if (h->version != C2_PACK_VERSION) {
        if (err && errlen) snprintf(err, errlen, "Unsupported C2Pack version %u", h->version);
        return -3;
    }
    if (!check_slice(len, h->off_verts,        h->n_verts,        sizeof(C2Vertex)) ||
        !check_slice(len, h->off_indices,      h->n_indices,      sizeof(uint32_t)) ||
        !check_slice(len, h->off_textures,     h->n_textures,     sizeof(C2Texture)) ||
        !check_slice(len, h->off_materials,    h->n_materials,    sizeof(C2Material)) ||
        !check_slice(len, h->off_bones,        h->n_bones,        sizeof(C2Bone)) ||
        !check_slice(len, h->off_ik,           h->n_ik,           sizeof(C2Ik)) ||
        !check_slice(len, h->off_ik_links,     h->n_ik_links,     sizeof(C2IkLink)) ||
        !check_slice(len, h->off_morphs,       h->n_morphs,       sizeof(C2Morph)) ||
        !check_slice(len, h->off_morph_deltas, h->n_morph_deltas, sizeof(C2MorphDelta)) ||
        !check_slice(len, h->off_colliders,    h->n_colliders,    sizeof(C2Collider)) ||
        !check_slice(len, h->off_phys_nodes,   h->n_phys_nodes,   sizeof(C2PhysNode)) ||
        !check_slice(len, h->off_phys_links,   h->n_phys_links,   sizeof(C2PhysLink))) {
        set_err(err, errlen, "C2Pack section out of bounds");
        return -4;
    }

    pk->raw = buf;
    pk->raw_size = len;
    pk->owns_raw = take_ownership;
    pk->hdr = h;
    pk->verts        = (const C2Vertex *)(buf + h->off_verts);
    pk->indices      = (const uint32_t *)(buf + h->off_indices);
    pk->textures     = (const C2Texture *)(buf + h->off_textures);
    pk->materials    = (const C2Material *)(buf + h->off_materials);
    pk->bones        = (const C2Bone *)(buf + h->off_bones);
    pk->iks          = (const C2Ik *)(buf + h->off_ik);
    pk->ik_links     = (const C2IkLink *)(buf + h->off_ik_links);
    pk->morphs       = (const C2Morph *)(buf + h->off_morphs);
    pk->morph_deltas = (const C2MorphDelta *)(buf + h->off_morph_deltas);
    pk->colliders    = (const C2Collider *)(buf + h->off_colliders);
    pk->phys_nodes   = (const C2PhysNode *)(buf + h->off_phys_nodes);
    pk->phys_links   = (const C2PhysLink *)(buf + h->off_phys_links);

    for (int i = 0; i < C2_STD_COUNT; i++) pk->std_bone[i] = -1;
    for (int i = 0; i < C2_MORPH_COUNT; i++) pk->std_morph[i] = -1;

    uint32_t nb = h->n_bones;
    pk->bone_order  = (int32_t *)malloc((nb > 0 ? nb : 1) * sizeof(int32_t));
    pk->after_order = (int32_t *)malloc((nb > 0 ? nb : 1) * sizeof(int32_t));
    if (!pk->bone_order || !pk->after_order) {
        c2_pack_free(pk);
        set_err(err, errlen, "OOM loading C2Pack");
        return -5;
    }

    for (uint32_t i = 0; i < nb; i++) {
        uint16_t sid = pk->bones[i].std_id;
        if (sid > 0 && sid < C2_STD_COUNT && pk->std_bone[sid] < 0)
            pk->std_bone[sid] = (int32_t)i;
    }
    for (uint32_t i = 0; i < h->n_morphs; i++) {
        uint32_t tag = pk->morphs[i].tag;
        if (tag > 0 && tag < C2_MORPH_COUNT && pk->std_morph[tag] < 0)
            pk->std_morph[tag] = (int32_t)i;
    }

    /* Build stable topological order (parent & grant_parent before child, sorted by deform_layer) */
    uint8_t *done = (uint8_t *)calloc(nb > 0 ? nb : 1, 1);
    uint32_t out_n = 0;
    if (done) {
        for (uint32_t pass = 0; pass < nb && out_n < nb; pass++) {
            uint32_t added = 0;
            for (uint32_t i = 0; i < nb; i++) {
                if (done[i]) continue;
                int32_t p = pk->bones[i].parent;
                int32_t gp = (pk->bones[i].flags & (C2_BONE_APPEND_ROT | C2_BONE_APPEND_MOVE))
                             ? pk->bones[i].grant_parent : -1;
                if (p >= 0 && (uint32_t)p < nb && !done[p]) continue;
                if (gp >= 0 && (uint32_t)gp < nb && gp != (int32_t)i && !done[gp]) continue;
                done[i] = 1;
                pk->bone_order[out_n++] = (int32_t)i;
                added++;
            }
            if (added == 0) break;
        }
        /* Any cyclic/remaining bones appended in index order */
        for (uint32_t i = 0; i < nb; i++) {
            if (!done[i]) pk->bone_order[out_n++] = (int32_t)i;
        }
        free(done);
    }
    uint32_t na = 0;
    for (uint32_t k = 0; k < out_n; k++) {
        int32_t bi = pk->bone_order[k];
        if (pk->bones[bi].flags & C2_BONE_AFTER_PHYSICS)
            pk->after_order[na++] = bi;
    }
    pk->n_after_order = na;
    return 0;
}

void c2_pack_free(C2Pack *pk) {
    if (!pk) return;
    free(pk->bone_order);
    free(pk->after_order);
    if (pk->owns_raw && pk->raw) free(pk->raw);
    memset(pk, 0, sizeof(*pk));
}

int c2_pack_find_bone_hash(const C2Pack *pk, uint64_t hash) {
    if (!pk || !pk->hdr) return -1;
    for (uint32_t i = 0; i < pk->hdr->n_bones; i++) {
        if (pk->bones[i].name_hash == hash) return (int)i;
    }
    return -1;
}

int c2_pack_find_morph_hash(const C2Pack *pk, uint64_t hash) {
    if (!pk || !pk->hdr) return -1;
    for (uint32_t i = 0; i < pk->hdr->n_morphs; i++) {
        if (pk->morphs[i].name_hash == hash) return (int)i;
    }
    return -1;
}
