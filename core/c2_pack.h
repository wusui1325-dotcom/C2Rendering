/* c2_pack.h: C2PACK02 binary model format & zero-copy memory loader (pure C11).
 * All coordinates are right-handed OpenGL meters: +X model's left, +Y up, +Z front, sole at y=0. */
#ifndef C2_PACK_H
#define C2_PACK_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define C2_PACK_MAGIC   "C2PACK02"
#define C2_PACK_VERSION 2u
#define C2_NO_BONE      0xFFFFu

/* Texture flags */
enum {
    C2_TEX_SRGB      = 1u << 0,
    C2_TEX_HAS_ALPHA = 1u << 1,
    C2_TEX_IS_TOON   = 1u << 2
};

/* Material flags */
enum {
    C2_MAT_DOUBLE_SIDED     = 1u << 0,
    C2_MAT_DRAW_EDGE        = 1u << 1,
    C2_MAT_ALPHA_TEST       = 1u << 2,
    C2_MAT_ALPHA_BLEND      = 1u << 3,
    C2_MAT_COPLANAR_OVERLAY = 1u << 4,
    C2_MAT_ADDITIVE         = 1u << 5,
    C2_MAT_IS_FACE          = 1u << 6,
    C2_MAT_IS_EYE           = 1u << 7,
    C2_MAT_IS_HAIR          = 1u << 8,
    C2_MAT_IS_SKIN          = 1u << 9,
    C2_MAT_HIDDEN           = 1u << 10,
    C2_MAT_THIN_CLOTH       = 1u << 11
};

/* Bone flags */
enum {
    C2_BONE_APPEND_ROT    = 1u << 0,
    C2_BONE_APPEND_MOVE   = 1u << 1,
    C2_BONE_AFTER_PHYSICS = 1u << 2,
    C2_BONE_IS_IK         = 1u << 3,
    C2_BONE_IS_PHYS       = 1u << 4,
    C2_BONE_APPEND_LOCAL  = 1u << 5
};

/* Canonical MMD standard bone IDs */
typedef enum C2StdBone {
    C2_STD_NONE = 0,
    C2_STD_ALL_PARENT,
    C2_STD_CENTER,
    C2_STD_GROOVE,
    C2_STD_WAIST,
    C2_STD_LOWER,
    C2_STD_UPPER,
    C2_STD_UPPER2,
    C2_STD_NECK,
    C2_STD_HEAD,
    C2_STD_EYE_L,
    C2_STD_EYE_R,
    C2_STD_SHOULDER_L,
    C2_STD_ARM_L,
    C2_STD_ELBOW_L,
    C2_STD_WRIST_L,
    C2_STD_SHOULDER_R,
    C2_STD_ARM_R,
    C2_STD_ELBOW_R,
    C2_STD_WRIST_R,
    C2_STD_LEG_L,
    C2_STD_KNEE_L,
    C2_STD_ANKLE_L,
    C2_STD_TOE_L,
    C2_STD_LEG_R,
    C2_STD_KNEE_R,
    C2_STD_ANKLE_R,
    C2_STD_TOE_R,
    C2_STD_IK_LEG_L,
    C2_STD_IK_TOE_L,
    C2_STD_IK_LEG_R,
    C2_STD_IK_TOE_R,
    /* Fingers: 0..2 per finger, L then R */
    C2_STD_THUMB_L0, C2_STD_THUMB_L1, C2_STD_THUMB_L2,
    C2_STD_INDEX_L0, C2_STD_INDEX_L1, C2_STD_INDEX_L2,
    C2_STD_MIDDLE_L0, C2_STD_MIDDLE_L1, C2_STD_MIDDLE_L2,
    C2_STD_RING_L0, C2_STD_RING_L1, C2_STD_RING_L2,
    C2_STD_PINKY_L0, C2_STD_PINKY_L1, C2_STD_PINKY_L2,
    C2_STD_THUMB_R0, C2_STD_THUMB_R1, C2_STD_THUMB_R2,
    C2_STD_INDEX_R0, C2_STD_INDEX_R1, C2_STD_INDEX_R2,
    C2_STD_MIDDLE_R0, C2_STD_MIDDLE_R1, C2_STD_MIDDLE_R2,
    C2_STD_RING_R0, C2_STD_RING_R1, C2_STD_RING_R2,
    C2_STD_PINKY_R0, C2_STD_PINKY_R1, C2_STD_PINKY_R2,
    C2_STD_COUNT
} C2StdBone;

/* Canonical morph expression tags */
typedef enum C2MorphTag {
    C2_MORPH_NONE = 0,
    C2_MORPH_BLINK,
    C2_MORPH_BLINK_L,
    C2_MORPH_BLINK_R,
    C2_MORPH_SMILE_EYE,
    C2_MORPH_SURPRISE_EYE,
    C2_MORPH_MOUTH_SMILE,
    C2_MORPH_MOUTH_SOFT,
    C2_MORPH_MOUTH_A,
    C2_MORPH_MOUTH_I,
    C2_MORPH_MOUTH_U,
    C2_MORPH_MOUTH_E,
    C2_MORPH_MOUTH_O,
    C2_MORPH_COUNT
} C2MorphTag;

/* Physics node class */
enum {
    C2_PHYS_HAIR      = 0,
    C2_PHYS_SKIRT     = 1,
    C2_PHYS_RIBBON    = 2,
    C2_PHYS_BREAST    = 3,
    C2_PHYS_ACCESSORY = 4
};

/* Collider shape */
enum {
    C2_COL_SPHERE  = 0,
    C2_COL_CAPSULE = 1,
    C2_COL_BOX     = 2
};

typedef struct C2PackHeader {
    char magic[8];
    uint32_t version;
    uint32_t n_verts;
    uint32_t n_indices;
    uint32_t n_textures;
    uint32_t n_materials;
    uint32_t n_bones;
    uint32_t n_ik;
    uint32_t n_ik_links;
    uint32_t n_morphs;
    uint32_t n_morph_deltas;
    uint32_t n_colliders;
    uint32_t n_phys_nodes;
    uint32_t n_phys_links;

    uint32_t off_verts;
    uint32_t off_indices;
    uint32_t off_textures;
    uint32_t off_materials;
    uint32_t off_bones;
    uint32_t off_ik;
    uint32_t off_ik_links;
    uint32_t off_morphs;
    uint32_t off_morph_deltas;
    uint32_t off_colliders;
    uint32_t off_phys_nodes;
    uint32_t off_phys_links;

    float model_height;
    float head_y;
    float chest_y;
    float waist_y;
    float arm_slope_rad;
    float radius_xz;
    uint32_t reserved[2];
} C2PackHeader;

typedef struct C2Vertex {
    float pos[3];
    float nrm[3];
    float sdir[3];
    float uv[2];
    float edge_scale;
    uint16_t bidx[4];
    uint16_t bwgt[4];
} C2Vertex;
_Static_assert(sizeof(C2Vertex) == 64, "C2Vertex must be 64 bytes");

typedef struct C2Texture {
    char file[96];
    uint32_t flags;
    uint32_t pad[3];
} C2Texture;
_Static_assert(sizeof(C2Texture) == 112, "C2Texture must be 112 bytes");

typedef struct C2Material {
    float diffuse[4];
    float specular[4]; /* rgb, shininess */
    float ambient[3];
    float edge_size;
    float edge_color[4];
    int32_t tex_idx;
    int32_t sphere_idx;
    uint32_t sphere_mode;
    uint32_t flags;
    uint32_t index_offset;
    uint32_t index_count;
    uint32_t render_order;
    uint32_t pad;
} C2Material;
_Static_assert(sizeof(C2Material) == 96, "C2Material must be 96 bytes");

typedef struct C2Bone {
    uint64_t name_hash;
    int32_t parent;
    int32_t grant_parent;
    int32_t deform_layer;
    uint32_t flags;
    float pos[3];
    float tail[3];
    float grant_rate;
    uint16_t std_id;
    uint16_t pad;
} C2Bone;
_Static_assert(sizeof(C2Bone) == 56, "C2Bone must be 56 bytes");

typedef struct C2Ik {
    int32_t bone_idx;      /* IK bone index (e.g. 左足ＩＫ) */
    int32_t target_idx;    /* effector bone (e.g. 左足首) */
    uint32_t loop_count;
    float limit_rad;
    uint32_t link_offset;
    uint32_t link_count;
} C2Ik;
_Static_assert(sizeof(C2Ik) == 24, "C2Ik must be 24 bytes");

typedef struct C2IkLink {
    int32_t bone_idx;
    uint32_t has_limit;
    float limit_min[3];
    float limit_max[3];
} C2IkLink;
_Static_assert(sizeof(C2IkLink) == 32, "C2IkLink must be 32 bytes");

typedef struct C2Morph {
    uint64_t name_hash;
    uint32_t delta_offset;
    uint32_t delta_count;
    uint32_t tag;
    uint32_t pad;
} C2Morph;
_Static_assert(sizeof(C2Morph) == 24, "C2Morph must be 24 bytes");

typedef struct C2MorphDelta {
    uint32_t vert_idx;
    float d[3];
} C2MorphDelta;
_Static_assert(sizeof(C2MorphDelta) == 16, "C2MorphDelta must be 16 bytes");

typedef struct C2Collider {
    int32_t bone_idx;
    uint8_t shape;
    uint8_t group;
    uint16_t flags;
    float p0[3];      /* bone-local center or capsule endpoint A */
    float p1[3];      /* bone-local capsule endpoint B or box half-extents */
    float local_q[4]; /* bone-local orientation (for box) */
    float radius;
    float pad[3];
} C2Collider;
_Static_assert(sizeof(C2Collider) == 64, "C2Collider must be 64 bytes");

typedef struct C2PhysNode {
    int32_t bone_idx;
    int32_t parent_node;   /* -1 if root of chain */
    int32_t anchor_bone;   /* kinematic parent bone (used when parent_node < 0 or for rest frame) */
    uint8_t kind;          /* C2_PHYS_* */
    uint8_t group;         /* 0..15 */
    uint16_t col_mask;     /* bitmask of collider groups to collide against */
    float rest_dir[3];     /* unit vector from bone head to tip in anchor_bone local rest space */
    float rest_len;        /* segment length in meters */
    float radius;          /* collision radius of tip particle in meters */
    float gravity_scale;
    float stiffness;       /* rest-pose recovery strength [0..1] */
    float damping;         /* velocity damping per substep [0..1] */
    float max_angle_rad;   /* maximum cone angle from rest_dir */
    float bone_offset[3];  /* bone head offset from parent bone in rest space */
} C2PhysNode;
_Static_assert(sizeof(C2PhysNode) == 64, "C2PhysNode must be 64 bytes");

typedef struct C2PhysLink {
    uint16_t a;
    uint16_t b;
    float rest_dist;
    float stiffness;
    float min_ratio;
    float max_ratio;
} C2PhysLink;
_Static_assert(sizeof(C2PhysLink) == 20, "C2PhysLink must be 20 bytes");

typedef struct C2Pack {
    uint8_t *raw;
    size_t raw_size;
    int owns_raw;
    const C2PackHeader *hdr;
    const C2Vertex *verts;
    const uint32_t *indices;
    const C2Texture *textures;
    const C2Material *materials;
    const C2Bone *bones;
    const C2Ik *iks;
    const C2IkLink *ik_links;
    const C2Morph *morphs;
    const C2MorphDelta *morph_deltas;
    const C2Collider *colliders;
    const C2PhysNode *phys_nodes;
    const C2PhysLink *phys_links;

    /* Fast lookup tables */
    int32_t std_bone[C2_STD_COUNT];
    int32_t std_morph[C2_MORPH_COUNT];
    int32_t *bone_order;      /* topological order before physics */
    int32_t *after_order;     /* bones with C2_BONE_AFTER_PHYSICS */
    uint32_t n_after_order;
} C2Pack;

int c2_pack_load_mem(C2Pack *pk, uint8_t *buf, size_t len, int take_ownership, char *err, size_t errlen);
void c2_pack_free(C2Pack *pk);
int c2_pack_find_bone_hash(const C2Pack *pk, uint64_t hash);
int c2_pack_find_morph_hash(const C2Pack *pk, uint64_t hash);

#ifdef __cplusplus
}
#endif
#endif /* C2_PACK_H */
