/* c2_math.h: Pure C11 3D math helpers (right-handed OpenGL convention, column-major mat4, quat xyzw). */
#ifndef C2_MATH_H
#define C2_MATH_H

#include <math.h>
#include <stdint.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static inline float c2_clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

static inline float c2_lerpf(float a, float b, float t) {
    return a + (b - a) * t;
}

static inline float c2_smoothstep(float e0, float e1, float x) {
    float t = c2_clampf((x - e0) / (e1 - e0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

/* Vec3 */
static inline void v3_set(float o[3], float x, float y, float z) { o[0] = x; o[1] = y; o[2] = z; }
static inline void v3_copy(float o[3], const float a[3]) { o[0] = a[0]; o[1] = a[1]; o[2] = a[2]; }
static inline void v3_add(float o[3], const float a[3], const float b[3]) {
    o[0] = a[0] + b[0]; o[1] = a[1] + b[1]; o[2] = a[2] + b[2];
}
static inline void v3_sub(float o[3], const float a[3], const float b[3]) {
    o[0] = a[0] - b[0]; o[1] = a[1] - b[1]; o[2] = a[2] - b[2];
}
static inline void v3_scale(float o[3], const float a[3], float s) {
    o[0] = a[0] * s; o[1] = a[1] * s; o[2] = a[2] * s;
}
static inline void v3_mad(float o[3], const float a[3], const float b[3], float s) {
    o[0] = a[0] + b[0] * s; o[1] = a[1] + b[1] * s; o[2] = a[2] + b[2] * s;
}
static inline float v3_dot(const float a[3], const float b[3]) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
static inline float v3_len2(const float a[3]) { return v3_dot(a, a); }
static inline float v3_len(const float a[3]) { return sqrtf(v3_len2(a)); }
static inline void v3_cross(float o[3], const float a[3], const float b[3]) {
    float x = a[1] * b[2] - a[2] * b[1];
    float y = a[2] * b[0] - a[0] * b[2];
    float z = a[0] * b[1] - a[1] * b[0];
    o[0] = x; o[1] = y; o[2] = z;
}
static inline float v3_norm(float o[3], const float a[3]) {
    float l2 = v3_len2(a);
    if (l2 < 1e-16f) { o[0] = 0.0f; o[1] = 0.0f; o[2] = 0.0f; return 0.0f; }
    float l = sqrtf(l2), inv = 1.0f / l;
    o[0] = a[0] * inv; o[1] = a[1] * inv; o[2] = a[2] * inv;
    return l;
}
static inline void v3_lerp(float o[3], const float a[3], const float b[3], float t) {
    o[0] = a[0] + (b[0] - a[0]) * t;
    o[1] = a[1] + (b[1] - a[1]) * t;
    o[2] = a[2] + (b[2] - a[2]) * t;
}

/* Quaternion (x, y, z, w) */
static inline void q4_id(float q[4]) { q[0] = 0.0f; q[1] = 0.0f; q[2] = 0.0f; q[3] = 1.0f; }
static inline void q4_copy(float o[4], const float a[4]) { o[0] = a[0]; o[1] = a[1]; o[2] = a[2]; o[3] = a[3]; }
static inline void q4_conj(float o[4], const float a[4]) { o[0] = -a[0]; o[1] = -a[1]; o[2] = -a[2]; o[3] = a[3]; }
static inline void q4_norm(float o[4], const float a[4]) {
    float l2 = a[0]*a[0] + a[1]*a[1] + a[2]*a[2] + a[3]*a[3];
    if (l2 < 1e-16f) { q4_id(o); return; }
    float inv = 1.0f / sqrtf(l2);
    o[0] = a[0]*inv; o[1] = a[1]*inv; o[2] = a[2]*inv; o[3] = a[3]*inv;
}
static inline void q4_mul(float o[4], const float a[4], const float b[4]) {
    float x = a[3]*b[0] + a[0]*b[3] + a[1]*b[2] - a[2]*b[1];
    float y = a[3]*b[1] - a[0]*b[2] + a[1]*b[3] + a[2]*b[0];
    float z = a[3]*b[2] + a[0]*b[1] - a[1]*b[0] + a[2]*b[3];
    float w = a[3]*b[3] - a[0]*b[0] - a[1]*b[1] - a[2]*b[2];
    o[0] = x; o[1] = y; o[2] = z; o[3] = w;
}
static inline void q4_rot_v3(float o[3], const float q[4], const float v[3]) {
    float tx = 2.0f * (q[1]*v[2] - q[2]*v[1]);
    float ty = 2.0f * (q[2]*v[0] - q[0]*v[2]);
    float tz = 2.0f * (q[0]*v[1] - q[1]*v[0]);
    o[0] = v[0] + q[3]*tx + (q[1]*tz - q[2]*ty);
    o[1] = v[1] + q[3]*ty + (q[2]*tx - q[0]*tz);
    o[2] = v[2] + q[3]*tz + (q[0]*ty - q[1]*tx);
}
static inline void q4_axis_angle(float o[4], float ax, float ay, float az, float rad) {
    float l = sqrtf(ax*ax + ay*ay + az*az);
    if (l < 1e-8f || fabsf(rad) < 1e-8f) { q4_id(o); return; }
    float h = rad * 0.5f, s = sinf(h) / l;
    o[0] = ax * s; o[1] = ay * s; o[2] = az * s; o[3] = cosf(h);
}
static inline void q4_euler_yxz(float o[4], float rx, float ry, float rz) {
    float qx[4], qy[4], qz[4], tmp[4];
    q4_axis_angle(qx, 1.0f, 0.0f, 0.0f, rx);
    q4_axis_angle(qy, 0.0f, 1.0f, 0.0f, ry);
    q4_axis_angle(qz, 0.0f, 0.0f, 1.0f, rz);
    q4_mul(tmp, qy, qx);
    q4_mul(o, tmp, qz);
}
static inline void q4_slerp(float o[4], const float a[4], const float b[4], float t) {
    float dot = a[0]*b[0] + a[1]*b[1] + a[2]*b[2] + a[3]*b[3];
    float bx = b[0], by = b[1], bz = b[2], bw = b[3];
    if (dot < 0.0f) { dot = -dot; bx = -bx; by = -by; bz = -bz; bw = -bw; }
    if (dot > 0.9995f) {
        o[0] = a[0] + (bx - a[0]) * t;
        o[1] = a[1] + (by - a[1]) * t;
        o[2] = a[2] + (bz - a[2]) * t;
        o[3] = a[3] + (bw - a[3]) * t;
        q4_norm(o, o);
        return;
    }
    float th = acosf(c2_clampf(dot, -1.0f, 1.0f));
    float s = sinf(th);
    float wa = sinf((1.0f - t) * th) / s;
    float wb = sinf(t * th) / s;
    o[0] = a[0]*wa + bx*wb;
    o[1] = a[1]*wa + by*wb;
    o[2] = a[2]*wa + bz*wb;
    o[3] = a[3]*wa + bw*wb;
}
static inline void q4_from_to(float o[4], const float a0[3], const float b0[3]) {
    float a[3], b[3];
    if (v3_norm(a, a0) < 1e-8f || v3_norm(b, b0) < 1e-8f) { q4_id(o); return; }
    float d = v3_dot(a, b);
    if (d > 0.99999f) { q4_id(o); return; }
    if (d < -0.99999f) {
        float ortho[3] = {1.0f, 0.0f, 0.0f};
        if (fabsf(a[0]) > 0.9f) { ortho[0] = 0.0f; ortho[1] = 1.0f; }
        float ax[3]; v3_cross(ax, a, ortho); v3_norm(ax, ax);
        o[0] = ax[0]; o[1] = ax[1]; o[2] = ax[2]; o[3] = 0.0f;
        return;
    }
    float c[3]; v3_cross(c, a, b);
    o[0] = c[0]; o[1] = c[1]; o[2] = c[2]; o[3] = 1.0f + d;
    q4_norm(o, o);
}
static inline void q4_clamp_angle(float o[4], const float q[4], float max_rad) {
    float n[4]; q4_norm(n, q);
    if (n[3] < 0.0f) { n[0] = -n[0]; n[1] = -n[1]; n[2] = -n[2]; n[3] = -n[3]; }
    float half = acosf(c2_clampf(n[3], -1.0f, 1.0f));
    float max_h = max_rad * 0.5f;
    if (half <= max_h || half < 1e-6f) { q4_copy(o, n); return; }
    float s = sinf(max_h) / sinf(half);
    o[0] = n[0] * s; o[1] = n[1] * s; o[2] = n[2] * s; o[3] = cosf(max_h);
}

/* Column-major Mat4 */
static inline void m4_id(float m[16]) {
    memset(m, 0, 16 * sizeof(float));
    m[0] = m[5] = m[10] = m[15] = 1.0f;
}
static inline void m4_mul(float o[16], const float a[16], const float b[16]) {
    float r[16];
    for (int c = 0; c < 4; c++) {
        for (int row = 0; row < 4; row++) {
            r[c*4 + row] = a[0*4+row]*b[c*4+0] + a[1*4+row]*b[c*4+1] +
                           a[2*4+row]*b[c*4+2] + a[3*4+row]*b[c*4+3];
        }
    }
    memcpy(o, r, sizeof(r));
}
static inline void m4_from_qt(float m[16], const float q[4], const float t[3]) {
    float x = q[0], y = q[1], z = q[2], w = q[3];
    float xx = x*x, yy = y*y, zz = z*z;
    float xy = x*y, xz = x*z, yz = y*z;
    float wx = w*x, wy = w*y, wz = w*z;
    m[0]  = 1.0f - 2.0f*(yy + zz); m[1]  = 2.0f*(xy + wz);        m[2]  = 2.0f*(xz - wy);        m[3]  = 0.0f;
    m[4]  = 2.0f*(xy - wz);        m[5]  = 1.0f - 2.0f*(xx + zz); m[6]  = 2.0f*(yz + wx);        m[7]  = 0.0f;
    m[8]  = 2.0f*(xz + wy);        m[9]  = 2.0f*(yz - wx);        m[10] = 1.0f - 2.0f*(xx + yy); m[11] = 0.0f;
    m[12] = t[0];                  m[13] = t[1];                  m[14] = t[2];                  m[15] = 1.0f;
}
static inline void m4_xform_pt(float o[3], const float m[16], const float p[3]) {
    float x = m[0]*p[0] + m[4]*p[1] + m[8]*p[2]  + m[12];
    float y = m[1]*p[0] + m[5]*p[1] + m[9]*p[2]  + m[13];
    float z = m[2]*p[0] + m[6]*p[1] + m[10]*p[2] + m[14];
    o[0] = x; o[1] = y; o[2] = z;
}
static inline void m4_xform_dir(float o[3], const float m[16], const float v[3]) {
    float x = m[0]*v[0] + m[4]*v[1] + m[8]*v[2];
    float y = m[1]*v[0] + m[5]*v[1] + m[9]*v[2];
    float z = m[2]*v[0] + m[6]*v[1] + m[10]*v[2];
    o[0] = x; o[1] = y; o[2] = z;
}
static inline void m4_perspective(float m[16], float fovy_rad, float aspect, float zn, float zf) {
    memset(m, 0, 16 * sizeof(float));
    float f = 1.0f / tanf(fovy_rad * 0.5f);
    m[0] = f / (aspect > 1e-4f ? aspect : 1.0f);
    m[5] = f;
    m[10] = (zf + zn) / (zn - zf);
    m[11] = -1.0f;
    m[14] = (2.0f * zf * zn) / (zn - zf);
}
static inline void m4_ortho(float m[16], float l, float r, float b, float t, float zn, float zf) {
    memset(m, 0, 16 * sizeof(float));
    m[0]  = 2.0f / (r - l);
    m[5]  = 2.0f / (t - b);
    m[10] = -2.0f / (zf - zn);
    m[12] = -(r + l) / (r - l);
    m[13] = -(t + b) / (t - b);
    m[14] = -(zf + zn) / (zf - zn);
    m[15] = 1.0f;
}
static inline void m4_lookat(float m[16], const float eye[3], const float ctr[3], const float up0[3]) {
    float f[3], s[3], u[3];
    v3_sub(f, ctr, eye); v3_norm(f, f);
    v3_cross(s, f, up0); v3_norm(s, s);
    v3_cross(u, s, f);
    m[0] = s[0]; m[4] = s[1]; m[8]  = s[2]; m[12] = -v3_dot(s, eye);
    m[1] = u[0]; m[5] = u[1]; m[9]  = u[2]; m[13] = -v3_dot(u, eye);
    m[2] = -f[0]; m[6] = -f[1]; m[10] = -f[2]; m[14] = v3_dot(f, eye);
    m[3] = 0.0f; m[7] = 0.0f; m[11] = 0.0f; m[15] = 1.0f;
}

static inline uint64_t c2_fnv1a64(const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    uint64_t h = 14695981039346656037ULL;
    for (size_t i = 0; i < len; i++) {
        h ^= (uint64_t)p[i];
        h *= 1099511628211ULL;
    }
    return h;
}

#endif /* C2_MATH_H */
