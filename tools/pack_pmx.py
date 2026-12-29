#!/usr/bin/env python3
"""Universal HoYoverse PMX -> C2PACK02 + WebP texture packer for C2Rendering.

Features:
  - Converts PMX LH coordinates to right-handed OpenGL meters (scale=0.08, Z-negated, CCW winding)
  - Computes true standing sole Y from foot/shoe vertices so every character stands cleanly at y=0
  - Precomputes position-welded smooth vertex normals (sdir) for crack-free toon outlines
  - Automatically classifies opaque, alpha-test, coplanar overlays (肌2/髮+/体s/衣+/手2),
    translucent meshes, and hidden (a=0) morph-only meshes to eliminate Z-fighting
  - Extracts official PMX kinematic colliders (Sphere/Capsule/Box) + adds safety body/limb capsules
  - Extracts dynamic PMX rigid bodies & joints into topological XPBD chains + lateral cloth ring links
  - Flattens PMX group morphs into direct vertex deltas and tags canonical facial expressions
  - Converts textures to high-quality WebP (preserving alpha channels losslessly where needed)
"""
from __future__ import annotations

import argparse
import gzip
import hashlib
import json
import math
import os
import struct
import sys
from collections import defaultdict, deque
from pathlib import Path
from typing import Any

from PIL import Image

SCALE_M = 0.08  # 1 PMX unit ~= 8 cm

# Texture flags
C2_TEX_SRGB      = 1 << 0
C2_TEX_HAS_ALPHA = 1 << 1
C2_TEX_IS_TOON   = 1 << 2

# Material flags
C2_MAT_DOUBLE_SIDED     = 1 << 0
C2_MAT_DRAW_EDGE        = 1 << 1
C2_MAT_ALPHA_TEST       = 1 << 2
C2_MAT_ALPHA_BLEND      = 1 << 3
C2_MAT_COPLANAR_OVERLAY = 1 << 4
C2_MAT_ADDITIVE         = 1 << 5
C2_MAT_IS_FACE          = 1 << 6
C2_MAT_IS_EYE           = 1 << 7
C2_MAT_IS_HAIR          = 1 << 8
C2_MAT_IS_SKIN          = 1 << 9
C2_MAT_HIDDEN           = 1 << 10
C2_MAT_THIN_CLOTH       = 1 << 11

# Bone flags
C2_BONE_APPEND_ROT    = 1 << 0
C2_BONE_APPEND_MOVE   = 1 << 1
C2_BONE_AFTER_PHYSICS = 1 << 2
C2_BONE_IS_IK         = 1 << 3
C2_BONE_IS_PHYS       = 1 << 4
C2_BONE_APPEND_LOCAL  = 1 << 5

# Physics kinds
C2_PHYS_HAIR      = 0
C2_PHYS_SKIRT     = 1
C2_PHYS_RIBBON    = 2
C2_PHYS_BREAST    = 3
C2_PHYS_ACCESSORY = 4

# Collider shapes
C2_COL_SPHERE  = 0
C2_COL_CAPSULE = 1
C2_COL_BOX     = 2

STD_BONE_MAP: dict[str, int] = {
    "全ての親": 1, "センター": 2, "グルーブ": 3, "腰": 4, "下半身": 5,
    "上半身": 6, "上半身2": 7, "首": 8, "頭": 9, "左目": 10, "右目": 11,
    "左肩": 12, "左腕": 13, "左ひじ": 14, "左手首": 15,
    "右肩": 16, "右腕": 17, "右ひじ": 18, "右手首": 19,
    "左足": 20, "左ひざ": 21, "左足首": 22, "左つま先": 23,
    "右足": 24, "右ひざ": 25, "右足首": 26, "右つま先": 27,
    "左足ＩＫ": 28, "左つま先ＩＫ": 29, "右足ＩＫ": 30, "右つま先ＩＫ": 31,
    "左親指０": 32, "左親指１": 33, "左親指２": 34,
    "左人指１": 35, "左人指２": 36, "左人指３": 37,
    "左中指１": 38, "左中指２": 39, "左中指３": 40,
    "左薬指１": 41, "左薬指２": 42, "左薬指３": 43,
    "左小指１": 44, "左小指２": 45, "左小指３": 46,
    "右親指０": 47, "右親指１": 48, "右親指２": 49,
    "右人指１": 50, "右人指２": 51, "右人指３": 52,
    "右中指１": 53, "右中指２": 54, "右中指３": 55,
    "右薬指１": 56, "右薬指２": 57, "右薬指３": 58,
    "右小指１": 59, "右小指２": 60, "右小指３": 61,
}

MORPH_TAG_MAP: dict[str, int] = {
    "まばたき": 1, "瞬き": 1,
    "ウィンク": 2, "ウィンク２": 2, "ウィンク左": 2,
    "ウィンク右": 3, "ウィンク２右": 3, "ｳｨﾝｸ２右": 3,
    "笑い": 4, "にっこり": 4,
    "びっくり": 5, "驚き": 5,
    "にやり": 6, "にやり２": 6, "ワ": 6, "口角上げ": 6,
    "口角上げ": 7, "微笑": 7, "えへ": 7,
    "あ": 8, "い": 9, "う": 10, "え": 11, "お": 12,
}


def fnv1a64(data: bytes) -> int:
    h = 14695981039346656037
    for b in data:
        h ^= b
        h = (h * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return h


def sjis15_hash(name_jp: str) -> int:
    raw = name_jp.encode("cp932", "ignore")[:15]
    return fnv1a64(raw)


def v3_norm(v: tuple[float, float, float]) -> tuple[float, float, float]:
    l = math.sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2])
    if l < 1e-9:
        return (0.0, 1.0, 0.0)
    return (v[0]/l, v[1]/l, v[2]/l)


def euler_yxz_pmx_to_rh_quat(rx: float, ry: float, rz: float) -> tuple[float, float, float, float]:
    """Convert PMX LH Euler (rx, ry, rz) to RH GL quaternion (x, y, z, w) with Z negated."""
    # PMX uses YXZ Euler in LH; compute LH quat then transform q_rh = (-qx, -qy, +qz, +qw)
    cx, sx = math.cos(rx * 0.5), math.sin(rx * 0.5)
    cy, sy = math.cos(ry * 0.5), math.sin(ry * 0.5)
    cz, sz = math.cos(rz * 0.5), math.sin(rz * 0.5)
    # q = qy * qx * qz
    qx = sy * cx * sz + cy * sx * cz
    qy = sy * cx * cz - cy * sx * sz
    qz = cy * cx * sz - sy * sx * cz
    qw = cy * cx * cz + sy * sx * sz
    l = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw) or 1.0
    return (-qx/l, -qy/l, qz/l, qw/l)


def q_rot_v3(q: tuple[float, float, float, float], v: tuple[float, float, float]) -> tuple[float, float, float]:
    qx, qy, qz, qw = q
    vx, vy, vz = v
    tx = 2.0 * (qy*vz - qz*vy)
    ty = 2.0 * (qz*vx - qx*vz)
    tz = 2.0 * (qx*vy - qy*vx)
    return (
        vx + qw*tx + (qy*tz - qz*ty),
        vy + qw*ty + (qz*tx - qx*tz),
        vz + qw*tz + (qx*ty - qy*tx),
    )


def parse_pmx(path: Path) -> dict[str, Any]:
    data = path.read_bytes()
    pos = 0
    if data[:4] != b"PMX ":
        raise ValueError(f"{path}: not a PMX file")
    pos = 4
    ver, gcount = struct.unpack_from("<fB", data, pos); pos += 5
    g = data[pos:pos+gcount]; pos += gcount
    enc = "utf-16-le" if g[0] == 0 else "utf-8"
    add_uv, v_sz, t_sz, m_sz, b_sz, mo_sz, r_sz = g[1], g[2], g[3], g[4], g[5], g[6], g[7]

    def rstr() -> str:
        nonlocal pos
        n = struct.unpack_from("<i", data, pos)[0]; pos += 4
        s = data[pos:pos+n].decode(enc, "replace"); pos += n
        return s

    def ridx(sz: int, signed: bool = True) -> int:
        nonlocal pos
        fmt = {1: ("<b" if signed else "<B"), 2: ("<h" if signed else "<H"), 4: ("<i" if signed else "<I")}[sz]
        v = struct.unpack_from(fmt, data, pos)[0]; pos += sz
        return v

    name_jp = rstr(); name_en = rstr(); cmt_jp = rstr(); cmt_en = rstr()

    # 1. Vertices
    n_verts = struct.unpack_from("<i", data, pos)[0]; pos += 4
    verts = []
    for _ in range(n_verts):
        px, py, pz, nx, ny, nz, u, v = struct.unpack_from("<8f", data, pos); pos += 32
        if add_uv:
            pos += 16 * add_uv
        wt = data[pos]; pos += 1
        bidx = [0, 0, 0, 0]
        bwgt = [1.0, 0.0, 0.0, 0.0]
        if wt == 0: # BDEF1
            b0 = ridx(b_sz)
            bidx = [max(0, b0), 0, 0, 0]
            bwgt = [1.0, 0.0, 0.0, 0.0]
        elif wt == 1: # BDEF2
            b0 = ridx(b_sz); b1 = ridx(b_sz)
            w0 = struct.unpack_from("<f", data, pos)[0]; pos += 4
            bidx = [max(0, b0), max(0, b1), 0, 0]
            bwgt = [w0, 1.0 - w0, 0.0, 0.0]
        elif wt == 2: # BDEF4
            b0, b1, b2, b3 = ridx(b_sz), ridx(b_sz), ridx(b_sz), ridx(b_sz)
            w0, w1, w2, w3 = struct.unpack_from("<4f", data, pos); pos += 16
            bidx = [max(0, b0), max(0, b1), max(0, b2), max(0, b3)]
            bwgt = [w0, w1, w2, w3]
        elif wt == 3: # SDEF -> BDEF2 fallback
            b0 = ridx(b_sz); b1 = ridx(b_sz)
            w0 = struct.unpack_from("<f", data, pos)[0]; pos += 40 # w0 + C(12) + R0(12) + R1(12)
            bidx = [max(0, b0), max(0, b1), 0, 0]
            bwgt = [w0, 1.0 - w0, 0.0, 0.0]
        elif wt == 4: # QDEF
            b0, b1, b2, b3 = ridx(b_sz), ridx(b_sz), ridx(b_sz), ridx(b_sz)
            w0, w1, w2, w3 = struct.unpack_from("<4f", data, pos); pos += 16
            bidx = [max(0, b0), max(0, b1), max(0, b2), max(0, b3)]
            bwgt = [w0, w1, w2, w3]
        edge = struct.unpack_from("<f", data, pos)[0]; pos += 4
        # Normalize weights
        bwgt = [max(0.0, w) for w in bwgt]
        ws = sum(bwgt)
        if ws > 1e-6:
            bwgt = [w / ws for w in bwgt]
        else:
            bwgt = [1.0, 0.0, 0.0, 0.0]
        # Convert PMX LH -> RH GL: (x, y, -z)
        verts.append((px * SCALE_M, py * SCALE_M, -pz * SCALE_M, nx, ny, -nz, u, v, edge, bidx, bwgt))

    # 2. Indices (swap i1, i2 for CCW in RH space!)
    n_idx = struct.unpack_from("<i", data, pos)[0]; pos += 4
    idx_fmt = {1: f"<{n_idx}B", 2: f"<{n_idx}H", 4: f"<{n_idx}I"}[v_sz]
    raw_idx = list(struct.unpack_from(idx_fmt, data, pos)); pos += n_idx * v_sz
    indices = [0] * n_idx
    for i in range(0, n_idx, 3):
        indices[i]     = raw_idx[i]
        indices[i + 1] = raw_idx[i + 2]
        indices[i + 2] = raw_idx[i + 1]

    # 3. Textures
    n_tex = struct.unpack_from("<i", data, pos)[0]; pos += 4
    textures = [rstr() for _ in range(n_tex)]

    # 4. Materials
    n_mat = struct.unpack_from("<i", data, pos)[0]; pos += 4
    materials = []
    idx_off = 0
    for _ in range(n_mat):
        mjp = rstr(); men = rstr()
        diff = struct.unpack_from("<4f", data, pos); pos += 16
        spec = struct.unpack_from("<4f", data, pos); pos += 16
        amb  = struct.unpack_from("<3f", data, pos); pos += 12
        dflags = data[pos]; pos += 1
        ecol = struct.unpack_from("<4f", data, pos); pos += 16
        esize = struct.unpack_from("<f", data, pos)[0]; pos += 4
        tidx = ridx(t_sz); sidx = ridx(t_sz); smode = data[pos]; pos += 1
        tflag = data[pos]; pos += 1
        if tflag == 1: pos += 1
        else: ridx(t_sz)
        memo = rstr()
        fcnt = struct.unpack_from("<i", data, pos)[0]; pos += 4
        materials.append({
            "name": mjp, "en": men, "diffuse": diff, "specular": spec, "ambient": amb,
            "dflags": dflags, "edge_color": ecol, "edge_size": esize,
            "tex_idx": tidx, "sphere_idx": sidx, "sphere_mode": smode,
            "index_offset": idx_off, "index_count": fcnt,
        })
        idx_off += fcnt

    # 5. Bones
    n_bones = struct.unpack_from("<i", data, pos)[0]; pos += 4
    bones = []
    iks = []
    for bi in range(n_bones):
        bjp = rstr(); ben = rstr()
        bx, by, bz = struct.unpack_from("<3f", data, pos); pos += 12
        bpar = ridx(b_sz)
        blayer = struct.unpack_from("<i", data, pos)[0]; pos += 4
        bf = struct.unpack_from("<H", data, pos)[0]; pos += 2
        tail_idx = -1
        tail_off = (0.0, -0.05, 0.0)
        if bf & 0x0001:
            tail_idx = ridx(b_sz)
        else:
            tx, ty, tz = struct.unpack_from("<3f", data, pos); pos += 12
            tail_off = (tx * SCALE_M, ty * SCALE_M, -tz * SCALE_M)
        grant_parent = -1
        grant_rate = 0.0
        if bf & (0x0100 | 0x0200):
            grant_parent = ridx(b_sz)
            grant_rate = struct.unpack_from("<f", data, pos)[0]; pos += 4
        if bf & 0x0400: pos += 12
        if bf & 0x0800: pos += 24
        if bf & 0x2000: pos += 4
        if bf & 0x0020:
            target = ridx(b_sz)
            loops, lim_rad = struct.unpack_from("<if", data, pos); pos += 8
            nlink = struct.unpack_from("<i", data, pos)[0]; pos += 4
            links = []
            for _ in range(nlink):
                lbi = ridx(b_sz)
                has_lim = data[pos]; pos += 1
                if has_lim:
                    lmin = struct.unpack_from("<3f", data, pos); pos += 12
                    lmax = struct.unpack_from("<3f", data, pos); pos += 12
                    # Convert LH Euler limits to RH (negate X and Y axes!)
                    rh_min = (-lmax[0], -lmax[1], lmin[2])
                    rh_max = (-lmin[0], -lmin[1], lmax[2])
                    links.append((lbi, 1, rh_min, rh_max))
                else:
                    links.append((lbi, 0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)))
            iks.append((bi, target, loops, lim_rad, links))
        bones.append({
            "idx": bi, "name": bjp, "en": ben,
            "pos": [bx * SCALE_M, by * SCALE_M, -bz * SCALE_M],
            "parent": bpar, "layer": blayer, "pmx_flags": bf,
            "tail_idx": tail_idx, "tail_off": tail_off,
            "grant_parent": grant_parent, "grant_rate": grant_rate,
        })

    # 6. Morphs (parse vertex + group morphs, flatten group morphs!)
    n_morphs = struct.unpack_from("<i", data, pos)[0]; pos += 4
    raw_morphs = []
    for _ in range(n_morphs):
        mojp = rstr(); moen = rstr()
        panel, mtype = struct.unpack_from("<BB", data, pos); pos += 2
        mcnt = struct.unpack_from("<i", data, pos)[0]; pos += 4
        items = []
        if mtype == 0: # Group
            for _ in range(mcnt):
                mi = ridx(mo_sz)
                mw = struct.unpack_from("<f", data, pos)[0]; pos += 4
                items.append((mi, mw))
        elif mtype == 1: # Vertex
            for _ in range(mcnt):
                vi = ridx(v_sz, signed=False)
                dx, dy, dz = struct.unpack_from("<3f", data, pos); pos += 12
                items.append((vi, dx * SCALE_M, dy * SCALE_M, -dz * SCALE_M))
        elif mtype == 2: pos += mcnt * (b_sz + 28)
        elif mtype in (3, 4, 5, 6, 7): pos += mcnt * (v_sz + 16)
        elif mtype == 8: pos += mcnt * (m_sz + 1 + 112)
        elif mtype == 9: pos += mcnt * (mo_sz + 4)
        elif mtype == 10: pos += mcnt * (r_sz + 1 + 24)
        raw_morphs.append({"name": mojp, "type": mtype, "items": items})

    # 7. Display frames (skip)
    n_df = struct.unpack_from("<i", data, pos)[0]; pos += 4
    for _ in range(n_df):
        rstr(); rstr(); pos += 1
        cnt = struct.unpack_from("<i", data, pos)[0]; pos += 4
        for _ in range(cnt):
            et = data[pos]; pos += 1
            ridx(b_sz if et == 0 else mo_sz)

    # 8. Rigid bodies
    n_rb = struct.unpack_from("<i", data, pos)[0]; pos += 4
    rbs = []
    for ri in range(n_rb):
        rjp = rstr(); ren = rstr()
        rb_bone = ridx(b_sz)
        grp = data[pos]; pos += 1
        ncm = struct.unpack_from("<H", data, pos)[0]; pos += 2
        shape = data[pos]; pos += 1
        sz = struct.unpack_from("<3f", data, pos); pos += 12
        rp = struct.unpack_from("<3f", data, pos); pos += 12
        rr = struct.unpack_from("<3f", data, pos); pos += 12
        mass, ldamp, adamp, rest, fric = struct.unpack_from("<5f", data, pos); pos += 20
        mode = data[pos]; pos += 1
        rbs.append({
            "idx": ri, "name": rjp, "bone": rb_bone, "group": grp, "ncm": ncm,
            "shape": shape, "size": (sz[0]*SCALE_M, sz[1]*SCALE_M, sz[2]*SCALE_M),
            "pos": [rp[0]*SCALE_M, rp[1]*SCALE_M, -rp[2]*SCALE_M],
            "rot": rr, "mass": mass, "ldamp": ldamp, "adamp": adamp, "mode": mode,
        })

    # 9. Joints
    n_jt = struct.unpack_from("<i", data, pos)[0]; pos += 4
    joints = []
    for _ in range(n_jt):
        jjp = rstr(); jen = rstr()
        jtype = data[pos]; pos += 1
        rba = ridx(r_sz); rbb = ridx(r_sz)
        jpos = struct.unpack_from("<3f", data, pos); pos += 12
        jrot = struct.unpack_from("<3f", data, pos); pos += 12
        lmin = struct.unpack_from("<3f", data, pos); pos += 12
        lmax = struct.unpack_from("<3f", data, pos); pos += 12
        rmin = struct.unpack_from("<3f", data, pos); pos += 12
        rmax = struct.unpack_from("<3f", data, pos); pos += 12
        lspr = struct.unpack_from("<3f", data, pos); pos += 12
        rspr = struct.unpack_from("<3f", data, pos); pos += 12
        joints.append({
            "name": jjp, "a": rba, "b": rbb,
            "rmin": rmin, "rmax": rmax, "rspr": rspr,
        })

    return {
        "name": name_jp, "verts": verts, "indices": indices, "textures": textures,
        "materials": materials, "bones": bones, "iks": iks, "morphs": raw_morphs,
        "rbs": rbs, "joints": joints,
    }


def resolve_tex_path(pmx_dir: Path, raw_rel: str) -> Path | None:
    if not raw_rel:
        return None
    norm = raw_rel.replace("\\", "/").strip()
    cand = pmx_dir / norm
    if cand.is_file():
        return cand
    # Case-insensitive & filename fallback
    low = norm.lower()
    base_low = os.path.basename(low)
    for root, _, files in os.walk(pmx_dir):
        for f in files:
            rel = os.path.relpath(os.path.join(root, f), pmx_dir).replace("\\", "/").lower()
            if rel == low:
                return Path(root) / f
    for root, _, files in os.walk(pmx_dir):
        for f in files:
            if f.lower() == base_low:
                return Path(root) / f
    return None


def analyze_and_convert_textures(pmx_dir: Path, tex_list: list[str], model_id: str,
                                 out_tex_root: Path, max_dim: int = 2048) -> list[dict[str, Any]]:
    out_dir = out_tex_root / model_id
    out_dir.mkdir(parents=True, exist_ok=True)
    results = []
    seen: dict[Path, dict[str, Any]] = {}
    for idx, rel in enumerate(tex_list):
        src = resolve_tex_path(pmx_dir, rel)
        if not src:
            results.append({"file": "", "flags": C2_TEX_SRGB, "has_alpha": False, "semi_alpha": False, "mean_nz_alpha": 255.0, "src_name": ""})
            continue
        if src in seen:
            results.append(seen[src])
            continue
        with Image.open(src) as im0:
            im = im0.convert("RGBA")
            w, h = im.size
            if max(w, h) > max_dim:
                s = max_dim / max(w, h)
                im = im.resize((max(1, round(w * s)), max(1, round(h * s))), Image.Resampling.LANCZOS)
            alpha_band = im.getchannel("A")
            lo_a, hi_a = alpha_band.getextrema()
            has_alpha = lo_a < 250
            # Distinguish binary cutout vs true semi-transparent alpha
            semi_alpha = False
            mean_nz = 255.0
            if has_alpha:
                hist = alpha_band.histogram()
                mid_cnt = sum(hist[16:240])
                nz_cnt = sum(hist[8:])
                if nz_cnt > 0:
                    semi_alpha = (mid_cnt / nz_cnt) > 0.14
                    mean_nz = sum(i * hist[i] for i in range(8, 256)) / nz_cnt

            is_toon = ("toon" in src.name.lower()) or (max(im.size) <= 64 and min(im.size) <= 64)
            is_sp = any(k in src.name.lower() for k in ("sp", "matcap", "metal", "金属"))
            flags = C2_TEX_SRGB
            if has_alpha: flags |= C2_TEX_HAS_ALPHA
            if is_toon:   flags |= C2_TEX_IS_TOON

            dst_name = f"t{idx:02d}.webp"
            dst = out_dir / dst_name
            if not (dst.is_file() and dst.stat().st_size > 0):
                if is_toon or max(im.size) <= 256:
                    im.save(dst, format="WEBP", lossless=True, quality=100)
                else:
                    im.save(dst, format="WEBP", quality=92, method=5)

            info = {
                "file": f"assets/textures/{model_id}/{dst_name}",
                "flags": flags,
                "has_alpha": has_alpha,
                "semi_alpha": semi_alpha,
                "mean_nz_alpha": mean_nz,
                "src_name": src.name.lower(),
            }
            seen[src] = info
            results.append(info)
    return results


def classify_phys_kind(rb_name: str, bone_name: str, bone_pos: list[float],
                       head_y: float, chest_y: float, waist_y: float) -> int:
    s = (rb_name + " " + bone_name).lower()
    if any(k in s for k in ("胸", "乳", "bust", "oppai", "boob")):
        return C2_PHYS_BREAST
    if any(k in s for k in ("footprop", "假面", "領結", "领结", "項鏈", "项链", "耳", "尾", "翼", "翅", "wing", "tail", "ear", "bag", "飾", "饰", "羽", "角", "冠")) or \
       bone_name.startswith(("w_", "W_")):
        return C2_PHYS_ACCESSORY
    if any(k in s for k in ("裙", "skirt", "スカ", "ドレス", "dress", "前簾", "前帘", "衣下", "下摆", "下擺", "小擺", "小摆")) or \
       bone_name.startswith(("q_", "Q_")) or \
       (len(bone_name) >= 2 and bone_name[0] in ("q", "Q") and bone_name[1:2].isdigit()):
        return C2_PHYS_SKIRT
    if any(k in s for k in ("髪", "发", "髮", "hair", "もみ", "前髪", "後髪", "横髪", "左bf", "右bf", "左cf", "右cf", "劉海", "刘海")):
        return C2_PHYS_HAIR
    if any(k in s for k in ("袖", "帯", "带", "リボン", "ribbon", "bow", "tie", "sash", "披风", "披風", "cape", "mantle", "マフラー", "スカーフ", "scarf", "肩帶", "肩带", "wd_", "lace")):
        return C2_PHYS_RIBBON
    # Spatial heuristic fallback
    y = bone_pos[1]
    if y >= head_y - 0.14:
        return C2_PHYS_HAIR
    if y <= waist_y + 0.06:
        return C2_PHYS_SKIRT
    return C2_PHYS_RIBBON


def build_c2pack(pmx_path: Path, model_id: str, out_pack_gz: Path, out_tex_root: Path) -> dict[str, Any]:
    pmx = parse_pmx(pmx_path)
    pmx_dir = pmx_path.parent
    verts = pmx["verts"]
    indices = pmx["indices"]
    bones = pmx["bones"]
    materials = pmx["materials"]
    n_verts = len(verts)
    n_bones = len(bones)

    # 1. Compute true standing sole Y from foot/ankle/shoe vertices (ignoring hidden a=0 meshes & floating tails!)
    bone_map = {b["name"]: b["idx"] for b in bones}
    hidden_mats = {mi for mi, m in enumerate(materials) if m["diffuse"][3] <= 0.001}
    visible_verts = set()
    for mi, m in enumerate(materials):
        if mi in hidden_mats:
            continue
        off, cnt = m["index_offset"], m["index_count"]
        for k in range(off, off + cnt):
            visible_verts.add(indices[k])

    foot_bones = {bone_map[n] for n in ("左足首", "右足首", "左つま先", "右つま先", "左足首D", "右足首D") if n in bone_map}
    sole_ys = [verts[vi][1] for vi in visible_verts if verts[vi][9][0] in foot_bones]
    if sole_ys:
        sole_y = min(sole_ys)
    else:
        sole_y = min((verts[vi][1] for vi in visible_verts), default=0.0)

    # Shift entire model vertically so standing sole sits cleanly at y = 0.0
    if abs(sole_y) > 1e-4:
        verts = [(v[0], v[1] - sole_y, v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10]) for v in verts]
        for b in bones:
            b["pos"][1] -= sole_y
        for rb in pmx["rbs"]:
            rb["pos"][1] -= sole_y

    # Measure canonical heights & arm rest slope
    head_y  = bones[bone_map["頭"]]["pos"][1] if "頭" in bone_map else 1.45
    chest_y = bones[bone_map["上半身2"]]["pos"][1] if "上半身2" in bone_map else (
              bones[bone_map["上半身"]]["pos"][1] if "上半身" in bone_map else 1.15)
    waist_y = bones[bone_map["下半身"]]["pos"][1] if "下半身" in bone_map else 0.90

    # Top of head / visible character height (clamped to realistic standing height above head_y)
    vis_max_y = max((verts[vi][1] for vi in visible_verts), default=head_y + 0.22)
    model_height = min(max(head_y + 0.22, 1.2), max(head_y + 0.34, min(vis_max_y, head_y + 0.45)))

    arm_slope_rad = -0.66
    if "左腕" in bone_map and "左ひじ" in bone_map:
        p1 = bones[bone_map["左腕"]]["pos"]
        p2 = bones[bone_map["左ひじ"]]["pos"]
        arm_slope_rad = math.atan2(p2[1] - p1[1], max(1e-4, abs(p2[0] - p1[0])))

    # 2. Precompute position-welded smooth vertex normals (sdir) for crack-free outlines!
    pos_buckets: dict[tuple[int, int, int], list[int]] = defaultdict(list)
    for vi, v in enumerate(verts):
        key = (round(v[0] * 2500.0), round(v[1] * 2500.0), round(v[2] * 2500.0))
        pos_buckets[key].append(vi)

    sdirs = [(0.0, 1.0, 0.0)] * n_verts
    for grp in pos_buckets.values():
        sx = sy = sz = 0.0
        for vi in grp:
            sx += verts[vi][3]; sy += verts[vi][4]; sz += verts[vi][5]
        sn = v3_norm((sx, sy, sz))
        for vi in grp:
            sdirs[vi] = sn

    # 3. Convert textures to WebP & inspect alpha properties
    tex_infos = analyze_and_convert_textures(pmx_dir, pmx["textures"], model_id, out_tex_root)

    # 4. Smart Material Classification (eliminates coplanar Z-fighting & thin-cloth outline speckles!)
    opaque_pos_keys: set[tuple[int, int, int]] = set()
    packed_mats = []
    for mi, m in enumerate(materials):
        mname = m["name"]
        mlow = mname.lower()
        alpha = m["diffuse"][3]
        dflags = m["dflags"]
        smode = m["sphere_mode"]
        tidx = m["tex_idx"]
        tinfo = tex_infos[tidx] if 0 <= tidx < len(tex_infos) else None
        has_alpha_tex = bool(tinfo and tinfo["has_alpha"])
        semi_alpha_tex = bool(tinfo and tinfo["semi_alpha"])
        tex_src = tinfo["src_name"] if tinfo else ""

        flags = 0
        if dflags & 0x01: flags |= C2_MAT_DOUBLE_SIDED
        if dflags & 0x10: flags |= C2_MAT_DRAW_EDGE

        if any(k in mname for k in ("颜", "顔", "顏", "face", "脸")) and not any(k in mname for k in ("赤", "红", "紅", "照")):
            flags |= C2_MAT_IS_FACE
        if any(k in mname for k in ("目", "瞳", "eye", "白目", "目光", "星目")):
            flags |= C2_MAT_IS_EYE
        if any(k in mname for k in ("髪", "发", "髮", "hair")):
            flags |= C2_MAT_IS_HAIR
        if any(k in mname for k in ("肌", "体2", "手", "skin")) and not any(k in mname for k in ("衣", "著")):
            flags |= C2_MAT_IS_SKIN
        if any(k in mname for k in ("裙", "袖", "帶", "带", "披风", "披風", "花邊", "尾", "前簾", "前帘", "裙擺")):
            flags |= C2_MAT_THIN_CLOTH

        # Sample vertices of this material to check coplanar overlap with earlier opaque materials
        off, cnt = m["index_offset"], m["index_count"]
        sample_step = max(3, (cnt // 300) * 3)
        mat_keys = []
        overlap = 0
        for k in range(off, off + cnt, sample_step):
            vi = indices[k]
            v = verts[vi]
            pk = (round(v[0] * 1000.0), round(v[1] * 1000.0), round(v[2] * 1000.0))
            mat_keys.append(pk)
            if pk in opaque_pos_keys:
                overlap += 1
        overlap_ratio = overlap / max(1, len(mat_keys))

        render_order = 0
        if alpha <= 0.001:
            flags |= C2_MAT_HIDDEN
        elif smode == 2 and (mname.endswith("+") or semi_alpha_tex or "sp" in tex_src or "+" in tex_src):
            # Additive specular sheen overlay (髮+, 发+, 衣+, 鞋+, Weapon+, etc.)
            flags |= C2_MAT_COPLANAR_OVERLAY | C2_MAT_ADDITIVE | C2_MAT_ALPHA_BLEND
            flags &= ~C2_MAT_DRAW_EDGE
            render_order = 1
        elif (overlap_ratio > 0.30 and (has_alpha_tex or alpha < 0.99 or mname in ("肌2", "手2", "体s", "肌2衣", "肌二2著+", "体下+"))) or \
             any(k in mname for k in ("目影", "目光", "星目", "照れ", "脸红", "颜赤")):
            # Coplanar alpha overlay (stockings 肌2 over 体2, cloth sheen 体s, eye shadow/highlight!)
            flags |= C2_MAT_COPLANAR_OVERLAY | C2_MAT_ALPHA_BLEND
            flags &= ~C2_MAT_DRAW_EDGE
            render_order = 1
        elif alpha < 0.96 or (semi_alpha_tex and any(k in mlow for k in ("角", "面纱", "镜片", "veil", "glass", "glow", "光", "alpha", "biaoq", "翅"))):
            flags |= C2_MAT_ALPHA_BLEND
            flags &= ~C2_MAT_DRAW_EDGE
            render_order = 2
        elif has_alpha_tex:
            # Cutout (eyelashes 睫, lace trims, hair tips, stickers)
            flags |= C2_MAT_ALPHA_TEST
            render_order = 0
            # Keep opaque vertices for overlap tracking
            if not any(k in mname for k in ("睫", "眉", "biaoq")):
                for k in range(off, off + cnt, max(1, cnt // 4000)):
                    v = verts[indices[k]]
                    opaque_pos_keys.add((round(v[0]*1000.0), round(v[1]*1000.0), round(v[2]*1000.0)))
        else:
            render_order = 0
            for k in range(off, off + cnt, max(1, cnt // 4000)):
                v = verts[indices[k]]
                opaque_pos_keys.add((round(v[0]*1000.0), round(v[1]*1000.0), round(v[2]*1000.0)))

        # Suppress outlines on inner linings, eyebrows/lashes, mouth interior, expression stickers, thin double-sided back shells
        if any(k in mname for k in ("内", "睫", "眉", "二重", "口", "舌", "齒", "齿", "biaoq", "目光", "目影", "星目", "白目", "目白")):
            flags &= ~C2_MAT_DRAW_EDGE
        if (flags & C2_MAT_DOUBLE_SIDED) and (flags & C2_MAT_THIN_CLOTH):
            # Keep soft outline only if edge_size is small; double-sided thin skirts have backface culling issues in hull pass
            flags &= ~C2_MAT_DRAW_EDGE

        packed_mats.append({
            "name": mname, "diffuse": m["diffuse"], "specular": m["specular"], "ambient": m["ambient"],
            "edge_color": m["edge_color"], "edge_size": m["edge_size"],
            "tex_idx": tidx if 0 <= tidx < len(tex_infos) else -1,
            "sphere_idx": m["sphere_idx"] if 0 <= m["sphere_idx"] < len(tex_infos) else -1,
            "sphere_mode": smode, "flags": flags,
            "index_offset": off, "index_count": cnt, "render_order": render_order,
        })

    # 5. Flatten Morphs (vertex + group -> pure vertex deltas)
    def collect_morph_deltas(mi: int, scale: float, depth: int, acc: dict[int, list[float]]) -> None:
        if depth > 4 or mi < 0 or mi >= len(pmx["morphs"]):
            return
        mo = pmx["morphs"][mi]
        if mo["type"] == 1:
            for vi, dx, dy, dz in mo["items"]:
                if vi >= n_verts: continue
                if vi in acc:
                    acc[vi][0] += dx * scale; acc[vi][1] += dy * scale; acc[vi][2] += dz * scale
                else:
                    acc[vi] = [dx * scale, dy * scale, dz * scale]
        elif mo["type"] == 0:
            for sub_i, sub_w in mo["items"]:
                if abs(sub_w) > 1e-4:
                    collect_morph_deltas(sub_i, scale * sub_w, depth + 1, acc)

    packed_morphs = []
    packed_deltas = []
    used_tags = set()
    for mi, mo in enumerate(pmx["morphs"]):
        if mo["type"] not in (0, 1):
            continue
        acc: dict[int, list[float]] = {}
        collect_morph_deltas(mi, 1.0, 0, acc)
        if not acc:
            continue
        d_off = len(packed_deltas)
        for vi, d in acc.items():
            if d[0]*d[0] + d[1]*d[1] + d[2]*d[2] > 1e-12:
                packed_deltas.append((vi, d[0], d[1], d[2]))
        d_cnt = len(packed_deltas) - d_off
        if d_cnt == 0:
            continue
        tag = MORPH_TAG_MAP.get(mo["name"], 0)
        if tag in used_tags:
            tag = 0
        elif tag > 0:
            used_tags.add(tag)
        packed_morphs.append({
            "name": mo["name"], "hash": sjis15_hash(mo["name"]),
            "delta_offset": d_off, "delta_count": d_cnt, "tag": tag,
        })

    # 6. Build Colliders (PMX kinematic rigid bodies + core safety capsules!)
    colliders = []
    for rb in pmx["rbs"]:
        if rb["mode"] != 0:
            continue
        bi = rb["bone"]
        if bi < 0 or bi >= n_bones:
            continue
        bp = bones[bi]["pos"]
        loc_c = (rb["pos"][0] - bp[0], rb["pos"][1] - bp[1], rb["pos"][2] - bp[2])
        q_rh = euler_yxz_pmx_to_rh_quat(*rb["rot"])
        sx, sy, sz = rb["size"]
        grp = min(15, max(0, rb["group"]))

        col_mask_c = rb["ncm"] & 0xFFFF
        if rb["shape"] == 0: # Sphere
            rad = max(0.006, min(sx, 0.25))
            colliders.append((bi, C2_COL_SPHERE, grp, col_mask_c, loc_c, loc_c, (0, 0, 0, 1), rad))
        elif rb["shape"] == 2: # Capsule (PMX capsule axis is local Y, height=sy, radius=sx)
            rad = max(0.006, min(sx, 0.22))
            half_h = max(0.0, min(sy * 0.5, 0.35))
            ax = q_rot_v3(q_rh, (0.0, half_h, 0.0))
            p0 = (loc_c[0] - ax[0], loc_c[1] - ax[1], loc_c[2] - ax[2])
            p1 = (loc_c[0] + ax[0], loc_c[1] + ax[1], loc_c[2] + ax[2])
            colliders.append((bi, C2_COL_CAPSULE, grp, col_mask_c, p0, p1, (0, 0, 0, 1), rad))
        elif rb["shape"] == 1: # Box (PMX size is half-extents)
            hx = max(0.005, min(sx, 0.30))
            hy = max(0.005, min(sy, 0.30))
            hz = max(0.005, min(sz, 0.30))
            colliders.append((bi, C2_COL_BOX, grp, col_mask_c, loc_c, (hx, hy, hz), q_rh, 0.004))

    # Add clean safety capsules (group 14 = legs, group 15 = torso/arms/head)
    SAFETY_LEGS = 14
    SAFETY_BODY = 15
    def add_bone_capsule(b_start: str, b_end: str, rad: float, grp_id: int, shrink: float = 0.08):
        if b_start not in bone_map or b_end not in bone_map:
            return
        i0, i1 = bone_map[b_start], bone_map[b_end]
        p0, p1 = bones[i0]["pos"], bones[i1]["pos"]
        dx, dy, dz = p1[0]-p0[0], p1[1]-p0[1], p1[2]-p0[2]
        a = (dx * shrink, dy * shrink, dz * shrink)
        b = (dx * (1.0 - shrink), dy * (1.0 - shrink), dz * (1.0 - shrink))
        colliders.append((i0, C2_COL_CAPSULE, grp_id, 0xFFFF, a, b, (0, 0, 0, 1), rad))

    add_bone_capsule("左足", "左ひざ", 0.062, SAFETY_LEGS, 0.06)
    add_bone_capsule("右足", "右ひざ", 0.062, SAFETY_LEGS, 0.06)
    add_bone_capsule("左ひざ", "左足首", 0.046, SAFETY_LEGS, 0.06)
    add_bone_capsule("右ひざ", "右足首", 0.046, SAFETY_LEGS, 0.06)
    add_bone_capsule("左腕", "左ひじ", 0.034, SAFETY_BODY, 0.10)
    add_bone_capsule("右腕", "右ひじ", 0.034, SAFETY_BODY, 0.10)
    add_bone_capsule("左ひじ", "左手首", 0.028, SAFETY_BODY, 0.08)
    add_bone_capsule("右ひじ", "右手首", 0.028, SAFETY_BODY, 0.08)
    add_bone_capsule("下半身", "上半身2", 0.078, SAFETY_BODY, 0.06)
    if "頭" in bone_map:
        hi = bone_map["頭"]
        colliders.append((hi, C2_COL_SPHERE, SAFETY_BODY, 0xFFFF, (0.0, 0.092, -0.015), (0.0, 0.092, -0.015), (0, 0, 0, 1), 0.088))

    # 7. Extract Dynamic Physics Nodes & Lateral Cloth Ring Links from PMX Rigid Bodies & Joints!
    rb_by_bone: dict[int, dict[str, Any]] = {}
    dyn_bones: set[int] = set()
    for rb in pmx["rbs"]:
        if rb["mode"] in (1, 2) and 0 <= rb["bone"] < n_bones:
            bi = rb["bone"]
            # Never override core humanoid standard bones with physics!
            if STD_BONE_MAP.get(bones[bi]["name"], 0) != 0:
                continue
            if bi not in rb_by_bone:
                rb_by_bone[bi] = rb
                dyn_bones.add(bi)

    # Children map for computing exact segment tips
    bone_children: dict[int, list[int]] = defaultdict(list)
    for b in bones:
        if 0 <= b["parent"] < n_bones:
            bone_children[b["parent"]].append(b["idx"])

    # Compute joint angular limits per dynamic bone & extract lateral cross-links!
    bone_max_ang: dict[int, float] = {}
    raw_links: list[tuple[int, int, float]] = []
    for jt in pmx["joints"]:
        ra, rb_ = jt["a"], jt["b"]
        if not (0 <= ra < len(pmx["rbs"]) and 0 <= rb_ < len(pmx["rbs"])):
            continue
        ba = pmx["rbs"][ra]["bone"]
        bb = pmx["rbs"][rb_]["bone"]
        if bb in dyn_bones:
            ang = max(
                abs(jt["rmin"][0]), abs(jt["rmax"][0]),
                abs(jt["rmin"][1]), abs(jt["rmax"][1]),
                abs(jt["rmin"][2]), abs(jt["rmax"][2]),
            )
            if ang > 0.01:
                bone_max_ang[bb] = max(bone_max_ang.get(bb, 0.0), ang)
        # Lateral cross-link: joint connecting TWO dynamic bones that are NOT parent-child!
        if ba in dyn_bones and bb in dyn_bones and ba != bb:
            if bones[ba]["parent"] != bb and bones[bb]["parent"] != ba:
                raw_links.append((ba, bb, 0.65))

    # Sort dynamic bones in topological parent-before-child order
    phys_order: list[int] = []
    visited_p: set[int] = set()
    def visit_p(bi: int):
        if bi in visited_p or bi not in dyn_bones:
            return
        pb = bones[bi]["parent"]
        if pb in dyn_bones:
            visit_p(pb)
        visited_p.add(bi)
        phys_order.append(bi)
    for bi in sorted(dyn_bones):
        visit_p(bi)

    bone_to_pnode: dict[int, int] = {bi: idx for idx, bi in enumerate(phys_order)}
    phys_nodes = []
    node_tip_rest: list[list[float]] = []

    for ni, bi in enumerate(phys_order):
        b = bones[bi]
        rb = rb_by_bone[bi]
        pb = b["parent"]
        parent_node = bone_to_pnode.get(pb, -1)

        # Find kinematic ancestor bone
        anc = pb
        guard = 0
        while anc in dyn_bones and guard < 64:
            anc = bones[anc]["parent"]
            guard += 1
        if anc < 0 or anc >= n_bones:
            anc = max(0, pb)

        # Determine exact tip world position in rest pose
        kids = bone_children.get(bi, [])
        dyn_kids = [k for k in kids if k in dyn_bones]
        if dyn_kids:
            # Average of dynamic children head positions (exact for linear chains!)
            tx = sum(bones[k]["pos"][0] for k in dyn_kids) / len(dyn_kids)
            ty = sum(bones[k]["pos"][1] for k in dyn_kids) / len(dyn_kids)
            tz = sum(bones[k]["pos"][2] for k in dyn_kids) / len(dyn_kids)
        elif 0 <= b["tail_idx"] < n_bones:
            tx, ty, tz = bones[b["tail_idx"]]["pos"]
        else:
            tx = b["pos"][0] + b["tail_off"][0]
            ty = b["pos"][1] + b["tail_off"][1]
            tz = b["pos"][2] + b["tail_off"][2]

        dx, dy, dz = tx - b["pos"][0], ty - b["pos"][1], tz - b["pos"][2]
        seg_len = math.sqrt(dx*dx + dy*dy + dz*dz)
        if seg_len < 0.012:
            # Leaf bone fallback: use RB center offset or downward vector
            rdx = rb["pos"][0] - b["pos"][0]
            rdy = rb["pos"][1] - b["pos"][1]
            rdz = rb["pos"][2] - b["pos"][2]
            rl = math.sqrt(rdx*rdx + rdy*rdy + rdz*rdz)
            if rl >= 0.012:
                dx, dy, dz, seg_len = rdx, rdy, rdz, rl
            else:
                dx, dy, dz, seg_len = 0.0, -0.045, 0.0, 0.045
        rest_dir = (dx / seg_len, dy / seg_len, dz / seg_len)
        node_tip_rest.append([b["pos"][0] + dx, b["pos"][1] + dy, b["pos"][2] + dz])

        # Head offset from immediate parent bone (used in bake_physics_to_bones)
        if 0 <= pb < n_bones:
            boff = (b["pos"][0] - bones[pb]["pos"][0],
                    b["pos"][1] - bones[pb]["pos"][1],
                    b["pos"][2] - bones[pb]["pos"][2])
        else:
            boff = (b["pos"][0], b["pos"][1], b["pos"][2])

        # For root physics nodes (parent_node < 0), anchor_bone == pb so boff is exact;
        # if parent_node >= 0, verify whether bone head matches parent_node tip!
        if parent_node >= 0:
            ptip = node_tip_rest[parent_node]
            gap = math.sqrt((b["pos"][0]-ptip[0])**2 + (b["pos"][1]-ptip[1])**2 + (b["pos"][2]-ptip[2])**2)
            if gap > 0.018:
                # Branched child not at parent tip: anchor directly to parent bone
                parent_node = -1
                anc = pb

        kind = classify_phys_kind(rb["name"], b["name"], b["pos"], head_y, chest_y, waist_y)

        # PMX binary stores the Bullet collision mask directly: bit g == 1 means COLLIDES with group g!
        pmx_mask = rb["ncm"] & 0x3FFF

        # Tuned per-class physics parameters (best-in-class drape + zero clipping!)
        rb_rad = max(0.010, min(rb["size"][0], 0.045))
        if kind == C2_PHYS_HAIR:
            grav = 1.05
            stiff = 0.036   # Silky natural gravity cascade (zero wing splay!)
            damp = 0.16
            max_ang = min(max(bone_max_ang.get(bi, 1.05), 0.95), 1.48)
            rad = max(0.012, min(rb_rad, 0.024))
            col_mask = pmx_mask | (1 << SAFETY_BODY)
        elif kind == C2_PHYS_SKIRT:
            grav = 0.88
            stiff = 0.18    # Preserves crisp pleated bell silhouette while flowing over legs
            damp = 0.18
            max_ang = min(max(bone_max_ang.get(bi, 0.75), 0.55), 1.08)
            rad = max(0.016, min(rb_rad, 0.030))
            col_mask = pmx_mask | (1 << SAFETY_LEGS) | (1 << SAFETY_BODY)
        elif kind == C2_PHYS_RIBBON:
            grav = 1.18
            stiff = 0.028   # Fluid silk ribbon drape (never sticks diagonally like wire!)
            damp = 0.15
            max_ang = min(max(bone_max_ang.get(bi, 1.15), 1.05), 1.52)
            rad = max(0.012, min(rb_rad, 0.024))
            col_mask = pmx_mask | (1 << SAFETY_LEGS) | (1 << SAFETY_BODY)
        elif kind == C2_PHYS_BREAST:
            grav = 0.12
            stiff = 0.52
            damp = 0.30
            max_ang = 0.18
            rad = 0.012
            col_mask = 0    # Never explode chest off torso colliders!
        else: # Accessory / wings / ears / tail
            grav = 0.28
            stiff = 0.34
            damp = 0.22
            max_ang = min(max(bone_max_ang.get(bi, 0.52), 0.32), 0.80)
            rad = max(0.012, min(rb_rad, 0.026))
            col_mask = pmx_mask

        phys_nodes.append({
            "bone_idx": bi, "parent_node": parent_node, "anchor_bone": anc,
            "kind": kind, "group": min(15, max(0, rb["group"])), "col_mask": col_mask,
            "rest_dir": rest_dir, "rest_len": seg_len, "radius": rad,
            "gravity_scale": grav, "stiffness": stiff, "damping": damp,
            "max_angle_rad": max_ang, "bone_offset": boff,
        })

    # Build lateral cloth/skirt ring links (deduplicated)
    seen_links: set[tuple[int, int]] = set()
    phys_links = []
    for ba, bb, stiff in raw_links:
        na, nb_ = bone_to_pnode[ba], bone_to_pnode[bb]
        if na > nb_: na, nb_ = nb_, na
        if (na, nb_) in seen_links: continue
        seen_links.add((na, nb_))
        pa, pb_ = node_tip_rest[na], node_tip_rest[nb_]
        dist = math.sqrt((pa[0]-pb_[0])**2 + (pa[1]-pb_[1])**2 + (pa[2]-pb_[2])**2)
        if 0.005 < dist < 0.35:
            phys_links.append((na, nb_, dist, stiff, 0.82, 1.18))

    # Auto-link nearby skirt ring nodes at the same height if PMX had few lateral skirt joints
    skirt_nodes = [ni for ni, nd in enumerate(phys_nodes) if nd["kind"] == C2_PHYS_SKIRT]
    if len(skirt_nodes) >= 6:
        for ni in skirt_nodes:
            pi = node_tip_rest[ni]
            # Find up to 2 nearest skirt neighbors at similar height (not same chain!)
            cands = []
            for nj in skirt_nodes:
                if nj == ni: continue
                if phys_nodes[ni]["parent_node"] == nj or phys_nodes[nj]["parent_node"] == ni:
                    continue
                pj = node_tip_rest[nj]
                if abs(pi[1] - pj[1]) > 0.045: continue
                d = math.sqrt((pi[0]-pj[0])**2 + (pi[1]-pj[1])**2 + (pi[2]-pj[2])**2)
                if 0.012 < d < 0.14:
                    cands.append((d, nj))
            cands.sort()
            for d, nj in cands[:2]:
                a, b_ = (ni, nj) if ni < nj else (nj, ni)
                if (a, b_) not in seen_links:
                    seen_links.add((a, b_))
                    phys_links.append((a, b_, d, 0.55, 0.84, 1.16))

    # 8. Serialize C2PACK02 binary (16-byte aligned sections)
    def align16(buf: bytearray):
        rem = len(buf) & 15
        if rem: buf.extend(b"\x00" * (16 - rem))

    body = bytearray()
    header_size = 136  # 8 + 25*4 + 6*4 + 2*4 = 140 -> align to 144
    HDR_FMT = "<8s25I6f2I"
    hdr_len = struct.calcsize(HDR_FMT)
    assert hdr_len == 140
    body.extend(b"\x00" * 144)

    # Verts (64B)
    align16(body); off_verts = len(body)
    for vi, v in enumerate(verts):
        sn = sdirs[vi]
        w_u16 = [int(round(max(0.0, min(1.0, w)) * 65535.0)) for w in v[10]]
        s_w = sum(w_u16)
        if s_w != 65535:
            w_u16[0] = max(0, min(65535, w_u16[0] + (65535 - s_w)))
        body.extend(struct.pack(
            "<3f3f3f2ff4H4H",
            v[0], v[1], v[2], v[3], v[4], v[5], sn[0], sn[1], sn[2],
            v[6], v[7], v[8],
            v[9][0], v[9][1], v[9][2], v[9][3],
            w_u16[0], w_u16[1], w_u16[2], w_u16[3],
        ))

    # Indices (4B)
    align16(body); off_indices = len(body)
    body.extend(struct.pack(f"<{len(indices)}I", *indices))

    # Textures (112B)
    align16(body); off_textures = len(body)
    for ti in tex_infos:
        fb = ti["file"].encode("utf-8")[:95]
        fb = fb + b"\x00" * (96 - len(fb))
        body.extend(fb)
        body.extend(struct.pack("<4I", ti["flags"], 0, 0, 0))

    # Materials (96B)
    align16(body); off_materials = len(body)
    for m in packed_mats:
        body.extend(struct.pack(
            "<4f4f3ff4fii6I",
            *m["diffuse"], *m["specular"], *m["ambient"], m["edge_size"], *m["edge_color"],
            m["tex_idx"], m["sphere_idx"], m["sphere_mode"], m["flags"],
            m["index_offset"], m["index_count"], m["render_order"], 0,
        ))

    # Bones (56B)
    align16(body); off_bones = len(body)
    for b in bones:
        bf = 0
        pf = b["pmx_flags"]
        if pf & 0x0100: bf |= C2_BONE_APPEND_ROT
        if pf & 0x0200: bf |= C2_BONE_APPEND_MOVE
        if pf & 0x1000: bf |= C2_BONE_AFTER_PHYSICS
        if pf & 0x0020: bf |= C2_BONE_IS_IK
        if pf & 0x0080: bf |= C2_BONE_APPEND_LOCAL
        if b["idx"] in dyn_bones: bf |= C2_BONE_IS_PHYS
        if 0 <= b["tail_idx"] < n_bones:
            tail = bones[b["tail_idx"]]["pos"]
        else:
            tail = [b["pos"][0]+b["tail_off"][0], b["pos"][1]+b["tail_off"][1], b["pos"][2]+b["tail_off"][2]]
        sid = STD_BONE_MAP.get(b["name"], 0)
        body.extend(struct.pack(
            "<QiiiI3f3ffHH",
            sjis15_hash(b["name"]), b["parent"], b["grant_parent"], b["layer"], bf,
            b["pos"][0], b["pos"][1], b["pos"][2],
            tail[0], tail[1], tail[2], b["grant_rate"], sid, 0,
        ))

    # IK (24B) & IK Links (32B)
    flat_ik_links = []
    align16(body); off_ik = len(body)
    for bi, target, loops, lim_rad, links in pmx["iks"]:
        l_off = len(flat_ik_links)
        flat_ik_links.extend(links)
        body.extend(struct.pack("<iiIfII", bi, target, loops, lim_rad, l_off, len(links)))

    align16(body); off_ik_links = len(body)
    for lbi, hlim, lmin, lmax in flat_ik_links:
        body.extend(struct.pack("<iI3f3f", lbi, hlim, *lmin, *lmax))

    # Morphs (24B) & Deltas (16B)
    align16(body); off_morphs = len(body)
    for mo in packed_morphs:
        body.extend(struct.pack("<Q4I", mo["hash"], mo["delta_offset"], mo["delta_count"], mo["tag"], 0))

    align16(body); off_morph_deltas = len(body)
    for vi, dx, dy, dz in packed_deltas:
        body.extend(struct.pack("<I3f", vi, dx, dy, dz))

    # Colliders (64B)
    align16(body); off_colliders = len(body)
    for bi, shp, grp, flg, p0, p1, q, rad in colliders:
        body.extend(struct.pack("<iBBH3f3f4ff3I", bi, shp, grp, flg, *p0, *p1, *q, rad, 0, 0, 0))

    # Phys Nodes (64B)
    align16(body); off_phys_nodes = len(body)
    for nd in phys_nodes:
        body.extend(struct.pack(
            "<iiiBBH3f6f3f",
            nd["bone_idx"], nd["parent_node"], nd["anchor_bone"],
            nd["kind"], nd["group"], nd["col_mask"],
            *nd["rest_dir"], nd["rest_len"], nd["radius"],
            nd["gravity_scale"], nd["stiffness"], nd["damping"], nd["max_angle_rad"],
            *nd["bone_offset"],
        ))

    # Phys Links (20B)
    align16(body); off_phys_links = len(body)
    for a, b_, rd, st, mn, mx in phys_links:
        body.extend(struct.pack("<HH4f", a, b_, rd, st, mn, mx))

    # Write header
    hdr = struct.pack(
        HDR_FMT,
        b"C2PACK02", 2,
        n_verts, len(indices), len(tex_infos), len(packed_mats), n_bones,
        len(pmx["iks"]), len(flat_ik_links), len(packed_morphs), len(packed_deltas),
        len(colliders), len(phys_nodes), len(phys_links),
        off_verts, off_indices, off_textures, off_materials, off_bones,
        off_ik, off_ik_links, off_morphs, off_morph_deltas,
        off_colliders, off_phys_nodes, off_phys_links,
        model_height, head_y, chest_y, waist_y, arm_slope_rad, 0.35, 0, 0,
    )
    body[:hdr_len] = hdr

    out_pack_gz.parent.mkdir(parents=True, exist_ok=True)
    with gzip.open(out_pack_gz, "wb", compresslevel=7) as gz:
        gz.write(body)

    gz_bytes = out_pack_gz.stat().st_size
    n_hid = sum(1 for m in packed_mats if m["flags"] & C2_MAT_HIDDEN)
    n_ovl = sum(1 for m in packed_mats if m["flags"] & C2_MAT_COPLANAR_OVERLAY)
    print(f"[PACK] {model_id:22s}: verts={n_verts:6d} tris={len(indices)//3:6d} bones={n_bones:4d} "
          f"mats={len(packed_mats):2d}(hid={n_hid},ovl={n_ovl}) cols={len(colliders):3d} "
          f"phys={len(phys_nodes):3d} links={len(phys_links):3d} H={model_height:.2f}m -> {gz_bytes/1048576:.2f} MB")
    return {
        "verts": n_verts, "tris": len(indices) // 3, "bones": n_bones,
        "packBytes": gz_bytes, "height": round(model_height, 3),
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("pmx", type=Path)
    ap.add_argument("model_id")
    ap.add_argument("out_pack_gz", type=Path)
    ap.add_argument("out_tex_root", type=Path)
    args = ap.parse_args()
    build_c2pack(args.pmx, args.model_id, args.out_pack_gz, args.out_tex_root)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
