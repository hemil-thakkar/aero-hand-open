#!/usr/bin/env python3
"""Parametric slip-on tactile sensor sleeve for the Aero Hand Open fingertip.

First-pass, software-only CAD. All numbers are FIRST GUESSES to be tuned on a
test print. No material values are measured or assumed.

How the model is built
----------------------
1. Load a fingertip link STL (default: right_index_tip_link.STL, units = m).
   The STL is a thin open shell (a cap that mounts on the distal link) with
   an open slot and socket, so the fit envelope is its convex hull: a solid
   fingertip shape that fills the internal openings without changing the
   outer surface. The sleeve cavity is the offset of that envelope, cut at
   the base plane, so the base stays open for the fingertip.
2. Offset the solid fingertip outward by `gap` (sleeve cavity) and by
   `gap + wall` (outside). The solid between the two offsets is the sleeve
   wall. The slicer later replaces this solid wall with a gyroid lattice
   (no top/bottom solid layers).
3. Add a rolled-rim lip at the open end: the inner opening is `lip_press`
   smaller than the fingertip at the rim and tapers to the normal gap over
   `lip_height`. The lip grips the fingertip so the sleeve does not slide off.
4. Raise the outer sleeve top over the board pocket by `top_raise` (v3). This
   moves the magnet + board pocket stack outward so the board pocket does not
   cut into the stock tip link. The tip link STL is not modified.
5. Cut the magnet pocket (opens to the outside) and the board pocket (opens to
   the finger side), both on one axis at the pad centre.
6. Export STL + a section figure + a JSON with the parameters and checks.

The mesh is a SOLID wall. The gyroid lattice comes from the slicer settings in
PRINT_NOTE.md, not from this script.

Run:
    python sleeve.py                                  # index tip, default values (v3, raised top, 6.9 x 10.4 x 1.8 pocket)
    python sleeve.py --top-raise 0 --tag sleeve_v3_noraise   # no raised top (pocket cuts the tip link)
    python sleeve.py --gap 0.25 --wall 2.5 --board-w 6 --board-l 6 --tag sleeve_v2_board6
    python sleeve.py --tip ../../ros2/src/aero_hand_open_description/meshes/right_middle_tip_link.STL

Requirements: numpy, scipy, trimesh, scikit-image, matplotlib, rtree, shapely,
fast-simplification (optional, smaller STL).
"""

from __future__ import annotations

import argparse
import json
import os
from dataclasses import asdict, dataclass, fields

import numpy as np
import trimesh
from scipy import ndimage
from skimage import measure

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
DEFAULT_TIP = os.path.join(
    REPO, "ros2", "src", "aero_hand_open_description", "meshes",
    "right_index_tip_link.STL",
)

# 1/16 in x 3/16 in N52 disc magnet (McMaster 5862K139):
# 3/16 in = 4.7625 mm outside diameter, 1/16 in = 1.5875 mm thick,
# magnetised through the thickness. The disc axis lies on the pad axis.
MAG_DIA = 3.0 / 16.0 * 25.4
MAG_LEN = 1.0 / 16.0 * 25.4


@dataclass
class Params:
    # --- sleeve ---
    gap: float = 0.2            # mm, clearance between fingertip and sleeve cavity
    wall: float = 2.0           # mm, sleeve wall thickness (slicer turns it into gyroid)
    lip_press: float = 0.4      # mm, lip reaches this far inside the fingertip envelope at the rim
    lip_height: float = 2.5     # mm, height over which the lip tapers back to the normal gap
    # --- magnet pocket (opens to the outside at the pad centre) ---
    mag_dia: float = MAG_DIA    # mm, magnet diameter
    mag_len: float = MAG_LEN    # mm, magnet thickness = pocket depth direction
    mag_radial_clear: float = 0.2   # mm per side, pocket diameter = mag_dia + 2 * clear
    mag_axial_clear: float = 0.1    # mm, free space under the magnet
    mag_recess: float = 0.6     # mm, magnet top face below the sleeve surface on the axis
    # --- wall between magnet and board ---
    wall_under_mag: float = 0.5     # mm, sleeve material between magnet bottom and board pocket
    # --- board pocket (PLACEHOLDER board, opens to the finger cavity) ---
    # v2: thickness placeholder = 1.6 mm (2-layer PCB). Width/length = the largest
    # centred rectangle that keeps >= 0.5 mm of sleeve skin over the whole pocket
    # (next sizes up drop below 0.5 mm and then break through the curved top).
    board_w: float = 6.5        # mm, board width (lateral, along X) from the fingertip geometry scan
    board_l: float = 10.0       # mm, board length (along the finger) from the fingertip geometry scan
    board_t: float = 1.6        # mm, 2-layer PCB thickness placeholder (chip position and wire exit unknown)
    board_clear: float = 0.2    # mm, clearance on every side of the board
    board_open_below_floor: float = 3.5  # mm, pocket is also cut this far below the board floor so it opens to the finger cavity
    # --- raised outer top (v3): no cut into the stock tip link ---
    top_raise: float = 2.6      # mm, outer sleeve top raised by this along the pad axis over the pocket
    raise_margin: float = 1.5   # mm, raised top extends this far beyond the board pocket footprint
    raise_blend: float = 1.5    # mm, linear taper from the raised top back to the normal wall
    # --- where the sensor stack sits ---
    pad_angle_deg: float = 45.0  # 0 = pad side (-Y), 90 = fingertip apex (+Z)
    pad_x: float = 0.0          # mm, lateral position of the magnet axis
    # --- meshing ---
    pitch: float = 0.1          # mm, voxel size of the internal distance-field grid


# ----------------------------------------------------------------------------
# geometry helpers
# ----------------------------------------------------------------------------

def load_tip(path: str) -> trimesh.Trimesh:
    m = trimesh.load(path, process=True)
    if m.extents.max() < 1.0:          # STL is in metres
        m.apply_scale(1000.0)          # -> millimetres
    return m


def axis_frame(tip: trimesh.Trimesh, p: Params):
    """Contact point p0 on the tip surface and unit vectors d (outward),
    u (lateral, +X), v (toggle in the finger-length direction)."""
    a = np.radians(p.pad_angle_deg)
    d = np.array([0.0, -np.cos(a), np.sin(a)])
    u = np.array([1.0, 0.0, 0.0])
    v = np.cross(d, u)
    v /= np.linalg.norm(v)
    pts, _ = trimesh.sample.sample_surface(tip, 400000, seed=0)   # fixed seed: repeatable axis
    pts = pts + p.pad_x * u
    p0 = pts[np.argmax(pts @ d)]
    return p0, d, u, v


def voxelize_z(tip: trimesh.Trimesh, xs, ys, zs):
    """Inside/outside of a watertight mesh on a grid, by z-ray parity.
    xs, ys, zs are cell-centre coordinates (mm)."""
    V = tip.vertices
    F = tip.faces
    A = V[F[:, 0]]
    E1 = V[F[:, 1]] - A
    E2 = V[F[:, 2]] - A
    dirv = np.array([0.0, 0.0, -1.0])
    h = np.cross(dirv, E2)                     # (nF, 3)
    det = np.einsum("ij,ij->i", E1, h)
    ok = np.abs(det) > 1e-12
    inv = np.zeros_like(det)
    inv[ok] = 1.0 / det[ok]
    nx, ny, nz = len(xs), len(ys), len(zs)
    occ = np.zeros((nx, ny, nz), dtype=bool)
    ztop = zs[-1] + 10.0
    XX, YY = np.meshgrid(xs, ys, indexing="ij")
    cols = np.stack([XX.ravel(), YY.ravel()], axis=1)
    hits = np.full((cols.shape[0], len(F)), np.nan, dtype=np.float64)
    CH = 1500
    for s in range(0, cols.shape[0], CH):
        c = cols[s:s + CH]
        o = np.stack([c[:, 0], c[:, 1], np.full(len(c), ztop)], axis=1)
        av = o[:, None, :] - A[None, :, :]
        uu = inv[None, :] * np.einsum("cfj,fj->cf", av, h)
        q = np.cross(av, E1[None, :, :])
        vv = inv[None, :] * (q @ dirv)
        t = inv[None, :] * np.einsum("cfj,fj->cf", q, E2)
        hit = ok[None, :] & (uu >= 0) & (vv >= 0) & (uu + vv <= 1) & (t > 0)
        zh = np.where(hit, ztop - t, np.nan)
        zh.sort(axis=1)
        hits[s:s + CH] = zh
    hits = hits.reshape(nx, ny, -1)
    for ix in range(nx):
        for iy in range(ny):
            zz = hits[ix, iy]
            zz = np.sort(zz[~np.isnan(zz)])
            if len(zz) > 1:                    # merge double hits on shared edges/vertices
                keep = np.concatenate([[True], np.diff(zz) > 1e-6])
                zz = zz[keep]
            for k in range(0, len(zz) - 1, 2):
                z_lo, z_hi = zz[k], zz[k + 1]
                if z_hi - z_lo < 1e-9:
                    continue
                k0 = np.searchsorted(zs, z_lo, side="right")
                k1 = np.searchsorted(zs, z_hi, side="left")
                if k1 > k0:
                    occ[ix, iy, k0:k1] = True
    return occ


def edt_sdf(occ: np.ndarray, pitch: float) -> np.ndarray:
    """Approximate signed distance (mm), positive outside `occ`."""
    d_out = ndimage.distance_transform_edt(~occ).astype(np.float32) * pitch
    d_in = ndimage.distance_transform_edt(occ).astype(np.float32) * pitch
    return d_out - d_in


# ----------------------------------------------------------------------------
# main build
# ----------------------------------------------------------------------------

def build(tip_path: str, p: Params, out_dir: str, tag: str,
          make_figure: bool = True, max_faces: int = 140000):
    tip = load_tip(tip_path)
    p0, d, u, v = axis_frame(tip, p)
    A0 = p0 + (p.gap + p.wall) * d         # unraised outer sleeve surface on the magnet axis (mm)
    raise_h = p.top_raise
    A = A0 + raise_h * d                   # raised outer top on the axis: reference for the pockets
    tip_b = tip.bounds
    zb = float(tip_b[0][2])

    # ---- derived pocket geometry (s = position along the axis, + = outward) ----
    mag_r = p.mag_dia / 2.0 + p.mag_radial_clear
    mag_depth = p.mag_recess + p.mag_len + p.mag_axial_clear     # pocket floor below A
    bp_w = p.board_w + 2.0 * p.board_clear
    bp_l = p.board_l + 2.0 * p.board_clear
    bp_d = p.board_t + p.board_clear
    s_ceil = -(mag_depth + p.wall_under_mag)                    # board pocket ceiling
    s_floor = s_ceil - bp_d                                    # board pocket floor
    board_top = s_ceil                                         # placeholder board flush with ceiling
    board_bot = s_ceil - p.board_t

    # ---- voxel grid ----
    pad = p.gap + p.wall + p.top_raise + p.lip_height + 1.5
    xmin, ymin, zmin = tip_b[0] - pad
    xmax, ymax, zmax = tip_b[1] + pad
    # small irrational shift keeps grid rays off the mesh symmetry plane x = 0
    xs = np.arange(xmin + p.pitch / 2 + 0.00371, xmax, p.pitch)
    ys = np.arange(ymin + p.pitch / 2 + 0.00193, ymax, p.pitch)
    zs = np.arange(zmin + p.pitch / 2 + 0.00057, zmax, p.pitch)
    nx, ny, nz = len(xs), len(ys), len(zs)
    X, Y, Z = np.meshgrid(xs.astype(np.float32), ys.astype(np.float32), zs.astype(np.float32), indexing="ij")

    occ_tip = voxelize_z(tip, xs, ys, zs)
    sdf_raw = edt_sdf(occ_tip, p.pitch)
    # solid fingertip envelope for the sleeve fit: the convex hull of the tip
    # link fills the internal openings and socket of the thin open shell (so
    # the sleeve spans them and the base stays open) without changing the
    # outer surface.
    occ_env = voxelize_z(tip.convex_hull, xs, ys, zs)
    occ_env &= (Z >= zb - 0.5 * p.pitch)        # flat base at the tip-link base plane
    # For the sleeve field only, extend the solid straight down below the base
    # plane. Without this the flat base face of the fingertip counts as a
    # surface and the lip fills across the opening, closing the sleeve base.
    # The sleeve is cut at the base plane below, so the base stays open.
    occ_ext = occ_env.copy()
    k_any = np.where(occ_env.any(axis=(0, 1)))[0]
    if len(k_any):
        occ_ext[:, :, :k_any[0]] = occ_env[:, :, k_any[0]][:, :, None]
    sdf_e = edt_sdf(occ_ext, p.pitch)
    del occ_ext

    # coordinates relative to the raised outer top on the pad axis
    S = (X - A[0]) * d[0] + (Y - A[1]) * d[1] + (Z - A[2]) * d[2]
    U = X - A[0]
    V = (X - A[0]) * v[0] + (Y - A[1]) * v[1] + (Z - A[2]) * v[2]
    R = np.sqrt(U * U + V * V)

    # raised outer top over the board pocket: extra wall thickness on the outer
    # side, full raise over the pocket footprint + raise_margin, linear taper
    # over raise_blend back to the normal wall
    hw_r = bp_w / 2.0 + p.raise_margin
    hl_r = bp_l / 2.0 + p.raise_margin
    d_out = np.hypot(np.maximum(np.abs(U) - hw_r, 0.0), np.maximum(np.abs(V) - hl_r, 0.0))
    w_raise = np.clip(1.0 - d_out / max(p.raise_blend, 1e-9), 0.0, 1.0)

    # ---- sleeve material field (positive inside the material) ----
    F_shell = np.minimum(sdf_e - p.gap, (p.gap + p.wall + raise_h * w_raise) - sdf_e)
    # rolled-rim lip at the open end: inner opening smaller than the cavity,
    # tapering back to the normal gap over lip_height
    t_lip = np.clip((Z - zb) / p.lip_height, 0.0, 1.0)
    press = p.lip_press * (1.0 - t_lip)
    F_lip = np.minimum(sdf_e + press, (p.gap + p.wall) - sdf_e)
    F = np.where(Z <= zb + p.lip_height, np.maximum(F_shell, F_lip), F_shell)
    F = np.minimum(F, Z - zb)                   # nothing below the base plane

    # ---- magnet pocket (cut from outside down to the floor) ----
    in_mag = (R <= mag_r) & (S >= -mag_depth)
    F[in_mag] = -1.0

    # ---- board pocket: a recess from the finger side. It is cut through to the
    # finger cavity (no floor) so the board can go in; the board sits against
    # the ceiling under the magnet pocket ----
    in_board = (np.abs(U) <= bp_w / 2.0) & (np.abs(V) <= bp_l / 2.0) & \
               (S >= s_floor - p.board_open_below_floor) & (S <= s_ceil)
    F[in_board] = -1.0

    # ---- cleanup: keep the main body, drop voxel speckles and sealed void specks ----
    # The level is a tiny positive number (not 0) because gap and wall are exact
    # multiples of the voxel pitch: that puts whole plateaus of voxels at F = 0,
    # which gives degenerate, non-watertight zero-area triangles in marching cubes.
    level = 0.0005
    lab, n = ndimage.label(F > level)
    if n > 1:
        sizes = np.asarray(ndimage.sum(np.ones_like(lab, dtype=np.int32), lab, index=np.arange(1, n + 1)))
        F[lab != (1 + int(np.argmax(sizes)))] = -1.0
    del lab
    lab, n = ndimage.label(F <= level)
    if n > 1:
        sizes = np.asarray(ndimage.sum(np.ones_like(lab, dtype=np.int32), lab, index=np.arange(1, n + 1)))
        bnd = np.unique(np.concatenate([lab[0].ravel(), lab[-1].ravel(), lab[:, 0].ravel(),
                                        lab[:, -1].ravel(), lab[:, :, 0].ravel(), lab[:, :, -1].ravel()]))
        speck = [i + 1 for i in range(n) if sizes[i] <= 64 and (i + 1) not in bnd]
        if speck:
            F[np.isin(lab, speck)] = 1.0
    del lab
    # ---- mesh ----
    verts, faces, _, _ = measure.marching_cubes(F, level=level, spacing=(p.pitch,) * 3)
    verts = verts + np.array([xs[0], ys[0], zs[0]])
    mesh = trimesh.Trimesh(vertices=verts, faces=faces, process=True)
    if mesh.volume < 0:
        mesh.invert()
    raw_faces = len(mesh.faces)
    raw_ok = bool(mesh.is_watertight)

    def _clean(cand):
        """Snap to float32 (binary STL), merge near-coincident vertices, drop
        degenerate faces and close the tiny holes this can leave."""
        c = trimesh.Trimesh(np.asarray(cand.vertices, np.float32).astype(np.float64),
                            cand.faces.copy(), process=False)
        c.merge_vertices(digits_vertex=5)
        c.update_faces(c.nondegenerate_faces())
        c.update_faces(c.unique_faces())
        c.remove_unreferenced_vertices()
        c.fill_holes()
        return c

    def _good(cand):
        return (cand.is_watertight and len(cand.split(only_watertight=False)) == 1
                and cand.euler_number == mesh.euler_number and cand.volume > 0)

    if max_faces and raw_faces > max_faces:
        # simplify only if the result stays closed, single-piece and same genus;
        # otherwise keep the raw mesh
        try:
            import fast_simplification
            v32 = mesh.vertices.astype(np.float32)
            f32 = mesh.faces.astype(np.int32)
            # try the strongest reduction first; weaker quadric settings (lower
            # agg) keep the mesh closed when the strong setting opens holes
            for agg, target in ((5, max_faces), (5, int(max_faces * 1.8)),
                                (2, max_faces * 2), (0, max_faces * 3)):
                if target >= raw_faces:
                    continue
                sv, sf = fast_simplification.simplify(
                    v32, f32, target_reduction=1.0 - target / raw_faces, agg=agg)
                cand = _clean(trimesh.Trimesh(sv, sf, process=True))
                if _good(cand):
                    mesh = cand
                    print(f"[mesh] simplified {raw_faces} -> {len(mesh.faces)} faces (closed, agg={agg})")
                    break
                print(f"[mesh] {target}-face mesh (agg={agg}) is not closed; trying again")
            else:
                mesh = _clean(mesh)
                print(f"[mesh] keeping the raw {raw_faces}-face mesh (watertight={raw_ok})")
        except Exception as e:                                   # pragma: no cover
            print(f"[mesh] simplification not available ({e}); keeping {raw_faces} faces")
            mesh = _clean(mesh)
    else:
        mesh = _clean(mesh)

    raw_bounds = mesh.bounds.copy()
    os.makedirs(out_dir, exist_ok=True)
    stl_path = os.path.join(out_dir, f"{tag}.stl")
    mesh.export(stl_path)
    check = trimesh.load(stl_path, process=True)
    mesh_watertight = bool(check.is_watertight)

    # ---- checks -------------------------------------------------------------
    vol = float(mesh.volume)
    env_vol = float(occ_env.sum() * p.pitch ** 3)
    tip_vol = float(occ_tip.sum() * p.pitch ** 3)

    # board pocket vs stock tip link (outer skin): the board envelope box
    fp = (np.abs(U) <= bp_w / 2.0) & (np.abs(V) <= bp_l / 2.0)
    box = fp & (S >= s_floor) & (S <= s_ceil)
    pen = np.clip(-sdf_raw[box], 0, None)
    box_pen_max = float(pen.max()) if pen.size else 0.0
    box_pen_vol = float(pen.sum() * p.pitch ** 3) if pen.size else 0.0
    clear_min = float(sdf_raw[box].min()) if box.any() else 0.0
    # the same box if the top were not raised (for the raise needed to clear the tip)
    box0 = fp & (S >= s_floor - raise_h) & (S <= s_ceil - raise_h)
    pen0 = np.clip(-sdf_raw[box0], 0, None)
    pen0_max = float(pen0.max()) if pen0.size else 0.0
    pen0_vol = float(pen0.sum() * p.pitch ** 3) if pen0.size else 0.0

    # skin over the board pocket footprint: outer sleeve surface -> pocket ceiling.
    # Ray field over a +/-7 mm window around the pad axis at 0.05 mm steps, so the
    # same field also checks bigger candidate footprints in the fit table below.
    ns = 281
    s_lim = 7.0
    us = np.linspace(-s_lim, s_lim, ns)
    vs = np.linspace(-s_lim, s_lim, ns)
    UU, VV = np.meshgrid(us, vs)
    org = A[None, :] + UU.ravel()[:, None] * u[None, :] + VV.ravel()[:, None] * v[None, :] + 50.0 * d[None, :]
    loc, ray_idx, _ = tip.ray.intersects_location(org, np.tile(-d, (len(org), 1)), multiple_hits=False)
    s_tip = np.full(len(org), np.nan)
    for L, ri in zip(loc, ray_idx):
        s_tip[ri] = (L - A) @ d
    s_tip = s_tip.reshape(ns, ns)
    # outer sleeve surface over the pocket is raised by raise_h, the pocket
    # ceiling moved out by the same raise_h, so the skin is the same as unraised
    skin_all = np.where(~np.isnan(s_tip), s_tip + p.gap + p.wall + raise_h - s_ceil, np.nan)
    pm = (np.abs(UU) <= bp_w / 2.0 + 1e-9) & (np.abs(VV) <= bp_l / 2.0 + 1e-9)
    sk_p = skin_all[pm]
    hit_p = ~np.isnan(sk_p)
    skin_min_hit = float(np.nanmin(sk_p)) if hit_p.any() else float("nan")
    open_frac = float(((~hit_p) | (sk_p < 0)).mean())
    break_frac = float((hit_p & (sk_p < 0)).mean())

    def fit_scan(w, l):
        # scan the pocket footprint (board + clearance on every side); assumes
        # the raised top follows this footprint with the same raise_margin
        hw, hl = w / 2.0 + p.board_clear, l / 2.0 + p.board_clear
        m = (np.abs(UU) <= hw + 1e-9) & (np.abs(VV) <= hl + 1e-9)
        sk = skin_all[m]
        hh = ~np.isnan(sk)
        at = None
        if hh.any():
            k = int(np.argmin(np.where(hh, sk, np.inf)))
            at = [round(float(UU[m][k]), 2), round(float(VV[m][k]), 2)]
        return dict(board_mm=[w, l],
                    pocket_mm=[round(w + 2 * p.board_clear, 2), round(l + 2 * p.board_clear, 2)],
                    min_skin_mm=round(float(np.nanmin(sk)), 3) if hh.any() else None,
                    min_skin_at_uv_mm=at,
                    air_fraction=round(float((~hh).mean()), 3),
                    breakthrough_fraction=round(float((hh & (sk < 0)).mean()), 3))
    fit_table = [fit_scan(w, l) for w, l in (
        (6.5, 10.0), (7.0, 10.0), (6.5, 10.5), (6.5, 10.25), (7.0, 9.5),
        (7.5, 10.5), (8.0, 8.0), (8.0, 10.0), (9.0, 9.0))]

    # lip: inner opening at the rim (how much smaller than the sleeve cavity)
    lip_open = 2.0 * p.lip_press
    fit_depth = -board_bot - (p.gap + p.wall)   # depth to flatten the tip apex at the axis

    info = dict(
        tip_stl=os.path.relpath(tip_path, REPO),
        tip_extents_mm=[round(float(e), 3) for e in tip.extents],
        tip_bounds_mm=[np.round(tip_b[0], 3).tolist(), np.round(tip_b[1], 3).tolist()],
        tip_stl_volume_mm3=round(tip_vol, 1),
        solid_envelope_volume_mm3=round(env_vol, 1),
        pad_axis=dict(point_on_tip=np.round(p0, 3).tolist(),
                      outer_surface_point_A_unraised=np.round(A0, 3).tolist(),
                      raised_top_point=np.round(A, 3).tolist(),
                      dir_outward=np.round(d, 4).tolist(),
                      tangent_v=np.round(v, 4).tolist()),
        pocket=dict(magnet_pocket_dia_mm=round(2 * mag_r, 4),
                    magnet_pocket_floor_below_A_mm=round(mag_depth, 4),
                    board_pocket_mm=[round(bp_w, 3), round(bp_l, 3), round(bp_d, 3)],
                    board_pocket_ceiling_below_A_mm=round(-s_ceil, 4),
                    board_pocket_floor_below_A_mm=round(-s_floor, 4),
                    wall_between_magnet_and_board_mm=p.wall_under_mag),
        checks=dict(
            sleeve_volume_mm3=round(vol, 1),
            sleeve_bounds_mm=[np.round(raw_bounds[0], 3).tolist(), np.round(raw_bounds[1], 3).tolist()],
            sleeve_extents_mm=[round(float(e), 3) for e in mesh.extents],
            mesh_faces=int(len(mesh.faces)),
            mesh_watertight=mesh_watertight,
            lip_opening_reduction_per_side_mm=round(p.lip_press, 3),
            top_raise_mm=round(raise_h, 3),
            top_raise_margin_mm=round(p.raise_margin, 3),
            top_raise_blend_mm=round(p.raise_blend, 3),
            raised_top_area_mm2=round((bp_w + 2 * p.raise_margin) * (bp_l + 2 * p.raise_margin), 1),
            board_pocket_into_stock_tip_max_mm=round(box_pen_max, 3),
            board_pocket_into_stock_tip_volume_mm3=round(box_pen_vol, 2),
            board_pocket_min_clearance_to_tip_mm=round(clear_min, 3),
            board_pocket_intrusion_if_not_raised_max_mm=round(pen0_max, 3),
            board_pocket_intrusion_if_not_raised_volume_mm3=round(pen0_vol, 2),
            min_top_raise_to_clear_tip_mm=round(pen0_max, 3),
            flat_seat_needed_on_tip_mm=round(fit_depth, 3),
            board_pocket_skin_min_mm=round(skin_min_hit, 3) if np.isfinite(skin_min_hit) else None,
            board_pocket_breakthrough_fraction=round(break_frac, 4),
            board_pocket_open_or_breakthrough_fraction=round(open_frac, 4),
            board_fit_scan=fit_table,
        ),
        params=asdict(p),
    )
    with open(os.path.join(out_dir, f"{tag}_info.json"), "w") as fh:
        json.dump(info, fh, indent=2)

    if make_figure:
        try:
            make_section_figure(tip, mesh, p, A, d, u, v, mag_r, mag_depth, bp_w, bp_l, bp_d,
                                s_ceil, s_floor, board_top, board_bot, zb, zb + p.lip_height,
                                os.path.join(out_dir, f"{tag}_section.png"))
        except Exception as e:                                   # pragma: no cover
            import traceback
            traceback.print_exc()
            print(f"[figure] failed: {e}")

    print(json.dumps({k: info[k] for k in ("tip_extents_mm", "pad_axis", "pocket", "checks")}, indent=2))
    print(f"[out] {stl_path}")
    return mesh, info


# ----------------------------------------------------------------------------
# section figure
# ----------------------------------------------------------------------------

def _even_odd_faces(mesh: trimesh.Trimesh, origin, normal, hvec, avec):
    """Return shapely polygons (with holes) of the mesh cut by a plane, in
    2D coordinates (h = (P-origin).hvec, s = (P-origin).avec)."""
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    from functools import reduce
    sec = mesh.section(plane_origin=origin, plane_normal=normal)
    if sec is None:
        return None
    polys = []
    for ent in sec.entities:
        pts = sec.vertices[ent.points]
        ring = np.column_stack([(pts - origin) @ hvec, (pts - origin) @ avec])
        if len(ring) >= 4 and abs(Polygon(ring).area) > 1e-9:
            polys.append(Polygon(ring).buffer(0))
    if not polys:
        return None
    geom = reduce(lambda a, b: a.symmetric_difference(b), polys)
    return geom


def _add_geom(ax, geom, **kw):
    from matplotlib.path import Path
    from matplotlib.patches import PathPatch

    def rings(g):
        out = []
        for poly in (g.geoms if hasattr(g, "geoms") else [g]):
            if poly.is_empty or poly.geom_type != "Polygon":
                continue
            out.append(np.asarray(poly.exterior.coords))
            out.extend(np.asarray(r.coords) for r in poly.interiors)
        return out

    verts, codes = [], []
    for c in rings(geom):
        verts.append(c)
        codes += [Path.MOVETO] + [Path.LINETO] * (len(c) - 2) + [Path.CLOSEPOLY]
    if verts:
        ax.add_patch(PathPatch(Path(np.vstack(verts), codes), **kw))


def _render_view(mesh: trimesh.Trimesh, azim: float, elev: float, W: int = 620, H: int = 700,
                 max_view_faces: int = 30000):
    """Simple orthographic z-buffer renderer for one mesh view.
    azim / elev in degrees: the camera sits toward
    (cos e cos a, cos e sin a, sin e).  Returns an (H, W, 3) float image."""
    m = mesh
    if len(m.faces) > max_view_faces:
        try:
            import fast_simplification
            sv, sf = fast_simplification.simplify(m.vertices.astype(np.float32),
                                                  m.faces.astype(np.int32),
                                                  target_reduction=1.0 - max_view_faces / len(m.faces), agg=5)
            m = trimesh.Trimesh(sv, sf, process=True)
        except Exception:
            pass
    a, e = np.radians(azim), np.radians(elev)
    fwd = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])   # toward camera
    right = np.cross([0.0, 0.0, 1.0], fwd)
    right /= np.linalg.norm(right)
    up = np.cross(fwd, right)
    V = m.vertices
    c = 0.5 * (m.bounds[0] + m.bounds[1])
    P = V - c
    X, Y, Z = P @ right, P @ up, P @ fwd
    span = max(X.max() - X.min(), Y.max() - Y.min()) * 1.12
    sc = min(W, H) / span
    px = (X - 0.5 * (X.max() + X.min())) * sc + W / 2
    py = H / 2 - (Y - 0.5 * (Y.max() + Y.min())) * sc
    light = 0.55 * fwd + 0.35 * up + 0.25 * right
    light /= np.linalg.norm(light)
    shade = 0.30 + 0.70 * np.clip(m.face_normals @ light, 0.0, 1.0)
    base = np.array([0.24, 0.62, 0.44])
    zbuf = np.full((H, W), -1e9, dtype=np.float32)
    img = np.ones((H, W, 3), dtype=np.float32)
    F = m.faces
    for fi in range(len(F)):
        i0, i1, i2 = F[fi]
        x0, y0, z0 = px[i0], py[i0], Z[i0]
        x1, y1, z1 = px[i1], py[i1], Z[i1]
        x2, y2, z2 = px[i2], py[i2], Z[i2]
        xmin = max(int(np.floor(min(x0, x1, x2) - 1)), 0)
        xmax = min(int(np.ceil(max(x0, x1, x2) + 1)), W - 1)
        ymin = max(int(np.floor(min(y0, y1, y2) - 1)), 0)
        ymax = min(int(np.ceil(max(y0, y1, y2) + 1)), H - 1)
        if xmax < xmin or ymax < ymin:
            continue
        gx, gy = np.meshgrid(np.arange(xmin, xmax + 1) + 0.5, np.arange(ymin, ymax + 1) + 0.5)
        den = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
        if abs(den) < 1e-12:
            continue
        w0 = ((y1 - y2) * (gx - x2) + (x2 - x1) * (gy - y2)) / den
        w1 = ((y2 - y0) * (gx - x2) + (x0 - x2) * (gy - y2)) / den
        w2 = 1.0 - w0 - w1
        ins = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
        if not ins.any():
            continue
        zz = w0 * z0 + w1 * z1 + w2 * z2
        sub = zbuf[ymin:ymax + 1, xmin:xmax + 1]
        msk = ins & (zz > sub)
        if not msk.any():
            continue
        sub[msk] = zz[msk]
        img[ymin:ymax + 1, xmin:xmax + 1][msk] = base * shade[fi]
    # faint depth cue so the magnet pocket and cavity edges read better
    return np.clip(img, 0, 1)


def make_section_figure(tip, mesh, p, A, d, u, v, mag_r, mag_depth, bp_w, bp_l, bp_d,
                        s_ceil, s_floor, board_top, board_bot, zb, z_lip_top, out_png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon as MplPolygon, Rectangle, Patch

    fig = plt.figure(figsize=(17.5, 8.8), dpi=110)
    gs = fig.add_gridspec(1, 3, width_ratios=[1.3, 1.05, 1.0])
    mag_hw = mag_r - p.mag_radial_clear

    def draw_section(ax, origin, normal, hvec, hlab, title, xlim, ylim):
        geom_tip = _even_odd_faces(tip, origin, normal, hvec, d)
        geom_sl = _even_odd_faces(mesh, origin, normal, hvec, d)
        if geom_tip is not None:
            _add_geom(ax, geom_tip, facecolor="#d9c3ad", edgecolor="#8a6f58", lw=0.7, zorder=2)
        if geom_sl is not None:
            _add_geom(ax, geom_sl, facecolor="#2f9e6e", edgecolor="#14532d", lw=0.6, alpha=0.95, zorder=3)
        # magnet and placeholder board (rectangles in the section plane)
        mag_hw = mag_r - p.mag_radial_clear
        ax.add_patch(Rectangle((-mag_hw, -p.mag_recess - p.mag_len), 2 * mag_hw, p.mag_len,
                               facecolor="#c0392b", edgecolor="#7b241c", lw=1.0, zorder=5))
        bw = bp_w if hvec is u else bp_l
        ax.add_patch(Rectangle((-bw / 2, board_bot), bw, p.board_t, facecolor="#2e6fdb",
                               edgecolor="#1b3f8b", lw=1.0, alpha=0.95, zorder=5))
        ax.add_patch(Rectangle((-mag_r, -mag_depth), 2 * mag_r, mag_depth, fill=False,
                               edgecolor="#7b241c", lw=0.9, ls="--", zorder=6))
        ax.add_patch(Rectangle((-bw / 2, s_floor), bw, s_ceil - s_floor, fill=False,
                               edgecolor="#1b3f8b", lw=0.9, ls="--", zorder=6))
        ax.axvline(0, color="k", lw=0.5, ls=":", zorder=4)
        ax.set_xlim(*xlim)
        ax.set_ylim(*ylim)
        ax.set_aspect("equal")
        ax.grid(True, alpha=0.25)
        ax.set_xlabel(hlab, fontsize=9)
        ax.set_ylabel("s : distance along the pad axis (mm, outward +)", fontsize=9)
        ax.set_title(title, fontsize=10)

    axA = fig.add_subplot(gs[0, 0])
    # origin = A (raised outer top on the pad axis), so h is the tangent along
    # the finger (0 = pad axis) and s is measured from the outer top
    draw_section(axA, A + np.array([0.0, 0.0, 0.0]), u, v,
                 "v : tangent along the finger length (mm, 0 = pad axis)",
                 "A-A : section x = 0 (contains the magnet + board axis)",
                 (-18.5, 12.0), (-25.0, 6.0))
    # base plane of the tip link, seen edge-on in section A
    def _base_s(vv):
        return (zb - A[2]) / d[2] - vv * (v[2] / d[2])
    axA.plot([-4.2, -13.8], [_base_s(-4.2), _base_s(-13.8)], color="k", lw=0.8, ls="-.", zorder=6)
    axB = fig.add_subplot(gs[0, 1])
    draw_section(axB, A, v, u,
                 "u : lateral tangent, +X (mm)",
                 "B-B : section through the pad axis, normal = v",
                 (-10.5, 10.5), (-8.5, 5.5))

    def ann(ax, xy, text, xytext, color="k"):
        ax.annotate(text, xy=xy, xytext=xytext, fontsize=7.3, color=color, zorder=10,
                    arrowprops=dict(arrowstyle="->", lw=0.7, color=color))

    # annotations, panel A
    if p.top_raise > 0:
        ann(axA, (0.6, 0.0), f"raised sleeve top +{p.top_raise:g} mm\nover the pocket (no cut in the tip link)",
            (-17.8, 3.6))
    ann(axA, (mag_r + 0.3, -(p.gap + p.wall / 2) + 0.0),
        f"sleeve wall {p.wall:.1f}\n(+{p.top_raise:g} raised top)\nbecomes gyroid", (mag_r + 3.6, -1.9))
    ann(axA, (-5.5, -6.0), f"gap {p.gap:.1f}", (-11.5, -5.0))
    ann(axA, (-0.4, -(mag_depth + p.wall_under_mag / 2)), f"wall {p.wall_under_mag:.1f} between\nmagnet and board", (-18.4, -5.0), "#1b3f8b")
    ann(axA, (-mag_hw * 0.5, -p.mag_recess - p.mag_len / 2),
        f"magnet Ø{p.mag_dia:.2f} x {p.mag_len:.2f}\nin pocket Ø{2 * mag_r:.2f}", (3.4, -7.0), "#7b241c")
    ann(axA, (bp_l / 2 - 0.6, board_bot + 0.05),
        f"board pocket\n{bp_w:g} x {bp_l:g} x {bp_d:g}\nPLACEHOLDER board\n{p.board_w:g} x {p.board_l:g} x {p.board_t:g}", (3.4, -15.6), "#1b3f8b")
    axA.annotate("rolled-rim lip at the open end:\nopening is %.1f mm smaller per side\nthan the fingertip at the rim (first guess)" % p.lip_press,
                 xy=(-6.5, -20.5), xytext=(-18.2, -19.6), fontsize=7.3,
                 arrowprops=dict(arrowstyle="->", lw=0.7), zorder=10)
    axA.annotate("finger cavity\n(for the tip link + distal link)", xy=(-7.5, -10.5), xytext=(-6.0, -16.5),
                 fontsize=7.3, color="#14532d", arrowprops=dict(arrowstyle="->", lw=0.7, color="#14532d"), zorder=10)
    # annotations, panel B
    ann(axB, (-bp_w / 2 + 0.3, board_bot - 0.05), "board pocket\n(P L A C E H O L D E R)", (-10.0, -6.5), "#1b3f8b")
    ann(axB, (mag_r, -p.mag_recess - p.mag_len / 2), f"magnet Ø{p.mag_dia:.2f}", (3.4, 0.4), "#7b241c")
    axB.annotate(f"wall {p.wall:.1f} = gyroid\nin the slicer\n(not solid, not drawn)", xy=(6.9, -1.0), xytext=(-10.0, 2.6),
                 fontsize=7.3, arrowprops=dict(arrowstyle="->", lw=0.7), zorder=10)

    # --- panel C: 3D view of the sleeve mesh (small z-buffer rasteriser) ---
    axC = fig.add_subplot(gs[0, 2])
    img = _render_view(mesh, azim=-58.0, elev=24.0, W=620, H=700, max_view_faces=30000)
    axC.imshow(img, interpolation="bilinear")
    axC.set_axis_off()
    axC.set_title(f"3D view of the sleeve STL ({len(mesh.faces)} faces)\n"
                  "axes = tip link STL frame (mm)", fontsize=10)

    handles = [
        Patch(facecolor="#d9c3ad", edgecolor="#8a6f58", label="Aero Hand tip link STL (outer skin)"),
        Patch(facecolor="#2f9e6e", edgecolor="#14532d", label="sleeve material (solid wall in the STL; the slicer makes it gyroid)"),
        Patch(facecolor="#c0392b", edgecolor="#7b241c", label="magnet 1/16 x 3/16 in N52 disc (McMaster 5862K139)"),
        Patch(facecolor="#2e6fdb", edgecolor="#1b3f8b",
              label=f"board placeholder {p.board_w:g} x {p.board_l:g} x {p.board_t:g} mm (sized from the fingertip geometry)"),
        Patch(facecolor="none", edgecolor="k", ls="--", label="pocket outlines"),
        Patch(facecolor="none", edgecolor="k", ls="-.", label="tip-link base plane (section edge-on)"),
    ]
    fig.legend(handles=handles, loc="lower center", ncol=3, fontsize=8.2, frameon=False)
    fig.suptitle("Slip-on tactile sleeve v3 (index fingertip, raised top).  ALL VALUES ARE FIRST GUESSES - tune on a test print.  "
                 "Board size is sized from the fingertip geometry, not a real board.", fontsize=11)
    fig.tight_layout(rect=[0, 0.075, 1, 0.95])
    fig.savefig(out_png, dpi=110)
    plt.close(fig)
    print(f"[out] {out_png}")


# ----------------------------------------------------------------------------
# CLI
# ----------------------------------------------------------------------------

def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tip", default=DEFAULT_TIP, help="fingertip link STL (default: index tip link)")
    ap.add_argument("--out-dir", default=os.path.join(HERE, "out"))
    ap.add_argument("--tag", default=None, help="output file tag (default: sleeve_v3_<tip name>)")
    ap.add_argument("--no-figure", action="store_true")
    ap.add_argument("--max-faces", type=int, default=140000)
    for f in fields(Params):
        ap.add_argument(f"--{f.name.replace('_', '-')}", type=float, default=f.default)
    return ap.parse_args(argv)


def main(argv=None):
    a = parse_args(argv)
    p = Params()
    for f in fields(Params):
        setattr(p, f.name, getattr(a, f.name))
    tip_base = os.path.splitext(os.path.basename(a.tip))[0].replace("right_", "").replace("_link", "")
    tag = a.tag or f"sleeve_v3_{tip_base}"
    build(os.path.abspath(a.tip), p, os.path.abspath(a.out_dir), tag,
          make_figure=not a.no_figure, max_faces=a.max_faces)


if __name__ == "__main__":
    main()
