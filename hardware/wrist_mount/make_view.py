#!/usr/bin/env python3
"""Render the wrist-mount illustration: wrist_mount_section.png.

Panel A: shaded 3D assembly between the SO-101 wrist parts and the hand.
Panel B: Y-Z section at X = 9.345 mm (through the XT30 port and hub centre).

Uses the generated STL files plus, when present, the measured reference
meshes in /tmp: pcb.glb (hand PCB assembly), so101_ref STLs, hand palm STL.

Run from the repository root:
    python3 hardware/wrist_mount/make_view.py
"""
from __future__ import annotations

import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh
from matplotlib.collections import PolyCollection
from matplotlib.patches import PathPatch, Rectangle
from matplotlib.path import Path
from shapely.geometry import box as sbox

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
import wrist_mount as wm  # noqa: E402

P = wm.Params()
D = wm.derived(P)
STL = os.path.join(HERE, "stl")
Z_TOP = D["z_top"]


def load_stl(name):
    return trimesh.load(os.path.join(STL, name))


def load_pcb_scene():
    path = "/tmp/pcb.glb"
    if not os.path.exists(path):
        return []
    s = trimesh.load(path, force="scene")
    out = []
    zoff = D["z_floor_pcb"] + (P.pcb_t - 1.0)
    for node in s.graph.nodes_geometry:
        T, gn = s.graph[node]
        g = s.geometry[gn].copy()
        g.apply_transform(T)
        g.apply_scale(1000.0)
        v = g.vertices
        g.vertices = np.column_stack([
            P.pcb_bbox_x / 2.0 - v[:, 0],
            P.pcb_cy - (v[:, 1] + P.pcb_bbox_y / 2.0),
            v[:, 2] + zoff,
        ])
        out.append(g)
    return out


def load_palm():
    path = os.path.join(ROOT,
                        "ros2/src/aero_hand_open_description/meshes/right_base_link.STL")
    m = trimesh.load(path)
    m.apply_scale(1000.0)
    m.apply_translation([0.0, 0.0, Z_TOP + 5.7])
    return m


def load_so101():
    path = "/tmp/so101_ref/Wrist_Roll_Follower_SO101.stl"
    if not os.path.exists(path):
        return None
    m = trimesh.load(path)
    # STL has the arm body in +Z from the horn face; flip to put the arm below
    v = m.vertices.copy()
    v[:, 2] = -v[:, 2]
    m = trimesh.Trimesh(vertices=v, faces=m.faces, process=False)
    return m


def clip_faces(mesh, zmin=None, zmax=None, max_faces=9000, seed=0):
    tri = mesh.triangles
    c = tri.mean(axis=1)
    keep = np.ones(len(tri), bool)
    if zmin is not None:
        keep &= c[:, 2] >= zmin
    if zmax is not None:
        keep &= c[:, 2] <= zmax
    idx = np.where(keep)[0]
    if len(idx) > max_faces:
        rng = np.random.default_rng(seed)
        idx = rng.choice(idx, max_faces, replace=False)
    return tri[idx]


# ---------------------------------------------------------------- panel A 3D
def poly3d(ax, tris3, uv, base_rgb, alpha, light):
    if len(tris3) == 0:
        return
    n = np.cross(tris3[:, 1] - tris3[:, 0], tris3[:, 2] - tris3[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    ln[ln == 0] = 1.0
    n = n / ln
    shade = 0.38 + 0.62 * np.abs(n @ light)
    cols = np.zeros((len(uv), 4))
    cols[:, :3] = np.clip(np.array(base_rgb)[None, :] * shade[:, None], 0, 1)
    cols[:, 3] = alpha
    ax.add_collection(PolyCollection(uv, facecolors=cols, edgecolors="none",
                                     antialiased=False))


def panel_a(ax, hub, base, body, pcbs, palm, so101):
    az, el = np.radians(-35.0), np.radians(24.0)
    # camera direction (from scene toward camera)
    cam = np.array([np.sin(az) * np.cos(el), -np.cos(az) * np.cos(el),
                    np.sin(el)])
    view = -cam
    right = np.cross(view, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    up = np.cross(right, view)
    light = np.array([-0.4, -0.6, 0.8])
    light /= np.linalg.norm(light)

    layers = []
    orange = (0.85, 0.55, 0.25)
    layers.append((clip_faces(hub, max_faces=5000, seed=1), orange, 1.0))
    layers.append((clip_faces(base, max_faces=9000, seed=2), (0.30, 0.47, 0.66), 1.0))
    layers.append((clip_faces(body, max_faces=12000, seed=3), (0.55, 0.68, 0.80), 0.42))
    tt = wm.zprism(
        sbox(-17.5, 3.3, 17.5, 24.3).difference(
            wm.Polygon([(-17.5, 3.3), (-13.5, 3.3), (-17.5, 7.3)])),
        D["z_shelf_top"], D["z_shelf_top"] + P.tt_t)
    layers.append((clip_faces(tt, max_faces=2000, seed=4), (0.55, 0.40, 0.75), 0.95))
    for g in pcbs:
        layers.append((clip_faces(g, max_faces=2500, seed=5),
                       (0.15, 0.45, 0.22), 1.0))
    if palm is not None:
        layers.append((clip_faces(palm, zmax=Z_TOP + 5.7 + 34.0, max_faces=12000, seed=6),
                       (0.80, 0.80, 0.80), 0.13))
    if so101 is not None:
        layers.append((clip_faces(so101, zmin=-27.0, max_faces=14000, seed=7),
                       (0.55, 0.55, 0.55), 0.92))
    # four sleeve posts (hand wrist face) for visibility
    for sx in (-1, 1):
        for sy in (-1, 1):
            post = wm.cyl(sx * 13.44, sy * 13.44, 6.2, Z_TOP, Z_TOP + 5.7, n=24)
            layers.append((clip_faces(post, max_faces=800, seed=8),
                           (0.7, 0.7, 0.7), 0.8))

    all_u, all_v, all_d = [], [], []
    for tris, rgb, alpha in layers:
        if len(tris) == 0:
            continue
        u = tris @ right
        v = tris @ up
        dep = (tris.mean(axis=1) @ view)
        order = np.argsort(-dep)
        poly3d(ax, tris, np.stack([u, v], axis=-1)[order], rgb, alpha, light)
        all_u += [u.min(), u.max()]
        all_v += [v.min(), v.max()]
    ax.set_xlim(-150, 82)
    ax.set_ylim(-60, 190)
    ax.set_aspect("equal")
    ax.axis("off")

    def proj(x, y, z):
        p = np.array([x, y, z])
        return float(p @ right), float(p @ up)

    def note(xyz, text, xytext, color="#222"):
        u, v = proj(*xyz)
        ax.annotate(text, xy=(u, v), xytext=xytext, fontsize=8.5, color=color,
                    arrowprops=dict(arrowstyle="-", lw=0.8, color="#555"),
                    bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="none",
                              alpha=0.75))

    note((0, 0, 4), "so101_horn_hub  (Ø20 x 6, 4x M3 on 9.9 sq)", (-146, 55))
    note((-18, -18, 12.7), "wrist_mount_base  (bottom interface + PCB tray)", (-146, 85))
    note((-10, -21.5, 19.5), "USB-C port  (flush recess)", (-146, 115))
    note((9.3, -22, 19.2), "XT30 port\n(face 0.5 proud of boss)", (46, 122))
    note((-12, 5, 16.0), "hand PCB (STEP) + XIAO", (46, 92))
    note((5, 14, 34), "TTLinker 35x21x8.3\n(lip pocket, 4 mm key)", (46, 62))
    note((26, 8, 42), "wrist_mount_body\n(2.4 walls, open back)", (46, 32))
    if palm is not None:
        note((-8, -10, Z_TOP + 14), "hand palm base\n(wrist face, 4x M3)", (42, 2))
    if so101 is not None:
        note((8, 12, -12), "SO-101 Wrist_Roll Follower\n(published STL)", (-146, -25))
    ax.set_title("A. Assembly: SO-101 wrist (bottom) -> mount -> hand PCB -> hand "
                 "wrist face (top)", fontsize=10, loc="left")


# --------------------------------------------------------- panel B section
def section_paths(mesh, x0):
    sec = mesh.section(plane_origin=[x0, 0.0, 0.0], plane_normal=[1.0, 0.0, 0.0])
    if sec is None:
        return []
    out = []
    for ent in sec.entities:
        pts = sec.vertices[ent.points][:, 1:3]
        if len(pts) > 2:
            out.append(pts)
    return out


def fill_paths(ax, paths, face, edge, lw=1.0, alpha=1.0, zorder=3, hatch=None):
    if not paths:
        return
    verts = []
    codes = []
    for pts in paths:
        q = np.vstack([pts, pts[0]])
        c = [Path.MOVETO] + [Path.LINETO] * (len(q) - 2) + [Path.CLOSEPOLY]
        verts.extend(q.tolist())
        codes.extend(c)
    patch = PathPatch(Path(verts, codes), facecolor=face, edgecolor=edge,
                      lw=lw, alpha=alpha, zorder=zorder, hatch=hatch)
    ax.add_patch(patch)


def panel_b(ax, hub, base, body, pcbs, palm, so101):
    x0 = D["xt30_x"]
    fill_paths(ax, section_paths(hub, x0), "#d98c3f", "#7a4a18", alpha=0.95)
    fill_paths(ax, section_paths(base, x0), "#4c78a8", "#1f3f5f", alpha=0.95)
    fill_paths(ax, section_paths(body, x0), "#8fa8bf", "#1f3f5f", alpha=0.55,
               hatch="///")
    # PCB sections: draw small component sections dark, board slab green
    board = wm.zprism(wm.board_mount_polygon(P), D["z_floor_pcb"],
                      D["z_floor_pcb"] + P.pcb_t)
    fill_paths(ax, section_paths(board, x0), "#2e7d32", "#143d17", lw=2.2, zorder=6)
    for g in pcbs:
        sec = g.section(plane_origin=[x0, 0, 0], plane_normal=[1, 0, 0])
        if sec is None:
            continue
        for ent in sec.entities:
            pts = sec.vertices[ent.points][:, 1:3]
            if len(pts) > 2:
                ax.fill(pts[:, 0], pts[:, 1], color="#5d4037", lw=0, zorder=7,
                        alpha=0.9)
    # TTLinker chamfered box slice at X = x0 (inside the chamfer? x0=9.345 >
    # -13.5, so full depth)
    tt = sbox(-17.5, 3.3, 17.5, 24.3)
    ax.add_patch(Rectangle((3.3, D["z_shelf_top"]), 21.0, P.tt_t,
                           fc="#7b5ea7", ec="#3f2d63", lw=1.0, zorder=8,
                           alpha=0.85))
    ax.text(14.0, D["z_shelf_top"] + P.tt_t / 2.0, "TTLinker\n35 x 21 x 8.3",
            ha="center", va="center", fontsize=8, color="white", zorder=9)
    if palm is not None:
        sec = palm.section(plane_origin=[x0, 0, 0], plane_normal=[1, 0, 0])
        if sec is not None:
            for ent in sec.entities:
                pts = sec.vertices[ent.points][:, 1:3]
                if len(pts) > 2 and pts[:, 1].min() < Z_TOP + 5.7 + 55:
                    ax.fill(pts[:, 0], pts[:, 1], fc="#bbbbbb", ec="#666",
                            lw=0.8, alpha=0.5, zorder=1)
    if so101 is not None:
        sec = so101.section(plane_origin=[x0, 0, 0], plane_normal=[1, 0, 0])
        if sec is not None:
            for ent in sec.entities:
                pts = sec.vertices[ent.points][:, 1:3]
                if len(pts) > 2:
                    ax.fill(pts[:, 0], pts[:, 1], fc="#999999", ec="#444",
                            lw=0.8, alpha=0.75, zorder=2)

    # hand sleeve posts at X = +-13.44 (not on the section plane): dotted ref
    for sy in (-1, 1):
        ax.add_patch(Rectangle((sy * 13.44 - 3.1 - x0 * 0, Z_TOP), 6.2, 5.7,
                               fill=False, ls=":", ec="#666", lw=1.0, zorder=2))
    # Z-level reference lines and labels
    levels = [
        (Z_TOP, "hand face Z=44.18"),
        (D["z_plate_under"], "plate underside 40.18"),
        (D["z_tt_lip_bot"], "TT lip 39.18"),
        (D["z_shelf_top"], "shelf top 30.38 (seam)"),
        (D["z_comp_top"], "comp top 27.88"),
        (D["z_floor_pcb"], "PCB bottom 15.20"),
        (D["z_body_bot"], "base top 12.70"),
        (P.arm_stack_z, "horn face 6.00"),
        (0.0, "hub Z=0"),
    ]
    for z, label in levels:
        ax.axhline(z, color="#888", lw=0.5, ls="--", zorder=0)
        ax.text(27.5, z, label, fontsize=7.0, va="center", ha="left", color="#222")
    for z in (-5.7,):
        ax.axhline(z, color="#888", lw=0.5, ls=":", zorder=0)

    ax.set_xlim(-28, 46)
    ax.set_ylim(-24, 70)
    ax.set_aspect("equal")
    ax.set_xlabel("Y (mm):  -Y = port wall / USB-C,  +Y = open back / TTLinker entry",
                  fontsize=8)
    ax.set_ylabel("Z (mm):  0 = SO-101 horn face,  +Z = toward hand", fontsize=8)
    ax.tick_params(labelsize=7.5)
    ax.grid(True, lw=0.3, alpha=0.35)
    ax.set_title(f"B. Section at X = {x0:.2f} mm (through XT30 port and hub axis)",
                 fontsize=10, loc="left")
    # annotate the ports in the section
    ax.annotate("XT30 hole 12 x 7\nboss face at Y=-19.05",
                xy=(-19.05, D["xt30_z"]), xytext=(-27.0, 45.0), fontsize=8,
                arrowprops=dict(arrowstyle="->", lw=0.9))
    ax.annotate("XT30 body (PCB STEP)", xy=(-13.0, 19.2), xytext=(-27.0, 55.0),
                fontsize=8, arrowprops=dict(arrowstyle="->", lw=0.9))
    ax.annotate("hand screws\nM3 x 10 Torx", xy=(13.44, 42.0), xytext=(15.0, 50.0),
                fontsize=8, arrowprops=dict(arrowstyle="->", lw=0.9))
    ax.annotate("base-body screw\nM3 x 12 csk", xy=(-16.0, 8.0), xytext=(-27.0, 58.0),
                fontsize=8, arrowprops=dict(arrowstyle="->", lw=0.9))


def main():
    hub = load_stl("so101_horn_hub.stl")
    base = load_stl("wrist_mount_base.stl")
    body = load_stl("wrist_mount_body.stl")
    pcbs = load_pcb_scene()
    palm = load_palm()
    so101 = load_so101()

    fig = plt.figure(figsize=(18, 10.5), dpi=150)
    ax1 = fig.add_axes([0.01, 0.03, 0.50, 0.90])
    ax2 = fig.add_axes([0.505, 0.08, 0.485, 0.85])
    panel_a(ax1, hub, base, body, pcbs, palm, so101)
    panel_b(ax2, hub, base, body, pcbs, palm, so101)
    fig.suptitle("Aero Hand Open - SO-101 wrist mount v0  |  all dimensions mm  |  "
                 "hub/base/body printed parts, PCB + XT30 measured from "
                 "Aero-Hand-Open-Right.step", fontsize=11, x=0.01, ha="left")
    out = os.path.join(HERE, "wrist_mount_section.png")
    fig.savefig(out, facecolor="white")
    print("wrote", out)


if __name__ == "__main__":
    main()
