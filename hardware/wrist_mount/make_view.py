#!/usr/bin/env python3
"""Render the wrist-mount illustration: wrist_mount_section.png.

Panel A: shaded 3D assembly between the SO-101 wrist parts and the hand,
         with the hub cable chain volume in the left lane and the junction
         board service bay in the right body wall.
Panel B: Y-Z section at X = xt30_x (through the XT30 port and hub centre).
Panel C: Y-Z section at X = chain_cx (through the cable chain lane and its
         port wall opening, with the R18 bend outside the port wall).
Panel D: X-Y section at Z = hub_port_z (through the junction board bay, its
         window and the plug path straight in from outside).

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
            P.pcb_cx + P.pcb_bbox_x / 2.0 - v[:, 0],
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
    # hub cable chain volume: straight in the left lane through the port wall,
    # then illustrative R18 bend outside the wall (free air)
    chain_box = wm.box(D["chain_x0"], P.body_y_min, D["chain_x1"],
                       P.chain_y_end)
    chain_in = wm.zprism(chain_box, D["chain_z0"], D["chain_z1"])
    layers.append((clip_faces(chain_in, max_faces=1500, seed=9),
                   (0.95, 0.75, 0.15), 0.95))
    layers.append((clip_faces(chain_bend_mesh(), max_faces=2500, seed=10),
                   (0.95, 0.75, 0.15), 0.95))
    # Feetech junction board (assumed 18 x 14 x 1.6) in the right wall bay
    hub_board = wm.box3(D["hub_board_x0"], D["hub_board_x1"],
                        P.hub_cy - P.hub_board_w / 2.0,
                        P.hub_cy + P.hub_board_w / 2.0,
                        P.hub_cz - P.hub_board_h / 2.0,
                        P.hub_cz + P.hub_board_h / 2.0)
    layers.append((clip_faces(hub_board, max_faces=800, seed=11),
                   (0.20, 0.60, 0.35), 1.0))
    plug = wm.box3(D["hub_port_x"], D["hub_port_x"] + 8.0,
                   D["hub_port_y"] - P.hub_plug_w / 2.0,
                   D["hub_port_y"] + P.hub_plug_w / 2.0,
                   D["hub_port_z"] - P.hub_plug_h / 2.0,
                   D["hub_port_z"] + P.hub_plug_h / 2.0)
    layers.append((clip_faces(plug, max_faces=600, seed=12),
                   (0.20, 0.35, 0.65), 0.9))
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
    ax.set_xlim(-150, 62)
    ax.set_ylim(-46, 150)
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

    note((0, 0, 4), "so101_horn_hub  (Ø20 x 6, 4x M3 on 9.9 sq)", (-148, 22))
    note((-18, -18, 12.7), "wrist_mount_base  (bottom interface + PCB tray)", (-148, 46))
    note((-10, -21.5, 19.5), "USB-C port  (flush recess)", (-148, 70))
    note((9.3, -22, 19.2), "XT30 port\n(face 0.5 proud of boss)", (14, 118))
    note((-12, 5, 16.0), "hand PCB (STEP) + XIAO", (14, 96))
    note((D["chain_cx"], -14, 23.0),
         "hub cable chain lane\n20 x 17 mm, assumed 10x10 chain", (14, 76))
    note((D["hub_board_x1"], 0, P.hub_cz),
         f"Feetech junction board service bay\nassumed 18x14x1.6 board, window {P.hub_window_w:g}x{P.hub_window_h:g}\nplug enters straight from outside (+X)", (14, 96))
    note((5, 14, 34), "TTLinker 35x21x8.3\n(lip pocket, 4 mm key)", (14, 56))
    note((26, 8, 42), "wrist_mount_body\n(2.4 walls, open back)", (14, 34))
    if palm is not None:
        note((-8, -10, Z_TOP + 14), "hand palm base\n(wrist face, 4x M3)", (14, 14))
    if so101 is not None:
        note((8, 12, -12), "SO-101 Wrist_Roll Follower\n(published STL)", (-148, -32))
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
        (Z_TOP, f"hand face Z={Z_TOP:.2f}"),
        (D["z_plate_under"], f"plate underside {D['z_plate_under']:.2f}"),
        (D["z_tt_lip_bot"], f"TT lip {D['z_tt_lip_bot']:.2f}"),
        (D["z_shelf_top"], f"shelf top {D['z_shelf_top']:.2f} (seam)"),
        (D["z_comp_top"], f"comp top {D['z_comp_top']:.2f}"),
        (D["z_floor_pcb"], f"PCB bottom {D['z_floor_pcb']:.2f}"),
        (D["z_body_bot"], f"base top {D['z_body_bot']:.2f}"),
        (P.arm_stack_z, f"horn face {P.arm_stack_z:.2f}"),
        (0.0, "hub Z=0"),
    ]
    for z, label in levels:
        ax.axhline(z, color="#888", lw=0.5, ls="--", zorder=0)
        ax.text(30.0, z, label, fontsize=7.0, va="center", ha="left", color="#222")
    for z in (-5.7,):
        ax.axhline(z, color="#888", lw=0.5, ls=":", zorder=0)

    ax.set_xlim(-30, 66)
    ax.set_ylim(-24, 68)
    ax.set_aspect("equal")
    ax.set_xlabel("Y (mm):  -Y = port wall / USB-C,  +Y = open back / TTLinker entry",
                  fontsize=8)
    ax.set_ylabel("Z (mm):  0 = SO-101 horn face,  +Z = toward hand", fontsize=8)
    ax.tick_params(labelsize=7.5)
    ax.grid(True, lw=0.3, alpha=0.35)
    ax.set_title(f"B. Section at X = {x0:.2f} mm (through XT30 port and hub axis)",
                 fontsize=10, loc="left")
    # annotate the ports in the section
    ab = dict(boxstyle="round,pad=0.2", fc="white", ec="none", alpha=0.8)
    ax.annotate("XT30 hole 12 x 7\nboss face Y=-19.05",
                xy=(-19.05, D["xt30_z"]), xytext=(-29.0, 50.0), fontsize=8,
                bbox=ab, arrowprops=dict(arrowstyle="->", lw=0.9))
    ax.annotate("XT30 body (PCB STEP)", xy=(-13.0, 19.2), xytext=(-29.0, 40.0),
                fontsize=8, bbox=ab, arrowprops=dict(arrowstyle="->", lw=0.9))
    ax.annotate("hand screws\nM3 x 10 Torx", xy=(13.44, 42.0), xytext=(34.0, 55.0),
                fontsize=8, bbox=ab, arrowprops=dict(arrowstyle="->", lw=0.9))
    ax.annotate("base front wall\n(base) up to seam", xy=(-21.8, 24.0),
                xytext=(-29.0, 60.0), fontsize=8, bbox=ab,
                arrowprops=dict(arrowstyle="->", lw=0.9))


# --------------------------------------------------- chain volume + panel C
def chain_bend_mesh():
    """Illustrative R18 bend of the chain outside the port wall (-Y, free air)."""
    import shapely.geometry as sg
    y0 = P.body_y_min - 4.0          # short straight stub past the wall face
    zc = 0.5 * (D["chain_z0"] + D["chain_z1"])
    r = P.chain_bend_r
    c = (y0, zc + r)                 # bend centre in (Y, Z)
    ri, ro = r - P.chain_h / 2.0, r + P.chain_h / 2.0
    ang = np.linspace(np.pi, 1.5 * np.pi, 25)
    outer = np.column_stack([c[0] + ro * np.cos(ang), c[1] + ro * np.sin(ang)])
    inner = np.column_stack([c[0] + ri * np.cos(ang[::-1]),
                             c[1] + ri * np.sin(ang[::-1])])
    bend = wm.Polygon(np.vstack([outer, inner]))
    stub = wm.box(D["chain_x0"], y0, D["chain_x1"], P.body_y_min)
    # prism along X: build in Y-Z, swap to X-Y then extrude in Z via yprism-like
    poly_yz = bend.union(sg.box(y0, D["chain_z0"], P.body_y_min + 1.0,
                                D["chain_z1"]))
    if poly_yz.geom_type != "Polygon":
        poly_yz = max(poly_yz.geoms, key=lambda g: g.area)
    # yprism takes an X-Z polygon; here build with trimesh directly
    m = trimesh.creation.extrude_polygon(poly_yz, height=P.chain_outer_w)
    # extrude is along +Z; map (u, v, w) -> (x, y, z) = (w + x0, u, v)
    v = m.vertices.copy()
    m.vertices = np.column_stack([v[:, 2] + D["chain_x0"], v[:, 0], v[:, 1]])
    m.fix_normals()
    return m


def panel_c(ax, base, body):
    x0 = D["chain_cx"]
    fill_paths(ax, section_paths(base, x0), "#4c78a8", "#1f3f5f", alpha=0.95)
    fill_paths(ax, section_paths(body, x0), "#8fa8bf", "#1f3f5f", alpha=0.55,
               hatch="///")
    # chain envelope cross-section inside the lane (Y-Z) + bend outside wall
    z0, z1 = D["chain_z0"], D["chain_z1"]
    ax.add_patch(Rectangle((P.body_y_min, z0), P.chain_y_end - P.body_y_min,
                           z1 - z0, fc="#f2bf26", ec="#8a6400", lw=1.2,
                           alpha=0.9, zorder=6))
    bend = chain_bend_mesh()
    sec = bend.section(plane_origin=[x0, 0, 0], plane_normal=[1, 0, 0])
    if sec is not None:
        for ent in sec.entities:
            pts = sec.vertices[ent.points][:, 1:3]
            if len(pts) > 2:
                ax.fill(pts[:, 0], pts[:, 1], fc="#f2bf26", ec="#8a6400",
                        lw=1.2, alpha=0.9, zorder=6)
    # bend keep-out (outer radius R + outer height) and bend centre
    y0 = P.body_y_min - 4.0
    zc = 0.5 * (z0 + z1)
    c = (y0, zc + P.chain_bend_r)
    th = np.linspace(np.pi, 1.5 * np.pi, 60)
    rb = D["chain_bend_outer_r"]
    ax.plot(c[0] + rb * np.cos(th), c[1] + rb * np.sin(th), "--", color="#b07a00",
            lw=1.0, zorder=5)
    ax.plot([c[0]], [c[1]], "+", color="#b07a00", ms=8, zorder=5)
    ax.plot([c[0], c[0] - rb], [c[1], c[1]], ":", color="#b07a00", lw=0.7,
            zorder=5)
    ab = dict(boxstyle="round,pad=0.2", fc="white", ec="none", alpha=0.85)
    ax.annotate("port wall opening\n(full lane, 20 x 17)",
                xy=(P.body_y_min - 0.5, 0.5 * (z0 + z1)),
                xytext=(-19.0, 36.0), fontsize=8, bbox=ab,
                arrowprops=dict(arrowstyle="->", lw=0.9))
    ax.annotate("chain 18 x 15 outer\n(assumed 10 x 10, R18)\nclearance 1.0 all round",
                xy=(-10.0, 21.0), xytext=(-2.0, 46.0), fontsize=8, bbox=ab,
                arrowprops=dict(arrowstyle="->", lw=0.9))
    ax.annotate(f"R{P.chain_bend_r:.0f} bend\noutside wall (free air)",
                xy=(c[0] - 12.0, c[1] - 12.0), xytext=(-61.0, 4.0), fontsize=8, bbox=ab,
                arrowprops=dict(arrowstyle="->", lw=0.9))
    ax.annotate(f"bend keep-out\nR{rb:.1f}", xy=(c[0] - rb * 0.707, c[1] - rb * 0.707),
                xytext=(-61.0, 56.0), fontsize=8, bbox=ab,
                arrowprops=dict(arrowstyle="->", lw=0.9))
    ax.axvline(P.body_y_min, color="#444", lw=0.8, ls="-", zorder=2)
    ax.text(P.body_y_min + 0.7, 64.5, "port wall face Y=-23", fontsize=7,
            va="top", ha="left", color="#444")

    ax.set_xlim(-62, 28)
    ax.set_ylim(-14, 66)
    ax.set_aspect("equal")
    ax.set_xlabel("Y (mm):  -Y = port wall / free air,  +Y = open back / PCB",
                  fontsize=8)
    ax.set_ylabel("Z (mm)", fontsize=8)
    ax.tick_params(labelsize=7.5)
    ax.grid(True, lw=0.3, alpha=0.35)
    ax.set_title(f"C. Section at X = {x0:.2f} mm (cable chain lane through "
                 f"port wall, R{P.chain_bend_r:.0f} bend outside)",
                 fontsize=10, loc="left")


def section_paths_z(mesh, z0):
    """Section at Z = z0, returned as (Y, X) points for the bay plan view."""
    sec = mesh.section(plane_origin=[0.0, 0.0, z0], plane_normal=[0.0, 0.0, 1.0])
    if sec is None:
        return []
    out = []
    for ent in sec.entities:
        pts = sec.vertices[ent.points][:, [1, 0]]
        if len(pts) > 2:
            out.append(pts)
    return out


def panel_d(ax, base, body):
    z0 = D["hub_port_z"]
    fill_paths(ax, section_paths_z(base, z0), "#4c78a8", "#1f3f5f", alpha=0.95)
    fill_paths(ax, section_paths_z(body, z0), "#8fa8bf", "#1f3f5f", alpha=0.55,
               hatch="///")
    # chain envelope on the left (through lane at this Z)
    ax.add_patch(Rectangle((-23.0, D["chain_x0"]),
                           P.chain_y_end - (-23.0), P.chain_outer_w,
                           fc="#f2bf26", ec="#8a6400", lw=1.0, alpha=0.85,
                           zorder=4))
    ax.text(-10.5, 0.5 * (D["chain_x0"] + D["chain_x1"]),
            "chain lane\n(X -35..-15)", ha="center", va="center",
            fontsize=7.5, color="#5a4200", zorder=5)
    # junction board, header, plug overmold and insertion arrow
    ax.add_patch(Rectangle((P.hub_cy - P.hub_board_w / 2.0, D["hub_board_x0"]),
                           P.hub_board_w, P.hub_board_t,
                           fc="#2e7d32", ec="#143d17", lw=1.2, zorder=7))
    hw = 7.5  # assumed 5264-3P header width along Y
    ax.add_patch(Rectangle((D["hub_port_y"] - hw / 2.0, D["hub_board_x1"]),
                           hw, P.hub_header_h, fc="#9e7a35", ec="#4d3a12",
                           lw=1.0, zorder=8))
    ax.add_patch(Rectangle((D["hub_port_y"] - P.hub_plug_w / 2.0,
                            D["hub_port_x"]),
                           P.hub_plug_w, 10.0, fill=False, ls="--",
                           ec="#204a87", lw=1.2, zorder=9))
    ax.annotate("", xy=(D["hub_port_x"] + 8.5, D["hub_port_z"]),
                xytext=(D["hub_port_x"] + 1.0, D["hub_port_z"]),
                arrowprops=dict(arrowstyle="->", lw=1.6, color="#204a87"),
                zorder=10)
    ab = dict(boxstyle="round,pad=0.2", fc="white", ec="none", alpha=0.85)
    ax.annotate("junction board 18x14x1.6 (assumed)\npocket 0.3 per side, 1 mm lip",
                xy=(0.0, D["hub_board_x0"]), xytext=(-29.0, 47.0),
                fontsize=8, bbox=ab, arrowprops=dict(arrowstyle="->", lw=0.9))
    ax.annotate(f"window {P.hub_window_w:g} x {P.hub_window_h:g}\n(plug + 0.5 per side)\nchamfer {P.hub_window_chamfer:g} mouth",
                xy=(D["hub_window_y0"] - 0.5, D["hub_x_out"] + 1.5),
                xytext=(17.0, 55.0), fontsize=8, bbox=ab,
                arrowprops=dict(arrowstyle="->", lw=0.9))
    ax.annotate("port face X=37.9\n(0.5 proud of wall)",
                xy=(D["hub_port_x"], D["hub_port_z"] + 3.0),
                xytext=(17.0, 47.0), fontsize=8, bbox=ab,
                arrowprops=dict(arrowstyle="->", lw=0.9))
    ax.annotate("plug overmold\nstraight in from outside",
                xy=(D["hub_port_x"] + 5.0, D["hub_port_z"] + P.hub_plug_h / 2.0),
                xytext=(17.0, 39.0), fontsize=8, bbox=ab,
                arrowprops=dict(arrowstyle="->", lw=0.9))
    ax.axvline(P.body_y_max, color="#666", lw=0.6, ls=":", zorder=1)
    ax.text(P.body_y_max - 0.5, 13.0, "open back Y=25.2", fontsize=7,
            ha="right", color="#444")

    ax.set_xlim(-40, 32)
    ax.set_ylim(12, 60)
    ax.set_aspect("equal")
    ax.set_xlabel("Y (mm):  -Y = port wall,  +Y = open back", fontsize=8)
    ax.set_ylabel("X (mm):  +X = right outer wall / bay", fontsize=8)
    ax.tick_params(labelsize=7.5)
    ax.grid(True, lw=0.3, alpha=0.35)
    ax.set_title(f"D. Plan section at Z = {z0:.2f} mm (junction board bay, "
                 f"window and plug path in the right wall)", fontsize=10,
                 loc="left")


def main():
    hub = load_stl("so101_horn_hub.stl")
    base = load_stl("wrist_mount_base.stl")
    body = load_stl("wrist_mount_body.stl")
    pcbs = load_pcb_scene()
    palm = load_palm()
    so101 = load_so101()

    fig = plt.figure(figsize=(19, 18), dpi=150)
    ax1 = fig.add_axes([0.01, 0.32, 0.47, 0.64])
    ax2 = fig.add_axes([0.49, 0.70, 0.50, 0.26])
    ax3 = fig.add_axes([0.49, 0.37, 0.50, 0.26])
    ax4 = fig.add_axes([0.49, 0.03, 0.50, 0.29])
    panel_a(ax1, hub, base, body, pcbs, palm, so101)
    panel_b(ax2, hub, base, body, pcbs, palm, so101)
    panel_c(ax3, base, body)
    panel_d(ax4, base, body)
    fig.suptitle("Aero Hand Open - SO-101 wrist mount v0 + hub cable chain lane + "
                 "Feetech junction board service bay  |  all dimensions mm  |  "
                 "chain and junction board: assumed sizes (parameters)",
                 fontsize=11, x=0.01, ha="left")
    out = os.path.join(HERE, "wrist_mount_section.png")
    fig.savefig(out, facecolor="white")
    print("wrote", out)


if __name__ == "__main__":
    main()
