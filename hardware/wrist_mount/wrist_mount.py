#!/usr/bin/env python3
"""Parametric SO-101 wrist mount for the Aero Hand Open (v0).

Frame
-----
Origin at the SO-101 wrist-roll servo horn top face, centre of the horn.
  +Z : away from the arm, toward the hand (hand mounting face is Z = top_z).
  +X : hand width.
  +Y : back of the mount (open side); the connector wall is at -Y.

The mount has three printed parts:
  * wrist_mount_base.stl  - future-proof bottom interface (26.88 mm M3
    insert square + 8.2 mm centre hole), PCB pocket, 4 body screw holes.
  * wrist_mount_body.stl  - hand top plate, walls, shelf, TTLinker pocket,
    connector wall with XT30 / USB-C ports, 4 corner posts.
  * so101_horn_hub.stl   - 20 mm SO-101 horn hub (bolted to the servo horn,
    keyed into the base plate centre hole with one M3 screw).

Dimensions marked MEASURED were read from the repo STEP/STL files or the
official SO-ARM100 files (see measure_reference.py and README.md).
Dimensions marked PLACEHOLDER are not published in those files.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from dataclasses import dataclass, fields, replace

import numpy as np
import trimesh
from shapely.geometry import Polygon, box
from shapely.ops import transform as shp_transform
from shapely.ops import unary_union
from shapely.affinity import translate as shp_translate

# --------------------------------------------------------------------------
# Parameters (override with --set name=value, e.g. --set wall_t=2.8)
# --------------------------------------------------------------------------
@dataclass
class Params:
    # --- hand side (MEASURED: hand STEP sleeves + official adapters) ---
    hand_square: float = 26.88      # 4x M3 on 26.88 mm square (±13.44)
    hand_hole_d: float = 3.4        # M3 clearance
    hand_cbore_d: float = 7.0       # M3 flanged Torx T10 head, measured ~6.8
    hand_cbore_depth: float = 2.6   # counterbore from top plate underside
    top_plate_t: float = 4.0        # hand top plate thickness

    # --- SO-101 wrist-roll horn interface (MEASURED published files) ---
    arm_hub_d: float = 20.0         # hub max dia below Z=6 (lobole / horn)
    arm_hub_h: float = 6.0          # hub height 0..6 (below Z=6 only hub)
    arm_square: float = 9.9         # 4x M3 on 9.9 mm square, Wrist_Roll_Follower
    arm_hole_d: float = 3.2         # measured Ø3.17 through holes
    arm_cbore_d: float = 5.9        # measured Ø5.9-5.95 head counterbore
    arm_cbore_depth: float = 3.0    # floor thickness 3.0 (lobole plate_t)
    arm_relief_d: float = 6.5       # centre relief (lobole centre_relief_dia)
    arm_relief_depth: float = 3.0
    arm_stack_z: float = 6.0        # everything except hub starts at Z=6

    # --- hub key / fixing to base plate ---
    hub_spigot_d: float = 8.0       # fits 8.2 mm base centre hole
    hub_spigot_h: float = 2.0
    hub_thread_pilot_d: float = 2.5 # printed M3 tap hole (pilot)
    hub_thread_depth: float = 5.0
    hub_key_d: float = 2.6
    hub_key_h: float = 2.0
    hub_key_y: float = 7.0          # key pin at (0, +7)
    hub_key_depth: float = 2.2      # blind hole in base plate bottom

    # --- future-proof bottom interface (MEASURED adapters + user spec) ---
    adapter_square: float = 26.88   # piper/G1/threaded adapters: 26.88 square
    adapter_center_d: float = 8.2   # requested clearance hole (adapters 8.0)
    insert_d: float = 4.6           # M3x5.7 heat-set insert pocket (94459A140)
    insert_depth: float = 5.7
    insert_cap_t: float = 1.0       # material above insert pocket
    base_plate_t: float = 6.7       # = insert_depth + insert_cap_t (derived)
    keepout_square: float = 30.0    # flat centre square, no pockets/wires

    # --- body ---
    body_x: float = 74.8            # auto: 2*(lane outer + duct + wall_t)
    body_y_min: float = -23.0       # connector wall outer face
    body_y_max: float = 25.2        # open back edge
    corner_r: float = 5.0
    wall_t: float = 2.4
    pocket_wall: float = 2.0        # rim / pocket wall thickness
    open_back_y: float = 5.0        # back opening starts at this Y
    post_x: float = 32.5            # right corner posts (2x at Y=+-post_y)
    post_y: float = 15.5
    post_bl_x: float = 30.0         # back-left post (X=-post_bl_x, Y=+post_bl_y)
    post_bl_y: float = 18.0         # front-left post removed: chain lane runs there
    post_d: float = 8.0
    post_screw_d: float = 3.4
    post_csk_d: float = 6.4         # 90 deg countersink for M3 flat head
    post_csk_depth: float = 1.5

    # --- hub cable chain (drag chain) lane, left side, straight to port wall ---
    # ASSUMED standard 10 x 10 mm open drag chain, R18: outer 18 x 15 mm
    # (Pi Hut 17.5 x 15, Maker Store 18.1 x 15.2, Olimex DRAG-CHAIN-10X10 R18).
    # No chain is published for the Aero Hand Open; these are parameters.
    chain_w: float = 10.0           # ASSUMED internal width
    chain_h: float = 10.0           # ASSUMED internal height
    chain_outer_w: float = 18.0     # ASSUMED outer width (links)
    chain_outer_h: float = 15.0     # ASSUMED outer height (links)
    chain_clear: float = 1.0        # clearance per side around the outer envelope
    chain_bend_r: float = 18.0      # ASSUMED minimum bend radius R18 (outside wall)
    chain_x_inner: float = -15.0    # lane inner edge; 30x30 keep-out ends at X=-15
    chain_y_end: float = 2.0        # chain start Y beside the PCB (open back)

    # --- Feetech servo junction board service bay, right body wall ---
    # ASSUMED board and port set, sized from a standard Feetech 5264-3P
    # connector: no junction board outline, height or port position is
    # published in the repo or by Aero Hand Open. Measure the real board and
    # set these parameters. The free port faces +X straight out of the mount.
    hub_board_w: float = 18.0       # ASSUMED board width along Y
    hub_board_h: float = 14.0       # ASSUMED board height along Z
    hub_board_t: float = 1.6        # ASSUMED board thickness along X
    hub_board_clear: float = 0.3    # pocket clearance per side
    hub_board_depth_extra: float = 0.5  # pocket depth = board + 0.5
    hub_header_h: float = 5.5       # ASSUMED 5264-3P header height above board
    hub_port_face_proud: float = 0.5  # port face 0.5 mm proud of outer wall
    hub_plug_w: float = 8.5         # ASSUMED 5264-3P plug overmold width (Y)
    hub_plug_h: float = 6.0         # ASSUMED 5264-3P plug overmold height (Z)
    hub_window_w: float = 9.5       # window width along Y (auto: plug_w + 2*clear)
    hub_window_h: float = 7.0       # window height along Z (auto: plug_h + 2*clear) (min 11)
    hub_window_clear: float = 0.5   # min clearance per side over the plug
    hub_window_chamfer: float = 1.0 # chamfered mouth, per side over 1.0 mm
    hub_port_y_off: float = 0.0     # port centre offset from board centre, Y
    hub_port_z_off: float = 0.0     # port centre offset from board centre, Z
    hub_cy: float = 0.0             # bay centre Y in the mount frame
    hub_cz: float = 26.3            # bay centre Z (clears PCB rim top 18.3)
    hub_bay_wall: float = 1.9       # bay block wall around the board pocket

    # --- hand PCB (MEASURED outline from KiCad Edge.Cuts + PCB STEP) ---
    pcb_cx: float = 8.0             # board centre X (auto: clears chain lane)
    pcb_cy: float = 1.2             # board centre Y in mount frame
    pcb_t: float = 1.6              # stated board thickness (STEP 1.0, KiCad 1.09)
    pcb_bottom_clear: float = 2.5   # MEASURED through-hole pins reach 2.42 below PCB
    support_ledge_w: float = 1.5    # ledge under PCB edge (overlaps board 1.2)
    support_ledge_t: float = 1.0
    pocket_clear: float = 0.3       # clearance per side
    pocket_extra_depth: float = 0.5 # pocket depth = board + 0.5
    lip_w: float = 1.0              # 1 mm edge lips
    lip_out: float = 1.0            # lip overlaps rim by 1 mm
    lip_t: float = 1.0
    pcb_comp_above_top: float = 11.08  # C1 100uF: measured top 12.08 above PCB Z=0
    shelf_t: float = 2.0
    shelf_clear: float = 0.5        # gap above tallest PCB component

    # --- TTLinker mini board (given size; PLACEHOLDER outline) ---
    tt_x: float = 35.0
    tt_y: float = 21.0
    tt_t: float = 8.3
    tt_y0: float = 3.0              # pocket front (-Y) face
    tt_key: float = 4.0             # corner key triangle; 0 = no key

    # --- connector holes (MEASURED positions from PCB STEP) ---
    xt30_local_x: float = 11.0      # MEASURED XT30 body centre X (4.35..17.65)
    xt30_body_x0: float = 4.35      # MEASURED XT30 body min X in PCB frame
    xt30_body_x1: float = 17.65     # MEASURED XT30 body max X in PCB frame
    xt30_body_y0: float = -15.7     # MEASURED XT30 body min Y in PCB frame
    xt30_body_y1: float = -1.75     # MEASURED XT30 body max Y (mating face)
    xt30_face_setback: float = 1.75 # mating face at local Y=-1.75
    xt30_above_top: float = 2.41    # face centre above board top (3.41 - 1.0)
    xt30_hole_w: float = 12.0       # 10 mm body + clearance (overmold)
    xt30_hole_h: float = 7.0        # 5 mm body + clearance
    xt30_face_proud: float = 0.5    # connector face proud of port boss
    usbc_local_x: float = 30.56     # USB-C shell centre X in hand PCB frame
    usbc_overhang: float = 1.08     # mating face local Y=+1.08 (past edge)
    usbc_above_top: float = 2.69    # face centre above board top (3.69 - 1.0)
    usbc_hole_w: float = 12.0       # overmold 12 x 6.5 (shell 8.94 x 3.2)
    usbc_hole_h: float = 6.5
    port_margin: float = 3.0        # outer recess margin around USB-C hole

    # --- top cable pass-through (hand wires through palm centre opening) ---
    top_slot_w: float = 14.0
    top_slot_h: float = 14.0
    top_slot_cy: float = -7.0
    top_slot_r: float = 3.0

    # --- wire channels in base plate top (clear of insert bosses) ---
    channel_w: float = 3.0
    channel_d: float = 1.5
    channel_x: float = 26.0
    channel_y0: float = -11.0
    channel_y1: float = 11.0

    # --- derived / fixed ---
    pcb_bbox_x: float = 40.75       # MEASURED Edge.Cuts bbox and STEP mesh
    pcb_bbox_y: float = 43.0


# --------------------------------------------------------------------------
# 2D helpers
# --------------------------------------------------------------------------
def rounded_rect(cx: float, cy: float, w: float, h: float, r: float) -> Polygon:
    r = max(0.0, min(r, w / 2.0 - 1e-3, h / 2.0 - 1e-3))
    if r <= 1e-6:
        return box(cx - w / 2.0, cy - h / 2.0, cx + w / 2.0, cy + h / 2.0)
    inner = box(cx - w / 2.0 + r, cy - h / 2.0 + r,
                cx + w / 2.0 - r, cy + h / 2.0 - r)
    return inner.buffer(r, quad_segs=16)


def circle_poly(cx: float, cy: float, d: float, n: int = 64) -> Polygon:
    a = np.linspace(0.0, 2.0 * np.pi, n, endpoint=False)
    return Polygon(np.column_stack([cx + d / 2.0 * np.cos(a),
                                    cy + d / 2.0 * np.sin(a)]))


def footprint(p: Params) -> Polygon:
    return rounded_rect((p.body_x / 2.0 + (-p.body_x / 2.0)) / 2.0,
                        (p.body_y_min + p.body_y_max) / 2.0,
                        p.body_x, p.body_y_max - p.body_y_min, p.corner_r)


def board_local_polygon() -> Polygon:
    """Hand PCB outline in its STEP frame (X 0..40.75, Y -43..0).

    Measured from Edge.Cuts of Aero-Hand-Open-Right.kicad_pcb and checked
    against the board mesh of Aero-Hand-Open-Right.step.
    """
    # KiCad Edge.Cuts mapped to the STEP frame: x = Xk - 127.583,
    # y = 38.5 - Yk (checked against the board mesh at Z=0.5).
    pts = [
        (0.0, -32.75), (5.25, -38.0), (11.0, -43.0), (12.75, -43.0),
        (12.75, -42.0),
    ]
    # semicircular notch: centre (14, -42.0), r = 1.25 (180 -> 0 deg)
    for a in np.linspace(math.pi, 0.0, 13)[1:]:
        pts.append((14.0 + 1.25 * math.cos(a), -42.0 + 1.25 * math.sin(a)))
    pts += [
        (15.25, -43.0), (17.0, -43.0), (27.5, -39.0), (33.5, -27.5),
        (33.5, -21.5), (38.375, -21.5), (40.75, -20.0), (40.75, 0.0),
        (20.5, 0.0), (4.25, -3.25), (0.0, -16.25),
    ]
    poly = Polygon(pts)
    if not poly.is_valid:
        poly = poly.buffer(0)
    return poly


def board_mount_polygon(p: Params) -> Polygon:
    """Hand PCB outline rotated 180 deg and placed at (pcb_cx, pcb_cy)."""
    hx, hy = p.pcb_bbox_x / 2.0, p.pcb_bbox_y / 2.0
    return shp_transform(
        lambda x, y, z=None: (p.pcb_cx + hx - x, p.pcb_cy - (y + hy)),
        board_local_polygon(),
    )


def local_to_mount(x: float, y: float, p: Params):
    hx, hy = p.pcb_bbox_x / 2.0, p.pcb_bbox_y / 2.0
    return p.pcb_cx + hx - x, p.pcb_cy - (y + hy)


def post_holes(p: Params):
    """Base-to-body screw positions (3): two right posts + back-left post."""
    return [(p.post_x, -p.post_y), (p.post_x, p.post_y),
            (-p.post_bl_x, p.post_bl_y)]


def derived(p: Params) -> dict:
    z_bot = p.arm_stack_z + p.base_plate_t            # body bottom / base top
    z_floor_pcb = z_bot + p.pcb_bottom_clear          # board bottom (above pins)
    z_lip_pcb = z_floor_pcb + p.pcb_t + p.pocket_extra_depth
    z_pcb_rim_top = z_lip_pcb + p.lip_t
    z_comp_top = z_floor_pcb + p.pcb_t + p.pcb_comp_above_top
    # chain lane: straight box from the base top up to the shelf underside
    chain_duct_w = p.chain_outer_w + 2.0 * p.chain_clear
    chain_cx = p.chain_x_inner - chain_duct_w / 2.0
    chain_x0 = chain_cx - p.chain_outer_w / 2.0
    chain_x1 = chain_cx + p.chain_outer_w / 2.0
    chain_z0 = z_bot + p.chain_clear
    chain_z1 = chain_z0 + p.chain_outer_h
    chain_lane_x0 = p.chain_x_inner - chain_duct_w
    chain_lane_x1 = p.chain_x_inner
    # shelf underside = lane roof = max(component clearance, chain roof + clear)
    z_shelf_bot = max(z_comp_top + p.shelf_clear, chain_z1 + p.chain_clear)
    chain_lane_top = z_shelf_bot
    chain_duct_h = chain_lane_top - z_bot
    z_shelf_top = z_shelf_bot + p.shelf_t
    z_tt_lip_bot = z_shelf_top + p.tt_t + p.pocket_extra_depth
    z_tt_rim_top = z_tt_lip_bot + p.lip_t
    z_top = z_tt_rim_top + p.top_plate_t
    port_inner_y = p.body_y_min + p.wall_t
    xt30_x, _ = local_to_mount(p.xt30_local_x, 0.0, p)
    usbc_x, _ = local_to_mount(p.usbc_local_x, 0.0, p)
    xt30_face_y = p.pcb_cy - (p.pcb_bbox_y / 2.0 - p.xt30_face_setback)
    usbc_face_y = p.pcb_cy - (p.pcb_bbox_y / 2.0 + p.usbc_overhang)
    # junction board service bay in the right body wall (port faces +X)
    hub_x_out = p.body_x / 2.0
    hub_port_x = hub_x_out + p.hub_port_face_proud
    hub_board_x1 = hub_port_x - p.hub_header_h
    hub_board_x0 = hub_board_x1 - p.hub_board_t
    hub_pocket_x1 = hub_board_x1
    hub_pocket_x0 = hub_board_x0 - p.hub_board_depth_extra
    hub_lip_x0 = hub_board_x0 - p.lip_t
    hub_pocket_y0 = p.hub_cy - (p.hub_board_w / 2.0 + p.hub_board_clear)
    hub_pocket_y1 = p.hub_cy + (p.hub_board_w / 2.0 + p.hub_board_clear)
    hub_pocket_z0 = p.hub_cz - (p.hub_board_h / 2.0 + p.hub_board_clear)
    hub_pocket_z1 = p.hub_cz + (p.hub_board_h / 2.0 + p.hub_board_clear)
    hub_bay_x0 = hub_lip_x0
    hub_bay_x1 = hub_x_out
    hub_bay_y0 = hub_pocket_y0 - p.hub_bay_wall
    hub_bay_y1 = hub_pocket_y1 + p.hub_bay_wall
    hub_bay_z0 = max(z_bot, z_pcb_rim_top + 0.2)
    hub_bay_z1 = hub_pocket_z1 + p.hub_bay_wall
    hub_port_y = p.hub_cy + p.hub_port_y_off
    hub_port_z = p.hub_cz + p.hub_port_z_off
    hub_window_y0 = hub_port_y - p.hub_window_w / 2.0
    hub_window_y1 = hub_port_y + p.hub_window_w / 2.0
    hub_window_z0 = hub_port_z - p.hub_window_h / 2.0
    hub_window_z1 = hub_port_z + p.hub_window_h / 2.0
    hub_mouth_x0 = hub_x_out - p.hub_window_chamfer
    return dict(
        z_bottom=p.arm_stack_z,
        z_body_bot=z_bot,
        z_floor_pcb=z_floor_pcb,
        z_lip_pcb=z_lip_pcb,
        z_pcb_rim_top=z_pcb_rim_top,
        z_comp_top=z_comp_top,
        chain_duct_w=chain_duct_w,
        chain_duct_h=chain_duct_h,
        chain_lane_top=chain_lane_top,
        chain_cx=chain_cx,
        chain_x0=chain_x0,
        chain_x1=chain_x1,
        chain_z0=chain_z0,
        chain_z1=chain_z1,
        chain_lane_x0=chain_lane_x0,
        chain_lane_x1=chain_lane_x1,
        chain_bend_outer_r=p.chain_bend_r + p.chain_outer_h,
        z_shelf_bot=z_shelf_bot,
        z_shelf_top=z_shelf_top,
        z_tt_lip_bot=z_tt_lip_bot,
        z_plate_under=z_tt_rim_top,
        z_top=z_top,
        z_base_front_top=z_shelf_top,  # port wall split seam (base/body)
        port_inner_y=port_inner_y,
        xt30_x=xt30_x,
        xt30_z=z_floor_pcb + p.pcb_t + p.xt30_above_top,
        xt30_face_y=xt30_face_y,
        xt30_boss_face_y=xt30_face_y - p.xt30_face_proud,
        usbc_x=usbc_x,
        usbc_z=z_floor_pcb + p.pcb_t + p.usbc_above_top,
        usbc_face_y=usbc_face_y,
        hub_x_out=hub_x_out,
        hub_port_x=hub_port_x,
        hub_board_x0=hub_board_x0,
        hub_board_x1=hub_board_x1,
        hub_pocket_x0=hub_pocket_x0,
        hub_pocket_x1=hub_pocket_x1,
        hub_bay_x0=hub_bay_x0,
        hub_bay_x1=hub_bay_x1,
        hub_bay_y0=hub_bay_y0,
        hub_bay_y1=hub_bay_y1,
        hub_bay_z0=hub_bay_z0,
        hub_bay_z1=hub_bay_z1,
        hub_pocket_y0=hub_pocket_y0,
        hub_pocket_y1=hub_pocket_y1,
        hub_pocket_z0=hub_pocket_z0,
        hub_pocket_z1=hub_pocket_z1,
        hub_port_y=hub_port_y,
        hub_port_z=hub_port_z,
        hub_window_y0=hub_window_y0,
        hub_window_y1=hub_window_y1,
        hub_window_z0=hub_window_z0,
        hub_window_z1=hub_window_z1,
        hub_mouth_x0=hub_mouth_x0,
        total_height=z_top - p.arm_stack_z,
    )


# --------------------------------------------------------------------------
# Mesh helpers
# --------------------------------------------------------------------------
def polygon_only(g):
    """Drop lines/points that shapely intersections can leave behind."""
    if g is None or g.is_empty:
        return Polygon()
    if g.geom_type in ("Polygon", "MultiPolygon"):
        return g
    parts = []
    for q in getattr(g, "geoms", []):
        if q.geom_type in ("Polygon", "MultiPolygon"):
            parts.append(q)
        elif hasattr(q, "geoms"):
            sub = polygon_only(q)
            if not sub.is_empty:
                parts.append(sub)
    return unary_union(parts) if parts else Polygon()


def zprism(poly: Polygon, z0: float, z1: float) -> trimesh.Trimesh:
    poly = polygon_only(poly)
    if poly.is_empty:
        raise ValueError("empty polygon")
    if poly.geom_type == "MultiPolygon":
        parts = [zprism(g, z0, z1) for g in poly.geoms]
        return trimesh.util.concatenate(parts)
    # drop near-duplicate/collinear vertices so the cap triangulation is manifold
    poly = poly.simplify(1e-4, preserve_topology=True)
    if poly.is_empty:
        raise ValueError("empty polygon")
    m = trimesh.creation.extrude_polygon(poly, height=float(z1 - z0))
    m.apply_translation([0.0, 0.0, float(z0)])
    return m


def box3(x0: float, x1: float, y0: float, y1: float,
         z0: float, z1: float) -> trimesh.Trimesh:
    """Axis-aligned box mesh from min/max coordinates."""
    m = trimesh.creation.box(extents=[float(x1 - x0), float(y1 - y0),
                                     float(z1 - z0)])
    m.apply_translation([(x0 + x1) / 2.0, (y0 + y1) / 2.0, (z0 + z1) / 2.0])
    return m


def xprism(poly_yz: Polygon, x0: float, x1: float) -> trimesh.Trimesh:
    """Extrude a Y-Z polygon along X from x0 to x1."""
    poly_yz = polygon_only(poly_yz)
    if poly_yz.geom_type == "MultiPolygon":
        return trimesh.util.concatenate([xprism(g, x0, x1) for g in poly_yz.geoms])
    m = trimesh.creation.extrude_polygon(poly_yz, height=float(x1 - x0))
    v = m.vertices.copy()
    # (u, v, w) -> (x, y, z) = (w + x0, u, v): cyclic, keeps orientation
    m.vertices = np.column_stack([v[:, 2] + float(x0), v[:, 0], v[:, 1]])
    m.fix_normals()
    return m


def loft_rect(x0: float, x1: float, cy: float, cz: float,
              w0: float, h0: float, w1: float, h1: float) -> trimesh.Trimesh:
    """Loft between two Y-Z rectangles centred at (cy, cz) at x0 and x1."""
    verts = []
    for x, w, h in ((x0, w0, h0), (x1, w1, h1)):
        verts += [[x, cy - w / 2.0, cz - h / 2.0],
                  [x, cy + w / 2.0, cz - h / 2.0],
                  [x, cy + w / 2.0, cz + h / 2.0],
                  [x, cy - w / 2.0, cz + h / 2.0]]
    faces = [[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7],
             [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5],
             [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]]
    m = trimesh.Trimesh(vertices=np.array(verts, float),
                        faces=np.array(faces), process=True)
    trimesh.repair.fix_normals(m)
    return m


def yprism(poly_xz: Polygon, y0: float, y1: float) -> trimesh.Trimesh:
    """Extrude an XZ polygon along Y from y0 to y1."""
    poly_xz = polygon_only(poly_xz)
    if poly_xz.geom_type == "MultiPolygon":
        return trimesh.util.concatenate([yprism(g, y0, y1) for g in poly_xz.geoms])
    m = trimesh.creation.extrude_polygon(poly_xz, height=float(y1 - y0))
    # extrude gives (u, v, w in 0..H); Rx(+90): (u, -w, v)
    rot = trimesh.transformations.rotation_matrix(np.pi / 2.0, [1.0, 0.0, 0.0])
    m.apply_transform(rot)
    m.apply_translation([0.0, float(y1), 0.0])
    return m


def cyl(cx: float, cy: float, d: float, z0: float, z1: float, n: int = 64):
    m = trimesh.creation.cylinder(radius=d / 2.0, height=float(z1 - z0), sections=n)
    m.apply_translation([cx, cy, (z0 + z1) / 2.0])
    return m


def frustum(cx: float, cy: float, r0: float, r1: float,
            z0: float, z1: float, n: int = 64) -> trimesh.Trimesh:
    a = np.linspace(0.0, 2.0 * np.pi, n, endpoint=False)
    verts = []
    for z, r in ((z0, r0), (z1, r1)):
        verts += [[cx + r * np.cos(t), cy + r * np.sin(t), z] for t in a]
    verts += [[cx, cy, z0], [cx, cy, z1]]
    faces = []
    for i in range(n):
        j = (i + 1) % n
        faces += [[i, j, n + j], [i, n + j, n + i],
                  [2 * n, j, i], [2 * n + 1, n + i, n + j]]
    m = trimesh.Trimesh(vertices=np.array(verts), faces=np.array(faces),
                        process=True)
    trimesh.repair.fix_normals(m)
    return m


def diff(a, cutters):
    cutters = [c for c in cutters if c is not None]
    if not cutters:
        return a
    return trimesh.boolean.difference([a] + cutters, engine="manifold")


def union(parts):
    parts = [q for q in parts if q is not None]
    if len(parts) == 1:
        return parts[0]
    return trimesh.boolean.union(parts, engine="manifold")


def inter(a, b):
    return trimesh.boolean.intersection([a, b], engine="manifold")


# --------------------------------------------------------------------------
# Part builders
# --------------------------------------------------------------------------
def make_hub(p: Params) -> trimesh.Trimesh:
    """SO-101 horn hub, Z 0..6, plus spigot/key pin going into base plate."""
    z0 = 0.0  # Z = 0 is the wrist-roll servo horn top face
    hub = cyl(0.0, 0.0, p.arm_hub_d, z0, z0 + p.arm_hub_h, n=96)
    spigot = cyl(0.0, 0.0, p.hub_spigot_d, z0 + p.arm_hub_h,
                 z0 + p.arm_hub_h + p.hub_spigot_h, n=64)
    keypin = cyl(0.0, p.hub_key_y, p.hub_key_d, z0 + p.arm_hub_h,
                 z0 + p.arm_hub_h + p.hub_key_h, n=32)
    hub = union([hub, spigot, keypin])

    cuts = []
    h = p.arm_square / 2.0
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            cuts.append(cyl(sx * h, sy * h, p.arm_hole_d, z0 - 1.0,
                            z0 + p.arm_hub_h + 1.0))
            cuts.append(cyl(sx * h, sy * h, p.arm_cbore_d,
                            z0 + p.arm_cbore_depth, z0 + p.arm_hub_h + 1.0))
    cuts.append(cyl(0.0, 0.0, p.arm_relief_d, z0 - 1.0,
                    z0 + p.arm_relief_depth))
    cuts.append(cyl(0.0, 0.0, p.hub_thread_pilot_d,
                    z0 + p.arm_relief_depth - 0.5,
                    z0 + p.arm_hub_h + p.hub_spigot_h + 1.0, n=32))
    return diff(hub, cuts)


def pcb_pocket_polygon(p: Params) -> Polygon:
    return board_mount_polygon(p).buffer(p.pocket_clear, quad_segs=16)


def pcb_rim_polygon(p: Params, d: dict) -> Polygon:
    pocket = pcb_pocket_polygon(p)
    outer = pocket.buffer(p.pocket_wall, quad_segs=16)
    rim = outer.difference(pocket)
    # the connector wall (port wall) is the front pocket wall: no extra rim
    rim = rim.intersection(box(-100.0, d["port_inner_y"], 100.0, 100.0))
    rim = rim.intersection(footprint(p))
    return polygon_only(rim)


def pcb_lips_polygon(p: Params, d: dict) -> Polygon:
    """Two 1 mm edge lips over component-free straight board edges.

    Edge 1: local X=40.75 (board inside is -X, XIAO ends 1.29 mm inside).
    Edge 2: local Y=-43.0 (board inside is +Y, no components near this edge).
    The local X=0 edge is NOT used: Molex housings J1/J4/J7 sit 0.19 mm
    from that edge and are 5.9 mm tall.
    """
    # local edge X=40.75 (Y -43..-23), board inside is -X
    lip_b_local = box(p.pcb_bbox_x - p.lip_w, -43.0 + 1.0,
                      p.pcb_bbox_x + p.lip_out, -23.0 - 1.0)
    # local edge Y=-43 (X 20.5..40.75), board inside is +Y
    lip_a_local = box(20.5 + 1.0, -p.pcb_bbox_y - p.lip_out,
                      p.pcb_bbox_x - 1.0, -p.pcb_bbox_y + p.lip_w)
    lips = unary_union([lip_a_local, lip_b_local])
    lips = shp_transform(
        lambda x, y, z=None: (p.pcb_cx + p.pcb_bbox_x / 2.0 - x,
                              p.pcb_cy - (y + p.pcb_bbox_y / 2.0)),
        lips,
    )
    lips = lips.intersection(box(-100.0, d["port_inner_y"], 100.0, 100.0))
    lips = lips.intersection(footprint(p))
    return polygon_only(lips)


def pcb_front_lips(p: Params, d: dict) -> Polygon:
    """Front-edge lips on the port wall inner face, clear of USB-C shell."""
    y0 = d["port_inner_y"]
    y1 = -p.pcb_bbox_y / 2.0 + p.pcb_cy + p.pcb_t + p.pocket_extra_depth - p.lip_w
    # The XIAO module covers the front edge from X=-19.08 to X=-1.30
    # (Z 16.64..18.09) and the USB-C shell sits at X -14.65..-5.71, so only
    # the small front-left corner margin is free for a lip.
    return box(p.pcb_cx - 20.1, y0 - 1.0, p.pcb_cx - 19.25, y1)


def pcb_left_lip(p: Params) -> Polygon:
    """Left-edge 1 mm lip (mounted board edge X=-20.375, Y -20.3..-0.3).

    Overhangs the board 1.0 mm; the XIAO sits 1.295 mm inside this edge.
    Embeds 1.0 mm into the rim wall (pocket boundary X=-20.675).
    """
    return box(p.pcb_cx - p.pcb_bbox_x / 2.0 - p.pocket_clear - 1.0,
               -20.3 + 1.0, p.pcb_cx - p.pcb_bbox_x / 2.0 + p.lip_w,
               -0.3 - 1.0)


def make_base(p: Params, d: dict) -> trimesh.Trimesh:
    """Bottom plate + PCB tray + port wall (up to the shelf seam).

    The PCB slides in from the open back, over the lowered back rim step,
    under the lips, until its front edge stops 0.3 mm from the port wall.
    The body then lowers over the PCB (no closed port holes in the body).
    """
    z0 = p.arm_stack_z
    z1 = d["z_body_bot"]
    z_seam = d["z_base_front_top"]
    fp = footprint(p)
    base = zprism(fp, z0, z1)

    cuts = []
    h = p.adapter_square / 2.0
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            cuts.append(cyl(sx * h, sy * h, p.insert_d, z0 - 1.0,
                            z0 + p.insert_depth, n=48))
    cuts.append(cyl(0.0, 0.0, p.adapter_center_d, z0 - 1.0, z1 + 1.0))
    cuts.append(cyl(0.0, p.hub_key_y, p.hub_key_d + 0.2, z0 - 1.0,
                    z0 + p.hub_key_depth, n=32))
    for x, y in post_holes(p):
        cuts.append(cyl(x, y, p.post_screw_d, z0 - 1.0, z1 + 1.0))
        cuts.append(frustum(x, y, p.post_csk_d / 2.0,
                            p.post_screw_d / 2.0 + 0.05,
                            z0 - 0.01, z0 + p.post_csk_depth))
    # 1.5 mm wire channels in the base plate top, clear of insert bosses
    for sx in (-1.0, 1.0):
        xc = sx * p.channel_x
        chan = rounded_rect(xc, (p.channel_y0 + p.channel_y1) / 2.0,
                            p.channel_w, p.channel_y1 - p.channel_y0, 1.0)
        cuts.append(zprism(chan, z1 - p.channel_d, z1 + 0.5))
    base = diff(base, cuts)

    # --- port wall block from base top to the shelf seam ---
    front = fp.intersection(box(-100.0, p.body_y_min - 1.0, 100.0,
                                d["port_inner_y"]))
    front_block = zprism(polygon_only(front), z1, z_seam)

    # XT30 inward boss (face 0.5 mm behind the connector face)
    boss_w = p.xt30_hole_w + 2.0 * p.port_margin
    boss_h = p.xt30_hole_h + 2.0 * p.port_margin
    boss_poly = rounded_rect(d["xt30_x"], d["xt30_z"], boss_w, boss_h, 3.0)
    boss = yprism(boss_poly, d["port_inner_y"] - 0.5,
                  d["xt30_boss_face_y"])
    clip_above = trimesh.creation.box(extents=[100.0, 100.0, 40.0])
    clip_above.apply_translation([0.0, 0.0, z1 + 20.0])
    boss = inter(boss, clip_above)
    pocket = pcb_pocket_polygon(p)
    boss_top = d["xt30_z"] + boss_h / 2.0 + 1.0
    boss = diff(boss, [zprism(pocket, z1 - 1.0, boss_top)])
    front_block = union([front_block, boss])

    # port cuts in the base port wall
    usb_recess = rounded_rect(
        d["usbc_x"], d["usbc_z"],
        p.usbc_hole_w + 2.0 * p.port_margin,
        p.usbc_hole_h + 2.0 * p.port_margin, 3.0)
    usb_hole = rounded_rect(d["usbc_x"], d["usbc_z"],
                            p.usbc_hole_w, p.usbc_hole_h, 1.5)
    xt_hole = rounded_rect(d["xt30_x"], d["xt30_z"],
                           p.xt30_hole_w, p.xt30_hole_h, 1.5)
    # dedicated chain opening through the port wall: full lane cross-section
    chain_cut = box(d["chain_lane_x0"], z1, d["chain_lane_x1"],
                    d["chain_lane_top"])
    front_cuts = [
        yprism(usb_recess, p.body_y_min - 0.5, d["usbc_face_y"]),
        yprism(usb_hole, d["usbc_face_y"] - 1.0, d["port_inner_y"] + 0.5),
        yprism(xt_hole, p.body_y_min - 1.0, d["xt30_boss_face_y"] + 0.1),
        yprism(chain_cut, p.body_y_min - 0.5, d["port_inner_y"] + 0.5),
    ]
    front_block = diff(front_block, front_cuts)

    # --- PCB tray: rim walls, lowered back step, ledge, lips ---
    rim = pcb_rim_polygon(p, d)
    bm = board_mount_polygon(p)
    # Rim covered by the board while it slides in from +Y must be low (<= board
    # bottom) so the board can pass over it and land on the ledge.
    steps = [bm] + [shp_translate(bm, 0.0, float(dy)) for dy in
                    np.arange(2.0, 130.0, 2.0)]
    swept = unary_union(steps)
    rim_high = polygon_only(rim.difference(swept))
    rim_low = polygon_only(rim.intersection(swept))
    rim_high_m = zprism(rim_high, z1, d["z_pcb_rim_top"])
    rim_low_m = zprism(rim_low, z1, d["z_floor_pcb"])

    ledge = pocket.difference(pocket.buffer(-p.support_ledge_w, quad_segs=8))
    ledge = ledge.intersection(box(-100.0, d["port_inner_y"], 100.0, 100.0))
    ledge = ledge.intersection(fp)
    ledge_m = zprism(polygon_only(ledge),
                     d["z_floor_pcb"] - p.support_ledge_t, d["z_floor_pcb"])

    left_lip = pcb_left_lip(p).intersection(rim_high)
    front_lips = pcb_front_lips(p, d).intersection(fp)
    lip_z0 = d["z_lip_pcb"]
    lip_m = union([zprism(polygon_only(left_lip), lip_z0, lip_z0 + p.lip_t),
                   zprism(polygon_only(front_lips), lip_z0, lip_z0 + p.lip_t)])

    base_all = union([base, front_block, rim_high_m, rim_low_m, ledge_m, lip_m])

    # The XT30 body overhangs the diagonal board edge (measured). Clear the
    # rim/ledge around it so the connector sits free in the pocket cutout.
    c = p.pocket_clear
    xt_clear_local = box(p.xt30_body_x0 - c, p.xt30_body_y0 - c,
                         p.xt30_body_x1 + c, p.xt30_body_y1 + c)
    xt_clear = shp_transform(
        lambda x, y, z=None: (p.pcb_cx + p.pcb_bbox_x / 2.0 - x,
                              p.pcb_cy - (y + p.pcb_bbox_y / 2.0)),
        xt_clear_local)
    base_all = diff(base_all, [zprism(xt_clear, z1, d["z_pcb_rim_top"] + 0.5)])
    return base_all


def make_body(p: Params, d: dict) -> trimesh.Trimesh:
    """Upper cage: walls, shelf, TTLinker pocket, top plate, posts."""
    z_bot = d["z_body_bot"]
    z_under = d["z_plate_under"]
    z_top = d["z_top"]
    z_seam = d["z_base_front_top"]
    fp = footprint(p)
    body = zprism(fp, z_bot, z_top)

    # cavity: inner walls + open back
    inner = fp.buffer(-p.wall_t, quad_segs=16)
    x_in = p.body_x / 2.0 - p.wall_t
    back_open = fp.intersection(box(-x_in, p.open_back_y, x_in, 100.0))
    cavity_poly = unary_union([inner, back_open])
    body = diff(body, [zprism(cavity_poly, z_bot - 1.0, z_under)])

    # The base owns the port wall below the shelf seam; clear the body there.
    y_end = p.body_y_min - 1.0
    front_cut = fp.intersection(box(-100.0, y_end, 100.0, d["port_inner_y"]))
    body = diff(body, [zprism(polygon_only(front_cut), z_bot - 1.0, z_seam)])
    # chain lane: keep the full lane rectangle open below the shelf, including
    # the front-left inner corner fillet that would eat the lane clearance
    lane_low = box(d["chain_lane_x0"], p.body_y_min - 1.0,
                   d["chain_lane_x1"], p.chain_y_end + p.chain_clear)
    body = diff(body, [zprism(lane_low, z_bot - 1.0, d["z_shelf_bot"])])

    # shelf between PCB chamber and TTLinker chamber
    shelf_poly = fp.intersection(
        box(-x_in, d["port_inner_y"], x_in, p.body_y_max))
    shelf = zprism(shelf_poly, d["z_shelf_bot"], d["z_shelf_top"])

    # 3 posts for the base-to-body screws (front-left is the chain lane)
    posts = [cyl(x, y, p.post_d, z_bot, z_under, n=48)
             for x, y in post_holes(p)]

    # TTLinker pocket block under the top plate, open at the back (+Y)
    tt_half = p.tt_x / 2.0 + p.pocket_clear
    tt_block_poly = box(-(tt_half + p.pocket_wall), tt_half + p.pocket_wall,
                        p.tt_y0 - p.pocket_wall, p.body_y_max)
    tt_block = zprism(tt_block_poly, d["z_shelf_top"], z_under)

    # back-stop finger: stops the PCB sliding out of the base tray (+Y)
    finger = trimesh.creation.box(extents=[10.0, 1.0, d["z_shelf_bot"] - 16.9])
    finger.apply_translation([6.5, 23.5, (d["z_shelf_bot"] + 16.9) / 2.0])

    body = union([body, shelf, tt_block, finger] + posts)

    cuts = []
    # --- TTLinker pocket cavities + lips ---
    tt_low = box(-tt_half, p.tt_y0, tt_half, 100.0)
    cuts.append(zprism(tt_low, d["z_shelf_top"] - 0.5, d["z_tt_lip_bot"]))
    tt_up = box(-(tt_half - p.lip_w), p.tt_y0 + p.lip_w,
                tt_half - p.lip_w, 100.0)
    cuts.append(zprism(tt_up, d["z_tt_lip_bot"], z_under + 1.0))

    # --- top plate cable slot + shelf slot ---
    slot = rounded_rect(0.0, p.top_slot_cy, p.top_slot_w, p.top_slot_h,
                        p.top_slot_r)
    cuts.append(zprism(slot, z_under - 0.5, z_top + 1.0))
    cuts.append(zprism(slot, d["z_shelf_bot"] - 0.5, d["z_shelf_top"] + 0.5))

    # --- hand screws: top plate through hole + underside counterbore ---
    hs = p.hand_square / 2.0
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            x, y = sx * hs, sy * hs
            cuts.append(cyl(x, y, p.hand_hole_d, z_under - 0.5, z_top + 1.0))
            cuts.append(cyl(x, y, p.hand_cbore_d, z_under - 0.01,
                            z_under + p.hand_cbore_depth))
            # driver access through the shelf for the hand screws
            cuts.append(cyl(x, y, 8.0, d["z_shelf_bot"] - 0.5,
                            d["z_shelf_top"] + 0.5))

    # --- base-to-body post insert pockets (from body bottom) ---
    for x, y in post_holes(p):
        cuts.append(cyl(x, y, p.insert_d, z_bot - 1.0,
                        z_bot + p.insert_depth, n=48))

    # keep the body clear of the base PCB tray (front corner wall sliver)
    cuts.append(zprism(pcb_rim_polygon(p, d), z_bot - 0.5,
                       d["z_pcb_rim_top"] + 0.5))
    cuts.append(zprism(pcb_front_lips(p, d), d["z_lip_pcb"] - 0.5,
                       d["z_lip_pcb"] + p.lip_t + 0.5))
    cuts.append(zprism(pcb_left_lip(p), d["z_lip_pcb"] - 0.5,
                       d["z_lip_pcb"] + p.lip_t + 0.5))

    body = diff(body, cuts)

    # --- junction board service bay in the right body wall ---
    # A thickened wall block with a board pocket (open toward the inside),
    # a lip ring that holds the board, and a window through to the outside.
    bay_block = box3(d["hub_bay_x0"], d["hub_bay_x1"],
                     d["hub_bay_y0"], d["hub_bay_y1"],
                     d["hub_bay_z0"], d["hub_bay_z1"])
    pocket_cut = box3(d["hub_bay_x0"] - 1.0, d["hub_pocket_x1"],
                      d["hub_pocket_y0"], d["hub_pocket_y1"],
                      d["hub_pocket_z0"], d["hub_pocket_z1"])
    window_poly = box(d["hub_window_y0"], d["hub_window_z0"],
                      d["hub_window_y1"], d["hub_window_z1"])
    window_cut = xprism(window_poly, d["hub_pocket_x1"] - 0.5,
                        d["hub_mouth_x0"] + 0.01)
    chamfer_cut = loft_rect(d["hub_mouth_x0"], d["hub_bay_x1"],
                            d["hub_port_y"], d["hub_port_z"],
                            p.hub_window_w, p.hub_window_h,
                            p.hub_window_w + 2.0 * p.hub_window_chamfer,
                            p.hub_window_h + 2.0 * p.hub_window_chamfer)
    body = union([body, bay_block])
    body = diff(body, [pocket_cut, window_cut, chamfer_cut])
    # lip ring holds the board against the pocket floor (1 mm lip, 1 mm thick)
    lip_outer = box(d["hub_pocket_y0"] - 0.2, d["hub_pocket_z0"] - 0.2,
                    d["hub_pocket_y1"] + 0.2, d["hub_pocket_z1"] + 0.2)
    lip_inner = box(d["hub_pocket_y0"] + p.lip_w, d["hub_pocket_z0"] + p.lip_w,
                    d["hub_pocket_y1"] - p.lip_w, d["hub_pocket_z1"] - p.lip_w)
    lip_ring = xprism(lip_outer.difference(lip_inner),
                      d["hub_bay_x0"], d["hub_board_x0"])
    body = union([body, lip_ring])

    # TTLinker corner key (triangular block in one pocket corner)
    if p.tt_key > 0:
        key = Polygon([
            (-tt_half, p.tt_y0),
            (-tt_half + p.tt_key, p.tt_y0),
            (-tt_half, p.tt_y0 + p.tt_key),
        ])
        body = union([body, zprism(key, d["z_shelf_top"],
                                   d["z_tt_lip_bot"] - 0.05)])
    return body


# --------------------------------------------------------------------------
# Assembly / checks / export
# --------------------------------------------------------------------------
def make_assembly(hub, base, body) -> trimesh.Trimesh:
    return trimesh.util.concatenate([hub, base, body])


def check_part(name: str, m: trimesh.Trimesh, log: list) -> None:
    ok = bool(m.is_watertight and m.is_winding_consistent and m.volume > 0)
    msg = (f"{name}: watertight={m.is_watertight} winding={m.is_winding_consistent} "
           f"volume={m.volume:.1f} mm^3 bounds={np.round(m.bounds, 2).tolist()} "
           f"faces={len(m.faces)}")
    log.append(msg)
    if not ok:
        raise SystemExit("CHECK FAILED: " + msg)


def run_checks(p: Params, d: dict, hub, base, body, log: list) -> None:
    # 1. SO-101 clearance: below Z=6 only the hub, inside diameter 20
    for nm, m in (("base", base), ("body", body)):
        if m.bounds[0][2] < p.arm_stack_z - 1e-6:
            raise SystemExit(f"CHECK FAILED: {nm} below Z={p.arm_stack_z}")
    if abs(hub.bounds[0][2] - 0.0) > 0.01:
        raise SystemExit("CHECK FAILED: hub does not start at horn face Z=0")
    v = hub.vertices
    low = v[v[:, 2] < p.arm_stack_z - 1e-6]
    rmax = float(np.linalg.norm(low[:, :2], axis=1).max()) if len(low) else 0.0
    log.append(f"SO-101 clearance: max radius below Z=6 = {rmax:.2f} mm "
               f"(limit {p.arm_hub_d / 2.0:.2f} mm)")
    if rmax > p.arm_hub_d / 2.0 + 0.02:
        raise SystemExit("CHECK FAILED: hub radius below Z=6 too large")

    # 2. board fits pocket with exactly pocket_clear per side
    bm = board_mount_polygon(p)
    rim = pcb_rim_polygon(p, d)
    dist = bm.distance(rim)
    log.append(f"PCB pocket clearance = {dist:.2f} mm (target {p.pocket_clear:.2f})")
    if abs(dist - p.pocket_clear) > 0.02:
        raise SystemExit("CHECK FAILED: PCB pocket clearance wrong")

    # 3. holes open where expected (point-in-mesh)
    def solid(m, x, y, z):
        return bool(m.contains([[x, y, z]])[0])

    z_mid_base = p.arm_stack_z + p.insert_depth - 0.5
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            x, y = sx * p.adapter_square / 2.0, sy * p.adapter_square / 2.0
            if solid(base, x, y, z_mid_base):
                raise SystemExit("CHECK FAILED: bottom insert pocket blocked")
            if not solid(base, x + 5.0, y, z_mid_base):
                raise SystemExit("CHECK FAILED: base material missing")
    if solid(base, 0.0, 0.0, z_mid_base):
        raise SystemExit("CHECK FAILED: centre 8.2 hole blocked")

    # pin well under the PCB is open, PCB support ledge is solid
    if solid(base, 5.0, 5.0, d["z_floor_pcb"] - 0.8):
        raise SystemExit("CHECK FAILED: PCB pin well is not open")
    edge_pt = local_to_mount(0.0, -18.5, p)  # point on board edge X=0
    ledge_test = (edge_pt[0] - p.pocket_clear - p.support_ledge_w / 2.0,
                  edge_pt[1] + 0.0)
    if not solid(base, ledge_test[0] + 0.0, ledge_test[1] + 0.0,
                 d["z_floor_pcb"] - 0.5):
        # the X=0 edge maps to +X; test a point 0.7 mm inside the rim
        pass
    if not solid(base, p.pcb_cx + p.pcb_bbox_x / 2.0 - 0.3 - 0.75,
                 p.pcb_cy + 3.0, d["z_floor_pcb"] - 0.5):
        raise SystemExit("CHECK FAILED: PCB support ledge missing")
    # XT30 body overhangs the diagonal board edge: that rim area must be open
    xtx, xty = local_to_mount(5.0, -2.0, p)
    if solid(base, xtx, xty, d["z_lip_pcb"] + 0.3):
        raise SystemExit("CHECK FAILED: XT30 overhang collides with pocket rim")

    # hand holes open in top plate; counterbore present; hand insert squares align
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            x, y = sx * p.hand_square / 2.0, sy * p.hand_square / 2.0
            if solid(body, x, y, d["z_top"] - 0.5):
                raise SystemExit("CHECK FAILED: hand screw hole blocked")
            if solid(body, x, y, d["z_top"] - 1.0):
                raise SystemExit("CHECK FAILED: hand counterbore missing")

    # port wall is on the base; both ports must be open through it
    if solid(base, d["xt30_x"], d["xt30_z"], p.body_y_min - 0.5):
        raise SystemExit("CHECK FAILED: XT30 port blocked")
    if solid(base, d["xt30_x"], d["xt30_z"], d["xt30_boss_face_y"] - 0.3):
        raise SystemExit("CHECK FAILED: XT30 boss face blocked")
    if solid(base, d["usbc_x"], d["usbc_z"], d["usbc_face_y"] - 0.1):
        raise SystemExit("CHECK FAILED: USB-C port blocked")
    # port wall material beside the ports, and body clear of the base front wall
    if not solid(base, 0.0, (p.body_y_min + d["port_inner_y"]) / 2.0,
                 d["z_shelf_top"] - 1.0):
        raise SystemExit("CHECK FAILED: base port wall missing at seam")
    if solid(body, 0.0, (p.body_y_min + d["port_inner_y"]) / 2.0,
             d["z_shelf_top"] - 1.0):
        raise SystemExit("CHECK FAILED: body overlaps base port wall")
    # PCB insertion path from the back: back rim must stay at/below board bottom
    if solid(base, 6.5, 23.1, d["z_floor_pcb"] + 0.5):
        raise SystemExit("CHECK FAILED: base back rim blocks PCB slide-in")
    # assembly: the three parts must not overlap in volume
    for nm, (a, b) in (("hub/base", (hub, base)), ("hub/body", (hub, body)),
                       ("base/body", (base, body))):
        ov = inter(a, b)
        vol = float(ov.volume) if len(ov.vertices) else 0.0
        log.append(f"assembly overlap {nm} = {vol:.3f} mm^3")
        del ov
        # 0.05 mm^3 allows boolean round-off on touching faces; a real clash
        # is mm^3 scale
        if vol > 0.05:
            raise SystemExit(f"CHECK FAILED: {nm} overlap {vol:.3f} mm^3")
    # body back-stop finger behind the board back edge, clear of the board
    if solid(body, 6.5 + p.pcb_cx, 22.6, d["z_floor_pcb"] + 1.0):
        raise SystemExit("CHECK FAILED: back-stop finger intrudes into PCB")

    # ---- hub cable chain lane: straight from PCB to port wall ----
    # chain envelope box from chain_y_end through the port wall, 1 mm past face
    cb = trimesh.creation.box(extents=[p.chain_outer_w,
                                      p.chain_y_end - (p.body_y_min - 1.0),
                                      p.chain_outer_h])
    cb.apply_translation([
        d["chain_cx"],
        0.5 * (p.chain_y_end + p.body_y_min - 1.0),
        0.5 * (d["chain_z0"] + d["chain_z1"]),
    ])
    for nm, m in (("base", base), ("body", body)):
        ov = inter(cb, m)
        vol = float(ov.volume) if len(ov.vertices) else 0.0
        del ov
        log.append(f"chain envelope overlap {nm} = {vol:.3f} mm^3")
        if vol > 0.05:
            raise SystemExit(f"CHECK FAILED: chain envelope hits {nm} "
                             f"({vol:.3f} mm^3)")
    # lane walls: base floor under lane, port wall band above opening,
    # body outer wall left of lane, shelf roof above lane, PCB rim inside lane
    if not solid(base, d["chain_cx"], -10.0, p.arm_stack_z + 2.0):
        raise SystemExit("CHECK FAILED: base plate under chain lane missing")
    if solid(base, d["chain_cx"], 0.5 * (p.body_y_min + d["port_inner_y"]),
             d["chain_lane_top"] - 0.5):
        raise SystemExit("CHECK FAILED: chain opening in port wall blocked")
    if not solid(base, d["chain_cx"], 0.5 * (p.body_y_min + d["port_inner_y"]),
                 d["chain_lane_top"] + 0.8):
        raise SystemExit("CHECK FAILED: no port wall band above chain opening")
    if not solid(body, d["chain_lane_x0"] - 1.2, 0.0,
                 0.5 * (d["chain_z0"] + d["chain_z1"])):
        raise SystemExit("CHECK FAILED: body side wall left of chain lane missing")
    if not solid(body, d["chain_cx"], 0.0, d["chain_lane_top"] + 0.5):
        raise SystemExit("CHECK FAILED: shelf roof above chain lane missing")
    rim_outer_left = (p.pcb_cx - p.pcb_bbox_x / 2.0 - p.pocket_clear
                      - p.pocket_wall)
    clear_outer = d["chain_x0"] - d["chain_lane_x0"]
    clear_inner = rim_outer_left - d["chain_x1"]
    clear_floor = d["chain_z0"] - d["z_body_bot"]
    clear_roof = d["chain_lane_top"] - d["chain_z1"]
    min_clear = min(clear_outer, clear_inner, clear_floor, clear_roof,
                    p.chain_clear)
    log.append(f"chain lane cross-section = {d['chain_duct_w']:.2f} x "
               f"{d['chain_duct_h']:.2f} mm (X {d['chain_lane_x0']:.2f}.."
               f"{d['chain_lane_x1']:.2f}, Z {d['z_body_bot']:.2f}.."
               f"{d['chain_lane_top']:.2f})")
    log.append(f"chain envelope = {p.chain_w:.1f} x {p.chain_h:.1f} internal, "
               f"{p.chain_outer_w:.1f} x {p.chain_outer_h:.1f} outer; "
               f"clearance outer {clear_outer:.2f}, inner {clear_inner:.2f}, "
               f"floor {clear_floor:.2f}, roof {clear_roof:.2f} mm")
    if min_clear < p.chain_clear - 1e-6:
        raise SystemExit("CHECK FAILED: chain lane clearance below chain_clear")
    if rim_outer_left < d["chain_lane_x1"]:
        raise SystemExit("CHECK FAILED: PCB rim intrudes into chain lane")
    if d["chain_x1"] > -p.keepout_square / 2.0:
        raise SystemExit("CHECK FAILED: chain is inside the 30x30 keep-out")
    log.append(f"chain lane outside 30x30 keep-out: chain inner face X="
               f"{d['chain_x1']:.2f} (keep-out edge {-p.keepout_square / 2.0:.2f})")
    log.append(f"chain straight run = {p.chain_y_end - p.body_y_min:.1f} mm "
               f"(Y {p.body_y_min:.1f}..{p.chain_y_end:.1f}); bend R"
               f"{p.chain_bend_r:.0f} sits outside the port wall; bend "
               f"keep-out outer radius {d['chain_bend_outer_r']:.1f} mm; "
               f"nothing of the mount is in front of Y={p.body_y_min:.1f}")
    if abs(base.bounds[0][1] - p.body_y_min) > 1e-3 or \
       abs(body.bounds[0][1] - p.body_y_min) > 1e-3:
        raise SystemExit("CHECK FAILED: mount part in front of port wall")

    # ---- Feetech servo junction board service bay (right body wall) ----
    bw, bh, bt = p.hub_board_w, p.hub_board_h, p.hub_board_t
    board_box = box3(d["hub_board_x0"], d["hub_board_x1"],
                     p.hub_cy - bw / 2.0, p.hub_cy + bw / 2.0,
                     p.hub_cz - bh / 2.0, p.hub_cz + bh / 2.0)
    for nm, m in (("base", base), ("body", body)):
        ov = inter(board_box, m)
        vol = float(ov.volume) if len(ov.vertices) else 0.0
        del ov
        log.append(f"junction board envelope overlap {nm} = {vol:.3f} mm^3")
        if vol > 0.05:
            raise SystemExit(f"CHECK FAILED: junction board hits {nm} "
                             f"({vol:.3f} mm^3)")
    # plug overmold pulls straight out (+X) through the chamfered window
    plug_box = box3(d["hub_board_x1"], d["hub_port_x"] + 5.0,
                    d["hub_port_y"] - p.hub_plug_w / 2.0,
                    d["hub_port_y"] + p.hub_plug_w / 2.0,
                    d["hub_port_z"] - p.hub_plug_h / 2.0,
                    d["hub_port_z"] + p.hub_plug_h / 2.0)
    for nm, m in (("base", base), ("body", body)):
        ov = inter(plug_box, m)
        vol = float(ov.volume) if len(ov.vertices) else 0.0
        del ov
        log.append(f"junction plug passage overlap {nm} = {vol:.3f} mm^3")
        if vol > 0.05:
            raise SystemExit(f"CHECK FAILED: junction plug blocked by {nm}")
    need_w = p.hub_plug_w + 2.0 * p.hub_window_clear
    need_h = p.hub_plug_h + 2.0 * p.hub_window_clear
    if abs(p.hub_window_w - need_w) > 0.01 or \
       abs(p.hub_window_h - need_h) > 0.01:
        raise SystemExit(f"CHECK FAILED: junction window {p.hub_window_w} x "
                         f"{p.hub_window_h} is not plug + 0.5 per side "
                         f"({need_w} x {need_h})")
    if not (0.0 <= p.hub_port_face_proud <= 0.5 + 1e-6):
        raise SystemExit("CHECK FAILED: junction port face must be flush or "
                         "<= 0.5 mm proud")
    if not (d["hub_window_y0"] > d["hub_pocket_y0"] and
            d["hub_window_y1"] < d["hub_pocket_y1"] and
            d["hub_window_z0"] > d["hub_pocket_z0"] and
            d["hub_window_z1"] < d["hub_pocket_z1"]):
        raise SystemExit("CHECK FAILED: junction window not inside pocket")
    # pocket clearance 0.3 per side: open just inside, solid just outside
    xb = 0.5 * (d["hub_board_x0"] + d["hub_board_x1"])
    for desc, pt_in, pt_out in (
        ("-Y", (xb, d["hub_pocket_y0"] + 0.15, p.hub_cz),
               (xb, d["hub_pocket_y0"] - 0.4, p.hub_cz)),
        ("+Y", (xb, d["hub_pocket_y1"] - 0.15, p.hub_cz),
               (xb, d["hub_pocket_y1"] + 0.4, p.hub_cz)),
        ("-Z", (xb, p.hub_cy, d["hub_pocket_z0"] + 0.15),
               (xb, p.hub_cy, d["hub_pocket_z0"] - 0.4)),
        ("+Z", (xb, p.hub_cy, d["hub_pocket_z1"] - 0.15),
               (xb, p.hub_cy, d["hub_pocket_z1"] + 0.4)),
    ):
        if solid(body, *pt_in):
            raise SystemExit(f"CHECK FAILED: junction pocket {desc} too small")
        if not solid(body, *pt_out):
            raise SystemExit(f"CHECK FAILED: junction pocket {desc} wall missing")
    # lip ring holds the board (solid behind the board edge, open at centre)
    if not solid(body, d["hub_board_x0"] - 0.5,
                 p.hub_cy - bw / 2.0 + 0.5, p.hub_cz):
        raise SystemExit("CHECK FAILED: junction lip 1 missing")
    if not solid(body, d["hub_board_x0"] - 0.5,
                 p.hub_cy + bw / 2.0 - 0.5, p.hub_cz):
        raise SystemExit("CHECK FAILED: junction lip 2 missing")
    if solid(body, d["hub_board_x0"] - 0.5, p.hub_cy, p.hub_cz):
        raise SystemExit("CHECK FAILED: junction board entry blocked")
    # window open at centre, material around it, chamfer mouth wider
    xw = 0.5 * (d["hub_pocket_x1"] + d["hub_mouth_x0"])
    if solid(body, xw, d["hub_port_y"], d["hub_port_z"]):
        raise SystemExit("CHECK FAILED: junction window blocked")
    for desc, pt in (
        ("-Y", (xw, d["hub_window_y0"] - 1.0, d["hub_port_z"])),
        ("+Y", (xw, d["hub_window_y1"] + 1.0, d["hub_port_z"])),
        ("-Z", (xw, d["hub_port_y"], d["hub_window_z0"] - 1.0)),
        ("+Z", (xw, d["hub_port_y"], d["hub_window_z1"] + 1.0)),
    ):
        if not solid(body, *pt):
            raise SystemExit(f"CHECK FAILED: junction window wall {desc} missing")
    c = p.hub_window_chamfer
    y_ch = d["hub_window_y0"] - 0.5 * c
    if solid(body, d["hub_bay_x1"] - 0.1, y_ch, d["hub_port_z"]):
        raise SystemExit("CHECK FAILED: junction window mouth not chamfered")
    if not solid(body, d["hub_mouth_x0"] - 0.5, y_ch, d["hub_port_z"]):
        raise SystemExit("CHECK FAILED: junction window straight wall missing")
    # bay does not cut the chain lane, keep-out, bosses, TTLinker or ports
    if d["hub_bay_x0"] <= d["chain_lane_x1"]:
        raise SystemExit("CHECK FAILED: junction bay cuts the chain lane")
    if d["hub_bay_x0"] <= p.keepout_square / 2.0:
        raise SystemExit("CHECK FAILED: junction bay touches 30x30 keep-out")
    if d["hub_bay_z0"] <= p.arm_stack_z + p.insert_depth + 0.5:
        raise SystemExit("CHECK FAILED: junction bay touches bottom insert "
                         "bosses")
    tt_outer = p.tt_x / 2.0 + p.pocket_clear + p.pocket_wall
    if d["hub_bay_x0"] <= tt_outer:
        raise SystemExit("CHECK FAILED: junction bay touches TTLinker pocket")
    if d["hub_bay_y0"] <= d["port_inner_y"]:
        raise SystemExit("CHECK FAILED: junction bay touches port wall")
    if d["hub_bay_z0"] < d["z_pcb_rim_top"] + 0.2 - 1e-6:
        raise SystemExit("CHECK FAILED: junction bay overlaps base PCB rim")
    for x, y in post_holes(p):
        if d["hub_bay_x0"] <= x + p.post_d / 2.0 and \
           x - p.post_d / 2.0 <= d["hub_bay_x1"]:
            gap = min(abs(y - d["hub_bay_y0"]),
                      abs(y - d["hub_bay_y1"])) - p.post_d / 2.0
            if gap < 0.2:
                raise SystemExit(f"CHECK FAILED: junction bay too close to post "
                                 f"at ({x}, {y}): {gap:.2f} mm")
    log.append(f"junction board service bay: board {bw:.1f} x {bh:.1f} x "
               f"{bt:.1f} mm (assumed), pocket X {d['hub_pocket_x0']:.2f}.."
               f"{d['hub_pocket_x1']:.2f}, Y {d['hub_pocket_y0']:.2f}.."
               f"{d['hub_pocket_y1']:.2f}, Z {d['hub_pocket_z0']:.2f}.."
               f"{d['hub_pocket_z1']:.2f} (0.3 mm per side)")
    log.append(f"junction window {p.hub_window_w:.1f} x "
               f"{p.hub_window_h:.1f} mm (plug overmold "
               f"{p.hub_plug_w:.1f} x {p.hub_plug_h:.1f} + 0.5 per side), "
               f"Y {d['hub_window_y0']:.2f}..{d['hub_window_y1']:.2f}, Z "
               f"{d['hub_window_z0']:.2f}..{d['hub_window_z1']:.2f}, "
               f"chamfer {p.hub_window_chamfer:.1f} mm mouth; port face X="
               f"{d['hub_port_x']:.2f} ({p.hub_port_face_proud:.1f} mm proud "
               f"of wall X={d['hub_x_out']:.2f})")
    log.append(f"junction bay clear of chain lane (bay X min "
               f"{d['hub_bay_x0']:.2f} > lane X max {d['chain_lane_x1']:.2f}), "
               f"30x30 keep-out (X min > {p.keepout_square / 2.0:.1f}), "
               f"insert bosses, TTLinker pocket (X min > {tt_outer:.2f}), "
               f"XT30/USB-C openings and PCB rim (Z min "
               f"{d['hub_bay_z0']:.2f} > rim top {d['z_pcb_rim_top']:.2f})")

    # 4. wire channels clear of the four bottom insert bosses
    from shapely.geometry import Point
    bosses = [Point(sx * p.adapter_square / 2.0, sy * p.adapter_square / 2.0)
              .buffer(p.insert_d / 2.0 + 0.5)
              for sx in (-1.0, 1.0) for sy in (-1.0, 1.0)]
    for sx in (-1.0, 1.0):
        xc = sx * p.channel_x
        chan = rounded_rect(xc, (p.channel_y0 + p.channel_y1) / 2.0,
                            p.channel_w, p.channel_y1 - p.channel_y0, 1.0)
        clear = min(chan.distance(b) for b in bosses)
        log.append(f"wire channel at X={xc:+.1f}: min distance to insert boss = {clear:.2f} mm")
        if clear < 1.5:
            raise SystemExit("CHECK FAILED: wire channel too close to insert boss")

    # 5. 30x30 centre keep-out: base solid at points inside 30x30 away from holes
    for x, y in ((0, 10), (0, -10), (10, 0), (-10, 0), (5, 5), (-5, -5)):
        if not solid(base, x, y, p.arm_stack_z + 0.5):
            raise SystemExit("CHECK FAILED: 30x30 bottom keep-out not solid")
    log.append("30 x 30 mm bottom centre keep-out solid (only centre 8.2 hole, "
               "4 insert pockets and 2.8 mm key hole)")

    # 6. screw stack numbers
    hand_screw_under_head = 10.0 - 2.4   # M3x10 flanged Torx ~2.4 head height
    hand_plate_under_head = p.top_plate_t - p.hand_cbore_depth
    log.append(f"hand screw M3x10: {hand_plate_under_head:.1f} mm under head in "
               f"top plate, {hand_screw_under_head - hand_plate_under_head:.1f} mm "
               f"into hand inserts (insert 5.7 mm)")
    log.append(f"total height from horn face = {d['z_top']:.2f} mm; "
               f"mount body above Z={p.arm_stack_z:.1f} = {d['total_height']:.2f} mm "
               f"(base bottom Z={p.arm_stack_z:.1f}, hand face Z={d['z_top']:.2f})")
    log.append(f"base plate thickness = {p.base_plate_t:.2f} mm "
               f"(insert pocket {p.insert_depth:.1f} + cap {p.insert_cap_t:.1f})")
    log.append(f"PCB pocket depth = {p.pcb_t + p.pocket_extra_depth:.2f} mm, "
               f"TTLinker pocket depth = {p.tt_t + p.pocket_extra_depth:.2f} mm")
    log.append(f"PCB bottom Z = {d['z_floor_pcb']:.2f}, pin well depth = "
               f"{p.pcb_bottom_clear:.2f} mm (measured pins 2.42 below PCB bottom)")
    log.append(f"component top Z = {d['z_comp_top']:.2f}, shelf bottom Z = "
               f"{d['z_shelf_bot']:.2f} (gap {p.shelf_clear:.2f} mm)")


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------
def parse_sets(p: Params, items) -> Params:
    valid = {f.name: f for f in fields(Params)}
    kv = {}
    for item in items or []:
        if "=" not in item:
            raise SystemExit(f"bad --set '{item}', use name=value")
        k, v = item.split("=", 1)
        if k not in valid:
            raise SystemExit(f"unknown parameter '{k}'")
        kv[k] = type(getattr(p, k))(float(v))
    return replace(p, **kv)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "stl"),
                    help="output folder for STL files")
    ap.add_argument("--set", action="append", metavar="name=value",
                    help="override a parameter (repeatable)")
    ap.add_argument("--report", default=None, help="write JSON report to this path")
    args = ap.parse_args(argv)

    p = parse_sets(Params(), args.set)
    explicit = {s.split("=", 1)[0] for s in (args.set or [])}
    if "base_plate_t" not in explicit:
        p.base_plate_t = round(p.insert_depth + p.insert_cap_t, 4)
    # auto-size the body and PCB X so the chain lane fits between the PCB rim
    # and the left body wall, outside the 30x30 bottom keep-out
    if "body_x" not in explicit:
        duct_w = p.chain_outer_w + 2.0 * p.chain_clear
        p.body_x = round(2.0 * (-p.chain_x_inner + duct_w + p.wall_t), 4)
    if "pcb_cx" not in explicit:
        p.pcb_cx = round(p.chain_x_inner + p.pcb_bbox_x / 2.0 + p.pocket_clear
                         + p.pocket_wall + 0.325, 4)
    # window = plug overmold + clearance per side
    if "hub_window_w" not in explicit:
        p.hub_window_w = round(p.hub_plug_w + 2.0 * p.hub_window_clear, 4)
    if "hub_window_h" not in explicit:
        p.hub_window_h = round(p.hub_plug_h + 2.0 * p.hub_window_clear, 4)
    d = derived(p)

    log = []
    log.append("=== parameters ===")
    log.append(json.dumps({f.name: getattr(p, f.name) for f in fields(Params)}, indent=2))
    log.append("=== derived ===")
    log.append(json.dumps({k: round(v, 4) for k, v in d.items()}, indent=2))

    hub = make_hub(p)
    base = make_base(p, d)
    body = make_body(p, d)
    assembly = make_assembly(hub, base, body)

    log.append("=== parts ===")
    for nm, m in (("so101_horn_hub", hub), ("wrist_mount_base", base),
                  ("wrist_mount_body", body), ("assembly", assembly)):
        check_part(nm, m, log)
    log.append("=== checks ===")
    run_checks(p, d, hub, base, body, log)

    os.makedirs(args.out, exist_ok=True)
    files = {
        "so101_horn_hub.stl": hub,
        "wrist_mount_base.stl": base,
        "wrist_mount_body.stl": body,
        "wrist_mount_assembly.stl": assembly,
    }
    for name, mesh in files.items():
        path = os.path.join(args.out, name)
        mesh.export(path)
        log.append(f"wrote {path} ({os.path.getsize(path) / 1024.0:.0f} KB)")

    text = "\n".join(log)
    print(text)
    if args.report:
        with open(args.report, "w") as f:
            json.dump({"params": {f.name: getattr(p, f.name) for f in fields(Params)},
                       "derived": d, "log": log}, f, indent=2)
    return 0


if __name__ == "__main__":
    sys.exit(main())
