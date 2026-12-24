#!/usr/bin/env python3
"""Re-measure the reference geometry used by wrist_mount.py.

Reads the repo files and, when available, the official SO-ARM100 STL/STEP
files. Run from the repository root:

    python3 hardware/wrist_mount/measure_reference.py --so101-dir /path/to/so101

Requires: trimesh, numpy, shapely, scipy, cascadio (pip install cascadio).
The script prints a text report and can write measurements.json.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import struct
import sys

import numpy as np
import trimesh
from shapely.geometry import Polygon, box
from shapely.ops import transform as shp_transform

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def glb_json(path):
    with open(path, "rb") as f:
        f.read(12)
        n, _ = struct.unpack("<II", f.read(8))
        return json.loads(f.read(n))


def step_to_glb(step_path, glb_path):
    if os.path.exists(glb_path) and os.path.getmtime(glb_path) >= os.path.getmtime(step_path):
        return glb_path
    import cascadio
    cascadio.step_to_glb(step_path, glb_path, tol_linear=0.05, include_brep=False)
    return glb_path


def scene_nodes(glb_path, scale=1000.0):
    s = trimesh.load(glb_path, force="scene")
    out = {}
    for node in s.graph.nodes_geometry:
        T, gname = s.graph[node]
        g = s.geometry[gname]
        b = trimesh.transform_points(g.bounds, T) * scale
        out[node] = {"min": b[0].tolist(), "max": b[1].tolist(),
                     "size": (b[1] - b[0]).tolist()}
    return out


def fit_circle(pts):
    c = pts.mean(0)
    r = np.linalg.norm(pts - c, axis=1)
    return float(c[0]), float(c[1]), float(2 * r.mean()), float(r.std())


def kicad_edge_cuts(pcb_file):
    txt = open(pcb_file).read()
    segs = []
    for m in re.finditer(r"\(gr_(line|arc)\b", txt):
        s = m.start()
        depth = 0
        i = s
        while i < len(txt):
            if txt[i] == "(":
                depth += 1
            elif txt[i] == ")":
                depth -= 1
                if depth == 0:
                    break
            i += 1
        blk = " ".join(txt[s:i + 1].split())
        if "Edge.Cuts" not in blk:
            continue
        pts = []
        for key in ("start", "mid", "end"):
            mm = re.search(r"\(" + key + r" ([-\d.]+) ([-\d.]+)\)", blk)
            if mm:
                pts.append((float(mm.group(1)), float(mm.group(2))))
        segs.append((m.group(1), pts))
    return segs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--so101-dir", default="/tmp/so101_ref",
                    help="folder with Wrist_Roll_Follower_SO101.stl / Pitch")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    rep = {}
    print("== Hand palm base STL (ros2/.../meshes/right_base_link.STL) ==")
    base_path = os.path.join(ROOT, "ros2/src/aero_hand_open_description/meshes/right_base_link.STL")
    base = trimesh.load(base_path)
    base.apply_scale(1000.0)
    rep["palm_base_bounds_mm"] = base.bounds.tolist()
    print("bounds mm:", np.round(base.bounds, 2).tolist())
    sec = base.section(plane_origin=[0, 0, 1.0], plane_normal=[0, 0, 1])
    holes = []
    for ent in sec.entities:
        pts = sec.vertices[ent.points][:, :2]
        cx, cy, dia, std = fit_circle(pts)
        if 4.0 < dia < 5.2:
            holes.append([round(cx, 2), round(cy, 2), round(dia, 2)])
    rep["palm_base_insert_holes_mm"] = holes
    print("insert holes at Z=1.0 (x, y, dia):", holes)
    print("centre opening (Z=0.15):", end=" ")
    sec = base.section(plane_origin=[0, 0, 0.15], plane_normal=[0, 0, 1])
    for ent in sec.entities:
        pts = sec.vertices[ent.points]
        n = len(pts)
        if n == 52:
            print("dia", round(np.linalg.norm(pts[:, :2] - pts[:, :2].mean(0), axis=1).mean() * 2, 2), "mm")
    print("bottom oval bounds (Z=0.15):", end=" ")
    for ent in sec.entities:
        pts = sec.vertices[ent.points]
        if len(pts) > 100:
            print(np.round(pts[:, :2].min(0), 2).tolist(), np.round(pts[:, :2].max(0), 2).tolist())

    # ------------------------------------------------------------ hand STEP
    hand_step = os.path.join(ROOT, "hardware/CAD/Aero_Hand_Open_Right.stp")
    pcb_step = os.path.join(ROOT, "hardware/PCB/Aero_hand_open_right/Aero-Hand-Open-Right.step")
    xiao_step = os.path.join(ROOT, "hardware/PCB/Components/ESP32s3/XIAO ESP32S3 3D.stp")
    tmp = "/tmp/wrist_mount_measure"
    os.makedirs(tmp, exist_ok=True)
    print("\n== Hand PCB + components STEP (Aero-Hand-Open-Right.step) ==")
    pcb_glb = step_to_glb(pcb_step, os.path.join(tmp, "pcb.glb"))
    nodes = scene_nodes(pcb_glb)
    pcb_mesh_path = os.path.join(tmp, "pcb_board.glb")
    # board + components from the converted GLB
    import cascadio  # noqa: F401
    s = trimesh.load(pcb_glb, force="scene")
    T, gname = [(s.graph[n][0], s.graph[n][1]) for n in s.graph.nodes_geometry
                if n.startswith("=>")][0]
    board = s.geometry[gname].copy()
    board.apply_transform(T)
    board.apply_scale(1000.0)
    print("board bounds mm:", np.round(board.bounds, 2).tolist(), "thickness Z =",
          round(board.bounds[1][2] - board.bounds[0][2], 3))
    rep["pcb_bounds_mm"] = board.bounds.tolist()
    # component heights
    comps = {}
    for node in s.graph.nodes_geometry:
        Tn, gn = s.graph[node]
        if node.startswith("=>"):
            continue
        g = s.geometry[gn].copy()
        g.apply_transform(Tn)
        g.apply_scale(1000.0)
        ref = node.split("_")[0]
        if ref not in comps:
            comps[ref] = [np.inf, -np.inf, np.inf, -np.inf, np.inf, -np.inf]
        b = g.bounds
        comps[ref][0] = min(comps[ref][0], b[0][0]); comps[ref][1] = max(comps[ref][1], b[1][0])
        comps[ref][2] = min(comps[ref][2], b[0][1]); comps[ref][3] = max(comps[ref][3], b[1][1])
        comps[ref][4] = min(comps[ref][4], b[0][2]); comps[ref][5] = max(comps[ref][5], b[1][2])
    top = sorted(comps.items(), key=lambda kv: -kv[1][5])[:5]
    print("tallest components (ref, minX..maxX, minY..maxY, minZ..maxZ):")
    for ref, c in top:
        print(f"  {ref:4s} X {c[0]:.2f}..{c[1]:.2f}  Y {c[2]:.2f}..{c[3]:.2f}  Z {c[4]:.2f}..{c[5]:.2f}")
    rep["tallest_components"] = {k: [round(v, 3) for v in c] for k, c in top}
    for ref in ("J8", "U3"):
        c = comps[ref]
        print(f"{ref}: X {c[0]:.2f}..{c[1]:.2f}  Y {c[2]:.2f}..{c[3]:.2f}  Z {c[4]:.2f}..{c[5]:.2f}")
        rep[ref + "_bounds_mm"] = [round(v, 3) for v in c]

    print("\n== KiCad PCB outline (Edge.Cuts) ==")
    pcb_file = os.path.join(ROOT, "hardware/PCB/Aero_hand_open_right/Aero-Hand-Open-Right.kicad_pcb")
    segs = kicad_edge_cuts(pcb_file)
    # map KiCad mm -> STEP frame
    all_pts = [pt for _, pts in segs for pt in pts]
    x0, x1 = min(pt[0] for pt in all_pts), max(pt[0] for pt in all_pts)
    y0, y1 = min(pt[1] for pt in all_pts), max(pt[1] for pt in all_pts)
    print(f"Edge.Cuts bbox: {x1 - x0:.2f} x {y1 - y0:.2f} mm, segments {len(segs)}")
    rep["edge_cuts_bbox_mm"] = [round(x1 - x0, 3), round(y1 - y0, 3)]
    m = re.search(r"\(thickness ([-\d.]+)\)", open(pcb_file).read())
    print("KiCad board thickness:", m.group(1) if m else "?")
    if m:
        rep["kicad_thickness_mm"] = float(m.group(1))
    # polygonize Edge.Cuts in the STEP frame: x = Xk - x0, y = 38.5 - Yk
    from shapely.geometry import LineString
    from shapely.ops import unary_union, polygonize
    x0k = min(pt[0] for _, pts in segs for pt in pts)
    lines = []
    for _, pts in segs:
        q = [(x - x0k, 38.5 - y) for x, y in pts]
        if len(q) == 2:
            lines.append(LineString(q))
        elif len(q) > 2:
            # arc approximated by its chord list
            lines.append(LineString(q))
    polys = list(polygonize(unary_union(lines)))
    if polys:
        poly = max(polys, key=lambda g: g.area)
        print("KiCad outline area (STEP frame): %.2f mm^2, verts %d, bounds %s"
              % (poly.area, len(poly.exterior.coords), tuple(round(v, 2) for v in poly.bounds)))
        rep["pcb_outline_area_mm2"] = round(float(poly.area), 3)
        rep["pcb_outline_verts_step_frame"] = [
            [round(x, 3), round(y, 3)] for x, y in poly.exterior.coords]

    print("\n== XIAO ESP32-S3 STEP ==")
    xiao_glb = step_to_glb(xiao_step, os.path.join(tmp, "xiao.glb"))
    sx = trimesh.load(xiao_glb, force="scene")
    for node in sx.graph.nodes_geometry:
        Tn, gn = sx.graph[node]
        g = sx.geometry[gn]
        b = trimesh.transform_points(g.bounds, Tn) * 1000.0
        print(f"  {gn[:28]:28s} size {np.round(b[1] - b[0], 2)} mm  Z {b[0][2]:.2f}..{b[1][2]:.2f}")
    print("(In the hand PCB assembly the XIAO is U3: board 17.78 x 20.96 x 1.45 mm,")
    print(" shield can 12.6 x 18.84 x 4.2 mm, USB-C shell 8.94 mm wide, Z 2.09..5.29,")
    print(" face at local Y=+1.08.)")

    print("\n== Official mount adapters ==")
    ad_dir = os.path.join(ROOT, "hardware/CAD/mount_adapters")
    for name in ("piper_arm_adapter.stp", "G1_Open_Unitree_Converter.stp"):
        glb = step_to_glb(os.path.join(ad_dir, name), os.path.join(tmp, name + ".glb"))
        sa = trimesh.load(glb, force="scene")
        mm = sa.to_geometry() if hasattr(sa, "to_geometry") else sa.dump(concatenate=True)
        mm.apply_scale(1000.0)
        print(name, "bounds", np.round(mm.bounds, 2).tolist())
    for name in ("threaded_mount_adapter.stl", "135degrees_adapter.stl"):
        mm = trimesh.load(os.path.join(ad_dir, name))
        print(name, "bounds", np.round(mm.bounds, 2).tolist())

    print("\n== SO-101 published files ==")
    fo = os.path.join(args.so101_dir, "Wrist_Roll_Follower_SO101.stl")
    if os.path.exists(fo):
        f = trimesh.load(fo)
        print("Wrist_Roll_Follower_SO101.stl bounds:", np.round(f.bounds, 2).tolist())
        # horn screw holes: slice above the horn face (z ~ 2.0 in STL frame)
        sec = f.section(plane_origin=[0, 0, 2.0], plane_normal=[0, 0, 1])
        holes = []
        for ent in sec.entities:
            pts = sec.vertices[ent.points][:, :2]
            cx, cy, dia, std = fit_circle(pts)
            if 2.5 < dia < 4.0 and std < 0.4:
                holes.append([round(cx, 2), round(cy, 2), round(dia, 2)])
        print("horn screw holes at Z=2.0 (x, y, dia):", holes)
        rep["so101_horn_holes_mm"] = holes
        if len(holes) == 4:
            xs = sorted(h[0] for h in holes)
            ys = sorted(h[1] for h in holes)
            print(f"horn screw square: {xs[2] - xs[1]:.2f} x {ys[2] - ys[1]:.2f} mm")
            rep["so101_horn_square_mm"] = [round(xs[2] - xs[1], 2), round(ys[2] - ys[1], 2)]
            cb = []
            sec5 = f.section(plane_origin=[0, 0, 5.0], plane_normal=[0, 0, 1])
            for ent in sec5.entities:
                pts = sec5.vertices[ent.points][:, :2]
                cx, cy, dia, std = fit_circle(pts)
                if 4.5 < dia < 6.5 and std < 0.6:
                    cb.append([round(cx, 2), round(cy, 2), round(dia, 2)])
            print("horn counterbores at Z=5.0 (x, y, dia):", cb)
            rep["so101_horn_counterbores_mm"] = cb
        sec = f.section(plane_origin=[0, 0, 5.0], plane_normal=[0, 0, 1])
        for ent in sec.entities:
            pts = sec.vertices[ent.points][:, :2]
            cx, cy, dia, std = fit_circle(pts)
            if 4.0 < dia < 7.0 and std < 0.3:
                print(f"counterbore at Z=5.0: dia {dia:.2f} at ({cx:.2f},{cy:.2f})")
        rep["so101_follower_bounds_mm"] = f.bounds.tolist()
    else:
        print("missing", fo)
    for nm in ("Wrist_Roll_Pitch_SO101.stl", "Wrist_Roll_Pitch_SO101.step"):
        fp = os.path.join(args.so101_dir, nm)
        print(nm, "present" if os.path.exists(fp) else "missing")
    print("\nSO-101 clearance note (lobole spec, measured from SO-101 assembly):")
    print("  wrist bracket reaches up to 4.73 mm past the horn face at r=12..25 mm,")
    print("  1.30 mm out to r=40 mm, nothing inside r=10; roll joint turns +-160 deg.")
    print("  -> only a hub no wider than dia 20 mm below Z=6; everything else from Z=6.")

    print("\n== Hand STEP wrist parts ==")
    hand_glb_path = os.path.join(tmp, "hand.glb")
    if not os.path.exists(hand_glb_path):
        step_to_glb(hand_step, hand_glb_path)
    hn = scene_nodes(hand_glb_path)
    for k in sorted(hn):
        mn, mx = np.array(hn[k]["min"]), np.array(hn[k]["max"])
        if mn[2] < -90:
            print(f"  {k:24s} min {np.round(mn, 1)} max {np.round(mx, 1)}")
    print("  PCB (Aero_Hand_Open_Right_14) sits at Z -99.3..-98.3, i.e. 1 mm thick;")
    print("  wrist mounting plane = bottom of part 12 sleeves at Z=-106;")
    print("  sleeves are 5.7 mm tall at 26.88 mm square, centre (-7.5, 0) in STEP frame.")

    # ------------------------------------------------------ hub cable chain
    print("\n== Hub cable chain (assumed standard drag chain) ==")
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import wrist_mount as wm
    p = wm.Params()
    p.base_plate_t = round(p.insert_depth + p.insert_cap_t, 4)
    d = wm.derived(p)
    rim_v0 = p.pcb_bbox_x / 2.0 + p.pocket_clear + p.pocket_wall  # 22.675
    v0_clear = {
        "continuous_chain_passage_mm": 0.0,
        "pcb_front_to_port_wall_inner_gap_mm": round((p.pcb_cy - p.pcb_bbox_y / 2.0) - d["port_inner_y"], 2),
        "side_corridor_w_mm": round((32.0 - p.wall_t) - rim_v0, 3),
        "side_corridor_h_mm": round(28.38 - 12.7, 2),
        "side_corridor_note": "between PCB rim outer face and body inner wall; dead-ends at the closed port wall and is cut by 4 posts",
        "bottom_wire_channel_w_mm": p.channel_w,
        "bottom_wire_channel_h_mm": p.channel_d,
        "bottom_wire_channel_note": "flat slot 3.0 x 1.5 mm in base top at X=+-26, Y -11..11; dead-ends, cannot pass a chain link",
        "v0_note": "v0 base has a solid front port wall (only XT30 and USB-C holes) and no chain opening: the chain cannot pass from PCB to the port wall.",
    }
    clear_outer = d["chain_x0"] - d["chain_lane_x0"]
    rim_new = p.pcb_cx - p.pcb_bbox_x / 2.0 - p.pocket_clear - p.pocket_wall
    clear_inner = rim_new - d["chain_x1"]
    clear_floor = d["chain_z0"] - d["z_body_bot"]
    clear_roof = d["chain_lane_top"] - d["chain_z1"]
    chain = {
        "status": "assumed",
        "assumption": "Standard 10 x 10 mm open drag chain with R18 bend radius. No hub cable chain model or data is published in the repo or docs, so this conservative standard size is assumed. All values are Params and can be changed with --set.",
        "source": [
            "LDO cable chain guide https://docs.ldomotors.com/en/guides/cable_chain_guide (10x10 = internal 10x10, R18 = 18 mm bend)",
            "Pi Hut 10x10 open drag chain: outer 17.5 x 15 mm",
            "Maker Store 10x10 drag chain: outer 18.1 x 15.2 mm",
            "Olimex DRAG-CHAIN-10X10: R18",
            "salecnc 7x7 chain: outer 10 x 13 mm, R18 (smaller option)",
        ],
        "internal_w_mm": p.chain_w,
        "internal_h_mm": p.chain_h,
        "outer_w_mm": p.chain_outer_w,
        "outer_h_mm": p.chain_outer_h,
        "bend_radius_mm": p.chain_bend_r,
        "lane_clearance_mm": p.chain_clear,
        "v0_free_space": v0_clear,
        "new_lane": {
            "duct_w_mm": round(d["chain_duct_w"], 2),
            "duct_h_mm": round(d["chain_duct_h"], 2),
            "x_min_mm": round(d["chain_lane_x0"], 2),
            "x_max_mm": round(d["chain_lane_x1"], 2),
            "z_min_mm": round(d["z_body_bot"], 2),
            "z_max_mm": round(d["chain_lane_top"], 2),
            "chain_x_min_mm": round(d["chain_x0"], 2),
            "chain_x_max_mm": round(d["chain_x1"], 2),
            "chain_z_min_mm": round(d["chain_z0"], 2),
            "chain_z_max_mm": round(d["chain_z1"], 2),
            "straight_run_y_min_mm": p.body_y_min,
            "straight_run_y_max_mm": p.chain_y_end,
            "straight_run_mm": round(p.chain_y_end - p.body_y_min, 2),
            "clearance_outer_mm": round(clear_outer, 3),
            "clearance_inner_mm": round(clear_inner, 3),
            "clearance_floor_mm": round(clear_floor, 3),
            "clearance_roof_mm": round(clear_roof, 3),
            "opening_in_port_wall": True,
            "bend_outside_port_wall": True,
            "bend_keepout_outer_r_mm": round(d["chain_bend_outer_r"], 2),
            "outside_30x30_keepout": bool(d["chain_x1"] <= -p.keepout_square / 2.0),
            "pcb_cx_mm": p.pcb_cx,
            "body_x_mm": p.body_x,
        },
        "to_measure_on_real_arm": [
            "chain outer width (links) in mm; must be <= chain_outer_w (18.0) to fit the lane with 1.0 mm clearance each side",
            "chain outer height in mm; must be <= chain_outer_h (15.0) for the 17.0 mm duct height",
            "minimum bend radius in mm; assumed R18; the bend must stay outside the port wall face (Y=-23) in free air",
            "real chain routing: bend direction (up/down/side) and distance to the servo PCB connector",
        ],
    }
    rep["cable_chain"] = chain
    print(json.dumps(chain, indent=2))

    # ------------------------------------------- Feetech junction board bay
    print("\n== Feetech servo junction board service bay (assumed) ==")
    hub = {
        "status": "assumed",
        "assumption": "Small Feetech 5264-3P servo junction board. No junction board outline, height or port position is published in the repo or by Aero Hand Open, so the board is assumed 18 x 14 x 1.6 mm with one 5264-3P port centred and the port face 5.5 mm above the board. All values are Params and can be changed with --set.",
        "source": [
            "Repo check: no Feetech junction board or 5264-3P board CAD file in hardware/ or docs. hardware/Assembly/BOM.csv line 57 only names 'the Feetech junction boards that come with each servo' as an optional daisy-chain part; the board outline, thickness and port position are not given.",
            "Published Aero Hand Open files (hand STEP, hand PCB KiCad + STEP, SO-101 STL) contain no junction board.",
            "Sized from a standard Feetech/Molex 5264-3P connector (2.5 mm pitch, 3-pin): assumed plug overmold 8.5 x 6.0 mm, header height 5.5 mm.",
        ],
        "board_w_mm": p.hub_board_w,
        "board_h_mm": p.hub_board_h,
        "board_t_mm": p.hub_board_t,
        "board_clearance_per_side_mm": p.hub_board_clear,
        "board_pocket_depth_mm": round(p.hub_board_t + p.hub_board_depth_extra, 2),
        "port_face_proud_mm": p.hub_port_face_proud,
        "header_height_mm": p.hub_header_h,
        "plug_overmold_w_mm": p.hub_plug_w,
        "plug_overmold_h_mm": p.hub_plug_h,
        "window_w_mm": round(p.hub_plug_w + 2.0 * p.hub_window_clear, 2),
        "window_h_mm": round(p.hub_plug_h + 2.0 * p.hub_window_clear, 2),
        "window_rule": "plug overmold + 0.5 mm per side (9.5 x 7.0 mm for 8.5 x 6.0 mm plug)",
        "window_clearance_per_side_mm": p.hub_window_clear,
        "window_chamfer_mm": p.hub_window_chamfer,
        "service_bay": {
            "wall": "right body wall, port faces +X straight out",
            "board_x_mm": [round(d["hub_board_x0"], 2), round(d["hub_board_x1"], 2)],
            "board_y_mm": [round(p.hub_cy - p.hub_board_w / 2.0, 2),
                           round(p.hub_cy + p.hub_board_w / 2.0, 2)],
            "board_z_mm": [round(p.hub_cz - p.hub_board_h / 2.0, 2),
                           round(p.hub_cz + p.hub_board_h / 2.0, 2)],
            "pocket_x_mm": [round(d["hub_pocket_x0"], 2), round(d["hub_pocket_x1"], 2)],
            "pocket_y_mm": [round(d["hub_pocket_y0"], 2), round(d["hub_pocket_y1"], 2)],
            "pocket_z_mm": [round(d["hub_pocket_z0"], 2), round(d["hub_pocket_z1"], 2)],
            "window_y_mm": [round(d["hub_window_y0"], 2), round(d["hub_window_y1"], 2)],
            "window_z_mm": [round(d["hub_window_z0"], 2), round(d["hub_window_z1"], 2)],
            "outer_wall_x_mm": round(d["hub_x_out"], 2),
            "port_face_x_mm": round(d["hub_port_x"], 2),
            "retention": "1 mm lip ring on the pocket opening, 1 mm thick; 0.3 mm per side and 0.5 mm depth clearance",
            "clear_of_chain_lane": bool(d["hub_bay_x0"] > d["chain_lane_x1"]),
            "clear_of_30x30_keepout": bool(d["hub_bay_x0"] > p.keepout_square / 2.0),
            "clear_of_insert_bosses": bool(d["hub_bay_z0"] > p.arm_stack_z + p.insert_depth),
            "clear_of_ttlinker_pocket": bool(d["hub_bay_x0"] > p.tt_x / 2.0 + p.pocket_clear + p.pocket_wall),
            "clear_of_xt30_usbc": bool(d["hub_bay_y0"] > d["port_inner_y"]),
            "clear_of_pcb_rim": bool(d["hub_bay_z0"] >= d["z_pcb_rim_top"]),
        },
        "to_measure_on_real_arm": [
            "junction board outline width x height in mm (assumed 18 x 14); pocket is board + 0.3 mm per side",
            "junction board thickness in mm (assumed 1.6); pocket depth is board + 0.5 mm",
            "position of the free 5264-3P port on the board (assumed centred) and the connector height above the board (assumed 5.5 mm)",
            "5264-3P plug overmold width and height in mm (assumed 8.5 x 6.0); window is plug + 0.5 mm per side (9.5 x 7.0 mm now)",
        ],
    }
    rep["junction_board"] = hub
    print(json.dumps(hub, indent=2))

    if args.out:
        with open(args.out, "w") as f:
            json.dump(rep, f, indent=2)
        print("\nwrote", args.out)


if __name__ == "__main__":
    main()
