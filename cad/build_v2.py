"""Build and verify the V2 lightweight gripper_p2 parts, assembly, STL exports, and manifest."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import tempfile

from build_assembly import (
    ASSEMBLY as V1_ASSEMBLY,
    MateBuilder,
    SERVO_BODY,
    SERVO_KEY,
    asset_specs,
    build_split_servo,
    component_poses,
    configure,
    ensure_servo,
    inspect_configurations,
    insert_components,
    joint_mates,
    mass_baseline,
    open_inputs,
    reopen_assembly,
    resolved_documents,
    target_poses,
)
from build_drivetrain import (
    Layout,
    MM,
    arc_midpoint,
    body_bounds,
    build_bearing,
    build_gear,
    build_screw,
    check_material,
    circles,
    close_doc,
    doubles,
    feature,
    inspect_mesh,
    new_doc,
    open_doc,
    polar,
    preset_view,
    xy,
)
from build_end_effector import FINGER, PAD, material_library, profiles, write_pad_library
from build_flange import check_geometry, pattern, verify_motion
from build_linkage import PARTS as LINK_PARTS, gear_holes, link_holes
from pipeline import I4, NULL, PROJECT, Session, manifest_entry, require, write_json

ASSEMBLY = "gripper_v2"

# Visual RGB appearances (0..1) applied after engineering material assignment.
APPEARANCES = {
    "喷砂银铝": (0.76, 0.78, 0.81, 0.55, 0.72, 0.65, 0.45, 0.0, 0.0),
    "枪灰阳极铝": (0.34, 0.36, 0.39, 0.50, 0.65, 0.60, 0.40, 0.0, 0.0),
    "拉丝钢": (0.62, 0.64, 0.67, 0.50, 0.70, 0.80, 0.65, 0.0, 0.0),
    "黄铜": (0.76, 0.62, 0.34, 0.55, 0.75, 0.75, 0.55, 0.0, 0.0),
    "哑光黑胶": (0.14, 0.14, 0.15, 0.45, 0.75, 0.20, 0.15, 0.0, 0.0),
}


def set_appearance(s, doc, material_class):
    vals = APPEARANCES.get(material_class)
    if not vals:
        return
    try:
        s.invoke(doc, "MaterialPropertyValues", doubles(vals), op="set")
    except Exception:
        pass


def filleted_polygon(points, radii):
    """Convert a simple closed polygon with per-vertex fillet radii into tangent lines and arcs."""
    n = len(points)
    require(len(radii) == n and n >= 3, "Polygon vertex/radius mismatch")

    def unit(dx, dy):
        length = math.hypot(dx, dy)
        require(length > 1e-8, f"Zero-length polygon edge in {points}")
        return dx / length, dy / length

    corners = []
    for i in range(n):
        p_prev = points[(i - 1) % n]
        p_curr = points[i]
        p_next = points[(i + 1) % n]
        e_in = unit(p_curr[0] - p_prev[0], p_curr[1] - p_prev[1])
        e_out = unit(p_next[0] - p_curr[0], p_next[1] - p_curr[1])
        r = radii[i]
        if r <= 1e-6:
            corners.append((p_curr, p_curr, None))
            continue
        ax, ay = -e_in[0], -e_in[1]
        bx, by = e_out[0], e_out[1]
        dot = max(-1.0, min(1.0, ax * bx + ay * by))
        alpha = math.acos(dot)
        half = alpha / 2.0
        tan_half = math.tan(half)
        sin_half = math.sin(half)
        require(tan_half > 1e-6 and sin_half > 1e-6, f"Degenerate corner at {p_curr}")
        d = r / tan_half
        t_in = (p_curr[0] + d * ax, p_curr[1] + d * ay)
        t_out = (p_curr[0] + d * bx, p_curr[1] + d * by)
        bis_x, bis_y = unit(ax + bx, ay + by)
        center = (p_curr[0] + (r / sin_half) * bis_x, p_curr[1] + (r / sin_half) * bis_y)
        cross = e_in[0] * e_out[1] - e_in[1] * e_out[0]
        direction = 1 if cross >= 0 else -1
        corners.append((t_in, t_out, (center, t_in, t_out, direction)))

    segments = []
    for i in range(n):
        _, t_out, arc_spec = corners[i]
        next_in = corners[(i + 1) % n][0]
        if arc_spec is not None:
            segments.append(("arc", *arc_spec))
        if math.dist(t_out, next_in) > 1e-6:
            segments.append(("line", t_out, next_in))
    return segments


def stadium(x0, x1, width):
    """CCW tangent stadium loop along X from x0 to x1 with full semicircle ends."""
    r = width / 2.0
    require(x1 - x0 > width + 1e-6, f"Stadium length too short: {x0}..{x1}, w={width}")
    xa, xb = x0 + r, x1 - r
    return [
        ("line", (xa, -r), (xb, -r)),
        ("arc", (xb, 0.0), (xb, -r), (xb, r), 1),
        ("line", (xb, r), (xa, r)),
        ("arc", (xa, 0.0), (xa, r), (xa, -r), 1),
    ]


def annular_arc_slot(r_in, r_out, center_deg, half_angle_deg):
    """CCW closed G1-tangent kidney slot centered at center_deg between r_in and r_out."""
    r_mid = (r_in + r_out) / 2.0
    a0 = math.radians(center_deg - half_angle_deg)
    a1 = math.radians(center_deg + half_angle_deg)
    p_in0, p_out0, c0 = polar(r_in, a0), polar(r_out, a0), polar(r_mid, a0)
    p_in1, p_out1, c1 = polar(r_in, a1), polar(r_out, a1), polar(r_mid, a1)
    return [
        ("arc", (0.0, 0.0), p_out0, p_out1, 1),
        ("arc", c1, p_out1, p_in1, 1),
        ("arc", (0.0, 0.0), p_in1, p_in0, -1),
        ("arc", c0, p_in0, p_out0, 1),
    ]


def chamfer_edges_at(s, doc, name, edges, width_mm):
    """Select edges and create a symmetric 45-degree chamfer feature."""
    c = s.invoke
    require(edges, f"{name}: no edges selected for chamfer")
    c(doc, "ClearSelection2", True)
    for edge in edges:
        require(c(edge, "Select4", True, NULL), f"{name}: failed to select edge")
    fm = s.get(doc, "FeatureManager")
    feat = c(fm, "InsertFeatureChamfer", 4, 1, width_mm * MM, math.pi / 4, 0.0, 0.0, 0.0, 0.0)
    require(feat, f"{name}: chamfer failed")
    c(feat, "Name", name, op="set")
    c(doc, "ClearSelection2", True)


def edge_midpoint_z(s, edge):
    curve = s.invoke(edge, "GetCurve")
    params = s.invoke(edge, "GetCurveParams2")
    t_mid = 0.5 * (params[6] + params[7])
    pt = s.invoke(curve, "Evaluate2", t_mid, 0)
    return pt[0] / MM, pt[1] / MM, pt[2] / MM, curve


# ---------------------------------------------------------------------------
# V2 Part Builders
# ---------------------------------------------------------------------------

def build_v2_flange(s, l, native, mesh):
    c = s.invoke
    p = l.p
    i = p["interface"]
    vf = p["v2_features"]["flange"]
    doc = new_doc(s, 8)
    title = c(doc, "GetTitle")
    try:
        plane = next(f for f in s.features(doc) if c(f, "GetTypeName2") == "RefPlane")
        s.extrude_circles(doc, plane, [(0, 0, i["outer_d_mm"]), (0, 0, i["bore_d_mm"])] + pattern(i), i["plate_mm"])
        s.extrude_circles(doc, plane, [(0, 0, i["pilot_d_mm"]), (0, 0, i["bore_d_mm"])], i["pilot_height_mm"], True)

        # Kidney lightening through-slots
        for idx, ang in enumerate(vf["kidney_center_angles_deg"], 1):
            slot = annular_arc_slot(
                vf["kidney_r_in_mm"], vf["kidney_r_out_mm"], ang, vf["kidney_half_angle_deg"]
            )
            feature(s, doc, plane, f"Flange kidney slot {idx}", slot, i["plate_mm"] + 0.5, -0.5, cut=True)

        # Flanking holes around 90 deg dowel pin
        flank = [
            (*polar(vf["flank_hole_pcd_mm"] / 2.0, math.radians(ang)), vf["flank_hole_d_mm"])
            for ang in vf["flank_hole_angles_deg"]
        ]
        feature(s, doc, plane, "Flange flanking bores", circles(flank), i["plate_mm"] + 0.5, -0.5, cut=True)

        # Top outer perimeter 45-deg chamfer (at Z = plate_mm, r = outer_d/2)
        (body,) = c(doc, "GetBodies2", 0, False)
        target_r = i["outer_d_mm"] / 2.0
        top_edge = []
        for edge in c(body, "GetEdges"):
            mx, my, mz, curve = edge_midpoint_z(s, edge)
            if c(curve, "IsCircle") and abs(mz - i["plate_mm"]) < 1e-3 and abs(math.hypot(mx, my) - target_r) < 1e-3:
                top_edge.append(edge)
        chamfer_edges_at(s, doc, "Flange top rim chamfer", top_edge, vf["top_chamfer_mm"])

        db = Path(c(s.app, "GetExecutablePath")) / "lang" / p["materials"]["database"]
        require(db.is_file(), db)
        c(doc, "SetMaterialPropertyName2", "", str(db), p["materials"]["structural"])
        set_appearance(s, doc, p["part"]["material_class"])
        s.audit(doc, 1)
        preset_view(s, doc)
        s.save(doc, native)
        title = c(doc, "GetTitle")
        close_doc(s, doc)
        title = None

        doc, _ = open_doc(s, native, 1)
        title = c(doc, "GetTitle")
        report, bodies = s.audit(doc, 1)
        report["material"] = check_material(s, doc, p["materials"]["structural"])
        report["bounds_mm"] = body_bounds(s, bodies[0])
        report["bolt_pcd_mm"] = check_geometry(s, bodies[0], i)
        report["volume_mm3"] = s.get(c(s.get(doc, "Extension"), "CreateMassProperty"), "Volume") / MM**3
        report["mesh"] = s.mesh(doc, mesh, p["mesh"])
        return report
    finally:
        if title:
            close_doc(s, doc)


def build_v2_housing(s, l, native, mesh):
    c = s.invoke
    p = l.p
    i, h = p["interface"], l.housing
    vh = p["v2_features"]["housing"]
    doc = new_doc(s, 8)
    title = c(doc, "GetTitle")
    try:
        planes = [f for f in s.features(doc) if c(f, "GetTypeName2") == "RefPlane"]
        front, top = planes[0], planes[1]

        # 1. Sculpted X-waisted octagonal foot (Z = plate_mm .. foot_z)
        wx, wy = vh["foot_waist_half_x_mm"], vh["foot_waist_half_y_mm"]
        cx, cy = vh["foot_corner_x_mm"], vh["foot_corner_y_mm"]
        ch = 7.0
        sx = 11.5
        foot_pts = [
            (sx, cy), (wx, wy), (-wx, wy), (-sx, cy),
            (-(cx - ch), cy), (-cx, cy - ch), (-cx, -(cy - ch)), (-(cx - ch), -cy),
            (-sx, -cy), (-wx, -wy), (wx, -wy), (sx, -cy),
            (cx - ch, -cy), (cx, -(cy - ch)), (cx, cy - ch), (cx - ch, cy),
        ]
        rf = vh["foot_corner_fillet_mm"]
        rw = vh["foot_waist_fillet_mm"]
        foot_radii = [
            2.5, rw, rw, 2.5,
            rf, rf, rf, rf,
            2.5, rw, rw, 2.5,
            rf, rf, rf, rf,
        ]
        feature(s, doc, front, "Sculpted waisted flange foot", filleted_polygon(foot_pts, foot_radii),
                i["plate_mm"], l.foot_z)

        # Foot front wing side pockets (cut down from Z = foot_z)
        px0, px1 = vh["foot_side_pocket_x_mm"]
        py0, py1 = vh["foot_side_pocket_y_mm"]
        pr = vh["foot_side_pocket_fillet_mm"]
        for side_label, sx0, sx1 in (("right", px0, px1), ("left", -px1, -px0)):
            pocket_pts = [(sx0, py0), (sx1, py0), (sx1, py1), (sx0, py1)]
            feature(s, doc, front, f"Foot wing pocket {side_label}",
                    filleted_polygon(pocket_pts, [pr] * 4),
                    l.foot_z + 0.1, l.foot_z - vh["foot_side_pocket_depth_mm"], cut=True)

        # 2. Exoskeleton sloped-shoulder transmission web (Top plane: sketch_Y = -asm_Z)
        wall = h["web_width_mm"] / 2.0
        bottom = l.foot_z - h["web_overlap_mm"]
        web_top = l.follower - h["web_top_below_follower_axis_mm"]
        knee_z = vh["web_shoulder_knee_z_mm"]
        top_x = vh["web_shoulder_top_x_mm"]
        web_pts = [
            (-wall, -bottom), (wall, -bottom), (wall, -knee_z), (top_x, -web_top),
            (-top_x, -web_top), (-wall, -knee_z),
        ]
        feature(s, doc, top, "Exoskeleton transmission web",
                filleted_polygon(web_pts, [2.0, 2.0, 3.0, 3.0, 3.0, 3.0]),
                l.web_back, l.web_face)

        # 3. Front lower stiffening gussets (below gears, behind front M6 screw heads)
        gu = vh["gusset"]
        for label, gx0, gx1 in (("right", gu["x_inner_mm"], gu["x_outer_mm"]),
                                ("left", -gu["x_outer_mm"], -gu["x_inner_mm"])):
            g_pts = [(gx0, -gu["z_bottom_mm"]), (gx1, -gu["z_bottom_mm"]),
                     (gx1, -gu["z_top_mm"]), (gx0, -gu["z_top_mm"])]
            feature(s, doc, top, f"Side gusset {label}",
                    filleted_polygon(g_pts, [1.2, 1.2, 1.2, 1.2]),
                    l.web_face - h["web_overlap_mm"], gu["y_front_mm"])

        # 4. Arched follower ear bridge
        yk = vh["yoke"]
        beam = h["bridge_width_mm"] / 2.0
        bridge_pts = [(-beam, -l.follower - 5.5), (beam, -l.follower - 5.5),
                      (beam, -yk["bridge_arch_bottom_mm"]), (-beam, -yk["bridge_arch_bottom_mm"])]
        feature(s, doc, top, "Follower ear bridge",
                filleted_polygon(bridge_pts, [2.0, 2.0, 1.5, 1.5]),
                l.web_face - h["web_overlap_mm"], l.ear_end)

        # 5. Sculpted twin-arch follower yoke (exact G1 tangent hubs + concave waist blend)
        left_x, right_x = l.centers
        r_hub = h["ear_radius_mm"]
        r_blend = yk["concave_fillet_mm"]
        waist_h = yk["center_half_height_mm"]
        z_ctr = l.follower
        dz = waist_h + r_blend
        dx = math.sqrt((r_hub + r_blend) ** 2 - dz ** 2)
        bx = right_x - dx
        tx = right_x - dx * (r_hub / (r_hub + r_blend))
        tz = dz * (r_hub / (r_hub + r_blend))
        # Top plane sketch_Y = -asm_Z
        y_top_waist = -(z_ctr + waist_h)
        y_bot_waist = -(z_ctr - waist_h)
        y_ctr = -z_ctr
        yoke_seg = [
            # Bottom waist left -> right
            ("line", (-bx, y_bot_waist), (bx, y_bot_waist)),
            # Right bottom concave blend (center: (bx, -(z_ctr - dz)), CW in sketch_Y=-Z)
            ("arc", (bx, -(z_ctr - dz)), (bx, y_bot_waist), (tx, -(z_ctr - tz)), -1),
            # Right hub outer semicircle
            ("arc", (right_x, y_ctr), (tx, -(z_ctr - tz)), (tx, -(z_ctr + tz)), 1),
            # Right top concave blend
            ("arc", (bx, -(z_ctr + dz)), (tx, -(z_ctr + tz)), (bx, y_top_waist), -1),
            # Top waist right -> left
            ("line", (bx, y_top_waist), (-bx, y_top_waist)),
            # Left top concave blend
            ("arc", (-bx, -(z_ctr + dz)), (-bx, y_top_waist), (-tx, -(z_ctr + tz)), -1),
            # Left hub outer semicircle
            ("arc", (left_x, y_ctr), (-tx, -(z_ctr + tz)), (-tx, -(z_ctr - tz)), 1),
            # Left bottom concave blend
            ("arc", (-bx, -(z_ctr - dz)), (-tx, -(z_ctr - tz)), (-bx, y_bot_waist), -1),
        ]
        feature(s, doc, top, "Twin-arch follower yoke", yoke_seg, l.ear_y, l.ear_end)

        # 6. Web viewing & lightweighting cutouts
        ca = vh["web_center_arch"]
        ca_pts = [
            (-ca["half_width_bottom_mm"], -ca["z_bottom_mm"]),
            (ca["half_width_bottom_mm"], -ca["z_bottom_mm"]),
            (ca["half_width_top_mm"], -ca["z_top_mm"]),
            (-ca["half_width_top_mm"], -ca["z_top_mm"]),
        ]
        feature(s, doc, top, "Web central arch cutout",
                filleted_polygon(ca_pts, [ca["fillet_mm"]] * 4),
                l.web_face + 0.5, l.web_back - 0.5, cut=True)

        uw = vh["web_upper_window"]
        uw_r = uw["x_half_mm"]
        uw_seg = [
            ("line", (uw_r, -uw["z_bottom_mm"] - uw_r), (uw_r, -uw["z_top_mm"] + uw_r)),
            ("arc", (0.0, -uw["z_top_mm"] + uw_r), (uw_r, -uw["z_top_mm"] + uw_r), (-uw_r, -uw["z_top_mm"] + uw_r), -1),
            ("line", (-uw_r, -uw["z_top_mm"] + uw_r), (-uw_r, -uw["z_bottom_mm"] - uw_r)),
            ("arc", (0.0, -uw["z_bottom_mm"] - uw_r), (-uw_r, -uw["z_bottom_mm"] - uw_r), (uw_r, -uw["z_bottom_mm"] - uw_r), -1),
        ]
        feature(s, doc, top, "Web upper center window", uw_seg, l.web_face + 0.5, l.web_back - 0.5, cut=True)

        sp = vh["web_side_pockets"]
        for side_label, sx0, sx1 in (("right", sp["x_inner_mm"], sp["x_outer_mm"]),
                                     ("left", -sp["x_outer_mm"], -sp["x_inner_mm"])):
            sp_pts = [(sx0, -sp["z_bottom_mm"]), (sx1, -sp["z_bottom_mm"]),
                      (sx1, -sp["z_top_mm"]), (sx0, -sp["z_top_mm"])]
            feature(s, doc, top, f"Web side pocket {side_label}",
                    filleted_polygon(sp_pts, [sp["fillet_mm"]] * 4),
                    l.web_face + 0.5, l.web_back - 0.5, cut=True)

        # 7. Standard interface bores (exact V1 coordinates & diameters)
        feature(s, doc, front, "Flange bolt and cable clearances",
                circles([(x, y, i["clearance_d_mm"]) for x, y in l.bolt_xy] + [(0, 0, i["bore_d_mm"])]),
                l.foot_z + 0.5, i["plate_mm"] - 0.5, cut=True)
        bores = [(x, -l.pivot, h["shaft_relief_d_mm"]) for x in l.centers]
        bores += [(l.servo_center + x, v - l.pivot, h["servo_hole_d_mm"]) for x, v in l.servo_holes]
        feature(s, doc, top, "Shaft and servo bores", circles(bores),
                l.web_face + 0.5, l.web_back - 0.5, cut=True)
        feature(s, doc, top, "688 bearing seats",
                circles([(x, -l.pivot, h["bearing_seat_d_mm"]) for x in l.centers]),
                l.web_face, l.bearing_y, cut=True)
        feature(s, doc, top, "Follower pivot bores",
                circles([(x, -l.follower, l.ear_d) for x in l.centers]),
                l.ear_end + 0.5, l.ear_y - 0.5, cut=True)

        db = Path(c(s.app, "GetExecutablePath")) / "lang" / p["materials"]["database"]
        c(doc, "SetMaterialPropertyName2", "", str(db), p["materials"]["structural"])
        set_appearance(s, doc, "喷砂银铝")
        s.audit(doc, 1)
        preset_view(s, doc)
        s.save(doc, native)
        title = c(doc, "GetTitle")
        close_doc(s, doc)
        title = None

        doc, _ = open_doc(s, native, 1)
        title = c(doc, "GetTitle")
        report, bodies = s.audit(doc, 1)
        report["material"] = check_material(s, doc, p["materials"]["structural"])
        report["bounds_mm"] = body_bounds(s, bodies[0])
        report["volume_mm3"] = s.get(c(s.get(doc, "Extension"), "CreateMassProperty"), "Volume") / MM**3
        report["mesh"] = s.mesh(doc, mesh, p["mesh"])
        return report
    finally:
        if title:
            close_doc(s, doc)


def build_v2_link(s, l, part_id, native, mesh):
    c = s.invoke
    p = l.p
    d, linkage = p["dimensions"], p["linkage"]
    vl = p["v2_features"]["linkage"]
    length, width, thickness = d["link_length_mm"], d["link_width_mm"], d["link_thickness_mm"]
    overhang = linkage["link_end_overhang_mm"]
    require(math.isclose(overhang, width / 2.0) and math.isclose(vl["end_radius_mm"], width / 2.0),
            "V2 link requires full semicircular concentric end radius")

    doc = new_doc(s, 8)
    title = c(doc, "GetTitle")
    try:
        plane = next(f for f in s.features(doc) if c(f, "GetTypeName2") == "RefPlane")
        outline = stadium(-overhang, length + overhang, width)
        holes = circles(link_holes(p, part_id))
        feature(s, doc, plane, "Full-radius link with pivot bores", outline + holes, 0.0, thickness)

        slots = [vl["drive_slot"]] if part_id == "drive_link" else vl["driven_slots"]
        for idx, sl in enumerate(slots, 1):
            slot_loop = stadium(sl["x_start_mm"], sl["x_end_mm"], sl["width_mm"])
            feature(s, doc, plane, f"Neutral-axis lightening slot {idx}",
                    slot_loop, thickness + 0.5, -0.5, cut=True)

        # Outer perimeter 45-deg chamfers on Z = 0 and Z = thickness (keeps Y = -6.0 mate band intact)
        (body,) = c(doc, "GetBodies2", 0, False)
        outer_edges = []
        for edge in c(body, "GetEdges"):
            mx, my, mz, curve = edge_midpoint_z(s, edge)
            if not (abs(mz) < 1e-3 or abs(mz - thickness) < 1e-3):
                continue
            on_flank = abs(abs(my) - width / 2.0) < 1e-3 and 0.0 < mx < length
            on_end = c(curve, "IsCircle") and (
                abs(math.hypot(mx, my) - overhang) < 1e-3 or abs(math.hypot(mx - length, my) - overhang) < 1e-3
            )
            if on_flank or on_end:
                outer_edges.append(edge)
        chamfer_edges_at(s, doc, "Link outer chamfers", outer_edges, vl["edge_chamfer_mm"])

        db = Path(c(s.app, "GetExecutablePath")) / "lang" / p["materials"]["database"]
        c(doc, "SetMaterialPropertyName2", "", str(db), p["materials"]["structural"])
        set_appearance(s, doc, "喷砂银铝")
        s.audit(doc, 1)
        preset_view(s, doc)
        s.save(doc, native)
        title = c(doc, "GetTitle")
        close_doc(s, doc)
        title = None

        doc, _ = open_doc(s, native, 1)
        title = c(doc, "GetTitle")
        report, bodies = s.audit(doc, 1)
        report["material"] = check_material(s, doc, p["materials"]["structural"])
        report["bounds_mm"] = body_bounds(s, bodies[0])
        report["volume_mm3"] = s.get(c(s.get(doc, "Extension"), "CreateMassProperty"), "Volume") / MM**3
        report["mesh"] = s.mesh(doc, mesh, p["mesh"])
        return report
    finally:
        if title:
            close_doc(s, doc)


def build_v2_finger(s, l, g, native, mesh):
    c = s.invoke
    p = l.p
    vf = p["v2_features"]["finger"]
    f = p["dimensions"]["finger_geometry"]
    left = f["inner_x_mm"]
    bottom = f["lower_z_mm"]
    tip = g["pitch"] + p["dimensions"]["tip_above_upper_pin_mm"]
    seat_lo, seat_hi, seat_x = g["seat_lo"], g["seat_hi"], g["seat_x"]
    ch = vf["lower_chamfer_mm"]
    heel_x = vf["lower_heel_x_mm"]

    # Tapered-spine CCW finger profile (preserves Y=55 flat crown, X=-5.2 pad seat, and hinge bores)
    finger_pts = [
        (left + ch, bottom),
        (heel_x - ch, bottom),
        (heel_x, bottom + ch),
        (vf["knee_x_mm"], vf["knee_y_mm"]),
        (vf["tip_bevel_x_mm"], vf["tip_bevel_y_mm"]),
        (vf["crown_outer_x_mm"], tip),
        (left, tip),
        (left, seat_hi),
        (seat_x, seat_hi),
        (seat_x, seat_lo),
        (left, seat_lo),
        (left, bottom + ch),
    ]
    finger_radii = [0.0, 0.0, 1.5, 4.0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    width = g["finger_width"]
    half_w = width / 2.0

    doc = new_doc(s, 8)
    title = c(doc, "GetTitle")
    try:
        plane = next(f for f in s.features(doc) if c(f, "GetTypeName2") == "RefPlane")
        holes = circles([(0, h, g["pin_d"]) for h in (0, g["pitch"])])
        feature(s, doc, plane, "Tapered finger with hinge bores and pad seat",
                filleted_polygon(finger_pts, finger_radii) + holes, -half_w, half_w)

        # Two fork slots (exact V1 coordinates so drive/driven links seat cleanly)
        fork_pts = [(left - 1, bottom - 1), (vf["knee_x_mm"] + 1, bottom - 1),
                    (vf["knee_x_mm"] + 1, g["fork_top"]), (left - 1, g["fork_top"])]
        for sign, label in ((-1, "Negative offset fork slot"), (1, "Positive offset fork slot")):
            z0 = sign * g["fork_offset"] - g["fork_width"] / 2.0
            z1 = sign * g["fork_offset"] + g["fork_width"] / 2.0
            feature(s, doc, plane, label, filleted_polygon(fork_pts, [0.0, 0.0, 1.5, 1.5]), z0, z1, cut=True)

        # CNC truss through-windows
        for idx, win in enumerate(vf["truss_windows"], 1):
            feature(s, doc, plane, f"Truss through-window {idx}",
                    filleted_polygon(win["points_xy_mm"], win["radii_mm"]),
                    -half_w - 0.5, half_w + 0.5, cut=True)

        # Symmetric stepped side bays on Z = ±half_w
        sr = vf["side_recess"]
        sr_seg = filleted_polygon(sr["points_xy_mm"], sr["radii_mm"])
        feature(s, doc, plane, "Positive Z stepped truss bay", sr_seg,
                half_w + 0.5, half_w - sr["depth_mm"], cut=True)
        feature(s, doc, plane, "Negative Z stepped truss bay", sr_seg,
                -half_w - 0.5, -half_w + sr["depth_mm"], cut=True)

        db = Path(c(s.app, "GetExecutablePath")) / "lang" / p["materials"]["database"]
        c(doc, "SetMaterialPropertyName2", "", str(db), p["materials"]["structural"])
        set_appearance(s, doc, FINGER["material_class"])
        s.audit(doc, 1)
        preset_view(s, doc)
        s.save(doc, native)
        title = c(doc, "GetTitle")
        close_doc(s, doc)
        title = None

        doc, _ = open_doc(s, native, 1)
        title = c(doc, "GetTitle")
        report, bodies = s.audit(doc, 1)
        report["material"] = check_material(s, doc, p["materials"]["structural"])
        report["bounds_mm"] = body_bounds(s, bodies[0])
        report["volume_mm3"] = s.get(c(s.get(doc, "Extension"), "CreateMassProperty"), "Volume") / MM**3
        report["mesh"] = s.mesh(doc, mesh, p["mesh"])
        return report
    finally:
        if title:
            close_doc(s, doc)


def build_shared_part(s, l, part_id, native, mesh, material, material_class, builder, spec, db_path):
    c = s.invoke
    doc = new_doc(s, 8)
    title = c(doc, "GetTitle")
    try:
        planes = [f for f in s.features(doc) if c(f, "GetTypeName2") == "RefPlane"]
        builder(s, doc, planes[:2], spec)
        c(doc, "SetMaterialPropertyName2", "", str(db_path), material)
        set_appearance(s, doc, material_class)
        s.audit(doc, 1)
        preset_view(s, doc)
        s.save(doc, native)
        title = c(doc, "GetTitle")
        close_doc(s, doc)
        title = None

        doc, _ = open_doc(s, native, 1)
        title = c(doc, "GetTitle")
        report, bodies = s.audit(doc, 1)
        report["material"] = check_material(s, doc, material)
        report["bounds_mm"] = body_bounds(s, bodies[0])
        report["volume_mm3"] = s.get(c(s.get(doc, "Extension"), "CreateMassProperty"), "Volume") / MM**3
        report["mesh"] = s.mesh(doc, mesh, l.p["mesh"])
        return report
    finally:
        if title:
            close_doc(s, doc)


def build_v2_pin_or_bushing(s, l, part_id, native, mesh, material_class):
    from build_linkage import build_shape
    c = s.invoke
    p = l.p
    pivot = p["linkage"]["pivot"]
    material = pivot["pin_material_library_name"] if part_id == "pivot_pin" else pivot["bushing_material_library_name"]
    db_name = pivot["bushing_material_database"] if part_id == "pivot_bushing" else p["materials"]["database"]
    db = Path(c(s.app, "GetExecutablePath")) / "lang" / db_name
    require(db.is_file(), db)

    doc = new_doc(s, 8)
    title = c(doc, "GetTitle")
    try:
        build_shape(s, doc, p, part_id)
        c(doc, "SetMaterialPropertyName2", "", str(db), material)
        set_appearance(s, doc, material_class)
        s.audit(doc, 1)
        preset_view(s, doc)
        s.save(doc, native)
        title = c(doc, "GetTitle")
        close_doc(s, doc)
        title = None

        doc, _ = open_doc(s, native, 1)
        title = c(doc, "GetTitle")
        report, bodies = s.audit(doc, 1)
        report["material"] = check_material(s, doc, material)
        report["bounds_mm"] = body_bounds(s, bodies[0])
        report["volume_mm3"] = s.get(c(s.get(doc, "Extension"), "CreateMassProperty"), "Volume") / MM**3
        report["mesh"] = s.mesh(doc, mesh, p["mesh"])
        return report
    finally:
        if title:
            close_doc(s, doc)


def build_v2_grip_pad(s, l, g, native, mesh, library_file, pad_material):
    from build_end_effector import model as build_ee_model
    c = s.invoke
    p = l.p
    doc = new_doc(s, 8)
    title = c(doc, "GetTitle")
    try:
        build_ee_model(s, doc, g, PAD)
        c(doc, "SetMaterialPropertyName2", "", str(library_file), pad_material)
        set_appearance(s, doc, PAD["material_class"])
        s.audit(doc, 1)
        preset_view(s, doc)
        s.save(doc, native)
        title = c(doc, "GetTitle")
        close_doc(s, doc)
        title = None

        doc, _ = open_doc(s, native, 1)
        title = c(doc, "GetTitle")
        report, bodies = s.audit(doc, 1)
        report["material"] = check_material(s, doc, pad_material)
        report["bounds_mm"] = body_bounds(s, bodies[0])
        report["volume_mm3"] = s.get(c(s.get(doc, "Extension"), "CreateMassProperty"), "Volume") / MM**3
        report["mesh"] = s.mesh(doc, mesh, p["mesh"])
        return report
    finally:
        if title:
            close_doc(s, doc)


# ---------------------------------------------------------------------------
# Verification, Mass Comparison & Publishing
# ---------------------------------------------------------------------------

def check_manifest_v2(manifest, folder):
    require(manifest["mesh_units"] == "mm" and manifest["version"] == "v2", "Manifest version / units")
    ids = [entry["id"] for entry in manifest["parts"]]
    require(len(ids) == len(set(ids)), "Duplicate asset IDs")
    for entry in manifest["parts"]:
        name = entry["mesh"]
        manifest_entry({k: entry[k] for k in ("id", "category", "material_class")},
                       name, entry["transform"], entry["mass_kg"])
        inspect_mesh(folder / name)


def compute_v1_vs_v2_mass(v2_mass_baseline):
    v1_path = PROJECT / "cad/v1/gripper_v1_verification.json"
    v1 = json.loads(v1_path.read_text(encoding="utf8"))["mass_baseline"]
    core_parts = ["base_mount_flange", "base_housing", "finger", "drive_link", "driven_link"]
    rows = {}
    v1_core_kg = 0.0
    v2_core_kg = 0.0
    v1_moving_kg = 0.0
    v2_moving_kg = 0.0
    for pid in core_parts:
        r1 = v1["by_part"][pid]
        r2 = v2_mass_baseline["by_part"][pid]
        u1, u2 = r1["unit_mass_kg"], r2["unit_mass_kg"]
        s1, s2 = r1["subtotal_kg"], r2["subtotal_kg"]
        v1_core_kg += s1
        v2_core_kg += s2
        if pid in ("finger", "drive_link", "driven_link"):
            v1_moving_kg += s1
            v2_moving_kg += s2
        rows[pid] = {
            "count": r2["count"],
            "v1_unit_g": round(u1 * 1000.0, 3),
            "v2_unit_g": round(u2 * 1000.0, 3),
            "v1_subtotal_g": round(s1 * 1000.0, 3),
            "v2_subtotal_g": round(s2 * 1000.0, 3),
            "reduction_pct": round((s1 - s2) / s1 * 100.0, 2),
        }
    core_pct = (v1_core_kg - v2_core_kg) / v1_core_kg * 100.0
    moving_pct = (v1_moving_kg - v2_moving_kg) / v1_moving_kg * 100.0
    require(core_pct >= 20.0, f"Core aluminum weight reduction {core_pct:.2f}% < 20.0%")
    require(moving_pct >= 20.0, f"Moving structural weight reduction {moving_pct:.2f}% < 20.0%")
    return {
        "core_aluminum_parts": rows,
        "core_aluminum_v1_g": round(v1_core_kg * 1000.0, 3),
        "core_aluminum_v2_g": round(v2_core_kg * 1000.0, 3),
        "core_aluminum_reduction_pct": round(core_pct, 2),
        "moving_parts_v1_g": round(v1_moving_kg * 1000.0, 3),
        "moving_parts_v2_g": round(v2_moving_kg * 1000.0, 3),
        "moving_parts_reduction_pct": round(moving_pct, 2),
        "total_assembly_v1_g": round(v1["assembly_mass_kg"] * 1000.0, 3),
        "total_assembly_v2_g": round(v2_mass_baseline["assembly_mass_kg"] * 1000.0, 3),
    }


def build_v2_assembly_doc(s, l, cad, inputs, reference, targets):
    c = s.invoke
    native = cad / f"{ASSEMBLY}.SLDASM"
    doc = new_doc(s, 9)
    try:
        prior = s.get(s.app, "CommandInProgress")
        c(s.app, "CommandInProgress", True, op="set")
        try:
            comps = insert_components(s, doc, cad, reference)
            builder = MateBuilder(s, doc, inputs, reference, comps)
            dim = joint_mates(builder, l, targets["Working"][0])
        finally:
            c(s.app, "CommandInProgress", prior, op="set")
        print("Configuring V2 drive angles (Working / Closed / Open)", flush=True)
        configure(s, doc, dim, targets)
        inspect_configurations(s, doc, l, cad, targets, builder.expected)
        for name in targets:
            cfg = c(doc, "GetConfigurationByName", name)
            c(cfg, "AddRebuildSaveMark", True, op="set")
        preset_view(s, doc)
        s.save(doc, native)
        return builder.expected
    finally:
        close_doc(s, doc)


def measure_v2_parts(s, inputs, specs, export, p):
    parts = {}
    for name, doc in inputs.items():
        audit, bodies = s.audit(doc, specs[name]["solid_count"])
        audit["native"] = f"{name}.SLDPRT"
        audit["bounds_mm"] = body_bounds(s, bodies[0])
        mesh, volume = inspect_mesh(export / f"{name}.stl")
        for actual, expected in zip(mesh["bounds_mm"], audit["bounds_mm"]):
            require(math.dist(actual, expected) <= 3 * p["mesh"]["chord_mm"], f"{name}: mesh bounds")
        mass_props = s.invoke(s.get(doc, "Extension"), "CreateMassProperty")
        native_volume = s.get(mass_props, "Volume") / MM**3
        require(math.isclose(volume, native_volume, rel_tol=0.01), f"{name}: STL volume {volume} vs {native_volume}")
        audit["mesh"] = {**mesh, "volume_mm3": volume}
        audit["volume_mm3"] = native_volume
        material = s.invoke(doc, "GetMaterialPropertyName2", "",
                            {"variant": "VT_BYREF|VT_BSTR", "value": ""}, outputs=True)["value"]
        require(material, f"No material: {name}")
        audit["material"] = material
        if name == "base_mount_flange":
            audit["bolt_pcd_mm"] = check_geometry(s, bodies[0], p["interface"])
        parts[name] = audit
    return parts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", type=Path, default=PROJECT / "params/v2/baseline.json")
    parser.add_argument("--output", type=Path, default=PROJECT)
    args = parser.parse_args()

    p = json.loads(args.baseline.read_text(encoding="utf8"))
    require(p["version"] == "v2", "Expected V2 baseline")
    verify_motion(p)
    l = Layout(p)
    # Build finger geometry layout cleanly without V1-only pockets_enabled==False guard
    p_v1_check = json.loads(json.dumps(p))
    p_v1_check["version"] = "v1"
    p_v1_check["dimensions"]["pockets_enabled"] = False
    g = profiles(p_v1_check)

    root = args.output.resolve()
    cad, export = root / "cad" / p["version"], root / "export" / p["version"]
    cad.mkdir(parents=True, exist_ok=True)
    export.mkdir(parents=True, exist_ok=True)
    native_asm = cad / f"{ASSEMBLY}.SLDASM"
    require(not native_asm.exists(), f"V2 assembly already exists: {native_asm}")

    library_file = cad / "end_effector_materials.sldmat"
    materials = p["materials"]
    pad_material = f"{materials['pads']} - {materials['pad_grade']}"
    write_pad_library(library_file, pad_material, materials["pad_density_kg_m3"])

    with Session() as s, material_library(s, library_file):
        exe = Path(s.invoke(s.app, "GetExecutablePath"))
        std_db = (exe.parent if exe.is_file() else exe) / "lang" / materials["database"]
        require(std_db.is_file(), f"Missing SolidWorks material library: {std_db}")

        print("Building V2 custom redesigned parts...", flush=True)
        build_v2_flange(s, l, cad / "base_mount_flange.SLDPRT", export / "base_mount_flange.stl")
        build_v2_housing(s, l, cad / "base_housing.SLDPRT", export / "base_housing.stl")
        build_v2_link(s, l, "drive_link", cad / "drive_link.SLDPRT", export / "drive_link.stl")
        build_v2_link(s, l, "driven_link", cad / "driven_link.SLDPRT", export / "driven_link.stl")
        build_v2_finger(s, l, g, cad / "finger.SLDPRT", export / "finger.stl")

        print("Building V2 standard & drivetrain parts...", flush=True)
        build_v2_grip_pad(s, l, g, cad / "grip_pad.SLDPRT", export / "grip_pad.stl", library_file, pad_material)
        steel = materials["drivetrain_steel"]
        fasteners = p["drivetrain"]["fasteners"]
        build_shared_part(s, l, "sync_spur_gear_left", cad / "sync_spur_gear_left.SLDPRT",
                          export / "sync_spur_gear_left.stl", steel, "拉丝钢", build_gear, (l, l.gear_phases[0]), std_db)
        build_shared_part(s, l, "sync_spur_gear_right", cad / "sync_spur_gear_right.SLDPRT",
                          export / "sync_spur_gear_right.stl", steel, "拉丝钢", build_gear, (l, l.gear_phases[1]), std_db)
        build_shared_part(s, l, "bearing_688", cad / "bearing_688.SLDPRT",
                          export / "bearing_688.stl", steel, "拉丝钢", build_bearing, l, std_db)
        build_shared_part(s, l, "screw_m6", cad / "screw_m6.SLDPRT",
                          export / "screw_m6.stl", steel, "拉丝钢", build_screw, fasteners["flange"], std_db)
        build_shared_part(s, l, "screw_m3", cad / "screw_m3.SLDPRT",
                          export / "screw_m3.stl", steel, "拉丝钢", build_screw, fasteners["servo"], std_db)
        build_v2_pin_or_bushing(s, l, "pivot_pin", cad / "pivot_pin.SLDPRT", export / "pivot_pin.stl", "拉丝钢")
        build_v2_pin_or_bushing(s, l, "pivot_bushing", cad / "pivot_bushing.SLDPRT", export / "pivot_bushing.stl", "黄铜")
        ensure_servo(s, l, cad, export)

        # Apply dark matte appearance to servo_body without altering material
        servo_doc, _ = open_doc(s, cad / f"{SERVO_BODY}.SLDPRT", 1)
        try:
            set_appearance(s, servo_doc, "哑光黑胶")
            s.save(servo_doc, cad / f"{SERVO_BODY}.SLDPRT")
        finally:
            close_doc(s, servo_doc)

        specs = asset_specs(l)
        targets = target_poses(p)
        reference = component_poses(l, targets["Working"][0])
        with open_inputs(s, cad, specs) as inputs:
            mates = build_v2_assembly_doc(s, l, cad, inputs, reference, targets)

        doc, warning = reopen_assembly(s, native_asm)
        try:
            require(warning == 0, f"Assembly open warning: {warning}")
            print("Auditing reopened V2 assembly across all 3 configurations...", flush=True)
            poses, transforms = inspect_configurations(s, doc, l, cad, targets, mates)
            inputs = resolved_documents(s, doc, cad, specs)
            reports = measure_v2_parts(s, inputs, specs, export, p)
            mass = mass_baseline(s, doc, reports, reference)
            comparison = compute_v1_vs_v2_mass(mass)

            part_entries = []
            for name, (part, _) in reference.items():
                metadata = {**specs[part], "id": name, "part_id": part, "material": reports[part]["material"]}
                part_entries.append(manifest_entry(metadata, f"{part}.stl", transforms["Working"][name],
                                                   reports[part]["mass_kg"]))
            configurations = {
                name: dict(drive_angle_deg=rep["drive_angle_deg"], measured_gap_mm=rep["measured_gap_mm"],
                           transforms=transforms[name])
                for name, rep in poses.items()
            }
            manifest = dict(version="v2", mesh_units="mm", mesh_settings=p["mesh"],
                            transform_convention="row-major, local to assembly, translation mm",
                            default_configuration="Working", parts=part_entries, configurations=configurations,
                            assembly_mass_kg=mass["assembly_mass_kg"])
            check_manifest_v2(manifest, export)

            full_report = dict(
                version="v2",
                solidworks_revision=s.invoke(s.app, "RevisionNumber"),
                native_assembly=f"{ASSEMBLY}.SLDASM",
                assembly_open_warning_code=warning,
                assembly_component_count=len(reference),
                unique_part_count=len(specs),
                mate_count=len(mates),
                mesh_settings=p["mesh"],
                parts=reports,
                mass_baseline=mass,
                v1_vs_v2_mass_comparison=comparison,
                configurations=poses,
                flange_interface=dict(standard=p["interface"]["flange_standard"],
                                      bolt_pcd_mm=reports["base_mount_flange"]["bolt_pcd_mm"]),
            )
            write_json(cad / f"{ASSEMBLY}_verification.json", full_report)
            write_json(export / "manifest.json", manifest)
            print(json.dumps(comparison, ensure_ascii=False, indent=2), flush=True)
        finally:
            close_doc(s, doc)


if __name__ == "__main__":
    main()
