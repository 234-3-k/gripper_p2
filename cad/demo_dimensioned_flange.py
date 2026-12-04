"""Demonstrate fully defined parametric sketches with visible driving dimensions on base_mount_flange."""
import json
import math
from pathlib import Path

from PIL import Image

from build_flange import check_geometry
from pipeline import I4, NULL, PROJECT, Session, require, write_json

SW_INPUT_DIM_VAL_ON_CREATE = 10
SW_HIDE_SHOW_SKETCH_DIMENSIONS = 616
SW_FRONT_VIEW = 1
SW_ISO_VIEW = 7
SW_DIMENSION_DRIVING = 2
SW_CONSTRAINT_TYPE_FIXED = 17
SW_SEL_EXTSKETCHPOINTS = 25


def select_origin(s, doc, append=False):
    c = s.invoke
    ext = s.get(doc, "Extension")
    selmgr = s.get(doc, "SelectionManager")
    origin_feat = next(
        (f for f in s.features(doc) if c(f, "GetTypeName2") == "OriginProfileFeature"),
        None,
    )
    candidates = []
    if origin_feat is not None:
        origin_name = s.get(origin_feat, "Name")
        candidates.extend([f"Point1@{origin_name}", f"点1@{origin_name}"])
    candidates.extend(["Point1@Origin", ""])

    for name in candidates:
        if not append:
            c(doc, "ClearSelection2", True)
        if c(ext, "SelectByID2", name, "EXTSKETCHPOINT", 0.0, 0.0, 0.0, append, 0, NULL, 0):
            count = c(selmgr, "GetSelectedObjectCount2", -1)
            if count > 0 and c(selmgr, "GetSelectedObjectType3", count, -1) == SW_SEL_EXTSKETCHPOINTS:
                return True
    return False


def points_at(s, sketch, x_m, y_m, tol=1e-6):
    pts = s.invoke(sketch, "GetSketchPoints2") or []
    return [pt for pt in pts if math.hypot(s.get(pt, "X") - x_m, s.get(pt, "Y") - y_m) <= tol]


def diagnose_sketch(s, sketch):
    c = s.invoke
    pts = c(sketch, "GetSketchPoints2") or []
    segs = c(sketch, "GetSketchSegments") or []
    rm = s.get(sketch, "RelationManager")
    rels = c(rm, "GetRelations", 0) or []
    rel_types = [c(r, "GetRelationType") for r in rels]
    bad_segs = [
        (c(seg, "GetType"), bool(s.get(seg, "ConstructionGeometry")), s.get(seg, "Status"))
        for seg in segs
        if s.get(seg, "Status") != 3
    ]
    bad_pts = [
        (round(s.get(pt, "X") * 1000, 3), round(s.get(pt, "Y") * 1000, 3), s.get(pt, "Status"))
        for pt in pts
        if s.get(pt, "Status") != 3
    ]
    return (
        f"points={len(pts)}, relations={len(rels)}, rel_types={rel_types}, "
        f"unconstrained_segs={bad_segs}, unconstrained_pts={bad_pts}"
    )


def create_circle(s, sm, x_m, y_m, radius_m, *, construction=False):
    c = s.invoke
    seg = c(sm, "CreateCircleByRadius", x_m, y_m, 0.0, radius_m)
    require(seg, f"CreateCircleByRadius failed at ({x_m}, {y_m})")
    if construction:
        c(seg, "ConstructionGeometry", True, op="set")
    return seg


def create_centerline(s, sm, x1_m, y1_m, x2_m, y2_m):
    c = s.invoke
    seg = c(sm, "CreateCenterLine", x1_m, y1_m, 0.0, x2_m, y2_m, 0.0)
    require(seg, f"CreateCenterLine failed from ({x1_m}, {y1_m}) to ({x2_m}, {y2_m})")
    return seg


def constrain_group_coincident(s, doc, sketch, pts, label):
    require(len(pts) >= 1, f"{label}: no sketch point found")
    first_pt = pts[0]
    for idx, other_pt in enumerate(pts[1:], start=1):
        add_relation(
            s,
            doc,
            sketch,
            lambda a=first_pt, b=other_pt: (select_ent(s, a), select_ent(s, b, True)),
            "sgCOINCIDENT",
            f"{label}_{idx}",
        )
    return first_pt


def add_relation(s, doc, sketch, select_fn, constraint, label):
    c = s.invoke
    rm = s.get(sketch, "RelationManager")
    before = c(rm, "GetRelationsCount", 0)
    c(doc, "ClearSelection2", True)
    select_fn()
    c(doc, "SketchAddConstraints", constraint)
    c(doc, "ClearSelection2", True)
    after = c(rm, "GetRelationsCount", 0)
    require(after > before, f"Relation {label} ({constraint}) was not added: count stayed {before}")


def add_dim(s, doc, select_fn, x_m, y_m, expected_si, label):
    c = s.invoke
    c(doc, "ClearSelection2", True)
    select_fn()
    disp = c(doc, "AddDimension2", x_m, y_m, 0.0)
    require(disp, f"AddDimension2 failed for {label}")
    dim = c(disp, "GetDimension2", 0)
    require(dim, f"GetDimension2 failed for {label}")
    driven = s.get(dim, "DrivenState")
    require(driven == SW_DIMENSION_DRIVING, f"{label}: expected driving state 2, got {driven}")
    val = s.get(dim, "SystemValue")
    require(abs(val - expected_si) < 1e-6, f"{label}: expected {expected_si}, got {val}")
    c(doc, "ClearSelection2", True)
    return dim


def select_ent(s, entity, append=False):
    require(s.invoke(entity, "Select4", append, NULL), "Entity Select4 failed")


def capture_sketch_png(s, doc, out_png):
    c = s.invoke
    c(doc, "ClearSelection2", True)
    c(doc, "ShowNamedView2", "", SW_FRONT_VIEW)
    c(doc, "ViewZoomtofit2")
    tmp_bmp = out_png.with_suffix(".bmp")
    ok = c(doc, "SaveBMP", str(tmp_bmp), 1400, 1000)
    require(ok and tmp_bmp.is_file(), f"SaveBMP failed for {out_png}")
    try:
        with Image.open(tmp_bmp) as img:
            img.save(out_png, format="PNG")
    finally:
        if tmp_bmp.exists():
            tmp_bmp.unlink()


def extrude_active_sketch(s, doc, depth_mm, reverse=False):
    c = s.invoke
    c(doc, "ClearSelection2", True)
    fm = s.get(doc, "FeatureManager")
    feat = c(
        fm,
        "FeatureExtrusion2",
        True,
        False,
        reverse,
        0,
        0,
        depth_mm / 1000.0,
        0.0,
        False,
        False,
        False,
        False,
        0.0,
        0.0,
        False,
        False,
        False,
        False,
        True,
        True,
        True,
        0,
        0.0,
        False,
    )
    require(feat, "FeatureExtrusion2 failed")
    return feat


def audit_sketch_dimensions(s, doc):
    c = s.invoke
    details = {}
    seen = set()

    def visit(feat):
        name = s.get(feat, "Name")
        if name not in seen:
            seen.add(name)
            if c(feat, "GetTypeName2") == "ProfileFeature":
                sk = c(feat, "GetSpecificFeature2")
                status = c(sk, "GetConstrainedStatus")
                rm = s.get(sk, "RelationManager")
                rels = c(rm, "GetRelations", 0) or []
                fixed_count = sum(1 for r in rels if c(r, "GetRelationType") == SW_CONSTRAINT_TYPE_FIXED)
                dims = []
                disp = c(feat, "GetFirstDisplayDimension")
                while disp:
                    dim = c(disp, "GetDimension2", 0)
                    dims.append(
                        dict(
                            full_name=s.get(dim, "FullName"),
                            name=s.get(dim, "Name"),
                            system_value_si=s.get(dim, "SystemValue"),
                            driven_state=s.get(dim, "DrivenState"),
                            is_reference=bool(c(disp, "IsReferenceDim")),
                        )
                    )
                    disp = c(feat, "GetNextDisplayDimension", disp)
                details[name] = dict(
                    constrained_status=status,
                    relation_count=len(rels),
                    fixed_constraints=fixed_count,
                    dimension_count=len(dims),
                    dimensions=dims,
                )
        child = c(feat, "GetFirstSubFeature")
        while child:
            visit(child)
            child = c(child, "GetNextSubFeature")

    for feat in s.features(doc):
        visit(feat)
    return details


def build_sketch1(s, doc, plane, i, out_png):
    c = s.invoke
    sm = s.get(doc, "SketchManager")
    c(doc, "ClearSelection2", True)
    require(c(plane, "Select2", False, 0), "Select front plane for Sketch1")
    c(sm, "InsertSketch", True)
    sketch = s.get(sm, "ActiveSketch")

    outer_r = i["outer_d_mm"] / 2000.0
    bore_r = i["bore_d_mm"] / 2000.0
    pcd_r = i["pcd_mm"] / 2000.0
    pin_r = i["pin_d_mm"] / 2000.0
    bolt_r = i["clearance_d_mm"] / 2000.0

    pin_angle = math.radians(i["pin_phase_deg"])
    pin_x, pin_y = pcd_r * math.cos(pin_angle), pcd_r * math.sin(pin_angle)
    bolt_xy = []
    for j in range(i["bolt_count"]):
        ang = math.radians(i["bolt_phase_deg"] + j * 360.0 / i["bolt_count"])
        bolt_xy.append((pcd_r * math.cos(ang), pcd_r * math.sin(ang)))

    c(sm, "AddToDB", True, op="set")
    try:
        outer_seg = create_circle(s, sm, 0.0, 0.0, outer_r)
        bore_seg = create_circle(s, sm, 0.0, 0.0, bore_r)
        pcd_seg = create_circle(s, sm, 0.0, 0.0, pcd_r, construction=True)
        pin_seg = create_circle(s, sm, pin_x, pin_y, pin_r)
        bolt_segs = [create_circle(s, sm, bx, by, bolt_r) for bx, by in bolt_xy]

        cl_pin = create_centerline(s, sm, 0.0, 0.0, pin_x, pin_y)
        cl_d1 = create_centerline(s, sm, bolt_xy[0][0], bolt_xy[0][1], bolt_xy[2][0], bolt_xy[2][1])
        cl_d2 = create_centerline(s, sm, bolt_xy[1][0], bolt_xy[1][1], bolt_xy[3][0], bolt_xy[3][1])
    finally:
        c(sm, "AddToDB", False, op="set")

    # Geometric relations (zero sgFIXED)
    origin_pts = points_at(s, sketch, 0.0, 0.0)
    require(len(origin_pts) >= 1, "Sketch1: no center points found at origin")
    for idx, pt in enumerate(origin_pts):
        add_relation(
            s,
            doc,
            sketch,
            lambda p=pt: (require(select_origin(s, doc, False), "Origin"), select_ent(s, p, True)),
            "sgCOINCIDENT",
            f"origin_pt_{idx}",
        )

    pin_pt = constrain_group_coincident(s, doc, sketch, points_at(s, sketch, pin_x, pin_y), "pin_group")
    add_relation(s, doc, sketch, lambda: (select_ent(s, pin_pt), select_ent(s, pcd_seg, True)), "sgCOINCIDENT", "pin_on_pcd")
    add_relation(s, doc, sketch, lambda: select_ent(s, cl_pin), "sgVERTICAL2D", "cl_pin_vert")

    for idx, (bx, by) in enumerate(bolt_xy):
        bpt = constrain_group_coincident(s, doc, sketch, points_at(s, sketch, bx, by), f"bolt_{idx}_group")
        add_relation(s, doc, sketch, lambda p=bpt: (select_ent(s, p), select_ent(s, pcd_seg, True)), "sgCOINCIDENT", f"bolt_{idx}_on_pcd")

    add_relation(s, doc, sketch, lambda: (select_ent(s, origin_pts[0]), select_ent(s, cl_d1, True)), "sgCOINCIDENT", "d1_origin")
    add_relation(s, doc, sketch, lambda: (select_ent(s, origin_pts[0]), select_ent(s, cl_d2, True)), "sgCOINCIDENT", "d2_origin")

    for idx in range(1, len(bolt_segs)):
        add_relation(s, doc, sketch, lambda k=idx: (select_ent(s, bolt_segs[0]), select_ent(s, bolt_segs[k], True)), "sgSAMELENGTH", f"bolt_eq_{idx}")

    # Driving dimensions
    add_dim(s, doc, lambda: select_ent(s, outer_seg), 0.044, 0.032, i["outer_d_mm"] / 1000.0, "outer_d")
    add_dim(s, doc, lambda: select_ent(s, bore_seg), -0.018, -0.014, i["bore_d_mm"] / 1000.0, "bore_d")
    add_dim(s, doc, lambda: select_ent(s, pcd_seg), -0.044, 0.030, i["pcd_mm"] / 1000.0, "pcd_d")
    add_dim(s, doc, lambda: select_ent(s, pin_seg), 0.015, 0.044, i["pin_d_mm"] / 1000.0, "pin_d")
    add_dim(s, doc, lambda: select_ent(s, bolt_segs[0]), 0.044, 0.010, i["clearance_d_mm"] / 1000.0, "bolt_d")
    add_dim(s, doc, lambda: (select_ent(s, cl_pin), select_ent(s, cl_d1, True)), 0.008, 0.020, math.radians(45.0), "angle_45")
    add_dim(s, doc, lambda: (select_ent(s, cl_d1), select_ent(s, cl_d2, True)), 0.0, -0.020, math.radians(90.0), "angle_90")

    status = c(sketch, "GetConstrainedStatus")
    if status != 3:
        require(False, f"Sketch1 constrained status expected 3, got {status}; {diagnose_sketch(s, sketch)}")
    capture_sketch_png(s, doc, out_png)
    extrude_active_sketch(s, doc, i["plate_mm"], reverse=False)


def build_sketch2(s, doc, plane, i, out_png):
    c = s.invoke
    sm = s.get(doc, "SketchManager")
    c(doc, "ClearSelection2", True)
    require(c(plane, "Select2", False, 0), "Select front plane for Sketch2")
    c(sm, "InsertSketch", True)
    sketch = s.get(sm, "ActiveSketch")

    pilot_r = i["pilot_d_mm"] / 2000.0
    bore_r = i["bore_d_mm"] / 2000.0

    c(sm, "AddToDB", True, op="set")
    try:
        pilot_seg = create_circle(s, sm, 0.0, 0.0, pilot_r)
        bore_seg = create_circle(s, sm, 0.0, 0.0, bore_r)
    finally:
        c(sm, "AddToDB", False, op="set")

    origin_pts = points_at(s, sketch, 0.0, 0.0)
    require(len(origin_pts) >= 1, "Sketch2: no center points found at origin")
    for idx, pt in enumerate(origin_pts):
        add_relation(
            s,
            doc,
            sketch,
            lambda p=pt: (require(select_origin(s, doc, False), "Origin"), select_ent(s, p, True)),
            "sgCOINCIDENT",
            f"sketch2_origin_{idx}",
        )

    add_dim(s, doc, lambda: select_ent(s, pilot_seg), 0.026, 0.020, i["pilot_d_mm"] / 1000.0, "pilot_d")
    add_dim(s, doc, lambda: select_ent(s, bore_seg), -0.020, -0.016, i["bore_d_mm"] / 1000.0, "pilot_bore_d")

    status = c(sketch, "GetConstrainedStatus")
    if status != 3:
        require(False, f"Sketch2 constrained status expected 3, got {status}; {diagnose_sketch(s, sketch)}")
    capture_sketch_png(s, doc, out_png)
    extrude_active_sketch(s, doc, i["pilot_height_mm"], reverse=True)


def run_demo():
    p = json.loads((PROJECT / "params/v1/baseline.json").read_text(encoding="utf8"))
    i, part = p["interface"], p["part"]
    out_dir = Path(__file__).resolve().parent / "demo_dimensioned"
    out_dir.mkdir(parents=True, exist_ok=True)
    native = out_dir / "base_mount_flange_dim.SLDPRT"
    report_path = out_dir / "verification.json"
    sk1_png = out_dir / "sketch1_dimensions.png"
    sk2_png = out_dir / "sketch2_dimensions.png"

    with Session() as s:
        c = s.invoke
        old_input_dim = c(s.app, "GetUserPreferenceToggle", SW_INPUT_DIM_VAL_ON_CREATE)
        c(s.app, "SetUserPreferenceToggle", SW_INPUT_DIM_VAL_ON_CREATE, False)

        title = None
        try:
            template = c(s.app, "GetUserPreferenceStringValue", 8)
            doc = c(s.app, "NewDocument", template, 0, 0.0, 0.0)
            require(doc, f"NewDocument failed with {template}")
            title = c(doc, "GetTitle")
            ext = s.get(doc, "Extension")
            c(ext, "SetUserPreferenceToggle", SW_HIDE_SHOW_SKETCH_DIMENSIONS, 0, True)

            plane = next(f for f in s.features(doc) if c(f, "GetTypeName2") == "RefPlane")
            build_sketch1(s, doc, plane, i, sk1_png)
            build_sketch2(s, doc, plane, i, sk2_png)

            database = Path(c(s.app, "GetExecutablePath")).parent / "lang" / p["materials"]["database"]
            if not database.exists():
                database = Path(c(s.app, "GetExecutablePath")) / "lang" / p["materials"]["database"]
            require(database.is_file(), f"Material database not found: {database}")
            c(doc, "SetMaterialPropertyName2", "", str(database), p["materials"]["structural"])

            c(doc, "ShowNamedView2", "", SW_ISO_VIEW)
            c(doc, "ViewZoomtofit2")
            s.save(doc, native)

            title = c(doc, "GetTitle")
            c(s.app, "CloseDoc", title)
            title = None

            res = c(s.app, "OpenDoc6", str(native), 1, 1, "", I4, I4, outputs=True)
            require(res["value"] and not any(res["byref"].values()), f"OpenDoc6 failed: {res}")
            doc = res["value"]
            title = c(doc, "GetTitle")
            require(Path(c(doc, "GetPathName")).resolve() == native.resolve(), "Reopened path mismatch")

            report, bodies = s.audit(doc, part["solid_count"])
            report["bolt_pcd_mm"] = check_geometry(s, bodies[0], i)
            material = c(
                doc, "GetMaterialPropertyName2", "", {"variant": "VT_BYREF|VT_BSTR", "value": ""}, outputs=True
            )
            require(material["value"] == p["materials"]["structural"], str(material))
            report["material"] = material["value"]

            sketch_dims = audit_sketch_dimensions(s, doc)
            require(len(sketch_dims) == 2, f"Expected 2 sketches, got {list(sketch_dims)}")
            sk_names = list(sketch_dims.keys())
            for sk_name, expected_count in zip(sk_names, (7, 2)):
                info = sketch_dims[sk_name]
                require(info["constrained_status"] == 3, f"{sk_name} not fully defined")
                require(info["fixed_constraints"] == 0, f"{sk_name} still has sgFIXED: {info['fixed_constraints']}")
                require(
                    info["dimension_count"] == expected_count,
                    f"{sk_name}: expected {expected_count} dims, got {info['dimension_count']}",
                )
                for d in info["dimensions"]:
                    require(d["driven_state"] == SW_DIMENSION_DRIVING, f"Non-driving dim: {d}")
                    require(not d["is_reference"], f"Reference dim found: {d}")

            report["sketch_dimensions"] = sketch_dims
            report["native_path"] = str(native)
            report["screenshots"] = [str(sk1_png), str(sk2_png)]
            write_json(report_path, report)
            print(json.dumps(report, ensure_ascii=False, indent=2))
        finally:
            if title:
                c(s.app, "CloseDoc", title)
            c(s.app, "SetUserPreferenceToggle", SW_INPUT_DIM_VAL_ON_CREATE, old_input_dim)


if __name__ == "__main__":
    run_demo()
