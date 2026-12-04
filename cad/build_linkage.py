"""Build and verify the parallel four-bar parts through the sw_junior MCP."""
import argparse
import json
import math
import tempfile
from pathlib import Path

from build_flange import verify_motion
from pipeline import I4, NULL, PROJECT, Session, manifest_entry, require, write_json


PARTS = (
    ("drive_link", "自制结构件", "喷砂银铝"),
    ("driven_link", "自制结构件", "喷砂银铝"),
    ("pivot_pin", "标准件占位体", "拉丝钢"),
    ("pivot_bushing", "标准件占位体", "黄铜"),
)
GEOMETRY_TOL_MM = 1e-5
R8 = {"variant": "VT_BYREF|VT_R8", "value": 0.0}


def gear_holes(mount):
    return [(0, 0, mount["pilot_d_mm"])] + [
        (x, y, mount["bolt_clearance_d_mm"])
        for x, y in mount["bolt_centres_local_xy_mm"]
    ]


def link_holes(p, part_id):
    dimensions, linkage = p["dimensions"], p["linkage"]
    seat = linkage["pivot"]["seat_d_mm"]
    distal = (dimensions["link_length_mm"], 0, seat)
    if part_id == "drive_link":
        return gear_holes(linkage["gear_mount"]) + [distal]
    return [(0, 0, seat), distal]


def validate_baseline(p):
    d, linkage = p["dimensions"], p["linkage"]
    pivot, mount, pocket = linkage["pivot"], linkage["gear_mount"], linkage["pocket"]
    length, width, thickness = (d["link_length_mm"], d["link_width_mm"], d["link_thickness_mm"])
    overhang, radius = linkage["link_end_overhang_mm"], d["fillet_radius_mm"]
    require(0 < radius < min(width / 2, overhang), "Link outline radius")
    require(0 < pivot["pin_d_mm"] < pivot["bushing_id_mm"] < pivot["bushing_od_mm"]
            == pivot["seat_d_mm"] < width, "Nominal pin/bushing/seat fit")
    require(pivot["bushing_length_mm"] == thickness < pivot["pin_length_mm"], "Axial pivot stack")
    require(0 < 2 * pivot["pin_chamfer_mm"] < min(pivot["pin_d_mm"], pivot["pin_length_mm"]),
            "Pin chamfer")
    require(mount["mating_face_local_z_mm"] == 0, "Gear contact is on the sketch plane")
    require(linkage["driven_face_assembly_y_mm"] > mount["mating_face_assembly_y_mm"] + thickness,
            "Drive and driven link layers overlap")
    drive_holes = gear_holes(mount)
    require(len(drive_holes) == 3 and mount["bolt_thread"] == "M3"
            and 3 < mount["bolt_clearance_d_mm"], "Gear face fastener interface")
    gear_root = p["drivetrain"]["gear_module_mm"] * (p["drivetrain"]["gear_teeth"] / 2 - 1.25)
    require(all(math.hypot(x, y) + diameter / 2 < gear_root for x, y, diameter in drive_holes),
            "Gear mounting holes cross the standard full-depth tooth root")
    for part_id in ("drive_link", "driven_link"):
        holes = link_holes(p, part_id)
        for i, (x, y, diameter) in enumerate(holes):
            r = diameter / 2
            require(0 < r <= overhang - radius and abs(y) + r < width / 2
                    and 0 <= x <= length, f"{part_id}: hole outside profile")
            require(all(math.dist((x, y), (a, b)) > (diameter + size) / 2
                        for a, b, size in holes[:i]), f"{part_id}: intersecting holes")
    if d["pockets_enabled"]:
        x0, x1 = pocket["x_start_mm"], pocket["x_end_mm"]
        left_extent = max(x + diameter / 2 for x, _, diameter in drive_holes)
        require(left_extent < x0 < x1 < length - pivot["seat_d_mm"] / 2
                and 2 * radius < min(x1 - x0, pocket["width_mm"]) < width
                and pocket["width_mm"] < width and 0 < pocket["depth_mm"] < thickness,
                "Pocket must preserve both pivot regions and the web")


def rounded_rectangle(x0, x1, width, radius):
    y0, y1 = -width / 2, width / 2
    a, b, c, d = x0 + radius, x1 - radius, y0 + radius, y1 - radius
    return [
        ("CreateLine", (a, y0, 0, b, y0, 0)),
        ("CreateArc", (b, c, 0, b, y0, 0, x1, c, 0)),
        ("CreateLine", (x1, c, 0, x1, d, 0)),
        ("CreateArc", (b, d, 0, x1, d, 0, b, y1, 0)),
        ("CreateLine", (b, y1, 0, a, y1, 0)),
        ("CreateArc", (a, d, 0, a, y1, 0, x0, d, 0)),
        ("CreateLine", (x0, d, 0, x0, c, 0)),
        ("CreateArc", (a, c, 0, x0, c, 0, a, y0, 0)),
    ]


def start_profile(s, doc, plane, outline, holes):
    c = s.invoke
    c(doc, "ClearSelection2", True)
    require(c(plane, "Select2", False, 0), "Select front plane")
    sketch = s.get(doc, "SketchManager")
    c(sketch, "InsertSketch", True)
    c(sketch, "AddToDB", True, op="set")
    try:
        segments = []
        for method, coords in outline:
            args = [value / 1000 for value in coords]
            if method == "CreateArc":
                args.append(1)  # Counterclockwise.
            segments.append(c(sketch, method, *args))
        for x, y, diameter in holes:
            segments.append(c(sketch, "CreateCircleByRadius", x / 1000, y / 1000, 0., diameter / 2000))
        for segment in segments:
            require(segment and c(segment, "Select4", False, NULL), "Select profile segment")
            c(doc, "SketchAddConstraints", "sgFIXED")
    finally:
        c(sketch, "AddToDB", False, op="set")
        c(doc, "ClearSelection2", True)


def build_shape(s, doc, p, part_id):
    c = s.invoke
    fm = s.get(doc, "FeatureManager")
    plane = next(f for f in s.features(doc) if c(f, "GetTypeName2") == "RefPlane")
    d, linkage = p["dimensions"], p["linkage"]
    pivot, pocket = linkage["pivot"], linkage["pocket"]
    if part_id in ("drive_link", "driven_link"):
        length, width, depth = d["link_length_mm"], d["link_width_mm"], d["link_thickness_mm"]
        overhang, radius = linkage["link_end_overhang_mm"], d["fillet_radius_mm"]
        outline = rounded_rectangle(-overhang, length + overhang, width, radius)
        start_profile(s, doc, plane, outline, link_holes(p, part_id))
        boss = c(fm, "FeatureExtrusion2", True, False, False, 0, 0, depth / 1000, 0.,
                 False, False, False, False, 0., 0., False, False, False, False,
                 True, True, True, 0, 0., False)
        require(boss, "Link extrusion")
        c(boss, "Name", "Link with pivot and mounting bores", op="set")
        if d["pockets_enabled"]:
            outline = rounded_rectangle(pocket["x_start_mm"], pocket["x_end_mm"], pocket["width_mm"], radius)
            start_profile(s, doc, plane, outline, [])
            cut = c(fm, "FeatureCut4", True, False, True, 0, 0, pocket["depth_mm"] / 1000, 0.,
                    False, False, False, False, 0., 0., False, False, False, False,
                    False, False, False, False, False, False, 0, 0., False, False)
            require(cut, "Pocket cut")
            c(cut, "Name", "Lightweight pocket", op="set")
    elif part_id == "pivot_pin":
        s.extrude_circles(doc, plane, [(0, 0, pivot["pin_d_mm"])], pivot["pin_length_mm"])
        body, = c(doc, "GetBodies2", 0, False)
        edges = [edge for edge in c(body, "GetEdges") if c(c(edge, "GetCurve"), "IsCircle")]
        require(len(edges) == 2, "Pin end edges")
        for edge in edges:
            require(c(edge, "Select4", True, NULL), "Select pin end edge")
        chamfer = c(fm, "InsertFeatureChamfer", 0, 1, pivot["pin_chamfer_mm"] / 1000,
                    math.pi / 4, 0., 0., 0., 0.)
        require(chamfer, "Pin end chamfer")
        c(chamfer, "Name", "Pin end chamfers", op="set")
    else:
        s.extrude_circles(doc, plane, [(0, 0, pivot["bushing_od_mm"]), (0, 0, pivot["bushing_id_mm"])],
                          pivot["bushing_length_mm"])


def measure_body(s, body):
    c = s.invoke
    bounds = [[], []]
    for row, sign in zip(bounds, (-1., 1.)):
        for axis in range(3):
            direction = [sign if i == axis else 0. for i in range(3)]
            point = c(body, "GetExtremePoint", *direction, R8, R8, R8, outputs=True)
            require(point["value"], f"No body extent in direction {direction}")
            row.append(1000 * point["byref"][str(3 + axis)])
    cylinders, cones = [], 0
    for face in c(body, "GetFaces"):
        surface = c(face, "GetSurface")
        if c(surface, "IsCylinder"):
            x, y, _, dx, dy, dz, radius = s.get(surface, "CylinderParams")
            require(math.isclose(abs(dz), 1., abs_tol=1e-9), f"Unexpected cylinder axis {(dx, dy, dz)}")
            cylinders.append((x * 1000, y * 1000, radius * 2000))
        elif c(surface, "IsCone"):
            cones += 1
    return bounds, cylinders, cones


def verify_geometry(s, doc, body, p, part_id):
    d, linkage = p["dimensions"], p["linkage"]
    pivot, pocket = linkage["pivot"], linkage["pocket"]
    bounds, cylinders, cones = measure_body(s, body)
    result = {"body_bounds_mm": bounds, "cylinder_axes_xy_d_mm": cylinders, "conical_faces": cones}
    if part_id in ("drive_link", "driven_link"):
        length, width, depth = d["link_length_mm"], d["link_width_mm"], d["link_thickness_mm"]
        end, radius = linkage["link_end_overhang_mm"], d["fillet_radius_mm"]
        expected_bounds = [[-end, -width / 2, 0], [length + end, width / 2, depth]]
        holes = link_holes(p, part_id)
        corners = lambda x0, x1, w: [(x, y, 2 * radius) for x in (x0 + radius, x1 - radius)
                                    for y in (-w / 2 + radius, w / 2 - radius)]
        expected = holes + corners(-end, length + end, width)
        corner_area = (4 - math.pi) * radius**2
        volume = ((length + 2 * end) * width - corner_area
                  - sum(math.pi * (diameter / 2)**2 for _, _, diameter in holes)) * depth
        if d["pockets_enabled"]:
            x0, x1, w = pocket["x_start_mm"], pocket["x_end_mm"], pocket["width_mm"]
            volume -= ((x1 - x0) * w - corner_area) * pocket["depth_mm"]
            expected += corners(x0, x1, w)
    else:
        pin = part_id == "pivot_pin"
        outer = pivot["pin_d_mm"] if pin else pivot["bushing_od_mm"]
        depth = pivot["pin_length_mm"] if pin else pivot["bushing_length_mm"]
        expected = [(0, 0, outer)]
        expected_bounds = [[-outer / 2, -outer / 2, 0], [outer / 2, outer / 2, depth]]
        volume = math.pi * (outer / 2)**2 * depth
        if pin:
            chamfer = pivot["pin_chamfer_mm"]
            volume -= 2 * math.pi * chamfer**2 * (outer / 2 - chamfer / 3)
        else:
            inner = pivot["bushing_id_mm"]
            expected.append((0, 0, inner))
            volume -= math.pi * (inner / 2)**2 * depth
    require(all(math.dist(actual, target) < GEOMETRY_TOL_MM for actual, target in zip(bounds, expected_bounds)),
            f"{part_id}: bounds {bounds}")
    require(len(cylinders) == len(expected) and
            all(sum(math.dist(actual, target) < GEOMETRY_TOL_MM for actual in cylinders) == 1 for target in expected),
            f"{part_id}: cylinder dimensions {cylinders}")
    require(cones == (2 if part_id == "pivot_pin" else 0), f"{part_id}: chamfer faces {cones}")
    actual_volume = s.get(s.invoke(s.get(doc, "Extension"), "CreateMassProperty"), "Volume") * 1e9
    require(math.isclose(actual_volume, volume, rel_tol=1e-7), f"{part_id}: volume {actual_volume} vs {volume}")
    result["volume_mm3"] = actual_volume
    if part_id in ("drive_link", "driven_link"):
        centres = [(x, y) for x, y, diameter in cylinders
                   if any(math.dist((x, y, diameter), hole) < GEOMETRY_TOL_MM for hole in (holes[0], holes[-1]))]
        result["pivot_center_distance_mm"] = math.dist(*centres)
        result["pockets_enabled"] = d["pockets_enabled"]
    return result, expected_bounds


def build(s, p, part_id, native, mesh):
    c = s.invoke
    template = c(s.app, "GetUserPreferenceStringValue", 8)
    doc = c(s.app, "NewDocument", template, 0, 0., 0.)
    require(doc, f"New part from {template}")
    title = c(doc, "GetTitle")
    try:
        build_shape(s, doc, p, part_id)
        pivot = p["linkage"]["pivot"]
        material = {"pivot_pin": pivot["pin_material_library_name"],
                    "pivot_bushing": pivot["bushing_material_library_name"]}.get(
                        part_id, p["materials"]["structural"])
        database_name = (pivot["bushing_material_database"] if part_id == "pivot_bushing"
                         else p["materials"]["database"])
        database = Path(c(s.app, "GetExecutablePath")) / "lang" / database_name
        require(database.is_file(), f"Material database {database}")
        c(doc, "SetMaterialPropertyName2", "", str(database), material)

        def inspect(model):
            report, bodies = s.audit(model, 1)
            name = c(model, "GetMaterialPropertyName2", "", {"variant": "VT_BYREF|VT_BSTR", "value": ""})
            require(name == material, f"{part_id}: material {name}, expected {material}")
            geometry, bounds = verify_geometry(s, model, bodies[0], p, part_id)
            return dict(report, material=name, **geometry), bounds

        inspect(doc)
        c(doc, "ShowNamedView2", "", 7)
        c(doc, "ViewZoomtofit2")
        s.save(doc, native)
        title = c(doc, "GetTitle")
        c(s.app, "CloseDoc", title)
        title = None
        opened = c(s.app, "OpenDoc6", str(native), 1, 1, "", I4, I4, outputs=True)
        require(opened["value"] and not any(opened["byref"].values()), f"{part_id}: {opened}")
        doc = opened["value"]
        opened_path = Path(c(doc, "GetPathName")).resolve()
        require(opened_path == native.resolve(), f"Unexpected reopened path {opened_path}")
        title = c(doc, "GetTitle")
        report, bounds = inspect(doc)
        report["mesh"] = s.mesh(doc, mesh, p["mesh"])
        require(all(abs(a - b) <= 2 * p["mesh"]["chord_mm"]
                    for row, target in zip(report["mesh"]["bounds_mm"], bounds) for a, b in zip(row, target)),
                f"{part_id}: STL bounds {report['mesh']['bounds_mm']}")
        return report
    finally:
        if title:
            c(s.app, "CloseDoc", title)


def neutral_transforms(p, poses):
    linkage = p["linkage"]
    drive_y = linkage["gear_mount"]["mating_face_assembly_y_mm"]
    driven_y = linkage["driven_face_assembly_y_mm"]
    pivot = linkage["pivot"]
    a, b, c, _ = next(item for item in poses["poses"] if item["angle_deg"] == 0)["sides"][1]["pins_xz_mm"]

    def transform(xz, y):
        x, z = xz
        return [[0, 1, 0, x], [0, 0, 1, y], [1, 0, 0, z], [0, 0, 0, 1]]

    return {
        "drive_link": transform(a, drive_y),
        "driven_link": transform(b, driven_y),
        "pivot_pin": transform(c, drive_y + pivot["bushing_length_mm"] - pivot["pin_length_mm"]),
        "pivot_bushing": transform(c, drive_y),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", type=Path, default=PROJECT / "params/v1/baseline.json")
    parser.add_argument("--output", type=Path, default=PROJECT)
    args = parser.parse_args()
    p = json.loads(args.baseline.read_text(encoding="utf8"))
    validate_baseline(p)
    poses = verify_motion(p)
    transforms = neutral_transforms(p, poses)
    version, root = p["version"], args.output.resolve()
    require(version != "v1" or not p["dimensions"]["pockets_enabled"], "V1 requires solid links")
    cad, export = root / "cad" / version, root / "export" / version
    manifest_path = export / "manifest.json"
    report_path = cad / "linkage-verification.json"
    files = [path for part_id, _, _ in PARTS for path in (cad / f"{part_id}.SLDPRT", export / f"{part_id}.stl")]
    files.append(report_path)
    require(not any(path.exists() for path in files), "Linkage files already exist. Use --output to build a copy.")
    root.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=root, prefix=".linkage-") as staging:
        temp = Path(staging)
        reports, entries = {}, []
        with Session() as session:
            revision = session.invoke(session.app, "RevisionNumber")
            for part_id, category, material_class in PARTS:
                native, mesh = temp / f"{part_id}.SLDPRT", temp / f"{part_id}.stl"
                reports[part_id] = build(session, p, part_id, native, mesh)
                part = dict(id=part_id, category=category, material_class=material_class, solid_count=1)
                entries.append(manifest_entry(part, mesh.name, transforms[part_id], reports[part_id]["mass_kg"]))
        write_json(temp / report_path.name, dict(
            version=version, solidworks_revision=revision, mesh_settings=p["mesh"],
            linkage=p["linkage"], nominal_pivot_running_clearance_mm=round(
                p["linkage"]["pivot"]["bushing_id_mm"] - p["linkage"]["pivot"]["pin_d_mm"], 8),
            manifest_placement="Representative right-side parts at 0 degrees. Local +Z along assembly +Y.",
            parts=reports))
        convention = "row-major, local to assembly, translation mm"
        existing = json.loads(manifest_path.read_text(encoding="utf8")) if manifest_path.exists() else {
            "version": version, "mesh_units": "mm", "transform_convention": convention, "parts": []}
        require((existing["version"], existing["mesh_units"], existing["transform_convention"])
                == (version, "mm", convention), "Incompatible existing manifest")
        ids = [part["id"] for part in existing["parts"] + entries]
        require(len(ids) == len(set(ids)), "Duplicate part IDs in manifest")
        existing["parts"].extend(entries)
        write_json(temp / manifest_path.name, existing)
        published = []
        try:
            for path in files:
                path.parent.mkdir(parents=True, exist_ok=True)
                (temp / path.name).rename(path)
                published.append(path)
            (temp / manifest_path.name).replace(manifest_path)
        except OSError:
            for path in reversed(published):
                path.unlink()
            raise
    print(json.dumps(reports, ensure_ascii=True))


if __name__ == "__main__":
    main()
