"""Build the V1 finger and grip pad through sw_junior. Use --output for a replay."""
import argparse
import json
import math
import tempfile
import xml.etree.ElementTree as ET
from collections import Counter
from contextlib import contextmanager
from pathlib import Path

from build_flange import verify_motion
from pipeline import I4, NULL, PROJECT, Session, manifest_entry, require, write_json

MID_PLANE = 6
START_OFFSET = 3
MATERIAL_DATABASE_FOLDERS = 28
MODEL_TOL_MM = 1e-5
DOUBLE_REF = {"variant": "VT_BYREF|VT_R8", "value": 0.0}
STRING_REF = {"variant": "VT_BYREF|VT_BSTR", "value": ""}
FINGER = {"id": "finger", "category": "自制结构件", "material_class": "枪灰阳极铝", "solid_count": 1}
PAD = {"id": "grip_pad", "category": "自制结构件", "material_class": "哑光黑胶", "solid_count": 1}


def profiles(p):
    d, linkage = p["dimensions"], p["linkage"]
    f, pin = d["finger_geometry"], linkage["pivot"]
    pitch = d["pivot_spacing_vertical_mm"]
    tip = pitch + d["tip_above_upper_pin_mm"]
    left, right, bottom = (f[key] for key in ("inner_x_mm", "outer_x_mm", "lower_z_mm"))
    chamfer = f["profile_chamfer_mm"]
    end_radius = math.hypot(d["link_width_mm"] / 2, linkage["link_end_overhang_mm"])
    # The bound also covers a square-cornered link end throughout the sweep.
    fork_top = pitch + end_radius + f["fork_radial_clearance_mm"]
    fork_width = d["link_thickness_mm"] + 2 * f["fork_side_clearance_mm"]
    layers = [linkage["gear_mount"]["mating_face_assembly_y_mm"], linkage["driven_face_assembly_y_mm"]]
    layer_offset = (layers[1] - layers[0]) / 2
    assembly_y = layers[0] + d["link_thickness_mm"] / 2 + layer_offset
    web = 2 * layer_offset - fork_width
    pin_stop = f["pin_to_adjacent_slot_clearance_mm"]
    pin_inner_end = web / 2 - pin_stop
    width = 2 * (pin["pin_length_mm"] - pin_inner_end)
    seat_lo, seat_hi = (pitch + z for z in f["pad_seat_z_above_upper_pin_mm"])
    seat_x = left + f["pad_seat_depth_mm"]
    contact_x = -d["finger_pad_inset_mm"]
    pad_back = seat_x - f["pad_bondline_mm"]
    pad_lo = seat_lo + f["pad_stop_clearance_mm"]
    pad_hi = seat_hi - f["pad_stop_clearance_mm"]
    pad_width = f["pad_width_mm"]
    groove_count = f["pad_groove_count"]
    groove_width, groove_depth = f["pad_groove_width_mm"], f["pad_groove_depth_mm"]
    pin_d = pin["pin_d_mm"]
    require(p["version"] == "v1" and d["pockets_enabled"] is False, "Expected solid V1 baseline")
    require(0 < pin_d < pin["bushing_id_mm"] < pin["bushing_od_mm"], "Pin and bushing fit")
    require(0 < pin["bushing_length_mm"] <= d["link_thickness_mm"] < fork_width < 2 * layer_offset,
            "The two fork slots must clear their link layers and leave a web")
    require(0 < pin_stop and pin_stop + pin["pin_chamfer_mm"] < web
            and width / 2 > layer_offset + fork_width / 2, "Pin bearing engagement and separation")
    require(pin_d / 2 < min(-left, right, -bottom, pitch / 2), "Hinge bore edge distance")
    require(0 < chamfer < min(-bottom, (right - left) / 2) and 0 < f["fork_radial_clearance_mm"],
            "Finger outline or fork clearance")
    require(bottom < fork_top < seat_lo < pad_lo < pad_hi < seat_hi < tip, "Pad stops and fork relief")
    require(contact_x < left < pad_back < seat_x < right and 0 < pad_width <= width, "Pad seat fit")
    require(isinstance(groove_count, int) and groove_count > 0 and 0 < groove_depth < pad_back - contact_x,
            "Grip groove depth or count")
    groove_pitch = (pad_hi - pad_lo) / (groove_count + 1)
    require(0 < groove_width < groove_pitch, "Grip groove spacing")
    pocket = f["pocket_envelope"]
    pocket_lo, pocket_hi = (pitch + z for z in pocket["z_above_upper_pin_mm"])
    require(fork_top < pocket_lo < pocket_hi < tip - chamfer and 0 < pocket["width_mm"] < width
            and 0 < pocket["depth_from_outer_face_mm"] < right - seat_x, "Reserved lightening pocket envelope")

    finger = [(left + chamfer, bottom), (right - chamfer, bottom), (right, bottom + chamfer),
              (right, tip - chamfer), (right - chamfer, tip), (left, tip), (left, seat_hi),
              (seat_x, seat_hi), (seat_x, seat_lo), (left, seat_lo), (left, bottom + chamfer)]
    fork = [(left - 1, bottom - 1), (right + 1, bottom - 1), (right + 1, fork_top), (left - 1, fork_top)]
    pad = [(contact_x, pad_lo)]
    for index in range(1, groove_count + 1):
        center = pad_lo + index * groove_pitch
        pad.extend([(contact_x, center - groove_width / 2),
                    (contact_x + groove_depth, center - groove_width / 4),
                    (contact_x + groove_depth, center + groove_width / 4),
                    (contact_x, center + groove_width / 2)])
    pad.extend([(contact_x, pad_hi), (pad_back, pad_hi), (pad_back, pad_lo)])
    return {
        "finger": finger, "pad": pad, "fork": fork, "pitch": pitch, "pin_d": pin_d,
        "finger_width": width, "pad_width": pad_width, "fork_width": fork_width, "fork_top": fork_top,
        "fork_offset": layer_offset, "fork_web": web, "assembly_y": assembly_y,
        "pin_inner_end": pin_inner_end, "link_faces_y_mm": layers,
        "seat_x": seat_x, "seat_lo": seat_lo, "seat_hi": seat_hi, "contact_x": contact_x,
        "pad_lo": pad_lo, "pad_hi": pad_hi, "pad_back": pad_back, "groove_count": groove_count,
        "groove_width": groove_width, "groove_floor": contact_x + groove_depth,
    }


def sketch(s, doc, plane, points, circles=()):
    c = s.invoke
    manager = s.get(doc, "SketchManager")
    c(doc, "ClearSelection2", True)
    require(c(plane, "Select2", False, 0), "Select front plane")
    c(manager, "InsertSketch", True)
    c(manager, "AddToDB", True, op="set")
    try:
        segments = [c(manager, "CreateLine", x / 1000, y / 1000, 0., x2 / 1000, y2 / 1000, 0.)
                    for (x, y), (x2, y2) in zip(points, points[1:] + points[:1])]
        segments.extend(c(manager, "CreateCircleByRadius", x / 1000, y / 1000, 0., dia / 2000)
                        for x, y, dia in circles)
        for segment in segments:
            require(segment and c(segment, "Select4", False, NULL), "Select sketch entity")
            c(doc, "SketchAddConstraints", "sgFIXED")
    finally:
        c(manager, "AddToDB", False, op="set")
        c(doc, "ClearSelection2", True)


def model(s, doc, g, part):
    c = s.invoke
    front = next(f for f in s.features(doc) if c(f, "GetTypeName2") == "RefPlane")
    fm = s.get(doc, "FeatureManager")
    is_finger = part == FINGER
    holes = [(0, height, g["pin_d"]) for height in (0, g["pitch"])] if is_finger else ()
    sketch(s, doc, front, g["finger" if is_finger else "pad"], holes)
    width = g["finger_width" if is_finger else "pad_width"]
    boss = c(fm, "FeatureExtrusion2", True, False, False, MID_PLANE, 0, width / 1000, 0.,
             False, False, False, False, 0., 0., False, False, False, False,
             True, True, True, 0, 0., False)
    require(boss, "Midplane boss extrusion failed")
    c(boss, "Name", "Solid finger with hinge bores and pad seat" if is_finger else "Grip pad with tread grooves", op="set")
    if is_finger:
        for sign, name in [(-1, "Negative offset fork slot"), (1, "Positive offset fork slot")]:
            sketch(s, doc, front, g["fork"])
            cut = c(fm, "FeatureCut3", True, False, False, MID_PLANE, 0, g["fork_width"] / 1000, 0.,
                    False, False, False, False, 0., 0., False, False, False, False, False,
                    True, True, False, False, False, START_OFFSET, g["fork_offset"] / 1000, sign < 0)
            require(cut, f"{name} failed")
            c(cut, "Name", name, op="set")


def solid_bounds(s, body):
    bounds = []
    for sign in [-1., 1.]:
        corner = []
        for axis in range(3):
            direction = [0., 0., 0.]
            direction[axis] = sign
            r = s.invoke(body, "GetExtremePoint", *direction, *[DOUBLE_REF] * 3, outputs=True)
            require(r["value"], "Cannot measure body bounds")
            corner.append(1000 * r["byref"][str(axis + 3)])
        bounds.append(corner)
    return bounds


def inspect(s, doc, g, part, material, density):
    c = s.invoke
    report, (body,) = s.audit(doc, part["solid_count"])
    is_finger = part == FINGER
    profile, width = (g["finger"], g["finger_width"]) if is_finger else (g["pad"], g["pad_width"])
    x, y = zip(*profile)
    measured = solid_bounds(s, body)
    expected = [[min(x), min(y), -width / 2], [max(x), max(y), width / 2]]
    require(all(math.dist(a, b) < MODEL_TOL_MM for a, b in zip(measured, expected)), f"Body bounds: {measured}")
    planes, cylinders = [], []
    for face in c(body, "GetFaces"):
        surface = c(face, "GetSurface")
        area = c(face, "GetArea") * 1e6
        if c(surface, "IsPlane"):
            nx, ny, nz, px, py, pz = s.get(surface, "PlaneParams")
            planes.append(((nx, ny, nz), (1000 * px, 1000 * py, 1000 * pz), area))
        if c(surface, "IsCylinder"):
            x, y, _, _, _, dz, radius = s.get(surface, "CylinderParams")
            require(abs(abs(dz) - 1) < MODEL_TOL_MM, "Bore must run along local Z")
            cylinders.append(tuple(round(v, 6) for v in (1000 * x, 1000 * y, 2000 * radius,
                                                          area / (2000 * math.pi * radius))))

    def areas_at(axis, value):
        return [area for normal, point, area in planes if abs(abs(normal[axis]) - 1) < MODEL_TOL_MM
                and abs(point[axis] - value) < MODEL_TOL_MM]

    if is_finger:
        cheek = width / 2 - g["fork_offset"] - g["fork_width"] / 2
        bores = Counter((0, height, g["pin_d"], round(depth, 6)) for height in (0, g["pitch"])
                        for depth in (cheek, g["fork_web"], cheek))
        require(Counter(cylinders) == bores, f"Unexpected hinge bore geometry: {cylinders}")
        for center in [-g["fork_offset"], g["fork_offset"]]:
            for z in [center - g["fork_width"] / 2, center + g["fork_width"] / 2]:
                require(areas_at(2, z), "Missing fork seating face")
        require(len(areas_at(1, g["fork_top"])) == 2, "Missing fork relief above upper bore")
        (seat_area,) = areas_at(0, g["seat_x"])
        require(math.isclose(seat_area, width * (g["seat_hi"] - g["seat_lo"]), abs_tol=1e-3), "Pad seat area")
        for height in [g["seat_lo"], g["seat_hi"]]:
            require(areas_at(1, height), "Missing pad stop face")
        report.update(hinge_bores_local_mm=sorted(cylinders), pivot_pitch_mm=g["pitch"],
                      fork_width_mm=g["fork_width"], fork_top_mm=g["fork_top"], fork_web_mm=g["fork_web"],
                      pad_seat_area_mm2=seat_area,
                      pad_seat_x_mm=g["seat_x"], pad_stop_heights_mm=[g["seat_lo"], g["seat_hi"]])
    else:
        land_areas = areas_at(0, g["contact_x"])
        expected_area = width * (g["pad_hi"] - g["pad_lo"] - g["groove_count"] * g["groove_width"])
        require(len(land_areas) == g["groove_count"] + 1 and len(areas_at(0, g["groove_floor"])) == g["groove_count"]
                and math.isclose(sum(land_areas), expected_area, abs_tol=1e-3), "Pad contact lands or grooves")
        report.update(contact_plane_x_mm=measured[0][0], contact_area_mm2=sum(land_areas), groove_count=g["groove_count"])
    assigned = c(doc, "GetMaterialPropertyName2", "", STRING_REF, outputs=True)
    require(assigned["value"] == material, f"Material assignment: {assigned}")
    mass_property = c(s.get(doc, "Extension"), "CreateMassProperty")
    actual_density = report["mass_kg"] / s.get(mass_property, "Volume")
    require(math.isclose(actual_density, density, rel_tol=1e-5), f"Material density: {actual_density}")
    report.update(material=material, density_kg_m3=actual_density, bounds_mm=measured)
    return report


def open_part(s, file):
    c = s.invoke
    existing = c(s.app, "GetOpenDocumentByName", str(file))
    require(not existing, f"File is already open: {file}")
    result = c(s.app, "OpenDoc6", str(file), 1, 1, "", I4, I4, outputs=True)
    require(result["value"] and not any(result["byref"].values()), str(result))
    doc = result["value"]
    require(Path(c(doc, "GetPathName")).resolve() == file.resolve(), f"Opened unexpected document: {file}")
    return doc


def build(s, p, g, part, native, mesh, database, material, density):
    c = s.invoke
    template = c(s.app, "GetUserPreferenceStringValue", 8)
    doc = c(s.app, "NewDocument", template, 0, 0., 0.)
    require(doc, f"Could not create a part from {template}")
    try:
        model(s, doc, g, part)
        c(doc, "SetMaterialPropertyName2", "", str(database), material)
        inspect(s, doc, g, part, material, density)
        c(doc, "ShowNamedView2", "", 7)
        c(doc, "ViewZoomtofit2")
        s.save(doc, native)
    finally:
        c(s.app, "CloseDoc", c(doc, "GetTitle"))
    doc = open_part(s, native)
    try:
        report = inspect(s, doc, g, part, material, density)
        report["mesh"] = s.mesh(doc, mesh, p["mesh"])
        require(all(abs(actual - expected) <= 2 * p["mesh"]["chord_mm"]
                    for a, b in zip(report["mesh"]["bounds_mm"], report["bounds_mm"])
                    for actual, expected in zip(a, b)),
                f"{part['id']} STL bounds {report['mesh']['bounds_mm']} differ from solid {report['bounds_mm']}")
        return report
    finally:
        c(s.app, "CloseDoc", c(doc, "GetTitle"))


def write_pad_library(path, material, density):
    root = ET.Element("mstns:materials", {"xmlns:mstns": "http://www.solidworks.com/sldmaterials", "version": "2008.03"})
    classification = ET.SubElement(root, "classification", {"name": "Thermoplastic elastomer"})
    entry = ET.SubElement(classification, "material", {"name": material, "matid": "1", "envdata": "0"})
    properties = ET.SubElement(entry, "physicalproperties")
    ET.SubElement(properties, "DENS", {"displayname": "Mass density", "value": str(density)})
    ET.SubElement(entry, "swatchcolor", {"RGB": "222222"})
    ET.indent(root)
    ET.ElementTree(root).write(path, encoding="utf-16", xml_declaration=True)


@contextmanager
def material_library(s, path):
    c = s.invoke
    current = c(s.app, "GetUserPreferenceStringValue", MATERIAL_DATABASE_FOLDERS)
    folders = current.split(";") if current else []
    register = str(path.parent).casefold() not in {folder.casefold() for folder in folders}
    if register:
        folders.append(str(path.parent))
        require(c(s.app, "SetUserPreferenceStringValue", MATERIAL_DATABASE_FOLDERS, ";".join(folders)),
                "Cannot register the TPU material library")
    try:
        databases = c(s.app, "GetMaterialDatabases")
        require(str(path).casefold() in {value.casefold() for value in databases}, f"Missing TPU material library: {path}")
        yield
    finally:
        if register:
            require(c(s.app, "SetUserPreferenceStringValue", MATERIAL_DATABASE_FOLDERS, current),
                    "Cannot restore original material database folders")


def placement(p, g, reports):
    motion = verify_motion(p)
    pad_x = reports[PAD["id"]]["contact_plane_x_mm"]
    entries = []
    for pose in motion["poses"]:
        contact = []
        for side, sign, linkage in zip(("left", "right"), (-1, 1), pose["sides"]):
            lower, upper = linkage["pins_xz_mm"][2:]
            require(abs((upper[1] - lower[1]) - reports[FINGER["id"]]["pivot_pitch_mm"]) < MODEL_TOL_MM,
                    "Measured finger pitch does not match linkage output")
            contact.append(lower[0] + sign * pad_x)
            require(sign * lower[0] + reports[FINGER["id"]]["bounds_mm"][0][0] > 0, "Opposed fingers overlap")
            if pose["angle_deg"] == 0:
                transform = [[sign, 0, 0, lower[0]], [0, 0, -sign, g["assembly_y"]], [0, 1, 0, lower[1]], [0, 0, 0, 1]]
                for part in [FINGER, PAD]:
                    entry = {**part, "id": f"{part['id']}_{side}"}
                    entries.append(manifest_entry(entry, part["id"] + ".stl", transform, reports[part["id"]]["mass_kg"]))
        gap = contact[1] - contact[0]
        require(abs(gap - pose["gap_mm"]) < MODEL_TOL_MM and abs(sum(contact)) < MODEL_TOL_MM, "Grip gap or centering")
        pose["native_pad_gap_mm"] = round(gap, 8) + 0.0
    return motion, entries


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=PROJECT)
    args = parser.parse_args()
    p = json.loads((PROJECT / "params/v1/baseline.json").read_text(encoding="utf8"))
    g = profiles(p)
    root = args.output.resolve()
    cad, export = (root / subfolder / p["version"] for subfolder in ("cad", "export"))
    report_file = cad / "end_effector_verification.json"
    library_file = cad / "end_effector_materials.sldmat"
    manifest_file = export / "manifest.json"
    paths = {part["id"]: (cad / (part["id"] + ".SLDPRT"), export / (part["id"] + ".stl")) for part in (FINGER, PAD)}
    targets = [library_file, report_file, *(path for pair in paths.values() for path in pair)]
    require(not any(path.exists() for path in targets), "Output exists. Use --output for a separate build.")
    cad.mkdir(parents=True, exist_ok=True)
    export.mkdir(parents=True, exist_ok=True)
    materials = p["materials"]
    pad_material = f"{materials['pads']} - {materials['pad_grade']}"
    write_pad_library(library_file, pad_material, materials["pad_density_kg_m3"])
    published = [library_file]
    try:
        with (tempfile.TemporaryDirectory(dir=root, prefix=".end-effector-") as folder,
              Session() as s, material_library(s, library_file)):
            stage = Path(folder)
            exe = Path(s.invoke(s.app, "GetExecutablePath"))
            standard_db = (exe.parent if exe.is_file() else exe) / "lang" / materials["database"]
            require(standard_db.is_file(), f"Missing SolidWorks material library: {standard_db}")
            inputs = [(FINGER, standard_db, materials["structural"], materials["density_kg_m3"]),
                      (PAD, library_file, pad_material, materials["pad_density_kg_m3"])]
            reports = {}
            for part, database, material, density in inputs:
                native, mesh = paths[part["id"]]
                reports[part["id"]] = build(s, p, g, part, stage / native.name, stage / mesh.name, database, material, density)
                for file in [native, mesh]:
                    (stage / file.name).rename(file)
                    published.append(file)
                doc = open_part(s, native)
                try:
                    final = inspect(s, doc, g, part, material, density)
                    require(final["bounds_mm"] == reports[part["id"]]["bounds_mm"], "Final native solid changed")
                finally:
                    s.invoke(s.app, "CloseDoc", s.invoke(doc, "GetTitle"))

            motion, entries = placement(p, g, reports)
            y = g["assembly_y"]
            stack = dict(finger_center_assembly_y_mm=y, link_mating_faces_assembly_y_mm=g["link_faces_y_mm"],
                         slot_side_clearance_mm=p["dimensions"]["finger_geometry"]["fork_side_clearance_mm"],
                         pin_y_spans_mm=[[y - g["finger_width"] / 2, y + g["pin_inner_end"]],
                                         [y - g["pin_inner_end"], y + g["finger_width"] / 2]],
                         pin_order=["lower drive link", "upper driven link"])
            report = dict(parts=reports, kinematics=motion, pockets_enabled=p["dimensions"]["pockets_enabled"],
                          pocket_envelope=p["dimensions"]["finger_geometry"]["pocket_envelope"],
                          pivot_axial_stack=stack, solidworks_revision=s.invoke(s.app, "RevisionNumber"), mesh_settings=p["mesh"],
                          pad_material_reference=materials["pad_material_reference"],
                          frame="Local X points out of right finger, local Y is height, local Z follows the pin axis")
            write_json(report_file, report)
            published.append(report_file)
            manifest = (json.loads(manifest_file.read_text(encoding="utf8")) if manifest_file.is_file() else
                        dict(version=p["version"], mesh_units="mm",
                             transform_convention="row-major, local to assembly, translation mm", parts=[]))
            require((manifest["version"], manifest["mesh_units"], manifest["transform_convention"])
                    == (p["version"], "mm", "row-major, local to assembly, translation mm"), "Incompatible asset manifest")
            manifest["parts"].extend(entries)
            ids = [entry["id"] for entry in manifest["parts"]]
            require(len(ids) == len(set(ids)), "Duplicate manifest IDs")
            write_json(stage / "manifest.json", manifest)
            (stage / "manifest.json").replace(manifest_file)
            print(json.dumps(report, ensure_ascii=True))
    except Exception:
        for file in reversed(published):
            file.unlink(missing_ok=True)
        raise


if __name__ == "__main__":
    main()
