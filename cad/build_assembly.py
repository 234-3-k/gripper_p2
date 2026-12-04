"""Integrate the V1 gripper and verify the native assembly through sw_junior."""
import argparse
from collections import Counter
from contextlib import ExitStack, contextmanager
import json
import math
from pathlib import Path
import tempfile

from build_drivetrain import (
    Layout, MM, NEEDS_REGEN_ON_LOAD, body_bounds, check_manifest, check_material, close_doc, com_transform,
    drive_pose, feature, hexagon, inspect_mesh, interference, mate, new_doc, open_doc,
    part_specs, placements, pose, preset_view, rounded_rectangle, row_transform, set_pose, circles,
)
from build_end_effector import FINGER, PAD, profiles
from build_flange import check_geometry
from build_linkage import PARTS
from pipeline import BOOL, I4, NULL, PROJECT, Session, manifest_entry, require, write_json


ASSEMBLY = "gripper_v1"
POSE_EPS = 1e-7
DIM_EPS_MM = 0.001
SERVO_BODY = "servo_body"
SERVO_KEY = "servo_output_key"


def asset_specs(layout):
    specs = {
        "base_mount_flange": layout.p["part"],
        FINGER["id"]: FINGER,
        PAD["id"]: PAD,
    }
    for part, category, material in PARTS:
        specs[part] = dict(id=part, category=category, material_class=material, solid_count=1)
    for part, (_, material, _, _) in part_specs(layout).items():
        category = "自制结构件" if part == "base_housing" else "标准件占位体"
        specs[part] = dict(id=part, category=category, material_class=material, solid_count=1)
    specs[SERVO_BODY] = {**specs.pop("servo"), "id": SERVO_BODY}
    specs[SERVO_KEY] = {**specs["screw_m3"], "id": SERVO_KEY}
    return specs


def target_poses(p):
    k = p["kinematics"]
    center = p["drivetrain"]["center_distance_mm"]
    d = p["dimensions"]
    working_gap = (k["stroke_min_mm"] + k["stroke_max_mm"]) / 2
    working_angle = math.degrees(math.asin(
        (working_gap - center + 2 * d["finger_pad_inset_mm"]) / (2 * d["link_length_mm"])
    ))
    return {
        "Closed": (k["close_angle_deg"], k["stroke_min_mm"]),
        "Working": (working_angle, working_gap),
        "Open": (k["open_angle_deg"], k["stroke_max_mm"]),
    }


def component_poses(l, angle_deg):
    angle = math.radians(angle_deg)
    p = l.p
    layout = profiles(p)
    thickness = p["dimensions"]["link_thickness_mm"]
    length = p["dimensions"]["link_length_mm"]
    pin_length = p["linkage"]["pivot"]["pin_length_mm"]
    drive_y, follower_y = layout["link_faces_y_mm"]
    finger_y = layout["assembly_y"]
    parts = {name: (part, matrix) for name, part, matrix in placements(l)}
    parts["servo"] = (SERVO_BODY, parts["servo"][1])
    parts[SERVO_KEY] = (SERVO_KEY, drive_pose(l.centers[0], l.web_back, l.pivot, -angle))

    for side, sign, x in zip(("left", "right"), (-1, 1), l.centers):
        phase = sign * angle
        distal_x = x + length * math.sin(phase)
        lift = length * math.cos(phase)
        low, high = l.pivot + lift, l.follower + lift
        rad = (math.sin(phase), 0, math.cos(phase))
        tan = (math.cos(phase), 0, -math.sin(phase))
        link_rotation = [[rad[0], tan[0], 0], [0, 0, 1], [rad[2], tan[2], 0]]
        pin_rotation = [[0, 1, 0], [0, 0, 1], [1, 0, 0]]
        finger_rotation = [[sign, 0, 0], [0, 0, -sign], [0, 1, 0]]

        def add(kind, point, rotation, suffix="", file=None):
            parts[f"{kind}_{side}{suffix}"] = (file or kind, pose(rotation, point))

        gear = f"sync_spur_gear_{side}"
        parts[gear] = (gear, drive_pose(x, l.gear_y, l.pivot, phase))
        add("drive_link", (x, drive_y, l.pivot), link_rotation)
        add("driven_link", (x, follower_y, l.follower), link_rotation)
        add("finger", (distal_x, finger_y, low), finger_rotation)
        add("grip_pad", (distal_x, finger_y, low), finger_rotation)
        joints = (
            ("drive_tip", distal_x, low, drive_y, finger_y - layout["finger_width"] / 2),
            ("follower_base", x, l.follower, follower_y, follower_y),
            ("follower_tip", distal_x, high, follower_y, finger_y + layout["finger_width"] / 2 - pin_length),
        )
        for joint, jx, jz, bush_y, pin_y in joints:
            add("pivot_bushing", (jx, bush_y, jz), link_rotation, f"_{joint}")
            add("pivot_pin", (jx, pin_y, jz), pin_rotation, f"_{joint}")
        for index, (u, v) in enumerate(l.link_mount["bolt_centres_local_xy_mm"], 1):
            add("gear_screw", (x + u * rad[0] + v * tan[0], drive_y + thickness,
                               l.pivot + u * rad[2] + v * tan[2]), link_rotation,
                f"_{index}", "screw_m3")
    return parts


def build_split_servo(s, l, cad, export):
    p = l.servo
    rx, ry = p["body_width_mm"] / 2, l.servo_height / 2
    r = l.p["dimensions"]["fillet_radius_mm"]
    ear_x, ear_y = l.servo_width / 2, p["mount_height_mm"] / 2
    ears = rounded_rectangle(-ear_x, -ear_y, ear_x, ear_y, r)
    ears += circles([(x, y, p["mount_clearance_d_mm"]) for x, y in l.servo_holes])
    models = {
        SERVO_BODY: (l.p["materials"]["servo_housing"], [
            ("Servo envelope", rounded_rectangle(-rx, -ry, rx, ry, r), 0, -l.servo_depth),
            ("Servo mount flange", ears, 0, -p["mount_thickness_mm"]),
        ]),
        SERVO_KEY: (l.p["materials"]["drivetrain_steel"], [
            ("Servo output key", hexagon(0, 0, p["shaft_across_flats_mm"]), 0, p["shaft_projection_mm"]),
        ]),
    }
    db = Path(s.invoke(s.app, "GetExecutablePath")) / "lang" / l.p["materials"]["database"]
    for part, (material, shapes) in models.items():
        native = cad / f"{part}.SLDPRT"
        doc = new_doc(s, 8)
        try:
            plane = next(f for f in s.features(doc) if s.invoke(f, "GetTypeName2") == "RefPlane")
            for name, outline, start, end in shapes:
                feature(s, doc, plane, name, outline, start, end)
            s.invoke(doc, "SetMaterialPropertyName2", "", str(db), material)
            check_material(s, doc, material)
            s.audit(doc, 1)
            preset_view(s, doc)
            s.save(doc, native)
        finally:
            close_doc(s, doc)
        doc, _ = open_doc(s, native, 1)
        try:
            s.audit(doc, 1)
            check_material(s, doc, material)
            s.mesh(doc, export / f"{part}.stl", l.p["mesh"])
        finally:
            close_doc(s, doc)


def close_input(s, path):
    current = s.invoke(s.app, "GetOpenDocumentByName", str(path))
    if current:
        close_doc(s, current)


@contextmanager
def open_inputs(s, cad, parts):
    c = s.invoke
    with ExitStack() as opened:
        inputs = {}
        c(s.app, "DocumentVisible", False, 1)
        try:
            for part in parts:
                path = cad / f"{part}.SLDPRT"
                doc = c(s.app, "GetOpenDocumentByName", str(path))
                if not doc:
                    result = c(s.app, "OpenDoc6", str(path), 1, 1, "", I4, I4, outputs=True)
                    doc = result["value"]
                    if doc:
                        opened.callback(close_input, s, path)
                    require(doc and not any(result["byref"].values()), f"Load {path}: {result}")
                require(Path(c(doc, "GetPathName")).resolve() == path and not c(doc, "GetSaveFlag"),
                        f"Unexpected component document or unsaved edits: {path}")
                inputs[part] = doc
        finally:
            c(s.app, "DocumentVisible", True, 1)
        yield inputs


def insert_components(s, doc, cad, parts):
    c = s.invoke
    comps = {}
    for name, (part, matrix) in parts.items():
        comp = c(doc, "AddComponent5", str(cad / f"{part}.SLDPRT"), 0, "", False, "", 0., 0., 0.)
        require(comp, f"Insert {name}")
        c(doc, "ClearSelection2", True)
        if c(comp, "IsFixed"):
            require(c(comp, "Select4", False, NULL, False), f"Select {name}")
            c(doc, "UnfixComponent")
            c(doc, "ClearSelection2", True)
        set_pose(s, comp, matrix)
        c(comp, "ComponentReference", name, op="set")
        require(s.get(comp, "ComponentReference") == name, f"Identify {name}")
        comps[name] = comp
    return comps


def measure_parts(s, inputs, specs, export, p):
    parts = {}
    for name, doc in inputs.items():
        audit, bodies = s.audit(doc, specs[name]["solid_count"])
        audit["native"] = f"{name}.SLDPRT"
        audit["bounds_mm"] = body_bounds(s, bodies[0])
        mesh, volume = inspect_mesh(export / f"{name}.stl")
        for actual, expected in zip(mesh["bounds_mm"], audit["bounds_mm"]):
            require(math.dist(actual, expected) <= 3 * p["mesh"]["chord_mm"], f"{name}: mesh origin or size")
        mass_props = s.invoke(s.get(doc, "Extension"), "CreateMassProperty")
        native_volume = s.get(mass_props, "Volume") / MM**3
        require(math.isclose(volume, native_volume, rel_tol=0.01),
                f"{name}: STL volume {volume} vs native {native_volume}")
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


def mate_features(s, doc):
    c = s.invoke
    group = next(f for f in s.features(doc) if c(f, "GetTypeName2") == "MateGroup")
    current = c(group, "GetFirstSubFeature")
    while current:
        yield current
        current = c(current, "GetNextSubFeature")


class MateBuilder:
    def __init__(self, s, doc, inputs, reference, comps):
        self.s, self.doc, self.inputs = s, doc, inputs
        self.reference, self.comps = reference, comps
        self.surfaces = {}
        self.expected = {}

    def geometry(self, name):
        part = self.reference[name][0]
        if part not in self.surfaces:
            s, c = self.s, self.s.invoke
            body, = c(self.inputs[part], "GetBodies2", 0, False)
            planes, cylinders = [], []
            for face in c(body, "GetFaces"):
                surface = c(face, "GetSurface")
                if c(surface, "IsPlane"):
                    ax, ay, az, x, y, z = s.get(surface, "PlaneParams")
                    planes.append((face, (ax, ay, az), (x / MM, y / MM, z / MM)))
                elif c(surface, "IsCylinder"):
                    x, y, z, ax, ay, az, radius = s.get(surface, "CylinderParams")
                    cylinders.append((face, (ax, ay, az), (x / MM, y / MM, z / MM), 2 * radius / MM))
            self.surfaces[part] = planes, cylinders
        return self.surfaces[part]

    def plane(self, name, axis, coordinate):
        for face, normal, point in self.geometry(name)[0]:
            if abs(abs(normal[axis]) - 1) < POSE_EPS and abs(point[axis] - coordinate) < DIM_EPS_MM:
                return name, face
        raise RuntimeError(f"{name}: missing plane {axis}={coordinate}")

    def cylinder(self, name, axis, center, diameter):
        for face, normal, point, size in self.geometry(name)[1]:
            projected = tuple(value for i, value in enumerate(point) if i != axis)
            if abs(abs(normal[axis]) - 1) < POSE_EPS and math.dist(projected, center) < DIM_EPS_MM \
                    and abs(size - diameter) < DIM_EPS_MM:
                return name, face
        raise RuntimeError(f"{name}: missing cylinder {axis} {center} {diameter}")

    def select(self, reference, mark):
        name, face = reference
        c, s = self.s.invoke, self.s
        result = c(self.comps[name], "GetCorrespondingEntity", face)
        require(result, f"Assembly face for {name}")
        sd = c(s.get(self.doc, "SelectionManager"), "CreateSelectData")
        c(sd, "Mark", mark, op="set")
        require(c(result, "Select4", True, sd), f"Select assembly face for {name}")

    def record(self, label, kind, names):
        c = self.s.invoke
        feat = c(self.s.get(self.doc, "Extension"), "GetLastFeatureAdded")
        require(feat and c(feat, "GetTypeName2").startswith("Mate"), f"{label}: expected a new mate")
        self.s.invoke(feat, "Name", label, op="set")
        self.expected[label] = (kind, names)
        return feat

    def lock(self, label, name, anchor):
        mate(self.s, self.doc, self.comps[name], self.comps[anchor])
        return self.record(label, 16, (name, anchor))

    def add(self, label, kind, refs, *, distance=0., reverse=False):
        s, c = self.s, self.s.invoke
        c(self.doc, "ClearSelection2", True)
        try:
            for reference in refs:
                self.select(reference, 1)
            if kind == 10:
                data = c(self.doc, "CreateMateData", kind)
                c(data, "GearRatioNumerator", 1., op="set")
                c(data, "GearRatioDenominator", 1., op="set")
                c(data, "Reverse", reverse, op="set")
                require(c(self.doc, "CreateMate", data), f"{label}: gear mate")
            else:
                result = c(self.doc, "AddMate5", kind, 2, reverse, distance * MM, 0., 0., 1., 1.,
                           0., 0., 0., False, False, 0, I4, outputs=True)
                require(result["value"] and result["byref"]["14"] == 1, f"{label}: {result}")
        finally:
            c(self.doc, "ClearSelection2", True)
        return self.record(label, kind, tuple(name for name, _ in refs))

    def drive(self, left, right, angle):
        s, c = self.s, self.s.invoke
        c(self.doc, "ClearSelection2", True)
        try:
            for reference in (left, right):
                self.select(reference, 1)
            out = c(self.doc, "AddMate5", 6, 2, False, 0., 0., 0., 1., 1.,
                    angle, 0., 0., False, False, 0, I4, outputs=True)
            require(out["value"] and out["byref"]["14"] == 1, f"DriveAngle: {out}")
        finally:
            c(self.doc, "ClearSelection2", True)
        feat = self.record("DriveAngle", 6, (left[0], right[0]))
        display = c(feat, "GetFirstDisplayDimension")
        dim = c(display, "GetDimension2", 0)
        require(dim, "DriveAngle dimension")
        return dim


def joint_mates(m, l, angle_deg):
    s, doc, c = m.s, m.doc, m.s.invoke
    housing = "base_housing"
    flange = "base_mount_flange"
    require(c(m.comps[flange], "Select4", False, NULL, False), "Select assembly anchor")
    c(doc, "FixComponent")
    c(doc, "ClearSelection2", True)
    m.lock("HousingToFlange", housing, flange)
    m.lock("ServoHousingMount", "servo", housing)
    m.lock("ServoKeyToGear", SERVO_KEY, "sync_spur_gear_left")
    for name in m.comps:
        if name.startswith("flange_screw_") or name.startswith("servo_screw_"):
            m.lock(f"Lock_{name}", name, housing)

    drive_axes = []
    thickness = l.p["dimensions"]["link_thickness_mm"]
    pivot = l.p["linkage"]["pivot"]
    drive_y = l.link_mount["mating_face_assembly_y_mm"]
    follower_y = l.p["linkage"]["driven_face_assembly_y_mm"]
    length = l.p["dimensions"]["link_length_mm"]
    g = profiles(l.p)
    for side, x in zip(("left", "right"), l.centers):
        print(f"Adding native {side} linkage mates", flush=True)
        gear = f"sync_spur_gear_{side}"
        bearing = f"bearing_688_{side}"
        drive = f"drive_link_{side}"
        follower = f"driven_link_{side}"
        finger = f"finger_{side}"
        pad = f"grip_pad_{side}"
        fixed_pin = f"pivot_pin_{side}_follower_base"
        driven_pin = f"pivot_pin_{side}_follower_tip"
        drive_pin = f"pivot_pin_{side}_drive_tip"

        m.lock(f"BearingSeat_{side}", bearing, housing)
        m.lock(f"GearDriveLink_{side}", drive, gear)
        for i in (1, 2):
            m.lock(f"GearBolt_{side}_{i}", f"gear_screw_{side}_{i}", drive)
        for joint, link in (("drive_tip", drive), ("follower_base", follower), ("follower_tip", follower)):
            m.lock(f"BushingSeat_{side}_{joint}", f"pivot_bushing_{side}_{joint}", link)
        m.lock(f"FollowerBasePin_{side}", fixed_pin, housing)
        m.lock(f"DriveTipPin_{side}", drive_pin, finger)
        m.lock(f"FollowerTipPin_{side}", driven_pin, finger)
        m.lock(f"PadMount_{side}", pad, finger)

        gear_axis = m.cylinder(gear, 2, (0, 0), l.gear["journal_d_mm"])
        drive_axes.append(gear_axis)
        bearing_bore = m.cylinder(bearing, 2, (0, 0), l.bearing["id_mm"])
        m.add(f"DrivePivot_{side}", 1, (gear_axis, bearing_bore))
        m.add(f"GearWebClearance_{side}", 5,
              (m.plane(gear, 2, 0), m.plane(bearing, 2, l.bearing["width_mm"])),
              distance=l.gear["web_clearance_mm"])
        fixed_axis = m.cylinder(fixed_pin, 2, (0, 0), pivot["pin_d_mm"])
        follower_bore = m.cylinder(follower, 2, (0, 0), pivot["seat_d_mm"])
        m.add(f"FollowerPivot_{side}", 1, (fixed_axis, follower_bore))
        m.add(f"FollowerAxial_{side}", 0, (m.plane(follower, 2, thickness), m.plane(housing, 1, l.ear_y)))

        drive_tip = m.cylinder(drive, 2, (length, 0), pivot["seat_d_mm"])
        drive_pin_axis = m.cylinder(drive_pin, 2, (0, 0), pivot["pin_d_mm"])
        m.add(f"DriveTipPivot_{side}", 1, (drive_pin_axis, drive_tip))
        sign = -1 if side == "left" else 1
        slot_wall_z = sign * (g["assembly_y"] - drive_y + l.p["dimensions"]["finger_geometry"]["fork_side_clearance_mm"])
        m.add(f"FingerAxial_{side}", 5, (m.plane(drive, 2, 0), m.plane(finger, 2, slot_wall_z)),
              distance=l.p["dimensions"]["finger_geometry"]["fork_side_clearance_mm"])
        # At zero drive angle, all four hinge centres lie on a line. The two
        # parallel mates preserve the parallelogram branch through this position.
        tip_height = g["pitch"] + l.p["dimensions"]["tip_above_upper_pin_mm"]
        m.add(f"FingerParallel_{side}", 3,
              (m.plane(finger, 1, tip_height), m.plane(housing, 2, l.p["interface"]["plate_mm"])))
        link_side = -l.p["dimensions"]["link_width_mm"] / 2
        m.add(f"LinksParallel_{side}", 3, (m.plane(follower, 1, link_side), m.plane(drive, 1, link_side)))

    m.add("SynchronizeSpurGears", 10, tuple(drive_axes))
    # The fixed housing bottom and the drive-link side are perpendicular at zero drive angle.
    dim = m.drive(m.plane(housing, 2, l.p["interface"]["plate_mm"]),
                  m.plane("drive_link_right", 1, -l.p["dimensions"]["link_width_mm"] / 2),
                  math.radians(90 + angle_deg))
    return dim



def active_configuration(s, doc):
    return s.get(s.get(s.get(doc, "ConfigurationManager"), "ActiveConfiguration"), "Name")


def activate_configuration(s, doc, name):
    if active_configuration(s, doc) != name:
        s.invoke(doc, "ShowConfiguration2", name)
    active = active_configuration(s, doc)
    require(active == name, f"Activate {name}: active {active}")


def configure(s, doc, dim, targets):
    c = s.invoke
    active = s.get(s.get(doc, "ConfigurationManager"), "ActiveConfiguration")
    c(active, "Name", "Working", op="set")
    require(active_configuration(s, doc) == "Working", "Rename active configuration")
    parameter = s.get(dim, "FullName").split("@")
    require(len(parameter) >= 2, f"Angle dimension name: {parameter}")
    parameter_name = "@".join(parameter[:2])
    for name, (angle, gap) in targets.items():
        if name == "Working":
            continue
        print(f"Creating {name} configuration", flush=True)
        require(c(doc, "AddConfiguration3", name, f"Drive {angle:.6f} deg, gap {gap:g} mm", "", 128),
                f"Create {name} configuration")
        require(active_configuration(s, doc) == "Working", f"{name} unexpectedly activated")
        print(f"Setting drive angle for {name}", flush=True)
        current = c(doc, "Parameter", parameter_name)
        require(current, f"Get {parameter_name}")
        result = c(current, "SetSystemValue3", math.radians(90 + angle), 3, name)
        require(result == 0, f"Set drive angle for {name}: {result}")



def audit_mates(s, doc, expected):
    c = s.invoke
    actual = set()
    for feat in mate_features(s, doc):
        label = s.get(feat, "Name")
        require(label in expected, f"Unexpected mate {label}")
        kind, names = expected[label]
        require(not any(c(feat, "IsSuppressed2", 1, NULL)), f"Suppressed mate {label}")
        constraint = c(feat, "GetSpecificFeature2")
        require(s.get(constraint, "Type") == kind, f"Mate type changed: {label}")
        count = c(constraint, "GetMateEntityCount")
        refs = []
        for i in range(count):
            entity = c(constraint, "MateEntity", i)
            component = s.get(entity, "ReferenceComponent")
            require(component and (kind == 16 or s.get(entity, "Reference")), f"Dangling mate {label}, entity {i}")
            refs.append(s.get(component, "ComponentReference"))
        require(Counter(refs[:2]) == Counter(names) and (count == 2 or kind == 6 and count == 3),
                f"Unexpected mate entities: {label}, {refs}")
        actual.add(label)
    require(actual == set(expected), f"Mate list mismatch: {actual ^ set(expected)}")
    return len(actual)


def audit_assembly_features(s, doc):
    c = s.invoke
    stack = list(s.features(doc))
    checked = set()
    while stack:
        feat = stack.pop()
        name = s.get(feat, "Name")
        if name in checked:
            continue
        checked.add(name)
        error = c(feat, "GetErrorCode2", BOOL, outputs=True)
        require(error["value"] == 0 and not error["byref"]["0"], f"{name}: {error}")
        child = c(feat, "GetFirstSubFeature")
        while child:
            stack.append(child)
            child = c(child, "GetNextSubFeature")
    return len(checked)


def support(s, body, matrix, axis, sign):
    direction = [float(sign * value) for value in matrix[axis][:3]]
    out = {"variant": "VT_BYREF|VT_R8", "value": 0.}
    result = s.invoke(body, "GetExtremePoint", *direction, out, out, out, outputs=True)
    require(result["value"], "GetExtremePoint failed")
    point = [result["byref"][str(i)] / MM for i in (3, 4, 5)]
    return math.fsum(x * y for x, y in zip(point, matrix[axis])) + matrix[axis][3]


def inspect_pose(s, doc, l, cad, name, angle, gap, mates):
    c = s.invoke
    require(c(doc, "ForceRebuild3", False), f"Force rebuild {name}")
    require(s.get(s.get(doc, "Extension"), "NeedsRebuild2") == 0, f"{name} still needs rebuild")
    expected = component_poses(l, angle)
    actual, constraints, bodies = {}, {}, {}
    for component in c(doc, "GetComponents", True):
        semantic = s.get(component, "ComponentReference")
        require(semantic in expected and semantic not in actual, f"Unexpected component {semantic}")
        part, nominal = expected[semantic]
        require(Path(c(component, "GetPathName")).resolve() == cad / f"{part}.SLDPRT",
                f"{semantic}: incorrect native model reference")
        require(c(component, "GetSuppression2") in (2, 3), f"{semantic}: unresolved component")
        data = s.get(s.get(component, "Transform2"), "ArrayData")
        error = math.dist(data, com_transform(nominal))
        require(error < POSE_EPS, f"{name} {semantic}: transform error {error}, actual {row_transform(data)}")
        status, fixed = c(component, "GetConstrainedStatus"), c(component, "IsFixed")
        require((semantic == "base_mount_flange" and fixed) or (not fixed and status == 3),
                f"{name} {semantic}: fixed={fixed}, constraint status={status}")
        constraints[semantic] = status
        actual[semantic] = row_transform(data)
        if part in ("grip_pad", "finger", "base_mount_flange") and part not in bodies:
            model = c(component, "GetModelDoc2")
            bodies[part], = c(model, "GetBodies2", 0, False)
    require(set(actual) == set(expected), f"{name}: missing components")

    left = support(s, bodies["grip_pad"], actual["grip_pad_left"], 0, 1)
    right = support(s, bodies["grip_pad"], actual["grip_pad_right"], 0, -1)
    measured = right - left
    require(abs(measured-gap) < DIM_EPS_MM and abs(left+right) < DIM_EPS_MM,
            f"{name}: grip gap {measured} mm, midpoint {(left+right)/2} mm")
    highest = max(support(s, bodies["finger"], actual[f"finger_{side}"], 2, 1)
                  for side in ("left", "right"))
    height = highest - support(s, bodies["base_mount_flange"], actual["base_mount_flange"], 2, -1)
    h_min, h_max = l.p["kinematics"]["height_range_mm"]
    require(h_min <= height <= h_max, f"{name}: height {height} mm")
    phases = {side: math.degrees(math.atan2(actual[f"drive_link_{side}"][0][0],
                                           actual[f"drive_link_{side}"][2][0]))
              for side in ("left", "right")}
    require(abs(phases["right"] - angle) < 0.0001 and abs(phases["left"] + angle) < 0.0001,
            f"{name}: invalid drive phase {phases}")

    report = dict(drive_angle_deg=angle, native_link_angle_deg=phases, target_gap_mm=gap,
                  measured_gap_mm=round(measured, 6) + 0.0, overall_height_mm=height)
    report.update(features_checked=audit_assembly_features(s, doc),
                  mates_checked=audit_mates(s, doc, mates), component_constraint_status=constraints,
                  rebuild_status=0, errors=0, warnings=0)
    hits = interference(s, doc)
    require(not hits, f"{name}: native solid interference {hits}")
    report.update(interferences=hits, interference_count=len(hits))
    return report, actual


def inspect_configurations(s, doc, l, cad, targets, mates):
    require(set(s.invoke(doc, "GetConfigurationNames")) == set(targets), "Native configurations")
    reports, transforms = {}, {}
    for name in ("Working", "Closed", "Open"):
        angle, gap = targets[name]
        print(f"Activating and rebuilding {name}", flush=True)
        activate_configuration(s, doc, name)
        report, transforms[name] = inspect_pose(s, doc, l, cad, name, angle, gap, mates)
        reports[name] = report
        print(f"{name}: gap {report['measured_gap_mm']} mm, zero solid interferences", flush=True)
    activate_configuration(s, doc, "Working")
    return reports, transforms


def mass_baseline(s, doc, reports, reference):
    counts = Counter(part for part, _ in reference.values())
    by_part = {}
    for part, count in counts.items():
        mass = reports[part]["mass_kg"]
        by_part[part] = dict(count=count, unit_mass_kg=mass, subtotal_kg=mass * count)
    props = s.invoke(s.get(doc, "Extension"), "CreateMassProperty")
    s.invoke(props, "UseSystemUnits", True, op="set")
    mass = s.get(props, "Mass")
    subtotal = math.fsum(r["subtotal_kg"] for r in by_part.values())
    require(math.isclose(mass, subtotal, rel_tol=0.0001), f"Assembly mass {mass} kg, component sum {subtotal} kg")
    return dict(assembly_mass_kg=mass, component_sum_kg=subtotal, by_part=by_part)


def publish(s, doc, l, cad, export, specs, reports, poses, transforms, mates, open_warning, reference):
    mass = mass_baseline(s, doc, reports, reference)
    part_entries = []
    for name, (part, _) in reference.items():
        metadata = {**specs[part], "id": name, "part_id": part, "material": reports[part]["material"]}
        part_entries.append(manifest_entry(metadata, f"{part}.stl", transforms["Working"][name],
                                           reports[part]["mass_kg"]))
    configurations = {
        name: dict(drive_angle_deg=report["drive_angle_deg"], measured_gap_mm=report["measured_gap_mm"],
                   transforms=transforms[name])
        for name, report in poses.items()
    }
    manifest = dict(version=l.p["version"], mesh_units="mm", mesh_settings=l.p["mesh"],
                    transform_convention="row-major, local to assembly, translation mm",
                    default_configuration="Working", parts=part_entries, configurations=configurations,
                    assembly_mass_kg=mass["assembly_mass_kg"])
    check_manifest(manifest, export)
    report = dict(version=l.p["version"], solidworks_revision=s.invoke(s.app, "RevisionNumber"),
                  native_assembly=f"{ASSEMBLY}.SLDASM", assembly_open_warning_code=open_warning,
                  assembly_component_count=len(reference), unique_part_count=len(specs), mate_count=len(mates),
                  mesh_settings=l.p["mesh"], parts=reports, mass_baseline=mass, configurations=poses,
                  flange_interface=dict(standard=l.p["interface"]["flange_standard"],
                                        bolt_pcd_mm=reports["base_mount_flange"]["bolt_pcd_mm"]))
    with tempfile.TemporaryDirectory(dir=cad.parent, prefix=".gripper-publish-") as folder:
        stage = Path(folder)
        verification = f"{ASSEMBLY}_verification.json"
        write_json(stage / verification, report)
        write_json(stage / "manifest.json", manifest)
        (stage / verification).replace(cad / verification)
        (stage / "manifest.json").replace(export / "manifest.json")
    print(f"{len(reference)} components, {len(mates)} mates, {mass['assembly_mass_kg']:.9f} kg", flush=True)



def build_assembly(s, l, cad, inputs, reference, targets):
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
        print("Configuring native drive angles", flush=True)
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


def resolved_documents(s, doc, cad, specs):
    c = s.invoke
    inputs = {}
    for component in c(doc, "GetComponents", True):
        path = Path(c(component, "GetPathName")).resolve()
        part = path.stem
        require(part in specs and path == cad / f"{part}.SLDPRT", f"Unexpected component: {path}")
        if part not in inputs:
            model = c(component, "GetModelDoc2")
            require(model and Path(c(model, "GetPathName")).resolve() == path, f"Unresolved part: {path}")
            inputs[part] = model
    require(set(inputs) == set(specs), "Missing source part")
    return inputs


def ensure_servo(s, l, cad, export):
    native = [cad / f"{part}.SLDPRT" for part in (SERVO_BODY, SERVO_KEY)]
    mesh = [export / f"{part}.stl" for part in (SERVO_BODY, SERVO_KEY)]
    if all(path.is_file() for path in (*native, *mesh)):
        return
    require(not any(path.exists() for path in (*native, *mesh)), "Incomplete servo output")
    with tempfile.TemporaryDirectory(dir=cad.parent, prefix=".gripper-servo-") as folder:
        stage = Path(folder)
        build_split_servo(s, l, stage, stage)
        for path in (*native, *mesh):
            (stage / path.name).rename(path)


def reopen_assembly(s, native):
    c = s.invoke
    doc, warning = open_doc(s, native, 2)
    if warning == NEEDS_REGEN_ON_LOAD:
        try:
            ext = s.get(doc, "Extension")
            require(c(ext, "ForceRebuildAll"), "Rebuild all saved configurations")
            require(s.get(ext, "NeedsRebuild2") == 0, "Assembly still requires rebuild")
            c(doc, "SetSaveFlag")
            saved = c(doc, "Save3", 1, I4, I4, outputs=True)
            require(saved["value"] and not any(saved["byref"].values()), f"Save rebuilt assembly: {saved}")
        finally:
            close_doc(s, doc)
        doc, warning = open_doc(s, native, 2)
    return doc, warning


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=PROJECT, help="Project root containing completed tickets 01–04")
    args = parser.parse_args()
    root = args.output.resolve()
    p = json.loads((PROJECT / "params/v1/baseline.json").read_text(encoding="utf8"))
    l = Layout(p)
    cad, export = (root / folder / p["version"] for folder in ("cad", "export"))
    native = cad / f"{ASSEMBLY}.SLDASM"
    require(not native.exists(), f"Output already exists: {native}")
    specs = asset_specs(l)
    targets = target_poses(p)
    reference = component_poses(l, targets["Working"][0])
    with Session() as s:
        ensure_servo(s, l, cad, export)
        with open_inputs(s, cad, specs) as inputs:
            mates = build_assembly(s, l, cad, inputs, reference, targets)
        doc, warning = reopen_assembly(s, native)
        try:
            require(warning == 0, f"Assembly open warning: {warning}")
            print("Auditing reopened assembly", flush=True)
            poses, transforms = inspect_configurations(s, doc, l, cad, targets, mates)
            print("Auditing saved part geometry and meshes", flush=True)
            inputs = resolved_documents(s, doc, cad, specs)
            reports = measure_parts(s, inputs, specs, export, p)
            publish(s, doc, l, cad, export, specs, reports, poses, transforms, mates, warning, reference)
        finally:
            close_doc(s, doc)


if __name__ == "__main__":
    main()
