"""Build and verify the V1 base drivetrain through the project SolidWorks MCP."""
import argparse
import itertools
import json
import math
import struct
import tempfile
from pathlib import Path

from build_flange import pattern
from pipeline import BOOL, I4, NULL, PROJECT, Session, manifest_entry, require, write_json

ASSEMBLY = "base_drivetrain"
IDENTITY = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
MM = 0.001
R8 = {"variant": "VT_BYREF|VT_R8", "value": 0.0}
NEEDS_REGEN_ON_LOAD = 32


def xy(point):
    return (point[0]*MM, point[1]*MM, 0.0)


def doubles(values):
    return {"variant": "VT_ARRAY|VT_R8", "value": list(values)}


def polar(radius, angle):
    return radius*math.cos(angle), radius*math.sin(angle)


def arc_midpoint(center, first, last, direction):
    a, b = (math.atan2(y-center[1],x-center[0]) for x,y in (first,last))
    sweep = direction*((direction*(b-a))%math.tau)
    x,y = polar(math.dist(center,first),a+sweep/2)
    return center[0]+x,center[1]+y


def polygon(points):
    return [("line", a, b) for a, b in zip(points, points[1:]+points[:1])]


def rounded_rectangle(left, bottom, right, top, radius):
    centers = [(right-radius, top-radius), (left+radius, top-radius),
               (left+radius, bottom+radius), (right-radius, bottom+radius)]
    arcs = []
    for index, center in enumerate(centers):
        a = index*math.pi/2
        ends = [tuple(c+d for c, d in zip(center, polar(radius, angle)))
                for angle in (a, a+math.pi/2)]
        arcs.append(("arc", center, *ends, 1))
    return [segment for i, arc in enumerate(arcs)
            for segment in (arc, ("line", arc[3], arcs[(i+1)%4][2]))]


def hexagon(x, y, flats, angle=0):
    radius = flats/math.sqrt(3)
    return polygon([(x+u, y+v) for u, v in
                    (polar(radius, angle+i*math.pi/3) for i in range(6))])


def circles(values):
    return [("circle", (x, y), diameter) for x, y, diameter in values]


def feature(s, doc, plane, name, profile, start, end, *, cut=False):
    """Draw a fixed profile on a datum and extrude along its sketch normal."""
    c = s.invoke
    c(doc, "ClearSelection2", True)
    require(c(plane, "Select2", False, 0), f"Select plane for {name}")
    sm = s.get(doc, "SketchManager")
    c(sm, "InsertSketch", True)
    sketch = s.get(sm, "ActiveSketch")
    segments = []
    c(sm, "AddToDB", True, op="set")
    try:
        for index, (kind, *args) in enumerate(profile):
            if kind == "line":
                seg = c(sm, "CreateLine", *xy(args[0]), *xy(args[1]))
            elif kind == "arc":
                mid = arc_midpoint(*args)
                seg = c(sm, "Create3PointArc", *xy(args[1]), *xy(args[2]), *xy(mid))
            elif kind == "circle":
                seg = c(sm, "CreateCircleByRadius", *xy(args[0]), args[1]*MM/2)
            else:
                coords = list(itertools.chain.from_iterable(map(xy, args[0])))
                seg = c(sm, "CreateSpline2", doubles(coords), False)
            require(seg, f"{name}: failed to create {kind} at segment {index}")
            segments.append(seg)
    finally:
        c(sm, "AddToDB", False, op="set")
    for segment in segments:
        require(c(segment, "Select4", True, NULL), f"Select sketch segment for {name}")
    c(doc, "SketchAddConstraints", "sgFIXED")
    require(c(sketch, "GetConstrainedStatus") == 3, f"{name}: sketch is not fully defined")
    c(doc, "ClearSelection2", True)

    reverse = (end < start) != cut
    offset = abs(start)*MM
    common = (True, False, reverse, 0, 0, abs(end-start)*MM, 0.,
              False, False, False, False, 0., 0., False, False, False, False)
    placement = (3 if offset else 0, offset, start < 0)
    fm = s.get(doc, "FeatureManager")
    if cut:
        result = c(fm, "FeatureCut4", *common, False, True, True, False, False, False,
                   *placement, False)
    else:
        result = c(fm, "FeatureExtrusion3", *common, True, True, True, *placement)
    require(result, f"Extrusion failed: {name}")
    c(result, "Name", name, op="set")


class Layout:
    def __init__(self, p):
        self.p = p
        d, dims, i = p["drivetrain"], p["dimensions"], p["interface"]
        self.gear, self.bearing, self.housing, self.servo = (d[k] for k in ("gear", "bearing", "housing", "servo"))
        self.teeth = d["gear_teeth"]
        self.module = d["gear_module_mm"]
        self.alpha = math.radians(d["pressure_angle_deg"])
        self.pitch_r = self.module*self.teeth/2
        self.base_r = self.pitch_r*math.cos(self.alpha)
        self.tip_r = self.pitch_r+self.module*self.gear["addendum_factor"]
        self.root_r = self.pitch_r-self.module*self.gear["dedendum_factor"]
        self.half_step = math.pi/self.teeth
        self.gear_phases = [0,math.pi-self.half_step]
        self.half_tooth = self.half_step/2-self.gear["backlash_mm"]/(4*self.pitch_r)
        self.centers = [-d["center_distance_mm"]/2, d["center_distance_mm"]/2]
        self.pivot = dims["drive_pivot_height_mm"]
        self.follower = self.pivot+dims["pivot_spacing_vertical_mm"]
        self.link_mount = p["linkage"]["gear_mount"]
        self.gear_y = self.link_mount["mating_face_assembly_y_mm"]-self.gear["width_mm"]
        self.web_face = self.gear_y-self.gear["web_clearance_mm"]
        self.web_back = self.web_face-self.housing["web_thickness_mm"]
        self.bearing_y = self.web_face-self.bearing["width_mm"]
        self.ear_y = p["linkage"]["driven_face_assembly_y_mm"]+dims["link_thickness_mm"]
        self.ear_end = self.ear_y+self.housing["ear_thickness_mm"]
        self.ear_d = p["linkage"]["pivot"]["bushing_id_mm"]
        self.foot_z = i["plate_mm"]+self.housing["foot_thickness_mm"]
        self.servo_center = self.centers[0]-self.servo["shaft_offset_x_mm"]
        self.servo_holes = list(itertools.product(*[(-v, v) for v in self.servo["mount_half_pitch_mm"]]))
        self.servo_mount_y = self.web_back-self.servo["mount_thickness_mm"]
        self.servo_width, self.servo_depth, self.servo_height = d["servo_envelope_mm"]
        self.bolt_xy = [(x,y) for x,y,_ in pattern(i)[:i["bolt_count"]]]
        require(math.isclose(self.centers[1]-self.centers[0], 2*self.pitch_r), "Gear pitch and center distance")
        require(0 < self.half_tooth < self.half_step/2, "Gear backlash")
        require(self.tip_r+self.root_r < 2*self.pitch_r, "Gear tip/root radial clearance")
        require(self.bearing["id_mm"] > self.gear["journal_d_mm"] and
                self.housing["bearing_seat_d_mm"] > self.bearing["od_mm"], "Bearing clearances")
        require(self.gear["front_pilot_length_mm"]<=dims["link_thickness_mm"], "Drive link pilot projection")

    def profiles(self, phase):
        start = max(self.root_r, self.base_r)
        radii = [math.hypot(self.base_r, u) for u in (
            math.sqrt(start**2-self.base_r**2) + j*(math.sqrt(self.tip_r**2-self.base_r**2)-
            math.sqrt(start**2-self.base_r**2))/self.gear["flank_samples"]
            for j in range(self.gear["flank_samples"]+1))]
        inv_pitch = math.tan(self.alpha)-self.alpha

        def width(r):
            a = math.acos(min(1.0, self.base_r/r))
            return self.half_tooth+inv_pitch-(math.tan(a)-a)

        root_half = width(start)
        require(0 < width(self.tip_r) < root_half < self.half_step, "Involute tooth form")
        segments = []
        for j in range(self.teeth):
            angle = phase+2*self.half_step*j
            lower = [polar(r, angle-width(r)) for r in radii]
            upper = [polar(r, angle+width(r)) for r in radii]
            root_l = polar(self.root_r, angle-root_half)
            root_u = polar(self.root_r, angle+root_half)
            if start > self.root_r:
                segments.append(("line", root_l, lower[0]))
            segments.extend([("spline", lower), ("arc", (0, 0), lower[-1], upper[-1], 1),
                             ("spline", upper[::-1])])
            if start > self.root_r:
                segments.append(("line", upper[0], root_u))
            segments.append(("arc", (0, 0), root_u,
                             polar(self.root_r, angle+2*self.half_step-root_half), 1))
        return segments


def build_housing(s, doc, planes, l):
    front, top = planes
    h, i = l.housing, l.p["interface"]
    rx, ry = h["foot_width_mm"]/2, h["foot_depth_mm"]/2
    fillet = l.p["dimensions"]["fillet_radius_mm"]
    feature(s, doc, front, "CNC flange foot", rounded_rectangle(-rx, -ry, rx, ry, fillet),
            i["plate_mm"], l.foot_z)
    ear, wall = h["ear_radius_mm"], h["web_width_mm"]/2
    bottom = l.foot_z-h["web_overlap_mm"]
    web_top = l.follower-h["web_top_below_follower_axis_mm"]
    feature(s, doc, top, "Transmission web", rounded_rectangle(-wall,-web_top,wall,-bottom,fillet),
            l.web_back, l.web_face)
    beam = h["bridge_width_mm"]/2
    bridge_bottom = l.follower-h["bridge_bottom_below_follower_axis_mm"]
    bridge = rounded_rectangle(-beam,-l.follower-ear,beam,-bridge_bottom,fillet)
    feature(s, doc, top, "Follower ear bridge", bridge,
            l.web_face-h["web_overlap_mm"], l.ear_end)
    left,right = l.centers
    v = -l.follower
    ears = [("line",(left,v-ear),(right,v-ear)),
            ("arc",(right,v),(right,v-ear),(right,v+ear),1),
            ("line",(right,v+ear),(left,v+ear)),
            ("arc",(left,v),(left,v+ear),(left,v-ear),1)]
    feature(s, doc, top, "Follower ears", ears, l.ear_y, l.ear_end)
    feature(s, doc, front, "Flange bolt and cable clearances",
            circles([(x,y,i["clearance_d_mm"]) for x,y in l.bolt_xy]+[(0,0,i["bore_d_mm"])]),
            l.foot_z, i["plate_mm"]-1, cut=True)
    bores = [(x,-l.pivot,h["shaft_relief_d_mm"]) for x in l.centers]
    bores += [(l.servo_center+x, v-l.pivot, h["servo_hole_d_mm"]) for x,v in l.servo_holes]
    feature(s, doc, top, "Shaft and servo bores", circles(bores),
            l.web_face, l.web_back-1, cut=True)
    feature(s, doc, top, "688 bearing seats", circles([(x,-l.pivot,h["bearing_seat_d_mm"]) for x in l.centers]),
            l.web_face, l.bearing_y, cut=True)
    feature(s, doc, top, "Follower pivot bores", circles([(x,-l.follower,l.ear_d) for x in l.centers]),
            l.ear_end, l.ear_y-1, cut=True)


def build_servo(s, doc, planes, l):
    plane = planes[0]
    p, fillet = l.servo, l.p["dimensions"]["fillet_radius_mm"]
    rx, ry = p["body_width_mm"]/2, l.servo_height/2
    feature(s, doc, plane, "Servo envelope", rounded_rectangle(-rx,-ry,rx,ry,fillet),
            0, -l.servo_depth)
    rx, ry = l.servo_width/2, p["mount_height_mm"]/2
    ears = rounded_rectangle(-rx,-ry,rx,ry,fillet)
    ears += circles([(x,y,p["mount_clearance_d_mm"]) for x,y in l.servo_holes])
    feature(s, doc, plane, "Servo mount flange", ears, 0, -p["mount_thickness_mm"])
    feature(s, doc, plane, "Servo output key",
            hexagon(p["shaft_offset_x_mm"],0,p["shaft_across_flats_mm"]),
            0, p["shaft_projection_mm"])


def build_gear(s, doc, planes, spec):
    l,phase = spec
    p, plane = l.gear, planes[0]
    journal = circles([(0,0,p["journal_d_mm"])])
    rear = l.gear_y-l.web_back
    front = p["width_mm"]+p["front_pilot_length_mm"]
    feature(s, doc, plane, "Involute spur gear", l.profiles(phase), 0, p["width_mm"])
    feature(s, doc, plane, "Bearing journal", journal, 0, -rear)
    feature(s, doc, plane, "Drive link pilot", circles([(0,0,l.link_mount["pilot_d_mm"])]),p["width_mm"],front)
    feature(s, doc, plane, "Hex drive bore", hexagon(0,0,p["key_across_flats_mm"]),
            front, -rear-1, cut=True)
    # Link local +X runs towards +Z at the neutral pose, and local +Y towards +X.
    holes = [(v,-u,p["link_thread_envelope_d_mm"]) for u,v in l.link_mount["bolt_centres_local_xy_mm"]]
    feature(s, doc, plane, "Drive link mounting threads",circles(holes),
            p["width_mm"],p["width_mm"]-p["link_thread_depth_mm"],cut=True)


def build_bearing(s, doc, planes, l):
    p = l.bearing
    feature(s, doc, planes[0], "688 bearing envelope",
            circles([(0,0,p["od_mm"]),(0,0,p["id_mm"])]), 0, p["width_mm"])


def build_screw(s, doc, planes, p):
    plane = planes[0]
    feature(s, doc, plane, "Nominal shank", circles([(0,0,p["shaft_d_mm"])]), 0, -p["length_mm"])
    feature(s, doc, plane, "Socket head", circles([(0,0,p["head_d_mm"])]), 0, p["head_height_mm"])
    feature(s, doc, plane, "Hex socket", hexagon(0,0,p["socket_across_flats_mm"]),
            p["head_height_mm"], p["head_height_mm"]-p["socket_depth_mm"], cut=True)


def open_doc(s, path, kind):
    c = s.invoke
    out = c(s.app, "OpenDoc6", str(path), kind, 65 if kind==2 else 1, "", I4, I4, outputs=True)
    loaded = out["value"]
    require(loaded and Path(c(loaded,"GetPathName")).resolve() == path.resolve(), f"Path for {path}: {out}")
    try:
        warnings = out["byref"]["5"]
        allowed = (0,NEEDS_REGEN_ON_LOAD) if kind==2 else (0,)
        require(out["byref"]["4"]==0 and warnings in allowed, f"Open {path.name}: {out}")
        active = c(s.app, "ActivateDoc3", c(loaded,"GetTitle"), False, 2, I4, outputs=True)
        require(active["value"] and not active["byref"]["3"], f"Activate {path.name}: {active}")
        require(Path(c(active["value"], "GetPathName")).resolve() == path.resolve(), f"Active path for {path}")
        return active["value"],warnings
    except Exception:
        if not out["byref"]["5"] & 128:  # swFileLoadWarning_AlreadyOpen
            close_doc(s,loaded)
        raise


def close_doc(s, doc):
    s.invoke(s.app, "CloseDoc", s.invoke(doc, "GetTitle"))


def new_doc(s, template_code):
    template = s.invoke(s.app, "GetUserPreferenceStringValue", template_code)
    doc = s.invoke(s.app, "NewDocument", template, 0, 0., 0.)
    require(doc, f"Cannot create document from {template}")
    return doc


def preset_view(s, doc):
    s.invoke(doc, "ShowNamedView2", "", 7)
    s.invoke(doc, "ViewZoomtofit2")


def body_bounds(s, body):
    bounds = []
    for sign in (-1.,1.):
        row = []
        for axis in range(3):
            direction = [sign if j == axis else 0. for j in range(3)]
            r = s.invoke(body, "GetExtremePoint", *direction, R8, R8, R8, outputs=True)
            require(r["value"], f"Cannot measure body extent {direction}")
            row.append(r["byref"][str(3+axis)]/MM)
        bounds.append(row)
    return bounds


def cylinders(s, body):
    measured = []
    for face in s.invoke(body, "GetFaces"):
        surface = s.invoke(face, "GetSurface")
        if s.invoke(surface, "IsCylinder"):
            v = s.get(surface, "CylinderParams")
            for axis in range(3):
                if abs(v[axis+3]) > 1-1e-8:
                    center = [v[j]/MM for j in range(3) if axis != j]
                    sig = [axis, *center, 2*v[6]/MM]
                    measured.append(sig)
    return measured


def stl_volume(data):
    def tetra(coords):
        a,b,c,d,e,f,g,h,i = coords[3:12]
        return (a*(e*i-f*h)+b*(f*g-d*i)+c*(d*h-e*g))/6

    return abs(math.fsum(tetra(tri) for tri in struct.iter_unpack("<12fH", data[84:])))


def build_part(s, l, native, mesh, material, builder, spec):
    c = s.invoke
    doc = new_doc(s, 8)
    try:
        database = Path(c(s.app, "GetExecutablePath"))/"lang"/l.p["materials"]["database"]
        require(database.is_file(), database)
        planes = [f for f in s.features(doc) if c(f, "GetTypeName2") == "RefPlane"]
        for plane, wz in zip(planes[:2], (1,0)):
            t = s.get(s.get(c(plane,"GetSpecificFeature2"),"Transform"),"ArrayData")
            require(abs(t[8]-wz)<1e-8 and (wz or abs(t[7]-1)<1e-8), "Template datum orientation")
        builder(s, doc, planes[:2], spec)
        c(doc, "SetMaterialPropertyName2", "", str(database), material)
        check_material(s,doc,material)
        s.audit(doc, 1)
        preset_view(s, doc)
        s.save(doc, native)
    finally:
        close_doc(s, doc)

    return inspect_part(s,l,native,mesh,material,spec,export_mesh=True)


def check_material(s, doc, material):
    result = s.invoke(doc,"GetMaterialPropertyName2","",{"variant":"VT_BYREF|VT_BSTR","value":""},outputs=True)
    require(result["value"] == material, f"Wanted material {material}, read {result}")
    return result["value"]


def inspect_part(s, l, native, mesh, material, spec, *, export_mesh):
    c = s.invoke
    doc,_ = open_doc(s, native, 1)
    try:
        report, bodies = s.audit(doc, 1)
        report["material"] = check_material(s,doc,material)
        report["bounds_mm"] = body_bounds(s, bodies[0])
        validate_part_geometry(s, l, native.stem, bodies[0], report, spec)
        if export_mesh:
            s.mesh(doc,mesh,l.p["mesh"])
        report["mesh"], measured = inspect_mesh(mesh)
        for actual, expected in zip(report["mesh"]["bounds_mm"], report["bounds_mm"]):
            require(all(abs(a-b) <= 2*l.p["mesh"]["chord_mm"] for a,b in zip(actual,expected)),
                    f"Mesh bounds {mesh.name}: {actual} vs {expected}")
        volume = s.get(c(s.get(doc,"Extension"),"CreateMassProperty"),"Volume")/MM**3
        require(math.isclose(measured,volume,rel_tol=0.01), f"Mesh volume {mesh.name}: {measured} vs {volume}")
        report["volume_mm3"] = volume
        report["mesh"]["volume_mm3"] = measured
        return report
    finally:
        close_doc(s, doc)


def inspect_mesh(path):
    data = path.read_bytes()
    count, = struct.unpack_from("<I",data,80)
    require(count > 0 and len(data)==84+50*count, f"Incomplete STL {path}")
    vertices = [tri[i:i+3] for tri in struct.iter_unpack("<12fH",data[84:]) for i in (3,6,9)]
    bounds = [[fn(vertex[j] for vertex in vertices) for j in range(3)] for fn in (min,max)]
    return dict(triangles=count,bounds_mm=bounds),stl_volume(data)


def validate_part_geometry(s, l, name, body, report, spec):
    bounds = report["bounds_mm"]
    if name == "base_housing":
        i,h = l.p["interface"],l.housing
        expected = [[-h["foot_width_mm"]/2,-h["foot_depth_mm"]/2,i["plate_mm"]],
                    [h["foot_width_mm"]/2,max(h["foot_depth_mm"]/2,l.ear_end),l.follower+h["ear_radius_mm"]]]
        axes = [(2,x,y,i["clearance_d_mm"]) for x,y in l.bolt_xy]+[(2,0,0,i["bore_d_mm"])]
        axes += [(1,x,l.pivot,h[key]) for x in l.centers for key in ("shaft_relief_d_mm","bearing_seat_d_mm")]
        axes += [(1,x,l.follower,l.ear_d) for x in l.centers]
        axes += [(1,l.servo_center+x,l.pivot-v,h["servo_hole_d_mm"]) for x,v in l.servo_holes]
    elif name.startswith("sync_spur_gear_"):
        g = l.gear
        # A cardinal direction can fall in a tooth gap. Cylindrical faces give the exact diameters.
        for sign,row in zip((-1,1),bounds):
            require(all(l.tip_r*math.cos(l.half_step)-1e-5 <= sign*v <= l.tip_r+1e-5 for v in row[:2]),
                    f"{name}: radial envelope {bounds}")
        expected = [[*bounds[0][:2],l.web_back-l.gear_y],
                    [*bounds[1][:2],g["width_mm"]+g["front_pilot_length_mm"]]]
        axes = [(2,0,0,g["journal_d_mm"]),(2,0,0,l.link_mount["pilot_d_mm"])]
        axes += [(2,v,-u,g["link_thread_envelope_d_mm"]) for u,v in l.link_mount["bolt_centres_local_xy_mm"]]
    elif name == "servo":
        expected = [[-l.servo_width/2,-l.servo_height/2,-l.servo_depth],
                    [l.servo_width/2,l.servo_height/2,l.servo["shaft_projection_mm"]]]
        axes = [(2,x,y,l.servo["mount_clearance_d_mm"]) for x,y in l.servo_holes]
    elif name == "bearing_688":
        radius = spec.bearing["od_mm"]/2
        expected = [[-radius,-radius,0],[radius,radius,spec.bearing["width_mm"]]]
        axes = [(2,0,0,spec.bearing[key]) for key in ("od_mm","id_mm")]
    else:
        radius = spec["head_d_mm"]/2
        expected = [[-radius,-radius,-spec["length_mm"]],[radius,radius,spec["head_height_mm"]]]
        axes = [(2,0,0,spec[key]) for key in ("head_d_mm","shaft_d_mm")]
    require(all(math.dist(a,b)<1e-5 for a,b in zip(bounds,expected)),
            f"{name}: CAD bounds {bounds} vs {expected}")
    measured = cylinders(s, body)
    measured_axes = []
    for target in axes:
        nearest = min(measured,key=lambda sig:math.dist(sig,target))
        require(math.dist(nearest,target)<1e-5, f"Missing cylinder {target}")
        measured_axes.append(nearest)
    report["cylinders_axis_center_diameter_mm"] = measured_axes
    if name.startswith("sync_spur_gear_"):
        for label,radius in (("tooth_tip_arcs",l.tip_r),("tooth_root_arcs",l.root_r)):
            count = sum(math.dist(sig,(2,0,0,2*radius))<1e-5 for sig in measured)
            require(count==l.teeth,f"{label}: {count} vs {l.teeth}")
            report[label] = count
        u,v = polar(l.tip_r,spec[1])
        sample = [u*MM,v*MM,l.gear["width_mm"]*MM/2]
        points = (s.invoke(face,"GetClosestPointOn",*sample) for face in s.invoke(body,"GetFaces"))
        require(any(math.dist(hit[:3],sample)<1e-8 for hit in points if hit),f"{name}: tooth phase")
        report["tooth_profile_phase_deg"] = math.degrees(spec[1])


def pose(rotation=IDENTITY, point=(0.,0.,0.)):
    return [[*row, xyz] for row,xyz in zip(rotation,point)]+[[0,0,0,1]]


def drive_pose(x, y, z, phase=0):
    c, s = math.cos(phase), math.sin(phase)
    return pose([[c,-s,0],[0,0,1],[-s,-c,0]], (x,y,z))


def placements(l):
    parts = [
        ("base_mount_flange","base_mount_flange",pose()),
        ("base_housing","base_housing",pose()),
        ("servo","servo",drive_pose(l.servo_center,l.web_back,l.pivot)),
    ]
    for side,x in zip(("left","right"),l.centers):
        parts.extend([
            (f"sync_spur_gear_{side}",f"sync_spur_gear_{side}",drive_pose(x,l.gear_y,l.pivot)),
            (f"bearing_688_{side}","bearing_688",drive_pose(x,l.bearing_y,l.pivot)),
        ])
    for i,(x,y) in enumerate(l.bolt_xy,1):
        parts.append((f"flange_screw_{i}","screw_m6",pose(point=(x,y,l.foot_z))))
    for i,(x,v) in enumerate(l.servo_holes,1):
        screw = pose([[1,0,0],[0,0,-1],[0,1,0]], (l.servo_center+x,l.servo_mount_y,l.pivot-v))
        parts.append((f"servo_screw_{i}","screw_m3",screw))
    return parts


def com_transform(matrix):
    return ([float(matrix[j][i]) for i in range(3) for j in range(3)]+
            [matrix[i][3]*MM for i in range(3)]+[1.,0.,0.,0.])


def row_transform(com):
    return [[com[j*3+i] for j in range(3)]+[com[9+i]/MM] for i in range(3)]+[[0,0,0,1]]


def set_pose(s, comp, matrix):
    c = s.invoke
    util = c(s.app, "GetMathUtility")
    transform = c(util, "CreateTransform", doubles(com_transform(matrix)))
    require(transform, "Create component transform")
    c(comp, "Transform2", transform, op="set_ref")


def mate(s, doc, member, anchor):
    c = s.invoke
    c(doc, "ClearSelection2", True)
    for comp in (member,anchor):
        require(c(comp, "Select4", True, NULL, False), "Select component for mate")
    out = c(doc, "AddMate5", 16, 2, False, 0., 0., 0., 1., 1., 0., 0., 0.,
            False, False, 0, I4, outputs=True)
    require(out["value"] and out["byref"]["14"] == 1, f"Lock mate: {out}")
    require(c(out["value"],"GetMateEntityCount") == 2, "Lock mate references")
    c(doc, "ClearSelection2", True)


def interference(s, doc):
    c = s.invoke
    mgr = s.get(doc, "InterferenceDetectionManager")
    for name,value in [("TreatCoincidenceAsInterference",False),("TreatSubAssembliesAsComponents",False),
                       ("IncludeMultibodyPartInterferences",True),("IgnoreHiddenBodies",False)]:
        c(mgr, name, value, op="set")
    try:
        results = c(mgr, "GetInterferences") or []
        require(c(mgr,"GetInterferenceCount")==len(results),"Interference result count")
        return [dict(volume_mm3=s.get(hit,"Volume")/MM**3,
                     components=[s.get(comp,"Name2") for comp in s.get(hit,"Components")])
                for hit in results]
    finally:
        c(mgr, "Done")


def inspect_assembly(s, doc, directory, l):
    c = s.invoke
    require(c(doc,"ForceRebuild3",False), "Assembly force rebuild")
    rebuild_status = s.get(s.get(doc,"Extension"),"NeedsRebuild2")
    require(rebuild_status==0, f"Assembly rebuild status {rebuild_status}")
    actual = {}
    components = c(doc,"GetComponents",True)
    expected = placements(l)
    constrain = {}
    for comp in components:
        tree_name = s.get(comp,"Name2")
        path = Path(c(comp,"GetPathName")).resolve()
        tx = s.get(s.get(comp,"Transform2"),"ArrayData")
        matches = [item for item in expected if item[0] not in actual
                   and path == (directory/(item[1]+".SLDPRT")).resolve()
                   and math.dist(tx,com_transform(item[2])) < 1e-8]
        require(len(matches)==1, f"{tree_name}: unexpected reference or solved transform: {path}, {tx}")
        asset = matches[0]
        status = c(comp,"GetConstrainedStatus")
        fixed = c(comp,"IsFixed")
        require((asset[0]=="base_mount_flange" and fixed) or (not fixed and status==3),
                f"{tree_name}: fixed {fixed}, constrained status {status}")
        constrain[asset[0]] = dict(status=status, fixed=fixed)
        actual[asset[0]] = row_transform(tx)
    require(len(actual)==len(expected)==len(components), "Assembly component count")

    checked, mates = set(), []
    stack = list(s.features(doc))
    while stack:
        f = stack.pop()
        name = s.get(f,"Name")
        if name in checked:
            continue
        checked.add(name)
        err = c(f,"GetErrorCode2",BOOL,outputs=True)
        require(err["value"]==0 and not err["byref"]["0"], f"Assembly feature {name}: {err}")
        if c(f,"GetTypeName2") == "MateLock":
            native_mate = c(f,"GetSpecificFeature2")
            require(c(native_mate,"GetMateEntityCount")==2, f"Dangling mate {name}")
            mates.append(name)
        child = c(f,"GetFirstSubFeature")
        while child:
            stack.append(child)
            child = c(child,"GetNextSubFeature")
    require(len(mates)==len(expected)-1, f"Mate count: {mates}")
    left,right = [actual[f"sync_spur_gear_{side}"] for side in ("left","right")]
    center_distance = math.dist([row[3] for row in left[:3]], [row[3] for row in right[:3]])
    require(math.isclose(center_distance,2*l.pitch_r,abs_tol=1e-7), "Native gear center distance")
    phase = [math.atan2(-m[2][0],m[0][0])+angle for m,angle in zip((left,right),l.gear_phases)]
    mesh_phase = (phase[1]+phase[0]-math.pi)%(2*l.half_step)
    require(math.isclose(mesh_phase,l.half_step,abs_tol=1e-7), f"Gear phase {phase}")
    hits = interference(s, doc)
    require(not hits, f"Native SolidWorks interference: {hits}")
    mesh = dict(center_distance_mm=center_distance, module_mm=l.module, teeth_per_gear=l.teeth,
                pressure_angle_deg=math.degrees(l.alpha), pitch_diameter_mm=2*l.pitch_r,
                tip_diameter_mm=2*l.tip_r, root_diameter_mm=2*l.root_r, phase_deg=list(map(math.degrees,phase)),
                tangential_backlash_mm=l.gear["backlash_mm"], tip_root_clearance_mm=2*l.pitch_r-l.tip_r-l.root_r)
    return dict(component_count=len(components), constraints=constrain, mates=sorted(mates),
                features_checked=len(checked), errors=0, warnings=0, rebuild_status=rebuild_status,
                interference_count=len(hits),
                gear_mesh=mesh, linkage_interfaces=dict(drive_face_y_mm=l.link_mount["mating_face_assembly_y_mm"],
                    drive_pilot_d_mm=l.link_mount["pilot_d_mm"], drive_bolt_centres_link_local_xy_mm=l.link_mount["bolt_centres_local_xy_mm"],
                    driven_link_rear_face_y_mm=l.p["linkage"]["driven_face_assembly_y_mm"],
                    follower_ear_mating_face_y_mm=l.ear_y, follower_pin_bore_d_mm=l.ear_d)), actual


def build_assembly(s, native, l):
    c = s.invoke
    specs = placements(l)
    folder = native.parent
    opened = []
    doc = None
    try:
        for filename in dict.fromkeys(filename for _,filename,_ in specs):
            path = folder/(filename+".SLDPRT")
            existing = c(s.app,"GetOpenDocumentByName",str(path))
            if existing:
                require(Path(c(existing,"GetPathName")).resolve()==path.resolve()
                        and not c(existing,"GetSaveFlag"), f"Unsaved component or path mismatch: {path}")
            else:
                opened.append(open_doc(s,path,1)[0])
        doc = new_doc(s,9)
        comps = {}
        for item in specs:
            name, filename, matrix = item
            comp = c(doc,"AddComponent5",str(folder/(filename+".SLDPRT")),0,"",False,"",0.,0.,0.)
            require(comp, f"Insert {name}")
            c(doc, "ClearSelection2", True)
            fixed = c(comp,"IsFixed")
            if fixed:
                require(c(comp,"Select4",False,NULL,False), "Select anchor")
                c(doc,"UnfixComponent")
            set_pose(s,comp,matrix)
            if name=="base_mount_flange":
                require(c(comp,"Select4",False,NULL,False), "Select flange")
                c(doc,"FixComponent")
            comps[name] = comp
        for name, comp in comps.items():
            if name == "base_mount_flange":
                continue
            parent = {"base_housing":"base_mount_flange","servo":"base_housing"}.get(name,"base_housing")
            mate(s, doc, comp, comps[parent])
        inspect_assembly(s,doc,folder,l)
        preset_view(s,doc)
        s.save(doc,native)
    finally:
        if doc:
            close_doc(s,doc)
        for current in opened:
            close_doc(s,current)


def check_manifest(manifest, folder):
    require(manifest["mesh_units"]=="mm" and manifest["version"]=="v1", "Manifest version / units")
    ids = [entry["id"] for entry in manifest["parts"]]
    require(len(ids)==len(set(ids)), "Duplicate asset IDs")
    for entry in manifest["parts"]:
        name = entry["mesh"]
        manifest_entry({k: entry[k] for k in ("id","category","material_class")},
                       name,entry["transform"],entry["mass_kg"])
        data = (folder/name).read_bytes()
        count, = struct.unpack_from("<I",data,80)
        require(count > 0 and len(data)==84+50*count, f"Incomplete STL {name}")


def part_specs(l):
    mats = l.p["materials"]
    steel = mats["drivetrain_steel"]
    fasteners = l.p["drivetrain"]["fasteners"]
    return {
        "base_housing": (mats["structural"],"喷砂银铝",build_housing,l),
        "servo": (mats["servo_housing"],"哑光黑胶",build_servo,l),
        "sync_spur_gear_left": (steel,"拉丝钢",build_gear,(l,l.gear_phases[0])),
        "sync_spur_gear_right": (steel,"拉丝钢",build_gear,(l,l.gear_phases[1])),
        "bearing_688": (steel,"拉丝钢",build_bearing,l),
        "screw_m6": (steel,"拉丝钢",build_screw,fasteners["flange"]),
        "screw_m3": (steel,"拉丝钢",build_screw,fasteners["servo"]),
    }


def verify_and_report(s, native, l, reports, parts):
    doc, load_warning = open_doc(s,native,2)
    try:
        assembly,actual = inspect_assembly(s,doc,native.parent,l)
        assembly["open_warning_code"] = load_warning
    finally:
        close_doc(s,doc)
    additions = []
    for asset,filename,_ in placements(l):
        if asset == "base_mount_flange":
            continue
        part = dict(id=asset, category="自制结构件" if asset=="base_housing" else "标准件占位体",
                    material_class=parts[filename][1],solid_count=1)
        additions.append(manifest_entry(part,filename+".stl",actual[asset],reports[filename]["mass_kg"]))
    report = dict(version=l.p["version"],parts=reports,assembly=assembly,mesh_settings=l.p["mesh"])
    return report, additions


def publish_report(stage, report, additions, verified, manifest_path):
    previous = manifest_path.read_bytes()
    manifest = json.loads(previous)
    manifest["parts"].extend(additions)
    check_manifest(manifest,manifest_path.parent)
    write_json(stage/verified.name,report)
    write_json(stage/manifest_path.name,manifest)
    require(manifest_path.read_bytes()==previous,"Manifest changed while the drivetrain was building")
    (stage/verified.name).rename(verified)
    (stage/manifest_path.name).replace(manifest_path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,default=PROJECT,
                        help="Build root containing the completed 01 flange and asset manifest")
    root = parser.parse_args().output.resolve()
    p = json.loads((PROJECT/"params/v1/baseline.json").read_text(encoding="utf8"))
    l = Layout(p)
    parts = part_specs(l)
    cad, export = root/"cad"/p["version"], root/"export"/p["version"]
    manifest_path = export/"manifest.json"
    manifest = json.loads(manifest_path.read_bytes())
    check_manifest(manifest,export)
    require(set(entry["id"] for entry in manifest["parts"]) >= {"base_mount_flange"}, "Ticket 01 manifest")
    primary = cad/"base_mount_flange.SLDPRT"
    require(primary.is_file(), f"Build the ticket 01 flange first: {primary}")
    native = cad/(ASSEMBLY+".SLDASM")
    verified = cad/(ASSEMBLY+"_verification.json")
    outputs = [cad/(part+".SLDPRT") for part in parts]+[export/(part+".stl") for part in parts]
    require(not any(path.exists() for path in [*outputs,native,verified]),
            "02 outputs already exist. Replay into a separate root.")
    published = []
    with tempfile.TemporaryDirectory(dir=root,prefix=".drivetrain-") as tmp:
        stage = Path(tmp)
        reports = {}
        with Session() as s:
            for name,(material,_,builder,spec) in parts.items():
                print(f"Building {name}",flush=True)
                reports[name] = build_part(s,l,stage/(name+".SLDPRT"),stage/(name+".stl"),material,builder,spec)
            try:
                for final in outputs:
                    (stage/final.name).rename(final)
                    published.append(final)
                print("Assembling and checking native SolidWorks mates and interference",flush=True)
                published.extend([native,verified])
                build_assembly(s,native,l)
                report, additions = verify_and_report(s,native,l,reports,parts)
                publish_report(stage,report,additions,verified,manifest_path)
            except Exception:
                for path in reversed(published):
                    path.unlink(missing_ok=True)
                raise
    assembly = report["assembly"]
    print(json.dumps(dict(parts=len(parts),components=assembly["component_count"],
                          housing_mass_kg=reports["base_housing"]["mass_kg"],
                          interference_count=assembly["interference_count"]),ensure_ascii=True))


if __name__ == "__main__":
    main()
