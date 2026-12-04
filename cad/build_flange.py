"""Run with the same Python interpreter as sw_junior. Optional --output DIR for a separate build."""
import argparse
import json
import math
import tempfile
from pathlib import Path

from pipeline import PROJECT, Session, I4, manifest_entry, require, write_json


def verify_motion(p):
    k, d, gears = p["kinematics"], p["dimensions"], p["drivetrain"]
    centers = gears["center_distance_mm"]
    require(math.isclose(gears["gear_module_mm"]*gears["gear_teeth"], centers), "Pitch circles")
    length, pitch = d["link_length_mm"], d["pivot_spacing_vertical_mm"]
    low, high = k["height_range_mm"]
    poses = []
    for angle, expected_gap in [(k["close_angle_deg"], k["stroke_min_mm"]), (0, None),
                                (k["open_angle_deg"], k["stroke_max_mm"])]:
        theta = math.radians(angle)
        sides = []
        for sign in (-1, 1):
            a = (sign*centers/2, d["drive_pivot_height_mm"])
            b = (a[0], a[1]+pitch)
            v = (sign*length*math.sin(theta), length*math.cos(theta))
            c = (a[0]+v[0], a[1]+v[1])
            e = (c[0], c[1]+pitch)
            require(abs(math.dist(b,e)-length)<1e-8 and abs(math.dist(a,c)-length)<1e-8, "Loop closure")
            require(min(abs(a[0]),abs(c[0])) > d["link_width_mm"]/2, "Link crosses symmetry plane")
            sides.append(dict(pins_xz_mm=[a,b,c,e], pad_x_mm=e[0]-sign*d["finger_pad_inset_mm"]))
        gap = sides[1]["pad_x_mm"]-sides[0]["pad_x_mm"]
        height = e[1]+d["tip_above_upper_pin_mm"]+p["interface"]["pilot_height_mm"]
        require(low <= height <= high, "Height envelope")
        require(expected_gap is None or abs(gap-expected_gap)<1e-8, "Stroke endpoint")
        poses.append(dict(angle_deg=angle, gap_mm=round(gap,8), overall_height_mm=height, sides=sides))
    require(-90 < k["close_angle_deg"] < 0 < k["open_angle_deg"] < 90, "Envelope extrema")
    return dict(gear_center_distance_mm=centers, poses=poses, frame="XZ, Z=0 at robot mounting face")


def pattern(i):
    def circle(angle, diameter):
        a = math.radians(angle)
        return (i["pcd_mm"]/2*math.cos(a), i["pcd_mm"]/2*math.sin(a), diameter)
    bolts = [circle(i["bolt_phase_deg"]+j*360/i["bolt_count"], i["clearance_d_mm"]) for j in range(i["bolt_count"])]
    return bolts + [circle(i["pin_phase_deg"], i["pin_d_mm"])]


def check_geometry(s, body, i):
    cylinders = []
    for face in s.invoke(body, "GetFaces"):
        surf = s.invoke(face, "GetSurface")
        if s.invoke(surf, "IsCylinder"):
            x,y,z,dx,dy,dz,r = s.get(surf, "CylinderParams")
            require(abs(abs(dz)-1)<1e-8, "Cylinder axis")
            cylinders.append((x*1000,y*1000,2000*r))
    expected = pattern(i)+[(0,0,i[key]) for key in ("outer_d_mm","bore_d_mm","pilot_d_mm")]
    for dims in expected:
        require(any(math.dist(dims,v)<1e-5 for v in cylinders), f"Missing cylindrical feature {dims}: {cylinders}")
    bolt_pcd = [2*math.hypot(x,y) for x,y,d in cylinders if abs(d-i["clearance_d_mm"])<1e-5]
    require(len(bolt_pcd)==i["bolt_count"], "Bolt count")
    for direction, extent in [(1, i["plate_mm"]),(-1,-i["pilot_height_mm"])]:
        refs = [{"variant":"VT_BYREF|VT_R8","value":0.} for _ in range(3)]
        r = s.invoke(body,"GetExtremePoint",0.,0.,float(direction),*refs,outputs=True)
        require(r["value"] and abs(1000*r["byref"]["5"]-extent)<1e-5, "Axial extent")
    return bolt_pcd


def build(s,p,native,mesh):
    c = s.invoke
    i, part = p["interface"], p["part"]
    template = c(s.app, "GetUserPreferenceStringValue", 8)
    doc = c(s.app, "NewDocument", template, 0, 0., 0.)
    require(doc, f"NewDocument with {template}")
    title = c(doc,"GetTitle")
    try:
        plane = next(f for f in s.features(doc) if c(f, "GetTypeName2")=="RefPlane")
        s.extrude_circles(doc,plane,[(0,0,i["outer_d_mm"]),(0,0,i["bore_d_mm"])]+pattern(i),i["plate_mm"])
        s.extrude_circles(doc,plane,[(0,0,i["pilot_d_mm"]),(0,0,i["bore_d_mm"])],i["pilot_height_mm"],True)
        database = Path(c(s.app,"GetExecutablePath")).parent / "lang" / p["materials"]["database"]
        if not database.exists():
            database = Path(c(s.app,"GetExecutablePath")) / "lang" / p["materials"]["database"]
        require(database.is_file(), str(database))
        c(doc,"SetMaterialPropertyName2","",str(database),p["materials"]["structural"])
        def inspect(doc):
            result, bodies = s.audit(doc,part["solid_count"])
            result["bolt_pcd_mm"] = check_geometry(s,bodies[0],i)
            material = c(doc,"GetMaterialPropertyName2","",{"variant":"VT_BYREF|VT_BSTR","value":""},outputs=True)
            require(material["value"]==p["materials"]["structural"],str(material))
            result["material"] = material["value"]
            return result
        inspect(doc)
        c(doc,"ShowNamedView2","",7)
        c(doc,"ViewZoomtofit2")
        s.save(doc,native)
        title = c(doc,"GetTitle")
        c(s.app,"CloseDoc",title)
        title = None
        r = c(s.app,"OpenDoc6",str(native),1,1,"",I4,I4,outputs=True)
        require(r["value"] and not any(r["byref"].values()), str(r))
        doc = r["value"]
        title = c(doc,"GetTitle")
        require(Path(c(doc,"GetPathName")).resolve()==native.resolve(),"Reopened path")
        report = inspect(doc)
        report["mesh"] = s.mesh(doc,mesh,p["mesh"])
        lo,hi = report["mesh"]["bounds_mm"]
        for v,expected in zip(lo+hi,[-i["outer_d_mm"]/2]*2+[-i["pilot_height_mm"]]+[i["outer_d_mm"]/2]*2+[i["plate_mm"]]):
            require(abs(v-expected) <= 2*p["mesh"]["chord_mm"],f"STL dimensions {lo}, {hi}")
        return report
    finally:
        if title:
            c(s.app,"CloseDoc",title)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,default=PROJECT)
    args = parser.parse_args()
    p = json.loads((PROJECT/"params/v1/baseline.json").read_text(encoding="utf8"))
    poses = verify_motion(p)
    version, name = p["version"], p["part"]["id"]
    root = args.output.resolve()
    native = root/"cad"/version/(name+".SLDPRT")
    mesh = root/"export"/version/(name+".stl")
    files = [native,mesh,mesh.with_name("manifest.json"),native.with_name("verification.json")]
    require(not any(path.exists() for path in files),"Destination already exists. Use --output with an empty directory.")
    root.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(dir=root,prefix=".flange-") as tmp:
        temp = Path(tmp)
        with Session() as s:
            report = build(s,p,temp/native.name,temp/mesh.name)
        report["kinematics"] = poses
        identity = [[int(i==j) for i in range(4)] for j in range(4)]
        entry = manifest_entry(p["part"],mesh.name,identity,report["mass_kg"])
        write_json(temp/"manifest.json",dict(version=version,mesh_units="mm",transform_convention="row-major, local to assembly, translation mm",parts=[entry]))
        write_json(temp/"verification.json",report)
        for path in files:
            path.parent.mkdir(parents=True,exist_ok=True)
            (temp/path.name).rename(path)
        print(json.dumps(report,ensure_ascii=True))


if __name__ == "__main__":
    main()

