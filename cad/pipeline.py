"""Shared SolidWorks part build and seam A checks. Lengths at the COM boundary are metres."""
import json
import math
import struct
import subprocess
import sys
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]
NULL = {"variant": "VT_DISPATCH", "value": None}
I4 = {"variant": "VT_BYREF|VT_I4", "value": 0}
BOOL = {"variant": "VT_BYREF|VT_BOOL", "value": False}
MATERIAL_CLASSES = {"喷砂银铝", "枪灰阳极铝", "拉丝钢", "黄铜", "哑光黑胶"}


def require(test, message):
    if not test:
        raise RuntimeError(message)


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf8")


class Session:
    def __enter__(self):
        self.server = subprocess.Popen([sys.executable, "-B", "sw_mcp_server.py"],
                                       cwd=PROJECT.parents[1], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.seq = 0
        self.request("initialize", {"protocolVersion": "2025-03-26", "capabilities": {},
                                    "clientInfo": {"name": "gripper-p2", "version": "1"}})
        self.server.stdin.write(b'{"jsonrpc":"2.0","method":"notifications/initialized"}\n')
        self.app = self.tool("connect_solidworks", {})["application"]
        return self

    def __exit__(self, *exc):
        self.server.stdin.close()
        try:
            self.server.wait(timeout=10)
        except subprocess.TimeoutExpired:
            # A busy SolidWorks session can delay COM teardown after the requests finish.
            self.server.kill()
            self.server.wait()
        finally:
            self.server.stdout.close()

    def request(self, method, params):
        self.seq += 1
        self.server.stdin.write((json.dumps(dict(jsonrpc="2.0", id=self.seq, method=method, params=params)) + "\n").encode())
        self.server.stdin.flush()
        reply = json.loads(self.server.stdout.readline())
        return reply["result"]

    def tool(self, name, arguments):
        result = self.request("tools/call", dict(name=name, arguments=arguments))
        require(not result.get("isError"), str(result["content"]))
        return result["structuredContent"]

    def invoke(self, obj, member, *args, op="call", outputs=False):
        target = obj["handle"] if isinstance(obj, dict) else obj
        result = self.tool("invoke_solidworks", dict(target=target, member=member, operation=op, args=args))
        return result if outputs else result["value"]

    def get(self, obj, member):
        return self.invoke(obj, member, op="get")

    def features(self, doc):
        feat = self.invoke(doc, "FirstFeature")
        while feat:
            yield feat
            feat = self.invoke(feat, "GetNextFeature")

    def extrude_circles(self, doc, plane, circles, depth_mm, reverse=False):
        c = self.invoke
        sm = self.get(doc, "SketchManager")
        c(doc, "ClearSelection2", True)
        require(c(plane, "Select2", False, 0), "Select datum plane")
        c(sm, "InsertSketch", True)
        c(sm, "AddToDB", True, op="set")
        try:
            for x, y, diameter in circles:
                seg = c(sm, "CreateCircleByRadius", x/1000, y/1000, 0., diameter/2000)
                require(c(seg, "Select4", False, NULL), "Select circle")
                c(doc, "SketchAddConstraints", "sgFIXED")
        finally:
            c(sm, "AddToDB", False, op="set")
        c(doc, "ClearSelection2", True)
        fm = self.get(doc, "FeatureManager")
        require(c(fm, "FeatureExtrusion2", True, False, reverse, 0, 0, depth_mm/1000, 0.,
                  False, False, False, False, 0., 0., False, False, False, False,
                  True, True, True, 0, 0., False), "Extrusion failed")

    def audit(self, doc, expected_bodies):
        c = self.invoke
        require(c(doc, "ForceRebuild3", False), "ForceRebuild3 failed")
        sketches = {}
        checked = set()
        def visit(f):
            name = self.get(f, "Name")
            if name in checked:
                return
            checked.add(name)
            status = c(f, "GetErrorCode2", BOOL, outputs=True)
            require(status["value"] == 0 and not status["byref"]["0"], f"{name}: {status}")
            if c(f, "GetTypeName2") in ("ProfileFeature", "3DProfileFeature"):
                sk = c(f, "GetSpecificFeature2")
                sketches[name] = c(sk, "GetConstrainedStatus")
            child = c(f, "GetFirstSubFeature")
            while child:
                visit(child)
                child = c(child, "GetNextSubFeature")
        for feat in self.features(doc):
            visit(feat)
        require(sketches and all(x == 3 for x in sketches.values()), f"Sketch status {sketches}")
        bodies = c(doc, "GetBodies2", 0, False)
        require(len(bodies) == expected_bodies, "Solid count")
        mass = self.get(c(self.get(doc, "Extension"), "CreateMassProperty"), "Mass")
        require(mass > 0, "Measured mass")
        return dict(sketches=sketches, features_checked=len(checked), errors=0, warnings=0,
                    solid_count=len(bodies), mass_kg=mass), bodies

    def save(self, doc, path):
        result = self.invoke(self.get(doc, "Extension"), "SaveAs", str(path), 0, 1, NULL, I4, I4, outputs=True)
        require(result["value"] and not any(result["byref"].values()) and path.stat().st_size, str(result))

    def mesh(self, doc, path, settings):
        c = self.invoke
        prefs = [("Integer", 78, 3), ("Integer", 211, 0), ("Double", 2, settings["chord_mm"]/1000),
                 ("Double", 3, math.radians(settings["angle_deg"])), ("Toggle", 69, True),
                 ("Toggle", 70, False), ("Toggle", 71, True)]
        old = [(kind, key, c(self.app, "GetUserPreference"+kind+("Value" if kind!="Toggle" else ""), key))
               for kind, key, value in prefs]
        def put(kind, key, value):
            c(self.app, "SetUserPreference"+kind+("Value" if kind!="Toggle" else ""), key, value)
        try:
            for setting in prefs:
                put(*setting)
            self.save(doc, path)
        finally:
            for setting in old:
                put(*setting)
        data = path.read_bytes()
        triangles, = struct.unpack_from("<I", data, 80)
        require(triangles > 0 and len(data) == 84 + triangles*50, "Invalid binary STL")
        vertices = [v[i:i+3] for v in struct.iter_unpack("<12fH", data[84:]) for i in (3,6,9)]
        return dict(triangles=triangles, bounds_mm=[[f(v[i] for v in vertices) for i in range(3)] for f in (min,max)])


def manifest_entry(part, mesh_path, matrix, mass):
    require(part["material_class"] in MATERIAL_CLASSES and part["category"] in {"自制结构件","标准件占位体"},
            "Unknown asset category")
    require(len(matrix)==4 and all(len(row)==4 and all(map(math.isfinite,row)) for row in matrix), "Pose")
    require(mass > 0 and Path(mesh_path).name == mesh_path, "Asset fields")
    return {**part, "mesh": mesh_path, "transform": matrix, "mass_kg": mass}

