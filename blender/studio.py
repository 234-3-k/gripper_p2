"""无影棚背景、三点棚拍布光与固定机位相机装配。"""
import math
import bpy
import bmesh
from mathutils import Vector

from materials import build_studio_backdrop_material


def _aim_object_at(obj, location, target):
    """将灯光或相机精确定向到目标点（-Z 轴对准目标，+Z 尽量朝上）。"""
    loc = Vector(location)
    tgt = Vector(target)
    obj.location = loc
    direction = (tgt - loc).normalized()
    rot_quat = direction.to_track_quat("-Z", "Y")
    obj.rotation_euler = rot_quat.to_euler()


def build_cyclorama(collection, cyc_cfg):
    """生成 360° 无缝弧形棚拍背景穹底（任意水平机位均无边缘穿帮）。"""
    flat_radius = float(cyc_cfg.get("flat_radius_m", 1.8))
    curve_radius = float(cyc_cfg.get("curve_radius_m", 0.9))
    wall_height = float(cyc_cfg.get("back_height_m", 2.4))
    curve_segments = int(cyc_cfg.get("curve_segments", 20))
    radial_segments = int(cyc_cfg.get("radial_segments", 64))

    # 构造 R-Z 剖面：中心原点 -> 平坦地面 -> 平滑圆弧上翘 -> 垂直背墙
    profile = [(0.0, 0.0), (flat_radius * 0.5, 0.0), (flat_radius, 0.0)]
    for i in range(1, curve_segments + 1):
        theta = (math.pi * 0.5) * (i / curve_segments)
        r = flat_radius + curve_radius * math.sin(theta)
        z = curve_radius * (1.0 - math.cos(theta))
        profile.append((r, z))
    if wall_height > curve_radius:
        profile.append((flat_radius + curve_radius, wall_height))

    bm = bmesh.new()
    center_v = bm.verts.new((0.0, 0.0, 0.0))
    prev_ring = None

    for r, z in profile[1:]:
        ring = []
        for j in range(radial_segments):
            ang = (2.0 * math.pi) * (j / radial_segments)
            ring.append(bm.verts.new((r * math.cos(ang), r * math.sin(ang), z)))
        if prev_ring is None:
            for j in range(radial_segments):
                jn = (j + 1) % radial_segments
                bm.faces.new((center_v, ring[j], ring[jn]))
        else:
            for j in range(radial_segments):
                jn = (j + 1) % radial_segments
                bm.faces.new((prev_ring[j], ring[j], ring[jn], prev_ring[jn]))
        prev_ring = ring

    mesh = bpy.data.meshes.new("StudioCycloramaMesh")
    bm.to_mesh(mesh)
    bm.free()

    for poly in mesh.polygons:
        poly.use_smooth = True

    obj = bpy.data.objects.new("StudioCyclorama", mesh)
    collection.objects.link(obj)
    obj.data.materials.append(build_studio_backdrop_material("mat_studio_cyclorama", cyc_cfg))
    return obj


def configure_world(scene, world_cfg):
    """配置柔和浅灰白棚拍环境光（带垂直微渐变以提供金属真实反射对比）。"""
    world = scene.world
    if world is None:
        world = bpy.data.worlds.new("StudioWorld")
        scene.world = world
    if hasattr(world, "use_nodes") and not world.use_nodes:
        world.use_nodes = True

    tree = world.node_tree
    nodes = tree.nodes
    links = tree.links
    nodes.clear()

    out = nodes.new("ShaderNodeOutputWorld")
    out.location = (540, 0)

    bg = nodes.new("ShaderNodeBackground")
    bg.location = (300, 0)
    bg.inputs["Strength"].default_value = float(world_cfg.get("strength", 0.45))
    links.new(bg.outputs["Background"], out.inputs["Surface"])

    tex_coord = nodes.new("ShaderNodeTexCoord")
    tex_coord.location = (-560, 0)

    sep_xyz = nodes.new("ShaderNodeSeparateXYZ")
    sep_xyz.location = (-360, 0)
    links.new(tex_coord.outputs["Generated"], sep_xyz.inputs["Vector"])

    ramp = nodes.new("ShaderNodeValToRGB")
    ramp.location = (-100, 0)
    elements = ramp.color_ramp.elements
    elements[0].position = 0.0
    elements[0].color = (*world_cfg["color_bottom"], 1.0)
    elements[1].position = 1.0
    elements[1].color = (*world_cfg["color_top"], 1.0)
    mid = elements.new(0.48)
    mid.color = (*world_cfg["color_horizon"], 1.0)

    links.new(sep_xyz.outputs["Z"], ramp.inputs["Fac"])
    links.new(ramp.outputs["Color"], bg.inputs["Color"])


def setup_studio_lights(collection, lights_cfg):
    """创建三点棚拍柔光灯组与顶棚补光箱。"""
    created = []
    for cfg in lights_cfg:
        light_data = bpy.data.lights.new(name=cfg["name"], type=cfg.get("type", "AREA"))
        light_data.shape = cfg.get("shape", "RECTANGLE")
        light_data.size = float(cfg.get("size_x_m", 0.4))
        light_data.size_y = float(cfg.get("size_y_m", 0.4))
        light_data.color = tuple(float(c) for c in cfg.get("color", [1.0, 1.0, 1.0]))
        light_data.energy = float(cfg.get("energy", 20.0))

        light_obj = bpy.data.objects.new(name=cfg["name"], object_data=light_data)
        collection.objects.link(light_obj)
        _aim_object_at(light_obj, cfg["location_m"], cfg["target_m"])
        created.append(light_obj)
    return created


def setup_camera(scene, collection, name="StudioCamera"):
    """创建或获取主摄影机并设为当前活动机位。"""
    cam_data = bpy.data.cameras.new(name=name)
    cam_data.sensor_width = 36.0
    cam_data.clip_start = 0.005
    cam_data.clip_end = 20.0

    cam_obj = bpy.data.objects.new(name=name, object_data=cam_data)
    collection.objects.link(cam_obj)
    scene.camera = cam_obj
    return cam_obj


def apply_camera_preset(cam_obj, cam_cfg):
    """按参数化机位配置更新相机位置、焦距与景深。"""
    cam_obj.data.lens = float(cam_cfg.get("lens_mm", 85.0))
    _aim_object_at(cam_obj, cam_cfg["location_m"], cam_cfg["target_m"])

    use_dof = bool(cam_cfg.get("use_dof", False))
    cam_obj.data.dof.use_dof = use_dof
    if use_dof:
        focus_dist = (Vector(cam_cfg["target_m"]) - Vector(cam_cfg["location_m"])).length
        cam_obj.data.dof.focus_distance = focus_dist
        cam_obj.data.dof.aperture_fstop = float(cam_cfg.get("fstop", 8.0))
