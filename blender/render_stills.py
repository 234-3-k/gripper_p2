"""消费资产清单的 Blender 自动化静帧渲染主入口（支持 Cycles OptiX 与接缝 B 自检）。"""
import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

import bpy
from mathutils import Matrix, Vector

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from materials import audit_materials, build_material_library
from studio import apply_camera_preset, build_cyclorama, configure_world, setup_camera, setup_studio_lights


def parse_args():
    argv = sys.argv
    if "--" in argv:
        argv = argv[argv.index("--") + 1 :]
    else:
        argv = []

    parser = argparse.ArgumentParser(description="Render gripper_p2 still suite from manifest.json")
    parser.add_argument("--manifest", required=True, help="Path to export/<version>/manifest.json")
    parser.add_argument("--config", default=str(SCRIPT_DIR / "render_config.json"), help="Path to render_config.json")
    parser.add_argument("--output-dir", required=True, help="Directory for output PNGs")
    parser.add_argument("--shots", default="", help="Comma-separated shot names (default: all in config)")
    parser.add_argument("--configuration", default="", help="Assembly configuration name (default: manifest default)")
    parser.add_argument("--samples", type=int, default=0, help="Override Cycles samples")
    parser.add_argument("--resolution", default="", help="Override resolution WxH, e.g. 640x360")
    parser.add_argument("--device-preference", default="", help="Comma-separated backend order, e.g. OPTIX,CUDA,CPU")
    parser.add_argument("--require-gpu", action="store_true", help="Fail if Cycles falls back to CPU")
    parser.add_argument("--save-blend", default="", help="Optional path to save configured .blend file")
    parser.add_argument("--report", default="", help="Output JSON report path")
    return parser.parse_args(argv)


def clear_scene():
    """清空默认启动场景中的网格、灯光、相机与孤立数据块。"""
    bpy.ops.wm.read_factory_settings(use_empty=True)


def configure_cycles(scene, render_cfg, device_pref, samples_override, res_override, require_gpu):
    """配置 Cycles 光追引擎、色彩管理与 GPU/OptiX 设备选择。"""
    scene.render.engine = "CYCLES"
    scene.unit_settings.system = "METRIC"
    scene.unit_settings.scale_length = 1.0

    res = render_cfg["resolution"]
    if res_override:
        w_str, h_str = res_override.lower().split("x")
        res = [int(w_str), int(h_str)]
    scene.render.resolution_x = int(res[0])
    scene.render.resolution_y = int(res[1])
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGBA"
    scene.render.image_settings.color_depth = "8"

    samples = samples_override if samples_override > 0 else int(render_cfg["samples"])
    scene.cycles.samples = samples
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.adaptive_threshold = float(render_cfg.get("adaptive_threshold", 0.015))
    scene.cycles.max_bounces = int(render_cfg.get("max_bounces", 8))
    scene.cycles.diffuse_bounces = int(render_cfg.get("diffuse_bounces", 4))
    scene.cycles.glossy_bounces = int(render_cfg.get("glossy_bounces", 4))
    scene.cycles.transmission_bounces = int(render_cfg.get("transmission_bounces", 8))
    scene.cycles.transparent_max_bounces = int(render_cfg.get("transparent_max_bounces", 12))
    scene.cycles.use_denoising = True

    # 色彩管理（兼容 Blender 4.5 与 5.3 Look 命名）
    cm = render_cfg.get("color_management", {})
    try:
        scene.view_settings.view_transform = cm.get("view_transform", "AgX")
    except Exception:
        pass
    for look_name in cm.get("look_candidates", ["None"]):
        try:
            scene.view_settings.look = look_name
            break
        except Exception:
            continue
    scene.view_settings.exposure = float(cm.get("exposure", 0.0))

    prefs = bpy.context.preferences.addons["cycles"].preferences
    active_backend = "CPU"
    active_devices = []

    for backend in device_pref:
        if backend == "CPU":
            scene.cycles.device = "CPU"
            active_backend = "CPU"
            active_devices = ["CPU"]
            break
        try:
            prefs.compute_device_type = backend
            prefs.refresh_devices()
            devs = list(prefs.get_devices_for_type(backend))
            gpu_devs = [d for d in devs if d.type == backend]
            if not gpu_devs:
                continue
            for d in devs:
                d.use = (d.type == backend)
            scene.cycles.device = "GPU"
            active_backend = backend
            active_devices = [d.name for d in gpu_devs]
            break
        except Exception:
            continue

    if require_gpu and active_backend == "CPU":
        raise RuntimeError(f"GPU required, but Cycles fell back to CPU (tried {device_pref})")

    # 优先尝试 OptiX 降噪，不可用时回退 OpenImageDenoise
    denoiser_used = "NONE"
    for dn in render_cfg.get("denoiser_preference", ["OPENIMAGEDENOISE"]):
        if dn == "OPTIX" and active_backend != "OPTIX":
            continue
        try:
            scene.cycles.denoiser = dn
            denoiser_used = dn
            break
        except Exception:
            continue

    return {
        "blender_version": bpy.app.version_string,
        "engine": scene.render.engine,
        "active_backend": active_backend,
        "active_devices": active_devices,
        "denoiser": denoiser_used,
        "samples": samples,
        "resolution": [scene.render.resolution_x, scene.render.resolution_y],
        "view_transform": scene.view_settings.view_transform,
        "look": scene.view_settings.look,
    }


def _matrix_from_manifest(rows):
    """将清单内 4x4 行主序矩阵（平移为 mm）转换为 Blender 世界变换矩阵（平移为 m）。"""
    m = Matrix((
        (float(rows[0][0]), float(rows[0][1]), float(rows[0][2]), float(rows[0][3]) * 0.001),
        (float(rows[1][0]), float(rows[1][1]), float(rows[1][2]), float(rows[1][3]) * 0.001),
        (float(rows[2][0]), float(rows[2][1]), float(rows[2][2]), float(rows[2][3]) * 0.001),
        (0.0, 0.0, 0.0, 1.0),
    ))
    return m


def import_manifest_parts(manifest, manifest_dir, collection, mat_library, config_name):
    """按唯一 STL 网格缓存导入并实例化全部零件，确保物理尺寸为米且 scale=(1,1,1)。"""
    mesh_cache = {}
    missing_meshes = []

    for part in manifest["parts"]:
        mesh_rel = part["mesh"]
        if mesh_rel in mesh_cache:
            continue
        mesh_path = (manifest_dir / mesh_rel).resolve()
        if not mesh_path.is_file():
            missing_meshes.append(str(mesh_path))
            continue

        # 关键：global_scale=1.0 导入后直接缩放到 Mesh 顶点，再赋 matrix_world 不会丢缩放
        bpy.ops.wm.stl_import(
            filepath=str(mesh_path),
            global_scale=1.0,
            forward_axis="Y",
            up_axis="Z",
        )
        temp_obj = bpy.context.active_object
        mesh_data = temp_obj.data
        mesh_data.name = f"mesh_{Path(mesh_rel).stem}"
        mesh_data.transform(Matrix.Scale(0.001, 4))
        mesh_data.update()
        for poly in mesh_data.polygons:
            poly.use_smooth = True
        bpy.data.objects.remove(temp_obj, do_unlink=True)
        mesh_cache[mesh_rel] = mesh_data

    if missing_meshes:
        raise FileNotFoundError(f"Missing STL meshes referenced by manifest: {missing_meshes}")

    configs = manifest.get("configurations", {})
    cfg_transforms = configs.get(config_name, {}).get("transforms", {})

    part_objects = {}
    base_transforms = {}
    base_materials = {}

    for part in manifest["parts"]:
        part_id = part["id"]
        mesh_data = mesh_cache[part["mesh"]]
        obj = bpy.data.objects.new(part_id, mesh_data)
        collection.objects.link(obj)

        # 使用 Edge Split 修饰器保真 CAD 尖锐机加工倒角与圆角过渡
        edge_split = obj.modifiers.new(name="EdgeSplit", type="EDGE_SPLIT")
        edge_split.use_edge_angle = True
        edge_split.split_angle = math.radians(32.0)
        edge_split.use_edge_sharp = False

        raw_mat = cfg_transforms.get(part_id, part["transform"])
        world_mat = _matrix_from_manifest(raw_mat)
        obj.matrix_world = world_mat

        mat_class = part["material_class"]
        if mat_class not in mat_library:
            raise KeyError(f"Material class '{mat_class}' for part '{part_id}' missing in render_config.json")
        mat = mat_library[mat_class]
        if len(obj.data.materials) == 0:
            obj.data.materials.append(mat)
        else:
            obj.data.materials[0] = mat

        # 注：当多个零件共享同一 Mesh datablock（如螺钉、衬套、左右夹指）时，
        # 材质槽绑定在物体级（link='OBJECT'）才能互不干扰地做单件透视替换。
        obj.material_slots[0].link = "OBJECT"
        obj.material_slots[0].material = mat

        obj["part_id"] = part_id
        obj["category"] = part.get("category", "")
        obj["material_class"] = mat_class

        part_objects[part_id] = obj
        base_transforms[part_id] = world_mat.copy()
        base_materials[part_id] = mat

    return part_objects, base_transforms, base_materials


def compute_assembly_min_z(part_objects):
    """计算当前所有零件在世界坐标系下的最低 Z 值（m）。"""
    bpy.context.view_layer.update()
    min_z = float("inf")
    for obj in part_objects.values():
        mw = obj.matrix_world
        for corner in obj.bound_box:
            wz = (mw @ Vector(corner)).z
            if wz < min_z:
                min_z = wz
    return min_z


def inspect_rendered_image(image_path):
    """读取已渲染 PNG 图像，计算亮度统计并检测是否存在缺材质粉红像素。"""
    img = bpy.data.images.load(str(image_path), check_existing=False)
    try:
        width, height = int(img.size[0]), int(img.size[1])
        pixels = list(img.pixels)
    finally:
        bpy.data.images.remove(img)

    total_pixels = width * height
    if total_pixels == 0 or len(pixels) < 4:
        return {"width": width, "height": height, "pixel_count": 0, "mean_luma": 0.0, "std_luma": 0.0, "pink_pixels": 0}

    # 为兼顾大图统计速度，按步长抽样约 50000 像素（足以精确抓出大面积缺材质粉红块）
    step = max(1, total_pixels // 50000)
    sum_y = 0.0
    sum_y2 = 0.0
    pink = 0
    sampled = 0

    for idx in range(0, total_pixels, step):
        base = idx * 4
        r, g, b = pixels[base], pixels[base + 1], pixels[base + 2]
        y = 0.2126 * r + 0.7152 * g + 0.0722 * b
        sum_y += y
        sum_y2 += y * y
        if r > 0.85 and g < 0.15 and b > 0.85:
            pink += 1
        sampled += 1

    mean_y = sum_y / sampled
    var_y = max(0.0, (sum_y2 / sampled) - mean_y * mean_y)
    return {
        "width": width,
        "height": height,
        "sampled_pixels": sampled,
        "mean_luma": round(mean_y, 5),
        "std_luma": round(math.sqrt(var_y), 5),
        "pink_pixels": pink,
    }


def main():
    args = parse_args()
    manifest_path = Path(args.manifest).resolve()
    config_path = Path(args.config).resolve()
    output_dir = Path(args.output_dir).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    cfg = json.loads(config_path.read_text(encoding="utf-8"))

    version = manifest["version"]
    config_name = args.configuration or manifest.get("default_configuration", "Working")

    clear_scene()
    scene = bpy.context.scene

    device_pref = [x.strip() for x in args.device_preference.split(",") if x.strip()] if args.device_preference else cfg["render"]["device_preference"]
    cycles_info = configure_cycles(
        scene,
        cfg["render"],
        device_pref=device_pref,
        samples_override=args.samples,
        res_override=args.resolution,
        require_gpu=args.require_gpu,
    )

    studio_col = bpy.data.collections.new("Studio")
    gripper_col = bpy.data.collections.new("Gripper")
    scene.collection.children.link(studio_col)
    scene.collection.children.link(gripper_col)

    configure_world(scene, cfg["studio"]["world"])
    cyclorama_obj = build_cyclorama(studio_col, cfg["studio"]["cyclorama"])
    setup_studio_lights(studio_col, cfg["studio"]["lights"])
    cam_obj = setup_camera(scene, studio_col, name="StudioCamera")

    mat_library = build_material_library(cfg["materials"])
    part_objects, base_transforms, base_materials = import_manifest_parts(
        manifest=manifest,
        manifest_dir=manifest_path.parent,
        collection=gripper_col,
        mat_library=mat_library,
        config_name=config_name,
    )

    # 验证物体级材质槽绑定的审计结果
    expected_classes = {p["material_class"] for p in manifest["parts"]}
    missing_material_parts = []
    pink_texture_issues = []
    present_classes = set()
    for part_id, obj in part_objects.items():
        mat = obj.material_slots[0].material if len(obj.material_slots) > 0 else None
        if mat is None:
            missing_material_parts.append(part_id)
            continue
        present_classes.add(obj.get("material_class", ""))
        if mat.node_tree is not None:
            for node in mat.node_tree.nodes:
                if node.type == "TEX_IMAGE":
                    img = node.image
                    if img is None or (img.source == "FILE" and not img.packed_file and not img.has_data):
                        pink_texture_issues.append(f"{part_id}:{mat.name}:{node.name}")
    mat_audit = {
        "audited_part_count": len(part_objects),
        "missing_material_parts": missing_material_parts,
        "pink_texture_issues": pink_texture_issues,
        "unmapped_classes": sorted(expected_classes - present_classes),
    }

    if args.shots:
        shot_names = [s.strip() for s in args.shots.split(",") if s.strip()]
    else:
        shot_names = list(cfg["shots"].keys())

    explode_offsets = cfg.get("explode", {})
    floor_offset = float(cfg["studio"]["cyclorama"].get("floor_offset_m", -0.0002))
    ghost_mat = mat_library.get("ghost_housing")

    rendered_shots = []
    for shot_name in shot_names:
        if shot_name not in cfg["shots"]:
            raise KeyError(f"Unknown shot '{shot_name}' in render_config.json")
        shot_cfg = cfg["shots"][shot_name]
        explode_factor = float(shot_cfg.get("explode_factor", 0.0))
        translucent_ids = set(shot_cfg.get("translucent_part_ids", []))

        # 复位并应用当前镜头爆炸位移与透视材质
        for part_id, obj in part_objects.items():
            mat_world = base_transforms[part_id].copy()
            offset_mm = explode_offsets.get(part_id, [0.0, 0.0, 0.0])
            if explode_factor != 0.0:
                delta_m = Vector((
                    float(offset_mm[0]) * 0.001 * explode_factor,
                    float(offset_mm[1]) * 0.001 * explode_factor,
                    float(offset_mm[2]) * 0.001 * explode_factor,
                ))
                mat_world = Matrix.Translation(delta_m) @ mat_world
            obj.matrix_world = mat_world

            if part_id in translucent_ids and ghost_mat is not None:
                obj.material_slots[0].material = ghost_mat
            else:
                obj.material_slots[0].material = base_materials[part_id]

        # 地面自动贴合当前可见最低点，防止螺钉穿地或悬空
        min_z = compute_assembly_min_z(part_objects)
        cyclorama_obj.location.z = min_z + floor_offset

        apply_camera_preset(cam_obj, shot_cfg["camera"])

        filename = shot_cfg["filename_template"].format(version=version, shot=shot_name)
        out_path = output_dir / filename
        scene.render.filepath = str(out_path)

        t0 = time.perf_counter()
        bpy.ops.render.render(write_still=True)
        elapsed = round(time.perf_counter() - t0, 2)

        img_stats = inspect_rendered_image(out_path)
        rendered_shots.append({
            "shot": shot_name,
            "label": shot_cfg.get("label", shot_name),
            "file": str(out_path),
            "bytes": out_path.stat().st_size,
            "elapsed_s": elapsed,
            "explode_factor": explode_factor,
            "translucent_part_ids": sorted(translucent_ids),
            "floor_z_m": round(cyclorama_obj.location.z, 5),
            "image_stats": img_stats,
        })

    # 保存 .blend 前恢复到 hero 标准未爆炸状态，便于人工打开微调
    if args.save_blend:
        for part_id, obj in part_objects.items():
            obj.matrix_world = base_transforms[part_id].copy()
            obj.material_slots[0].material = base_materials[part_id]
        cyclorama_obj.location.z = compute_assembly_min_z(part_objects) + floor_offset
        apply_camera_preset(cam_obj, cfg["shots"]["hero"]["camera"])
        blend_path = Path(args.save_blend).resolve()
        blend_path.parent.mkdir(parents=True, exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=str(blend_path))

    report = {
        "version": version,
        "configuration": config_name,
        "manifest": str(manifest_path),
        "config": str(config_path),
        "manifest_part_count": len(manifest["parts"]),
        "loaded_part_count": len(part_objects),
        "missing_parts": sorted({p["id"] for p in manifest["parts"]} - set(part_objects.keys())),
        "cycles": cycles_info,
        "material_audit": mat_audit,
        "shots": rendered_shots,
    }

    report_path = Path(args.report).resolve() if args.report else (output_dir / f"{version}_render_report.json")
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"[render_stills] Report written to {report_path}")


if __name__ == "__main__":
    main()
