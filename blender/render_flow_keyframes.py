"""为 Google Flow 首尾帧生视频渲染同机位、同光照的 1080p 精准 CAD 锚点关键帧套件。"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import bpy
from mathutils import Euler, Matrix, Vector

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from materials import build_material_library
from render_stills import (
    _matrix_from_manifest,
    clear_scene,
    compute_assembly_min_z,
    configure_cycles,
    import_manifest_parts,
    inspect_rendered_image,
)
from studio import apply_camera_preset, build_cyclorama, configure_world, setup_camera, setup_studio_lights


def parse_args():
    argv = sys.argv
    if "--" in argv:
        argv = argv[argv.index("--") + 1 :]
    else:
        argv = []

    parser = argparse.ArgumentParser(description="Render 1080p matched keyframes for Google Flow")
    parser.add_argument("--manifest", required=True, help="Path to export/<version>/manifest.json")
    parser.add_argument("--params", required=True, help="Path to params/<version>/baseline.json")
    parser.add_argument("--config", default=str(SCRIPT_DIR / "render_config.json"), help="Path to render_config.json")
    parser.add_argument("--output-dir", required=True, help="Directory for Flow keyframe PNGs")
    parser.add_argument("--samples", type=int, default=0, help="Override Cycles samples (default: render.samples)")
    parser.add_argument("--resolution", default="", help="Override resolution WxH (default: 1920x1080)")
    parser.add_argument("--device-preference", default="", help="Comma-separated backend order")
    parser.add_argument("--require-gpu", action="store_true", help="Fail if Cycles falls back to CPU")
    parser.add_argument("--report", default="", help="Output JSON report path")
    return parser.parse_args(argv)


def main():
    args = parse_args()
    manifest_path = Path(args.manifest).resolve()
    params_path = Path(args.params).resolve()
    config_path = Path(args.config).resolve()
    output_dir = Path(args.output_dir).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    _ = json.loads(params_path.read_text(encoding="utf-8"))
    cfg = json.loads(config_path.read_text(encoding="utf-8"))

    version = manifest["version"]
    default_cfg_name = manifest.get("default_configuration", "Working")

    clear_scene()
    scene = bpy.context.scene

    device_pref = (
        [x.strip() for x in args.device_preference.split(",") if x.strip()]
        if args.device_preference
        else cfg["render"]["device_preference"]
    )
    cycles_info = configure_cycles(
        scene,
        cfg["render"],
        device_pref=device_pref,
        samples_override=args.samples,
        res_override=args.resolution,
        require_gpu=args.require_gpu,
    )
    scene.render.use_persistent_data = True

    studio_col = bpy.data.collections.new("Studio")
    gripper_col = bpy.data.collections.new("Gripper")
    scene.collection.children.link(studio_col)
    scene.collection.children.link(gripper_col)

    configure_world(scene, cfg["studio"]["world"])
    cyclorama_obj = build_cyclorama(studio_col, cfg["studio"]["cyclorama"])
    setup_studio_lights(studio_col, cfg["studio"]["lights"])
    cam_obj = setup_camera(scene, studio_col, name="StudioCamera")

    mat_library = build_material_library(cfg["materials"])
    part_objects, _, base_materials = import_manifest_parts(
        manifest=manifest,
        manifest_dir=manifest_path.parent,
        collection=gripper_col,
        mat_library=mat_library,
        config_name=default_cfg_name,
    )

    # 材质完整性审计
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

    floor_offset = float(cfg["studio"]["cyclorama"].get("floor_offset_m", -0.0002))
    assembled_floor_z = compute_assembly_min_z(part_objects) + floor_offset

    explode_offsets = cfg.get("explode", {})
    ghost_mat = mat_library.get("ghost_housing")
    xray_ids = set(cfg["animation"].get("xray_part_ids", ["base_housing"]))
    anim_cameras = cfg["animation"]["cameras"]
    manifest_configs = manifest["configurations"]

    rendered_keyframes = []
    for kf in cfg["flow_keyframes"]:
        cfg_name = kf["configuration"]
        if cfg_name not in manifest_configs:
            raise KeyError(f"Configuration '{cfg_name}' not found in manifest")
        cfg_transforms = manifest_configs[cfg_name]["transforms"]

        explode_factor = float(kf.get("explode_factor", 0.0))
        yaw_rad = math.radians(float(kf.get("yaw_deg", 0.0)))
        lift_m = float(kf.get("lift_mm", 0.0)) * 0.001
        use_xray = bool(kf.get("xray", False))

        yaw_mat = Euler((0.0, 0.0, yaw_rad), "XYZ").to_matrix().to_4x4()
        lift_mat = Matrix.Translation((0.0, 0.0, lift_m))

        for part_id, obj in part_objects.items():
            mat_kin = _matrix_from_manifest(cfg_transforms[part_id])
            off_mm = explode_offsets.get(part_id, [0.0, 0.0, 0.0])
            if explode_factor != 0.0:
                delta_m = Vector((
                    float(off_mm[0]) * 0.001 * explode_factor,
                    float(off_mm[1]) * 0.001 * explode_factor,
                    float(off_mm[2]) * 0.001 * explode_factor,
                ))
                mat_exploded = Matrix.Translation(delta_m) @ mat_kin
            else:
                mat_exploded = mat_kin

            obj.matrix_world = lift_mat @ yaw_mat @ mat_exploded
            if use_xray and part_id in xray_ids and ghost_mat is not None:
                obj.material_slots[0].material = ghost_mat
            else:
                obj.material_slots[0].material = base_materials[part_id]

        if kf.get("fix_floor_to_assembled", False):
            cyclorama_obj.location.z = assembled_floor_z
        else:
            cyclorama_obj.location.z = compute_assembly_min_z(part_objects) + floor_offset

        cam_key = kf["camera"]
        if cam_key not in anim_cameras:
            raise KeyError(f"Camera preset '{cam_key}' missing in animation.cameras")
        apply_camera_preset(cam_obj, anim_cameras[cam_key])

        out_path = output_dir / kf["filename"].format(version=version)
        scene.render.filepath = str(out_path)

        t0 = time.perf_counter()
        bpy.ops.render.render(write_still=True)
        elapsed = round(time.perf_counter() - t0, 2)

        stats = inspect_rendered_image(out_path)
        rendered_keyframes.append({
            "id": kf["id"],
            "label": kf["label"],
            "configuration": cfg_name,
            "camera": cam_key,
            "file": str(out_path),
            "bytes": out_path.stat().st_size,
            "elapsed_s": elapsed,
            "floor_z_m": round(cyclorama_obj.location.z, 5),
            "image_stats": stats,
        })
        print(f"[render_flow_keyframes] Rendered {out_path.name} in {elapsed}s", flush=True)

    report = {
        "version": version,
        "manifest": str(manifest_path),
        "params": str(params_path),
        "config": str(config_path),
        "manifest_part_count": len(manifest["parts"]),
        "loaded_part_count": len(part_objects),
        "missing_parts": sorted({p["id"] for p in manifest["parts"]} - set(part_objects.keys())),
        "cycles": cycles_info,
        "material_audit": mat_audit,
        "keyframes": rendered_keyframes,
    }

    report_path = Path(args.report).resolve() if args.report else (output_dir / f"{version}_flow_keyframes_report.json")
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"[render_flow_keyframes] Report written to {report_path}")


if __name__ == "__main__":
    main()
