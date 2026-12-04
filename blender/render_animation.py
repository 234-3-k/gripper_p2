"""消费资产清单与参数基线的 Blender 自动化工程动画渲染主入口（支持 Cycles OptiX、平滑 X-Ray 透视与内置 FFmpeg 封装）。"""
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

from kinematics import compute_component_poses, extract_static_transforms, verify_against_manifest
from materials import build_blendable_housing_material, build_material_library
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

    parser = argparse.ArgumentParser(description="Render gripper_p2 showcase animation from manifest.json")
    parser.add_argument("--manifest", required=True, help="Path to export/<version>/manifest.json")
    parser.add_argument("--params", required=True, help="Path to params/<version>/baseline.json")
    parser.add_argument("--config", default=str(SCRIPT_DIR / "render_config.json"), help="Path to render_config.json")
    parser.add_argument("--output-dir", required=True, help="Directory for animation frames & MP4")
    parser.add_argument("--samples", type=int, default=0, help="Override Cycles samples")
    parser.add_argument("--resolution", default="", help="Override resolution WxH, e.g. 640x360")
    parser.add_argument("--frame-step", type=int, default=1, help="Render every Nth frame (default: 1)")
    parser.add_argument("--start-frame", type=int, default=1, help="Start frame (default: 1)")
    parser.add_argument("--end-frame", type=int, default=0, help="End frame (default: total_frames in config)")
    parser.add_argument("--resume", action="store_true", help="Skip existing valid PNG frames > 10KB")
    parser.add_argument("--save-blend", default="", help="Optional path to save keyframed .blend file")
    parser.add_argument("--skip-encode", action="store_true", help="Only render PNG frames, skip MP4 encoding")
    parser.add_argument("--video-path", default="", help="Override output MP4 path")
    parser.add_argument("--device-preference", default="", help="Comma-separated backend order, e.g. OPTIX,CUDA,CPU")
    parser.add_argument("--require-gpu", action="store_true", help="Fail if Cycles falls back to CPU")
    parser.add_argument("--report", default="", help="Output JSON report path")
    return parser.parse_args(argv)


def _clamp01(x):
    return max(0.0, min(1.0, float(x)))


def _smoothstep(edge0, edge1, x):
    if edge1 <= edge0:
        return 1.0 if x >= edge1 else 0.0
    t = _clamp01((float(x) - float(edge0)) / (float(edge1) - float(edge0)))
    return t * t * (3.0 - 2.0 * t)


def _lerp(a, b, t):
    return float(a) + (float(b) - float(a)) * float(t)


def _lerp_vec3(va, vb, t):
    return Vector((
        _lerp(va[0], vb[0], t),
        _lerp(va[1], vb[1], t),
        _lerp(va[2], vb[2], t),
    ))


def evaluate_timeline(frame, anim_cfg, manifest):
    """计算指定整数帧的驱动角、转盘角、爆炸系数、抬升高度、X-Ray 混合度与相机状态。"""
    tl = anim_cfg["timeline"]
    tt = tl["turntable"]
    gr = tl["gripping"]
    ex = tl["explode"]

    configs = manifest["configurations"]
    working_deg = float(configs["Working"]["drive_angle_deg"])
    open_deg = float(configs["Open"]["drive_angle_deg"])
    closed_deg = float(configs["Closed"]["drive_angle_deg"])

    cams = anim_cfg["cameras"]
    hero_cam = cams["hero"]
    close_cam = cams["linkage_closeup"]
    exp_cam = cams["exploded_lifted"]

    lift_peak_mm = float(anim_cfg.get("explode_lift_mm", 52.0))

    angle_deg = working_deg
    yaw_deg = 0.0
    explode_factor = 0.0
    lift_mm = 0.0
    xray_fac = 0.0

    cam_loc = Vector(hero_cam["location_m"])
    cam_target = Vector(hero_cam["target_m"])
    cam_lens = float(hero_cam["lens_mm"])

    if frame <= tt["end_frame"]:
        t = _smoothstep(tt["start_frame"], tt["end_frame"], frame)
        yaw_deg = _lerp(tt["yaw_start_deg"], tt["yaw_end_deg"], t)
    elif frame <= gr["end_frame"]:
        if frame <= gr["open_end_frame"]:
            t = _smoothstep(gr["start_frame"], gr["open_end_frame"], frame)
            angle_deg = _lerp(working_deg, open_deg, t)
        elif frame <= gr["close_end_frame"]:
            t = _smoothstep(gr["open_end_frame"], gr["close_end_frame"], frame)
            angle_deg = _lerp(open_deg, closed_deg, t)
        else:
            t = _smoothstep(gr["close_end_frame"], gr["end_frame"], frame)
            angle_deg = _lerp(closed_deg, working_deg, t)

        cam_t = _smoothstep(gr["start_frame"], gr["cam_blend_end_frame"], frame)
        cam_loc = _lerp_vec3(hero_cam["location_m"], close_cam["location_m"], cam_t)
        cam_target = _lerp_vec3(hero_cam["target_m"], close_cam["target_m"], cam_t)
        cam_lens = _lerp(hero_cam["lens_mm"], close_cam["lens_mm"], cam_t)

        fade_in = gr["xray_fade_in"]
        fade_out = gr["xray_fade_out"]
        if frame < fade_in[0]:
            xray_fac = 0.0
        elif frame <= fade_in[1]:
            xray_fac = _smoothstep(fade_in[0], fade_in[1], frame)
        elif frame < fade_out[0]:
            xray_fac = 1.0
        elif frame <= fade_out[1]:
            xray_fac = 1.0 - _smoothstep(fade_out[0], fade_out[1], frame)
        else:
            xray_fac = 0.0
    else:
        expand_end = ex["expand_end_frame"]
        hold_end = ex["hold_end_frame"]
        reassemble_end = ex["reassemble_end_frame"]
        if frame <= expand_end:
            t = _smoothstep(ex["start_frame"], expand_end, frame)
            explode_factor = t
            lift_mm = lift_peak_mm * t
            cam_loc = _lerp_vec3(close_cam["location_m"], exp_cam["location_m"], t)
            cam_target = _lerp_vec3(close_cam["target_m"], exp_cam["target_m"], t)
            cam_lens = _lerp(close_cam["lens_mm"], exp_cam["lens_mm"], t)
        elif frame <= hold_end:
            explode_factor = 1.0
            lift_mm = lift_peak_mm
            cam_loc = Vector(exp_cam["location_m"])
            cam_target = Vector(exp_cam["target_m"])
            cam_lens = float(exp_cam["lens_mm"])
            u = (frame - expand_end) / max(1, hold_end - expand_end)
            yaw_deg = float(ex.get("hold_yaw_peak_deg", 12.0)) * math.sin(math.pi * u)
        elif frame <= reassemble_end:
            t = _smoothstep(hold_end, reassemble_end, frame)
            explode_factor = 1.0 - t
            lift_mm = lift_peak_mm * (1.0 - t)
            cam_loc = _lerp_vec3(exp_cam["location_m"], hero_cam["location_m"], t)
            cam_target = _lerp_vec3(exp_cam["target_m"], hero_cam["target_m"], t)
            cam_lens = _lerp(exp_cam["lens_mm"], hero_cam["lens_mm"], t)
        else:
            explode_factor = 0.0
            lift_mm = 0.0
            cam_loc = Vector(hero_cam["location_m"])
            cam_target = Vector(hero_cam["target_m"])
            cam_lens = float(hero_cam["lens_mm"])

    return {
        "angle_deg": angle_deg,
        "yaw_deg": yaw_deg,
        "explode_factor": explode_factor,
        "lift_mm": lift_mm,
        "xray_fac": xray_fac,
        "cam_loc": cam_loc,
        "cam_target": cam_target,
        "cam_lens": cam_lens,
    }


def _aim_quaternion(location, target):
    direction = (target - location).normalized()
    return direction.to_track_quat("-Z", "Y")


def bake_animation_keyframes(
    scene,
    part_objects,
    cam_obj,
    xray_sockets,
    params,
    manifest,
    anim_cfg,
    explode_offsets,
    cyclorama_z,
):
    """逐帧写入全部 40 个零件、相机与 X-Ray 着色器关键帧，并统计最低离地净空。"""
    total_frames = int(anim_cfg["total_frames"])
    static_transforms = extract_static_transforms(manifest)

    scene.frame_start = 1
    scene.frame_end = total_frames
    scene.render.fps = int(anim_cfg["fps"])

    # 预提取每个零件局部包围盒角点以快速检查全帧离地净空
    local_corners = {
        pid: [Vector(corner) for corner in obj.bound_box]
        for pid, obj in part_objects.items()
    }

    for obj in part_objects.values():
        obj.rotation_mode = "QUATERNION"
    cam_obj.rotation_mode = "QUATERNION"

    prev_part_quats = {}
    prev_cam_quat = None
    min_world_z = float("inf")

    for frame in range(1, total_frames + 1):
        state = evaluate_timeline(frame, anim_cfg, manifest)
        yaw_mat = Euler((0.0, 0.0, math.radians(state["yaw_deg"])), "XYZ").to_matrix().to_4x4()
        lift_mat = Matrix.Translation((0.0, 0.0, state["lift_mm"] * 0.001))
        exp_fac = state["explode_factor"]

        kin_poses = compute_component_poses(params, state["angle_deg"], static_transforms)

        for pid, obj in part_objects.items():
            mat_kin = _matrix_from_manifest(kin_poses[pid])
            off_mm = explode_offsets.get(pid, [0.0, 0.0, 0.0])
            if exp_fac != 0.0:
                delta_m = Vector((
                    float(off_mm[0]) * 0.001 * exp_fac,
                    float(off_mm[1]) * 0.001 * exp_fac,
                    float(off_mm[2]) * 0.001 * exp_fac,
                ))
                mat_exploded = Matrix.Translation(delta_m) @ mat_kin
            else:
                mat_exploded = mat_kin

            mat_world = lift_mat @ yaw_mat @ mat_exploded
            loc, quat, _ = mat_world.decompose()
            if pid in prev_part_quats:
                quat.make_compatible(prev_part_quats[pid])
            prev_part_quats[pid] = quat.copy()

            obj.location = loc
            obj.rotation_quaternion = quat
            obj.keyframe_insert(data_path="location", frame=frame)
            obj.keyframe_insert(data_path="rotation_quaternion", frame=frame)

            for corner in local_corners[pid]:
                wz = (mat_world @ corner).z
                if wz < min_world_z:
                    min_world_z = wz

        cam_quat = _aim_quaternion(state["cam_loc"], state["cam_target"])
        if prev_cam_quat is not None:
            cam_quat.make_compatible(prev_cam_quat)
        prev_cam_quat = cam_quat.copy()

        cam_obj.location = state["cam_loc"]
        cam_obj.rotation_quaternion = cam_quat
        cam_obj.data.lens = state["cam_lens"]
        cam_obj.keyframe_insert(data_path="location", frame=frame)
        cam_obj.keyframe_insert(data_path="rotation_quaternion", frame=frame)
        cam_obj.data.keyframe_insert(data_path="lens", frame=frame)

        for sock in xray_sockets:
            sock.default_value = state["xray_fac"]
            sock.keyframe_insert(data_path="default_value", frame=frame)

    scene.frame_set(1)
    floor_clearance_min_mm = (min_world_z - cyclorama_z) * 1000.0
    return {
        "total_frames": total_frames,
        "floor_clearance_min_mm": round(floor_clearance_min_mm, 3),
    }


def encode_frames_to_mp4(frame_paths, video_path, width, height, effective_fps):
    """使用 Blender 内置 FFmpeg 与 VSE 将 PNG 帧序列封装为 H.264 MP4（关闭重复 AgX 色调映射）。"""
    vse_scene = bpy.data.scenes.new("VSE_Encode")
    vse_scene.render.engine = "BLENDER_WORKBENCH"
    vse_scene.render.resolution_x = int(width)
    vse_scene.render.resolution_y = int(height)
    vse_scene.render.resolution_percentage = 100
    vse_scene.render.fps = int(effective_fps)
    vse_scene.render.fps_base = 1.0
    vse_scene.render.use_sequencer = True

    # 关键：PNG 序列已经过 Cycles AgX 色调映射，封装时必须切回 Standard/None，避免二次压暗与偏色
    vse_scene.view_settings.view_transform = "Standard"
    try:
        vse_scene.view_settings.look = "None"
    except Exception:
        pass
    vse_scene.view_settings.exposure = 0.0

    vse_scene.sequence_editor_create()
    seq_editor = vse_scene.sequence_editor
    strip = seq_editor.sequences.new_image(
        name="Frames",
        filepath=str(frame_paths[0]),
        channel=1,
        frame_start=1,
    )
    for extra in frame_paths[1:]:
        strip.elements.append(extra.name)

    vse_scene.frame_start = 1
    vse_scene.frame_end = len(frame_paths)

    img_cfg = vse_scene.render.image_settings
    img_cfg.file_format = "FFMPEG"
    img_cfg.color_mode = "RGB"
    vse_scene.render.ffmpeg.format = "MPEG4"
    vse_scene.render.ffmpeg.codec = "H264"
    vse_scene.render.ffmpeg.constant_rate_factor = "PERC_LOSSLESS"
    vse_scene.render.ffmpeg.ffmpeg_preset = "GOOD"
    vse_scene.render.ffmpeg.gopsize = int(effective_fps)
    vse_scene.render.ffmpeg.audio_codec = "NONE"

    video_path.parent.mkdir(parents=True, exist_ok=True)
    vse_scene.render.filepath = str(video_path)

    t0 = time.perf_counter()
    bpy.ops.render.render(animation=True, scene=vse_scene.name)
    elapsed = round(time.perf_counter() - t0, 2)
    return elapsed


def _select_sample_frames(rendered_frames, anim_cfg):
    """选出最多 7 个代表性已渲染帧（首帧、转盘半程、全开、全闭、X-Ray 峰值、完全爆炸、末帧）进行抽检。"""
    if not rendered_frames:
        return []
    tl = anim_cfg["timeline"]
    tt = tl["turntable"]
    gr = tl["gripping"]
    ex = tl["explode"]
    targets = [
        rendered_frames[0],
        (tt["start_frame"] + tt["end_frame"]) // 2,
        gr["open_end_frame"],
        gr["close_end_frame"],
        (gr["xray_fade_in"][1] + gr["xray_fade_out"][0]) // 2,
        (ex["expand_end_frame"] + ex["hold_end_frame"]) // 2,
        rendered_frames[-1],
    ]
    chosen = []
    seen = set()
    for target in targets:
        nearest = min(rendered_frames, key=lambda f: abs(f - target))
        if nearest not in seen:
            seen.add(nearest)
            chosen.append(nearest)
    return chosen


def main():
    args = parse_args()
    manifest_path = Path(args.manifest).resolve()
    params_path = Path(args.params).resolve()
    config_path = Path(args.config).resolve()
    output_dir = Path(args.output_dir).resolve()
    frames_dir = output_dir / "frames"
    frames_dir.mkdir(parents=True, exist_ok=True)

    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    params = json.loads(params_path.read_text(encoding="utf-8"))
    cfg = json.loads(config_path.read_text(encoding="utf-8"))
    anim_cfg = cfg["animation"]

    kin_summary = verify_against_manifest(params, manifest)

    version = manifest["version"]
    config_name = manifest.get("default_configuration", "Working")

    clear_scene()
    scene = bpy.context.scene

    render_cfg = dict(cfg["render"])
    render_cfg["resolution"] = anim_cfg["resolution"]
    render_cfg["samples"] = anim_cfg["samples"]
    render_cfg["adaptive_threshold"] = anim_cfg.get("adaptive_threshold", 0.02)

    device_pref = (
        [x.strip() for x in args.device_preference.split(",") if x.strip()]
        if args.device_preference
        else render_cfg["device_preference"]
    )
    cycles_info = configure_cycles(
        scene,
        render_cfg,
        device_pref=device_pref,
        samples_override=args.samples,
        res_override=args.resolution,
        require_gpu=args.require_gpu,
    )
    scene.render.use_persistent_data = bool(anim_cfg.get("use_persistent_data", True))

    studio_col = bpy.data.collections.new("Studio")
    gripper_col = bpy.data.collections.new("Gripper")
    scene.collection.children.link(studio_col)
    scene.collection.children.link(gripper_col)

    configure_world(scene, cfg["studio"]["world"])
    cyclorama_obj = build_cyclorama(studio_col, cfg["studio"]["cyclorama"])
    setup_studio_lights(studio_col, cfg["studio"]["lights"])
    cam_obj = setup_camera(scene, studio_col, name="StudioCamera")
    apply_camera_preset(cam_obj, anim_cfg["cameras"]["hero"])

    mat_library = build_material_library(cfg["materials"])
    part_objects, _, _ = import_manifest_parts(
        manifest=manifest,
        manifest_dir=manifest_path.parent,
        collection=gripper_col,
        mat_library=mat_library,
        config_name=config_name,
    )

    # 为透视零件替换支持平滑关键帧插值的混合材质
    ghost_spec = cfg["materials"]["ghost_housing"]
    xray_sockets = []
    for part_id in anim_cfg.get("xray_part_ids", ["base_housing"]):
        if part_id not in part_objects:
            continue
        obj = part_objects[part_id]
        mat_class = obj.get("material_class", "喷砂银铝")
        pbr_spec = cfg["materials"][mat_class]
        blend_mat, mix_node = build_blendable_housing_material(f"mat_{part_id}_xray_blend", pbr_spec, ghost_spec)
        obj.material_slots[0].link = "OBJECT"
        obj.material_slots[0].material = blend_mat
        xray_sockets.append(mix_node.inputs["Fac"])

    # 材质审计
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

    # 地面锁定在未爆炸总装最低点之下
    floor_offset = float(cfg["studio"]["cyclorama"].get("floor_offset_m", -0.0002))
    cyclorama_z = compute_assembly_min_z(part_objects) + floor_offset
    cyclorama_obj.location.z = cyclorama_z

    bake_info = bake_animation_keyframes(
        scene=scene,
        part_objects=part_objects,
        cam_obj=cam_obj,
        xray_sockets=xray_sockets,
        params=params,
        manifest=manifest,
        anim_cfg=anim_cfg,
        explode_offsets=cfg.get("explode", {}),
        cyclorama_z=cyclorama_z,
    )

    if args.save_blend:
        scene.frame_set(1)
        blend_path = Path(args.save_blend).resolve()
        blend_path.parent.mkdir(parents=True, exist_ok=True)
        bpy.ops.wm.save_as_mainfile(filepath=str(blend_path))
        print(f"[render_animation] Saved editable .blend to {blend_path}")

    total_frames = int(anim_cfg["total_frames"])
    start_frame = max(1, int(args.start_frame))
    end_frame = total_frames if args.end_frame <= 0 else min(total_frames, int(args.end_frame))
    frame_step = max(1, int(args.frame_step))
    target_frames = list(range(start_frame, end_frame + 1, frame_step))

    frame_paths = []
    rendered_count = 0
    skipped_count = 0
    t_render_start = time.perf_counter()

    for idx, frame in enumerate(target_frames, 1):
        out_png = frames_dir / f"frame_{frame:04d}.png"
        frame_paths.append(out_png)
        if args.resume and out_png.is_file() and out_png.stat().st_size > 10_000:
            skipped_count += 1
            continue
        scene.frame_set(frame)
        scene.render.filepath = str(out_png)
        bpy.ops.render.render(write_still=True)
        rendered_count += 1
        if idx % 10 == 0 or idx == len(target_frames):
            elapsed_so_far = round(time.perf_counter() - t_render_start, 1)
            print(f"[render_animation] Frame {frame}/{end_frame} ({idx}/{len(target_frames)}), elapsed={elapsed_so_far}s", flush=True)

    render_elapsed_s = round(time.perf_counter() - t_render_start, 2)

    effective_fps = max(1, round(int(anim_cfg["fps"]) / frame_step))
    video_info = None
    if not args.skip_encode and frame_paths:
        default_name = f"{version}_showcase_smoke.mp4" if frame_step > 1 else f"{version}_showcase.mp4"
        video_path = Path(args.video_path).resolve() if args.video_path else (output_dir / default_name)
        encode_elapsed_s = encode_frames_to_mp4(
            frame_paths=frame_paths,
            video_path=video_path,
            width=scene.render.resolution_x,
            height=scene.render.resolution_y,
            effective_fps=effective_fps,
        )
        video_info = {
            "file": str(video_path),
            "bytes": video_path.stat().st_size if video_path.is_file() else 0,
            "frame_count": len(frame_paths),
            "fps": effective_fps,
            "duration_s": round(len(frame_paths) / effective_fps, 2),
            "encode_elapsed_s": encode_elapsed_s,
        }

    sampled_frames = []
    for fnum in _select_sample_frames(target_frames, anim_cfg):
        fpath = frames_dir / f"frame_{fnum:04d}.png"
        if fpath.is_file():
            stats = inspect_rendered_image(fpath)
            sampled_frames.append({
                "frame": fnum,
                "file": str(fpath),
                "bytes": fpath.stat().st_size,
                "image_stats": stats,
            })

    report = {
        "version": version,
        "configuration": config_name,
        "manifest": str(manifest_path),
        "params": str(params_path),
        "config": str(config_path),
        "manifest_part_count": len(manifest["parts"]),
        "loaded_part_count": len(part_objects),
        "missing_parts": sorted({p["id"] for p in manifest["parts"]} - set(part_objects.keys())),
        "cycles": cycles_info,
        "material_audit": mat_audit,
        "kinematics_verification": kin_summary,
        "animation": {
            "total_frames": total_frames,
            "frame_step": frame_step,
            "rendered_frame_count": len(target_frames),
            "newly_rendered": rendered_count,
            "resumed_skipped": skipped_count,
            "render_elapsed_s": render_elapsed_s,
            "floor_z_m": round(cyclorama_z, 5),
            "floor_clearance_min_mm": bake_info["floor_clearance_min_mm"],
        },
        "video": video_info,
        "sampled_frames": sampled_frames,
    }

    report_path = Path(args.report).resolve() if args.report else (output_dir / f"{version}_animation_report.json")
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"[render_animation] Report written to {report_path}")


if __name__ == "__main__":
    main()
