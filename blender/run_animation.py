"""一键调度 Blender 无头动画渲染并执行接缝 B 黑盒验收。"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

BLENDER_DIR = Path(__file__).resolve().parent
PROJECT_DIR = BLENDER_DIR.parent
if str(BLENDER_DIR) not in sys.path:
    sys.path.insert(0, str(BLENDER_DIR))

from run_render import resolve_blender


def verify_animation_seam_b(report, expected_resolution, require_optix, min_video_bytes):
    """按规格书接缝 B 与 Ticket 09 要求执行动画产物黑盒断言。"""
    assert report["loaded_part_count"] == report["manifest_part_count"], (
        f"Part count mismatch: {report['loaded_part_count']} vs {report['manifest_part_count']}"
    )
    assert not report["missing_parts"], f"Missing parts: {report['missing_parts']}"

    kin = report["kinematics_verification"]
    assert kin["max_translation_error_mm"] < 1e-3, f"Kinematics translation error too high: {kin}"
    assert kin["max_rotation_error"] < 1e-5, f"Kinematics rotation error too high: {kin}"

    anim = report["animation"]
    assert anim["floor_clearance_min_mm"] >= -0.5, (
        f"Floor clipping detected: floor_clearance_min_mm={anim['floor_clearance_min_mm']}"
    )

    mat_audit = report["material_audit"]
    assert not mat_audit["missing_material_parts"], f"Missing materials: {mat_audit['missing_material_parts']}"
    assert not mat_audit["pink_texture_issues"], f"Pink texture issues: {mat_audit['pink_texture_issues']}"
    assert not mat_audit["unmapped_classes"], f"Unmapped material classes: {mat_audit['unmapped_classes']}"

    cycles = report["cycles"]
    if require_optix:
        assert cycles["active_backend"] == "OPTIX", f"Expected OPTIX backend, got {cycles['active_backend']}"
        assert any("RTX 4060" in d for d in cycles["active_devices"]), f"Expected RTX 4060 device, got {cycles['active_devices']}"

    sampled = report["sampled_frames"]
    assert len(sampled) > 0, "No sampled frames inspected"
    for item in sampled:
        img_path = Path(item["file"])
        assert img_path.is_file(), f"Missing frame PNG: {img_path}"
        stats = item["image_stats"]
        assert [stats["width"], stats["height"]] == expected_resolution, (
            f"Resolution mismatch for {img_path}: {[stats['width'], stats['height']]} vs {expected_resolution}"
        )
        assert stats["std_luma"] > 0.005, f"Blank or uniform frame detected: {img_path}"
        assert stats["pink_pixels"] == 0, f"Detected {stats['pink_pixels']} pink pixels in {img_path}"

    video = report.get("video")
    assert video is not None, "Missing video output section in report"
    video_path = Path(video["file"])
    assert video_path.is_file(), f"Missing MP4 file: {video_path}"
    assert video["bytes"] > min_video_bytes, (
        f"MP4 file too small ({video['bytes']} <= {min_video_bytes} bytes): {video_path}"
    )
    assert video["duration_s"] >= 10.0, f"Video duration {video['duration_s']}s < 10.0s"


def verify_flow_keyframes_seam_b(report, expected_resolution, require_optix):
    """按规格书接缝 B 校验 Google Flow 关键帧套件。"""
    assert report["loaded_part_count"] == report["manifest_part_count"], (
        f"Part count mismatch: {report['loaded_part_count']} vs {report['manifest_part_count']}"
    )
    assert not report["missing_parts"], f"Missing parts: {report['missing_parts']}"

    mat_audit = report["material_audit"]
    assert not mat_audit["missing_material_parts"], f"Missing materials: {mat_audit['missing_material_parts']}"
    assert not mat_audit["pink_texture_issues"], f"Pink texture issues: {mat_audit['pink_texture_issues']}"
    assert not mat_audit["unmapped_classes"], f"Unmapped material classes: {mat_audit['unmapped_classes']}"

    cycles = report["cycles"]
    if require_optix:
        assert cycles["active_backend"] == "OPTIX", f"Expected OPTIX backend, got {cycles['active_backend']}"
        assert any("RTX 4060" in d for d in cycles["active_devices"]), f"Expected RTX 4060 device, got {cycles['active_devices']}"

    kfs = report["keyframes"]
    assert len(kfs) > 0, "No flow keyframes rendered"
    for kf in kfs:
        img_path = Path(kf["file"])
        assert img_path.is_file(), f"Missing keyframe image: {img_path}"
        assert kf["bytes"] > 50_000, f"Keyframe image suspiciously small ({kf['bytes']} bytes): {img_path}"
        stats = kf["image_stats"]
        assert [stats["width"], stats["height"]] == expected_resolution, (
            f"Resolution mismatch for {img_path}: {[stats['width'], stats['height']]} vs {expected_resolution}"
        )
        assert stats["std_luma"] > 0.005, f"Blank or uniform keyframe detected: {img_path}"
        assert stats["pink_pixels"] == 0, f"Detected {stats['pink_pixels']} pink pixels in {img_path}"


def main():
    parser = argparse.ArgumentParser(description="Run gripper_p2 Blender animation pipeline & Seam B verification")
    parser.add_argument("--version", default="v2", help="Design version (e.g. v2)")
    parser.add_argument("--blender", default="", help="Path to blender.exe")
    parser.add_argument("--manifest", default="", help="Override manifest.json path")
    parser.add_argument("--params", default="", help="Override baseline.json path")
    parser.add_argument("--config", default=str(BLENDER_DIR / "render_config.json"), help="Path to render_config.json")
    parser.add_argument("--output-dir", default="", help="Override output directory")
    parser.add_argument("--samples", type=int, default=0, help="Override Cycles samples")
    parser.add_argument("--resolution", default="", help="Override WxH resolution")
    parser.add_argument("--frame-step", type=int, default=0, help="Override frame step")
    parser.add_argument("--smoke", action="store_true", help="Fast smoke preview using config animation.smoke settings")
    parser.add_argument("--flow-keyframes", action="store_true", help="Render 1080p Google Flow anchor keyframe kit instead of animation")
    parser.add_argument("--resume", action="store_true", help="Resume from existing rendered frames")
    parser.add_argument("--save-blend", default="", help="Optional .blend output path")
    parser.add_argument("--allow-cpu", action="store_true", help="Do not require GPU/OptiX")
    args = parser.parse_args()

    blender_exe = resolve_blender(args.blender)
    manifest_path = Path(args.manifest) if args.manifest else (PROJECT_DIR / "export" / args.version / "manifest.json")
    params_path = Path(args.params) if args.params else (PROJECT_DIR / "params" / args.version / "baseline.json")
    config_path = Path(args.config)
    cfg = json.loads(config_path.read_text(encoding="utf-8"))

    if args.flow_keyframes:
        output_dir = Path(args.output_dir) if args.output_dir else (PROJECT_DIR / "renders" / args.version / "flow_keyframes")
        expected_res = [int(x) for x in args.resolution.lower().split("x")] if args.resolution else list(cfg["render"]["resolution"])
        report_path = output_dir / f"{args.version}_flow_keyframes_report.json"
        cmd = [
            str(blender_exe),
            "-b",
            "--factory-startup",
            "--python-exit-code",
            "1",
            "--python",
            str(BLENDER_DIR / "render_flow_keyframes.py"),
            "--",
            "--manifest",
            str(manifest_path),
            "--params",
            str(params_path),
            "--config",
            str(config_path),
            "--output-dir",
            str(output_dir),
            "--report",
            str(report_path),
        ]
        if args.samples > 0:
            cmd.extend(["--samples", str(args.samples)])
        if args.resolution:
            cmd.extend(["--resolution", args.resolution])
        if not args.allow_cpu:
            cmd.append("--require-gpu")

        print("[run_animation] Executing Flow keyframes:", " ".join(cmd))
        proc = subprocess.run(cmd, check=False)
        if proc.returncode != 0:
            raise RuntimeError(f"Blender exited with non-zero code {proc.returncode}")

        report = json.loads(report_path.read_text(encoding="utf-8"))
        require_optix = (not args.allow_cpu) and ("4.5" in report["cycles"]["blender_version"])
        verify_flow_keyframes_seam_b(report, expected_resolution=expected_res, require_optix=require_optix)
        print("[run_animation] Flow keyframes Seam B verification PASSED:")
        print(f"  Blender: {report['cycles']['blender_version']} ({report['cycles']['active_backend']} -> {report['cycles']['active_devices']})")
        for kf in report["keyframes"]:
            st = kf["image_stats"]
            print(f"  [{kf['id']}]: {kf['file']} ({st['width']}x{st['height']}, {kf['bytes']} B, {kf['elapsed_s']}s)")
        return

    anim_cfg = cfg["animation"]

    if args.output_dir:
        output_dir = Path(args.output_dir)
    elif args.smoke:
        output_dir = PROJECT_DIR / "renders" / args.version / "animation" / "smoke"
    else:
        output_dir = PROJECT_DIR / "renders" / args.version / "animation"

    samples = args.samples
    resolution = args.resolution
    frame_step = args.frame_step

    if args.smoke:
        smoke_cfg = anim_cfg["smoke"]
        if samples <= 0:
            samples = int(smoke_cfg["samples"])
        if not resolution:
            res = smoke_cfg["resolution"]
            resolution = f"{res[0]}x{res[1]}"
        if frame_step <= 0:
            frame_step = int(smoke_cfg["frame_step"])
    else:
        if frame_step <= 0:
            frame_step = 1

    expected_res = [int(x) for x in resolution.lower().split("x")] if resolution else list(anim_cfg["resolution"])
    report_path = output_dir / f"{args.version}_animation_report.json"

    cmd = [
        str(blender_exe),
        "-b",
        "--factory-startup",
        "--python-exit-code",
        "1",
        "--python",
        str(BLENDER_DIR / "render_animation.py"),
        "--",
        "--manifest",
        str(manifest_path),
        "--params",
        str(params_path),
        "--config",
        str(config_path),
        "--output-dir",
        str(output_dir),
        "--frame-step",
        str(frame_step),
        "--report",
        str(report_path),
    ]
    if samples > 0:
        cmd.extend(["--samples", str(samples)])
    if resolution:
        cmd.extend(["--resolution", resolution])
    if args.resume:
        cmd.append("--resume")
    if args.save_blend:
        cmd.extend(["--save-blend", str(args.save_blend)])
    if not args.allow_cpu:
        cmd.append("--require-gpu")

    print("[run_animation] Executing:", " ".join(cmd))
    proc = subprocess.run(cmd, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f"Blender exited with non-zero code {proc.returncode}")

    report = json.loads(report_path.read_text(encoding="utf-8"))
    require_optix = (not args.allow_cpu) and ("4.5" in report["cycles"]["blender_version"])
    min_video_bytes = 100_000 if args.smoke else 1_000_000
    verify_animation_seam_b(
        report,
        expected_resolution=expected_res,
        require_optix=require_optix,
        min_video_bytes=min_video_bytes,
    )

    video = report["video"]
    print("[run_animation] Seam B verification PASSED:")
    print(f"  Blender:    {report['cycles']['blender_version']} ({report['cycles']['active_backend']} -> {report['cycles']['active_devices']})")
    print(f"  Kinematics: max_trans_err={report['kinematics_verification']['max_translation_error_mm']:.2e} mm, floor_min_clearance={report['animation']['floor_clearance_min_mm']} mm")
    print(f"  Video:      {video['file']} ({video['bytes']} B, {video['frame_count']} frames @ {video['fps']} fps, {video['duration_s']} s)")


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"[run_animation] FAILED: {exc}", file=sys.stderr)
        sys.exit(1)
