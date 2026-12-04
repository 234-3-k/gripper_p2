"""一键调度 Blender 无头渲染并执行接缝 B 黑盒冒烟断言。"""
import argparse
import json
import shutil
import subprocess
import sys
from pathlib import Path

PROJECT_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = PROJECT_DIR.parents[1]
BLENDER_DIR = Path(__file__).resolve().parent

PORTABLE_BLENDER_CANDIDATES = [
    REPO_ROOT / ".runtime" / "blender-4.5-lts" / "blender-4.5.9-windows-x64" / "blender.exe",
    Path(r"C:\Program Files\Blender Foundation\Blender 5.3\blender.exe"),
]


def resolve_blender(explicit_path):
    if explicit_path:
        p = Path(explicit_path)
        if not p.is_file():
            raise FileNotFoundError(f"Blender executable not found: {p}")
        return p
    for cand in PORTABLE_BLENDER_CANDIDATES:
        if cand.is_file():
            return cand
    found = shutil.which("blender")
    if found:
        return Path(found)
    raise FileNotFoundError("No Blender executable found in .runtime, Program Files, or PATH.")


def verify_seam_b(report, expected_resolution, require_optix):
    """按规格书接缝 B 执行黑盒断言。"""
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

    assert len(report["shots"]) > 0, "No shots rendered"
    for s in report["shots"]:
        img_path = Path(s["file"])
        assert img_path.is_file(), f"Missing output image: {img_path}"
        assert s["bytes"] > 50_000, f"Output image suspiciously small ({s['bytes']} bytes): {img_path}"
        stats = s["image_stats"]
        assert [stats["width"], stats["height"]] == expected_resolution, (
            f"Resolution mismatch for {img_path}: {[stats['width'], stats['height']]} vs {expected_resolution}"
        )
        assert stats["std_luma"] > 0.005, f"Blank or uniform image detected: {img_path}"
        assert stats["pink_pixels"] == 0, f"Detected {stats['pink_pixels']} pink missing-material pixels in {img_path}"


def main():
    parser = argparse.ArgumentParser(description="Run gripper_p2 Blender still pipeline & Seam B verification")
    parser.add_argument("--version", default="v1", help="Design version (e.g. v1, v2)")
    parser.add_argument("--blender", default="", help="Path to blender.exe")
    parser.add_argument("--manifest", default="", help="Override manifest.json path")
    parser.add_argument("--config", default=str(BLENDER_DIR / "render_config.json"), help="Path to render_config.json")
    parser.add_argument("--output-dir", default="", help="Override output directory")
    parser.add_argument("--shots", default="", help="Comma-separated shots (default: all)")
    parser.add_argument("--configuration", default="", help="Assembly configuration (Working/Open/Closed)")
    parser.add_argument("--samples", type=int, default=0, help="Override Cycles samples")
    parser.add_argument("--resolution", default="", help="Override WxH resolution")
    parser.add_argument("--smoke", action="store_true", help="Fast smoke test (640x360, 24 samples)")
    parser.add_argument("--save-blend", default="", help="Optional .blend output path")
    parser.add_argument("--allow-cpu", action="store_true", help="Do not require GPU/OptiX")
    args = parser.parse_args()

    blender_exe = resolve_blender(args.blender)
    manifest_path = Path(args.manifest) if args.manifest else (PROJECT_DIR / "export" / args.version / "manifest.json")
    config_path = Path(args.config)
    cfg = json.loads(config_path.read_text(encoding="utf-8"))

    if args.output_dir:
        output_dir = Path(args.output_dir)
    elif args.smoke:
        output_dir = PROJECT_DIR / "renders" / args.version / "smoke"
    else:
        output_dir = PROJECT_DIR / "renders" / args.version / "stills"

    samples = args.samples
    resolution = args.resolution
    if args.smoke:
        if samples <= 0:
            samples = 24
        if not resolution:
            resolution = "640x360"

    expected_res = [int(x) for x in resolution.lower().split("x")] if resolution else list(cfg["render"]["resolution"])
    report_path = output_dir / f"{args.version}_render_report.json"

    cmd = [
        str(blender_exe),
        "-b",
        "--factory-startup",
        "--python-exit-code",
        "1",
        "--python",
        str(BLENDER_DIR / "render_stills.py"),
        "--",
        "--manifest",
        str(manifest_path),
        "--config",
        str(config_path),
        "--output-dir",
        str(output_dir),
        "--report",
        str(report_path),
    ]
    if args.shots:
        cmd.extend(["--shots", args.shots])
    if args.configuration:
        cmd.extend(["--configuration", args.configuration])
    if samples > 0:
        cmd.extend(["--samples", str(samples)])
    if resolution:
        cmd.extend(["--resolution", resolution])
    if not args.allow_cpu:
        cmd.append("--require-gpu")
    if args.save_blend:
        cmd.extend(["--save-blend", str(args.save_blend)])

    print("[run_render] Executing:", " ".join(cmd))
    proc = subprocess.run(cmd, check=False)
    if proc.returncode != 0:
        raise RuntimeError(f"Blender exited with non-zero code {proc.returncode}")

    report = json.loads(report_path.read_text(encoding="utf-8"))
    require_optix = (not args.allow_cpu) and ("4.5" in report["cycles"]["blender_version"])
    verify_seam_b(report, expected_resolution=expected_res, require_optix=require_optix)

    print("[run_render] Seam B verification PASSED:")
    print(f"  Blender:  {report['cycles']['blender_version']} ({report['cycles']['active_backend']} -> {report['cycles']['active_devices']})")
    print(f"  Parts:    {report['loaded_part_count']}/{report['manifest_part_count']} loaded, 0 missing materials, 0 pink issues")
    for s in report["shots"]:
        st = s["image_stats"]
        print(f"  Shot [{s['shot']}]: {s['file']} ({st['width']}x{st['height']}, {s['bytes']} B, {s['elapsed_s']}s, luma={st['mean_luma']})")


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"[run_render] FAILED: {exc}", file=sys.stderr)
        sys.exit(1)
