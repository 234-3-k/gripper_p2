"""纯 Python 解析运动学计算与清单位姿核验（零 SolidWorks/COM 依赖）。"""
import json
import math
from pathlib import Path

STATIC_PART_IDS = (
    "base_mount_flange",
    "base_housing",
    "servo",
    "bearing_688_left",
    "bearing_688_right",
    "flange_screw_1",
    "flange_screw_2",
    "flange_screw_3",
    "flange_screw_4",
    "servo_screw_1",
    "servo_screw_2",
    "servo_screw_3",
    "servo_screw_4",
)


def _pose(rotation, point):
    return [
        [float(rotation[0][0]), float(rotation[0][1]), float(rotation[0][2]), float(point[0])],
        [float(rotation[1][0]), float(rotation[1][1]), float(rotation[1][2]), float(point[1])],
        [float(rotation[2][0]), float(rotation[2][1]), float(rotation[2][2]), float(point[2])],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _drive_pose(x, y, z, phase=0.0):
    c, s = math.cos(phase), math.sin(phase)
    return _pose([[c, -s, 0.0], [0.0, 0.0, 1.0], [-s, -c, 0.0]], (x, y, z))


def compute_component_poses(params: dict, angle_deg: float, static_transforms_mm: dict) -> dict:
    """根据参数基线与驱动角（度）计算全部 40 个零件的 4x4 行主序装配矩阵（平移单位为 mm）。"""
    angle = math.radians(float(angle_deg))

    d = params["drivetrain"]
    dims = params["dimensions"]
    linkage = params["linkage"]
    fg = dims["finger_geometry"]
    pivot_cfg = linkage["pivot"]

    center_dist = float(d["center_distance_mm"])
    centers = (-center_dist / 2.0, center_dist / 2.0)

    pivot = float(dims["drive_pivot_height_mm"])
    follower = pivot + float(dims["pivot_spacing_vertical_mm"])
    length = float(dims["link_length_mm"])
    thickness = float(dims["link_thickness_mm"])

    link_mount = linkage["gear_mount"]
    drive_y = float(link_mount["mating_face_assembly_y_mm"])
    follower_y = float(linkage["driven_face_assembly_y_mm"])
    gear_y = drive_y - float(d["gear"]["width_mm"])
    web_face = gear_y - float(d["gear"]["web_clearance_mm"])
    web_back = web_face - float(d["housing"]["web_thickness_mm"])

    layer_offset = (follower_y - drive_y) / 2.0
    assembly_y = drive_y + thickness / 2.0 + layer_offset
    fork_width = thickness + 2.0 * float(fg["fork_side_clearance_mm"])
    web = 2.0 * layer_offset - fork_width
    pin_stop = float(fg["pin_to_adjacent_slot_clearance_mm"])
    pin_inner_end = web / 2.0 - pin_stop
    pin_length = float(pivot_cfg["pin_length_mm"])
    finger_width = 2.0 * (pin_length - pin_inner_end)

    poses = {}
    for pid in STATIC_PART_IDS:
        if pid not in static_transforms_mm:
            raise KeyError(f"Missing static transform for part '{pid}'")
        mat = static_transforms_mm[pid]
        poses[pid] = [[float(v) for v in row] for row in mat]

    # 伺服输出键与左主动齿轮同相位旋转
    poses["servo_output_key"] = _drive_pose(centers[0], web_back, pivot, -angle)

    pin_rotation = [[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]]
    bolt_centres = link_mount["bolt_centres_local_xy_mm"]

    for side, sign, x in zip(("left", "right"), (-1.0, 1.0), centers):
        phase = sign * angle
        distal_x = x + length * math.sin(phase)
        lift = length * math.cos(phase)
        low = pivot + lift
        high = follower + lift

        rad = (math.sin(phase), 0.0, math.cos(phase))
        tan = (math.cos(phase), 0.0, -math.sin(phase))
        link_rotation = [[rad[0], tan[0], 0.0], [0.0, 0.0, 1.0], [rad[2], tan[2], 0.0]]
        finger_rotation = [[sign, 0.0, 0.0], [0.0, 0.0, -sign], [0.0, 1.0, 0.0]]

        poses[f"sync_spur_gear_{side}"] = _drive_pose(x, gear_y, pivot, phase)
        poses[f"drive_link_{side}"] = _pose(link_rotation, (x, drive_y, pivot))
        poses[f"driven_link_{side}"] = _pose(link_rotation, (x, follower_y, follower))
        poses[f"finger_{side}"] = _pose(finger_rotation, (distal_x, assembly_y, low))
        poses[f"grip_pad_{side}"] = _pose(finger_rotation, (distal_x, assembly_y, low))

        joints = (
            ("drive_tip", distal_x, low, drive_y, assembly_y - finger_width / 2.0),
            ("follower_base", x, follower, follower_y, follower_y),
            ("follower_tip", distal_x, high, follower_y, assembly_y + finger_width / 2.0 - pin_length),
        )
        for joint, jx, jz, bush_y, pin_y in joints:
            poses[f"pivot_bushing_{side}_{joint}"] = _pose(link_rotation, (jx, bush_y, jz))
            poses[f"pivot_pin_{side}_{joint}"] = _pose(pin_rotation, (jx, pin_y, jz))

        for index, (u, v) in enumerate(bolt_centres, 1):
            bx = x + float(u) * rad[0] + float(v) * tan[0]
            by = drive_y + thickness
            bz = pivot + float(u) * rad[2] + float(v) * tan[2]
            poses[f"gear_screw_{side}_{index}"] = _pose(link_rotation, (bx, by, bz))

    return poses


def extract_static_transforms(manifest: dict) -> dict:
    """从清单默认配置或零件表提取静态零件的 4x4 矩阵（mm）。"""
    default_cfg = manifest.get("default_configuration", "Working")
    cfg_transforms = manifest.get("configurations", {}).get(default_cfg, {}).get("transforms", {})
    part_map = {p["id"]: p["transform"] for p in manifest["parts"]}
    static = {}
    for pid in STATIC_PART_IDS:
        static[pid] = cfg_transforms.get(pid, part_map[pid])
    return static


def verify_against_manifest(params: dict, manifest: dict, tol_mm: float = 1e-3) -> dict:
    """将解析运动学结果与 manifest 中 Working / Closed / Open 三组真实矩阵逐项比对。"""
    static_transforms = extract_static_transforms(manifest)
    configs = manifest.get("configurations", {})
    required_configs = ("Working", "Closed", "Open")
    for cfg_name in required_configs:
        if cfg_name not in configs:
            raise KeyError(f"Manifest missing configuration '{cfg_name}'")

    max_rot_err = 0.0
    max_trans_err_mm = 0.0
    checked_parts = 0

    for cfg_name in required_configs:
        cfg_data = configs[cfg_name]
        angle_deg = float(cfg_data["drive_angle_deg"])
        expected_transforms = cfg_data["transforms"]
        computed = compute_component_poses(params, angle_deg, static_transforms)

        if set(computed.keys()) != set(expected_transforms.keys()):
            missing = sorted(set(expected_transforms.keys()) - set(computed.keys()))
            extra = sorted(set(computed.keys()) - set(expected_transforms.keys()))
            raise AssertionError(f"{cfg_name}: part key mismatch missing={missing}, extra={extra}")

        checked_parts = len(computed)
        for pid, c_mat in computed.items():
            e_mat = expected_transforms[pid]
            for r in range(3):
                for col in range(3):
                    err = abs(float(c_mat[r][col]) - float(e_mat[r][col]))
                    if err > max_rot_err:
                        max_rot_err = err
                t_err = abs(float(c_mat[r][3]) - float(e_mat[r][3]))
                if t_err > max_trans_err_mm:
                    max_trans_err_mm = t_err

    if max_rot_err >= 1e-5:
        raise AssertionError(f"Rotation error {max_rot_err} exceeds 1e-5")
    if max_trans_err_mm >= tol_mm:
        raise AssertionError(f"Translation error {max_trans_err_mm} mm exceeds {tol_mm} mm")

    return {
        "checked_configurations": list(required_configs),
        "part_count": checked_parts,
        "max_rotation_error": max_rot_err,
        "max_translation_error_mm": max_trans_err_mm,
    }


def main():
    project_dir = Path(__file__).resolve().parents[1]
    params = json.loads((project_dir / "params" / "v2" / "baseline.json").read_text(encoding="utf-8"))
    manifest = json.loads((project_dir / "export" / "v2" / "manifest.json").read_text(encoding="utf-8"))
    summary = verify_against_manifest(params, manifest)
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
