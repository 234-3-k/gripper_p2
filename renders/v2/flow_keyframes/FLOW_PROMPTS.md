# Google Flow（Veo）V2 关键帧与提示词使用指南

本目录存放由 Blender 4.5.9 LTS（Cycles OptiX）按 `export/v2/manifest.json` 严格同机位、同棚拍光照渲染出的 **7 张 1080p 精准 CAD 锚点图**。配合 Google Flow 的 **Frames to Video（首尾帧生视频）** 与 **Image to Video（图生视频）** 使用，可避免 AI 凭空脑补零件尺寸、比例与背面结构。

---

## 一、锚点图片清单

| 文件名 | 姿态 / 机位说明 | 用途 |
| :--- | :--- | :--- |
| `v2_flow_hero_working.png` | `Working`（40 mm 中位），`hero` 机位（85 mm） | 机械臂实景抓取片头图 / X-Ray 转场首帧 / 转盘起点 |
| `v2_flow_hero_open.png` | `Open`（80 mm 全开），`hero` 机位（85 mm） | 平行开合首帧 |
| `v2_flow_hero_closed.png` | `Closed`（0 mm 全闭），`hero` 机位（85 mm） | 平行开合尾帧 |
| `v2_flow_hero_back.png` | `Working`，`hero` 机位转盘旋转 180° 背面视角 | 360° 转盘半程锚点 |
| `v2_flow_xray_same_cam.png` | `Working`，`hero` **同机位** 半透明玻璃壳体透视双齿轮 | X-Ray 渐变转场尾帧 |
| `v2_flow_explode_start.png` | `Working` 未爆炸合拢态，`exploded_lifted` 机位（64 mm） | 爆炸展开首帧 |
| `v2_flow_explode_end.png` | `Working` 完全爆炸态（整体悬空 +52 mm），同机位 64 mm | 爆炸展开尾帧 |

---

## 二、A 类：强烈推荐（与 Blender 工程主体动画互补）

> Blender 已负责 100% 真实机构运动学（0–80 mm 四连杆、32 齿同步齿轮、40 件爆炸）；Google Flow 建议重点制作以下 **2 段高视觉张力片头/转场镜头**，剪进作品集片头与过渡处。

### 1. 协作机械臂实景抓取大片（片头 / 片尾，4–5 秒）
- **模式**：Google Flow → **Image to Video**（或 Ingredients to Video）
- **输入图**：`v2_flow_hero_working.png`
- **复制以下英文 Prompt**：
```text
Cinematic industrial product shot of this exact lightweight CNC aluminum parallel gripper mounted via its ISO-50 base flange onto the wrist of a sleek white collaborative robot arm in a modern robotics R&D lab. Soft natural studio lighting, shallow depth of field. The robot arm descends smoothly, positions the open gripper over a precision anodized dark metal cylindrical workpiece on a brushed steel test bench, and the parallel fingers close cleanly to grasp and lift it. Rigid machined metal parts, zero deformation, crisp metallic highlights, subtle servo hum and clean mechanical click.
```

### 2. 实心银铝外壳 → 半透明 X-Ray 透视双齿轮渐变（转场，3–4 秒）
- **模式**：Google Flow → **Frames to Video**
- **首帧**：`v2_flow_hero_working.png`
- **尾帧**：`v2_flow_xray_same_cam.png`
- **复制以下英文 Prompt**：
```text
Locked static camera, zero camera movement. Smooth material crossfade transition: the solid bead-blasted silver aluminum center housing gradually dissolves into a clear blue-tinted translucent glass shell, revealing the internal meshing stainless steel spur gears and bearings inside. All linkages, fingers, and fasteners remain crisp and stationary. Minimalist light gray studio, clean commercial engineering visualization.
```

---

## 三、B 类：备用整段 Flow 方案（如需纯 Flow 拼整片）

### 3. 平行夹指开合（4 秒，可正放+倒放循环）
- **模式**：**Frames to Video**
- **首帧**：`v2_flow_hero_open.png`
- **尾帧**：`v2_flow_hero_closed.png`
- **Prompt**：
```text
Locked static studio camera. Symmetrical parallel four-bar linkage robotic gripper closing smoothly from open to closed position. Both gunmetal aluminum fingers stay strictly vertical and parallel as the pocketed linkages pivot around steel pins. Rigid machined metal bodies, zero warping or bending, minimalist light gray studio, subtle precision servo sound.
```

### 4. 同机位悬浮爆炸展开（4–5 秒）
- **模式**：**Frames to Video**
- **首帧**：`v2_flow_explode_start.png`（若发现零件路径散乱，建议首尾互填生成“磁吸组装”，再在剪辑软件中倒放）
- **尾帧**：`v2_flow_explode_end.png`
- **Prompt**：
```text
Locked static studio camera. Precision CAD exploded view animation: the assembled robotic gripper lifts slightly while all machined aluminum housings, pocketed linkages, dual spur gears, bronze bushings, steel pins, and socket head screws separate smoothly along clean orthogonal axes into a floating exploded layout. Rigid metal parts, zero morphing, crisp studio shadows, subtle mechanical clicks.
```

### 5. 360° 转盘展示（分两段各 3–4 秒后拼接）
- **模式**：**Frames to Video**
- **第 1 段**：首帧 `v2_flow_hero_working.png` → 尾帧 `v2_flow_hero_back.png`
- **第 2 段**：首帧 `v2_flow_hero_back.png` → 尾帧 `v2_flow_hero_working.png`
- **Prompt**：
```text
Locked static studio camera. The lightweight CNC aluminum robotic gripper rotates smoothly 180 degrees around its vertical axis on an invisible turntable, revealing the rear servo motor housing, ISO-50 flange, and machined weight-reduction pockets. Rigid metal geometry, crisp specular highlights gliding over chamfers, minimalist light gray studio.
```

---

## 四、Google Flow 实战调优建议

1. **单段控制在 4–5 秒**：跨度越短，Veo 保持刚体直线与零件数量的能力越强。
2. **机位锁死词**：所有首尾同机位镜头务必保留 `Locked static studio camera, zero camera movement`，防止 AI 自行推拉镜头。
3. **爆炸“倒放技巧”**：AI 对“分散零件聚拢对齐”的几何约束通常比“聚合体炸开”更稳；若 `explode_start → explode_end` 出现零件轻微飘移，反过来用 `explode_end → explode_start` 生成后再倒放，效果往往更干脆。
4. **工程保底原则**：面试作品集建议以 Blender 生成的 `v2_showcase.mp4` 作为工程动作主体（100% 真机构零穿模），仅将 Flow 生成的“协作臂实景抓取片头”与“X-Ray 透视转场”剪入片头/转场点睛。
