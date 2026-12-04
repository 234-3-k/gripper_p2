---
label: ready-for-agent
project: gripper_p2
assignee: codex
spec: ./SPEC.md
glossary: ./GLOSSARY.md
tickets_dir: ./tickets/
---

# Codex 票据执行导航与并行波次（`gripper_p2`）

> **给 Codex 的执行说明**
> - 请先阅读仓库规范 [AGENTS.md](../../AGENTS.md)、领域词汇表 [GLOSSARY.md](./GLOSSARY.md)、架构决策记录（`./docs/adr/0001`–`0004`）及完整规格书 [SPEC.md](./SPEC.md)。
> - 所有 SolidWorks 自动化通过项目根目录 `from solidworks_com import connect` 连接当前桌面会话，所有生成产物归入 `project/gripper_p2/` 下的六个子目录（`params/`、`cad/`、`fea/`、`export/`、`blender/`、`renders/`）。
> - 本项目已按**曳光弹垂直切片**拆分为 9 张独立票据（位于 `./tickets/`）。请按**前沿波次（Frontier Waves）**执行——**同一波次内无依赖冲突的票据可并行推进**。

---

## 并行执行波次总览

```text
Wave 1: [01] 参数基线 + 底座法兰端到端曳光弹
          │
Wave 2: ┌─┴──────────────┬───────────────┐  (三票可并行)
       [02] 底座传动    [03] 平行四连杆  [04] 夹指与指垫
        └─┬──────────────┴───────┬───────┘
Wave 3:  [05] V1 总装集成、全行程零干涉与完整 V1 资产清单
          │
Wave 4: ┌─┴──────────────────────────┐      (两票可并行)
       [06] V1 仿真引导卡与诊断单    [08] Blender 5.3 静帧渲染管线
        │   (→ 人工 SW Simulation)    │
Wave 5: [07] V2 轻量化改型闭环        │
        │   (→ 人工 V2 复核门禁)      │
Wave 6: └──────────────┬─────────────┘
                      [09] 最终视觉交付套件（V1/V2 对比 + 10–15s 动画）
```

---

## 票据索引（一票一文件）

| 波次 | 票据 | 依赖（Blocked by） | 状态 | 说明 |
| :---: | :--- | :--- | :---: | :--- |
| Wave 1 | [01-v1-params-and-flange-tracer-bullet.md](./tickets/01-v1-params-and-flange-tracer-bullet.md) | 无（已验收） | `done` | 首颗曳光弹：参数基线 + 共享建模/校验/导出骨架 |
| Wave 2 | [02-base-housing-and-drivetrain-subsystem.md](./tickets/02-base-housing-and-drivetrain-subsystem.md) | `01` | `done` | 底座传动子装配已通过中立位校验 |
| Wave 2 | [03-parallel-four-bar-linkage-slice.md](./tickets/03-parallel-four-bar-linkage-slice.md) | `01` | `done` | 四种零件已通过接缝 A 单件验收 |
| Wave 2 | [04-finger-and-pad-end-effector-slice.md](./tickets/04-finger-and-pad-end-effector-slice.md) | `01` | `done` | 夹指与防滑指垫已通过接缝 A 单件验收 |
| Wave 3 | [05-v1-full-assembly-verification-and-manifest.md](./tickets/05-v1-full-assembly-verification-and-manifest.md) | `02`, `03`, `04` | `done` | V1 总装集成、三姿态零干涉与完整资产清单 |
| Wave 4 | [06-v1-tiered-fea-handoff-package.md](./tickets/06-v1-tiered-fea-handoff-package.md) | `05` | `done` | 已交付引导卡和诊断单，等待人工 V1 FEA 回填 |
| Wave 4 | [08-blender-still-render-pipeline-tracer-bullet.md](./tickets/08-blender-still-render-pipeline-tracer-bullet.md) | `05` | `done` | 已通过 Blender 4.5.9 LTS (RTX 4060 OptiX) 接缝 B 校验并交付 1080p V1 三视图静帧套件 |
| Wave 5 | [07-v2-lightweight-optimization-and-fea-loop.md](./tickets/07-v2-lightweight-optimization-and-fea-loop.md) | `06` + 人工 V1 FEA | `done` | 已完成 V2 轻量化+美学装配体建模（核心铝件减重 26.41%）、接缝 A 校验与 V2 双层仿真交接包 |
| Wave 6 | [09-final-visual-suite-and-animation.md](./tickets/09-final-visual-suite-and-animation.md) | `07` + 人工 V2 FEA, `08` | `ready-for-agent` | V1/V2 对比静帧 + 10–15 秒展示动画最终交付 |

---

## 当前推荐 Codex 首轮推进范围

1. 立即执行 **Wave 1 (`01`)**；
2. 并行或依次完成 **Wave 2 (`02`, `03`, `04`)**；
3. 汇合完成 **Wave 3 (`05`)**；
4. 立即执行 **Wave 4 (`06`)** 向用户交付《V1 仿真引导卡》与诊断单模板（若用户已确认视觉基调 Q15，可同步并行推进 **`08`**），在用户回填 V1 仿真诊断单后再进入 **Wave 5 (`07`)** 与 **Wave 6 (`09`)**。
