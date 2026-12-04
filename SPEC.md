---
label: ready-for-agent
project: gripper_p2
status: ready-for-execution
glossary: ./GLOSSARY.md
adrs:
  - ./docs/adr/0001-use-solidworks-simulation-for-fea.md
  - ./docs/adr/0002-manifest-driven-cad-to-blender-handoff.md
  - ./docs/adr/0003-dual-gear-parallel-linkage-architecture.md
  - ./docs/adr/0004-tiered-fea-verification-strategy.md
---

# P2 轻量化平行连杆两指夹爪（`gripper_p2`）闭环研发规格书

## Problem Statement

作为面向求职与个人工程能力拓展的机械设计学习者/工程师，我希望产出一个真正具备产品竞争力的机械研发项目，将“AI 驱动 SolidWorks 参数化建模 → 人工有限元验证 → 参数改型优化 → Blender 工业级视觉呈现”串成完整工程闭环。当前面临三个核心痛点：

1. **环节割裂、缺乏产品说服力**：常见作品往往只做静态单模或走过场式渲染，缺少真实载荷工况、工程迭代依据和可复用的参数化能力，难以打动机械/机器人结构研发面试官。
2. **载体边界不清**：整机机器人过于庞大难以做透，普通单一零件又缺乏机构层次、装配公差与视觉张力。
3. **有限元验证门槛高**：直接从零开展复杂装配体仿真容易卡在边界条件、接触设置与结果解读上，需要清晰的分层路线和易懂的工程引导来支撑真实 V1 → V2 优化闭环。

## Solution

以“**标杆模组** + **可复用参数化工作流**”双轨模式，研发一款面向 ISO-50 协作机械臂的紧凑型轻量化平行连杆两指夹爪（`gripper_p2`）：

1. **参数基线驱动全约束建模**：以单一数据源的**参数基线**驱动 SolidWorks 原生建模，对核心**自制结构件**按可 CNC 加工特征做全约束精细建模，对外购件建立精确尺寸的**标准件占位体**，形成可重复生成的**设计版本**（V1、V2…）。
2. **人机协同分层仿真闭环**：在 SolidWorks Simulation 中遵循**分层仿真路线**——先针对**夹指**与**主动连杆**做单件静力学 V1 → V2 优化闭环，再用销钉接头完成子装配体静刚度与一阶模态复核；每版建模后产出通俗易懂的**仿真引导卡**，工程师实操后回填**仿真诊断单**，以定量数据驱动 V2 减重增刚改型。
3. **资产清单驱动自动化视觉交付**：SolidWorks 端自动分件导出高精度网格与**资产清单**，由 Blender 5.3 脚本一键读取、绑定材质、布光并输出跨版本一致的**视觉交付套件**（先交付 4–6 张工业级静帧，再推进 10–15 秒核心展示动画）。

## User Stories

1. As a mechanical engineering job seeker, I want a concrete robotic sub-assembly as the **标杆模组**, so that my portfolio demonstrates end-to-end mechanical design depth without being overwhelmed by full-robot scope.
2. As a mechanical engineering job seeker, I want the **标杆模组** to adopt a standard ISO-50 collaborative robot mounting interface and realistic payload ratings, so that experienced interviewers recognize the design as engineering-grade rather than a toy model.
3. As a mechanical engineering job seeker, I want every **设计版本** to be driven by a single authoritative **参数基线**, so that geometry, engineering specs, mass metrics, and optimization comparisons remain consistent and reproducible.
4. As a mechanical engineering job seeker, I want all custom CNC-machinable parts modeled as fully constrained **自制结构件**, so that regenerating the model after parameter edits never breaks sketches or assembly mates.
5. As a mechanical engineering job seeker, I want off-the-shelf motors, bearings, bushings, and fasteners represented as accurate **标准件占位体**, so that assembly fit, clearance checks, and FEA simplification follow real industrial practice.
6. As a mechanical engineering job seeker, I want an internal single-servo plus symmetrical dual-spur-gear drivetrain driving bilateral parallel four-bar linkages, so that both fingers move with zero-eccentricity symmetry and a clear torque-to-grip load path.
7. As a mechanical engineering job seeker, I want the gripper to achieve a 0–80 mm parallel gripping stroke with zero collision across its full range of motion, so that the kinematic design is physically valid.
8. As a mechanical engineering job seeker, I want the initial V1 **设计版本** to represent a solid, baseline manufacturable geometry before topology/pocket weight reduction, so that the subsequent FEA-driven V2 optimization demonstrates real, measurable engineering improvement.
9. As a mechanical engineering job seeker, I want automated post-build verification of rebuild status, full sketch constraints, mate health, interference, stroke limits, and measured part mass, so that every generated CAD version is trustworthy before I spend time on FEA.
10. As a mechanical engineer learning FEA optimization, I want each **设计版本** to come with an accessible **仿真引导卡** written in plain engineering language, so that I know exactly which faces to fix, where and how much load to apply, how to size the mesh, and how to interpret stress/displacement plots in SolidWorks Simulation.
11. As a mechanical engineer performing FEA, I want to follow a **分层仿真路线** starting with single-part static studies on the **夹指** and **主动连杆**, so that I can build physical intuition and complete the V1 → V2 loop cleanly without getting blocked by nonlinear multi-body contact failures.
12. As a mechanical engineer performing FEA, I want a structured **仿真诊断单** template to record safety factor, peak von Mises stress location, fingertip deflection, and screenshots, so that my simulation results feed cleanly into the next parametric revision.
13. As a mechanical engineering job seeker, I want AI to translate my V1 **仿真诊断单** into intuitive physical explanations and a concrete V2 **参数基线** proposal (weight-reduction pockets, ribs, enlarged fillets), so that I learn structural optimization principles while producing a stronger, lighter V2 design.
14. As a mechanical engineering job seeker, I want V2 to achieve FOS ≥ 2.5 and single-side fingertip deflection ≤ 0.30 mm under peak 60 N grip plus 2 kg (2G shock) vertical loading while reducing core **自制结构件** mass by at least 20% relative to V1, so that the portfolio presents compelling quantitative gains.
15. As a mechanical engineer advancing my CAE skills, I want a Tier 2 SolidWorks Simulation guide for sub-assembly static stiffness and first-order modal verification using pin connectors once V2 parts pass, so that my portfolio demonstrates both component-level and assembly-level validation.
16. As a CAD automation agent (Codex), I want the repository's domain glossary, ADRs, engineering specs, and verification criteria stated unambiguously, so that I can autonomously implement the SolidWorks COM modeling and export pipeline without guessing design intent.
17. As a CAD automation agent (Codex), I want each **设计版本** to export individual high-precision part meshes alongside a structured **资产清单**, so that downstream rendering requires zero manual mesh splitting or part re-labeling.
18. As a CAD automation agent (Codex), I want V1 and V2 artifacts stored in version-isolated locations across params, CAD, FEA, export, Blender, and renders categories, so that iterating to V2 never overwrites V1 baseline evidence.
19. As a rendering automation workflow, I want to ingest the **资产清单** in Blender 5.3 with GPU-accelerated ray tracing to automatically import parts, assign PBR materials by category, frame cameras, and render, so that regenerating visuals for V2 takes a single command.
20. As a mechanical engineering job seeker, I want the **视觉交付套件** to first produce 4–6 industrial studio still renders (hero shot, exploded view, translucent/section internal drivetrain view, and same-camera V1 vs V2 comparison paired with FEA results), so that I can immediately enrich my resume and PDF portfolio.
21. As a mechanical engineering job seeker, I want the **视觉交付套件** to subsequently produce a 10–15 second showcase animation (turntable, exploded expansion, and parallel finger gripping motion), so that I have an eye-catching demo for interviews, GitHub, and online showcases.
22. As a mechanical engineering interviewer reviewing this project, I want traceable artifacts linking the **参数基线**, native fully-constrained SolidWorks models, **仿真引导卡**, **仿真诊断单**, and V1/V2 rendered comparisons, so that I can verify the candidate's engineering rigor and authentic problem-solving process.

## Implementation Decisions

- **双轨项目定位**：以 `gripper_p2` 平行连杆两指夹爪作为核心**标杆模组**，同时将“**参数基线** → SolidWorks 自动建模与自检 → 分件导出与**资产清单** → Blender 自动渲染”沉淀为可跨**设计版本**复用的工作流框架。
- **单一数据源参数基线**：每个**设计版本**由独立 JSON 结构的**参数基线**驱动，覆盖以下核心契约字段（概念形态，供建模、验证与文档共同消费）：
  ```json
  {
    "version": "v1 | v2",
    "interface": { "flange_standard": "ISO-9409-1-50-4-M6", "pcd_mm": 50.0, "bolt_count": 4 },
    "kinematics": { "stroke_min_mm": 0.0, "stroke_max_mm": 80.0, "open_angle_deg": "...", "close_angle_deg": "..." },
    "drivetrain": { "gear_module_mm": 1.0, "gear_teeth": "...", "center_distance_mm": "...", "servo_envelope_mm": [40, 20, 40] },
    "dimensions": { "link_length_mm": "...", "link_thickness_mm": "...", "finger_geometry": "...", "pockets_enabled": false, "fillet_radius_mm": "..." },
    "materials": { "structural": "6061-T6", "pins": "45 Steel / 304 SS", "bushings": "Bronze", "pads": "TPU/Rubber" },
    "load_cases": { "grip_continuous_n": 40.0, "grip_peak_n": 60.0, "payload_kg": 2.0, "shock_g": 2.0 }
  }
  ```
- **传动与机构架构（遵循 ADR-0003）**：采用单台标准尺寸伺服电机占位体 + 内部对称双正齿轮同步啮合 + 双侧平行四连杆（**主动连杆** + **从动连杆**）驱动对称**夹指**。底座底部兼容 ISO 9409-1-50-4-M6 法兰。明确界定该机构无机械自锁，持续夹持依赖伺服电机保持扭矩。
- **自制件与标准件建模边界**：
  - **自制结构件**（底座安装法兰、左右/前后主壳体、**主动连杆**、**从动连杆**、**夹指**、指垫压板/防滑垫结构）全部按真实可 CNC 加工特征做全约束参数化建模；V1 为实心基准构型（保留基本装配孔、轴位与基础圆角），V2 在 FEA 指导下增加三角减重槽、加强筋与防应力集中大圆角。
  - **标准件占位体**（伺服电机、铜合金衬套、销轴、轴承、标准内六角紧固件）按真实国标/主流产品外廓尺寸参数化建立简化体。
  - 内部双正齿轮在 CAD 端以参数化直齿轮廓表达以兼顾透视与爆炸视觉效果；在有限元阶段按等效扭矩直接施加于主动驱动轴/主动连杆，不进行齿面接触仿真。
- **核心工程规格与验收目标**：
  - 整体包络高约 150–165 mm；平行夹持行程 0–80 mm；
  - 校核工况：单侧持续夹持力 40 N、峰值 60 N；额定提重 2.0 kg，按 2G 冲击折算 40 N 垂直负载（剪力 + 弯矩组合）；
  - V2 验收指标：峰值工况安全系数 FOS ≥ 2.5，单侧指尖最大弹性挠度 ≤ 0.30 mm，核心主承力**自制结构件**相对 V1 减重 ≥ 20%。
- **有限元工具与分层协同（遵循 ADR-0001 与 ADR-0004）**：
  - 全程采用 SolidWorks Simulation，避免跨软件几何修模；
  - 执行两层**分层仿真路线**：第一层先做**夹指**与**主动连杆**单件静力学 V1 → V2 闭环，第二层在 V2 单件达标后用销钉接头（Pin Connector）对“底座 + 连杆 + 夹指”子装配体做静刚度与一阶模态复核；
  - 人机交接通过结构化**仿真引导卡**（含大白话操作步骤、手算等效载荷推导、约束面标识、网格与结果判读要点）和**仿真诊断单**（记录 FOS、最大应力值与位置、最大位移、截图与发现）完成。
- **CAD → Blender 自动化交接契约（遵循 ADR-0002）**：
  - SolidWorks 建模流水线自动按零件导出高精度三角网格并输出**资产清单**，清单契约包含：版本标识、零件唯一语义 ID、类别（自制结构件 / 标准件占位体）、材质类别枚举（如喷砂银铝、枪灰阳极铝、拉丝钢、黄铜、哑光黑胶）、相对网格引用、装配变换矩阵/位姿及实测质量等工程元数据。
  - 产物按版本隔离并归类为参数基线、CAD 原生模型、FEA 引导与诊断记录、导出网格与资产清单、Blender 脚本、最终视觉交付物六个职责域。
- **视觉交付与算力配置**：面向本机 Blender 5.3 与 RTX 4060 GPU（Cycles OptiX 硬件光追），分两阶段交付**视觉交付套件**——先产出 4–6 张工业级静帧（主视图、爆炸图、半透视内部齿轮图、同机位 V1/V2 对比图），再产出 10–15 秒展示动画（转盘 + 爆炸 + 开合运动）。

## Testing Decisions

- **测试设计原则**：仅验证最高层级的外部可观测产物与跨阶段契约，绝不耦合内部草图绘制顺序、特征命名细节或辅助函数实现。
- **接缝 A（参数基线 → SolidWorks 原生建模与资产清单校验，CAD 阶段核心验收口）**：
  - **测试对象**：以指定**设计版本**的**参数基线**为输入驱动的完整建模、工程检查与导出流水线。
  - **外部可观测断言**：
    1. 所有预期**自制结构件**、**标准件占位体**与总装配体原生文件成功落盘，重新加载并强制重建后零错误、零警告；
    2. 全模型草图 100% 处于完全定义（Fully Defined）状态，装配体所有配合有效且无过定义/悬空报错；
    3. 各零件实体数量符合预期，ISO-50 法兰孔距、0–80 mm 开合极限位几何包络准确，装配体在极限位与工作位均零实体干涉；
    4. 准确读取并输出核心**自制结构件**实测质量（V2 阶段额外断言核心承力自制件相对 V1 减重 ≥ 20%）；
    5. 导出的分件网格文件全部存在、非空且网格尺寸合理，**资产清单**结构合法且所有引用与材质类别枚举完整匹配。
- **接缝 B（资产清单 → Blender 无头渲染冒烟校验，渲染阶段核心验收口）**：
  - **测试对象**：消费**资产清单**与分件网格的 Blender 5.3 自动化渲染入口。
  - **外部可观测断言**：命令行无头执行零异常退出，清单内全部零件成功载入并绑定对应材质，输出符合目标分辨率的非空静帧或视频文件。
- **人机 FEA 门禁（非自动化单元测试）**：由工程师在 SolidWorks Simulation 实操后填写**仿真诊断单**，以定量验收阈值（FOS ≥ 2.5、单侧指尖挠度 ≤ 0.30 mm、模态与整机刚度无短板）作为 V1 → V2 及 V2 → 渲染的阶段放行门禁。
- **仓库校验先例**：延续仓库既有的端到端验证模式——直接连接运行中的本机 SolidWorks 桌面会话接口，对工具/文档状态与结构化输出做黑盒断言，而非使用模拟假对象替代真实 SolidWorks 环境。

## Out of Scope

- 整机机器人机械臂、底盘或多指灵巧手设计（仅聚焦末端平行连杆两指夹爪**标杆模组**）；
- 电子硬件电路设计、驱动板 PCB、嵌入式控制固件与闭环力控算法；
- 供应链报价、开模注塑工艺、批量采购 BOM 与商业量产认证；
- 全装配体多体非线性摩擦接触 FEA、齿轮齿面接触疲劳仿真及热-流-固多物理场耦合分析；
- 云端 CI/CD 渲染农场或远程无头 SolidWorks 服务部署；
- 最终视觉配色与棚拍光影美学基调定稿（明确延后至 Blender 渲染阶段开始前再敲定）。

## Further Notes

- 领域术语以本项目目录内的 `GLOSSARY.md` 为唯一标准，所有脚本、文档与报告均应使用规范术语并避免已标明的禁用同义词。
- 关键架构取舍已记录在本项目目录 `docs/adr/`（ADR-0001 至 ADR-0004），后续若发生颠覆性路线变更应按 ADR 规范更新决策记录。
- 协同分工边界：本仓库由 Codex 与 Antigravity 共同维护；CAD 参数化建模、自检脚本、导出与**仿真引导卡**生成交由 Codex 执行，SolidWorks Simulation 仿真由用户亲自实操并回填**仿真诊断单**，视觉美学基调（Q15）待进入渲染阶段前再确认。
