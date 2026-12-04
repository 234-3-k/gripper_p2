# 使用 SolidWorks Simulation 作为有限元分析工具

本项目需要跑通“AI 参数化建模 → 人工有限元验证 → AI 改型迭代”的工程闭环，且以求职作品集与个人工程能力拓展为目标。我们决定采用 SolidWorks Simulation 而非独立 CAE 求解器（如 ANSYS Workbench），以消除跨软件几何格式转换带来的修模损耗，并在同一套原生 SolidWorks 文档中实现 V1 到 V2 的快速重建与复算。

## Considered Options

- **ANSYS Workbench**：行业 CAE 认可度更高、多物理场能力强，但跨软件导出/重关联成本高，会拉长参数化改型闭环周期并提高前期上手门槛。
- **SolidWorks Simulation（选定）**：与本仓库已打通的 SolidWorks COM 自动建模无缝衔接，静力学强度/刚度、安全系数与模态分析完全满足当前机器人局部模组的工程验证需求。

## Consequences

- 仿真算例可直接随 `.SLDPRT` / `.SLDASM` 保存，参数更新后只需复核边界条件即可重算。
- 需要严格控制自制件与标准件的几何简化边界，确保网格质量与接触设置可控。
