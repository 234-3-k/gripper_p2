# 08: Blender 5.3 自动化静帧渲染曳光弹（接缝 B 验证 + V1 工业静帧）

**What to build:** 构建消费**资产清单**的 Blender 5.3（Cycles OptiX 硬件光追）自动化渲染管线，以 V1 **资产清单**为输入跑通“无手工拆件、一键导入分件网格 → 按材质类别自动绑定 PBR 材质 → 三点棚拍布光与多机位构图 → 无头批量出图”的完整闭环，在等待 V2 FEA 期间提前打通接缝 B 冒烟验证并产出首套 V1 工业级静帧（主视图、爆炸装配图、半透视内部齿轮传动图）。

**Blocked by:** 05: V1 总装配体集成、全行程零干涉验证与完整 V1 资产清单（最终色彩与光影基调 Q15 需与用户确认后定稿）

**Status:** done

- [x] 渲染入口仅以指定**设计版本**的**资产清单**为输入，不依赖手工场景整理，切换版本即可自动复现同机位、同灯光与同材质映射
- [x] 通过本机 Blender 命令行无头执行并启用 Cycles OptiX GPU 加速（便携版 Blender 4.5.9 LTS + RTX 4060 OptiX，兼容保留 `566.07` 驱动，脚本同时兼容 Blender 5.3），通过接缝 B 冒烟断言：零异常退出、清单内全部 40 个零件成功载入且无缺材质粉红/丢失件
- [x] 成功输出首批非空、达到目标分辨率（`1920×1080`）的 V1 工业级静帧图组，包含主视角棚拍图（`v1_hero.png`）、爆炸装配图（`v1_exploded.png`）与半透明壳体透视内部同步双齿轮图（`v1_xray_gears.png`）
- [x] 爆炸图位移与透视材质配置完全参数化（集中于 `project/gripper_p2/blender/render_config.json`），可直接被 `09` 复用于 V2 同机位对比渲染与动画生成

## 交付物与验收记录

- 管线入口与模块：`project/gripper_p2/blender/`（`render_config.json`、`materials.py`、`studio.py`、`render_stills.py`、`run_render.py`）
- 一键运行命令：`python project/gripper_p2/blender/run_render.py --version v1 --save-blend project/gripper_p2/renders/v1/v1_studio_scene.blend`
- 输出静帧（`1920×1080`，Cycles OptiX 128 samples + OptiX 降噪，现代极简浅灰棚拍风 Q15）：
  - `project/gripper_p2/renders/v1/stills/v1_hero.png`（1,872,593 B，9.78s）
  - `project/gripper_p2/renders/v1/stills/v1_exploded.png`（1,972,801 B，9.66s）
  - `project/gripper_p2/renders/v1/stills/v1_xray_gears.png`（1,980,594 B，11.79s）
  - `project/gripper_p2/renders/v1/stills/v1_render_report.json`（40/40 零件载入、0 缺材质、0 粉红像素）
