# AprilTag 跟踪：香橙派源码备份

2026-12-27 采自 `/home/orangepi/faster_tracker/`，保留板端目录结构及脚本执行权限。

- `phase3d/`：第三阶段状态机、场景、实机地面影子运行与显示。板端没有独立的笔记本 3A/3B 虚拟环境。
- `phase4/`：4B 局部轨迹规划，包括授权目标适配、测试栅格、隔离规划器、轨迹显示与检查脚本。`onekey_4b.sh` 为入口，影子配置见 `planner_shadow.launch`。

已观察到真实数据驱动的规划曲线；连续性、近距离相对运动与定距终点尚未完成验收。该快照不包含后续方案 B/C 改动。测试栅格不代表真实障碍物，仅用于地面影子验证，不接管飞控。

## 恢复说明

在独立目录检出后保留两个目录的同级关系。板端还需原有 phase1、phase2、phase2b、VINS/TF、Docker 及本地镜像 `vins-noetic-arm64:v3`。本仓库不含这些外部依赖、运行记录、历史备份或编译产物。`phase4/src/CMakeLists.txt` 是指向 ROS Noetic 容器内 catkin 的符号链接。可在香橙派副本中执行：

```bash
cd phase4
bash build.sh
bash check_load.sh
bash check_grid.sh
```

`phase4/src` 已包含适配源码，无需重跑 `prepare.py`。原始来源：[xu0829/3d_map_and_fast_tracker](https://github.com/xu0829/3d_map_and_fast_tracker/tree/3804800b686510775d64641da82ba578c2d6399c) 内的 Elastic Tracker 等组件；各组件的版权和许可归原作者，参见各包声明与上游项目。
