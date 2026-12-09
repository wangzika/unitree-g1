# HongTu 原生节点集成补丁

`hongtu-web-native-integration.patch` 从本次机器人上的 `.hongtu-web-backup` 集成前备份与已部署源文件生成，包含：

| 文件（相对 G1Nav2D） | 修改 |
| --- | --- |
| `src/fastlio2/src/map_builder_node.cpp` | 建图输出路径参数、全局建图点云发布、退出处理 |
| `src/fastlio2/src/localizer_node.cpp` | 连续 ICP 误差和有效性、服务成功状态更新、网页朝向与重力对齐约定 |
| `src/fastlio2/src/localizer/icp_localizer.cpp` | 保留重力对齐旋转，在 map 平面扰动 yaw 生成候选 |

该补丁针对现场已有 HongTu 版本，不承诺适用于所有同名仓库或分支。基线文件已经包含的上游/现场修改不在补丁中；不要用重置仓库的方式覆盖现有工作。

在尚未集成的对应环境中，先备份原文件，并检查：

```bash
cd ~/HongTu/G1Nav2D
git apply --check ~/HongTu-web/patches/hongtu-web-native-integration.patch
git apply ~/HongTu-web/patches/hongtu-web-native-integration.patch
source /opt/ros/noetic/setup.bash
source devel/setup.bash
catkin_make -j2 -l2 map_builder_node localizer_node
```

如果检查失败，应对照当前源码逐项核对，不能强行覆盖。已经集成的机器无需再次应用；也可用 `git apply --reverse --check` 判断完整补丁是否已经存在。

`tools/patch_hongtu.py` 是原有的带备份集成脚本。脚本与统一补丁**选择一种应用**，不要重复执行两种修改流程。此目录不提供 HongTu 完整源码或第三方许可证授权，相关依赖继续遵循其各自的许可证。
