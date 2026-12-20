# Unitree G1 网页导航控制台

面向 **Unitree G1 EDU+** 人形机器人的网页端三维点云建图、地图版本管理、实时三维动态避障与自主导航控制台。基于机器人现有 ROS Noetic、HongTu 建图/定位底层与 Unitree SDK 构建，浏览器无需安装客户端或访问外部 CDN。

- 实机访问入口：**http://192.168.0.108:8088/**
- 机器人部署目录：`/home/unitree/HongTu-web`（`systemd --user` 服务 `hongtu-web.service`，已启用 `Linger=yes`）
- 当前已部署实机激活地图：`落地建图-20261209-1538`（v16，`100,917` 点，地面基准 `Z ≈ -1.25 m`）

---

## 实机调试演示

以下动图由 2026-12-20 现场实机调试视频（`IMG_5809.MOV`，2.5× 加速）转换生成，展示 Unitree G1 在实景走廊环境中的自主转向、前向步行与实时避障调试过程：

![Unitree G1 实机导航调试演示](output/playwright/debug-demo.gif)

---

## 界面截图

以下截图采集于 2026-12-20 机器人真实网页（地图 v16，`100,917` 点，行走默认关闭，支持三维长方体机身、实时三维障碍点云、动态目标矢量与自动地面基准投影）：

三维点云工作台、实时三维障碍与动态目标图层、点位管理与导航控制：

![Unitree 导航控制台三维视图](output/playwright/console-3d.png)

<details>
<summary>二维通行地图与区域约束编辑</summary>

查看二维占用栅格、静态障碍格、实时避障格、命名点位，以及禁行区 / 限速区 / 作业区设置：

![二维导航图与区域编辑面板](output/playwright/map-zones-2d.png)

</details>

<details>
<summary>点云编辑与三维显示设置</summary>

支持按矩形 / 圆形 / 多边形与高度范围擦除或保留点云、自动地面基准障碍投影（`Z -1.05 ~ 0.15 m`）以及静态格 / 实时避障格 / 实时 3D 障碍点云分层开关：

![点云编辑与三维显示设置](output/playwright/pointcloud-edit.png)

</details>

---

## 核心升级与已解决问题

本版本围绕 Unitree G1 现场实测暴露的稳定性、避障与交互问题完成了系统性重构与验证：

| 问题领域 | 现场原有现象 | 本次核心改动与解决方案 |
| --- | --- | --- |
| **网页心跳与锁竞争** | 浏览器主线程渲染或状态查询偶发卡顿导致 `1.5 s` 心跳超时误停机 | 新增独立 Web Worker 心跳线程（[static/heartbeat-worker.js](static/heartbeat-worker.js)，`250 ms` 周期 / `450 ms` 超时 / `30 ms` 快速重试 + `epoch` 防竞态），解耦 `control.lock` 与 ROS IPC、缓存 `Workspace.snapshot()`，实测最大心跳间隔 `0.28~0.38 s`、服务端锁等待 `< 6 µs` |
| **行走振荡与倒车冲突** | 原生 TEB 规划在窄通道内频繁振荡或输出倒车指令，导致前向行走反复中断 | 新增纯 Python 前向弧线规划器 `ForwardArcPlanner` 与精确二维欧氏净空场 `ClearanceField`（[local_planner.py](local_planner.py)），替换行走阶段 TEB action 执行；保留 `/move_base/make_plan` 预规划与 1 Hz 异步后台重规划，并保持前向单向行走（`vx ≥ 0, vy = 0`） |
| **尺寸匹配与步态提速** | 原 `0.37 m` 过宽足迹与 `0.15 m/s` 限速导致正常走廊频繁报“足迹受阻”且行走缓慢 | 按 G1 官方站立尺寸 **`1320 × 450 × 200 mm`**（外接圆半径约 `0.246 m`）将安全足迹校准为 **`0.28 m`**（硬底线 `0.20 m`、脱困退出滞回 `0.33 m`），在保持 `FSM ID = 500` 稳定步态下提速至前进 **`0.30 m/s`**、转向 **`0.50 rad/s`**（临近目标 `< 0.60 m` 与窄间隙 `< 0.45 m` 平滑降速） |
| **贴障误停与原地拉锯** | 擦边靠近障碍直接报足迹冲突停机；脱困退出后旧计时器残留引发 6 s 误停，且 `align` 与脱困互相拉锯 | 支持 `0.20 ~ 0.28 m` 区间向空旷侧自动脱困（`escape_forward` / `escape_turn`）；修复 `staged_command()` 单帧原子校验与脱困退出重置计时器；脱困后刷新路径朝向并平滑转入 `walk`；`ClearanceField` 升级为点到占用栅格方块的精确欧氏距离（消除 `5~7 cm` 人为虚胖），同时优化 `exceeds()` / `score_clearance()` 使实机 ARM 耗时压低至 `6~25 ms` |
| **三维实时避障与动态避障** | 原局部避障受静态旧图残影影响且缺少动态行人跟踪，人走过易留拖影、挡路直接报错取消任务 | `local_costmap` 移除 `static_layer`，直连 3D 点云 `/base_link_cloud`（高度窗 `[-1.08, +0.20] m`，`footprint_clearing_enabled: false`、`inf_is_valid: true`、`observation_persistence: 0.0`）；新增 [dynamic_obstacles.py](dynamic_obstacles.py) 实现全分辨率 5 cm 栅格 `0.55 s` 防拖影清理（ARM `2.45 ms`）与 2.5D 聚类速度跟踪（ARM `2.20 ms`）；`ForwardArcPlanner` 融入 `0~1.5 s` 时空轨迹预测（迎面提前侧偏、横穿减速礼让，ARM `13.65 ms`）及 `yield_wait` 动态让行暂停（最多等 6 s，障碍移开自动续行，静止堵路 1.8 s 后平滑转向绕行） |
| **起点旧静态格预规划失败** | 机器人站位附近存在静态旧图残留占用格时，实时 3D 确认空旷但全局规划直接返回空路径 | [ros_bridge.py](ros_bridge.py) 统一 `request_global_plan()`，当直接起算失败且实时 3D 确认净空时，自动在 `0.15 / 0.25 / 0.35 m` 安全邻域（逐点校验静态自由、禁行区与实时 3D 净空桥接）起算全局路径 |
| **三维可视化与精准交互** | 仅靠小箭头难以判断机身与墙体间隙，且地面平面与障碍投影未随点云底面自动对齐 | 新增 `estimate_ground_z()` 自动对齐地面平面（`Z = -1.25 m`）与障碍投影带；新增 `/api/live_obstacles.bin` GPU 实时 3D 障碍点云渲染；机器人本体升级为按 G1 实机比例绘制的 **`0.20 × 0.45 × 1.32 m` 旋转长方体**（带正面高亮、前缘朝向箭头与 `0.28 m` 虚线安全圈）；冲突标记升级为 `1.32 m` 红色 3D 竖直柱体；实时绘制动态目标轮廓与 `1.0 s` 预测速度箭头 |
| **到点精度与服务驻留** | 末端减速惯性过冲触发偏离停机；SSH 断开后用户级服务退出 | 增加内圈停走半径与最近距离触发、`0.5 s` 持续偏离确认、`6°/9°` 转向死区滞回；机器人启用 `loginctl enable-linger unitree` 与内部 `chrony` 时钟同步 |

### 关键问题解决对应图

#### 1. 消除二维幽灵残影与足迹误报受阻（修复前后实机对比）
移除 `local_costmap` 旧 `static_layer`、直连 3D `/base_link_cloud`（`[-1.08, +0.20] m`）并引入 `estimate_ground_z()` 自动对齐地面后，实机界面由满屏二维残影与黄色“足迹受阻”恢复为 7 项全绿“导航就绪”：

![修复前后实机对比：消除二维幽灵残影与足迹误报受阻](output/playwright/issue-3d-before-after.png)

#### 2. G1 实机比例 3D 长方体机身、实时三维障碍与动态目标速度矢量
按 Unitree G1 官方站立尺寸（`0.20 × 0.45 × 1.32 m`）渲染旋转长方体机身与 `0.28 m` 安全圈，叠加 GPU 实时三维障碍点云、动态目标圆柱与 `1.0 s` 预测速度箭头及绕障弧线（基于真实 v16 实机地图点云的前端回放视图）：

![新版 3D 长方体机身与动态目标速度矢量](output/playwright/issue-robot-box-dynamic-3d.png)

#### 3. 脱困拉锯修复、机载 ARM 规划提速（`372 ms → 13.65 ms`）与 Web Worker 心跳实测
基于 2026-12-20 实机只读诊断日志（`15:53` 修复前 vs `17:25` 修复后 943 帧实测）与 Jetson ARM 实测耗时统计：

![实机遥测与性能优化实测报告](output/playwright/issue-telemetry-benchmark.png)

---

## 已集成的工作流程

| 功能 | 当前实现 |
| --- | --- |
| 网页建图 | 新建独立会话、真实地图点云约 1 Hz 更新、同步接收二维栅格、保存并结束 |
| 地图管理 | 地图列表、预览、PCD/ZIP 导入、ZIP 导出、应用导航、不可变版本、历史恢复、移入回收站 |
| 点云编辑 | 矩形、圆形、多边形；按高度范围擦除或保留；自动地面基准估算与孤立飞点过滤；红色删除预览；保存新版本并更新二维占用图 |
| 点位管理 | 名称、普通/取货/放置/充电类型、真实 XY 与朝向；手动创建或记录有效实时位姿；修改、删除、前往 |
| 区域约束 | 禁行区、限速区、作业区；编辑、停用、删除；规划地图与速度网关双重执行约束 |
| 定位恢复 | 手动指定姿态；重力对齐后的自动候选搜索和原生 ICP 验证；连续 ICP 质量；可选定位丢失自动重试 |
| 三维可视化 | 完整 XYZ 高度着色、GPU 实时 3D 障碍点云、G1 `0.20×0.45×1.32 m` 3D 长方体机身、动态目标预测矢量、1.32 m 红色冲突柱体、立体/俯视/前视/侧视/二维切换 |
| 自主导航与避障 | 分阶段朝前导航（预规划 → 连续朝向原地转向 → `ForwardArcPlanner` 实时 3D 动态绕障/让行/脱困行走 → 停稳 → 末端朝向调整）；Web Worker 心跳、单页面控制权与软硬件限速保护 |

---

## 使用顺序

1. 打开网页 **http://192.168.0.108:8088/**，确认已连接 ROS（网页不会自动让机器人站立、上电或行走）。
2. 在左侧“地图工作台”新建建图，或导入/选择已有地图并可进行点云编辑、点位与区域标注。
3. 点击“应用导航”，确认地图与现场一致，系统启动定位、规划与三维实时局部避障栈（行走保持关闭）。
4. 点击“自动恢复定位”或使用“设置定位”指定机器人实际位置与朝向，核对三维长方体机身位置、朝向及 ICP 匹配质量。
5. 确保原有 `g1_control.py` 已退出并连接运动适配器；确认现场安全、手握物理急停后，手动启用“网页导航”，下发目标或前往已保存点位。

> 预览地图与已应用地图分开管理：预览其他地图或编辑生成新版本后，必须先点击“应用导航”才能下发导航目标。

---

## 地图库与版本结构

持久化数据位于 `runtime/library/`（不纳入 Git 版本控制）：

```text
runtime/library/maps/<地图ID>/manifest.json
runtime/library/maps/<地图ID>/v0001/map.pcd
runtime/library/maps/<地图ID>/v0001/grid.json
runtime/library/maps/<地图ID>/v0001/map.pgm
runtime/library/maps/<地图ID>/v0001/map.yaml
runtime/library/maps/<地图ID>/v0001/annotations.json
runtime/library/maps/<地图ID>/v0001/revision.json
runtime/library/maps/state.json
runtime/library/sessions/<会话ID>/
```

每次点云编辑或区域修改都会生成不可变新版本，支持无损恢复历史版本；ZIP 导出/导入采用扁平目录格式，限制压缩包 `50 MB`、解压内容 `150 MB`，拒绝符号链接与路径穿越。

---

## 核心模块与安全机制

| 模块 | 职责 |
| --- | --- |
| [local_planner.py](local_planner.py) | 精确二维欧氏净空场 `ClearanceField`（含 `exceeds()` / `score_clearance()` 快速通道）、前向弧线规划器 `ForwardArcPlanner`、时空动态障碍预测、贴障脱困与动态让行 `yield_wait` |
| [dynamic_obstacles.py](dynamic_obstacles.py) | 全分辨率 5 cm 3D 滚动命中表、`0.55 s` 防拖影 `prune_costmap()`、8 连通 2.5D 聚类与帧间速度跟踪 `DynamicObstacleTracker` |
| [staged_navigation.py](staged_navigation.py) | 分阶段状态机（`planning` → `align` → `settle_walk` → `walk` → `settle_final_align` → `final_align` → `done`）、内圈停走半径、最近距离触发、让行保持与阶段超时保护 |
| [turn_control.py](turn_control.py) | 10 Hz 连续朝向原地转向闭环、`0.6 s` 局部避障地图时效监控与 `0.28 m` 完整圆形足迹检查 |
| [ros_bridge.py](ros_bridge.py) | ROS 话题/TF/服务桥接、8 Hz 后台 3D 点云解码、全局起点旧静态格安全邻域容错预规划、区域约束与速度门控 |
| [safe_controller.py](safe_controller.py) | 独立 Unitree G1 SDK 运控适配器（保持 `FSM ID = 500`、`[0.30, 0.0, 0.50]` 最终硬限速、`0.4 s` 指令超时与 `1.5 s` 心跳失联锁定） |
| [control.py](control.py) / [static/heartbeat-worker.js](static/heartbeat-worker.js) | 单页面租约、Web Worker 独立心跳与后端 `1.5 s` 心跳超时自动停机 |
| [launch/navigation_overrides.yaml](launch/navigation_overrides.yaml) | `global_costmap` / `local_costmap`（3D `cloud3d` + `scan`、`observation_persistence: 0.0`、`footprint_clearing_enabled: false`、`0.28 m` 多边形足迹）与规划器限速覆盖参数 |

### 硬安全边界（始终生效）
- **单页面控制权与双层心跳**：浏览器独立 Worker 每 `250 ms` 续租；服务端超 `1.5 s` 或适配器超 `0.4 s` 未收到新鲜指令即零速停机并关闭行走。
- **局部避障新鲜度与硬底线**：`local_costmap` 超过 `0.6 s` 未刷新、物理净空跌破 `0.20 m` 硬底线、单次脱困连续 `6 s` 无进展 / 总计 `12 s` 未恢复、或动态让行持续阻挡超 `6 s` 时立即停机。
- **仅前向行走与区域约束**：网关与适配器强制 `vx ∈ [0, 0.30] m/s`、`vy = 0`、`wz ∈ [-0.50, 0.50] rad/s`，同时对路径和速度执行禁行区、作业区和限速区校验。
- **物理急停不可替代**：软件停止仅作为控制链路保护，现场测试务必保持人员看护并手握物理急停；低矮物体（约 `< 17 cm`）与透明/强反光表面仍受激光雷达物理特性限制。

---

## 仓库一体化架构（Monorepo）与持续集成

本仓库已将 **Web 导航控制台 + 底层 ROS Noetic C++ 导航工作空间 + Unitree G1 Python SDK + 一键部署脚本 + GitHub Actions CI** 完整整合到同一仓库中，方便持续开发、自动化回归与多台机器人一键部署：

```text
unitree-g1/
├── .github/workflows/ci.yml        # GitHub Actions CI（Python 单测 + 2D/3D/Worker 前端测试 + 脚本语法检查）
├── ros_ws/src/                     # 完整底层 ROS Noetic 工作空间（已含 ICP/建图网页集成改动与 MID360 配置）
│   ├── fastlio2/                   # FAST-LIO2 建图与 ICP 重定位节点
│   ├── livox_ros_driver2-master/   # Mid-360 雷达驱动
│   ├── movebase/                   # 全局规划与局部代价地图配置
│   ├── pointcloud_to_laserscan/    # 3D 点云转 2D 扫描
│   ├── ros_map_edit/               # 地图编辑工具包
│   ├── tool/                       # ROS 辅助工具包
│   └── velocity_smoother_ema/      # 速度平滑节点
├── third_party/unitree_sdk2_python/ # Unitree G1 Python SDK 源码
├── scripts/
│   ├── install_robot.sh            # 新机器人一键安装（创建 .venv-sdk、编译 ros_ws、注册服务、跑隔离自检）
│   └── deploy_robot.sh             # 开发机一键安全部署到机器人（本地测试 → 备份 → 校验地图库哈希 → 重启服务）
├── server.py / ros_bridge.py / local_planner.py / dynamic_obstacles.py / ...
├── static/                         # Web 3D 控制台前端（零外部 CDN 依赖）
├── launch/                         # 托管建图/导航 launch 与 3D 避障参数覆盖
├── tests/                          # 186+ Python 单元测试 + 前端测试 + 机载隔离 ROS 联调
└── output/playwright/              # 界面截图与实机调试 GIF
```

### 新机器人一键部署（从零拉取本仓库即可）

在已装有 Ubuntu 20.04 + ROS Noetic 的 Unitree G1 机载电脑上：

```bash
git clone https://github.com/wangzika/unitree-g1.git ~/HongTu-web
cd ~/HongTu-web
./scripts/install_robot.sh --apt
```

脚本将自动安装 `ros-noetic-octomap-server`、创建 `.venv-sdk` 并安装 `unitree_sdk2_python`、编译 `ros_ws/`、注册并启用 `hongtu-web.service`（开启 `linger` 防止断 SSH 退出）、运行全部 186 项单元测试与隔离 `ros_smoke.py`（行走默认保持关闭）。`start.sh` 与 `server.py` 会优先自动使用仓库内的 `ros_ws/devel` 和 `.venv-sdk`，同时向下兼容原有 `~/HongTu/G1Nav2D` 与 `~/HongTu/.venv-sdk` 路径。

### 开发机日常迭代部署

```bash
# 本地自动跑完单测与前端测试后，安全备份并同步到机器人（不触碰 runtime/library 地图库）
./scripts/deploy_robot.sh unitree@192.168.0.108
```

---

## 服务维护与原生集成

```bash
systemctl --user status hongtu-web --no-pager
systemctl --user restart hongtu-web
systemctl --user stop hongtu-web
cd ~/HongTu-web && ./start.sh --port 8088
```

原生 HongTu C++ 节点增量遥测与补丁说明见 [patches/README.md](patches/README.md)；历史排障归档见 [PROBLEMS_AND_SOLUTIONS.md](PROBLEMS_AND_SOLUTIONS.md)、[DEBUG_ARCHIVE_2026-12-09.md](DEBUG_ARCHIVE_2026-12-09.md) 与 [DEBUG_ARCHIVE_2026-12-15.md](DEBUG_ARCHIVE_2026-12-15.md)。

---

## 验证与测试

开发机与机载验证命令（当前已全部通过）：

```bash
# 1. Python 单元测试（186 项：规划器、动态避障、状态机、控制锁、地图库、投影等）
python3 -m unittest discover -s tests -p 'test_*.py'

# 2. 历史轨迹门控回放、数值定位冒烟与本地 HTTP 接口冒烟
python3 tools/replay_walk_gate.py
python3 tests/numeric_localization_smoke.py
python3 tests/local_http_smoke.py

# 3. 前端 2D / 3D / 管理面板 / Web Worker 心跳自动化测试
node tests/test_3d.js
node tests/test_frontend.js
node tests/test_frontend.js --3d
node tests/test_frontend.js --3d --manager
node tests/test_heartbeat_worker.js

# 4. 机载独立隔离 ROS 联调（独立核心 11329 / 网页端口 18089，不加载电机 SDK）
source /opt/ros/noetic/setup.bash
source ~/HongTu/G1Nav2D/devel/setup.bash
ROS_MASTER_URI=http://127.0.0.1:11329 ROS_IP=127.0.0.1 \
  python3 tests/ros_smoke.py --real-planner --sway --walking-sway

# 5. 现场只读诊断录制（不发布任何控制指令）
python3 tools/watch_navigation.py --seconds 1800
```
