# 原厂导航接口核实与当前方案对照

检查日期：2026-12-09。用户确认机器人型号为双足 G1 EDU+。本轮只读检查，没有启动导航、下发目标、切换步态或修改服务开关。

## 当前结论

原厂手机 App 在这台机器上已由用户实际完成导航，用户反馈转向、前进较快，没有此前网页方案的反复停走。公开状态采集结果见 [App 导航对照记录](APP_NAVIGATION_BASELINE_2026-12-09.md)。

用户进一步观察原厂也先转向、再前进、到点附近停稳。两边总体流程一致，当前最优先的问题是自实现方案前进中反复停车和重新对齐；详细机制与下次修复步骤见 [调试交接](NEXT_SESSION_HANDOFF.md)。

官方公开仓库有导航示例，但尚未确认这些示例或者资料中描述的 `slam_operate` 服务能够在本机通过开发接口调用，并获得与 App 相同的行为。当前尚未实现网页原厂导航后端。

## 与当前网页方案的区别

| 项目 | 当前 HongTu 网页方案 | 本机原厂 App 导航 |
|---|---|---|
| 导航执行 | 网页后端编排分阶段流程，原生局部规划器负责前进，独立朝向闭环负责转向，SDK 适配器下发速度 | 原厂自身执行；内部规划、速度控制与步态选择细节尚未核实 |
| 连续性 | 现场出现多次停稳和重新对齐，曾发生地图时效误报；时钟问题已修复，现场连续性仍需改善 | 用户实际测试反馈更连贯；本次查询观察到约 8 秒活动阶段，FSM mode 没有反复切换 |
| 速度 | 当前配置前进上限 0.15 m/s、转向上限 0.30 rad/s | 用户反馈更快；没有里程计记录，不能提供实际前进速度或 App 指令上限 |
| 障碍处理 | 保存地图与实时扫描进入代价地图，执行足迹碰撞、区域和时效检查 | 尚未做同场景的静态、动态、低矮障碍对照，不能认定各类避障能力优于现方案 |
| 到点 | 可设 0.15–0.50 m 到点半径；最终朝向调整曾触发位置偏离停机 | 已完成用户现场导航测试，但任务反馈格式、可设容差、最终朝向规则尚未核实 |
| 网页业务功能 | 已有 3D 点云、地图版本、编辑、命名点位、禁行区、限速区等 | App 与开放接口是否提供同等能力尚未核实；已有网页区域不会自动成为原厂约束 |
| 可修改程度 | 现有控制代码、参数和诊断记录由项目维护 | 可以使用的参数、反馈、功能范围取决于对应版本的开放接口 |

后续若接入原厂后端，可以保留网页界面与业务数据，但需要重新验证地图坐标、目标下发、到达反馈、停止和控制权互斥。不能仅因两边都有 PCD 地图就直接复用坐标，也不能默认现有禁行区、限速区已被原厂执行。

## 官方公开来源

- [unitreerobotics/unitree_slam](https://github.com/unitreerobotics/unitree_slam)：公开导航例程。检查时树 SHA 为 `1e49bfa4dca2c992a566ee7d1d8480d4102149b8`。
- [single_nav.cpp](https://github.com/unitreerobotics/unitree_slam/blob/1e49bfa4dca2c992a566ee7d1d8480d4102149b8/unitree_slam_example/single_nav.cpp)：通过 `rt/qt_command` 发布 command 9，目标为节点编号。
- [pause_nav.cpp](https://github.com/unitreerobotics/unitree_slam/blob/1e49bfa4dca2c992a566ee7d1d8480d4102149b8/unitree_slam_example/pause_nav.cpp)：同一套协议通过 command 13 暂停。
- [G1 SLAM 导航服务接口文档入口](https://support.unitree.com/home/zh/G1_developer/slam_navigation_services_interface)：本轮普通浏览器访问返回 HTTP 567，标题“请求已被拦截”，没有取得正文。未绕过网站限制。
- [官方 SDK2 Python](https://github.com/unitreerobotics/unitree_sdk2_python) 与 [SDK2 C++](https://github.com/unitreerobotics/unitree_sdk2)：检查完整公开文件树时，未发现路径名称包含 SLAM/navigation 的专用客户端；此项不能证明通用 RPC 不支持该服务。检查时树 SHA 分别为 `814556d15970dd2ecf1c9984e845ca02ab07e206`、`b7fec6020eb93d4c059a6edf19905e12a75a8d3d`。

第三方资料描述另一套 G1 `slam_operate` RPC 服务（版本 1.0.0.1），包含位姿导航、暂停、恢复等接口。这些信息暂作查找线索，尚未以可读的官方文档和本机成功响应完成交叉验证，不用于直接构造运动请求。`QtCommand` 节点协议与这套 RPC 不可混用。

## 本机只读检查结果

- 连接地址 `192.168.0.104`；内部 eth0 为 `192.168.123.164/24`。公开运动状态查询此前已通过该内部网卡成功。
- `RobotStateClient.ServiceList()` 返回 code 0，包含 `unitree_slam`、`lidar_driver`，二者 status 原始值均为 1。本报告不擅自把此数值解释成运行或停止。
- `Client("slam_operate", False).GetServerApiVersion()` 在 eth0、域 0、2 秒超时设置下返回 `(3104, None)`。安装 SDK 的 `rpc/internal.py` 将 3104 定义为客户端 API 超时；不是“明确不支持”的服务答复。
- 本地 SDK 为 `unitree-sdk2py-hongtu`，包版本 `0.0.0`，安装目录没有 Git 元数据或专用 SLAM 客户端。这个包版本不能当作机器人固件版本。
- `/unitree/module/graph_pid_ws` 有原厂导航工作区及 `QT_Server` 安装包，其 package.xml 版本也是占位值 `0.0.0`。现存默认配置写的是 `rslidar32`；未启动、修改或将其视作本次 App 使用的准确配置。
- 当前网页控制关闭，自己的运动适配器没有运行，活动地图保持 v11。

## 接入前仍需确认

1. App 版本号、机器人系统/固件版本号，以及匹配 G1 EDU+ 当前版本的官方接口说明或示例包。
2. 开放接口与 App 导航是否使用相同能力；导航服务的启用条件、接口版本和服务地址。
3. 可读取的定位坐标系、地图关联方式、目标参数、任务身份、到达/失败反馈、暂停与取消语义。
4. 原厂是否接收禁行区、限速区及到点容差；不支持的能力必须在网页明确反映，不能静默忽略。

以上核实完成后，先做定位与状态读取，再验证停止和单点导航，最后接网页任务流程。此文档记录调查结果，不表示原厂后端已接通。
