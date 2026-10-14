# 阶段 0 运行事实与验证记录

本文主体保留早期 v1/v2 的历史采样事实，不能作为当前接口说明。当前 v3 接口见 [详细方案](phase_00_input_contract.md)，2026-10-15 的验收及深度参考调查见 [验收记录](phase_00_acceptance.md)。

历史采样日期：2026-10-14。范围：用户启动的 ENU / fast 仿真；本次没有发布速度、关节或推进器命令，没有重启仿真。

## 实测接口

| 接口 | 结果 |
|---|---|
| `/rexrov2/pose_gt` | `nav_msgs/Odometry`；`world` → `rexrov2/base_link` |
| `/rexrov2/blueview_p900/sonar_image_raw` | `marine_acoustic_msgs/ProjectedSonarImage`；Gazebo 发布 |
| `/rexrov2/cmd_vel` | `geometry_msgs/Twist`；采样时无发布者，订阅者为 `/rexrov2/rov_pid_controller` |
| 声呐强度矩阵 | uint8；512 波束 × 399 距离单元；204288 字节 |
| 声呐 header frame | `blueview_p900_forward_sonar_optical_link`，TF 树中不存在 |
| 实际传感器 link | `blueview_p900_link`，父节点 `rexrov2/sonar_link` |
| 声呐安装关节 | 可动俯仰关节；不能把整个 base → sonar 关系当作固定外参 |

## 已审计的插件适配规则

来源为工作区的 `nps_uw_multibeam_sonar/src/gazebo_multibeam_sonar_ray_based.cpp` 和 `uuv_sensor_ros_plugins/src/PoseGTROSPlugin.cc`，不是对任意 ROS 驱动的通用假设。

1. 声呐时间戳来自 `parentSensor->LastMeasurementTime()`，并非适配器收到消息时刻。
2. 原始插件按距离循环、再按波束循环填入 uint8 数组，因此按距离优先解释；与消息定义的波束优先注释不一致。
3. 波束方向是 `(cos(azimuth), sin(azimuth), 0)`，对应 sensor XYZ。header 的 optical 命名不代表这些向量已经转换到标准 optical 约定。
4. 插件没有在每帧前清空 `beam_directions`，实测长度依次为 512、1024、1536 等。适配器只接受完整且逐块相同的重复方向组，保留第一组和重复块数量；不接受任意截断。
5. `PoseGTROSPlugin` 读取 world 线速度和角速度后直接写入 ENU odometry twist，未按 `child_frame_id` 转成机体速度。监视记录明确命名为 `world_linear/world_angular`；后续二维适配必须使用姿态转换。
6. 当前监视器用显式配置 `nps-ray-range-major-uint8-v1` 和上述源码证据，将声明 frame 映射到实际 `blueview_p900_link`，在消息采集时刻查询 `world` 到该 link 的 TF。没有发布伪造的静态 TF。

没有把 uint8 回波阈值视为已经标定的命中/自由证据，也没有把点云当作声呐强度的替代真值。

## 实际运行和回放

采集目录：`/tmp/uoa_phase0/run-1791992736453211560/`。这是本机临时运行产物，不加入 Git，也不保证长期保存。

- `inputs.bag`：原始 odometry 和声呐消息，保留接收时刻。
- `decisions.jsonl`：完整归一化输入、采集时刻 TF 查询结果、接受/拒绝事件、实际决策时间及报告。
- `ros_graph.json`：采集结束时节点图。
- wall time 20 秒，400 条 odometry、80 帧声呐。
- 79 帧声呐获得采集时刻 TF；首帧因 TF 缓冲刚启动而缺少历史，被显式拒绝。
- 80 次监视决策；8 次满足输入年龄及跨源差限制。
- 39 次含 `SONAR_STALE`，30 次含 `CROSS_SOURCE_SKEW`，3 次含 `SONAR_MISSING`。
- 所有决策均 `motion_allowed=false`，动作 `NONE`；节点没有控制话题 Publisher。
- 离线按记录的决策时刻及输入顺序重新计算：80 次报告全部一致。

这些次数只对应此次采样，不是长期性能指标。写入大矩阵、方向数组随帧累积和插件计算都会影响运行耗时；不能据此直接确定最终的 `T_s`、最坏响应延迟或执行频率。

## 历史 v1/v2 使用方法

运行已有仿真后，在加载工作区的终端中执行：

```bash
roslaunch underwater_obstacle_avoidance algorithm_phase0.launch duration:=20
```

节点只发布 `~diagnostics`，默认录制到 `/tmp/uoa_phase0/run-*/`。回放使用输出目录中的 JSONL：

```bash
rosrun underwater_obstacle_avoidance phase0_replay.py /tmp/uoa_phase0/run-实际编号/decisions.jsonl
```

JSONL 已包含用于本次重算的 TF 结果。仅 `inputs.bag` 不包含完整 TF/clock，因此不能宣称单独该 bag 就能重建全部坐标关系。暂不支持任意历史 bag 的自动归一化。

## 当时尚未完成的阶段出口（v3 状态见验收记录）

当前交付是运行接口监视和可重算证据链，不是完整阶段 0 验收：

- ENU 已验证；NED 未验证，监视器遇到不支持的坐标直接拒绝。
- 已接入监视用 `~goal` (`geometry_msgs/PoseStamped`) 与 `~cancel` (`std_msgs/Empty`)；位置目标身份由内容和时间戳生成，相同消息重发不替换目标。默认容差是监视用参数，尚未标定；暂不支持终点朝向。目标生命周期通过纯核心测试，尚未向运行中仿真发送目标。未收到目标时报告 `GOAL_NOT_CONFIGURED`。
- 尚未标定回波到命中/自由/观测证据的转换、有效量程、垂直覆盖和初始安全区域。
- 当前实测 z 约 -72.36 m，出生配置为 -76 m；只证明不能假定已经定深，不推断全部漂移原因。
- 制动能力、控制延迟、定深及横向漂移边界尚未做运动实验，不能提供安全证明。
- 当前控制节点是 cmd_vel 消费者，不是与算法竞争的命令发布者；节点图只能诊断发布关系，不能充当控制所有权锁。
- 上游方向数组仍继续增长；当前适配能辨认重复块，但不能消除上游发布成本。后续应独立修复依赖版本并重启验证。

以上事项不通过放宽输入年龄、伪造 TF、补自由区域或默认物理能力来隐藏。

## 历史 v2 复核

增加监视目标接口及修正身份数值编码后，另一次 8 秒只读采集写入 `/tmp/uoa_phase0/run-1791992983538213658/`。报告 schema 升级为 v2；回放工具显式兼容 v1 的旧身份编码。不得把跨 schema 的身份差异默默当作相同。

## 当前 v3 的变化

当前目标接口为 `underwater_obstacle_avoidance/Phase0Goal`，包含显式 ID 和可选终点朝向；取消接口为 `std_msgs/String`，必须匹配目标 ID。已完成真实 ROS 目标激活、重复、替换和取消验证。节点发布 `~diagnostics` 和 `~report`，默认运行 60 wall 秒。

v3 默认记录带精确 uint8 强度（base64）、归一化状态、采集时刻 TF、决策输入顺序和完整性 footer 的 JSONL，不默认录制原始 bag。145 次报告完整重算通过。world 速度已显式转换到机体坐标。当前 PID 深度参考约 -72.323 m、实测垂向误差约 2.6 mm；启动全过程未录制，因而不对全部上浮原因作唯一归因。
