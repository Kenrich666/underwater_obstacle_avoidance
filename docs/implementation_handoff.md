# 定深二维避障算法：新对话交接

当前分支 `261222-research` 从 ea40e4e 开始。新实验与依赖修正见[证据地图回放与规划对照](phases/phase_06_experiments.md)。以下为先前阶段记录。

研究分支 `261215-research` 从 434a3e1 建立。当前进展以[在线导航与实验记录](phases/phase_05_navigation.md)为准。研究版和基线共用 ROS 与定深执行，默认启用自主时使用研究版。NPS 依赖仍需应用包内补丁。

以下为 2026-11-26 起的历史交接。本文是继续工作的入口，后续直接更新本文件，不另建多个交接版本。

## 1. 当前目标与进度

在 ROS Noetic / Gazebo Classic 项目中，逐步实现 `fixed_depth_2d_algorithm_design.md` 的算法，同时建立可定位问题、可确定性回放的完整可观测性。机器人是 RexROV2，前视声呐是 BlueView P900。

- 工作区：`/home/kenrich/uuv`。
- 本包：`/home/kenrich/uuv/src/underwater_obstacle_avoidance`。
- 交接前最新提交：`7ccf0f5`（增加文件维护约定）；阶段 0 验收提交为 `3055bec`。写本文前工作树干净。
- **阶段 0 已于 2026-10-15 按 ENU / 短时只读范围验收。阶段 1 已有离线建图和合成性能基线，实测标定与集成验收待开展。**
- 已实现单帧转换、参考递推与 v3 离线入口。复现命令、支持的证据范围和剩余工作见[阶段 1 方案第 8 节](phases/phase_01_semantic_mapping.md)。不要直接跳到路径规划或运动控制。
- 本次交接仅核对文档、代码和纯 Python 测试，没有重新运行 Gazebo 验收；不能假定此前的 ROS master、仿真或临时构建仍在运行/存在。

## 2. 阅读顺序与文档职责

1. [算法规范](fixed_depth_2d_algorithm_design.md)：输入语义、公式、安全条件和状态转换的依据；必须实际阅读相关章节，本文不替代规范。
2. [实施总规划](fixed_depth_2d_implementation_plan.md)：阶段 0–7 的依赖、交付和出口。
3. [可观测性设计](fixed_depth_2d_observability_design.md)：跨阶段诊断与证据链；其中很多内容是未来目标，不代表已实现。
4. [阶段 0 详细方案](phases/phase_00_input_contract.md)：当前 v3 接口、时间/坐标契约、配置与运行方式。
5. [阶段 0 验收记录](phases/phase_00_acceptance.md)：已通过的验证、实测数据和未完成事项。
6. [阶段 0 历史运行事实](phases/phase_00_runtime_facts.md)：插件审计和 v1/v2 历史记录，当前接口以 v3 方案为准。

总规划开头仍有“实施前基线”、`src/` 没有算法、自定义消息尚不存在等历史描述，应按历史背景理解，不能据此覆盖现有阶段 0 实现。总规划阶段 4 表格也有“仿真开关允许前进”的旧措辞；执行桥接和安全验收完成前，不据此开启运动。更新相关阶段方案时应同步消除这些歧义。

## 3. 已确认的工作方式

- 分阶段推进：一份总规划、一份横向可观测性设计；每阶段开始前写详细方案，结束时补充验收与偏差，不提前把所有阶段的细节写死。
- 核心逻辑与 ROS 适配分离，先做纯算法/合成数据和回放，再接 Gazebo。
- 用户希望尽量自主完成工作；确实需要用户启动仿真时，给出具体命令。之前采用“先完成不依赖 Gazebo 的工作，再由用户启动仿真”的方式。
- 既有验收都是只读，没有发速度、推进器或关节命令，没有修改 PID。不要把此前授权延伸为任意运动实验或重启用户仿真。
- 控制项目膨胀：保留运行依赖、回归测试和验收依据，删除无调用的旧实现；调试结论归入现有文档。bag、JSONL、构建产物留在源码仓库外。

## 4. 目前实现了什么

| 路径 | 职责 |
|---|---|
| `src/uoa_core/contracts.py`、`validation.py`、`identity.py` | 数据契约、校验及稳定身份 |
| `src/uoa_core/snapshot.py`、`report.py` | 基础快照和序列化辅助，有契约测试；不是当前在线 v3 记录入口 |
| `src/uoa_core/config.py` | 统一配置、拒绝未知/非法参数和不支持的模式 |
| `src/uoa_core/adapters.py` | 无 ROS 导入的消息转换、速度旋转和声呐字段适配 |
| `src/uoa_core/runtime.py` | v3 Monitor 状态、输入健康、目标生命周期、上下文及报告 |
| `src/uoa_core/recording.py` | 有界输入/写盘队列、异常值编码、异步 JSONL 与完整性 footer |
| `src/uoa_core/legacy_runtime.py` | v1/v2 回放，同时仍提供当前声呐解码依赖，不能直接删除 |
| `scripts/phase0_input_monitor.py` | ROS 订阅、采集时刻 TF、诊断和记录，无控制 Publisher |
| `scripts/phase0_replay.py` | 实际回放入口，重新计算报告；v3 检查记录完整性 |
| `msg/Phase0Goal.msg` | 显式目标 ID、平面位置、成功/到达容差及可选终点朝向 |
| `config/fixed_depth_2d_phase0.yaml`、`launch/algorithm_phase0.launch` | 当前唯一监视配置及启动入口 |
| `test/test_phase0_*.py` | 三组测试：基础契约、运行逻辑、异常及验收 |

`src/uoa_core/replay.py` 是已删除的无调用比较辅助文件，不要把它与 `scripts/phase0_replay.py` 混淆。当前有基础类型与在线字典报告两种表示；阶段 1 应明确复用和转换边界，避免再增加一套同义接口。

当前在线 schema 为 `uoa.phase0.monitor.v3`。报告固定 `motion_allowed=false`、动作 `NONE`、物理能力 `UNMEASURED`。`input_ready` 和 `ready_for_snapshot` 都不等于运动许可。

## 5. 不可遗忘的接口事实

- ENU 地图 frame 是 `world`，base 是 `rexrov2/base_link`。当前拒绝 NED，不能外推 ENU 验收结论。
- `/rexrov2/pose_gt` 为 `nav_msgs/Odometry`。当前 PoseGT 插件把 **world 速度**直接写入 twist；适配器显式旋转到机体坐标，不能根据 child_frame_id 就假定已经是 body 速度。
- `/rexrov2/blueview_p900/sonar_image_raw` 为 `marine_acoustic_msgs/ProjectedSonarImage`。历史实测 512 波束 × 399 距离单元，uint8 强度。
- 当前 NPS ray 插件实际是 **range-major** 排列，与消息注释不符；方向是 sensor XYZ 下 `(cos azimuth, sin azimuth, 0)`。
- 声呐 header 声称 `blueview_p900_forward_sonar_optical_link`，但 TF 中不存在。经过源码审计的专用 profile `nps-ray-range-major-uint8-v1` 显式映射到 `blueview_p900_link`；没有伪造静态 TF。
- base 到 sonar 包含可动俯仰关节。按声呐采集时刻查询 TF，失败明确拒绝，不能用最新 TF 或把整个外参视为常量。
- 上游 `beam_directions` 每帧追加而未清空。当前只接受完整且相同的重复方向组，最多 512 组，超限拒绝。**上游问题尚未修复，长时间运行前必须处理，不能靠静默截断掩盖。**源码在相邻包 `../nps_uw_multibeam_sonar/src/gazebo_multibeam_sonar_ray_based.cpp`。
- 目标输入是私有 `~goal`（`Phase0Goal`），取消是 `~cancel`（`std_msgs/String`，匹配目标 ID）。不是早期 PoseStamped/Empty 接口。同 ID 同内容重发不重置；更改内容或复活已退役 ID 被拒绝。
- 当前诊断阈值：odom 年龄 0.2 s、声呐年龄 0.3 s、跨源差 0.2 s。没有完成运动参数标定，不得为了通过测试直接放宽。
- 在线输出为 `~diagnostics` 和 JSON `~report`。v3 JSONL 保存归一化输入、精确 base64 uint8 强度、TF 结果、消费顺序、决策时间和完整性 footer；默认不录 raw bag，也不能重建任意历史 bag。
- 节点图中 PID 是 `/rexrov2/cmd_vel` 的消费者；发布者诊断不是控制所有权锁。

## 6. 上浮与定深结论

用户曾观察启动后从出生深度 -76 m 上浮再停止。审计发现现有 local planner 首次建立 station-keeping 参考时复制当前实测位姿，出生 z 不自动成为独立工作深度目标。

2026-10-15 实测参考 z 约 -72.323 m，随后垂向误差约 -0.0026 m；两者并非同一时刻消息。支持“保持启动后捕获的参考深度”的解释，不说明控制器一直跟踪 -76 m 且存在约 3.7 m 静差。启动全过程未记录，不能唯一归因初始上浮。没有修改 PID；阶段 5 必须明确工作深度参考并验证保持误差，不能把零垂向速度当作定深闭环。

## 7. 已验证结果与证据可用性

- 2026-11-26 交接时重跑：22 项纯 Python 测试通过。
- 2026-10-15 历史验收：catkin 消息生成与构建通过；18 wall 秒 ROS 集成产生 145 份报告，目标激活/重复/替换/取消通过，145 次报告离线重算一致，无运动输出。
- 其中 57 次 input_ready；其他报告保留缺失、过期、跨源差等原因。声呐平均采集间隔约 0.209 仿真秒，决策时年龄约 0.136–0.450 秒。验收通过不要求全部输入有效，也不证明实时运动能力。
- 当时临时构建在 `/tmp/uoa_phase0/build`、`/tmp/uoa_phase0/devel`，验收记录为 `/tmp/uoa_phase0/run-1791993976568339483/decisions.jsonl`；旧版另有 80 次、25 次回放通过的记录。
- **本次交接检查未找到 `/tmp/uoa_phase0/run-*` 目录。**历史指标保存在验收文档中，不能假称当前仍能重放那些原始文件。需要新实验时重新采集。
- ROS 集成驱动脚本此前仅在 `/tmp`，没有作为持久测试提交；22 项仓库测试不等同于包含完整 ROS 集成驱动。后续需重复集成时，应将可维护的驱动纳入测试目录。

## 8. 常用命令

不启动 ROS 的回归测试（本包目录）：

```bash
cd /home/kenrich/uuv/src/underwater_obstacle_avoidance
PYTHONPATH=src python3 -m unittest discover -s test -v
```

如需生成消息或更新主工作区构建：

```bash
cd /home/kenrich/uuv
source /opt/ros/noetic/setup.bash
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3
source devel/setup.bash
```

需要仿真且尚未启动时，在独立终端执行并保持运行；已有实例时不要重复启动：

```bash
source /home/kenrich/uuv/devel/setup.bash
roslaunch underwater_obstacle_avoidance sim_environment.launch sonar_profile:=fast use_ned_frame:=false
```

另一个已 source 的终端执行只读监视和回放：

```bash
roslaunch underwater_obstacle_avoidance algorithm_phase0.launch duration:=20
# 将下方目录替换为本次节点退出时打印的真实目录
rosrun underwater_obstacle_avoidance phase0_replay.py /tmp/uoa_phase0/run-实际编号/decisions.jsonl
```

默认监视时长为 60 wall 秒，不应直接以无限时长验证尚有方向累积问题的插件。

## 9. 下一阶段的明确起点

[阶段 1 详细方案](phases/phase_01_semantic_mapping.md)已覆盖以下要求。实现与验收时应逐项核对。

1. 从阶段 0 的量程、方向、强度和采集位姿生成命中、可靠自由穿越、真实观测及无效射线证据的边界；哪些需要 Gazebo 标定，哪些可用合成输入验证。
2. 有效量程、视场/垂直覆盖、回波阈值、遮挡与初始安全区域；未观测不能默认自由，uint8 强度不能未经标定直接视为占用概率。
3. 网格坐标、分辨率、地图身份和有效区域；按规范定义 S/P/F/O/C、双时间尺度、独立命中、持久确认与释放、自由反证及派生量。
4. 时间老化、重复/迟到帧、时钟回退、参数或地图上下文变化时的状态处理。
5. 可解释的单元/射线证据、原因码、可视化和可确定性重算接口；不只是画出一张地图。
6. 合成序列、真实声呐标定、回放一致性及阶段出口，明确 Gazebo 前即可完成的部分。
7. 上游方向累积问题的处理计划及依赖版本记录；在修复前只能做有界短时实验。

阶段 1 不发布运动命令。阶段 2/5 继续承担制动能力、总延迟、运动安全边界、控制桥接和定深实验。不要把阶段 0 的限定范围验收解释为整个避障系统已安全可用。

2026-11-26 阶段出口复核：阶段 1 按总规划规定的合成数据建图出口通过。下一阶段为阶段 2 共享安全与紧急制动的离线验证。验收范围和实测能力边界见[阶段 1 方案第 9 节](phases/phase_01_semantic_mapping.md)。

阶段 2 的[直线停车离线验收](phases/phase_02_shared_safety.md)已通过。下一项为阶段 3 的合成地图分支引导，当前可依赖的安全检查限于固定方向与给定运动参数的直线首段及停车后缀。

阶段 3 已实现离线结构候选及逐决策回放。双通路实验暴露的同侧样本挤占名额问题和阶段 2 格角误制动已修正。详见[阶段 3 方案与证据](phases/phase_03_guidance.md)。全局按实施总规划的“发现设计偏差即修正”约束推进。

2026-11-27 已接入[阶段 4 离线通道、转弯轨迹与制动后缀](phases/phase_04_channel_trajectory.md)。固定合成地图滚动实验可绕过单障碍并在目标容差内停车；未知边界可截断通道。当前离线结论依赖显式运动参数和已知在途控制。在线观测、自主执行与实际停车包络仍待集成。
