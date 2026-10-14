# 阶段 0：ENU 输入契约与运行可观测性

更新：2026-10-15。状态：限定范围的验收完成，见 [验收记录](phase_00_acceptance.md)。

关联：[算法规范](../fixed_depth_2d_algorithm_design.md)、[总路线](../fixed_depth_2d_implementation_plan.md)、[可观测性设计](../fixed_depth_2d_observability_design.md)、[实测接口](phase_00_runtime_facts.md)。

## 1. 本次范围调整

经用户同意，将原方案混入阶段 0 的运动能力标定移交后续阶段。阶段 0 验收 ENU 输入契约、任务输入、坐标与时间检查、只读监视、记录与确定性重算；不生成控制命令。

- 语义证据转换和自由空间标定属于阶段 1。
- 制动能力、总响应延迟和安全边界属于阶段 2；实际运动实验须依赖执行适配。
- 指定工作深度保持、轨迹执行和运动实验属于阶段 5；定深接口与责任在本阶段明确。
- 当前只支持 ENU；NED 配置明确拒绝，不宣称已经通过 NED 测试。
- 原始声呐插件存在方向数组累积问题。本阶段是有资源上限的短时验证工具，不作为无限时长运行或实时规划的验收。

上述调整不改变算法规范，不把未标定参数变成默认安全能力。所有报告固定 `motion_allowed=false`，动作 `NONE`。

## 2. 冻结的输入接口

| 来源 | ROS 类型/话题 | 处理 |
|---|---|---|
| odometry | `nav_msgs/Odometry`，默认 `/rexrov2/pose_gt` | 接受 `world` / `rexrov2/base_link`；保留世界速度并生成机体速度、水平前向和横向速度 |
| 原始声呐 | `marine_acoustic_msgs/ProjectedSonarImage`，默认 `/rexrov2/blueview_p900/sonar_image_raw` | 校验 uint8 编码、维度、波束方向、距离序列；保留全部强度，无自由证据推断 |
| 目标 | 本包 `Phase0Goal`，节点私有 `~goal` | 显式 goal_id、world 平面目标、位置容差、到达半径、可选朝向与容差 |
| 取消 | `std_msgs/String`，`~cancel` | data 必须匹配活动 goal_id；空值不作为取消全部任务 |
| TF | tf2 缓冲 | 在声呐采集时刻查询 `world -> blueview_p900_link`，失败明确拒绝 |
| ROS 时钟 | `/clock` | 决策年龄用 ROS 时间；暂停探测和诊断调度用 monotonic wall time |
| 命令发布关系 | ROS master 节点图 | 只检查 cmd_vel 发布者；多发布者报告冲突，不把订阅 PID 当作竞争发布者 |

声呐坐标和强度排列使用专用配置 `nps-ray-range-major-uint8-v1`。来源是已审计的当前工作区 NPS ray 插件，不适用于任意 `ProjectedSonarImage` 驱动。详细证据见运行事实文档。

TF 别名映射有明确源码依据；不会发布假 optical TF，也不使用最新变换替代采集时刻变换。base 到 sonar 包含可动俯仰关节，不能整体缓存为固定外参。

## 3. 配置与参数身份

唯一运行配置是 `config/fixed_depth_2d_phase0.yaml`，launch 将其装入 `~config`；直接执行脚本也可通过 `--config` 读取同一文件。`validate_config` 补全默认值、校验未知键/有限值/正数/整数上限/模式，并规范化数值类型。

参数身份由规范化配置计算；frame、输入源、时间门槛和适配 profile 变化均改变身份。运行中不热更新参数，修改后重启监视器，从空历史开始。输出目录和录制时长为运行选项，不属于算法身份。

物理能力明确记为 `UNMEASURED`；不加载无法由 rosparam 表示的 YAML null，也不填入假制动值。该配置不能用于自主运动。

初始诊断门槛：odometry 0.2 秒、声呐 0.3 秒、跨源时间差 0.2 秒。它们用于暴露真实延迟，不是通过标定的运动安全参数。任何未来采集时间均不被提前消费。

资源边界：输入队列 128 项、写盘队列 32 项、单帧不超过 512 束/4096 距离单元/512 组方向。默认运行 60 wall 秒；超过方向上限报告 `SONAR_ACCUMULATION_LIMIT`，不盲目截断。

## 4. 状态和目标生命周期

核心 `Monitor.step` 消费归一化输入、决策 ROS 时间、时钟停滞状态和系统事件。每次报告是与内部状态隔离的快照。

- 按源保留最后接受时间；重复帧、乱序帧、未来帧、过期帧和适配失败帧不覆盖有效输入。
- 缺失与过期分别报告；新有效输入到达后自然恢复。
- 时钟停滞仍持续发布诊断；时钟回退建立新 epoch、清空输入历史及目标。
- map_id 包含坐标、空间身份及 epoch；context_id 绑定参数、map_id、目标身份及目标生命周期代次。
- 同一 goal_id 的相同内容重复发布不重启任务；重新发送时间不使目标过期或替换。
- 同一 goal_id 更改位置/容差/朝向被拒绝。新 goal_id 替换任务。
- 已取消或被替换的 goal_id 不因迟到重发而复活；重新执行任务须使用新 ID。
- 非法新目标保留当前合法目标，并记录拒绝原因；匹配 ID 才可取消。
- 输入有效与任务已配置分别表示为 `input_ready` 和 `ready_for_snapshot`；二者都不代表运动授权。

目标传入的是原始任务契约，监视器不宣布任务成功，也不实现阶段 6 的稳定计时。

## 5. 控制与定深责任

本阶段没有 `cmd_vel`、关节或推进器 Publisher；保留已有 PID 和仿真状态。所有权诊断来自节点图，只是观测，不是控制互斥锁。

现有 PID 的 local planner 在首次建立 station-keeping 参考时复制当时实测位姿，未将出生 z 参数作为独立工作深度指令。实测参考约 -72.323 m、垂向误差约 -0.0026 m，支持“保持启动后捕获的深度”的解释。未记录整个启动过程，不把初始上浮全部归因于某一个因素。

后续执行层负责显式保存工作深度参考，产生并验证垂向保持动作；底层 PID/推进器链负责跟踪。不能把零垂向速度等同于对原工作深度的闭环保持，也不能把稳定在某一高度当作定深能力标定。

## 6. 队列、记录和报告

订阅回调只将消息放入有界内存队列，不做写盘或 TF 等待。队列满时拒绝新项并计数，下一决策记录 `QUEUE_OVERFLOW`；不会静默覆盖。

主线程做输入转换和指定时刻 TF 查询，完成转换后读取决策时间，使转换耗时计入输入年龄。写盘在线程中完成，队列饱和、打开失败、写入失败和退出超时均对外可见。写盘失败不创建运动命令，也不阻止诊断继续发布。

在线输出：

- `~diagnostics`：`diagnostic_msgs/DiagnosticArray`，身份、输入状态、就绪状态及写盘错误。
- `~report`：`std_msgs/String` 中的版本化 JSON，完整决策摘要、来源状态、任务、事件、原因码和固定禁动状态。

离线 v3 JSONL 包含配置头、实际决策时间、按消费顺序排列的归一化输入、实际 TF 结果、系统事件、报告和完整性 footer。声呐强度使用无损 base64 uint8 保存，避免大整型数组开销。

v3 不默认录制原始 rosbag；之前 v1/v2 的 bag 仍是历史产物。回放入口严格定位为“归一化输入 + 当次 TF 结果的确定性重算”，不声称能从任意原始 bag 恢复 TF 或插件输出。需要重做原始适配实验时另外录制原始话题、TF 和 clock。

footer 缺失、记录数不符、记录队列丢失或报告不一致都不能算完整回放通过。非有限异常输入用显式标记序列化，避免非标准 JSON；重算时恢复以重复原拒绝结论。

## 7. 实现与运行

- `src/uoa_core/config.py`：配置校验。
- `adapters.py`：与 ROS 导入无关的消息字段/速度转换。
- `runtime.py`：v3 状态和报告；`legacy_runtime.py` 仅用于历史 v1/v2 回放和既有解码规则。
- `recording.py`：队列、无损异常值编码、异步有界写盘。
- `scripts/phase0_input_monitor.py`：ROS 订阅、TF、诊断和记录。
- `scripts/phase0_replay.py`：有 schema 的重算与完整性检查。
- `msg/Phase0Goal.msg`：完整监视目标接口。

新增了自定义消息，正常工作区使用前需要重新构建。可在仿真运行时编译，不需要重启 Gazebo：

```bash
cd ~/uuv
source /opt/ros/noetic/setup.bash
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3
source ~/uuv/devel/setup.bash
roslaunch underwater_obstacle_avoidance algorithm_phase0.launch duration:=20
```

输出目录由节点退出时打印，回放：

```bash
rosrun underwater_obstacle_avoidance phase0_replay.py /tmp/uoa_phase0/run-实际编号/decisions.jsonl
```

## 8. 验收和后续交付

阶段 0 出口：配置可加载且拒绝非法模式；实际 ENU 输入可解释；专用声呐格式经过实测；目标生命周期包含朝向、替换和取消；异常拒绝与恢复可测试；记录完整性和确定性重算通过；运行中没有控制输出。

不要求每个实际输入都有效。错误数据和过期数据必须被拒绝，这属于通过验收的行为，不能通过放宽门槛换取“全绿”。

阶段 1 接收原始量程/波束/强度、对应位姿和来源时间，负责真正的语义证据转换。持续运行前须修复并固定上游方向数组累积问题；当前资源限制是保护性拒绝，不是上游修复。
