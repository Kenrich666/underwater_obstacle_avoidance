# 定深二维分层避障 · Gazebo 在线原型

2026-12-15，ROS Noetic、Gazebo Classic、ENU、fast 声呐、默认静态场景。在当前工作区已应用 [NPS 插件补丁](../../patches/nps-ray-directions.patch) 并重新构建。新工作区的补丁步骤见 [README](../../README.md)。

```bash
source ~/uuv/devel/setup.bash
roslaunch underwater_obstacle_avoidance obstacle_avoidance.launch autonomous:=true gui:=false
```

可省略 gui 参数显示 Gazebo。保持同一 ROS master 上只有一个仿真和一个速度指令源。仅在 ENU 且开启基础控制器时启用组合入口的自主控制。若单独运行 algorithm.launch，需自行确保已有 ENU 环境。本原型限定在仿真中使用。

## 研究版 · 261215-research

组合启动与单独算法入口均支持 `planner:=hierarchical`（本分支默认）及 `planner:=baseline`。下文的历史基线命令须显式选择 baseline。两者共用 PID、ENU 定位、声呐时刻 TF、深度控制、终点稳定判定和报告。研究版没有调用基线的 A* 或跟踪器，规划失败时保持或扫描。规划节点只读自身位姿、声呐、TF 及任务接口。世界模型仅供事后评估。

### 从[原设计](../fixed_depth_2d_algorithm_design.md)到在线实现

1. **§5 双时间尺度地图**。[Survey](../../src/uoa_core/research_map.py) 采用 161 × 161、步长 0.25 m 的 ENU 滚动窗口。窗口平移时保留重叠格、观测时刻、反证计数和命中历史，新边界未知，窗口外历史丢弃。直接复用 EvidenceMap 的 S/P/F/O/C 递推、跨视点确认和自由反证释放。仿真版将 F/O 指数衰减时间常数设为 180 s，允许机器人转向后保留近期通过的区域。离线默认仍为 120 个采集间隔。
2. **观测假设**。首次建图把以取整后的初始位置为中心、半径 2.35 m 内的格心赋予 F=O=1，作为可旋转和近场盲区先验。每束提取 0.35 m 以外首个强度至少 35 的回波。局部 13 束的最近回波之前保留 0.15 m 余量，角度限于 ±0.76 rad，距离 0.4–8.5 m。有效图像内没有过阈回波的束也产生有限自由证据。该取舍依赖静态、穿过扫描面的障碍和当前 NPS 模型。全零故障图像、漏检、垂直盲区都可能导致误判。它放宽了原规范对可靠自由穿越的要求。
3. **§6 入口分支**。[在线规划器](../../src/uoa_core/branch_planner.py) 在半宽 13 m 的局部八邻接图中以持久结构 P≥0.7 和近期风险 R≥0.55 限制通行，代价包含未知程度与净空。通过起点及目标集合反向两棵 Dijkstra 距离树共享子路径，目标超出窗口时利用边界和剩余目标距离。对朝向目标的直线上最多三个受阻段作垂直截线，提取可达区间，强制经过各区间代价最低的代表点，去环去重后至多保留四条分支。局部目标只用目标中心，尚未实现全部容差样本。
4. **§7 圆盘链**。前缀最长 6 m，圆心间距不超过 0.10 m，最小半径 0.055 m。用最近风险格或未知格的中心距减去格半对角线及 1.52 m 机体半径，取不超过 1.5 m 的余量再乘 0.95。要求 F/O 经额外 3 秒老化后仍满足 0.5/0.25 门槛，首个不合格圆盘处截断。观测不足可以保留上层路径，限制下层运动。
5. **§8 滚动选择**。三档前向速度与最多八档角速度组合，按当前实测速度和偏航角速度预测 1.2 s。每隔 0.3 s 取一个制动触发时刻，共五个，延迟 0.3 s 后按 0.85 m/s² 和 1.6 rad/s² 制动。以 0.1 s 步长检查位置与最近圆盘的包含余量，按航向、横向偏差、速度、转向变化、通道长度和几何切换代价联合选择。新帧或约 0.17 s 后重算。离线连续制动证明未移植到在线批量采样，横漂、响应延迟和采样间隙仍会引入误差。
6. **§9 扫描仲裁**。在 4 m 前缀周围寻找欠观测格，按声呐前置距离、候选转角、预期覆盖及转动代价选取偏航方向。主通道因未知缩至 1.1 m 内且无较长可行行驶选项时，优先减速和补扫，避免立即大角度折返。根据实际未知格变化、对准后的采集时间或超时退出。原地尝试有上限，无法证明当前包络时进入 FOOTPRINT。未实现完整遮挡收益推演、长期分支处罚和通用脱困。基本到达逻辑沿用基线。
7. **可观测性**。/navigator/report 的 decision 包含采集数量、持久障碍和自由格数、各分支入口与截断原因、通过的轨迹数量、入选序号、扫描预期覆盖与观测变化。selected 是当次候选下标。/navigator/path 发布选中引导路径，/navigator/obstacles 发布滚动窗口内的 S/P 命中坐标。控制层暂停或到达时应以 mode 和 cmd 为准，decision 可能保留最近一次规划。

### 同场景迭代结果

![研究版与基线航线、扫描及实测速度](research_course.png)

均为默认世界与默认任务、fast 声呐、无界面、独立 ROS/Gazebo master。总时长从首次 SCAN、TURN 或 TRACK 起至首次 ARRIVED，排除 PID 初始化与深度恢复，计入初始扫描。航程和最小中心距沿用旧评价器，从首次 TRACK 起统计。用约 5 Hz 报告估算，不构成连续无碰撞证明。

| 策略 | 总时长 s | 扫描 s | 航程 m | 到达误差 m | 最小中心距 m |
|---|---:|---:|---:|---:|---:|
| 历史基线 course5 | 159.76 | 0 | 113.93 | 0.229 | 1.800 |
| A 整圈补扫 | 199.28 | 42.36 | 119.54 | 0.187 | 1.927 |
| B 定向补扫 | 245.32 | 8.04 | 149.35 | 0.280 | 1.868 |
| C 优先补齐短通道 | 177.28 | 9.72 | 118.33 | 0.216 | 1.976 |
| D 加入输入复核后复跑 | 182.52 | 12.76 | 119.15 | 0.221 | 1.891 |

B 在约 (−20, −2) 附近转向较长的已观测通路，随后折返。C、D 采用补扫优先规则，均通过该区域。D 的 731 份 TRACK 报告中有 360 份包含多条候选，36 份选择了首条以外的分支。含初始扫描的最大深度偏差为 0.137 m。实验只能说明该任务下的表现，扫描策略之间的差异还受采集与控制时序影响。

本机报告归档在 `~/uuv/avoidance-261215-research/{a,b,c,d}.jsonl`。在包目录用 `python3 test/evaluate_course.py ~/uuv/avoidance-261215-research/d.jsonl` 复算。报告仅支持决策分析，未录制原始 bag。A、B 为中间版本，最终代码对应 D 的策略。

## 历史基线 · 实现与假设

- [在线节点](../../scripts/navigate.py)接收 /phase0_input_monitor/goal 的 Phase0Goal，支持平面目标和按 ID 取消。使用 /rexrov2/pose_gt 定位，按声呐采集时刻查 world 到 blueview_p900_link 的 TF。导航进程不读取世界模型、障碍物真值或预设航点。
- [感知与规划](../../src/uoa_core/navigation.py)从每束中选择距离至少 0.35 m、强度至少 35 的首个 bin。NPS ray 读取 GPU 点云时反向索引列，需对消息方位角取负再应用完整 TF。左右偏置板实验中，在声呐前方 5 m、机体横向 ±2 m 放置宽 1 m 的板，阈值 50 时投影横向中位数约 +1.97 和 −1.96 m。v3 建图回放在校验原始报告后也修正方位。外部补丁仅清除跨帧累积的方向数组。
- 命中保存在 ±100 m、0.25 m 分辨率的静态地图。每次只更新新增格附近 4.5 m 内的距离代价。上层每 0.4 s 尝试直连或加权八邻域 A*，通常要求 2.05 m 中心距离，额外惩罚近障区域。早期 3 m 硬膨胀封死通路，加密栅格后全图距离重算和搜索又导致控制周期超时，现采用增量更新和带权搜索。
- 下层以 25 Hz 为目标频率，缩短转角前视距离，限速、对准航向，并对前进及制动距离做 24 点近似检查。实测基础 PID 的 0.85 m/s 指令产生约 0.77 m/s 实际速度，撤去前进指令约 1 s 后基本停止。0.8 m/s² 制动参数与 0.5 s 声呐新鲜度上限为此原型的工程取值，尚无最坏工况保证。里程计超过 0.2 s、声呐超时或缺少路径时停止水平推进。
- 工作深度采用 ENU z 参考。深度偏差或垂向速度过大时先做垂向调整。进入成功半径的 75% 后置零水平指令，实测水平速率低于 0.07 m/s 且偏航角速度绝对值低于 0.06 rad/s 持续 1 s 后报告 ARRIVED。后续持续监视，漂出内部阈值会重新调节。
- 本版以静态障碍、出生点周围可安全旋转、障碍穿过声呐扫描面为前提。允许在尚无命中的区域规划和推进，漏检、盲区与永久保留的误检仍有风险。阶段 1–4 的全证据检查、多分支圆盘链与完整制动后缀保留为离线研究路径。在线版尚未实现主动扫描、动态障碍处理、终点朝向和严格连续安全证明。

## 默认任务实测

在独立 ROS 和 Gazebo master 中从 (40, −10, −76) 出发，目标 (−57, −28)，成功半径 0.6 m，巡航指令上限 0.95 m/s。两次均从空地图启动。第二次含额外的指令发出前时效复核及路径发布。

| 实验 | 航行时间 | 水平航程 | 首次到达误差 | 最大深度偏差 | 深度 RMS | 最小中心距 |
|---|---:|---:|---:|---:|---:|---:|
| 首次跑通 | 153.96 s | 114.12 m | 0.213 m | 0.143 m | 0.013 m | 1.795 m |
| 复跑 | 159.76 s | 113.93 m | 0.229 m | 0.131 m | 0.013 m | 1.800 m |

![第二次 Gazebo 航迹与实测曲线](phase_05_course.png)

统计区间从首次 TRACK 到首次 ARRIVED，包含途中转向与停车。PID 初始化期间仍会先上浮约 3–4 m，恢复定深后才开始水平航行。复跑到达约 35 s 后，位置误差约 0.36 m，仍在容差内。随后向 /phase0_input_monitor/cancel 发送匹配目标 ID，验证进入 IDLE 且指令为零。

[离线评估](../../test/evaluate_course.py)读取默认世界的 SDF 缩放、姿态和 STL，计算约 5 Hz 的参考点到障碍水平凸包的距离。最窄处在 cube_3，图中该障碍的一些声呐命中位于其凸包内部。中心距没有扣除机体半径，也没有连续接触传感器验证。两次成功记录仅覆盖同一场景和起终点。

## 查看与复算

RViz 使用 world 和 /navigator/path。/navigator/obstacles 是已命中格中心的 JSON 数组，/navigator/report 包含模式、位姿、速度、指令和声呐年龄。在另一已加载工作区的终端，水平运动开始前运行下列命令，观察到 ARRIVED 后用 Ctrl+C 结束采集。

```bash
cd ~/uuv/src/underwater_obstacle_avoidance
run_dir=$(mktemp -d)
python3 -u -c 'import rospy; from std_msgs.msg import String; rospy.init_node("course_record"); sub=rospy.Subscriber("/navigator/report",String,lambda m: print(m.data)); rospy.spin()' > "$run_dir/report.jsonl"
python3 test/evaluate_course.py "$run_dir/report.jsonl"
PYTHONPATH=src python3 -m unittest discover -s test
```

## 多场景测试

2026-12-16，研究版 hierarchical，静态 Gazebo 场景，统一从 (40, -10) 前往 (8, -10)，工作高度 -76 m，巡航上限 0.95 m/s。省略 scene 仍启动原 obstacle_course 及原目标。用下面的命令打开 RViz 观察错位门，可替换 scene。

```bash
source ~/uuv/devel/setup.bash
roslaunch underwater_obstacle_avoidance obstacle_avoidance.launch autonomous:=true scene:=funnel
```

![八个场景的俯视航迹](layouts.png)

每种布局串行运行一次，均报告 ARRIVED。时间从首次 SCAN、TURN 或 TRACK 至到达，包含补扫，限时 110 仿真秒。航程按约 5 Hz 的位置样本累计。最近距离取机体中心至场景碰撞箱水平投影的采样最小距离，未扣除机体尺寸，未监测物理接触。在线控制未读取场景几何。

| scene | 表现 | 耗时 s | 航程 m | 补扫 s | 最近距离 m | 终点误差 m |
|---|---|---:|---:|---:|---:|---:|
| open_water | 开阔水域 |58.36|32.26|9.68|—|0.157|
| single | 单墙北绕 |65.84|36.83|9.56|3.557|0.169|
| wide | 穿过 8 m 门 |55.60|32.08|7.92|3.986|0.184|
| gate | 穿过 5 m 门 |56.60|32.19|7.44|2.453|0.166|
| slalom | 交错墙间转向 |74.24|43.12|8.68|2.854|0.146|
| pillars | 整组柱阵南绕 |105.96|51.62|12.64|3.976|0.219|
| funnel | 连过两道错位门 |63.52|35.15|5.40|2.207|0.187|
| pocket | U 形入口前北绕 |95.60|51.00|10.24|2.951|0.176|

柱阵未验证内部穿行，U 形入口位于 x=32，机体中心在入口附近最小 x=32.29，未验证深入后脱困。另一次并行预跑中 gate 反复转向后从北绕行，110.2 秒时仍距目标 21.78 m。部分并行场景存在频繁 WAIT_SONAR，无法确认门前决策差异的原因。并行预跑含中断记录，保存在 ~/uuv/layouts-261215，未计入上表。串行单次结果不足以估计成功率。

在包根目录执行可复算本机记录，或使用新目录独立重跑。脚本默认在本机 11542 和 11543 端口顺序启动各场景，关闭两种 GUI。复算绘图依赖 matplotlib。

```bash
source ~/uuv/devel/setup.bash
python3 test/layouts.py ~/uuv/layouts-261216 /tmp/layouts.png
out=$(mktemp -d ~/uuv/layouts-XXXXXX)
python3 test/run_layouts.py "$out"
python3 test/layouts.py "$out" "$out/layouts.png"
```

## 长距离连续避障

`scene:=endurance` 从 (40, -10, -76) 出发，目标 (-140, -10, -76)。全程使用同一目标和滚动地图，无中间航点。初版预跑沿南侧绕开多组障碍后提前结束，最终场景在 18 个障碍物外增加两条边界，水域净宽 26 m。导航节点没有读取场景几何。分段仅供离线统计，按首次向西越过 X = 12、-21、-48、-81、-110 m 的时刻划分。

![连续航迹、分段耗时与最近障碍物距离](endurance.png)

2026-12-16 研究版一次完整仿真从首次水平决策至 ARRIVED 用时 310.44 s，含 13.80 s 补扫。实际航程 199.33 m，终点误差 0.338 m，深度误差 RMS 0.013 m。最近采样中心距离 3.005 m，位于最后一道门附近。该数值按水平投影计算，未扣除机体尺寸。独立记录的 Gazebo 接触消息覆盖 8.288 至 339.606 仿真秒，间隔 0.002 s，没有接触事件。水平导航起止时刻为 28.722 至 339.162 s。单次结果无法估计重复成功率。

从包根目录可运行以下命令。第一条 roslaunch 可观察 RViz，结束该仿真后使用脚本独立录制并绘图。脚本保留原八个短场景的默认批次，长场景需要指定，限时 480 仿真秒。脚本自动记录导航报告，物理接触数据需另行采集。

```bash
source ~/uuv/devel/setup.bash
roslaunch underwater_obstacle_avoidance obstacle_avoidance.launch autonomous:=true scene:=endurance
out=$(mktemp -d ~/uuv/endurance-XXXXXX)
python3 test/run_layouts.py "$out" --scenes endurance
python3 test/evaluate_endurance.py "$out/endurance.jsonl" "$out/endurance.png"
```

本机正式记录在 `~/uuv/endurance-banks-261216/`。若要同时记录接触消息，可在仿真开始后从另一个终端执行以下命令，端口对应脚本默认值。Gazebo 退出后终止记录。

```bash
GAZEBO_MASTER_URI=http://localhost:11543 gz topic -e /gazebo/endurance/physics/contacts > contacts.txt
```
