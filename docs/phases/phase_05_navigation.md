# 定深二维分层避障 · Gazebo 在线原型

2026-12-15，ROS Noetic、Gazebo Classic、ENU、fast 声呐、默认静态场景。在当前工作区已应用 [NPS 插件补丁](../../patches/nps-ray-directions.patch) 并重新构建。新工作区的补丁步骤见 [README](../../README.md)。

```bash
source ~/uuv/devel/setup.bash
roslaunch underwater_obstacle_avoidance obstacle_avoidance.launch autonomous:=true gui:=false
```

可省略 gui 参数显示 Gazebo。保持同一 ROS master 上只有一个仿真和一个速度指令源。仅在 ENU 且开启基础控制器时启用组合入口的自主控制。若单独运行 algorithm.launch，需自行确保已有 ENU 环境。本原型限定在仿真中使用。

## 实现与假设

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
