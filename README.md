# underwater_obstacle_avoidance

ROS Noetic / Gazebo Classic 的水下避障算法开发包。仿真环境包含：14 个静态障碍物、RexROV2、可俯仰 BlueView P900 前视声呐，以及支持垂向速度参考的基础 PID / 推进器控制链。

基础 PID 支持垂向速度参考。机器人网格、水动力、推进器和声呐插件由外部依赖提供，场景、障碍物及机器人配置由本包提供。

## 定深二维自主避障

[阶段 7 实测与复现](docs/phases/phase_07_decisions.md)包含两组新场景、成串漏检、虚警和成对闭环对照。研究版 ROS 入口默认启用可疑自由证据筛选 `guard_returns:=true` 和分支受阻补扫 `recover_branch:=true`。同时关闭这两项并保持 `clear_after:=1 near_peak:=false` 可回到阶段 6。批量实验脚本默认保留旧设置以复现历史结果。

多分支叉路中，NPS 近距离宽回波可能导致误停车。以下命令额外启用实验性近场修正，并打开 RViz。另一个门后绕行场景可用 `scene:=study_turn`。

```bash
source ~/uuv/devel/setup.bash
roslaunch underwater_obstacle_avoidance obstacle_avoidance.launch autonomous:=true gui:=false scene:=study_fork near_peak:=true
```

本分支的[同源回放与独立测试](docs/phases/phase_06_experiments.md)使用修正采集时间的 NPS 插件。研究版默认 `clear_after:=1`，可用 `clear_after:=3` 试验连续反证。旧工作区若已应用方向补丁，只需补充点云时间戳补丁并重新构建。

使用 `scene:=endurance` 进行 [180 米长距离连续自主避障](docs/phases/phase_05_navigation.md#长距离连续避障)，全程只指定一个终点。

通过 `scene:=funnel` 等参数选择测试场景，见[八种布局的启动方法、航迹与实测结果](docs/phases/phase_05_navigation.md#多场景测试)。

本分支默认采用 `planner:=hierarchical`，保留 `planner:=baseline` 供对照。两者都需要显式设置 `autonomous:=true` 才会启动控制节点。见[研究版实现、对照航迹与复算步骤](docs/phases/phase_05_navigation.md)。

研究版只用于当前静态仿真。首次建图假定机体中心周围约 2.35 m 已知无障碍，对正常返回的 NPS 图像允许有限范围的无回波自由推断。更换场景和传感器前请核实这些条件。

当前工作区已应用声呐补丁。首次导入依赖请先按下方安装步骤应用补丁，再构建。启动自主模式会向仿真中的 /rexrov2/cmd_vel 发送指令，请确保没有其他控制源。

```bash
source ~/uuv/devel/setup.bash
roslaunch underwater_obstacle_avoidance obstacle_avoidance.launch autonomous:=true planner:=hierarchical
```

自主模式默认打开 [RViz](config/navigation.rviz)，俯视图跟随 ROV，北向朝上。用 `gui:=false` 可单独关闭 Gazebo 窗口，用 `rviz:=false` 关闭 RViz。启动时先定深，进入 SCAN 后可看到声呐观测展开。

- `/navigator/map` 显示局部地图。研究版中灰绿为未知或证据不足，浅灰为满足自由观测条件的栅格，黑色为危险栅格。基准版仅标出命中点。
- `/navigator/markers` 中蓝色表示航向、历史航迹和研究版机体包络，橙色圆圈表示目标。绿色为选中路线，可能延伸至未知区。研究版用青色圆盘抽样显示可执行通道，粉色为短时预测，橙线为其他分支，橙色箭头为补扫方向。滚轮缩小可查看远处目标。

默认目标可用 `goal_x:=-57 goal_y:=-28` 修改，工作高度默认跟随出生 z，可用 `depth:=-76` 指定。巡航指令上限默认 `cruise:=0.95` m/s。省略 `autonomous:=true` 时仅启动仿真和目标发布。已有独立 ENU 仿真时可单独启动 `algorithm.launch autonomous:=true`。

- [navigate.py](scripts/navigate.py) 负责 ROS 输入、定深、任务状态和速度输出。
- [research_map.py](src/uoa_core/research_map.py) 将声呐帧转换为滚动证据地图，复用 [EvidenceMap](src/uoa_core/evidence_map.py)。
- [branch_planner.py](src/uoa_core/branch_planner.py) 根据入口区间、圆盘通道和含停车段的预测轨迹联合选择分支与动作，并在观测不足时补扫。
- [navigation.py](src/uoa_core/navigation.py) 保留基线静态栅格、加权 A* 和前视跟踪，两种实现共享声呐投影。
- `algorithm_phase0.launch` 仍为只读入口。阶段 1–4 的离线参考实现和回放仍可独立使用。

同一 ROS master 下，不要同时启动本包和其他包的默认 RexROV2 仿真环境。

## 环境要求

- Ubuntu 20.04、ROS Noetic、Gazebo Classic 11、Python 3。
- 可用的 NVIDIA GPU / 驱动及 CUDA 工具链，GPU ray 声呐需要图形渲染和 CUDA。
- CUDA 工具链须与 GPU、驱动和编译器兼容。声呐依赖使用 `nvcc` 和 `sm_60` 编译目标，工具链须支持该目标。
- ROS 和 CUDA 应分别按照官方说明安装。本包不自动安装显卡驱动或 CUDA。

官方说明：

- [ROS Noetic 安装](https://wiki.ros.org/noetic/Installation/Ubuntu)
- [CUDA 安装](https://docs.nvidia.com/cuda/cuda-installation-guide-linux/)
- [DAVE 声呐说明](https://field-robotics-lab.github.io/dave.doc/contents/dave_sensors/Multibeam-Forward-Looking-Sonar/)

Noetic / Ubuntu 20.04 属于旧版软件环境，应使用仍提供相应版本的软件源。本模板使用固定源码版本，不面向 ROS 2 或新版 Gazebo。

## 安装与构建

工作区为 `~/uuv`，包目录为 `~/uuv/src/underwater_obstacle_avoidance`。

安装和构建应在仅加载系统 ROS 的终端环境中执行。以下命令保留用户目录及图形显示设置，清除其他工作区的环境变量。

```bash
env -i HOME="$HOME" USER="$USER" TERM="${TERM:-xterm}" \
  DISPLAY="${DISPLAY:-}" XAUTHORITY="${XAUTHORITY:-}" \
  PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
  bash --noprofile --norc

source /opt/ros/noetic/setup.bash
mkdir -p ~/uuv/src
cd ~/uuv

# 依赖下载和构建工具、基础控制与 GPU 射线插件
sudo apt update
sudo apt install python3-vcstool python3-rosdep python3-catkin-pkg \
  python3-empy python3-numpy python3-scipy python3-matplotlib python3-yaml \
  build-essential cmake libopencv-dev libpcl-dev \
  ros-noetic-gazebo-ros-pkgs ros-noetic-gazebo-ros-control \
  ros-noetic-controller-manager ros-noetic-joint-state-controller \
  ros-noetic-position-controllers ros-noetic-velodyne-gazebo-plugins

# 仅从官方仓库下载固定版本
vcs import src < src/underwater_obstacle_avoidance/dependencies.repos

# 在新导入的固定版本上执行一次，防止方向数据跨帧累积
git -C src/nps_uw_multibeam_sonar apply ../underwater_obstacle_avoidance/patches/nps-ray-directions.patch
# 用生成该图像的点云时间戳对齐 TF
git -C src/nps_uw_multibeam_sonar apply ../underwater_obstacle_avoidance/patches/nps-cloud-stamp.patch

# 仅首次配置 rosdep 时执行；如果已经初始化则跳过
sudo rosdep init
rosdep update

# 跳过上游错误依赖名；实际包 uuv_control_cascaded_pids 已包含在 UUV 源码中。
rosdep install --from-paths src --ignore-src --rosdistro noetic -r -y \
  --skip-keys=uuv_control_cascaded_pid

# 确认 CUDA 的 nvcc 位于 PATH；路径按实际 CUDA 安装位置调整
export PATH=/usr/local/cuda/bin:$PATH
export LD_LIBRARY_PATH=/usr/local/cuda/lib64:${LD_LIBRARY_PATH:-}
nvcc --version

catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3
source devel/setup.bash
roslaunch underwater_obstacle_avoidance sim_environment.launch
```

`dependencies.repos` 中的官方依赖版本：

| 仓库 | 固定提交 | 提供的功能 |
|---|---|---|
| `uuvsimulator/rexrov2` | `1546681610ce` | 机器人网格、推进器描述、动力学参数、TAM |
| `Field-Robotics-Lab/uuv_simulator` | `f46ad38193ff` | UUV 维护分支，支持 Gazebo 11/Python 3 |
| `Field-Robotics-Lab/nps_uw_multibeam_sonar` | `47dae1f2896b` | 官方声呐网格与 C++/CUDA 插件 |
| `apl-ocean-engineering/marine_msgs` | `c42afbbc53aa` | 声呐消息定义 |

所需源码依赖由 `dependencies.repos` 列出，系统依赖由安装命令及 rosdep 安装。

## 启动

完成安装和构建后，在干净终端环境中启动：

```bash
source /opt/ros/noetic/setup.bash
source ~/uuv/devel/setup.bash
roslaunch underwater_obstacle_avoidance sim_environment.launch
```

如果终端自动加载其他工作区，请先使用上一节的 `env -i` 命令进入干净环境。CUDA 路径按实际安装配置。

同一 ROS master 下只运行一个使用默认名称的环境实例，以免 `/gazebo` 服务、`rexrov2` 名称和话题冲突。构建前不要加载其他工作区的 `devel/setup.bash`。

## 日常开发与启动

首次在干净环境中完成依赖安装和构建后，日常开发无需重复执行 `env -i`。终端应已配置系统 ROS 和 CUDA，且未加载其他工作区；如果尚未加载系统 ROS，先执行 `source /opt/ros/noetic/setup.bash`。

修改算法代码、构建配置或包结构后，在工作区根目录执行：

```bash
cd ~/uuv
catkin_make
source ~/uuv/devel/setup.bash
roslaunch underwater_obstacle_avoidance sim_environment.launch
```

没有需要重新构建的修改时，可直接启动：

```bash
source ~/uuv/devel/setup.bash
roslaunch underwater_obstacle_avoidance sim_environment.launch
```

在已有仿真上运行自主避障时，另开终端加载同一工作区并运行单独的算法入口。不要重复启动组合入口。

```bash
source ~/uuv/devel/setup.bash
roslaunch underwater_obstacle_avoidance algorithm.launch autonomous:=true
```

## 启动参数

```bash
# 完整环境；默认声呐 fast 档位
roslaunch underwater_obstacle_avoidance sim_environment.launch

# 仅场景
roslaunch underwater_obstacle_avoidance ocean_scene.launch

# 不显示 Gazebo 窗口；GPU 声呐仍需要可用的图形环境
roslaunch underwater_obstacle_avoidance sim_environment.launch gui:=false

# 由新算法提供自己的控制器
roslaunch underwater_obstacle_avoidance sim_environment.launch controller_on:=false

# 修改出生位姿和声呐档位
roslaunch underwater_obstacle_avoidance sim_environment.launch \
  x:=40 y:=-10 z:=-76 yaw:=3.2 sonar_profile:=quality

# 启动时保持暂停，随后可以通过 Gazebo 界面或服务恢复
roslaunch underwater_obstacle_avoidance sim_environment.launch paused:=true
rosservice call /gazebo/unpause_physics
```

默认出生位置 `(40, -10, -76)`，朝向 `yaw=3.2` 弧度；采用 `world` / ENU，水下高度为负值。`use_ned_frame:=true` 可选择 NED；算法应同步使用相应坐标系和 `/rexrov2/pose_gt_ned`。

`gui`、`paused`、`world_file`、`use_ned_frame` 适用于场景和完整环境入口。暂停时依赖仿真时钟的节点可能等待。

| sonar_profile | sonar_max_distance | sonar_fidelity | sonar_ray_skips |
|---|---:|---:|---:|
| fast | 10 | 120 | 6 |
| balanced | 12 | 160 | 4 |
| quality | 15 | 300 | 2 |

三个数值可显式覆盖预设。其他参数包括 `sonar_name`、`sonar_image_topic`、`sonar_plot_scaler`、`sonar_sensor_gain`、`sonar_write_log`、`sonar_write_frame_interval`。

GPU ray 垂直扫描范围约 ±2°，水平扫描范围约 ±45°，声呐插件参数为 `verticalFOV=90`。射线扫描范围与插件的 `verticalFOV` 是不同参数。

`teleop_on:=true joy_id:=0` 启用手柄输出 `/rexrov2/cmd_vel_1`；该话题是中间输入，不直接接入 PID。需要另行提供算法或桥接节点，将命令送到 `/rexrov2/cmd_vel`。

## 接入其他算法

模板启动后，单独启动算法包。算法也可 include `$(find underwater_obstacle_avoidance)/launch/sim_environment.launch`。

| 默认 ENU 接口 | 用途 |
|---|---|
| `/rexrov2/pose_gt` | `nav_msgs/Odometry`，真值位姿与速度 |
| `/rexrov2/blueview_p900/sonar_image_raw` | 前视声呐原始数据 |
| `/rexrov2/blueview_p900/sonar_image` | 声呐可视化图像 |
| `/rexrov2/cmd_vel` | `geometry_msgs/Twist`，机体坐标系速度输入 |
| `/rexrov2/sonar_joint_position_controller/command` | `std_msgs/Float64`，声呐俯仰关节指令（弧度） |
| `/tf`、`/tf_static`、`/clock` | 坐标变换和仿真时间 |

基础 PID 使用完整自由度参考，保留垂向速度分量；速度接口不等同于支持所有六轴任意角速度命令。在线导航节点通过高度反馈进行定深，向 `/rexrov2/cmd_vel` 连续发布速度。

所有障碍物均为静态模型，包括名称含 `moving_obs` 的两个实例。

## 运行检查与排查

运行后检查仿真时钟、里程计、声呐话题和控制接口：

```bash
rostopic hz /clock
rostopic hz /rexrov2/pose_gt
rostopic list | grep sonar
rostopic info /rexrov2/cmd_vel
rosnode list
```

- 障碍物找不到：先 source 工作区 setup，确认 `rospack find underwater_obstacle_avoidance` 成功；模型路径由本包 `package.xml` 的 Gazebo export 提供。
- GPU 射线插件找不到：确认安装 `ros-noetic-velodyne-gazebo-plugins`。
- NPS 声呐插件找不到：确认 CUDA 可用且声呐包构建成功，并 source 构建后的工作区。
- 无窗口模式声呐不输出：`gui:=false` 只关闭 Gazebo 客户端，仍需为 gzserver 提供 GPU 渲染环境。
- 未找到 Python 控制节点：先构建模板并 source 工作区，确认节点具有执行权限。
- 新算法不保持深度：检查垂向命令；确认开启了自主模式并检查 depth 参数。

当前工作区已验证构建、Gazebo 运动与 CUDA 声呐输出。新环境需检查插件版本和上述补丁。

许可说明见 `NOTICE.md` 和 `licenses/`。

## 阶段 0 只读输入监视

文件维护约定：保留当前运行依赖、回归测试、阶段方案及验收依据；删除无调用且已被替代的实现，不为每次调试新增一份文档。阶段方案随实现更新，实验结论归入对应验收记录。`scripts/phase0_replay.py` 是监视记录的回放入口。`src/uoa_core/legacy_runtime.py` 仍用于历史记录回放及当前声呐解码，不能直接删除。

运行记录和临时构建默认保存在仓库外的 `/tmp/uoa_phase0/`。这些文件不会纳入 Git，也不保证长期保存；需复现的验收记录应先归档，再清理已结束实验的目录。不要把 bag、JSONL 采样或构建产物复制进源码目录。

在现有 ENU 仿真运行时执行 `roslaunch underwater_obstacle_avoidance algorithm_phase0.launch duration:=20`。该节点不发布运动命令，记录归一化输入、精确声呐强度、采集时刻 TF 和可重算诊断到 `/tmp/uoa_phase0/run-*/`，不默认录制原始 bag。默认运行 60 wall 秒，仅支持 ENU。新目标消息 `Phase0Goal` 包含显式 ID 和可选朝向，使用前需在工作区执行 `catkin_make` 并重新 `source devel/setup.bash`。

阶段 0 已通过 ENU / 短时只读验收；声呐语义标定、物理运动和持续运行能力仍有独立出口。详见 [详细方案](docs/phases/phase_00_input_contract.md)、[验收记录](docs/phases/phase_00_acceptance.md) 和 [历史实测接口](docs/phases/phase_00_runtime_facts.md)。
