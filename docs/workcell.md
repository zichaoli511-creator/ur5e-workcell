# UR5e 工作站

用 ROS 2 Humble、UR 官方驱动和 MoveIt 2 集成六轴机械臂。工作站用 `ros2_control` 的 mock 硬件复现正常往返、作业位被占用和路径绕障，并从 `/joint_states` 核对运动末点。

## 实跑演示

- **桌面往返与作业位占用（16 秒）。** 第一段是准备位 → 桌面上方作业位 → 准备位，第二段在同一作业位加占位块。第二段停在逆运动学，控制器只完成了准备位轨迹。 [演示视频](../演示/UR5e工作站演示.mp4) · [视频成功组日志](../结果/演示实跑/scene.log) · [视频障碍组日志](../结果/演示实跑/blocked.log)
- **路径绕障（23 秒）。** RViz 画面标出了悬空障碍。约第 2 秒显示直接关节插值的采样结果，第 6 秒开始展示机械臂绕行。录制当轮，参考插值有 8/21 个状态无效，MoveIt 去程轨迹抽查的 107 个状态全部有效，控制器完成往返。 [绕障演示](../演示/UR5e路径绕障演示.mp4) · [视频任务日志](../结果/演示实跑/detour.log) · [视频控制器日志](../结果/演示实跑/detour-controller.log)

## 从新目录复跑

使用 Ubuntu 22.04 和 ROS 2 Humble。新系统先按官方指南配置 ROS 软件源，再装以下依赖。工程已在 UR 驱动及 MoveIt 配置包 `2.17.0` 和 MoveIt 2 `2.5.10` 上运行。 [Humble 安装指南](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) · [UR 官方驱动 Humble 分支](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/tree/humble)

```bash
sudo apt update
sudo apt install --no-remove build-essential ros-humble-ros-base python3-colcon-common-extensions \
  ros-humble-ur-robot-driver ros-humble-ur-moveit-config ros-humble-moveit-ros-planning-interface \
  ros-humble-rmw-cyclonedds-cpp ros-humble-rviz2
```

在 Ubuntu 终端进入仓库根目录。执行以下命令，首次运行会构建 C++ 节点。

```bash
python3 verify_workcell.py
```

验收依次执行 `scene`、`blocked`、`detour`，核对任务阶段、控制器轨迹数量、末点误差和去程绕障抽查。`blocked` 需要同时满足退出码为 `1`、作业位逆解返回 `-31`、日志报告占位块接触、控制器只完成准备位轨迹。三组全部符合预期时总退出码为 `0`，任一组未通过则为 `1`。终端打印 `results.tsv` 的路径，表中记录各组结果、控制器完成数及日志位置。 [验收脚本](../verify_workcell.py)

排查单组时可以单独运行对应模式。

```bash
bash ./复跑往返.sh scene
bash ./复跑往返.sh detour
bash ./复跑往返.sh blocked
echo "$?"  # 障碍组预期为 1
```

| 模式 | 预期结果 | 控制器完成的轨迹 |
| --- | --- | ---: |
| `scene` | `cycle=SUCCEEDED`，退出码 `0` | 3 条 |
| `blocked` | `diagnosis=goal_collision`，退出码 `1` | 1 条 |
| `detour` | `ik_code=1`，直接关节插值检测到碰撞，去程规划轨迹抽查全部有效，`cycle=SUCCEEDED`，退出码 `0` | 3 条 |

终端会打印本轮的绝对日志路径。仓库在根目录的 `build/ur5e/` 下写入产物。每轮的 `cycle.log` 对应任务阶段，`move-group.log` 对应规划执行，`mock.log` 记录控制器动作。

## 面试讲解要点

1. **任务和边界。** 在 UR5e mock 上完成准备位 → 作业位 → 准备位。作业位用 `base_link` 下的 `tool0` 位姿定义，桌面和占位块作为 MoveIt 规划场景中的静态碰撞体。
2. **C++ 节点如何接到控制器。** `/compute_ik` 从位姿求带碰撞检查的关节解。MoveIt 从实测起点规划，并把同一条轨迹通过 `FollowJointTrajectory` 交给 `joint_trajectory_controller`。到达后根据 `/joint_states` 做正运动学，核对 `tool0` 的位置和姿态。 [C++ 任务源码](../ur5e_workcell/src/run_cycle.cpp)
3. **如何确认故障原因。** 两组使用同一个作业目标。占位时，带碰撞 IK 返回 `-31`。诊断查询得到候选关节解，`/check_state_validity` 指出腕部连杆与占位块接触。控制器日志显示只接收了准备位轨迹，说明任务停在作业位的路径规划之前。 [故障证据](../结果/障碍物对照/blocked.log) · [控制器证据](../结果/障碍物对照/blocked-controller.log)
4. **如何验证绕行。** 固定去程的起点和终点，对比直接关节插值与 MoveIt 的规划轨迹。直接插值的腕部经过障碍物，MoveIt 轨迹抽查有效后完成往返。 [绕障证据](../结果/绕障验收/cycle.log) · [面试复盘](interview.md)

## 实时查看 RViz

在同一个作品目录先打开 RViz。域号和中间件与复跑脚本的默认设置一致。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
rviz2 -d ./工作站演示.rviz
```

在另一个终端进入同一目录，选择 `scene`、`blocked` 或 `detour`。RViz 的视图使用 MoveIt 的 `/monitored_planning_scene`。本机 RViz 会提示发布模型名 `ur5e` 与规划场景模型名 `ur` 不同，录制时已核对机械臂运动、桌面和占位块均出现在对应画面中。

## 复跑基线

在作品目录单独运行六关节基线。

```bash
bash ./复跑基线.sh
```

脚本在本机 ROS 域 89 启动 UR5e mock 和 `move_group`，验收结束后停止本轮进程。`build/ur5e/baseline.*` 下每轮各有一份 `mock.log`、`move-group.log` 和 `result.json`。脚本用 `initial_joint_controller:=joint_trajectory_controller` 启动驱动，并从已安装的 MoveIt 启动文件生成本轮副本，将 MoveIt 的默认控制器也指向 `joint_trajectory_controller`。mock 使用系统时钟。这套启动方式实测于 UR 驱动及 MoveIt 配置包 2.17.0。

校验脚本读取六个关节的当前角度，将 `shoulder_pan_joint` 的目标加 `0.25 rad`，其余五个关节以当前角度为目标。脚本从 `/move_action` 取回轨迹，再把同一条轨迹交给 `/execute_trajectory`。验收检查 MoveIt 两次结果均为 `SUCCESS (1)`、控制器 Action 为 `SUCCEEDED (4)`，并且执行后六个关节到目标的最大误差不超过 `0.01 rad`。

| 复跑 | 计划点数 | 计划时长（s） | 基座关节起点 → 实测终点（rad） | 六关节最大目标误差（rad） |
| --- | ---: | ---: | --- | ---: |
| 第一次 | 12 | 1.002 | 0 → 0.250783 | 0.000783 |
| 第二次 | 11 | 0.999 | 0 → 0.249330 | 0.000850 |

[第一次六关节状态与结果](../结果/基线验收.json) · [官方 Humble mock 启动说明](https://docs.ros.org/en/ros2_packages/humble/api/ur_robot_driver/doc/usage.html#using-moveit)

## C++ 往返任务

从 mock 初始位置出发，依次到准备位、到作业位，再回准备位。两个位置各用六个关节角定义，其中基座关节的准备位为 `0.25 rad`，作业位为 `0.50 rad`。C++ 节点启动时从 `/move_group` 读取配套的 URDF、SRDF 和运动学参数。每段开始时读取最新关节状态，再调用 `plan()` 和 `execute(plan)`。执行后核对六关节，最大目标误差的验收阈值是 `0.01 rad`。中途规划、执行或末点验收失败时，节点记录阶段和原因，并以非零状态退出。 [C++ 任务节点](../ur5e_workcell/src/run_cycle.cpp)

在作品目录运行关节角往返模式。

```bash
bash ./复跑往返.sh
```

脚本先构建 C++ 节点，再复用基线的 mock 启动和控制器配置。每次会在 `build/ur5e/cycle.*` 生成 `cycle.log`、`move-group.log` 和 `mock.log`，终端会打印本次目录。`cycle.log` 的 `plan_code` 和 `execute_code` 都为 `1` 时，代表该段的 MoveIt 规划与执行成功。三个阶段全部通过后，日志末尾会出现 `cycle=SUCCEEDED`。

一次实测的三段规划和执行均返回 `1`，控制器记录了三次 `Goal reached, success!`。日志里保留了每段的六个关节目标与执行后的读数。 [往返验收日志](../结果/往返验收.log)

| 阶段 | 计划点数 | 六关节最大目标误差（rad） |
| --- | ---: | ---: |
| 初始位 → 准备位 | 11 | 0.000885 |
| 准备位 → 作业位 | 11 | 0.000913 |
| 作业位 → 准备位 | 11 | 0.000936 |

UR 官方 SRDF 中有一条引用 `smart_panel` 的碰撞配置，而 UR5e 的 URDF 里没有这个连杆。启动日志会出现相应警告，三段关节运动均通过本轮验收。

## 带桌面的末端位姿任务

在作品目录给同一条脚本加上 `scene` 参数。

```bash
bash ./复跑往返.sh scene
```

| 场景设置 | `base_link` 下的数值 |
| --- | --- |
| 桌面碰撞盒 | 中心 `(0.48, 0.38, 0.32) m`，长宽厚 `0.48 × 0.42 × 0.04 m`，顶面 `z = 0.34 m` |
| `tool0` 作业目标 | 位置 `(0.46, 0.40, 0.42) m`，工作高度在桌面上方 `0.08 m` |
| `tool0` 目标朝向 | 四元数 `(x, y, z, w) = (1, 0, 0, 0)`，相当于绕 X 轴转 `180°`，工具的 Z 轴朝下 |

节点先同步提交桌面，从 MoveIt 服务端读回碰撞盒。准备位沿用关节目标。到作业位时，节点调用 `/compute_ik` 用给定的 `tool0` 位姿求六关节角，并要求 IK 排除碰撞。给求解器一个靠近桌面作业姿态的关节初值，有助于选到一致的肘部和手腕构型。MoveIt 再从当前实测关节状态规划到解出的关节角，规划全程使用含桌面的场景。到达后用执行后的 `/joint_states` 做正运动学，验收位置误差不超过 `5 mm`、姿态误差不超过 `0.02 rad`，随后返回准备位。

这次运行的原始文件位于终端打印的 `build/ur5e/workcell.*` 目录。`cycle.log` 中的 `scene=APPLIED` 表示服务端读回了桌面，`ik_code=1` 表示作业位求解成功，`position_error_m` 和 `orientation_error_rad` 是作业位实测误差。`move-group.log` 和 `mock.log` 可继续核对规划与控制器执行。

实测三段均规划并执行成功，控制器收到并完成了三条轨迹。到达作业位时，`tool0` 的位置为 `(0.459834, 0.399967, 0.420711) m`，位置误差 `0.730 mm`，姿态误差 `0.001109 rad`。 [带桌面验收日志](../结果/带桌面验收.log)

## 复现作业位被占用

两组使用同一个 `tool0` 目标。`blocked` 在桌面上放一块 `0.16 × 0.16 × 0.18 m` 的占位块 `workcell_blocker`，中心在 `base_link` 下为 `(0.46, 0.40, 0.43) m`。占位块覆盖作业点 `(0.46, 0.40, 0.42) m`。

| 模式 | 到作业位时的日志 | 控制器接收并完成的轨迹 | 进程退出码 |
| --- | --- | ---: | ---: |
| `scene` | `ik_code=1`，规划和执行均为 `1`，最终 `cycle=SUCCEEDED` | 3 条，完整往返 | `0` |
| `blocked` | `ik_code=-31`，随后报告 `diagnosis=goal_collision` 和 `cycle=FAILED` | 1 条，到准备位 | `1` |

`ik_code=-31` 对应 `NO_IK_SOLUTION`，表示带碰撞检查的逆运动学求解没有找到可用关节解。障碍组另外发了一次仅用于诊断的逆解查询，得到候选关节角。`/check_state_validity` 随即判定这个候选姿态无效，并报告 `contact=wrist_1_link/workcell_blocker`。对照组能执行同一个作业位，障碍组的接触记录把故障定位到作业位碰撞。`mock.log` 中唯一一条 `Accepted new action goal` 对应准备位，作业位停在求逆解阶段。

终端会打印本次原始日志目录。成功组使用 `build/ur5e/workcell.*`，障碍组使用 `build/ur5e/blocked.*`。每组都有任务日志 `cycle.log` 和控制器日志 `mock.log`。 [成功组任务日志](../结果/障碍物对照/scene.log) · [成功组控制器日志](../结果/障碍物对照/scene-controller.log) · [障碍组任务日志](../结果/障碍物对照/blocked.log) · [障碍组控制器日志](../结果/障碍物对照/blocked-controller.log)

## 路径绕障

`detour` 模式在原桌面场景增加一块悬空的碰撞盒 `workcell_path_obstacle`，沿用 `tool0` 在 `base_link` 下的作业位 `(0.46, 0.40, 0.42) m`。碰撞盒中心为 `(0.42, 0.35, 0.84) m`，尺寸为 `0.16 × 0.18 × 0.16 m`。在作品目录执行以下命令。

```bash
bash ./复跑往返.sh detour
```

节点检查去程轨迹的起点和终点，然后在这两组关节角之间做直接线性插值，取含两端的 21 个状态交给 `/check_state_validity`。用同一服务检查 MoveIt 返回的每个轨迹点及相邻点的关节中点，全部通过后再执行。三次复跑中，目标逆解均成功，参考插值均有 8 个状态无效，首个障碍接触出现在插值比例 `0.40`，接触对为 `wrist_2_link/workcell_path_obstacle`。这里的 `0.40` 是关节插值比例。

| 复跑 | 参考插值无效状态 | 去程规划轨迹抽查无效状态 | 作业位位置误差 | 控制器完成的轨迹 |
| --- | ---: | ---: | ---: | ---: |
| 默认域 | 8 / 21 | 0 / 149 | 0.349 mm | 3 |
| 第二轮 | 8 / 21 | 0 / 93 | 1.008 mm | 3 |
| 第三轮 | 8 / 21 | 0 / 107 | 0.561 mm | 3 |

调试时有一次 MoveIt 对规划结果返回 `INVALID_MOTION_PLAN (-2)`，服务端日志给出了碰撞的轨迹点。最终配置在绕障模式中将 OMPL 的 `longest_valid_segment_fraction` 从 `0.01` 调至 `0.001`，并将时间参数化的 `path_tolerance` 从 `0.1` 调至 `0.005`，使碰撞检查更密、时间参数化更贴近规划路径。以上统计来自离散状态抽查及 mock 执行。 [默认域绕障任务日志](../结果/绕障验收/cycle.log) · [控制器日志](../结果/绕障验收/mock.log) · [早期无效轨迹日志](../结果/绕障验收/调参前-move-group.log)
