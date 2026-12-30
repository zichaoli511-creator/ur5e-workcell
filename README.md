# UR5e Workcell · ROS 2 机械臂工作站

C++ 任务节点将 UR 官方驱动、MoveIt 2 和 `ros2_control` 接成一套可复现的六轴机械臂工作站。在模拟硬件上演示正常往返、作业位碰撞诊断和路径绕障。整轮任务可以通过 ROS 2 Action 启动、查看阶段反馈和途中取消。验收使用动作结果、控制器记录和 `/joint_states`。

![RViz 中 UR5e 绕开桌面上方的悬空障碍](演示/绕障预览.jpg)

配图取自绕障录像，字幕数字对应录像当轮。 [16 秒桌面与占用演示](演示/UR5e工作站演示.mp4) · [23 秒路径绕障演示](演示/UR5e路径绕障演示.mp4)

## 复现三个场景

在 Ubuntu 22.04（含 WSL）安装 ROS 2 Humble，并配置 ROS 软件源。实测版本为 UR 驱动与 MoveIt 配置 `2.17.0`、MoveIt 2 `2.5.10`。 [ROS 2 安装说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) · [UR 官方驱动](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/tree/humble)

```bash
sudo apt update
sudo apt install --no-remove build-essential ros-humble-ros-base python3-colcon-common-extensions \
  ros-humble-ur-robot-driver ros-humble-ur-moveit-config ros-humble-moveit-ros-planning-interface \
  ros-humble-rmw-cyclonedds-cpp ros-humble-rviz2 ros-humble-rosidl-default-generators
```

在仓库根目录运行验收。首次运行会构建 C++ 节点。终端打印 `results.tsv` 和运行日志的位置，三组均通过时命令退出码为 `0`。 [验收源码](verify_workcell.py)

```bash
python3 verify_workcell.py
```

| 场景 | 验收条件 | 控制器完成 |
| --- | --- | ---: |
| `scene` 正常往返 | 准备位 → 作业位 → 准备位，末点误差在阈值内 | 3 条 |
| `blocked` 作业位被占用 | 在逆运动学（IK）阶段返回 `-31`，状态检查报告腕部与占位块接触 | 1 条 |
| `detour` 路径绕障 | 直接关节插值存在碰撞，MoveIt 去程轨迹点及相邻点中点抽查均有效 | 3 条 |

第三版从独立目录实跑时，绕障组的直接关节插值有 **8/21** 个状态无效，MoveIt 去程轨迹抽查 **0/117** 个无效。仿真作业位位置误差为 **0.605 mm**。 [验收记录与日志](docs/acceptance.md)

## 用动作接口启动和取消往返

在第一个终端从仓库根目录启动模拟工作站。看到 `Workcell action ready` 后，在第二个终端发送整轮任务。

```bash
bash ./复跑往返.sh action
```

第二个终端也在仓库根目录运行以下命令。默认 ROS 域为 89。若启动时设置了 `UR5E_ROS_DOMAIN_ID`，发送端的 `ROS_DOMAIN_ID` 使用相同值。

```bash
source /opt/ros/humble/setup.bash
source build/ur5e/workcell/install/local_setup.bash
export ROS_DOMAIN_ID=89 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 action send_goal /run_workcell ur5e_workcell/action/RunWorkcell '{}' --feedback
```

客户端会收到准备位、作业位和返回准备位的阶段反馈，并显示正在规划（`planning`）或执行（`executing`）。看到 `move_to_work` 进入 `executing` 后，可以在第二个终端按 Ctrl+C 请求取消。控制器确认当前轨迹取消后，整轮返回 `CANCELED`。工作站一次接收一轮任务，取消后可再发送一个新目标。 [动作接口定义](ur5e_workcell/action/RunWorkcell.action)

自动验收会在模拟器的去程中途取消，核对控制器和工作站都返回 `CANCELED`、回程没有下发，并向同一服务发起新任务验证能再次完成往返。 [验收证据与高度对照](docs/acceptance.md#动作接口验收)

```bash
bash ./复跑往返.sh verify-action
```

## GitHub 自动验收

推送到 `main`、提交拉取请求或手动运行 `UR5e mock acceptance` 时，GitHub Actions 会在 Ubuntu 22.04 / ROS 2 Humble 容器中验收三个基础场景和动作接口的途中取消与重跑。运行结束后可在该次运行的 **Artifacts** 中下载 `ur5e-mock-acceptance`，查看 `results.tsv`、依赖版本和各场景日志。验收失败时也会保留已生成的日志。 [工作流配置](.github/workflows/workcell.yml)

## 系统链路

```mermaid
flowchart LR
    Pose[tool0 作业位姿] --> IK[带碰撞检查的逆运动学]
    IK --> Plan[MoveIt 2 轨迹规划]
    Scene[桌面与障碍物] --> IK
    Scene --> Plan
    Plan --> Exec[FollowJointTrajectory]
    Exec --> JTC[joint_trajectory_controller]
    JTC --> Joint["/joint_states"]
    Joint --> FK[正运动学复核作业位]
```

`blocked` 通过目标姿态的接触记录定位故障。`detour` 固定同一去程的两端，将直接关节插值作为对照，验证「目标有逆解，途中仍可能碰撞」。 [C++ 任务节点](ur5e_workcell/src/run_cycle.cpp) · [场景参数、单组复跑与 RViz](docs/workcell.md) · [面试复盘](docs/interview.md)
