# 模拟工作站验收记录

第三版独立解压实跑使用 WSL Ubuntu 22.04、ROS 2 Humble 和域 89。在新目录构建后，`python3 verify_workcell.py` 总退出码为 `0`。 [结果表](../结果/一键验收/results.tsv)

| 模式 | 验收 | 复跑退出码 | 控制器完成 | 作业位结果 |
| --- | --- | ---: | ---: | --- |
| `scene` | PASS | `0` | 3 条 | 位置误差 0.390 mm，姿态误差 0.000681 rad |
| `blocked` | PASS | `1` | 1 条 | 逆解返回 `-31`，接触对为 `wrist_1_link/workcell_blocker` |
| `detour` | PASS | `0` | 3 条 | 位置误差 0.605 mm，姿态误差 0.001755 rad |

绕障组固定同一出发和到达状态。直接插值的 21 个采样状态中有 8 个无效，首个障碍接触在插值比例 `0.40`，接触对为 `wrist_2_link/workcell_path_obstacle`。去程规划共有 59 个轨迹点，加入相邻点中点后抽查 117 个状态，全部有效。 [任务日志](../结果/一键验收/detour.log) · [控制器日志](../结果/一键验收/detour-controller.log)

启动失败对照提前占用 ROS 域 97 的启动锁。三个复跑退出码都是 `1`，验收全部判为 `FAIL`，总退出码为 `1`。 [失败结果表](../结果/一键验收/domain-busy.tsv) · [blocked 启动日志](../结果/一键验收/domain-busy-blocked.log)

录像与以上验收来自各自的运行。录像字幕可和同轮日志核对。 [绕障录像任务日志](../结果/演示实跑/detour.log) · [绕障录像控制器日志](../结果/演示实跑/detour-controller.log)

## 动作接口验收

在模拟工作站运行 `bash ./复跑往返.sh verify-action`。测试客户端等到作业位去程进入执行再发出取消，并记录两个动作接口的最终状态。

| 验收情形 | 工作站 Action | 控制器 | 检查点 |
| --- | --- | --- | --- |
| 去程途中取消 | `CANCELED`，阶段为 `move_to_work` | 准备位轨迹 `SUCCEEDED`，去程 `CANCELED` | 取消前拒绝并发任务。取消后没有下发回程，关节反馈保持稳定 |
| 同一服务重新启动任务 | `SUCCEEDED`，阶段为 `return_to_ready` | 三条轨迹均为 `SUCCEEDED` | 三阶段均收到执行反馈 |

手动发送任务时，客户端终端按 Ctrl+C 会发出取消请求。客户端最后一行 `Goal finished with status: CANCELED` 确认工作站的最终结果。自动验收可在同一轮目录查看三份日志。客户端结果在 `cycle.log`，任务节点记录在 `action-server.log`，控制器进程记录在 `mock.log`。

## 作业位高度对照

在同一份工作站代码上仅把 `tool0` 作业位 Z 从 0.42 m 改为 0.47 m。水平位置、末端朝向和场景物体几何保持一致。

| 作业位 Z | `scene` | `blocked` |
| --- | --- | --- |
| 0.42 m | 带碰撞检查的逆解成功，控制器完成三条轨迹 | `ik_code=-31`，诊断记录 `wrist_1_link/workcell_blocker` |
| 0.47 m | 带碰撞检查的逆解成功，控制器完成三条轨迹 | `ik_code=-31`，诊断记录 `wrist_2_link/workcell_blocker` |

两次 `blocked` 运行均只执行到准备位。抬高 5 cm 后，诊断报告的接触连杆变化了，作业位候选姿态仍有碰撞。仓库默认作业位高度为 0.42 m。
