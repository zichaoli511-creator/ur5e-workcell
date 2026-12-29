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
