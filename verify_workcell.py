#!/usr/bin/env python3
"""Run the three UR5e mock scenarios and check their task and controller logs."""

import csv
from contextlib import suppress
from dataclasses import asdict, dataclass, fields
import os
from pathlib import Path
import re
import signal
import subprocess
from tempfile import mkdtemp


WORKCELL = Path(__file__).resolve().parent
SCENARIOS = ("scene", "blocked", "detour")
STAGES = ("move_to_ready", "move_to_work", "return_to_ready")
RUN_TIMEOUT_S = 180


@dataclass
class Result:
    mode: str
    status: str = "FAIL"
    exit_code: int | None = None
    completed_trajectories: int | None = None
    position_error_mm: float | None = None
    orientation_error_rad: float | None = None
    detail: str = ""
    log_dir: str = ""
    console_log: str = ""


def require(condition, message):
    if not condition:
        raise ValueError(message)


def check_detour(cycle):
    reference = re.search(
        r"stage=move_to_work reference=joint_linear start_valid=true goal_valid=true "
        r"samples=(\d+) invalid_samples=(\d+) first_obstacle_contact=(\S+) fraction=(\S+)",
        cycle,
    )
    require(reference, "缺少两端有效的关节插值对照")
    total, invalid, contact, fraction = reference.groups()
    require(int(total) == 21 and 0 < int(invalid) <= int(total) - 2,
            "关节插值对照没有检出预期的无效状态")
    require(contact.endswith("/workcell_path_obstacle") and 0 < float(fraction) < 1,
            "缺少途中的障碍接触记录")

    plan = re.search(r"stage=move_to_work plan_code=1 trajectory_points=(\d+)", cycle)
    checked = re.search(r"stage=move_to_work planned_samples=(\d+) invalid_samples=(\d+)", cycle)
    require(plan and checked, "缺少去程轨迹或抽查记录")
    points, samples = int(plan[1]), int(checked[1])
    require(points > 1 and samples == 2 * points - 1 and int(checked[2]) == 0,
            "去程轨迹点和中点未全部通过检查")
    require(plan.start() < checked.start() < cycle.index("stage=move_to_work execute_code=1"),
            "去程抽查记录未出现在规划和执行结果之间")
    return f"直接关节插值 {invalid}/{total} 无效，去程抽查 0/{samples} 无效，首次接触 {contact} @ {fraction}"


def inspect_run(result, cycle, controller):
    blocked = result.mode == "blocked"
    stages = STAGES[:1] if blocked else STAGES
    accepted = controller.count("[joint_trajectory_controller]: Accepted new action goal")
    result.completed_trajectories = controller.count("[joint_trajectory_controller]: Goal reached, success!")
    require(accepted == result.completed_trajectories == len(stages),
            f"控制器预期完成 {len(stages)} 条，实际接收 {accepted} 条并完成 {result.completed_trajectories} 条")

    objects = ["workcell_table"]
    if blocked:
        objects.append("workcell_blocker")
    if result.mode == "detour":
        objects.append("workcell_path_obstacle")
    require(re.findall(r"scene=APPLIED object=(\S+)", cycle) == objects, "场景对象不符合预期")

    motion = re.findall(r"stage=(\w+) (plan_code|execute_code)=(-?\d+)\b", cycle)
    expected = [(stage, key, "1") for stage in stages for key in ("plan_code", "execute_code")]
    require(motion == expected, "规划或执行阶段不符合预期")
    require(result.exit_code == (1 if blocked else 0), f"复跑脚本退出码为 {result.exit_code}")

    if blocked:
        require("stage=move_to_work ik_code=-31 avoid_collisions=true" in cycle
                and "stage=move_to_work diagnostic_ik_code=1 avoid_collisions=false" in cycle
                and "cycle=FAILED move_to_work:" in cycle, "任务未按预期停在作业位逆解阶段")
        collision = re.search(
            r"stage=move_to_work diagnosis=goal_collision state_valid=false contact=(\S+/workcell_blocker)",
            cycle,
        )
        require(collision, "缺少作业位与占位块的接触诊断")
        result.detail = f"作业位 IK -31，接触 {collision[1]}"
        return

    require("stage=move_to_work ik_code=1 avoid_collisions=true" in cycle and "cycle=SUCCEEDED" in cycle,
            "作业位逆解或往返任务未成功")
    errors = re.search(r"stage=move_to_work position_error_m=(\S+) orientation_error_rad=(\S+)", cycle)
    require(errors, "缺少作业位误差")
    position, orientation = map(float, errors.groups())
    require(0 <= position <= 0.005 and 0 <= orientation <= 0.02, "作业位误差超出 5 mm 或 0.02 rad")
    result.position_error_mm = round(position * 1000, 3)
    result.orientation_error_rad = orientation
    result.detail = check_detour(cycle) if result.mode == "detour" else "完成三段往返"


def replay(mode, console):
    with console.open("w", encoding="utf-8") as output, subprocess.Popen(
        ["bash", str(WORKCELL / "复跑往返.sh"), mode], cwd=WORKCELL,
        stdout=output, stderr=subprocess.STDOUT, start_new_session=True,
    ) as process:
        try:
            return process.wait(timeout=RUN_TIMEOUT_S)
        except (subprocess.TimeoutExpired, KeyboardInterrupt):
            # Let the shell trap stop the ROS launch groups before forcing an exit.
            with suppress(ProcessLookupError):
                os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                with suppress(ProcessLookupError):
                    os.killpg(process.pid, signal.SIGKILL)
                process.wait()
            raise


def verify_scenario(result, report_dir, build_dir):
    console = report_dir / f"{result.mode}.console.log"
    result.console_log = str(console)
    try:
        result.exit_code = replay(result.mode, console)
        run_dirs = re.findall(r"^Logs: (.+)$", console.read_text(encoding="utf-8", errors="replace"), re.M)
        require(len(run_dirs) == 1, f"未得到本轮运行目录，复跑退出码 {result.exit_code}")
        log_dir = Path(run_dirs[0]).resolve()
        require(log_dir.parent == build_dir, "运行目录不在当前工作站的构建目录内")
        result.log_dir = str(log_dir)
        cycle = (log_dir / "cycle.log").read_text(encoding="utf-8", errors="replace")
        controller = (log_dir / "mock.log").read_text(encoding="utf-8", errors="replace")
        inspect_run(result, cycle, controller)
    except subprocess.TimeoutExpired:
        result.detail = f"复跑超过 {RUN_TIMEOUT_S} 秒"
    except (OSError, ValueError) as error:
        result.detail = str(error)
    else:
        result.status = "PASS"


def main():
    build_dir = Path(subprocess.check_output(
        ["bash", "-c", 'source "$1" && printf "%s\\n" "$ur5e_build_base"',
         "bash", str(WORKCELL / "build_paths.sh")], cwd=WORKCELL, encoding="utf-8",
    ).rstrip("\n")).resolve()
    build_dir.mkdir(parents=True, exist_ok=True)
    report_dir = Path(mkdtemp(prefix="acceptance.", dir=build_dir))
    report_path = report_dir / "results.tsv"
    print(f"验收报告 {report_path}", flush=True)
    passed = 0
    with report_path.open("w", encoding="utf-8", newline="") as report:
        writer = csv.DictWriter(report, fieldnames=[field.name for field in fields(Result)], delimiter="\t")
        writer.writeheader()
        report.flush()
        for mode in SCENARIOS:
            result = Result(mode)
            print(f"复跑 {mode}…", flush=True)
            try:
                verify_scenario(result, report_dir, build_dir)
            except KeyboardInterrupt:
                result.detail = "验收已中断"
                writer.writerow(asdict(result))
                print(result.detail)
                return 130
            writer.writerow(asdict(result))
            report.flush()
            print(f"{result.mode:7} {result.status:4}  {result.detail}", flush=True)
            passed += result.status == "PASS"
    print(f"通过 {passed}/{len(SCENARIOS)}。报告 {report_path}")
    return 0 if passed == len(SCENARIOS) else 1


if __name__ == "__main__":
    raise SystemExit(main())
