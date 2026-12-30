#!/usr/bin/env bash
set -e

scenario_args=()
case "${1:-joints}" in
  joints) run_name=cycle ;;
  scene)
    run_name=workcell
    scenario_args=(--ros-args -p use_workcell_scene:=true)
    ;;
  action|verify-action)
    run_name=workcell-action
    scenario_args=(--ros-args -p use_workcell_scene:=true -p serve_action:=true)
    ;;
  blocked)
    run_name=blocked
    scenario_args=(--ros-args -p use_workcell_scene:=true -p block_work_pose:=true)
    ;;
  detour)
    run_name=detour
    scenario_args=(--ros-args -p use_workcell_scene:=true -p add_path_obstacle:=true)
    ;;
  *)
    printf 'Usage: bash %s [joints|scene|blocked|detour|action|verify-action]\n' "$0" >&2
    exit 2
    ;;
esac

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$script_dir/build_paths.sh"
build_dir="$ur5e_build_base/workcell"
source /opt/ros/humble/setup.bash

mkdir -p "$build_dir"
flock "$build_dir/build.lock" colcon --log-base "$build_dir/log" build \
  --base-paths "$script_dir/ur5e_workcell" --build-base "$build_dir/build" \
  --install-base "$build_dir/install" --packages-select ur5e_workcell
source "$build_dir/install/local_setup.bash"

task=(env RCUTILS_LOGGING_USE_STDOUT=1 ros2 run ur5e_workcell run_cycle "${scenario_args[@]}")
if [[ "${1:-}" == verify-action ]]; then
  task=(python3 -u "$script_dir/verify_workcell_action.py" "${task[@]}")
fi
exec bash "$script_dir/run_mock.sh" "$run_name" cycle.log "${task[@]}"
