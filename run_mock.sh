#!/usr/bin/env bash
set -eo pipefail
set +m

run_name=$1
result_file=$2
shift 2

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$script_dir/build_paths.sh"
export ROS_DOMAIN_ID=${UR5E_ROS_DOMAIN_ID:-89}
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

lock_dir="${XDG_RUNTIME_DIR:-/tmp}/ur5e-workcell-$UID"
mkdir -p "$ur5e_build_base" "$lock_dir"
exec 9> "$lock_dir/domain-$ROS_DOMAIN_ID.lock"
if ! flock -n 9; then
  printf 'A mock run is already using ROS domain %s\n' "$ROS_DOMAIN_ID" >&2
  exit 1
fi
run_dir=$(mktemp -d "$ur5e_build_base/$run_name.XXXXXX")
export ROS_LOG_DIR="$run_dir/ros"
printf 'Logs: %s\n' "$run_dir"

# GenericSystem uses wall time. Select the JTC in a local copy of the launch file.
upstream_launch="$(ros2 pkg prefix --share ur_moveit_config)/launch/ur_moveit.launch.py"
mock_launch="$run_dir/ur_moveit_mock.launch.py"
sed 's/^    change_controllers = context.perform_substitution(use_sim_time)$/    change_controllers = "true"/' \
  "$upstream_launch" > "$mock_launch"
if ! grep -qx '    change_controllers = "true"' "$mock_launch"; then
  printf 'Check the controller selection in %s\n' "$upstream_launch" >&2
  exit 1
fi

if [[ "$run_name" == detour ]]; then
  # Check shorter OMPL segments and keep time parameterization close to the collision-checked path.
  sed -i '/^    ompl_planning_pipeline_config\["move_group"\]\.update(ompl_planning_yaml)$/a\
    ompl_planning_pipeline_config["move_group"]["ur_manipulator"]["longest_valid_segment_fraction"] = 0.001\
    ompl_planning_pipeline_config["move_group"]["path_tolerance"] = 0.005' "$mock_launch"
  if ! grep -Fxq '    ompl_planning_pipeline_config["move_group"]["path_tolerance"] = 0.005' "$mock_launch"; then
    printf 'Check the OMPL configuration in %s\n' "$upstream_launch" >&2
    exit 1
  fi
fi

pids=()
cleanup() {
  for pid in "${pids[@]}"; do
    kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
  done
  for pid in "${pids[@]}"; do
    for attempt in {1..30}; do
      if ! kill -0 -- "-$pid" 2>/dev/null; then break; fi
      sleep 0.1
    done
    kill -KILL -- "-$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# Use separate process groups to stop each launch and its nodes before releasing the domain lock.
setsid ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur5e robot_ip:=127.0.0.1 \
  use_fake_hardware:=true initial_joint_controller:=joint_trajectory_controller \
  launch_rviz:=false 9>&- > "$run_dir/mock.log" 2>&1 &
pids+=("$!")

setsid ros2 launch "$mock_launch" ur_type:=ur5e use_sim_time:=false \
  launch_rviz:=false launch_servo:=false 9>&- > "$run_dir/move-group.log" 2>&1 &
pids+=("$!")

"$@" 9>&- 2> >(tee "$run_dir/client.stderr.log" >&2) | tee "$run_dir/$result_file" 9>&-
