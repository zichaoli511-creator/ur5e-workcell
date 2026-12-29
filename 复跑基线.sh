#!/usr/bin/env bash
set -e

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source /opt/ros/humble/setup.bash

exec bash "$script_dir/run_mock.sh" baseline result.json python3 -u "$script_dir/verify_baseline.py"
