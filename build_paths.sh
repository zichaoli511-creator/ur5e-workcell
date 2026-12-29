#!/usr/bin/env bash

workcell_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
workspace_dir=$(cd -- "$workcell_dir/../.." && pwd)
if [[ "$workcell_dir" == "$workspace_dir/作品/UR5e工作站" && -f "$workspace_dir/项目入口.md" ]]; then
  ur5e_build_base="$workspace_dir/build/ur5e"
else
  ur5e_build_base="$workcell_dir/build/ur5e"
fi
