#!/usr/bin/env bash
set -e
sim_project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
source "$sim_project_root/tools/env.bash"
case "${1:-}" in
  --headless)
    shift
    exec ros2 launch robocon_gazebo robocon_gazebo.launch.py gui:=false "$@"
    ;;
  --full)
    shift
    ;;
  --legacy)
    echo 'Use the R2027 full scene. Legacy wrapper is no longer an entry point.' >&2
    exit 2
    ;;
esac
exec ros2 launch robocon_gazebo robocon_gazebo.launch.py "$@"
