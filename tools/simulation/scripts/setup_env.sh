#!/usr/bin/env bash
# Source this file; all changes are limited to the current shell.
sim_project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
source "$sim_project_root/tools/env.bash"
export GAZEBO_MODEL_PATH="$sim_project_root/install/robocon_gazebo/share/robocon_gazebo/models"
export GAZEBO_MODEL_DATABASE_URI=""
