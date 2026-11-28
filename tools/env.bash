# Source from bash. Changes apply only to this shell.
ROBOCON_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export ROBOCON_ROOT
export PYTHONDONTWRITEBYTECODE=1
export ROS_HOME="$ROBOCON_ROOT/runtime/ros"
export ROS_LOG_DIR="$ROS_HOME/log"
export ROBOCON_RUNTIME_DIR="$ROBOCON_ROOT/runtime"
export ROBOCON_WUER_CONFIG_DIR="$ROBOCON_ROOT/runtime/wuer/config"
export TMPDIR="$ROBOCON_ROOT/runtime/tmp"
mkdir -p "$ROS_LOG_DIR" "$TMPDIR"
source /opt/ros/humble/setup.bash
if [[ -f "$ROBOCON_ROOT/install/local_setup.bash" ]]; then
    source "$ROBOCON_ROOT/install/local_setup.bash"
fi
if [[ -d "$ROBOCON_ROOT/deps/livox_sdk2/lib" ]]; then
    export LD_LIBRARY_PATH="$ROBOCON_ROOT/deps/livox_sdk2/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
