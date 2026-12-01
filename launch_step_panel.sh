#!/usr/bin/env bash
# Launch the Piper step-response RViz view (panel + step server + robot model)
# with a clean environment.
#
#   ./launch_step_panel.sh                 # start in SIM mode
#   ./launch_step_panel.sh mode:=real      # start in REAL mode (switchable in the panel)
#   ./launch_step_panel.sh nvidia_prime:=true       # optional NVIDIA PRIME offload
#
# Extra arguments are passed to `ros2 launch piper_rviz_plugins step_panel.launch.py`.
# RViz's GPU / font variables (__NV_PRIME_RENDER_OFFLOAD, __GLX_VENDOR_LIBRARY_NAME,
# QT_FONT_DPI) are set by the launch file (args nvidia_prime, qt_font_dpi).
set -eo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_SETUP="/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"

# 1) Variables leaked by snap packages (e.g. VS Code's terminal) make RViz crash
#    with "symbol lookup error ... /snap/core20/.../libpthread.so.0".
unset GTK_PATH GTK_EXE_PREFIX GTK_IM_MODULE_FILE GIO_MODULE_DIR GSETTINGS_SCHEMA_DIR \
      GDK_PIXBUF_MODULE_FILE GDK_PIXBUF_MODULEDIR LOCPATH

# 2) A CYCLONEDDS_URI pointing to a missing file prevents every node from starting.
if [[ -n "${CYCLONEDDS_URI:-}" ]]; then
  uri_file="${CYCLONEDDS_URI#file://}"
  if [[ "$uri_file" != *"<"* && ! -f "$uri_file" ]]; then
    echo "WARN: CYCLONEDDS_URI points to a missing file ($uri_file) - unsetting it." >&2
    unset CYCLONEDDS_URI
  fi
fi

# 3) ROS + workspace
if [[ ! -f "$ROS_SETUP" ]]; then
  echo "ERROR: $ROS_SETUP not found (is ROS 2 ${ROS_DISTRO:-jazzy} installed?)" >&2
  exit 1
fi
if [[ ! -f "$WS/install/setup.bash" ]]; then
  echo "ERROR: $WS/install/setup.bash not found. Build first:" >&2
  echo "  cd $WS && source $ROS_SETUP && colcon build --symlink-install" >&2
  exit 1
fi
# setup scripts reference unset variables, so no 'set -u' here
source "$ROS_SETUP"
source "$WS/install/setup.bash"

# 4) Informational: CAN state for the real arm (activation needs sudo, not done here)
for arg in "$@"; do [[ "$arg" == can_port:=* ]] && CAN_PORT="${arg#can_port:=}"; done
CAN_PORT="${CAN_PORT:-can0}"
if [[ -e "/sys/class/net/$CAN_PORT" ]] && (( $(cat "/sys/class/net/$CAN_PORT/flags") & 1 )); then
  echo "CAN $CAN_PORT: up"
else
  echo "CAN $CAN_PORT: not up (only needed for REAL mode: bash \"$WS/legacy/can_activate.sh\" $CAN_PORT 1000000)"
fi

echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}  RMW=${RMW_IMPLEMENTATION:-default}"
exec ros2 launch piper_rviz_plugins step_panel.launch.py "$@"
