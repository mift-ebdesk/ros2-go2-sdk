#!/bin/bash
# Launch wrapper for running go2_bringup outside an interactive shell (systemd).
#
# Usage:
#   go2_launch.sh <launch_file> [launch_args...]
#
# Environment (all optional):
#   WS_ROOT           Workspace root (default: parent of this script's directory)
#   GO2_NET_IFACE     Interface to wait for IPv4 on (default: enP8p1s0; empty skips the wait)
#   GO2_NET_WAIT_SEC  Max seconds to wait for the interface (default: 120)
#   ROS_SETUP         ROS setup script (default: /opt/ros/${ROS_DISTRO:-humble}/setup.bash)
#
# Why this exists:
# - systemd does not read .bashrc/.profile, so the ROS environment is sourced here.
# - cyclonedds_jetson.xml binds to explicit interface names and CycloneDDS never
#   re-scans interfaces after init, so the interface must be up before launching.
# - `exec` makes ros2 launch the main PID, so systemd's KillSignal=SIGINT triggers
#   a graceful shutdown of all nodes (SIGTERM would leave children orphaned).

set -eo pipefail

if [ "$#" -lt 1 ]; then
    echo "usage: $(basename "$0") <launch_file> [launch_args...]" >&2
    exit 64
fi

script_path="$(readlink -f "${BASH_SOURCE[0]}")"
WS_ROOT="${WS_ROOT:-$(cd "$(dirname "${script_path}")/.." && pwd)}"

ros_setup="${ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"
ws_setup="${WS_ROOT}/install/setup.bash"

for setup_file in "${ros_setup}" "${ws_setup}"; do
    if [ ! -f "${setup_file}" ]; then
        echo "ERROR: setup script not found: ${setup_file}" >&2
        if [ "${setup_file}" = "${ws_setup}" ]; then
            echo "       Build the workspace first:" >&2
            echo "         source /opt/ros/humble/setup.bash" >&2
            echo "         cd ${WS_ROOT} && colcon build --symlink-install" >&2
        fi
        exit 1
    fi
done

# Best-effort wait until the robot-facing interface has an IPv4 address.
# Empty GO2_NET_IFACE (set-but-empty) skips the wait; unset falls back to the default.
net_iface="${GO2_NET_IFACE-enP8p1s0}"
net_wait_sec="${GO2_NET_WAIT_SEC:-120}"
if [ -n "${net_iface}" ]; then
    if command -v ip >/dev/null 2>&1; then
        if ip -4 addr show dev "${net_iface}" 2>/dev/null | grep -q "inet "; then
            echo "INFO: ${net_iface} already has an IPv4 address"
        else
            echo "INFO: waiting up to ${net_wait_sec}s for ${net_iface} to get an IPv4 address"
            waited=0
            while [ "${waited}" -lt "${net_wait_sec}" ]; do
                waited=$((waited + 1))
                if ip -4 addr show dev "${net_iface}" 2>/dev/null | grep -q "inet "; then
                    echo "INFO: ${net_iface} got an IPv4 address after ${waited}s"
                    break
                fi
                if [ "${waited}" -ge "${net_wait_sec}" ]; then
                    echo "WARNING: ${net_iface} has no IPv4 after ${net_wait_sec}s; continuing anyway" >&2
                else
                    sleep 1
                fi
            done
        fi
    else
        echo "WARNING: 'ip' not found; skipping interface wait for ${net_iface}" >&2
    fi
fi

# shellcheck source=/dev/null
source "${ros_setup}"
# shellcheck source=/dev/null
source "${ws_setup}"

# Live logs in journald, no ANSI colors there.
export PYTHONUNBUFFERED=1
export RCUTILS_COLORIZED_OUTPUT=0

launch_file="$1"
shift
# -n : deterministic non-interactive mode (no TTY under systemd); keeps SIGINT
#      forwarding to every child node on shutdown.
# -a : show all subprocess output (not only output='screen' nodes) so the whole
#      launch lands in journald.
exec ros2 launch -n -a go2_bringup "${launch_file}" "$@"
