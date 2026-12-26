#!/bin/bash
# Installs the Go2 autostart systemd services for this workspace.
#
# Usage:
#   sudo ./systemd/install.sh [name...]      install + enable at boot + start
#   sudo ./systemd/install.sh uninstall [name...]
#                                            disable at boot + remove the unit
#
# Without arguments, defaults to go2-remote-elrs.
# For each <name>, expects <name>.service (and optional <name>.env) next to
# this script. Services are mutually exclusive modes: enable exactly one.
#
# Reinstalling never overwrites /etc/default/<name>, so machine-local
# configuration survives upgrades.

set -eo pipefail

SERVICE_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
WS_ROOT="$(cd "${SERVICE_DIR}/.." && pwd)"
DEFAULT_SERVICE="go2-remote-elrs"

die() {
    echo "ERROR: $*" >&2
    exit 1
}

require_preconditions() {
    [ "$(id -u)" -eq 0 ] || die "run with sudo (needs to write /etc/systemd/system)"
    [ -f /opt/ros/humble/setup.bash ] || die "/opt/ros/humble/setup.bash not found"
    [ -f "${WS_ROOT}/install/setup.bash" ] ||
        die "workspace not built: ${WS_ROOT}/install/setup.bash missing (run colcon build first)"
}

install_service() {
    local name="$1"
    local unit_src="${SERVICE_DIR}/${name}.service"
    local env_src="${SERVICE_DIR}/${name}.env"
    local unit_dst="/etc/systemd/system/${name}.service"
    local env_dst="/etc/default/${name}"

    [ -f "${unit_src}" ] || die "unit not found: ${unit_src}"

    sed "s|@WS_ROOT@|${WS_ROOT}|g" "${unit_src}" > "${unit_dst}"
    chmod 644 "${unit_dst}"

    # Never overwrite machine-local configuration on reinstall.
    if [ ! -f "${env_dst}" ] && [ -f "${env_src}" ]; then
        cp "${env_src}" "${env_dst}"
    fi

    systemctl daemon-reload
    systemctl enable --now "${name}" ||
        die "service ${name} failed to start; check: journalctl -u ${name}"

    # Modes are mutually exclusive; warn if another go2 mode is still enabled.
    local others
    others="$(systemctl list-unit-files 'go2-*.service' --no-legend 2>/dev/null |
        awk -v me="${name}.service" '$1 != me && $2 == "enabled" {print $1}' || true)"
    if [ -n "${others}" ]; then
        echo "WARNING: other go2 mode services are still enabled and will conflict at boot:" >&2
        echo "${others}" >&2
        echo "         disable with: sudo systemctl disable <unit>" >&2
    fi

    echo "Installed ${unit_dst}"
    echo "Config: ${env_dst}"
    echo "Logs:   journalctl -u ${name} -f"
    systemctl --no-pager --lines=0 status "${name}" || true
}

uninstall_service() {
    local name="$1"
    local unit_dst="/etc/systemd/system/${name}.service"
    local env_dst="/etc/default/${name}"

    if systemctl list-unit-files "${name}.service" --no-legend 2>/dev/null | grep -q .; then
        systemctl disable --now "${name}" || true
    fi
    rm -f "${unit_dst}"
    systemctl daemon-reload
    echo "Removed ${name} (kept ${env_dst}; delete it manually if unwanted)"
}

action="install"
services=()
for arg in "$@"; do
    if [ "${arg}" = "uninstall" ]; then
        action="uninstall"
    else
        services+=("${arg}")
    fi
done
if [ "${#services[@]}" -eq 0 ]; then
    services=("${DEFAULT_SERVICE}")
fi

if [ "${action}" = "uninstall" ]; then
    for name in "${services[@]}"; do
        uninstall_service "${name}"
    done
else
    require_preconditions
    for name in "${services[@]}"; do
        install_service "${name}"
    done
fi
