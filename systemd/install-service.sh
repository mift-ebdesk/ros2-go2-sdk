#!/bin/bash
# Installs the Go2 autostart systemd services for this workspace.
#
# Usage:
#   sudo ./systemd/install-service.sh [name...]   install + enable at boot + start
#   ./systemd/install-service.sh -h               show this help
#
# Without arguments, defaults to go2-remote-elrs.
# For each <name>, expects <name>.service (and optional <name>.env) next to
# this script. Services are mutually exclusive modes: enable exactly one.
#
# Reinstalling never overwrites /etc/default/<name>, so machine-local
# configuration survives upgrades.
#
# To remove a service: sudo ./systemd/uninstall-service.sh [name...] [--purge]
#
# Exit codes: 0 installed | 1 precondition failed or service failed to start
#             | 2 usage.

set -eo pipefail

SERVICE_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
WS_ROOT="$(cd "${SERVICE_DIR}/.." && pwd)"
DEFAULT_SERVICE="go2-remote-elrs"

usage() {
    cat <<'EOF'
install-service.sh - install a Go2 autostart service (systemd) for this workspace

Usage:
  sudo ./systemd/install-service.sh [name...]      default name: go2-remote-elrs

Per <name> (expects <name>.service, optional <name>.env, next to this script):
  1. render @WS_ROOT@ in <name>.service -> /etc/systemd/system/<name>.service
  2. seed /etc/default/<name> from <name>.env (only when absent)
  3. systemctl daemon-reload, then enable --now (start at boot, start now)

Uninstall: sudo ./systemd/uninstall-service.sh [name...] [--purge]
Exit codes: 0 installed | 1 precondition failed or failed to start | 2 usage
EOF
}

die() {
    echo "ERROR: $*" >&2
    exit 1
}

# A name becomes part of file paths and a unit name: keep it to one plain word.
valid_name() {
    case "$1" in
        ''|.*|*[!A-Za-z0-9._-]*) return 1 ;;
        *) return 0 ;;
    esac
}

# Escape the workspace path for use in the sed replacement (& and | are special).
sed_escape() {
    printf '%s' "$1" | sed -e 's/[\\|&]/\\&/g'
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

    sed "s|@WS_ROOT@|$(sed_escape "${WS_ROOT}")|g" "${unit_src}" > "${unit_dst}"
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

# ---- arguments ---------------------------------------------------------------
services=()
for arg in "$@"; do
    case "${arg}" in
        -h|--help) usage; exit 0 ;;
        -*) echo "ERROR: unknown option: ${arg}" >&2; usage >&2; exit 2 ;;
        *) services+=("${arg}") ;;
    esac
done
[ "${#services[@]}" -gt 0 ] || services=("${DEFAULT_SERVICE}")

for name in "${services[@]}"; do
    if ! valid_name "${name}"; then
        echo "ERROR: invalid service name: ${name} (letters, digits, '.', '_', '-')" >&2
        exit 2
    fi
done

require_preconditions
for name in "${services[@]}"; do
    install_service "${name}"
done
