#!/bin/bash
# Removes the Go2 autostart systemd services installed by install-service.sh.
#
# Usage:
#   sudo ./systemd/uninstall-service.sh [name...] [--purge]
#   ./systemd/uninstall-service.sh -h
#
# Without arguments, defaults to go2-remote-elrs.
#
# Per <name>: disables the service at boot, stops it, removes
# /etc/systemd/system/<name>.service and reloads systemd. Only units in
# /etc/systemd/system are touched; the workspace and its unit templates stay.
#
# /etc/default/<name> (machine-local configuration) is kept so that a
# reinstall finds it again; --purge deletes it as well.
#
# Exit codes: 0 removed or not installed | 1 not root | 2 usage.

set -eo pipefail

DEFAULT_SERVICE="go2-remote-elrs"

usage() {
    cat <<'EOF'
uninstall-service.sh - remove a Go2 autostart service (systemd) of this workspace

Usage:
  sudo ./systemd/uninstall-service.sh [name...] [--purge]
                                                default name: go2-remote-elrs

Per <name>:
  1. systemctl disable --now (no start at boot, stop now)
  2. remove /etc/systemd/system/<name>.service, then systemctl daemon-reload
  3. keep /etc/default/<name> (machine-local config) unless --purge is given

The workspace itself is never touched.
Exit codes: 0 removed or not installed | 1 not root | 2 usage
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

uninstall_service() {
    local name="$1"
    local purge="$2"
    local unit_dst="/etc/systemd/system/${name}.service"
    local env_dst="/etc/default/${name}"

    if [ -f "${unit_dst}" ]; then
        systemctl disable --now "${name}" 2>/dev/null || true
        systemctl reset-failed "${name}" 2>/dev/null || true
        rm -f "${unit_dst}"
        systemctl daemon-reload
        echo "Removed ${unit_dst}"
    else
        echo "Not installed: ${unit_dst}"
    fi

    if [ "${purge}" = 1 ]; then
        if [ -f "${env_dst}" ]; then
            rm -f "${env_dst}"
            echo "Removed ${env_dst}"
        fi
    elif [ -f "${env_dst}" ]; then
        echo "Kept ${env_dst} (machine-local config; --purge removes it)"
    fi
}

# ---- arguments ---------------------------------------------------------------
services=()
purge=0
for arg in "$@"; do
    case "${arg}" in
        -h|--help) usage; exit 0 ;;
        --purge) purge=1 ;;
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

[ "$(id -u)" -eq 0 ] || die "run with sudo (needs to write /etc/systemd/system)"

for name in "${services[@]}"; do
    uninstall_service "${name}" "${purge}"
done
