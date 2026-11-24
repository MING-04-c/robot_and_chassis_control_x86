#!/usr/bin/env bash
# Configure the caller's Bash environment and install the UPS and CAN services.
set -euo pipefail

usage() {
  echo 'Usage: bash scripts/install_robot_autostart.sh [--start]'
  echo 'Run as the login user. The script uses sudo for the UPS and CAN services.'
  echo 'Default: enable UPS and CAN for the next boot. --start also activates them now.'
}

start_now=false
case "${1:-}" in
  -h|--help) usage; exit 0 ;;
  --start) start_now=true; shift ;;
esac
if (( $# != 0 )); then
  usage >&2
  exit 2
fi
if (( EUID == 0 )); then
  echo 'Run without sudo so the correct user .bashrc is configured.' >&2
  exit 1
fi

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
login_user="$(id -un)"
installer="$workspace/src/power_loss_protection/install_autostart.sh"
shell_installer="$workspace/scripts/install_robot_shell_env.sh"
can_installer="$workspace/scripts/install_can_service.sh"
for script in "$installer" "$shell_installer" "$can_installer"; do
  if [[ ! -f "$script" ]]; then
    echo "Missing installer: $script" >&2
    exit 1
  fi
done

sudo /usr/bin/bash "$installer" --user "$login_user" --workspace "$workspace"
/usr/bin/bash "$shell_installer"
install -Dm644 "$workspace/src/power_loss_protection/ups-dashboard.desktop" \
  "${XDG_DATA_HOME:-$HOME/.local/share}/applications/ups-dashboard.desktop"
if "$start_now"; then
  echo 'Starting the UPS dashboard with automatic shutdown shielded.'
  sudo /usr/bin/systemctl restart power-loss-protection.service
  sudo /usr/bin/bash "$can_installer"
else
  sudo /usr/bin/bash "$can_installer" --enable-only
fi
