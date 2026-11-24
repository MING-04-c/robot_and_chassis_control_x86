#!/usr/bin/env bash
# Install the formal guard for Ubuntu 24.04. No downloads are required.
set -euo pipefail

protection_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
start_now=false
with_robot=false
ros_user_override=''
ros_workspace_override=''
usage() {
  echo 'Usage: sudo bash install_autostart.sh [--start] [--with-robot-service] [--user LOGIN] [--workspace PATH]'
  echo '  Default: install and enable power loss protection for the next boot.'
  echo '  --start: start or restart the local UPS dashboard now; automatic shutdown starts shielded.'
  echo '  --with-robot-service: also install the optional managed ROS unit; do not start/enable ROS.'
  echo '  User/workspace are auto-detected; --user/--workspace override them explicitly.'
  echo '  Existing settings are preserved; missing local user/workspace are repaired with a backup.'
}
while [[ $# -gt 0 ]]; do
  case "$1" in
    --start) start_now=true; shift ;;
    --with-robot-service) with_robot=true; shift ;;
    --user)
      [[ $# -ge 2 && -n "$2" ]] || { usage >&2; exit 2; }
      ros_user_override="$2"; shift 2 ;;
    --workspace)
      [[ $# -ge 2 && "$2" == /* ]] || { echo '--workspace requires an absolute path' >&2; exit 2; }
      ros_workspace_override="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
done
if [[ "$EUID" -ne 0 ]]; then
  echo 'Please run this installer with sudo.' >&2
  exit 1
fi
if [[ ! -d /run/systemd/system ]]; then
  echo 'This installer requires Ubuntu booted with systemd, not a container/chroot.' >&2
  exit 1
fi
source /etc/os-release
if [[ "${ID:-}" != ubuntu || "${VERSION_ID:-}" != 24.04 ]]; then
  echo 'This installer targets Ubuntu 24.04 LTS.' >&2
  exit 1
fi
for executable in /usr/bin/python3 /usr/bin/systemctl /usr/bin/install /usr/bin/flock; do
  [[ -x "$executable" ]] || { echo "Missing required tool: $executable" >&2; exit 1; }
done
exec 9>/run/power-loss-protection-install.lock
/usr/bin/flock -n 9 || { echo 'Another installer is running.' >&2; exit 1; }

config_path=/etc/power-loss-protection/config.json
selected_config="$config_path"
if [[ ! -e "$config_path" ]]; then
  selected_config="$protection_dir/config.json"
fi
staged_config="$(mktemp /tmp/power-loss-protection-config.XXXXXX)"
trap 'rm -f -- "$staged_config"' EXIT

# All preflight checks precede installation. This only parses local config;
# it does not connect to UPS, start ROS or invoke the monitor.
/usr/bin/python3 - "$protection_dir" "$selected_config" "$with_robot" "$staged_config" \
  "$ros_user_override" "$ros_workspace_override" <<'PY'
import json
from pathlib import Path
import pwd
import sys
sys.path.insert(0, sys.argv[1])
from power_loss_protection import load_config
from local_config import resolve_local_config
original = json.loads(Path(sys.argv[2]).read_text())
resolved = resolve_local_config(original, sys.argv[1], sys.argv[5], sys.argv[6], repair_invalid=True)
Path(sys.argv[4]).write_text(json.dumps(resolved, indent=2, ensure_ascii=False)+'\n')
c = load_config(sys.argv[4])
if 'confirm_seconds' not in resolved:
    resolved['confirm_seconds'] = c['confirm_seconds']
    Path(sys.argv[4]).write_text(json.dumps(resolved, indent=2, ensure_ascii=False)+'\n')
if c['mode'] != 'armed':
    raise SystemExit('Autostart requires mode=armed in the selected config.')
pwd.getpwnam(c['robot_user'])
workspace = Path(c['workspace'])
if not (workspace/'scripts/robot_env.bash').is_file():
    raise SystemExit(f'Workspace environment script is missing: {workspace}')
if not Path('/opt/ros/jazzy/setup.bash').is_file():
    raise SystemExit('ROS 2 Jazzy is missing; deploy the ROS environment first.')
if not (workspace/'install/setup.bash').is_file():
    raise SystemExit('Build the ROS workspace before installing shutdown integration.')
if sys.argv[3] == 'true':
    if c['robot_service'] != 'robot-control.service':
        raise SystemExit('--with-robot-service requires robot_service=robot-control.service.')
    if any('\n' in c[key] or '\r' in c[key] for key in ('robot_user', 'workspace')):
        raise SystemExit('Unit values cannot contain newlines.')
print(f"Configuration: {sys.argv[2]}")
print(f"UPS: {c['host']}:{c['port']}; poll={c['poll_seconds']}s; shutdown confirmation={c['confirm_seconds']}s")
print(f"ROS user: {c['robot_user']}; workspace: {workspace}")
for key in ('robot_user', 'workspace'):
    if original.get(key) != c[key]:
        print(f"Resolved {key}: {original.get(key)} -> {c[key]}")
PY

for filename in modbus.py local_config.py power_loss_protection.py ros_stop.py dashboard.py dashboard.html run_power_loss_protection.sh \
                systemd/power-loss-protection.service; do
  [[ -f "$protection_dir/$filename" ]] || { echo "Missing source: $filename" >&2; exit 1; }
done
if "$with_robot"; then
  [[ -f "$protection_dir/systemd/robot-control.service" ]] || exit 1
fi

/usr/bin/install -d -m 755 /opt/power-loss-protection /etc/power-loss-protection
/usr/bin/install -m 644 "$protection_dir/modbus.py" "$protection_dir/local_config.py" "$protection_dir/power_loss_protection.py" \
  "$protection_dir/ros_stop.py" "$protection_dir/dashboard.py" "$protection_dir/dashboard.html" /opt/power-loss-protection/
/usr/bin/install -m 755 "$protection_dir/run_power_loss_protection.sh" /opt/power-loss-protection/
if [[ ! -e "$config_path" ]] || ! cmp -s -- "$staged_config" "$config_path"; then
  if [[ -e "$config_path" ]]; then
    config_backup="$(mktemp "$config_path.backup.XXXXXX")"
    cp -p -- "$config_path" "$config_backup"
    echo "Configuration backup: $config_backup"
  fi
  /usr/bin/install -m 644 "$staged_config" "$config_path"
else
  echo "Preserved existing configuration: $config_path"
fi
/usr/bin/install -m 644 "$protection_dir/systemd/power-loss-protection.service" \
  /etc/systemd/system/power-loss-protection.service

if "$with_robot"; then
  if [[ -e /etc/systemd/system/robot-control.service ]]; then
    echo 'Preserved existing /etc/systemd/system/robot-control.service'
  else
    # Generate only the optional ROS unit, adapting username/workspace/timeout
    # to the selected on-site config rather than hardcoding a different PC.
    /usr/bin/python3 - "$config_path" "$protection_dir/systemd/robot-control.service" <<'PY'
import json
from pathlib import Path
import sys
c = json.loads(Path(sys.argv[1]).read_text())
text = Path(sys.argv[2]).read_text()
for key, value in [('User', c['robot_user']), ('WorkingDirectory', c['workspace']),
                   ('TimeoutStopSec', str(c['process_stop_seconds']))]:
    # Quote literal paths for systemd's unit parser, not a shell.
    if key == 'WorkingDirectory':
        value = '"' + value.replace('\\', '\\\\').replace('"', '\\"') + '"'
    value = value.replace('%', '%%')
    text = '\n'.join(key+'='+value if line.startswith(key+'=') else line
                     for line in text.split('\n'))
target = Path('/etc/systemd/system/robot-control.service')
with target.open('x') as stream:
    stream.write(text)
target.chmod(0o644)
PY
  fi
fi

/usr/bin/systemctl daemon-reload
/usr/bin/systemctl enable power-loss-protection.service
echo 'Power loss protection is enabled for every boot. No login or terminal is required.'
if "$start_now"; then
  echo 'Starting the UPS dashboard with automatic shutdown shielded. Exit any foreground UPS monitor first.'
  /usr/bin/systemctl restart power-loss-protection.service
else
  echo 'The service was not started/restarted by this installer.'
  echo 'To activate now: sudo systemctl start power-loss-protection.service'
fi
echo 'Local dashboard: http://127.0.0.1:8765/'
echo 'Status: sudo systemctl status power-loss-protection.service --no-pager'
echo 'Logs:   journalctl -u power-loss-protection.service -f'
echo 'Disable autostart and stop: sudo systemctl disable --now power-loss-protection.service'
