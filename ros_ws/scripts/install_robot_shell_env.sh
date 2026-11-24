#!/usr/bin/env bash
# Configure interactive Bash startup; never launch ROS nodes or robot motion.
set -euo pipefail
robot_shell_ws="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
robot_shell_rc="$HOME/.bashrc"
robot_shell_action=install

usage() {
  echo 'Usage: bash scripts/install_robot_shell_env.sh [--remove] [--bashrc FILE]'
  echo 'Automatically source this workspace in new Bash terminals.'
  echo 'Run as the normal login user, without sudo. Existing configuration is preserved.'
  echo '--remove removes only the block managed by this script.'
}
while [[ $# -gt 0 ]]; do
  case "$1" in
    --remove) robot_shell_action=remove; shift ;;
    --bashrc)
      [[ $# -ge 2 ]] || { usage >&2; exit 2; }
      robot_shell_rc="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
done
if [[ "$EUID" -eq 0 ]]; then
  echo 'Run this script as the desktop/login user without sudo, so it updates the correct .bashrc.' >&2
  exit 1
fi
if [[ "$robot_shell_action" == install && ! -f "$robot_shell_ws/scripts/robot_env.bash" ]]; then
  echo "Workspace environment script is missing: $robot_shell_ws/scripts/robot_env.bash" >&2
  exit 1
fi
/usr/bin/python3 - "$robot_shell_ws" "$robot_shell_rc" "$robot_shell_action" <<'PY'
from datetime import datetime, timezone
import os
from pathlib import Path
import shlex
import shutil
import stat
import sys
import tempfile

workspace, rc_arg, action = sys.argv[1:]
target = Path(rc_arg).expanduser().resolve()
start = '# >>> robot workspace environment >>>'
end = '# <<< robot workspace environment <<<'
original = target.read_text() if target.exists() else ''
lines = original.splitlines(keepends=True)
starts = [i for i, line in enumerate(lines) if line.rstrip('\r\n') == start]
ends = [i for i, line in enumerate(lines) if line.rstrip('\r\n') == end]
if starts or ends:
    if len(starts) != 1 or len(ends) != 1 or starts[0] >= ends[0]:
        raise SystemExit('Managed .bashrc markers are malformed; no changes made.')
    first, last = starts[0], ends[0]+1
else:
    first = last = len(lines)

if action == 'install':
    env = shlex.quote(str(Path(workspace)/'scripts/robot_env.bash'))
    block = f'{start}\nif [[ -f {env} ]]; then\n    source {env}\nfi\n{end}\n'
    if not starts and original and not original.endswith('\n'):
        block = '\n'+block
    updated = ''.join(lines[:first])+block+''.join(lines[last:])
else:
    updated = ''.join(lines[:first])+''.join(lines[last:])

if updated == original:
    print(f'Already configured; no changes: {target}' if action == 'install'
          else f'No managed startup block to remove: {target}')
    raise SystemExit(0)

target.parent.mkdir(parents=True, exist_ok=True)
if target.exists():
    suffix = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')
    backup = target.with_name(target.name+'.robot-env-backup.'+suffix)
    shutil.copy2(target, backup)
    print(f'Backup: {backup}')
    mode = stat.S_IMODE(target.stat().st_mode)
else:
    mode = 0o644
temporary = None
try:
    with tempfile.NamedTemporaryFile('w', dir=target.parent,
                                     prefix=target.name+'.robot-env-', delete=False) as stream:
        temporary = Path(stream.name)
        os.fchmod(stream.fileno(), mode)
        stream.write(updated)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, target)
finally:
    if temporary is not None:
        temporary.unlink(missing_ok=True)
print(f'Installed automatic workspace loading: {target}' if action == 'install'
      else f'Removed automatic workspace loading: {target}')
PY
if [[ "$robot_shell_action" == install ]]; then
  echo 'New Bash terminals will load ROS Jazzy and this workspace automatically.'
  echo 'For this terminal, run: source ~/.bashrc'
  echo 'No robot task or power-loss service was started.'
fi
