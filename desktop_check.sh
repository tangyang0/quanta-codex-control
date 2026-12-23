#!/bin/bash
# Read-only from the operator's computer. Never start a live client here.
set -eu
cd "$(dirname "$0")"
case "${1:-}" in
  ""|--scale) ;;
  *) echo "Usage: ./desktop_check.sh [--scale]" >&2; exit 1 ;;
esac
robot=$(.venv/bin/python - <<'PY'
from settings import profile
import re
name=profile(name="desktop")["ssh_alias"]
if not re.fullmatch("[a-zA-Z0-9][a-zA-Z0-9._-]*",name):
    raise ValueError("Unexpected SSH alias")
print(name)
PY
)
rc=0
.venv/bin/python desktop_preflight.py --photos || rc=$?
case "$rc" in
    0|2)
        ssh -T -oStrictHostKeyChecking=yes -oBatchMode=yes -oConnectTimeout=7 "$robot" 'cd ~/quanta-codex-control && .venv/bin/python desktop_trial.py'
        ;;
    3) echo "工位检查未通过，跳过路径演练。" ;;
    *) exit "$rc" ;;
esac
if [ "${1:-}" = --scale ]; then
    .venv/bin/python desktop_scale.py
fi
exit "$rc"
