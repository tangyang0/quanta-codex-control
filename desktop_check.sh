#!/bin/bash
# Read-only from the operator's computer. Never start a live client here.
set -eu
cd "$(dirname "$0")"
probe=()
trial=0
scale=0
for arg in "$@"; do
    case "$arg" in
        --photos) probe+=(--photos) ;;
        --verbose) probe+=(--verbose) ;;
        --trial) trial=1 ;;
        --scale) scale=1 ;;
        *) echo "Usage: ./desktop_check.sh [--photos] [--verbose] [--scale] [--trial]" >&2; exit 1 ;;
    esac
done

rc=0
if [ "$#" = 0 ] || [ "${#probe[@]}" -gt 0 ]; then
    .venv/bin/python desktop_preflight.py "${probe[@]}" || rc=$?
fi
if [ "$scale" = 1 ]; then
    .venv/bin/python desktop_scale.py
fi
if [ "$trial" = 1 ]; then
    robot=$(.venv/bin/python - <<'PY'
from settings import profile
import re
name=profile(name="desktop")["ssh_alias"]
if not re.fullmatch("[a-zA-Z0-9][a-zA-Z0-9._-]*",name):
    raise ValueError("Unexpected SSH alias")
print(name)
PY
)
    ssh -T -oStrictHostKeyChecking=yes -oBatchMode=yes -oConnectTimeout=7 "$robot" 'cd ~/quanta-codex-control && .venv/bin/python desktop_trial.py'
fi
exit "$rc"
