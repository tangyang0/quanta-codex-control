#!/bin/bash
# Read-only from the operator's computer. Never start a live client here.
set -eu
cd "$(dirname "$0")"
photos=()
trial=0
scale=0
for arg in "$@"; do
    case "$arg" in
        --photos) photos=(--photos) ;;
        --trial) trial=1 ;;
        --scale) scale=1 ;;
        *) echo "Usage: ./desktop_check.sh [--photos] [--scale] [--trial]" >&2; exit 1 ;;
    esac
done

rc=0
.venv/bin/python desktop_preflight.py ${photos[@]+"${photos[@]}"} || rc=$?
case "$rc" in
    0|2|3) ;;
    *) exit "$rc" ;;
esac
if [ "$scale" = 1 ]; then
    .venv/bin/python desktop_scale.py
fi
if [ "$trial" = 1 ] && [ "$rc" != 3 ]; then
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
