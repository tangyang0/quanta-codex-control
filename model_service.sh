#!/bin/bash
# Robot host only. No motion or controller access.
set -eu
cd "$(dirname "$0")"
container=$(.venv/bin/python - "${1:-status}" <<'PY'
from settings import profile, container
print(container(profile(name="desktop"), "tools"))
PY
)
case "${1:-status}" in
start)
    service=$(.venv/bin/python -c 'from settings import profile; from workcell import endpoint; print(endpoint(dict(profile(name="desktop"), desktop_workcell=True)))')
    docker exec -d "$container" bash -lc 'source /opt/xr/bot/setup.bash && exec python3 -u -c "$1" "$2" "$3" quanta_desktop_model_only >>/tmp/quanta_desktop_model.log 2>&1' probe "$(cat robot_sdk/model_service.py)" "$(cat config/workcell.local.json)" "$service"
    ;;
stop|status)
    docker exec "$container" bash -c '
    p=$(cat /tmp/quanta_desktop_model.pid 2>/dev/null)
    if [[ "$p" =~ ^[1-9][0-9]*$ ]] && [[ -r "/proc/$p/cmdline" ]] && [[ $(tr "\0" "\n" < "/proc/$p/cmdline" | tail -1) == quanta_desktop_model_only ]]; then
        if [[ "$1" == stop ]]; then kill -INT "$p"; else echo "ROS model process $p"; fi
    else echo "No running model process"; exit 1; fi' probe "$1"
    ;;
*) exit 2;;
esac
