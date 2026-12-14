#!/bin/bash
set -e
cd -- "$(dirname -- "$0")"

python="$HOME/miniconda3/envs/ROBAFIS/bin/python"
webots="/Applications/Webots R2025b.app"

if [[ ! -x "$python" || ! -d "$webots" ]]; then
    printf 'The simulation requires %s and %s. See the README for setup.\n' "$python" "$webots" >&2
    exit 1
fi

case "${1:-}" in
    ""|--manual)
        export COLONY_DECEMBER_MODE=demo
        [[ "${1:-}" == "--manual" ]] && COLONY_DECEMBER_MODE=manual
        echo "Opening the December chassis in $COLONY_DECEMBER_MODE mode."
        exec "$webots/Contents/MacOS/webots" --mode=realtime --stdout --stderr "$PWD/worlds/current_robot.wbt"
        ;;
esac

port=$("$python" - <<'PY'
import socket

with socket.socket() as listener:
    listener.bind(("127.0.0.1", 0))
    print(listener.getsockname()[1])
PY
)
run_directory=$(mktemp -d "${TMPDIR:-/tmp}/colonyafis-simulation.XXXXXX")
if [[ "$1" == "--governor" ]]; then
    COLONY_DECEMBER_MODE=governor COLONY_DECEMBER_PORT="$port" "$webots/Contents/MacOS/webots" --mode=realtime --stdout --stderr "$PWD/worlds/current_robot.wbt" &
    exec "./Open Governor.command" --self-test y-first --port "$port" --record "$run_directory/governor.jsonl" --supervised
fi
case "${1:-}" in
    --legacy) case_name=self-test; mode=() ;;
    --match) case_name=match; mode=(--supervised) ;;
    *) printf 'Usage: %s [--manual | --governor | --legacy | --match]\n' "$0" >&2; exit 2 ;;
esac
world=$("$python" -B trial.py "$case_name" --placement y-first --port "$port" \
    --visual-directory "$run_directory/project")

printf 'Opening %s. Click Start in the Governor when it shows Idle.\n' "$case_name"
printf 'Simulation folder: %s\nGovernor port: %s\n' "$run_directory" "$port"
/usr/bin/open -n -a "$webots" --args --mode=realtime "$world"
exec "./Open Governor.command" --self-test y-first --port "$port" --record "$run_directory/governor.jsonl" "${mode[@]}"
