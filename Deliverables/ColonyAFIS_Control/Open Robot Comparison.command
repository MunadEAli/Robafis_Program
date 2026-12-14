#!/bin/bash
cd -- "$(dirname -- "$0")" || exit 1
python="$HOME/miniconda3/envs/ROBAFIS/bin/python"
if [[ ! -x "$python" ]]; then
    echo "Install the project's ROBAFIS Python environment first."
    exit 1
fi
if [[ $# -eq 0 && -x ColonyAFIS.app/Contents/MacOS/ColonyAFIS ]]; then
    /usr/bin/open "$PWD/ColonyAFIS.app" && exit 0
fi
if [[ "${1:-}" == "--terminal" ]]; then shift; fi
exec "$python" -B bench_compare/launcher.py "$@"
