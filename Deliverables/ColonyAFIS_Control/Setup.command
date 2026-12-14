#!/bin/bash
set -eu
cd -- "$(dirname -- "$0")"
python="$HOME/miniconda3/envs/ROBAFIS/bin/python"
if [[ ! -x "$python" ]]; then
    echo "Create the ROBAFIS environment first. See the repository README."
    exit 1
fi
"$python" -B - <<'PY'
from pathlib import Path
import sys, serial
for controller in Path("controllers").glob("*/"):
    if (controller / (controller.name + ".py")).exists():
        (controller / "runtime.ini").write_text(f"[python]\nCOMMAND = {sys.executable}\n")
PY
bash console/build.sh
echo 'Ready. Open ColonyAFIS.app in this folder.'
