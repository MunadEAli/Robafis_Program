#!/bin/zsh
cd -- "${0:A:h}" || exit 1
exec "$HOME/miniconda3/envs/ROBAFIS/bin/python" governor.py "$@"
