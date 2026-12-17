#!/usr/bin/env bash
set -e
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${FM_REPO:-$here/..}"
export FM_REPO="$PWD"
export PYTHONDONTWRITEBYTECODE=1
source /opt/ros/lyrical/setup.bash
py="${FM_VENV_PY:-$HOME/fm_ws/venv/bin/python}"
if [ ! -x "$py" ]; then
    echo "FM_VENV_PY auf den Python-Interpreter des FM-Projekts setzen." >&2
    exit 1
fi
exec "$py" "$here/integration.py" "$@"
