#!/usr/bin/env bash
set -eu
root="$(cd "$(dirname "$0")" && pwd)"
python=python3
if [[ -x "$root/.venv/bin/python" ]]; then
    python="$root/.venv/bin/python"
fi
exec "$python" "$root/studio/motion_studio.py" "$@"
