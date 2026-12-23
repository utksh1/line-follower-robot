#!/bin/sh
set -eu
DIR="$(cd "$(dirname "$0")" && pwd)"
PY="${PYTHON_BIN:-/opt/homebrew/bin/python3}"
if [ ! -x "$PY" ]; then
  PY="$(command -v python3)"
fi
echo "Starting Line Follower Dashboard at http://127.0.0.1:8765 ..."
exec "$PY" "$DIR/server.py" "$@"
