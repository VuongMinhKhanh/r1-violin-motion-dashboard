#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

PORT="${R1_VIOLIN_PORT:-8791}"
VENV="$ROOT/.venv"
STAMP="$VENV/.install-stamp"
PROJECT_HASH="$(sha256sum pyproject.toml | cut -d' ' -f1)"

if [[ ! -x "$VENV/bin/python" ]]; then
  python3 -m venv "$VENV"
fi

# Install only on first launch or when packaging metadata changes.
if [[ ! -f "$STAMP" ]] || [[ "$(<"$STAMP")" != "$PROJECT_HASH" ]]; then
  "$VENV/bin/python" -m pip install --upgrade pip
  "$VENV/bin/python" -m pip install -e '.[test]'
  printf '%s\n' "$PROJECT_HASH" > "$STAMP"
fi

# Preserve the simulation safety gate on every launch.
"$VENV/bin/r1-violin-verify" --samples-per-segment 301

exec "$VENV/bin/r1-violin-dashboard" --port "$PORT"
