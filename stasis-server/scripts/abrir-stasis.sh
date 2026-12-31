#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

MODE_ARG="${1:-}"
echo "Iniciando STASIS (${MODE_ARG:-modo REAL NT4})..."

(
  sleep 2
  if command -v xdg-open >/dev/null 2>&1; then
    xdg-open "http://localhost:5808" >/dev/null 2>&1 || true
  elif command -v open >/dev/null 2>&1; then
    open "http://localhost:5808" >/dev/null 2>&1 || true
  fi
) &

exec ./bin/stasis-server "$@"