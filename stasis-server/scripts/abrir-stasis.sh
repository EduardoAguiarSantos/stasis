#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"

OS_NAME="$(uname -s)"
if [ "$OS_NAME" = "Darwin" ]; then
  NATIVES_REL="natives/mac"
  export DYLD_LIBRARY_PATH="$PWD/$NATIVES_REL${DYLD_LIBRARY_PATH:+:$DYLD_LIBRARY_PATH}"
else
  NATIVES_REL="natives/linux"
  export LD_LIBRARY_PATH="$PWD/$NATIVES_REL${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi

export JAVA_OPTS="${JAVA_OPTS:-} -Djava.library.path=$NATIVES_REL"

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