#!/usr/bin/env bash
# Start the flow generator UI with the Firedrake environment.
# Set FIREDRAKE_VENV and PETSC_DIR (and PETSC_ARCH if needed) in the environment or in
# local.env next to this script (not tracked by git). An activated venv also works.
set -euo pipefail

HERE="$(dirname "$(readlink -f "$0")")"
if [ -f "$HERE/local.env" ]; then . "$HERE/local.env"; fi

: "${FIREDRAKE_VENV:=${VIRTUAL_ENV:-}}"
: "${PETSC_ARCH:=arch-firedrake-default}"
if [ -z "${FIREDRAKE_PYTHON:-}" ] && [ -z "$FIREDRAKE_VENV" ]; then
  echo "Set FIREDRAKE_VENV to your Firedrake virtual environment (see README.md)." >&2
  exit 1
fi

export PETSC_ARCH
if [ -n "${PETSC_DIR:-}" ]; then export PETSC_DIR; fi
export FIREDRAKE_PYTHON="${FIREDRAKE_PYTHON:-$FIREDRAKE_VENV/bin/python}"

exec "$FIREDRAKE_PYTHON" "$HERE/app.py" "$@"
