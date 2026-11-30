#!/usr/bin/env bash
set -e
CAPO_INTERACTIVE_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Match Tk's X11 window backend when XWayland is available. Users can override.
if [[ -n "${DISPLAY:-}" ]]; then
  export PYGLFW_LIBRARY_VARIANT="${PYGLFW_LIBRARY_VARIANT:-x11}"
fi
exec "$CAPO_INTERACTIVE_REPO/scripts/run_marsdog_sim.sh" --scenario teleop "$@"
