#!/bin/bash
set -e
SIM_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export DIGUA_SIM_ORIGINAL_NAV=1
exec bash "$SIM_DIR/start.sh" "$@"
