#!/usr/bin/env bash
# Compatibility entry in the independent optimized copy only.
set -euo pipefail
OPTIMIZED_PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec "$OPTIMIZED_PROJECT_ROOT/scripts/start_pcd_far_navigation_optimized.sh" "$@"
