#!/bin/bash
set -eo pipefail

bootstrap_status() {
    local code=$?
    if (( code != 0 )); then
        printf '[FAILED] processing-startup: setup failed; exit=%s (see preceding error)\n' "$code" >&2
    fi
}
trap bootstrap_status EXIT

source /processing_env.sh
set -u

if [[ $# -eq 0 ]]; then
    echo 'Select a processing stage.' >&2
    exit 2
fi
if [[ ! -d "$MISSION_DATA" || ! -r "$MISSION_DATA" || ! -w "$MISSION_DATA" ]]; then
    echo 'MISSION_DATA must be an existing readable/writable working copy.' >&2
    exit 2
fi
exec "$@"
