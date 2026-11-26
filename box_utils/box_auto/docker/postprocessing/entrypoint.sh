#!/bin/bash
set -eo pipefail

# Bootstrap failures happen before the Python scripts can print their summary.
# Once exec succeeds, each script owns its status and exit code.
bootstrap_status() {
    local code=$?
    if (( code != 0 )); then
        local red='' reset=''
        if [[ -z "${NO_COLOR:-}" ]] && { [[ "${FORCE_COLOR:-}" == 1 ]] || { [[ -z "${FORCE_COLOR:-}" ]] && [[ -t 2 ]]; }; }; then
            red=$'\033[31m'
            reset=$'\033[0m'
        fi
        printf '%s[FAILED] postprocessing-startup%s: setup failed; exit=%s (see preceding error)\n' "$red" "$reset" "$code" >&2
    fi
}
trap bootstrap_status EXIT

# Source only ROS1. The selected stages require no catkin build or ROS master.
source /opt/ros/noetic/setup.bash
set -u

GT_REPO=/opt/grandtour_ws/src/grand_tour_box
export PYTHONPATH="$GT_REPO/box_utils/box_auto/python${PYTHONPATH:+:$PYTHONPATH}"
# mcap_to_rosbag.py looks up the existing HDR CameraInfo YAML via rospkg.
export ROS_PACKAGE_PATH="$GT_REPO/box_calibration/box_calibration${ROS_PACKAGE_PATH:+:$ROS_PACKAGE_PATH}"

if [[ $# -eq 0 ]]; then
    echo 'Select a processing service: hdr_convert, merge_mission or hdr_process.' >&2
    exit 2
fi
if [[ ! -d "$MISSION_DATA" || ! -r "$MISSION_DATA" || ! -w "$MISSION_DATA" ]]; then
    echo 'MISSION_DATA must be an existing readable/writable working copy.' >&2
    exit 2
fi

# MCAP inventory/metadata checks live in the converter, covering direct CLI use too.
exec "$@"
