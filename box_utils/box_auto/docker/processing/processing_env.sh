# Environment of the processing stages; sourced by the processing and the explorer entrypoints.
# The host's built catkin workspace (GT_WS) is mounted read-only at its host path so its absolute paths stay valid.
# ROS setup scripts parse the positional arguments (a stage's --help would break them): source them without.
_gt_arguments=("$@")
set --
source /opt/ros/noetic/setup.bash
source "${GT_WS:?Set GT_WS to the host catkin workspace}/devel/setup.bash"
set -- "${_gt_arguments[@]}"
unset _gt_arguments
# This checkout is the workspace's own src/grand_tour_box: one copy of the code for scripts, launch files and nodes.
export PYTHONPATH="$GT_WS/src/grand_tour_box/box_utils/box_auto/python:$GT_WS/src/grand_tour_box/box_utils/boxi:/opt/pyzed${PYTHONPATH:+:$PYTHONPATH}"
# Host-built libraries (PCL), the ZED SDK, TensorRT (the SDK's neural depth) and CUDA, as on the host.
export LD_LIBRARY_PATH="/host/usr_local_lib:/usr/local/zed/lib:/usr/local/tensorrt/lib:/usr/local/cuda/lib64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
# No network: the container's hostname does not resolve, so ROS nodes and masters talk over loopback.
export ROS_HOSTNAME="${ROS_HOSTNAME:-localhost}" ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11311}"
