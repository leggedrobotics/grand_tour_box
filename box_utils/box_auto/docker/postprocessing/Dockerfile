ARG BASE_IMAGE=ros:noetic-ros-base-focal
FROM ${BASE_IMAGE}
USER root

# These three stages read bags directly. ROS2, GPU SDKs and a compiled robot
# workspace are not needed: rosbag reads custom ROS1 definitions from each bag,
# while rosbags converts MCAP using the embedded ROS2 definitions.
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pip \
    python3-opencv \
    python3-pil \
    python3-psutil \
    python3-rospkg \
    python3-yaml \
    ros-noetic-rosbag \
    ros-noetic-rospy \
    ros-noetic-sensor-msgs \
    && rm -rf /var/lib/apt/lists/*

COPY requirements.txt /opt/requirements-postprocessing.txt
# Keep pip compatible with Focal's Python 3.8.
RUN python3 -m pip install --no-cache-dir pip==24.3.1 \
    && python3 -m pip install --no-cache-dir -r /opt/requirements-postprocessing.txt

COPY entrypoint.sh /entrypoint_postprocessing.sh
ENTRYPOINT ["/bin/bash", "/entrypoint_postprocessing.sh"]
