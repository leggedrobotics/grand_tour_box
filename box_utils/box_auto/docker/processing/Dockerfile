FROM grandtour-postprocessing:local
USER root

# Every RAW-to-release stage. The compiled applications (Hesai driver, DLIO, lidar filter, undistortion, TF processor,
# Velodyne, NovAtel replay, ZED wrapper), the ZED SDK with CUDA, and the anonymization environment are not rebuilt or
# copied here: the processing service mounts the host's built copies read-only at their host paths. This image adds
# only the runtime they were built against: GCC 13's libstdc++ (ubuntu-toolchain-r, as on the host) and the few
# libraries and ROS packages missing from the base image.
RUN apt-get update && apt-get install -y --no-install-recommends gnupg software-properties-common \
    && add-apt-repository -y ppa:ubuntu-toolchain-r/test \
    && apt-get update && apt-get install -y --no-install-recommends \
       libstdc++6 \
       libgoogle-glog0v5 libc++1-10 libc++abi1-10 libomp5-10 liblua5.2-0 \
       ros-noetic-tf ros-noetic-tf2-ros ros-noetic-tf2-sensor-msgs ros-noetic-nodelet ros-noetic-cv-bridge \
       ros-noetic-image-transport ros-noetic-robot-state-publisher \
    && rm -rf /var/lib/apt/lists/*
# The host's versions (Focal's apt matplotlib 3.1 lacks colormaps the review plots use; folium and gpxpy for the
# overview stage's GNSS map).
RUN python3 -m pip install --no-cache-dir matplotlib==3.7.5 scipy==1.10.1 pandas==2.0.3 colorlog==6.9.0 folium==0.18.0 \
    gpxpy==1.6.2

COPY processing_env.sh /processing_env.sh
COPY entrypoint.sh /entrypoint_processing.sh
ENTRYPOINT ["/bin/bash", "/entrypoint_processing.sh"]
