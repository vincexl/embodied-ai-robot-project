# Base image: ROS 2 Humble on Ubuntu 22.04
# Use linux/arm64 for Apple Silicon Macs, linux/amd64 for Intel Macs and Windows
FROM ros:humble

# Install Python pip and ROS 2 Python client library
RUN apt-get update && apt-get install -y \
    python3-pip \
    ros-humble-rclpy \
    && rm -rf /var/lib/apt/lists/*

# Optional extra root certificates. If your network or antivirus intercepts HTTPS
# (pip fails with CERTIFICATE_VERIFY_FAILED), put its root .crt files in a local
# certs/ folder (git-ignored). Without that folder this step does nothing.
# "Dockerfile" is listed so the COPY never matches zero files.
COPY Dockerfile certs* /tmp/extra-certs/
RUN find /tmp/extra-certs -name '*.crt' -exec cp {} /usr/local/share/ca-certificates/ \; \
    && update-ca-certificates && rm -rf /tmp/extra-certs
ENV PIP_CERT=/etc/ssl/certs/ca-certificates.crt \
    SSL_CERT_FILE=/etc/ssl/certs/ca-certificates.crt \
    REQUESTS_CA_BUNDLE=/etc/ssl/certs/ca-certificates.crt

# Pre-install Python dependencies (used in the ROSA guide)
RUN pip3 install --no-cache-dir \
    ollama \
    'jpl-rosa>=1.0.10,<1.1' \
    'langchain-ollama<1.0' \
    'langchain-core>=0.3.52,<1.0' \
    'mcp>=1.2,<2' \
    ezdxf \
    'langchain-mcp-adapters==0.1.14'

# Final project localization (project/localization/): the EKF, and slam_toolbox,
# which matches each lidar scan against a map of the room
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-robot-localization \
    ros-humble-slam-toolbox \
    && rm -rf /var/lib/apt/lists/*

# Final system (2026-11-21, W2 folds in each workstream's DEPENDENCIES.md):
#   fastapi                  W1 floor-plan web service (project/floorplan/DEPENDENCIES.md)
#   matplotlib               W6 analysis figures
#   nav2 map server + AMCL   W3's localization fallback (decision D6)
# W4 needs nothing new (no OpenCV: apt's cv2 is built for numpy 1, the image has numpy 2).
# If pip fails here with InvalidChunkLength (HTTPS-scanning antivirus), build with
# DOCKER_BUILDKIT=0; see project/sim/README.md.
RUN pip3 install --no-cache-dir 'fastapi==0.162.5' 'matplotlib>=3.8'
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-nav2-map-server \
    ros-humble-nav2-amcl \
    ros-humble-nav2-lifecycle-manager \
    && rm -rf /var/lib/apt/lists/*

# Service types of the simulation's /sim/insert_object and /sim/remove_object, so the web
# service can call them (project/sim/interfaces/sim_interfaces, copied from W1's
# project/floorplan/interfaces)
COPY project/sim/interfaces /opt/linemarker_ws/src
RUN . /opt/ros/humble/setup.sh \
    && cd /opt/linemarker_ws && colcon build --install-base /opt/linemarker_ws/install \
    && rm -rf build log

# Source ROS 2 (and the overlay) automatically in every shell
RUN echo "source /opt/ros/humble/setup.bash" >> /etc/bash.bashrc \
    && echo "source /opt/linemarker_ws/install/setup.bash" >> /etc/bash.bashrc
ENV PYTHONPATH="/opt/linemarker_ws/install/sim_interfaces/local/lib/python3.10/dist-packages:/opt/ros/humble/lib/python3.10/dist-packages:/opt/ros/humble/local/lib/python3.10/dist-packages:${PYTHONPATH}"
ENV LD_LIBRARY_PATH="/opt/linemarker_ws/install/sim_interfaces/lib:/opt/ros/humble/lib:${LD_LIBRARY_PATH}"
ENV AMENT_PREFIX_PATH="/opt/linemarker_ws/install/sim_interfaces:/opt/ros/humble"

WORKDIR /workspace