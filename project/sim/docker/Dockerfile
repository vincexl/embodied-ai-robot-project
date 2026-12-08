# Simulation image for the line-marking robot (SM-1).
# Claude-written, 2026-11-20. Based on module-6-gazebo-sim/docker/Dockerfile
# (ROS 2 Humble + Gazebo Fortress + ros_gz + noVNC desktop), plus everything the
# final system runs in simulation: the EKF and slam_toolbox (localization), the
# nav2 map server and AMCL (W3 fallback), RViz, ezdxf/FastAPI (W1 web service),
# and ROSA (W5). No OpenCV: W4 uses numpy only, and apt cv2 needs numpy 1.
#
# Build context is the repository root (see the `sim` service in docker-compose.yml):
#   docker compose build sim
FROM ros:humble

ENV DEBIAN_FRONTEND=noninteractive

# Gazebo Fortress and the ROS 2 <-> Gazebo packages, plus robot model tools
# (same layer as module 6, so Docker can reuse its cache)
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-ros-gz \
    ros-humble-xacro \
    ros-humble-robot-state-publisher \
    ros-humble-rqt-image-view \
    ros-humble-teleop-twist-keyboard \
    python3-pip \
    && rm -rf /var/lib/apt/lists/*

# Browser desktop: a virtual screen, a VNC server, noVNC, and a small window manager
RUN apt-get update && apt-get install -y --no-install-recommends \
    xvfb \
    x11vnc \
    novnc \
    python3-websockify \
    openbox \
    xterm \
    mesa-utils \
    libgl1-mesa-dri \
    && rm -rf /var/lib/apt/lists/*

# Final-system ROS packages: localization, the AMCL fallback, RViz, image tools
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-robot-localization \
    ros-humble-slam-toolbox \
    ros-humble-nav2-map-server \
    ros-humble-nav2-amcl \
    ros-humble-nav2-lifecycle-manager \
    ros-humble-rviz2 \
    ros-humble-tf-transformations \
    python3-pytest \
    python3-yaml \
    curl \
    && rm -rf /var/lib/apt/lists/*

# Window rules: Gazebo opens maximized; the camera viewer opens large and on top
RUN mkdir -p /root/.config/openbox \
    && sed -e 's#<applications>#&<application name="ign-gazebo-gui"><maximized>yes</maximized></application>#' \
           -e 's#<applications>#&<application name="rqt_image_view"><position force="yes"><x>40</x><y>60</y></position><size><width>680</width><height>540</height></size><layer>above</layer></application>#' \
       /etc/xdg/openbox/rc.xml > /root/.config/openbox/rc.xml

# Optional extra root certificates, same pattern as the root Dockerfile: if your
# antivirus intercepts HTTPS, put its root .crt files in a git-ignored certs/
# folder at the repository root. "Dockerfile" is listed so the COPY never matches
# zero files.
COPY Dockerfile certs* /tmp/extra-certs/
RUN find /tmp/extra-certs -name '*.crt' -exec cp {} /usr/local/share/ca-certificates/ \; \
    && update-ca-certificates && rm -rf /tmp/extra-certs
ENV PIP_CERT=/etc/ssl/certs/ca-certificates.crt \
    SSL_CERT_FILE=/etc/ssl/certs/ca-certificates.crt \
    REQUESTS_CA_BUNDLE=/etc/ssl/certs/ca-certificates.crt

# Python packages: the root Dockerfile's ROSA/MCP pins, plus the web service and tests.
# langchain-core is installed first from its wheel URL: behind an HTTPS-scanning antivirus,
# fetching its (large) PyPI index page during "docker build" failed every time with
# InvalidChunkLength. 0.3.86 satisfies the pin below and is what rosa-ws-ros2 has.
RUN python3 -m pip install --no-cache-dir --retries 10 \
    https://files.pythonhosted.org/packages/0c/93/ba19ca54701c6118e68f8785949b6c0eab1df3a5cfa5310508cc86877994/langchain_core-0.3.86-py3-none-any.whl
RUN python3 -m pip install --no-cache-dir --retries 10 --timeout 60 \
    ollama \
    'jpl-rosa>=1.0.10,<1.1' \
    'langchain-ollama<1.0' \
    'langchain-core>=0.3.52,<1.0' \
    'mcp>=1.2,<2' \
    'langchain-mcp-adapters==0.1.14' \
    ezdxf \
    'fastapi==0.162.5' \
    uvicorn \
    python-multipart \
    pillow \
    'matplotlib>=3.8' \
    'pytest>=7,<8'

# The walking-person mesh for Gazebo actors (SM-7), baked in so the simulation
# needs no internet. From Gazebo Fuel (OpenRobotics/actor, Apache-2.0).
RUN mkdir -p /opt/sim_models/actor \
    && curl -fsSL -o /opt/sim_models/actor/walk.dae \
       "https://fuel.gazebosim.org/1.0/Mingfei/models/actor/tip/files/meshes/walk.dae" \
    && curl -fsSL -o /opt/sim_models/actor/stand.dae \
       "https://fuel.gazebosim.org/1.0/Mingfei/models/actor/tip/files/meshes/stand.dae" \
    || echo "actor meshes not downloaded; persons fall back to a cylinder"

# Service types for /sim/insert_object and /sim/remove_object, built into an overlay
# that every shell sources: docker run (entrypoint), bash -l (profile.d) and
# interactive shells (bash.bashrc).
COPY project/sim/interfaces /opt/linemarker_ws/src
RUN . /opt/ros/humble/setup.sh \
    && cd /opt/linemarker_ws && colcon build --install-base /opt/linemarker_ws/install \
    && rm -rf build log \
    && printf 'source /opt/ros/humble/setup.bash\nsource /opt/linemarker_ws/install/setup.bash\n' \
       > /etc/profile.d/ros.sh \
    && sed -i 's#^exec "\$@"#source /opt/linemarker_ws/install/setup.bash --\nexec "$@"#' /ros_entrypoint.sh

# Start script for the browser desktop. sed removes Windows line endings.
COPY project/sim/docker/start-desktop.sh /usr/local/bin/start-desktop.sh
RUN sed -i 's/\r$//' /usr/local/bin/start-desktop.sh \
    && chmod +x /usr/local/bin/start-desktop.sh

RUN echo "source /opt/ros/humble/setup.bash" >> /etc/bash.bashrc \
    && echo "source /opt/linemarker_ws/install/setup.bash" >> /etc/bash.bashrc

ENV DISPLAY=:1 \
    LIBGL_ALWAYS_SOFTWARE=1 \
    QT_X11_NO_MITSHM=1

WORKDIR /workspace
CMD ["/usr/local/bin/start-desktop.sh"]
