FROM ros:jazzy

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

ARG PX4_REF=5afe025b7354a6e8be0245a150bc21b22832b6e8
ARG PX4_BUILD_JOBS=2

ENV DEBIAN_FRONTEND=noninteractive \
    PX4_DIR=/opt/PX4-Autopilot \
    SIMULATOR_DIR=/opt/simulator \
    XDG_RUNTIME_DIR=/tmp/runtime-root \
    GZ_PARTITION=oulu-simulation

RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    curl \
    git \
    gnupg \
    sudo \
    tmux \
    util-linux \
    && rm -rf /var/lib/apt/lists/ \
    && install -d -m 0755 /etc/apt/keyrings \
    && curl -fsSL https://download.docker.com/linux/ubuntu/gpg | gpg --dearmor -o /etc/apt/keyrings/docker.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.gpg] https://download.docker.com/linux/ubuntu $(. /etc/os-release && echo "$VERSION_CODENAME") stable" > /etc/apt/sources.list.d/docker.list \
    && apt-get update \
    && apt-get install -y --no-install-recommends docker-cli \
    && rm -rf /var/lib/apt/lists/*

RUN install -d -m 0755 /etc/apt/keyrings \
    && curl -fsSL https://deb.nodesource.com/gpgkey/nodesource-repo.gpg.key \
        | gpg --dearmor -o /etc/apt/keyrings/nodesource.gpg \
    && echo "deb [signed-by=/etc/apt/keyrings/nodesource.gpg] https://deb.nodesource.com/node_22.x nodistro main" \
        > /etc/apt/sources.list.d/nodesource.list \
    && apt-get update \
    && apt-get install -y --no-install-recommends nodejs \
    && rm -rf /var/lib/apt/lists/*

RUN git init "$PX4_DIR" \
    && git -C "$PX4_DIR" remote add origin https://github.com/PX4/PX4-Autopilot.git \
    && git -C "$PX4_DIR" fetch --depth 1 origin "$PX4_REF" \
    && git -C "$PX4_DIR" checkout --detach FETCH_HEAD \
    && git -C "$PX4_DIR" submodule update --init --recursive --depth 1

RUN printf 'numpy<2\n' > /tmp/px4-pip-constraints.txt \
    && PIP_CONSTRAINT=/tmp/px4-pip-constraints.txt \
        RUNS_IN_DOCKER=true bash "$PX4_DIR/Tools/setup/ubuntu.sh" --no-nuttx --no-sim-tools \
    && rm /tmp/px4-pip-constraints.txt

RUN apt-get update && apt-get install -y --no-install-recommends \
    gstreamer1.0-libav \
    gstreamer1.0-plugins-bad \
    gstreamer1.0-plugins-base \
    gstreamer1.0-plugins-good \
    gstreamer1.0-plugins-ugly \
    gstreamer1.0-tools \
    libgstreamer1.0-dev \
    libgstreamer-plugins-base1.0-dev \
    python3-colcon-common-extensions \
    python3-gi \
    python3-numpy \
    python3-opencv \
    python3-venv \
    ros-jazzy-geometry-msgs \
    ros-jazzy-nav-msgs \
    ros-jazzy-ros-gz \
    ros-jazzy-ros-gz-bridge \
    ros-jazzy-ros-gz-sim \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/simulator

COPY px4-overrides/ /tmp/px4-overrides/
RUN cp -a /tmp/px4-overrides/. "$PX4_DIR/" \
    && rm -rf /tmp/px4-overrides \
    && source /opt/ros/jazzy/setup.bash \
    && cd "$PX4_DIR" \
    && make -j"$PX4_BUILD_JOBS" px4_sitl_default

COPY ros2_ws/src/gazebo-ros-actor-plugin/ /opt/simulator/ros2_ws/src/gazebo_ros_actor_plugin/
RUN source /opt/ros/jazzy/setup.bash \
    && cd /opt/simulator/ros2_ws \
    && colcon build --merge-install --packages-select gazebo_ros_actor_plugin --cmake-args -DCMAKE_BUILD_TYPE=Release

COPY assets/ /opt/simulator/assets/
COPY tools/ /opt/simulator/tools/

COPY apps/ /opt/simulator/apps/
COPY entrypoint-*.sh /opt/simulator/

RUN source /opt/ros/jazzy/setup.bash \
    && npm ci --prefix /opt/simulator/apps/location-emitter \
    && npm ci --prefix /opt/simulator/apps/drone-master \
    && npm ci --prefix /opt/simulator/apps/tile-provider \
    && python3 -m venv --system-site-packages /opt/simulator/apps/monitor/.venv \
    && /opt/simulator/apps/monitor/.venv/bin/pip install --no-cache-dir \
        -r /opt/simulator/apps/monitor/requirements.txt \
    && mkdir -p /tmp/runtime-root /var/log/oulu-simulation \
    && chmod 0700 /tmp/runtime-root \
    && chmod +x /opt/simulator/entrypoint-*.sh \
    && chmod +x /opt/simulator/apps/walker/entrypoint.sh \
    && chmod +x /opt/simulator/apps/super-mega-drone-rpg/entrypoint.sh


# Automatically source ROS 2 Jazzy in interactive Bash shells
RUN echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc

EXPOSE 8080/tcp

ENTRYPOINT ["/opt/simulator/entrypoint.sh"]
