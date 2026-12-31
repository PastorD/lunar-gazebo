# syntax=docker/dockerfile:1
ARG ROS_DISTRO=lyrical
FROM ros:${ROS_DISTRO}-ros-core AS runtime
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN --mount=type=bind,source=docker/install-deps.sh,target=/tmp/deps.sh \
    bash /tmp/deps.sh runtime

FROM runtime AS builder
COPY --from=ghcr.io/astral-sh/uv:0.13.15 /uv /usr/local/bin/uv
RUN --mount=type=bind,source=docker/install-deps.sh,target=/tmp/deps.sh \
    bash /tmp/deps.sh build
WORKDIR /workspace
COPY . src/lunar_gazebo
ENV UV_PYTHON=/usr/bin/python3 UV_PYTHON_DOWNLOADS=never
RUN --mount=type=cache,target=/root/.cache/uv \
    source "/opt/ros/$ROS_DISTRO/setup.bash" && \
    colcon build --merge-install --install-base /opt/lunar --packages-select lunar_gazebo \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DLUNAR_BUILD_ROS=ON

FROM runtime AS simulator
ARG REVISION=local
LABEL org.opencontainers.image.title="Lunar Gazebo" \
      org.opencontainers.image.source="https://github.com/PastorD/lunar-gazebo" \
      org.opencontainers.image.revision="${REVISION}" \
      org.opencontainers.image.licenses="Apache-2.0"
COPY --from=builder /opt/lunar /opt/lunar
COPY --chmod=755 docker/entrypoint.sh /entrypoint.sh
RUN useradd --uid 10001 --create-home --shell /bin/bash lunar && \
    install -d -o lunar -g lunar /work
USER lunar
WORKDIR /work
# Gazebo Transport uses USER to choose the same partition in every process.
# A bind mount can run with a numeric host UID absent from the container passwd file.
ENV HOME=/home/lunar USER=lunar
ENTRYPOINT ["/usr/bin/tini","-g","--","/entrypoint.sh"]
CMD ["ros2","launch","lunar_gazebo","simulation.launch.py","headless:=true","quality:=fast","out:=/work/output"]
