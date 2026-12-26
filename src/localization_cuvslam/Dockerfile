# syntax=docker/dockerfile:1.4
#
# localization_cuvslam — stereo visual odometry on NVIDIA cuVSLAM + robot_localization EKF
#
# cuVSLAM and the CUDA libraries are downloaded from NVIDIA during the build;
# this repository holds none of them. NVIDIA's terms apply to both: see
# /opt/cuvslam/LICENSE in the image, and the CUDA Toolkit EULA.
#
#   amd64: desktop with an NVIDIA GPU
#   arm64: Jetson Orin with JetPack 6 (L4T r36.4)

FROM ros:jazzy-ros-base

ARG TARGETARCH
ARG ROS_DISTRO=jazzy
ARG USERNAME=ubuntu
ARG USER_UID=1000
ARG USER_GID=$USER_UID

ENV DEBIAN_FRONTEND=noninteractive \
    TZ=UTC \
    ROS_DISTRO=${ROS_DISTRO}

# ── ROS 2 packages ───────────────────────────────────────────────────────
# The cache mounts keep the package lists out of the image.
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt/lists,sharing=locked \
    apt update && apt install -y --no-install-recommends \
      sudo curl ca-certificates build-essential cmake \
      libopencv-dev libeigen3-dev \
      ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
      ros-${ROS_DISTRO}-cv-bridge \
      ros-${ROS_DISTRO}-message-filters \
      ros-${ROS_DISTRO}-tf2-ros \
      ros-${ROS_DISTRO}-tf2-eigen \
      ros-${ROS_DISTRO}-robot-localization

# ── The CUDA 12.6 libraries cuVSLAM links ────────────────────────────────
# Both NVIDIA repositories carry the same versions. The Jetson one is needed
# on arm64: the ordinary arm64 packages are for servers, not for Tegra.
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt/lists,sharing=locked \
    set -eu; \
    case "${TARGETARCH}" in \
      amd64) url=https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64; \
             key=$url/3bf863cc.pub; suite="/" ;; \
      arm64) url=https://repo.download.nvidia.com/jetson/common; \
             key=https://repo.download.nvidia.com/jetson/jetson-ota-public.asc; suite="r36.4 main" ;; \
      *) echo "cuVSLAM has no release for ${TARGETARCH}" >&2; exit 1 ;; \
    esac; \
    curl -fsSL "$key" -o /etc/apt/keyrings/nvidia.asc; \
    echo "deb [signed-by=/etc/apt/keyrings/nvidia.asc] $url $suite" > /etc/apt/sources.list.d/nvidia.list; \
    apt update; \
    apt install -y --no-install-recommends \
      cuda-cudart-12-6=12.6.68-1 \
      libcublas-12-6=12.6.1.4-1 \
      libcusolver-12-6=11.6.4.69-1 \
      libcusparse-12-6=12.5.3.3-1 \
      libnvjitlink-12-6=12.6.68-1

# ── cuVSLAM C++ release ──────────────────────────────────────────────────
ARG CUVSLAM_VERSION=17.0.1
RUN --mount=type=tmpfs,target=/tmp \
    set -eu; \
    case "${TARGETARCH}" in \
      amd64) build=x86_64-cuda12.6.3-ubuntu24.04; \
             sha=e7ee81fe4ff3b0769e6a613087747b75840e9381c3b4e7f235ee01380a2a2336 ;; \
      arm64) build=orin-cuda12.6.3-ubuntu22.04; \
             sha=65a2e24276665c8f466d3934bf78118aa001b30be2f8af219af33c7674c6ab64 ;; \
    esac; \
    curl -fsSL -o /tmp/cuvslam.tar.gz \
      "https://github.com/nvidia-isaac/cuVSLAM/releases/download/v${CUVSLAM_VERSION}/cuvslam-cpp-${CUVSLAM_VERSION}-${build}.tar.gz"; \
    echo "${sha}  /tmp/cuvslam.tar.gz" | sha256sum -c -; \
    mkdir -p /opt/cuvslam; \
    tar -xzf /tmp/cuvslam.tar.gz -C /opt/cuvslam --no-same-owner ./include ./bin/libcuvslam.so ./LICENSE; \
    printf '%s\n' /opt/cuvslam/bin /usr/local/cuda-12.6/lib64 > /etc/ld.so.conf.d/cuvslam.conf; \
    ldconfig

# ── Non-root user ────────────────────────────────────────────────────────
RUN if ! getent group ${USER_GID} >/dev/null; then groupadd --gid ${USER_GID} ${USERNAME}; fi \
    && if ! id -u ${USERNAME} >/dev/null 2>&1; then useradd -m -s /bin/bash --uid ${USER_UID} --gid ${USER_GID} ${USERNAME}; fi \
    && echo "${USERNAME} ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME}

RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /home/${USERNAME}/.bashrc

WORKDIR /work/ws
USER ${USERNAME}

CMD ["bash"]
