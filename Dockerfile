# ═══════════════════════════════════════════════════════════════════════════
# Stage 1 — builder
# ROS Noetic base (official image) + CUDA compiler added on top.
# Avoids reinstalling ROS from scratch on a CUDA base image.
# ═══════════════════════════════════════════════════════════════════════════
FROM osrf/ros:noetic-ros-base AS builder

ARG RTABMAP_VERSION=0.21.13
# Compute capabilities: 6.1=GTX10xx 7.5=RTX20xx 8.6=RTX30xx 8.9=RTX40xx
# Remove arches you don't need to cut build time.
ARG CUDA_ARCH_BIN="6.1;7.5;8.6;8.9"

ENV DEBIAN_FRONTEND=noninteractive

# NVIDIA apt repo — provides cuda-toolkit on Ubuntu 20.04
RUN apt-get update && apt-get install -y --no-install-recommends \
      wget gnupg2 ca-certificates && \
    wget -qO /tmp/cuda-keyring.deb \
      https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2004/x86_64/cuda-keyring_1.1-1_all.deb && \
    dpkg -i /tmp/cuda-keyring.deb && rm /tmp/cuda-keyring.deb && \
    rm -rf /var/lib/apt/lists/*

# CUDA compiler + cuDNN dev headers for RTAB-Map CUDA build
RUN apt-get update && apt-get install -y --no-install-recommends \
      cuda-compiler-11-8 \
      cuda-cudart-dev-11-8 \
      libcudnn8-dev \
      # ROS packages needed to compile rtabmap_ros
      ros-noetic-cv-bridge \
      ros-noetic-image-transport \
      ros-noetic-image-geometry \
      ros-noetic-pcl-ros \
      ros-noetic-nav-msgs \
      ros-noetic-sensor-msgs \
      ros-noetic-geometry-msgs \
      # Build tools + RTAB-Map compile-time deps
      git cmake build-essential \
      libsqlite3-dev libpcl-dev libproj-dev \
      libboost-all-dev libyaml-cpp-dev \
      libopencv-dev libopencv-contrib-dev \
      libgtsam-dev libg2o-dev \
    && rm -rf /var/lib/apt/lists/*

ENV PATH="/usr/local/cuda-11.8/bin:${PATH}"
ENV LD_LIBRARY_PATH="/usr/local/cuda-11.8/lib64:${LD_LIBRARY_PATH}"

# Build RTAB-Map core with CUDA
RUN git clone --depth=1 --branch ${RTABMAP_VERSION} \
      https://github.com/introlab/rtabmap.git /opt/rtabmap_src && \
    . /opt/ros/noetic/setup.sh && \
    mkdir /opt/rtabmap_src/build && cd /opt/rtabmap_src/build && \
    cmake .. \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX=/opt/rtabmap_install \
      -DWITH_CUDA=ON \
      -DCUDA_ARCH_BIN="${CUDA_ARCH_BIN}" \
      -DWITH_G2O=ON \
      -DWITH_GTSAM=ON && \
    make -j$(nproc) && make install && \
    rm -rf /opt/rtabmap_src

# Build rtabmap_ros catkin workspace
RUN mkdir -p /catkin_ws/src && \
    git clone --depth=1 --branch ${RTABMAP_VERSION} \
      https://github.com/introlab/rtabmap_ros.git /catkin_ws/src/rtabmap_ros && \
    . /opt/ros/noetic/setup.sh && \
    cd /catkin_ws && \
    catkin_make -DCMAKE_BUILD_TYPE=Release -DWITH_CUDA=ON -j$(nproc)


# ═══════════════════════════════════════════════════════════════════════════
# Stage 2 — runtime
# CUDA runtime only (no compiler, no headers, no build tools).
# ROS Noetic base + perception packages + compiled RTAB-Map from builder.
# ═══════════════════════════════════════════════════════════════════════════
FROM osrf/ros:noetic-ros-base

ENV DEBIAN_FRONTEND=noninteractive

# NVIDIA runtime libs (needed to dlopen CUDA at runtime)
RUN apt-get update && apt-get install -y --no-install-recommends \
      wget gnupg2 ca-certificates && \
    wget -qO /tmp/cuda-keyring.deb \
      https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2004/x86_64/cuda-keyring_1.1-1_all.deb && \
    dpkg -i /tmp/cuda-keyring.deb && rm /tmp/cuda-keyring.deb && \
    rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y --no-install-recommends \
      cuda-cudart-11-8 \
      libcudnn8 \
    && rm -rf /var/lib/apt/lists/*

# ROS runtime packages — perception stack, no desktop/RViz/Gazebo
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-pip \
      ros-noetic-cv-bridge \
      ros-noetic-image-transport \
      ros-noetic-image-geometry \
      ros-noetic-pcl-ros \
      ros-noetic-nav-msgs \
      ros-noetic-sensor-msgs \
      ros-noetic-geometry-msgs \
      ros-noetic-realsense2-camera \
      ros-noetic-realsense2-description \
      ros-noetic-robot-localization \
      ros-noetic-imu-tools \
      ros-noetic-imu-filter-madgwick \
      ros-noetic-tf2-ros \
      ros-noetic-tf2-tools \
      # RTAB-Map shared-lib runtime deps
      libsqlite3-0 libproj15 \
      libboost-filesystem1.71.0 libboost-serialization1.71.0 \
      libboost-regex1.71.0 libboost-thread1.71.0 \
      libpcl-apps1.10 \
    && pip3 install --no-cache-dir numpy matplotlib \
    && rm -rf /var/lib/apt/lists/*

ENV PATH="/usr/local/cuda-11.8/bin:${PATH}"
ENV LD_LIBRARY_PATH="/usr/local/cuda-11.8/lib64:${LD_LIBRARY_PATH}"
ENV NVIDIA_VISIBLE_DEVICES=all
ENV NVIDIA_DRIVER_CAPABILITIES=compute,utility

# Copy compiled RTAB-Map + catkin workspace from builder
COPY --from=builder /opt/rtabmap_install /usr/local
COPY --from=builder /catkin_ws            /catkin_ws

RUN find /catkin_ws/devel/lib -type f -exec chmod +x {} \; 2>/dev/null || true

RUN echo "source /opt/ros/noetic/setup.bash"  >> /root/.bashrc && \
    echo "source /catkin_ws/devel/setup.bash" >> /root/.bashrc

COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

WORKDIR /root
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
