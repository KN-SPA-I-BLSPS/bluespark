# =============================================================================
# BlueSpark Docker image, two variants (build stages) of one recipe:
#
#   base  ROS 2 Jazzy, mavros, py-trees, MAVLink/GPIO tools: everything except
#         vision. Enough for the governer, ./bs bench and the simulation.
#   full  base + vision (YOLO: ultralytics, torch CPU-only). Runs every role.
#         Built FROM base, so the two share all layers: a Pi that has base
#         only downloads the vision layer to get full.
#
#   docker build --target base -t bluespark:base .
#   docker build --target full -t bluespark:full .     (also the default: last stage)
#
# GitHub builds both for the Pis (.github/workflows/docker-image.yml):
#   :latest = full, :latest-base = base.
#
# Versions are pinned so a rebuild gives the same image:
#   - ros:jazzy-ros-base by digest (update: see below),
#   - Python packages by docker/uv.lock (update: see docker/pyproject.toml),
#   - uv itself by version.
# apt packages are not pinned (the ROS repository keeps only the newest
# versions); the published image with its commit tag is the real lock, and an
# older one can always be run again (IMAGE_TAG in .env).
#
# Layer order: what changes least comes first, so a change re-downloads only
# the layers after it on the Pis.
# =============================================================================

# Update the base: docker buildx imagetools inspect ros:jazzy-ros-base
# (the "Digest:" line, it covers arm64 and amd64), paste it here.
FROM ros:jazzy-ros-base@sha256:c7f97b40c5f31c00622bad14535a1fda6cc4d650f3c4c1b21e898cb68e68f75c AS base

ENV DEBIAN_FRONTEND=noninteractive
# For a manual `pip install` inside a container (dev); the image itself uses uv.
ENV PIP_BREAK_SYSTEM_PACKAGES=1

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pip \
    python3-dev \
    python3-numpy \
    libgl1 \
    libglx-mesa0 \
    python3-colcon-common-extensions \
    git \
    nano \
    wget \
    curl \
    libcap-dev \
    geographiclib-tools \
    libgeographiclib-dev \
    ros-jazzy-mavros \
    ros-jazzy-mavros-msgs \
    ros-jazzy-mavros-extras \
    ros-jazzy-py-trees \
    ros-jazzy-py-trees-ros \
    python3-opencv \
    ros-jazzy-vision-opencv \
    ros-jazzy-cv-bridge \
    && rm -rf /var/lib/apt/lists/*

RUN wget https://raw.githubusercontent.com/mavlink/mavros/master/mavros/scripts/install_geographiclib_datasets.sh \
    && chmod +x install_geographiclib_datasets.sh \
    && ./install_geographiclib_datasets.sh \
    && rm install_geographiclib_datasets.sh

WORKDIR /workspace

# Shell setup in /etc/bash.bashrc (not /root/.bashrc) so it applies to every
# user: root in the prod/compose containers and `ubuntu` in the Dev Container.
RUN echo "source /opt/ros/jazzy/setup.bash" >> /etc/bash.bashrc && \
    echo "alias cb='colcon build --symlink-install --parallel-workers 2'" >> /etc/bash.bashrc && \
    echo "if [ -f /workspace/install/setup.bash ]; then source /workspace/install/setup.bash; fi" >> /etc/bash.bashrc

RUN git config --system --add safe.directory '*'

# The Dev Container runs as the image's `ubuntu` user (UID 1000, like the usual
# host user) so files it creates in the /workspace bind mount (.git, build/, ...)
# are not owned by root on the host. Give it camera + serial (Pixhawk) access.
RUN usermod -aG video,dialout ubuntu

# --- Python packages (uv, from docker/uv.lock) ---------------------------------
# Into the system Python, not a venv: programs built by colcon (ros2 run, the
# missions) start with #!/usr/bin/python3 and import ROS from apt next to these.
COPY --from=ghcr.io/astral-sh/uv:0.13.13 /uv /usr/local/bin/uv
ENV UV_SYSTEM_PYTHON=1 \
    UV_BREAK_SYSTEM_PACKAGES=1 \
    UV_PYTHON=/usr/bin/python3 \
    UV_PYTHON_DOWNLOADS=never \
    UV_NO_CACHE=1
COPY docker/pyproject.toml docker/uv.lock /opt/bluespark-deps/

# Exactly the locked versions (--require-hashes) and nothing else (--no-deps:
# the export already lists every dependency). unsafe-best-match lets torch come
# from the PyTorch CPU index and the rest from PyPI; the hashes make sure each
# file is the one in the lock, whichever index serves it.
# setuptools stays the one from apt (68, what ROS Jazzy's colcon expects): the
# lock has a newer one (torch wants it, only for compiling extensions), and
# setuptools >= 80 cannot undo the `develop` that the apt one leaves in build/.
# With different setuptools in base and full, every switch of IMAGE_TAG on one
# checkout (bench on -base, dev container on full) would break `colcon build`
# ("error: option --uninstall not recognized"). Images built before this fix
# (an older IMAGE_TAG=<hash>, a local bluespark:dev) still have the new one:
# after switching to or from one, `rm -rf build install` once.
RUN cd /opt/bluespark-deps \
    && uv export --frozen --no-emit-project --emit-index-url --no-emit-package setuptools \
        -o /tmp/requirements.txt \
    && uv pip install --no-deps --require-hashes --index-strategy unsafe-best-match \
        -r /tmp/requirements.txt \
    && rm /tmp/requirements.txt

CMD ["bash"]

# =============================================================================
FROM base AS full

# Vision on top of base: YOLO (ultralytics) on the CPU with torch CPU-only.
# (When vision moves to the Hailo accelerator, HailoRT replaces torch here.)
# OpenCV stays the one from apt (python3-opencv, what cv_bridge is built
# against), like setuptools above: ultralytics asks for opencv-python, which
# would shadow it in full only, so cv2 would differ between base and full.
# YOLO_AUTOINSTALL=false: ultralytics must not pip-install it (or anything
# else) by itself at run time on a Pi that has internet.
ENV YOLO_AUTOINSTALL=false
RUN cd /opt/bluespark-deps \
    && uv export --frozen --no-emit-project --emit-index-url --no-emit-package setuptools \
        --no-emit-package opencv-python --extra vision -o /tmp/requirements.txt \
    && uv pip install --no-deps --require-hashes --index-strategy unsafe-best-match \
        -r /tmp/requirements.txt \
    && rm /tmp/requirements.txt
