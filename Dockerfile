# Ref: docs/REFERENCE.md#ENV-JETPACK (JetPack 7.2 / L4T r39.2 / CUDA 13.2.1)
ARG CUDA_IMAGE=nvidia/cuda:13.2.1-cudnn-runtime-ubuntu24.04

FROM ${CUDA_IMAGE} AS runtime

# Ref: docs/REFERENCE.md#ENV-CONFIG (/opt/venv with numpy<2)
ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    TZ=Etc/UTC \
    ROS_DISTRO=jazzy \
    VIRTUAL_ENV=/opt/venv \
    PIP_CONSTRAINT=/etc/pip-constraints.txt \
    UV_CONSTRAINT=/etc/pip-constraints.txt \
    PATH="/opt/venv/bin:${PATH}" \
    PYTHONPATH="/opt/venv/lib/python3.12/site-packages"

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        ca-certificates \
        curl \
        git \
        gnupg \
        iw \
        locales \
        lsb-release \
        lsof \
        python3-dev \
        python3-venv \
        software-properties-common \
        usbutils \
        v4l-utils \
        zstd \
    && locale-gen en_US.UTF-8 \
    && add-apt-repository -y universe \
    && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "${UBUNTU_CODENAME:-noble}") main" \
        > /etc/apt/sources.list.d/ros2.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        python3-colcon-common-extensions \
        ros-jazzy-compressed-image-transport \
        ros-jazzy-foxglove-bridge \
        ros-jazzy-image-transport \
        ros-jazzy-nav2-bringup \
        ros-jazzy-navigation2 \
        ros-jazzy-rmw-fastrtps-cpp \
        ros-jazzy-robot-localization \
        ros-jazzy-robot-state-publisher \
        ros-jazzy-ros-base \
        ros-jazzy-slam-toolbox \
        ros-jazzy-usb-cam \
        ros-jazzy-xacro \
    && rm -rf /var/lib/apt/lists/*

RUN curl -fsSL https://ollama.com/install.sh | sh

COPY --from=ghcr.io/astral-sh/uv:latest /uv /uvx /usr/local/bin/

RUN --mount=type=cache,target=/root/.cache/uv \
    printf 'numpy<2\n' > /etc/pip-constraints.txt \
    && python3 -m venv --system-site-packages /opt/venv \
    && UV_HTTP_TIMEOUT=300 UV_HTTP_RETRIES=5 UV_CONCURRENT_DOWNLOADS=4 UV_LINK_MODE=copy \
        uv pip install --python /opt/venv/bin/python \
        cryptography \
        fastapi \
        httpx \
        "numpy<2" \
        openai \
        pillow \
        pyserial \
        pytest \
        pyyaml \
        "uvicorn[standard]" \
        websockets

COPY tools/docker/entrypoint.sh /usr/local/bin/entrypoint.sh
COPY tools/docker/start_orin_console.sh /usr/local/bin/start_orin_console.sh
RUN chmod +x /usr/local/bin/entrypoint.sh /usr/local/bin/start_orin_console.sh \
    && mkdir -p \
        /srv/projects/ws/src \
        /srv/projects/var/certs \
        /srv/projects/var/config \
        /srv/projects/var/maps \
        /srv/projects/var/bags \
        /srv/projects/var/logs \
        /models/ollama \
    && printf '%s\n' \
        'if [ -n "${BASH_VERSION:-}" ]; then' \
        '    if [ -f "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash" ]; then' \
        '        source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"' \
        '    fi' \
        '    if [ -f "/opt/venv/bin/activate" ]; then' \
        '        source "/opt/venv/bin/activate"' \
        '    fi' \
        '    WS_DIR="${R550_WS_DIR:-/srv/projects/ws}"' \
        '    if [ -f "${WS_DIR}/install/setup.bash" ]; then' \
        '        source "${WS_DIR}/install/setup.bash"' \
        '    fi' \
        'fi' \
        'VENV_SITE="/opt/venv/lib/python3.12/site-packages"' \
        'if [ -d "${VENV_SITE}" ]; then' \
        '    case ":${PYTHONPATH:-}:" in' \
        '        *":${VENV_SITE}:"*) ;;' \
        '        *) export PYTHONPATH="${VENV_SITE}${PYTHONPATH:+:${PYTHONPATH}}" ;;' \
        '    esac' \
        'fi' \
        > /etc/profile.d/ros2-venv.sh

WORKDIR /srv/projects

ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["bash"]


FROM runtime AS sim

RUN apt-get update && apt-get install -y --no-install-recommends \
        libegl1 \
        libgl1 \
        libgl1-mesa-dri \
        libxkbcommon-x11-0 \
        mesa-utils \
        python3-argcomplete \
        ros-dev-tools \
        ros-jazzy-ackermann-msgs \
        ros-jazzy-ros-gz-bridge \
        ros-jazzy-ros-gz-image \
        ros-jazzy-ros-gz-interfaces \
        ros-jazzy-ros-gz-sim \
        tmux \
        vim \
    && rm -rf /var/lib/apt/lists/* \
    && (rosdep init || true) \
    && rosdep update

WORKDIR /srv/projects
