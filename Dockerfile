ARG CUDA_IMAGE=nvidia/cuda:13.2.1-cudnn-runtime-ubuntu24.04

FROM ${CUDA_IMAGE} AS runtime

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
        gnupg \
        lsb-release \
        locales \
        software-properties-common \
        python3-venv \
        python3-dev \
        zstd \
    && locale-gen en_US.UTF-8 \
    && add-apt-repository -y universe \
    && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "${UBUNTU_CODENAME:-noble}") main" \
        > /etc/apt/sources.list.d/ros2.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ros-base \
        ros-jazzy-image-transport \
        ros-jazzy-image-transport-plugins \
        ros-jazzy-rmw-fastrtps-cpp \
        ros-jazzy-rmw-cyclonedds-cpp \
        python3-colcon-common-extensions \
        python3-opencv \
    && rm -rf /var/lib/apt/lists/*

RUN curl -fsSL https://ollama.com/install.sh | sh

COPY --from=ghcr.io/astral-sh/uv:latest /uv /uvx /usr/local/bin/

RUN --mount=type=cache,target=/root/.cache/uv \
    printf 'numpy<2\n' > /etc/pip-constraints.txt \
    && python3 -m venv --system-site-packages /opt/venv \
    && UV_HTTP_TIMEOUT=300 UV_HTTP_RETRIES=5 UV_CONCURRENT_DOWNLOADS=4 UV_LINK_MODE=copy \
        uv pip install --python /opt/venv/bin/python \
        openai \
        pillow \
        gradio

COPY tools/vlm/entrypoint.sh /usr/local/bin/entrypoint.sh
RUN chmod +x /usr/local/bin/entrypoint.sh \
    && mkdir -p /workspace/ws/src /models/ollama \
    && chown -R 1000:1000 /workspace /opt/venv /models/ollama /home/ubuntu \
    && printf '%s\n' \
        'if [ -n "${BASH_VERSION:-}" ]; then' \
        '    if [ -f "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash" ]; then' \
        '        source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"' \
        '    fi' \
        '    if [ -f "/opt/venv/bin/activate" ]; then' \
        '        source "/opt/venv/bin/activate"' \
        '    fi' \
        '    if [ -f "/workspace/ws/install/setup.bash" ]; then' \
        '        source "/workspace/ws/install/setup.bash"' \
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

WORKDIR /workspace

ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["bash"]


FROM runtime AS dev

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-desktop-full \
        ros-dev-tools \
        python3-argcomplete \
        git \
        vim \
        tmux \
        sudo \
        mesa-utils \
        libgl1 \
        libegl1 \
        libxkbcommon-x11-0 \
        x11-apps \
    && rm -rf /var/lib/apt/lists/* \
    && (rosdep init || true) \
    && rosdep update

RUN if ! id -u ubuntu >/dev/null 2>&1; then \
        useradd -m -s /bin/bash -u 1000 ubuntu; \
    fi \
    && echo "ubuntu ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/ubuntu \
    && chmod 0440 /etc/sudoers.d/ubuntu \
    && mkdir -p /workspace/ws/src /models/ollama \
    && chown -R 1000:1000 /workspace /opt/venv /models/ollama /home/ubuntu \
    && for rc in /home/ubuntu/.bashrc /root/.bashrc; do \
        printf '\n# ROS 2 Jazzy + /opt/venv\nsource /opt/ros/jazzy/setup.bash\nif [ -f /opt/venv/bin/activate ]; then source /opt/venv/bin/activate; fi\nif [ -f /workspace/ws/install/setup.bash ]; then source /workspace/ws/install/setup.bash; fi\nexport PYTHONPATH="/opt/venv/lib/python3.12/site-packages${PYTHONPATH:+:${PYTHONPATH}}"\neval "$(register-python-argcomplete ros2)" 2>/dev/null || true\neval "$(register-python-argcomplete colcon)" 2>/dev/null || true\n' >> "$rc"; \
    done

USER ubuntu
WORKDIR /workspace
