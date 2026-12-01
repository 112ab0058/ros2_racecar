#!/usr/bin/env bash
set -euo pipefail

if [ "${EUID}" -ne 0 ]; then
    echo "Please run with sudo: sudo bash \"$0\"" >&2
    exit 1
fi

TARGET_USER="${SUDO_USER:-$USER}"

echo "[1/5] Installing prerequisite packages..."
apt-get update
apt-get install -y --no-install-recommends ca-certificates curl gnupg

echo "[2/5] Configuring Docker Engine apt repository..."
install -m 0755 -d /etc/apt/keyrings
if [ ! -f /etc/apt/keyrings/docker.asc ]; then
    curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
    chmod a+r /etc/apt/keyrings/docker.asc
fi

UBUNTU_CODENAME="$(. /etc/os-release && echo "${VERSION_CODENAME:-noble}")"
ARCH="$(dpkg --print-architecture)"
echo "deb [arch=${ARCH} signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/ubuntu ${UBUNTU_CODENAME} stable" \
    > /etc/apt/sources.list.d/docker.list

echo "[3/5] Installing Docker Engine & Compose plugin..."
apt-get update
apt-get install -y --no-install-recommends \
    docker-ce \
    docker-ce-cli \
    containerd.io \
    docker-buildx-plugin \
    docker-compose-plugin

echo "[4/5] Configuring NVIDIA Container Toolkit..."
if [ ! -f /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg ]; then
    curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey \
        | gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
fi

curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
    | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
    > /etc/apt/sources.list.d/nvidia-container-toolkit.list

apt-get update
apt-get install -y --no-install-recommends nvidia-container-toolkit
nvidia-ctk runtime configure --runtime=docker

echo "[5/5] Enabling Docker service and adding ${TARGET_USER} to docker group..."
if id -u "${TARGET_USER}" >/dev/null 2>&1; then
    usermod -aG docker "${TARGET_USER}"
fi

systemctl enable --now docker
systemctl restart docker

echo ""
docker --version
docker compose version
echo ""
echo "Setup complete."
echo "Next steps:"
echo "  1. Run 'newgrp docker' or reopen your terminal so group membership takes effect."
echo "  2. cd <repo-root> && docker compose build"
