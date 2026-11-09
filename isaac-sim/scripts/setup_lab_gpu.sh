#!/usr/bin/env bash
# Run in a host terminal: bash scripts/setup_lab_gpu.sh
# Installs NVIDIA Container Toolkit and configures rootful Docker graphics.
set -euo pipefail
if [[ $(uname -m) != x86_64 ]]; then
    echo 'This setup is for the x86_64 lab PC. Use the Jetson instructions on ARM.' >&2
    exit 1
fi
nvidia-smi -L
sudo -v
if [[ -n $(sudo -n docker ps -q) ]]; then
    echo 'Stop running Docker containers before setup; configuring the runtime restarts Docker.' >&2
    exit 1
fi
sudo apt-get update
sudo apt-get install -y --no-install-recommends ca-certificates curl gnupg2
task_tmp=$(mktemp -d)
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey -o "$task_tmp/nvidia.asc"
gpg --batch --dearmor --output "$task_tmp/nvidia.gpg" "$task_tmp/nvidia.asc"
curl -fsSL https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
    -o "$task_tmp/nvidia.list"
sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
    "$task_tmp/nvidia.list" > "$task_tmp/nvidia-signed.list"
sudo install -m 0644 "$task_tmp/nvidia.gpg" /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
sudo install -m 0644 "$task_tmp/nvidia-signed.list" /etc/apt/sources.list.d/nvidia-container-toolkit.list
sudo apt-get update
sudo apt-get install -y nvidia-container-toolkit
if sudo test -f /etc/docker/daemon.json; then
    sudo cp -a /etc/docker/daemon.json "/etc/docker/daemon.json.arc-backup-$(date +%Y%m%d-%H%M%S)"
fi
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
sudo docker info --format '{{json .Runtimes}}'
sudo docker run --rm --runtime=nvidia \
    -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all \
    --entrypoint nvidia-smi arc-sim:humble -L
echo 'NVIDIA container access configured. Restart ./arc and run the full-camera diagnostic.'
echo 'Verify renderer.txt reports NVIDIA rather than llvmpipe; nvidia-smi alone does not prove graphics.'
