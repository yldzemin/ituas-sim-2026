#!/usr/bin/env bash
# Simulasyonu Docker icinde, pencereleriyle calistirir:
#   bash kurulum/docker_calistir.sh                                              panel
#   bash kurulum/docker_calistir.sh ros2 launch sim_files start_sim.launch.py    baska bir komut
# Kayitlar ve ayarlar bilgisayardaki ~/.ros/ituas klasorunde kalir.
set -euo pipefail
cd "$(dirname "$0")/.."
docker image inspect ituas-sim >/dev/null 2>&1 || docker build -f kurulum/Dockerfile -t ituas-sim .
mkdir -p "$HOME/.ros/ituas"
secenek=(--rm --network host --ipc host -e "DISPLAY=${DISPLAY:-:0}" -e QT_X11_NO_MITSHM=1
         -v /tmp/.X11-unix:/tmp/.X11-unix -v "$HOME/.ros/ituas:/root/.ros/ituas")
[ -t 0 ] && secenek+=(-it)
[ -d /dev/dri ] && secenek+=(--device /dev/dri)
command -v nvidia-container-runtime >/dev/null && secenek+=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all)
if command -v xhost >/dev/null; then       # kapsayicidaki kullanici pencere acabilsin; cikista geri alinir
  xhost +si:localuser:root >/dev/null
  trap 'xhost -si:localuser:root >/dev/null' EXIT
fi
docker run "${secenek[@]}" ituas-sim "$@"
