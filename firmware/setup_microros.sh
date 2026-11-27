#!/usr/bin/env bash
# Baixa o componente micro-ROS para ESP-IDF (branch jazzy) em firmware/components/.
# Rode uma vez, com o ambiente do ESP-IDF ativo (. $IDF_PATH/export.sh) e SEM o ROS 2 carregado no terminal.
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p components
if [ ! -d components/micro_ros_espidf_component ]; then
  git clone -b jazzy --depth 1 https://github.com/micro-ROS/micro_ros_espidf_component.git components/micro_ros_espidf_component
fi
pip3 install catkin_pkg lark colcon-common-extensions empy==3.3.4
echo "Pronto. Agora: idf.py set-target esp32 && idf.py menuconfig"
