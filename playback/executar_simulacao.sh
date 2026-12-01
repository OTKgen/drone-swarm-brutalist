#!/usr/bin/env bash
set -e

if [ -z "$ROS_DISTRO" ]; then
    ROS_DIR=$(ls /opt/ros 2>/dev/null | head -n 1)
    if [ -n "$ROS_DIR" ]; then
        source "/opt/ros/$ROS_DIR/setup.bash"
    else
        echo "[ERRO] ROS 2 não encontrado em /opt/ros/. Rode primeiro: bash instalar_ambiente.sh"
        exit 1
    fi
fi

export LIBGL_ALWAYS_SOFTWARE=1

echo "=== Gerando mundo_drones.sdf para o Gazebo ==="
python3 converter_para_gazebo.py

echo "=== Iniciando publicador de trajetória ROS 2 em segundo plano ==="
python3 reproduzir_voo.py &
PID_PLAYER=$!

trap "kill $PID_PLAYER 2>/dev/null || true" EXIT

echo "=== Abrindo RViz2 com configuração pré-pronta ==="
rviz2 -d visualizacao_drones.rviz
