#!/usr/bin/env bash
# Copia os modulos puros para dentro do pacote ROS 2 (fonte unica = esta pasta).
set -e
cd "$(dirname "$0")"
for f in planner3d.py drone_dynamics.py scene_config.py dynamic_avoidance.py dodge.py threats.py scene_brutalist.py orca.py swarm.py; do
  cp "$f" ros2_ws/src/drone_nav/drone_nav/"$f"
done
echo "core sincronizado"
