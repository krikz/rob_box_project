#!/bin/bash
# Перенести робота сима в другое место мира. Одометрия переноса не видит: робот считает, что стоит, где стоял.
#
#   docker/sim/teleport.sh <контейнер gazebo> <мир> <x> <y> <yaw, рад>
set -euo pipefail

[ "$#" -eq 5 ] || { echo "usage: $0 <контейнер gazebo> <мир> <x> <y> <yaw, рад>" >&2; exit 1; }
read -r qz qw < <(python3 -c "import math; print(f'{math.sin($5 / 2):.6f} {math.cos($5 / 2):.6f}')")
docker exec "$1" bash -c "source /opt/ros/lyrical/setup.bash && gz service -s /world/$2/set_pose \
    --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 5000 \
    --req 'name: \"rob_box\", position: {x: $3, y: $4, z: 0.05}, orientation: {z: $qz, w: $qw}'"
