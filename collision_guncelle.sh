#!/usr/bin/env bash
# Govde ya da motor STL'i degisince calistirin: carpisma kutularini (ship.urdf) ve su fiziginin kullandigi
# govde agini (urdf/hull/ship_hull.obj) yeniden uretir, sonra derler.  Kullanim: ./collision_guncelle.sh
# Kutle buradan verilmez: ship.urdf'teki <mass> degerleri kullanilir.
set -e
cd "$(dirname "$0")"
TOOLS=../../../water_physics/tools
cd src/sim_files/urdf/stl
kutular() { python3 "$TOOLS/hull_collision.py" "$@" --target collision --write ../ship.urdf | tail -1; }
kutular denemeas.003.stl --tag HULL --sections 12 --layers 25
kutular denemeas.001.stl --tag LEFTMOTOR --sections 2 --layers 3 --top-layers 1 --joint leftmotor_link_joint
kutular denemeas.002.stl --tag RIGHTMOTOR --sections 2 --layers 3 --top-layers 1 --joint rightmotor_link_joint
python3 "$TOOLS/hull_mesh.py" denemeas.003.stl --urdf ../ship.urdf \
  --part denemeas.001.stl:leftmotor_link_joint:0.3 --part denemeas.002.stl:rightmotor_link_joint:0.3 \
  --out ../hull/ship_hull.obj
cd ../../../..
source /opt/ros/jazzy/setup.bash
colcon build --packages-select sim_files
