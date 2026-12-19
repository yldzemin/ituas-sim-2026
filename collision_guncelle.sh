#!/usr/bin/env bash
# STL'den collision + kaldirma kutularini yeniden uretir ve derler.  Kullanim: ./collision_guncelle.sh [kutle_kg]
set -e
cd "$(dirname "$0")"
MASS="${1:-5}"
HC=src/water_physics/tools/hull_collision.py
cd src/sim_files/urdf/stl
python3 ../../../../$HC denemeas.003.stl --tag HULL --target collision --sections 12 --layers 25 --write ../ship.urdf | tail -1
python3 ../../../../$HC denemeas.003.stl --tag HULL --target buoyancy --mass "$MASS" --sections 12 --layers 25 --write ../ship.urdf
python3 ../../../../$HC denemeas.001.stl --tag LEFTMOTOR --sections 2 --layers 3 --top-layers 1 --joint leftmotor_link_joint --write ../ship.urdf | tail -1
python3 ../../../../$HC denemeas.002.stl --tag RIGHTMOTOR --sections 2 --layers 3 --top-layers 1 --joint rightmotor_link_joint --write ../ship.urdf | tail -1
cd ../../../..
source /opt/ros/jazzy/setup.bash
colcon build --packages-select sim_files --cmake-args -DBUILD_SHIP_CONTROLLER=OFF
