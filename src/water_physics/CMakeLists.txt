cmake_minimum_required(VERSION 3.10.2 FATAL_ERROR)
project(water_physics)

# ITUAS su fizigi paketi.
# src/hydro: fizik cekirdegi (Gazebo'dan bagimsiz), src/gazebo: Gazebo eklentileri, models/ituas_water: gorsel.
# ituas_water/materials/textures VRX projesindendir (Apache-2.0, bkz. LICENSE ve README.md).

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)

find_package(gz-sim8 REQUIRED)
set(GZ_SIM_VER ${gz-sim8_VERSION_MAJOR})
find_package(gz-common5 REQUIRED COMPONENTS graphics)
set(GZ_COMMON_VER ${gz-common5_VERSION_MAJOR})
find_package(gz-math7 REQUIRED)
set(GZ_MATH_VER ${gz-math7_VERSION_MAJOR})
find_package(gz-msgs10 REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS loader register)
set(GZ_PLUGIN_VER ${gz-plugin2_VERSION_MAJOR})
find_package(gz-rendering8 REQUIRED)
set(GZ_RENDERING_VER ${gz-rendering8_VERSION_MAJOR})
find_package(Eigen3 REQUIRED)

# Eklentiler ItuasHydro kutuphanesini ayni klasorde bulsun
set(CMAKE_INSTALL_RPATH "$ORIGIN")

# Workspace source edilince GZ_SIM_SYSTEM_PLUGIN_PATH, GZ_SIM_RESOURCE_PATH, LD_LIBRARY_PATH ayarlanir
ament_environment_hooks("hooks/water_physics.dsv.in")
ament_environment_hooks("hooks/water_physics.sh")

# ---------------------------------------------------------------- ITUAS fizik cekirdegi
# Paylasimli kutuphane olmasi sart: butun eklentiler ayni Environment nesnesini gorur
add_library(ItuasHydro SHARED
  src/hydro/Environment.cc
  src/hydro/HullModel.cc
  src/hydro/BoatModel.cc
  src/hydro/BuoyModel.cc
  src/hydro/Encounter.cc
)
target_link_libraries(ItuasHydro PUBLIC Eigen3::Eigen)
target_compile_options(ItuasHydro PRIVATE -O2 -fopenmp-simd -Wall -Wextra)

add_library(ItuasWaterWorld SHARED src/gazebo/WaterWorld.cc)
add_library(ItuasBoatHydro SHARED src/gazebo/BoatHydro.cc)
add_library(ItuasBuoy SHARED src/gazebo/Buoy.cc)
add_library(ItuasVessel SHARED src/gazebo/Vessel.cc)
add_library(ItuasTouch SHARED src/gazebo/Touch.cc)
add_library(ItuasWaterSurface SHARED src/gazebo/WaterSurface.cc)
foreach(PLUGIN ItuasWaterWorld ItuasBoatHydro ItuasBuoy ItuasVessel ItuasTouch ItuasWaterSurface)
  target_compile_options(${PLUGIN} PRIVATE -O2 -Wall -Wextra)
  target_link_libraries(${PLUGIN} PRIVATE
    ItuasHydro
    gz-common${GZ_COMMON_VER}::gz-common${GZ_COMMON_VER}
    gz-common${GZ_COMMON_VER}::graphics
    gz-math${GZ_MATH_VER}
    gz-msgs10::gz-msgs10
    gz-plugin${GZ_PLUGIN_VER}::gz-plugin${GZ_PLUGIN_VER}
    gz-rendering${GZ_RENDERING_VER}::gz-rendering${GZ_RENDERING_VER}
    gz-sim${GZ_SIM_VER}::core
    gz-transport13::gz-transport13
  )
endforeach()

install(TARGETS ItuasHydro ItuasWaterWorld ItuasBoatHydro ItuasBuoy ItuasVessel ItuasTouch ItuasWaterSurface
  DESTINATION lib)

# ---------------------------------------------------------------- Modeller ve araclar
install(DIRECTORY models
  DESTINATION share/${PROJECT_NAME})

# ros2 run water_physics disturbance_node.py  /  ros2 run water_physics hull_collision.py ...
install(PROGRAMS
  scripts/disturbance_node.py
  tools/hull_collision.py
  tools/hull_mesh.py
  DESTINATION lib/${PROJECT_NAME})

# ---------------------------------------------------------------- Testler (gtest yoksa atlanir)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest QUIET)
  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_physics test/test_physics.cc)
    target_link_libraries(test_physics ItuasHydro)
    target_compile_definitions(test_physics PRIVATE
      HULL_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../sim_files/urdf/hull/ship_hull.obj")
    target_compile_options(test_physics PRIVATE -O2)
  endif()
endif()

ament_package()
