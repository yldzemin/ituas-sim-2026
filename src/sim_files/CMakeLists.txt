cmake_minimum_required(VERSION 3.8)
project(sim_files)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# Kontrolcu derlenmezse simulasyonu yine de acabilmek icin:
#   colcon build --packages-select sim_files --cmake-args -DBUILD_SHIP_CONTROLLER=OFF
option(BUILD_SHIP_CONTROLLER "ship_controller node'unu derle" ON)

# Kontrolcu henuz yazilmadiysa (src/main.cpp bos) duz "colcon build" link hatasi vermesin
file(SIZE ${CMAKE_CURRENT_SOURCE_DIR}/src/main.cpp MAIN_CPP_SIZE)
if(BUILD_SHIP_CONTROLLER AND MAIN_CPP_SIZE EQUAL 0)
  message(WARNING "src/main.cpp bos, ship_controller derlenmiyor")
  set(BUILD_SHIP_CONTROLLER OFF)
endif()

if(BUILD_SHIP_CONTROLLER)
  find_package(rclcpp REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)

  add_executable(ship_controller
    src/main.cpp
    src/ship_controller.cpp
  )
  target_include_directories(ship_controller PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  target_compile_features(ship_controller PUBLIC cxx_std_17)
  ament_target_dependencies(ship_controller
    rclcpp
    std_msgs
    geometry_msgs
    sensor_msgs
  )

  install(TARGETS ship_controller
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

# Klavyeyle kontrol: ros2 run sim_files wasd
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
add_executable(wasd basic_scripts/wasd.cpp)
target_compile_features(wasd PUBLIC cxx_std_17)
ament_target_dependencies(wasd rclcpp std_msgs)
install(TARGETS wasd DESTINATION lib/${PROJECT_NAME})

# URDF, mesh, world, launch ve config dosyalarini install/sim_files/share/sim_files/ altina kopyala
install(DIRECTORY
  config
  launch
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
