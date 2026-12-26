# Scripts menusunden calistirilan tek dosyalik C++ programini derler (scripts.py cagirir)
cmake_minimum_required(VERSION 3.16)
project(script CXX)

set(CMAKE_CXX_STANDARD 17)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Ekrana yalnizca derleyicinin uyari ve hatalari yazilsin
set_property(GLOBAL PROPERTY RULE_MESSAGES OFF)
set_property(GLOBAL PROPERTY TARGET_MESSAGES OFF)

find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)
add_executable(script ${SOURCE})
target_link_libraries(script Threads::Threads)

# PACKAGES: #include satirlarindan bulunan paketler
foreach(package ${PACKAGES})
  if(package STREQUAL "opencv2")
    find_package(OpenCV REQUIRED)
    target_link_libraries(script ${OpenCV_LIBS})
  elseif(package STREQUAL "Eigen")
    find_package(Eigen3 REQUIRED)
    target_link_libraries(script Eigen3::Eigen)
  else()
    find_package(${package} REQUIRED)
    ament_target_dependencies(script ${package})
  endif()
endforeach()
