cmake_minimum_required(VERSION 3.0.2)
project(landing_detection)

add_compile_options(-std=c++11)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  sensor_msgs
  std_msgs
)

catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES landing_detection
#  CATKIN_DEPENDS geometry_msgs sensor_msgs std_msgs
#  DEPENDS system_lib
)
