cmake_minimum_required(VERSION 3.0.2)
project(landing_detection)

add_compile_options(-std=c++14 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  mavros_msgs
  message_generation
  roscpp
  std_msgs
)

catkin_python_setup()

add_message_files(FILES States.msg Error.msg)
generate_messages(DEPENDENCIES std_msgs)

catkin_package(
  CATKIN_DEPENDS geometry_msgs mavros_msgs message_runtime roscpp std_msgs
)

include_directories(include ${catkin_INCLUDE_DIRS})

add_executable(landing_controller src/landing_controller.cpp src/pid.cpp)
add_dependencies(landing_controller ${PROJECT_NAME}_generate_messages_cpp ${catkin_EXPORTED_TARGETS})
target_link_libraries(landing_controller ${catkin_LIBRARIES})

catkin_install_python(
  PROGRAMS scripts/detector_node.py scripts/collect_images.py scripts/keyboard_teleop.py scripts/train.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(TARGETS landing_controller RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test)
endif()
