cmake_minimum_required(VERSION 3.8)
project(arm_pick_place)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/PickAndPlace.action"
  DEPENDENCIES geometry_msgs action_msgs)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/pick_and_place_server.py
  scripts/pick_balls.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()
