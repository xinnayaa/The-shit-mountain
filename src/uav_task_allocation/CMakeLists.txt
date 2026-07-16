cmake_minimum_required(VERSION 3.0.2)
project(uav_task_allocation)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  nav_msgs
  sensor_msgs
  std_msgs
  visualization_msgs
)

add_message_files(
  FILES
  RegionState.msg
  RegionStateArray.msg
  TaskAssignment.msg
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS
    geometry_msgs
    message_runtime
    nav_msgs
    sensor_msgs
    std_msgs
    visualization_msgs
)

catkin_install_python(PROGRAMS
  scripts/mission_manager.py
  scripts/task_allocator.py
  scripts/uav_executive.py
  scripts/rviz_markers.py
  scripts/run_experiment.py
  scripts/plot_results.py
  scripts/park2021_reproduction.py
  scripts/park2021_rviz_sim.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
