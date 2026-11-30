cmake_minimum_required(VERSION 3.5.1)
project(jo_navigation)

find_package(ament_cmake)


install(
  DIRECTORY config launch rviz missions
  DESTINATION share/${PROJECT_NAME}
)

ament_python_install_package(scripts)

install(
  PROGRAMS  scripts/send_gps_waypoints.py
            scripts/heading_alignment_node.py
            scripts/csv_to_mission.py
            scripts/demo_circle.py
            scripts/wait_lidar_ready.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()