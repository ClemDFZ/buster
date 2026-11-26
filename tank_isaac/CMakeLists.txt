cmake_minimum_required(VERSION 3.10)
project(tank_isaac)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/isaac_sim.py
  scripts/isaac_ros_bridge.py
  scripts/isaac_sensors.py
  scripts/control_panel.py
  scripts/check_contract.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config assets test
  DESTINATION share/${PROJECT_NAME}
)

install(FILES README.md PROGRESS.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
