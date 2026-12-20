cmake_minimum_required(VERSION 3.8)
project(robot_common)

find_package(ament_cmake REQUIRED)

# Instala launch files y configuración en share/robot_common
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
