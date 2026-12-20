cmake_minimum_required(VERSION 3.8)
project(eltronico)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ros_gz_interfaces REQUIRED)

# Control cinemático independiente de ROS; compartido por el nodo y los tests.
add_library(control_core STATIC src/eltronico/ControlCore.cpp)
target_include_directories(control_core PUBLIC include)
target_compile_features(control_core PUBLIC cxx_std_17)

add_executable(eltronico_node
  src/eltronico_main.cpp
  src/eltronico/Eltronico.cpp
  src/eltronico/GazeboFeedback.cpp
)
target_link_libraries(eltronico_node control_core)
ament_target_dependencies(eltronico_node
  rclcpp rcl_interfaces rclcpp_lifecycle sensor_msgs nav_msgs std_msgs ros_gz_interfaces)

install(TARGETS eltronico_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config urdf meshes worlds
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  foreach(test_name IN ITEMS
      test_controlcore test_walk test_turn_left test_walk_period
      test_walk_stride test_turn_left_symmetry test_turn_right test_safety
      test_behavior_transition)
    add_executable(${test_name} tests/${test_name}.cpp)
    target_link_libraries(${test_name} control_core)
    # Los tests existentes usan assert: conservar comprobaciones también en Release.
    if(MSVC)
      target_compile_options(${test_name} PRIVATE /UNDEBUG)
    else()
      target_compile_options(${test_name} PRIVATE -UNDEBUG)
    endif()
    ament_add_test(${test_name}
      COMMAND $<TARGET_FILE:${test_name}>
      GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  endforeach()

  # Opt-in: el paquete original contiene recursos y código legado sin adaptar
  # a todos los linters de ament. No ocultar fallos de estilo como éxitos.
  option(ELTRONICO_ENABLE_LINT "Ejecutar linters de ament" OFF)
  if(ELTRONICO_ENABLE_LINT)
    find_package(ament_lint_auto REQUIRED)
    ament_lint_auto_find_test_dependencies()
  endif()
endif()

ament_package()
