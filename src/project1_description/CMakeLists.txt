cmake_minimum_required(VERSION 3.8)
project(project1_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ros2_control REQUIRED)
install(
  DIRECTORY launch config urdf rviz worlds
  DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/teleop.py scripts/p_controller.py
  DESTINATION lib/${PROJECT_NAME}
)
ament_package()
