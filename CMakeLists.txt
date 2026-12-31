cmake_minimum_required(VERSION 3.22)
project(lunar_gazebo VERSION 0.2.0 LANGUAGES CXX)
include(CTest)
add_subdirectory(soil)

# Keep ament on the ROS interpreter, even when standalone uv builds run
# from a shell that has sourced ROS. Colcon sets COLCON=1 for its builds.
option(LUNAR_BUILD_ROS "Install the ROS 2 launch package" "$ENV{COLCON}")
if(LUNAR_BUILD_ROS)
  find_package(ament_cmake REQUIRED)
  find_package(ament_cmake_python REQUIRED)
  ament_python_install_module(launch/lunar_gazebo_bringup.py)

  # The source-based launcher runs uv against the checkout and its lockfile.
  file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/source-dir.txt" "${CMAKE_CURRENT_SOURCE_DIR}\n")
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/source-dir.txt"
          DESTINATION share/${PROJECT_NAME})
  install(FILES launch/simulation.launch.py launch/world.launch.py
          DESTINATION share/${PROJECT_NAME}/launch)
  ament_package()
endif()
