cmake_minimum_required(VERSION 3.22)
project(lunar_gazebo VERSION 0.3.0 LANGUAGES CXX)
include(CTest)

# Colcon sets COLCON=1. Standalone uv builds can run in a ROS-sourced shell
# without loading ament on the project's private Python interpreter.
option(LUNAR_BUILD_ROS "Install the ROS 2 package" "$ENV{COLCON}")
if(LUNAR_BUILD_ROS)
  find_package(Python3 3.11 REQUIRED COMPONENTS Interpreter)
  find_package(ament_cmake REQUIRED)
  find_package(ament_cmake_python REQUIRED)
  include(cmake/runtime.cmake)
  lunar_install_runtime()
  if("$ENV{ROS_DISTRO}" STREQUAL "lyrical")
    find_package(gz_sim_vendor QUIET)
    find_package(gz_common_vendor QUIET)
    find_package(gz_plugin_vendor QUIET)
  endif()
endif()

add_subdirectory(soil)

if(LUNAR_BUILD_ROS)
  ament_python_install_package(lunar_sim)
  ament_python_install_module(ros2/commands.py DESTINATION_SUFFIX lunar_sim)
  ament_python_install_module(launch/lunar_gazebo_bringup.py)

  function(lunar_executable name module)
    set(vendor "")
    if(LUNAR_VENDOR_PYTHON)
      set(vendor "lib/lunar_gazebo_vendor")
    endif()
    configure_file(ros2/entrypoint.py.in "${CMAKE_CURRENT_BINARY_DIR}/${name}" @ONLY
                   FILE_PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE
                                    GROUP_READ GROUP_EXECUTE WORLD_READ WORLD_EXECUTE)
    install(PROGRAMS "${CMAKE_CURRENT_BINARY_DIR}/${name}" DESTINATION lib/${PROJECT_NAME})
  endfunction()
  lunar_executable(lunar cli)
  lunar_executable(lunar-collect collect)
  lunar_executable(commands commands)

  ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/ros2/lunar_gazebo_plugins.dsv")
  install(FILES LICENSE NOTICE.md DESTINATION share/${PROJECT_NAME})
  install(DIRECTORY configs examples DESTINATION share/${PROJECT_NAME})
  install(FILES ros2/bridge.yaml DESTINATION share/${PROJECT_NAME}/ros2)
  install(FILES launch/simulation.launch.py launch/world.launch.py
          DESTINATION share/${PROJECT_NAME}/launch)
  ament_package()
endif()
