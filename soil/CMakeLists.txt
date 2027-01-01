cmake_minimum_required(VERSION 3.16)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(lunar_soil LANGUAGES CXX)
  include(CTest)
endif()
option(LUNAR_BUILD_GZ "Build the Gazebo Jetty soil system" ON)

# Independent of Gazebo and the Python ABI, also usable for offline renders.
add_library(LunarObj SHARED ObjWriter.cc)
target_compile_features(LunarObj PRIVATE cxx_std_17)
add_library(LunarRoute SHARED Route.cc)
target_compile_features(LunarRoute PRIVATE cxx_std_17)
install(TARGETS LunarObj LunarRoute LIBRARY DESTINATION lib)

add_library(lunar_contact STATIC Soil.cc)
target_compile_features(lunar_contact PUBLIC cxx_std_17)
set_target_properties(lunar_contact PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(LUNAR_BUILD_GZ)
  # Jetty exports unversioned package names and versioned config files.
  find_package(gz-sim 10 REQUIRED)
  find_package(gz-common 7 REQUIRED COMPONENTS events)
  find_package(gz-plugin 4 REQUIRED COMPONENTS register)
  add_library(LunarSoil SHARED SoilSystem.cc RockerCoupling.cc BenchmarkSystem.cc)
  target_link_libraries(LunarSoil PRIVATE lunar_contact gz-sim::gz-sim gz-plugin::register
                                         gz-common::events)
  install(TARGETS LunarSoil LIBRARY DESTINATION lib)
endif()
if(BUILD_TESTING)
  add_executable(test_lunar_contact test.cc)
  target_link_libraries(test_lunar_contact PRIVATE lunar_contact)
  add_test(NAME lunar_contact COMMAND test_lunar_contact)
  add_executable(track_fixture track_fixture.cc)
  target_link_libraries(track_fixture PRIVATE lunar_contact)
  add_test(NAME lunar_crater_tracks COMMAND track_fixture
           ${CMAKE_CURRENT_BINARY_DIR}/deformation.bin)
endif()
if(BUILD_TESTING AND LUNAR_BUILD_GZ)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME lunar_gazebo_drop COMMAND ${Python3_EXECUTABLE}
           ${CMAKE_CURRENT_SOURCE_DIR}/gazebo_drop.py $<TARGET_FILE:LunarSoil>)
  set_tests_properties(lunar_gazebo_drop PROPERTIES TIMEOUT 60)
  add_test(NAME lunar_gazebo_rover COMMAND ${Python3_EXECUTABLE}
           ${CMAKE_CURRENT_SOURCE_DIR}/gazebo_rover.py $<TARGET_FILE:LunarSoil>)
  set_tests_properties(lunar_gazebo_rover PROPERTIES TIMEOUT 100)
  if(LUNAR_BUILD_ROS AND LUNAR_VENDOR_PYTHON)
    set_tests_properties(lunar_gazebo_drop lunar_gazebo_rover PROPERTIES
      ENVIRONMENT_MODIFICATION
      "PYTHONPATH=path_list_prepend:${PROJECT_BINARY_DIR}/lunar_gazebo_vendor")
  endif()
endif()
add_executable(soil_benchmark EXCLUDE_FROM_ALL benchmark.cc)
target_link_libraries(soil_benchmark PRIVATE lunar_contact)
