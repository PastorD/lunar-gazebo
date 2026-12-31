# Keep third-party wheels private to the simulator. Adding this directory to
# the global ROS PYTHONPATH could change NumPy and protobuf for unrelated nodes.
option(LUNAR_VENDOR_PYTHON "Install locked Python dependencies for ROS executables" ON)

function(lunar_install_runtime)
  if(NOT LUNAR_VENDOR_PYTHON)
    return()
  endif()
  find_program(LUNAR_UV uv REQUIRED)
  find_package(Python3 3.11 REQUIRED COMPONENTS Interpreter)
  set(vendor "${CMAKE_CURRENT_BINARY_DIR}/lunar_gazebo_vendor")
  set(requirements "${CMAKE_CURRENT_BINARY_DIR}/lunar-requirements.txt")
  set(stamp "${CMAKE_CURRENT_BINARY_DIR}/lunar-runtime.stamp")
  add_custom_command(
    OUTPUT "${stamp}"
    COMMAND "${LUNAR_UV}" export --locked --no-default-groups --no-emit-project
            --python "${Python3_EXECUTABLE}" --no-header --quiet --output-file "${requirements}"
    COMMAND "${LUNAR_UV}" pip sync --require-hashes --only-binary=:all:
            --python "${Python3_EXECUTABLE}" --target "${vendor}" --link-mode copy "${requirements}"
    COMMAND "${CMAKE_COMMAND}" -E touch "${stamp}"
    DEPENDS pyproject.toml uv.lock "${CMAKE_CURRENT_FUNCTION_LIST_FILE}" "${Python3_EXECUTABLE}"
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    COMMENT "Installing locked simulator dependencies for Python ${Python3_VERSION}"
    VERBATIM)
  add_custom_target(lunar_runtime ALL DEPENDS "${stamp}")
  install(DIRECTORY "${vendor}/" DESTINATION lib/lunar_gazebo_vendor
          PATTERN "bin" EXCLUDE PATTERN "__pycache__" EXCLUDE)
endfunction()
