cmake_minimum_required(VERSION 3.10)
project(piper_x_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY meshes urdf DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  # Expand every top-level xacro (mock and real hardware) and validate the resulting URDF.
  foreach(model piper_x piper_x_bimanual)
    foreach(mock true false)
      ament_add_test(urdf_${model}_mock_${mock}
        COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test/check_urdf.sh
                ${CMAKE_CURRENT_SOURCE_DIR}/urdf/${model}.urdf.xacro use_mock_hardware:=${mock}
        ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}:$ENV{AMENT_PREFIX_PATH}
        TIMEOUT 60
        GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
    endforeach()
  endforeach()
endif()

ament_package()
