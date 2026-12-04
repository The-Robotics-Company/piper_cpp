cmake_minimum_required(VERSION 3.10)
project(piper_x_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  # Bring the stack up on mock hardware and check every controller loads.
  ament_add_test(mock_bringup
    COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test/mock_bringup.sh
    TIMEOUT 120
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
endif()

ament_package()
