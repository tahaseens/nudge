cmake_minimum_required(VERSION 3.16)
project(nudge_sim VERSION 0.1.0)
find_package(ament_cmake REQUIRED)
install(DIRECTORY gazebo isaac DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_gazebo_xacro test/test_gazebo_xacro.py
    APPEND_ENV NUDGE_SIM_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR})
endif()

ament_package()
