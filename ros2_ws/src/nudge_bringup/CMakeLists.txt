cmake_minimum_required(VERSION 3.16)
project(nudge_bringup VERSION 0.1.0)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY nav2 rviz DESTINATION share/${PROJECT_NAME})
install(DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../../config/"
  DESTINATION share/${PROJECT_NAME}/config)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_sim_configuration test/test_sim_configuration.py
    APPEND_ENV
      NUDGE_BRINGUP_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
      NUDGE_SIM_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/../nudge_sim
      NUDGE_REPOSITORY_ROOT=${CMAKE_CURRENT_SOURCE_DIR}/../../..
  )
endif()

ament_package()
