cmake_minimum_required(VERSION 3.8)
project(robot_calibration)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/calibration_record.py
  scripts/build_calibration_record.py
  scripts/show_calibration.py
  scripts/make_checkerboard.py
  scripts/calibrate_camera.py
  scripts/calibrate_imu.py
  scripts/calibrate_camera_imu.py
  scripts/install_imu_direct.sh
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest QUIET)
  if(ament_cmake_pytest_FOUND)
    ament_add_pytest_test(test_calibration_record test/test_calibration_record.py
      TIMEOUT 60
      WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/scripts)
  endif()
endif()

ament_package()
