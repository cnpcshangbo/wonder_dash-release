cmake_minimum_required(VERSION 3.8)
project(wonder_dash_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_ros REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  # The runner picks a free ROS domain, so parallel tests cannot see each other.
  foreach(name fake_robot crash)
    add_launch_test(test/test_${name}.launch.py TIMEOUT 120
      RUNNER "${ament_cmake_ros_DIR}/run_test_isolated.py")
  endforeach()
endif()

ament_package()
