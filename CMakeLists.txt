cmake_minimum_required(VERSION 3.8)
project(tb3_pose_mixer)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/pose_mixer.py
  scripts/marvelmind_bridge.py
  scripts/imu_relay.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
