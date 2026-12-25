cmake_minimum_required(VERSION 3.16)
project(urbannav_livo)
find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/urbannav_adapter.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch calibration rviz DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
ament_package()
