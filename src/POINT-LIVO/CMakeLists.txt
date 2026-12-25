cmake_minimum_required(VERSION 3.16)
project(point_livo)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(vikit_common REQUIRED)
find_package(vikit_ros REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree)
find_package(OpenCV REQUIRED)
find_package(Sophus REQUIRED)
find_package(Boost REQUIRED COMPONENTS thread)
find_package(OpenMP REQUIRED)
find_package(Threads REQUIRED)
find_package(mimalloc QUIET)

set(ros_dependencies rclcpp sensor_msgs geometry_msgs nav_msgs visualization_msgs
  pcl_conversions tf2 tf2_ros livox_ros_driver2 vikit_common vikit_ros cv_bridge image_transport)

# A single package-specific library avoids collisions with FAST-LIVO2's generic
# vio/lio/pre library names when both packages are installed in one workspace.
add_library(point_livo_core STATIC
  src/vio.cpp src/frame.cpp src/visual_point.cpp src/voxel_map.cpp
  src/preprocess.cpp src/IMU_Processing.cpp src/LIVMapper.cpp)
target_include_directories(point_livo_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS}
  ${Sophus_INCLUDE_DIRS} ${vikit_common_INCLUDE_DIRS} ${vikit_ros_INCLUDE_DIRS})
ament_target_dependencies(point_livo_core ${ros_dependencies})
target_compile_definitions(point_livo_core PUBLIC MP_EN MP_PROC_NUM=4)
target_compile_options(point_livo_core PRIVATE -fexceptions)
# Some legacy Sophus installations export variables, others an imported target.
if(TARGET Sophus::Sophus)
  set(point_livo_sophus Sophus::Sophus)
elseif(TARGET Sophus)
  set(point_livo_sophus Sophus)
else()
  set(point_livo_sophus ${Sophus_LIBRARIES})
endif()
target_link_libraries(point_livo_core
  Eigen3::Eigen OpenMP::OpenMP_CXX Threads::Threads
  ${PCL_LIBRARIES} ${OpenCV_LIBRARIES} ${point_livo_sophus}
  ${vikit_common_LIBRARIES} Boost::thread)

add_executable(fastlivo_mapping src/main.cpp)
ament_target_dependencies(fastlivo_mapping ${ros_dependencies})
target_link_libraries(fastlivo_mapping point_livo_core)
if(mimalloc_FOUND)
  target_link_libraries(fastlivo_mapping mimalloc)
endif()

install(TARGETS fastlivo_mapping DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz_cfg DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ros2_port test/test_ros2_port.cpp)
  ament_target_dependencies(test_ros2_port ${ros_dependencies})
  target_link_libraries(test_ros2_port point_livo_core)
  target_compile_definitions(test_ros2_port PRIVATE
    POINT_LIVO_TEST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
endif()
ament_package()
