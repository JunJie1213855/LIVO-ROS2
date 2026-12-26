cmake_minimum_required(VERSION 3.16)
project(lvi_sam)

######################
### Cmake flags
######################
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g -pthread")

######################
### Packages
######################
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(livox_ros_driver2 REQUIRED)

find_package(OpenMP REQUIRED)
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Ceres REQUIRED)
find_package(GTSAM REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem program_options system timer)

######################
### Message generation
######################
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CloudInfo.msg"
  DEPENDENCIES std_msgs sensor_msgs geometry_msgs nav_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

######################
### Includes
######################
set(LVI_SAM_DEPS
  rclcpp std_msgs sensor_msgs geometry_msgs nav_msgs visualization_msgs
  cv_bridge pcl_conversions tf2 tf2_ros tf2_geometry_msgs ament_index_cpp
)

set(LIVOX_DEPS livox_ros_driver2)

include_directories(
    ${PCL_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
    ${CERES_INCLUDE_DIRS}
    ${Boost_INCLUDE_DIRS}
    ${GTSAM_INCLUDE_DIRS}
    src/lidar_odometry
    src/visual_odometry
    src/visual_odometry/visual_feature
    src/visual_odometry/visual_feature/camera_models
    src/visual_odometry/visual_estimator
    src/visual_odometry/visual_loop
)

link_directories(
    ${PCL_LIBRARY_DIRS}
    ${OpenCV_LIBRARY_DIRS}
    ${GTSAM_LIBRARY_DIRS}
)

add_definitions(${PCL_DEFINITIONS})

######################
### visual odometry
######################
file(GLOB visual_feature_files
    "src/visual_odometry/visual_feature/*.cpp"
    "src/visual_odometry/visual_feature/camera_models/*.cc"
)
file(GLOB visual_odometry_files
    "src/visual_odometry/visual_estimator/*.cpp"
    "src/visual_odometry/visual_estimator/factor/*.cpp"
    "src/visual_odometry/visual_estimator/initial/*.cpp"
    "src/visual_odometry/visual_estimator/utility/*.cpp"
)
file(GLOB visual_loop_files
    "src/visual_odometry/visual_loop/*.cpp"
    "src/visual_odometry/visual_loop/utility/*.cpp"
    "src/visual_odometry/visual_loop/ThirdParty/*.cpp"
    "src/visual_odometry/visual_loop/ThirdParty/DBoW/*.cpp"
    "src/visual_odometry/visual_loop/ThirdParty/DUtils/*.cpp"
    "src/visual_odometry/visual_loop/ThirdParty/DVision/*.cpp"
    "src/visual_odometry/visual_feature/camera_models/*.cc"
)
# Visual Feature Tracker
add_executable(${PROJECT_NAME}_visual_feature ${visual_feature_files})
ament_target_dependencies(${PROJECT_NAME}_visual_feature ${LVI_SAM_DEPS})
target_link_libraries(${PROJECT_NAME}_visual_feature ${PCL_LIBRARIES} ${OpenCV_LIBS} ${CERES_LIBRARIES} yaml-cpp)
# Visual Odometry
add_executable(${PROJECT_NAME}_visual_odometry ${visual_odometry_files})
ament_target_dependencies(${PROJECT_NAME}_visual_odometry ${LVI_SAM_DEPS})
target_link_libraries(${PROJECT_NAME}_visual_odometry ${PCL_LIBRARIES} ${OpenCV_LIBS} ${CERES_LIBRARIES} yaml-cpp)
# Visual Lopp
add_executable(${PROJECT_NAME}_visual_loop ${visual_loop_files})
ament_target_dependencies(${PROJECT_NAME}_visual_loop ${LVI_SAM_DEPS})
target_link_libraries(${PROJECT_NAME}_visual_loop ${PCL_LIBRARIES} ${OpenCV_LIBS} ${CERES_LIBRARIES} yaml-cpp)

######################
### lidar odometry
######################

# IMU Preintegration
add_executable(${PROJECT_NAME}_imuPreintegration src/lidar_odometry/imuPreintegration.cpp)
ament_target_dependencies(${PROJECT_NAME}_imuPreintegration ${LVI_SAM_DEPS})
target_link_libraries(${PROJECT_NAME}_imuPreintegration ${cpp_typesupport_target} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES} gtsam yaml-cpp Boost::timer)
# Range Image Projection
add_executable(${PROJECT_NAME}_imageProjection src/lidar_odometry/imageProjection.cpp)
ament_target_dependencies(${PROJECT_NAME}_imageProjection ${LVI_SAM_DEPS})
target_link_libraries(${PROJECT_NAME}_imageProjection ${cpp_typesupport_target} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES} yaml-cpp)
# Feature Association
add_executable(${PROJECT_NAME}_featureExtraction src/lidar_odometry/featureExtraction.cpp)
ament_target_dependencies(${PROJECT_NAME}_featureExtraction ${LVI_SAM_DEPS})
target_link_libraries(${PROJECT_NAME}_featureExtraction ${cpp_typesupport_target} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES} yaml-cpp)
# Mapping Optimization
add_executable(${PROJECT_NAME}_mapOptmization src/lidar_odometry/mapOptmization.cpp)
ament_target_dependencies(${PROJECT_NAME}_mapOptmization ${LVI_SAM_DEPS})
target_compile_options(${PROJECT_NAME}_mapOptmization PRIVATE ${OpenMP_CXX_FLAGS})
target_link_libraries(${PROJECT_NAME}_mapOptmization ${cpp_typesupport_target} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES} ${OpenMP_CXX_FLAGS} gtsam yaml-cpp Boost::timer)
# Livox CustomMsg -> PointCloud2 converter (R3Live adaptation)
add_executable(${PROJECT_NAME}_livox_converter src/lidar_odometry/livox_converter.cpp)
ament_target_dependencies(${PROJECT_NAME}_livox_converter ${LVI_SAM_DEPS} ${LIVOX_DEPS})
target_link_libraries(${PROJECT_NAME}_livox_converter ${PCL_LIBRARIES})

######################
### Install
######################
install(TARGETS
  ${PROJECT_NAME}_visual_feature
  ${PROJECT_NAME}_visual_odometry
  ${PROJECT_NAME}_visual_loop
  ${PROJECT_NAME}_imuPreintegration
  ${PROJECT_NAME}_imageProjection
  ${PROJECT_NAME}_featureExtraction
  ${PROJECT_NAME}_mapOptmization
  ${PROJECT_NAME}_livox_converter
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
