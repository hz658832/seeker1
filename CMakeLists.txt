cmake_minimum_required(VERSION 3.10)
project(seeker)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# 依赖
find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(stereo_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

if(TARGET yaml-cpp::yaml-cpp)
  set(YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
  set(YAML_CPP_TARGET yaml-cpp)
endif()

# 根据架构设置库目录
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86")
  set(LIB_DIR "libs/x86")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  set(LIB_DIR "libs/arm64")
endif()

link_directories(${LIB_DIR})

# ---------------------------------------------------------------------------
# Driver component (seeker::SeekerNode) + standalone executable seeker_node
# ---------------------------------------------------------------------------
add_library(seeker_driver_component SHARED
  src/seeker_driver.cpp
)
target_include_directories(seeker_driver_component PRIVATE
  include
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(seeker_driver_component
  rclcpp::rclcpp
  rclcpp_components::component
  ${OpenCV_LIBRARIES}
  ${sensor_msgs_TARGETS}
  ${stereo_msgs_TARGETS}
  cv_bridge::cv_bridge
  image_transport::image_transport
  seeker
  usb-1.0
)
rclcpp_components_register_node(seeker_driver_component
  PLUGIN "seeker::SeekerNode"
  EXECUTABLE seeker_node
)

# ---------------------------------------------------------------------------
# Processing components: stereo rectification, panorama stitching and
# disparity -> depth. They do not need the device.
# ---------------------------------------------------------------------------
add_library(seeker_processing_components SHARED
  src/stereo_undistort_node.cpp
  src/image_concat_node.cpp
  src/disparity_to_depth_node.cpp
)
target_include_directories(seeker_processing_components PRIVATE
  src
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(seeker_processing_components
  rclcpp::rclcpp
  rclcpp_components::component
  ${OpenCV_LIBRARIES}
  ${sensor_msgs_TARGETS}
  ${stereo_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  cv_bridge::cv_bridge
  image_transport::image_transport
  message_filters::message_filters
  tf2_ros::tf2_ros
  Eigen3::Eigen
  ${YAML_CPP_TARGET}
)
rclcpp_components_register_node(seeker_processing_components
  PLUGIN "seeker::StereoUndistortNode"
  EXECUTABLE stereo_undistort_node
)
rclcpp_components_register_node(seeker_processing_components
  PLUGIN "seeker::ImageConcatNode"
  EXECUTABLE image_concat_node
)
rclcpp_components_register_node(seeker_processing_components
  PLUGIN "seeker::DisparityToDepthNode"
  EXECUTABLE disparity_to_depth_node
)

# 安装规则
install(TARGETS seeker_driver_component seeker_processing_components
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(FILES
  ${LIB_DIR}/libseeker.so
  DESTINATION lib/
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY ./config/ DESTINATION share/${PROJECT_NAME}/config/)

ament_package()
