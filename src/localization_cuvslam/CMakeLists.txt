cmake_minimum_required(VERSION 3.8)
project(localization_cuvslam)

add_compile_options(-Wall -Wextra -Wpedantic)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core)
find_package(Eigen3 REQUIRED)

# The Dockerfile puts NVIDIA's release here. It is not part of this repository.
set(CUVSLAM_ROOT /opt/cuvslam CACHE PATH "Unpacked cuVSLAM C++ release")
find_library(CUVSLAM_LIB cuvslam PATHS ${CUVSLAM_ROOT}/bin NO_DEFAULT_PATH)

if(CUVSLAM_LIB)
  add_executable(cuvslam_node src/cuvslam_node.cpp)
  target_include_directories(cuvslam_node PRIVATE ${CUVSLAM_ROOT}/include)
  target_link_libraries(cuvslam_node ${CUVSLAM_LIB} opencv_core Eigen3::Eigen)
  ament_target_dependencies(cuvslam_node
    rclcpp sensor_msgs nav_msgs tf2_ros tf2_eigen cv_bridge message_filters)
  install(TARGETS cuvslam_node DESTINATION lib/${PROJECT_NAME})
else()
  message(WARNING "No cuVSLAM in ${CUVSLAM_ROOT}: only the unit test is built, not the node.")
endif()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
# One set of filter settings for both backends.
install(FILES ../localization/config/ekf_local.yaml ../localization/config/ekf_global.yaml
  DESTINATION share/${PROJECT_NAME}/config)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_stereo_rules test/test_stereo_rules.cpp)
  target_link_libraries(test_stereo_rules Eigen3::Eigen)
  ament_target_dependencies(test_stereo_rules sensor_msgs)
  if(CUVSLAM_LIB)
    find_package(ament_cmake_pytest REQUIRED)
    ament_add_pytest_test(test_node_smoke test/test_node_smoke.py)  # skipped without a GPU
  endif()
endif()

ament_package()
