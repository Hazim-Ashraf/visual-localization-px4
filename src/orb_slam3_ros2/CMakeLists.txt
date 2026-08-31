cmake_minimum_required(VERSION 3.8)
project(orb_slam3_ros2)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

# ORB_SLAM3 ships no CMake package config. Building the plain upstream library
# locally is not viable on modest hardware (its Examples/ alone add ~40 extra
# executables, and the core library needs Pangolin, which this project does
# not otherwise require) — see the README's "ORB-SLAM3 library" section. This
# workspace instead vendors a pre-built, Pangolin-free ORB_SLAM3 fork under
# src/ORB_SLAM3_prebuilt/ (headers, Vocabulary, and lib/*.so committed as
# binary artifacts). Consumers only need to link libORB_SLAM3.so: ORB_SLAM3's
# own Stereo examples do exactly the same, because the .so already carries its
# OpenCV/Eigen/g2o/DBoW2 dependencies via its own linkage.
get_filename_component(ORB_SLAM3_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../ORB_SLAM3_prebuilt" ABSOLUTE)
set(ORB_SLAM3_LIB "${ORB_SLAM3_ROOT}/lib/libORB_SLAM3.so")

if(NOT EXISTS "${ORB_SLAM3_LIB}")
  message(FATAL_ERROR
    "libORB_SLAM3.so not found at ${ORB_SLAM3_LIB}.\n"
    "See this workspace's README, section 'ORB-SLAM3 library', for how to (re)populate src/ORB_SLAM3_prebuilt/.")
endif()

add_executable(stereo_node src/stereo_node.cpp)

target_include_directories(stereo_node PRIVATE
  ${ORB_SLAM3_ROOT}
  ${ORB_SLAM3_ROOT}/include
  ${ORB_SLAM3_ROOT}/include/CameraModels
  ${ORB_SLAM3_ROOT}/Thirdparty/Sophus
  ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(stereo_node
  ${ORB_SLAM3_LIB}
  ${OpenCV_LIBS}
)

target_compile_definitions(stereo_node PRIVATE
  ORB_SLAM3_ROOT_DIR="${ORB_SLAM3_ROOT}"
)

ament_target_dependencies(stereo_node
  rclcpp
  sensor_msgs
  geometry_msgs
  std_msgs
  cv_bridge
  message_filters
)

# Rediscovers libORB_SLAM3.so at run time (not on the system library search
# path). This only covers stereo_node's own direct dependency: libORB_SLAM3.so
# was itself built with an absolute DT_RUNPATH to its private libDBoW2.so /
# libg2o.so, which takes priority over any RPATH set here. stereo.launch.py
# sets LD_LIBRARY_PATH to this same lib/ directory, which *does* take
# priority over libORB_SLAM3.so's DT_RUNPATH — that is the piece that makes
# the DBoW2/g2o copies vendored here actually get used. Running the plain
# `ros2 run` executable directly (bypassing the launch file) needs the same
# LD_LIBRARY_PATH set by hand, or it silently falls back to whatever path
# libORB_SLAM3.so was originally built against.
set_target_properties(stereo_node PROPERTIES
  BUILD_RPATH "${ORB_SLAM3_ROOT}/lib"
  INSTALL_RPATH "${ORB_SLAM3_ROOT}/lib"
)

install(TARGETS stereo_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
