cmake_minimum_required(VERSION 3.10)
project(graph_slam)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# RelWithDebInfo als Default, damit gdb-Backtraces (SIGSEGV-Diagnose)
# aussagekraeftig sind. Ueberschreibbar via colcon --cmake-args.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

if(CMAKE_BUILD_TYPE STREQUAL "Debug")
  add_definitions(-DNDEBUG)  # g2o ABI-Kompatibilität: keine Eigen-Asserts
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ROS 2 Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# System Dependencies
find_package(Eigen3 REQUIRED)
find_package(fmt REQUIRED)

# g2o manuell finden (da aus Source installiert nach /usr/local)
find_path(G2O_INCLUDE_DIR g2o/core/sparse_optimizer.h
  PATHS /usr/local/include /usr/include
)
find_library(G2O_CORE_LIBRARY NAMES g2o_core
  PATHS /usr/local/lib /usr/lib
)
find_library(G2O_STUFF_LIBRARY NAMES g2o_stuff
  PATHS /usr/local/lib /usr/lib
)
find_library(G2O_TYPES_SLAM3D_LIBRARY NAMES g2o_types_slam3d
  PATHS /usr/local/lib /usr/lib
)
find_library(G2O_TYPES_SLAM2D_LIBRARY NAMES g2o_types_slam2d
  PATHS /usr/local/lib /usr/lib
)
# CHOLMOD (SuiteSparse): robuster Referenz-Solver fuer g2o; liefert die
# Marginal-Ordering-Permutation, die computeMarginals() braucht.
find_library(G2O_SOLVER_CSPARSE_LIBRARY NAMES g2o_solver_csparse
  PATHS /usr/local/lib /usr/lib
)
find_library(CSPARSE_LIBRARY NAMES cxsparse
  PATHS /usr/lib /usr/local/lib
  PATH_SUFFIXES x86_64-linux-gnu x86_64-linux-gnu/suitesparse suitesparse
)

if(NOT G2O_INCLUDE_DIR OR NOT G2O_CORE_LIBRARY OR NOT G2O_TYPES_SLAM2D_LIBRARY)
  message(FATAL_ERROR "g2o (incl. types_slam2d) not found. Please build g2o in Dockerfile first.")
endif()
if(NOT G2O_SOLVER_CSPARSE_LIBRARY OR NOT CSPARSE_LIBRARY)
  message(FATAL_ERROR
    "g2o_solver_csparse oder cxsparse nicht gefunden. "
    "g2o muss mit CXSparse-Unterstuetzung gebaut sein (libsuitesparse-dev).")
endif()

# Include directories
include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
  ${G2O_INCLUDE_DIR}
)

# Core library: ROS-free graph logic + publishing helpers
add_library(graph_slam_core STATIC
  src/pose_graph.cpp
  src/landmark_manager.cpp
  src/cone_tracker.cpp
  src/state_publisher.cpp
)

target_compile_features(graph_slam_core PUBLIC cxx_std_17)

ament_target_dependencies(graph_slam_core
  rclcpp
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  visualization_msgs
)

target_link_libraries(graph_slam_core
  Eigen3::Eigen
  fmt::fmt
  ${G2O_CORE_LIBRARY}
  ${G2O_STUFF_LIBRARY}
  ${G2O_TYPES_SLAM3D_LIBRARY}
  ${G2O_TYPES_SLAM2D_LIBRARY}
  ${G2O_SOLVER_CSPARSE_LIBRARY}
  ${CSPARSE_LIBRARY}
)

# Executable
add_executable(graph_slam_node
  src/graph_slam_node.cpp
  src/main.cpp
)

target_compile_features(graph_slam_node PRIVATE cxx_std_17)

# ROS 2 Dependencies
ament_target_dependencies(graph_slam_node
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  tf2
  tf2_ros
  visualization_msgs
  std_msgs
)

# Link Libraries
target_link_libraries(graph_slam_node
  graph_slam_core
)

# Test data replay executable (no g2o needed)
add_executable(testdata_replay_node
  src/testdata_replay_node.cpp
  src/testdata_replay_main.cpp
)

ament_target_dependencies(testdata_replay_node
  rclcpp
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  visualization_msgs
)

target_link_libraries(testdata_replay_node
  Eigen3::Eigen
)

# Install
install(TARGETS graph_slam_node testdata_replay_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# Export für andere Pakete
ament_export_include_directories(include)
ament_export_dependencies(rclcpp geometry_msgs nav_msgs sensor_msgs tf2 tf2_ros visualization_msgs std_msgs Eigen3)

ament_package()