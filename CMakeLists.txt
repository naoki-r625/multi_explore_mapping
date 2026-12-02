cmake_minimum_required(VERSION 3.8)
project(multi_explore_mapping)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# C++17 を指定（Eigen3 推奨）
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ==================== Find Dependencies ====================
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)

# ✅ ICP 実装に必要な依存を追加
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common search kdtree segmentation)

# switch_logic.py 等(ROS非依存のPythonモジュール)を share ではなく site-packages 相当に
# インストールし、scripts/ の実行ファイルや他パッケージから `import multi_explore_mapping...`
# できるようにする。
ament_python_install_package(${PROJECT_NAME})

# ==================== Include Directories ====================
include_directories(include)

# ==================== Build C++ Libraries ====================

# ✅ ICP ライブラリ
add_library(icp_lib
  src/icp.cpp
)

target_link_libraries(icp_lib
  Eigen3::Eigen
  ${OpenCV_LIBRARIES}
)

# Voronoi 担当領域分割ライブラリ (sensor_explore_node / frontier_explore_node /
# voronoi_partition_node の3実行体から共通で使うため、実行体ごとにコンパイル
# するのではなくライブラリとして共有する)
add_library(voronoi_lib
  src/voronoi_partition.cpp
)
target_include_directories(voronoi_lib PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
ament_target_dependencies(voronoi_lib
  nav_msgs
)

# LiDARギャップ抽出ライブラリ (docs/gap_extraction_spec.md の移植)。
# sensor_processor.cpp から使う。golden データでの検証用実行体からも使うため、
# sensor_explore_node 等とは独立したライブラリにしてある。
add_library(gap_extraction_lib
  src/gap_extraction.cpp
)
target_include_directories(gap_extraction_lib PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
ament_target_dependencies(gap_extraction_lib
  sensor_msgs
)

# ==================== Build C++ Executables ====================

# 1. Sensor Explore Node
add_executable(sensor_explore_node
  src/sensor_explore_node.cpp
  src/sensor_processor.cpp
  src/vfh_avoidance.cpp
  src/cluster_detector.cpp
)
ament_target_dependencies(sensor_explore_node
  rclcpp
  geometry_msgs
  sensor_msgs
  nav_msgs
  visualization_msgs
  tf2_ros
  tf2_geometry_msgs
)
target_include_directories(sensor_explore_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(sensor_explore_node
  ${PCL_LIBRARIES}
  voronoi_lib
  gap_extraction_lib
)

# 2. Explore Supervisor
add_executable(explore_supervisor src/explore_supervisor.cpp)
ament_target_dependencies(explore_supervisor
  rclcpp
  nav_msgs
  geometry_msgs
  std_srvs
)

# ✅ 3. ICP Map Matching Node
add_executable(icp_map_matching_node
  src/icp_map_matching_node.cpp
)

target_link_libraries(icp_map_matching_node
  icp_lib
  ${OpenCV_LIBRARIES}
  Eigen3::Eigen
)

ament_target_dependencies(icp_map_matching_node
  rclcpp
  nav_msgs
  sensor_msgs
  geometry_msgs
  tf2_ros
  tf2_geometry_msgs
  cv_bridge
)

# 4. Sensor Move-Base Explore Node (Nav2 action-based, same frontier algorithm)
add_executable(sensor_mb_explore_node
  src/sensor_mb_explore_node.cpp
  src/sensor_processor.cpp
  src/vfh_avoidance.cpp
  src/cluster_detector.cpp
)
ament_target_dependencies(sensor_mb_explore_node
  rclcpp
  rclcpp_action
  geometry_msgs
  sensor_msgs
  nav_msgs
  nav2_msgs
  visualization_msgs
  tf2_ros
  tf2_geometry_msgs
)
target_include_directories(sensor_mb_explore_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(sensor_mb_explore_node
  ${PCL_LIBRARIES}
  voronoi_lib
  gap_extraction_lib
)

add_executable(frontier_explore_node src/frontier_explore_node.cpp)
ament_target_dependencies(frontier_explore_node
  rclcpp
  rclcpp_action
  nav_msgs
  geometry_msgs
  nav2_msgs
  tf2_ros
  tf2_geometry_msgs
  visualization_msgs
  )
target_link_libraries(frontier_explore_node
  voronoi_lib
)

# 5. Ghost Filter Node (他ロボットをスキャンから除去してSLAMゴーストを防ぐ)
add_executable(ghost_filter_node src/ghost_filter_node.cpp)
ament_target_dependencies(ghost_filter_node
  rclcpp
  sensor_msgs
  tf2_ros
  tf2_geometry_msgs
)

# 6. Voronoi Partition Node (統合地図上でロボットごとの担当領域を計算・配信)
add_executable(voronoi_partition_node
  src/voronoi_partition_node.cpp
)
ament_target_dependencies(voronoi_partition_node
  rclcpp
  nav_msgs
  geometry_msgs
  visualization_msgs
  tf2_ros
  tf2_geometry_msgs
)
target_include_directories(voronoi_partition_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(voronoi_partition_node
  voronoi_lib
)

# ==================== Install ====================
install(TARGETS
  sensor_explore_node
  sensor_mb_explore_node
  explore_supervisor
  icp_map_matching_node
  frontier_explore_node
  ghost_filter_node
  voronoi_partition_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  include/
  DESTINATION include
)

install(DIRECTORY
  launch
  worlds
  models
  config
  scripts
  DESTINATION share/${PROJECT_NAME}/
)

# launch から import する / ros2 run で直接叩けるようにする
install(PROGRAMS
  scripts/rmf_world_tools.py
  scripts/explore_mode_monitor.py
  scripts/make_ground_truth_map.py
  DESTINATION lib/${PROJECT_NAME}
)

# ==================== Testing ====================
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # gap_extraction の golden データ照合(ament test化はせず、手動実行する
  # 検証ツールとしてビルドだけする。colcon test 時間に影響させないため)。
  add_executable(test_gap_extraction test/test_gap_extraction.cpp)
  target_include_directories(test_gap_extraction PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  )
  target_link_libraries(test_gap_extraction gap_extraction_lib)
  ament_target_dependencies(test_gap_extraction sensor_msgs)

  # switch_logic.py (探査モード切り替えの判定ロジック、ROS非依存)の単体テスト
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_switch_logic test/test_switch_logic.py)
endif()

ament_package()