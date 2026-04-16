cmake_minimum_required(VERSION 3.8)
project(hps_core)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 设置导出编译命令，以便于使用 clangd 进行代码分析和智能提示
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 设置 C++ 标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2 REQUIRED)
# ROS2 消息（包括标准消息，仿真自定义消息，以及其他第三方消息）
find_package(hps_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(ins_msgs REQUIRED)
find_package(autoware_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
# ros_gz 相关包
find_package(ros_gz REQUIRED)
find_package(ros_gz_bridge REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
# 其他第三方库
find_package(nlohmann_json REQUIRED)
find_package(yaml-cpp REQUIRED)

# hps_core_node
add_executable(hps_core_node
  src/HpsCoreNode.cpp
  app/HpsCoreNodeMain.cpp
)

target_include_directories(hps_core_node PUBLIC
  include
)

ament_target_dependencies(hps_core_node
  rclcpp
  hps_msgs
  std_msgs
  std_srvs
  lifecycle_msgs
)

install(TARGETS
  hps_core_node
  DESTINATION lib/${PROJECT_NAME}
)

# algo_sim_bridge_node
add_executable(algo_sim_bridge_node
  app/AlgoSimBridgeNodeMain.cpp
  src/algo_sim_bridge/AlgoSimBridgeNode.cpp
)

target_include_directories(algo_sim_bridge_node PUBLIC
  include
)

ament_target_dependencies(algo_sim_bridge_node
  rclcpp
  autoware_msgs
  geometry_msgs
  nav_msgs
)

install(TARGETS
  algo_sim_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

# tf_pub_node
add_executable(tf_pub_node
  app/TFPubNodeMain.cpp
  src/algo_sim_bridge/TFPubNode.cpp
)

target_include_directories(tf_pub_node PUBLIC
  include
)

target_link_libraries(tf_pub_node
  yaml-cpp
)

ament_target_dependencies(tf_pub_node
  rclcpp
  tf2
  tf2_msgs
  geometry_msgs
  ament_index_cpp
)

install(TARGETS
  tf_pub_node
  DESTINATION lib/${PROJECT_NAME}
)

# waypoints_pub_node
add_executable(waypoints_pub_node
  app/WayPointsPubNodeMain.cpp
  src/track/WayPointsPubNode.cpp
)

target_include_directories(waypoints_pub_node PUBLIC
  include
)

ament_target_dependencies(waypoints_pub_node
  rclcpp
  autoware_msgs
  nlohmann_json
  yaml-cpp
)

install(TARGETS
  waypoints_pub_node
  DESTINATION lib/${PROJECT_NAME}
)

# sense_cone_bbox_pub_node
add_executable(sense_cone_bbox_pub_node
  app/SenseConeBBoxPubNodeMain.cpp
  src/track/SenseConeBBoxPubNode.cpp
)

target_include_directories(sense_cone_bbox_pub_node PUBLIC
  include
)

ament_target_dependencies(sense_cone_bbox_pub_node
  rclcpp
  sensor_msgs
  nav_msgs
  tf2_msgs
  vision_msgs
  tf2
  ament_index_cpp
  nlohmann_json
  yaml-cpp
)

target_link_libraries(sense_cone_bbox_pub_node
  yaml-cpp
)

install(TARGETS
  sense_cone_bbox_pub_node
  DESTINATION lib/${PROJECT_NAME}
)

# sense_cone_bbox_marker_node
add_executable(sense_cone_bbox_marker_node
  app/SenseConeBBoxMarkerNodeMain.cpp
  src/track/SenseConeBBoxMarkerNode.cpp
)

target_include_directories(sense_cone_bbox_marker_node PUBLIC
  include
)

ament_target_dependencies(sense_cone_bbox_marker_node
  rclcpp
  std_msgs
  vision_msgs
  visualization_msgs
)

install(TARGETS
  sense_cone_bbox_marker_node
  DESTINATION lib/${PROJECT_NAME}
)

# ins_output_pub_node
add_executable(ins_output_pub_node
  app/INSOutputPubNodeMain.cpp
  src/racecar/INSOutputPubNode.cpp
)

target_include_directories(ins_output_pub_node PUBLIC
  include
)

ament_target_dependencies(ins_output_pub_node
  rclcpp
  tf2
  nav_msgs
  ins_msgs
)

install(TARGETS
  ins_output_pub_node
  DESTINATION lib/${PROJECT_NAME}
)

# current_pose_pub_node
add_executable(current_pose_pub_node
  app/CurrentPosePubNodeMain.cpp
  src/racecar/CurrentPosePubNode.cpp
)

target_include_directories(current_pose_pub_node PUBLIC
  include
)

target_link_libraries(current_pose_pub_node
  yaml-cpp
)

ament_target_dependencies(current_pose_pub_node
  rclcpp
  tf2
  geometry_msgs
  nav_msgs
)

install(TARGETS
  current_pose_pub_node
  DESTINATION lib/${PROJECT_NAME}
)

# racecar_state_node
add_executable(racecar_state_node
  app/RacecarStateNodeMain.cpp
  src/racecar/RacecarStateNode.cpp
)

target_include_directories(racecar_state_node PUBLIC
  include
)

ament_target_dependencies(racecar_state_node
  rclcpp
  hps_msgs
  std_msgs
  std_srvs
)

install(TARGETS
  racecar_state_node
  DESTINATION lib/${PROJECT_NAME}
)

# keyboard_control_node
add_executable(keyboard_control_node
  app/KeyboardControlNodeMain.cpp
)

target_include_directories(keyboard_control_node PUBLIC
  include
)

ament_target_dependencies(keyboard_control_node
  rclcpp
  autoware_msgs
)

install(TARGETS
  keyboard_control_node
  DESTINATION lib/${PROJECT_NAME}
)


# 安装头文件
install(
  DIRECTORY include/
  DESTINATION include/
)

# 安装 launch 文件
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

# 安装配置文件
install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}
)

# 安装赛道文件
install(DIRECTORY
  tracks
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
