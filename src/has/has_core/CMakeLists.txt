cmake_minimum_required(VERSION 3.8)
project(has_core)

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
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2 REQUIRED)
# ROS2 消息（包括标准消息，仿真自定义消息，以及其他第三方消息）
find_package(has_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(autoware_msgs REQUIRED)
find_package(jsk_recognition_msgs REQUIRED)
find_package(ins_msgs REQUIRED)
find_package(lidar_msgs REQUIRED)
find_package(can_msgs REQUIRED)
# ros_gz 相关包
find_package(ros_gz REQUIRED)
find_package(ros_gz_bridge REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(foxglove_msgs REQUIRED)
# 其他第三方库
find_package(nlohmann_json REQUIRED)
find_package(yaml-cpp REQUIRED)

# command_sub_node
add_executable(command_sub_node
  app/CommandSubNodeMain.cpp
  src/topics/CommandSubNode.cpp
)

target_include_directories(command_sub_node PUBLIC
  include
)

ament_target_dependencies(command_sub_node
  rclcpp
  std_msgs
  std_srvs
  autoware_msgs
  geometry_msgs
  ament_index_cpp
)

install(TARGETS
  command_sub_node
  DESTINATION lib/${PROJECT_NAME}
)

# tf_pub_node
add_executable(tf_pub_node
  app/TFPubNodeMain.cpp
  src/topics/TFPubNode.cpp
)

target_include_directories(tf_pub_node PUBLIC
  include
)

target_link_libraries(tf_pub_node
  yaml-cpp
)

ament_target_dependencies(tf_pub_node
  rclcpp
  std_msgs
  std_srvs
  tf2
  tf2_msgs
  nav_msgs
  geometry_msgs
  ament_index_cpp
)

install(TARGETS
  tf_pub_node
  DESTINATION lib/${PROJECT_NAME}
)

# racecar_mesh_pub_node
add_executable(racecar_mesh_pub_node
  app/RacecarMeshPubNodeMain.cpp
  src/topics/RacecarMeshPubNode.cpp
)

target_include_directories(racecar_mesh_pub_node PUBLIC
  include
)

target_link_libraries(racecar_mesh_pub_node
  yaml-cpp
)

ament_target_dependencies(racecar_mesh_pub_node
  rclcpp
  std_msgs
  std_srvs
  foxglove_msgs
  nav_msgs
  geometry_msgs
  ament_index_cpp
)

install(TARGETS
  racecar_mesh_pub_node
  DESTINATION lib/${PROJECT_NAME}
)

# cone_mesh_pub_node
add_executable(cone_mesh_pub_node
  app/ConeMeshPubNodeMain.cpp
  src/topics/ConeMeshPubNode.cpp
)

target_include_directories(cone_mesh_pub_node PUBLIC
  include
)

target_link_libraries(cone_mesh_pub_node
  yaml-cpp
)

ament_target_dependencies(cone_mesh_pub_node
  rclcpp
  std_msgs
  std_srvs
  foxglove_msgs
  geometry_msgs
  ament_index_cpp
)

install(TARGETS
  cone_mesh_pub_node
  DESTINATION lib/${PROJECT_NAME}
)

# ground_truth_pub_node
add_executable(ground_truth_pub_node
  app/GroundTruthPubNodeMain.cpp
  src/topics/GroundTruthPubNode.cpp
)

target_include_directories(ground_truth_pub_node PUBLIC
  include
)

target_link_libraries(ground_truth_pub_node
  yaml-cpp
)

ament_target_dependencies(ground_truth_pub_node
  ament_index_cpp
  geometry_msgs
  jsk_recognition_msgs
  rclcpp
  std_msgs
  std_srvs
)

install(TARGETS
  ground_truth_pub_node
  DESTINATION lib/${PROJECT_NAME}
)

# final_waypoints_pub_node
add_executable(final_waypoints_pub_node
  app/FinalWaypointsPubNodeMain.cpp
  src/topics/FinalWaypointsPubNode.cpp
)

target_include_directories(final_waypoints_pub_node PUBLIC
  include
)

target_link_libraries(final_waypoints_pub_node
  yaml-cpp
)

ament_target_dependencies(final_waypoints_pub_node
  ament_index_cpp
  rclcpp
  std_msgs
  std_srvs
  autoware_msgs
  geometry_msgs
  nav_msgs
  nlohmann_json
  yaml-cpp
)

install(TARGETS
  final_waypoints_pub_node
  DESTINATION lib/${PROJECT_NAME}
)

# planning_simulator_node
add_executable(planning_simulator_node
  app/PlanningSimulatorNodeMain.cpp
  src/topics/PlanningSimulatorNode.cpp
)

target_include_directories(planning_simulator_node PUBLIC
  include
)

target_link_libraries(planning_simulator_node
  yaml-cpp
)

ament_target_dependencies(planning_simulator_node
  ament_index_cpp
  rclcpp
  std_srvs
  autoware_msgs
  geometry_msgs
  nav_msgs
  std_msgs
  tf2
)

install(TARGETS
  planning_simulator_node
  DESTINATION lib/${PROJECT_NAME}
)

# sense_cone_bbox_pub_node
add_executable(sense_cone_bbox_pub_node
  app/SenseConeBBoxPubNodeMain.cpp
  src/topics/sense_cone_bbox_pub/SenseConeBBoxPubNode.cpp
  src/topics/sense_cone_bbox_pub/SenseConeBBoxMapProcessor.cpp
)

target_include_directories(sense_cone_bbox_pub_node PUBLIC
  include
)

ament_target_dependencies(sense_cone_bbox_pub_node
  ament_index_cpp
  geometry_msgs
  jsk_recognition_msgs
  nav_msgs
  nlohmann_json
  rclcpp
  std_msgs
  std_srvs
  sensor_msgs
  tf2
  tf2_msgs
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
  src/topics/SenseConeBBoxMarkerNode.cpp
)

target_include_directories(sense_cone_bbox_marker_node PUBLIC
  include
)

ament_target_dependencies(sense_cone_bbox_marker_node
  jsk_recognition_msgs
  rclcpp
  std_srvs
  std_msgs
  visualization_msgs
  ament_index_cpp
)

install(TARGETS
  sense_cone_bbox_marker_node
  DESTINATION lib/${PROJECT_NAME}
)

# ins_output_pub_node
add_executable(ins_output_pub_node
  app/INSOutputPubNodeMain.cpp
  src/topics/INSOutputPubNode.cpp
)

target_include_directories(ins_output_pub_node PUBLIC
  include
)

target_link_libraries(ins_output_pub_node
  yaml-cpp
)

ament_target_dependencies(ins_output_pub_node
  rclcpp
  std_msgs
  std_srvs
  tf2
  nav_msgs
  ins_msgs
  ament_index_cpp
  yaml-cpp
)

install(TARGETS
  ins_output_pub_node
  DESTINATION lib/${PROJECT_NAME}
)

# ins_output_map_pub_node
add_executable(ins_output_map_pub_node
  app/INSOutputMapPubNodeMain.cpp
  src/topics/INSOutputMapPubNode.cpp
)

target_include_directories(ins_output_map_pub_node PUBLIC
  include
)

ament_target_dependencies(ins_output_map_pub_node
  rclcpp
  std_msgs
  std_srvs
  geometry_msgs
  ins_msgs
  tf2
  ament_index_cpp
)

install(TARGETS
  ins_output_map_pub_node
  DESTINATION lib/${PROJECT_NAME}
)

# lidar_output_pub_node
add_executable(lidar_output_pub_node
  app/LidarOutputPubNodeMain.cpp
  src/topics/lidar_output_pub/LidarOutputPubNode.cpp
  src/topics/lidar_output_pub/LidarOutputMapProcessor.cpp
)

target_include_directories(lidar_output_pub_node PUBLIC
  include
)

ament_target_dependencies(lidar_output_pub_node
  rclcpp
  std_srvs
  std_msgs
  lidar_msgs
  nav_msgs
  geometry_msgs
  jsk_recognition_msgs
  nlohmann_json
  ament_index_cpp
  yaml-cpp
  tf2
  tf2_msgs
)

target_link_libraries(lidar_output_pub_node
  yaml-cpp
)

install(TARGETS
  lidar_output_pub_node
  DESTINATION lib/${PROJECT_NAME}
)

# lidar_output_marker_node
add_executable(lidar_output_marker_node
  app/LidarOutputMarkerNodeMain.cpp
  src/topics/LidarOutputMarkerNode.cpp
)

target_include_directories(lidar_output_marker_node PUBLIC
  include
)

ament_target_dependencies(lidar_output_marker_node
  rclcpp
  std_srvs
  std_msgs
  lidar_msgs
  jsk_recognition_msgs
  visualization_msgs
  ament_index_cpp
)

install(TARGETS
  lidar_output_marker_node
  DESTINATION lib/${PROJECT_NAME}
)

# current_pose_pub_node
add_executable(current_pose_pub_node
  app/CurrentPosePubNodeMain.cpp
  src/topics/CurrentPosePubNode.cpp
)

target_include_directories(current_pose_pub_node PUBLIC
  include
)

target_link_libraries(current_pose_pub_node
  yaml-cpp
)

ament_target_dependencies(current_pose_pub_node
  rclcpp
  std_msgs
  std_srvs
  tf2
  geometry_msgs
  nav_msgs
  ament_index_cpp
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
  has_msgs
  std_msgs
  std_srvs
  ament_index_cpp
)

install(TARGETS
  racecar_state_node
  DESTINATION lib/${PROJECT_NAME}
)

# ecu_msg_pub_node
add_executable(ecu_msg_pub_node
  app/EcuMsgPubNodeMain.cpp
  src/racecar/EcuMsgPubNode.cpp
)

target_include_directories(ecu_msg_pub_node PUBLIC
  include
)

ament_target_dependencies(ecu_msg_pub_node
  rclcpp
  std_srvs
  std_msgs
  can_msgs
  ament_index_cpp
)

install(TARGETS
  ecu_msg_pub_node
  DESTINATION lib/${PROJECT_NAME}
)

# randomize_start_pose_node
add_executable(randomize_start_pose_node
  app/RandomizeStartPoseNodeMain.cpp
  src/topics/RandomizeStartPoseNode.cpp
)

target_include_directories(randomize_start_pose_node PUBLIC
  include
)

target_link_libraries(randomize_start_pose_node
  yaml-cpp
)

ament_target_dependencies(randomize_start_pose_node
  ament_index_cpp
  rclcpp
  std_msgs
  std_srvs
)

install(TARGETS
  randomize_start_pose_node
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

# 安装 JSON schema 文件
install(DIRECTORY
  schemas
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  # PathSampler 黄金向量回放测试（曲线数学纯函数，项目首批单元测试）
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(path_sampler_test test/PathSamplerTest.cpp)
  target_include_directories(path_sampler_test PUBLIC include)
  target_compile_definitions(path_sampler_test PRIVATE
    PATH_GOLDEN_JSON="${CMAKE_CURRENT_SOURCE_DIR}/schemas/testdata/path_golden.json")
  ament_target_dependencies(path_sampler_test nlohmann_json)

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
# 导出头文件目录与依赖，供 has_gazebo 等下游包使用 common/ 中的工具类
ament_export_include_directories(include)
ament_export_dependencies(ament_index_cpp)


ament_package()
