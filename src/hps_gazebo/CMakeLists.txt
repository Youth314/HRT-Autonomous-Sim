cmake_minimum_required(VERSION 3.8)
project(hps_gazebo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-plugin1 REQUIRED)
find_package(ignition-math6 REQUIRED)
find_package(ignition-common4 REQUIRED)

# hello plugin
add_library(hello_plugin SHARED
  src/HelloPlugin.cpp
)

ament_target_dependencies(hello_plugin
  ignition-gazebo6
  ignition-plugin1
  ignition-common4
)

install(TARGETS hello_plugin
  LIBRARY DESTINATION lib
)

# current_pose pub plugin
add_library(current_pose_pub_plugin SHARED
  src/racecar/topics/CurrentPosePubPlugin.cpp
)

target_include_directories(current_pose_pub_plugin PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

ament_target_dependencies(current_pose_pub_plugin
  ignition-gazebo6
  ignition-plugin1
  ignition-common4
)

install(TARGETS current_pose_pub_plugin
  LIBRARY DESTINATION lib
)

# racecar core plugin
add_library(racecar_core_plugin SHARED
  src/racecar/RacecarCorePlugin.cpp
  src/racecar/control/RacecarController.cpp
  # 在以下添加控制模型的源文件
)

target_include_directories(racecar_core_plugin PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

ament_target_dependencies(racecar_core_plugin
  ignition-gazebo6
  ignition-plugin1
  ignition-common4
)

target_link_libraries(racecar_core_plugin
  yaml-cpp
)

install(TARGETS racecar_core_plugin
  LIBRARY DESTINATION lib
)

# cone core plugin
add_library(cone_core_plugin SHARED
  src/cone/ConeCorePlugin.cpp
)

target_include_directories(cone_core_plugin PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

ament_target_dependencies(cone_core_plugin
  ignition-gazebo6
  ignition-plugin1
  ignition-common4
)

target_link_libraries(cone_core_plugin
  yaml-cpp
)

install(TARGETS cone_core_plugin
  LIBRARY DESTINATION lib
)

# world core plugin
add_library(world_core_plugin SHARED
  src/world/WorldCorePlugin.cpp
)

target_include_directories(world_core_plugin PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

ament_target_dependencies(world_core_plugin
  ignition-gazebo6
  ignition-plugin1
  ignition-common4
)

install(TARGETS world_core_plugin
  LIBRARY DESTINATION lib
)

# 安装世界文件
install(DIRECTORY worlds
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
