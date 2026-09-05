cmake_minimum_required(VERSION 3.8)
project(has_gazebo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(yaml-cpp REQUIRED)
# Gazebo 版本门控：Humble=Fortress(ignition-*)，Jazzy=Harmonic(gz-sim*)
if("$ENV{ROS_DISTRO}" STREQUAL "jazzy")
  find_package(gz-sim8 REQUIRED)
  find_package(gz-plugin2 REQUIRED)
  find_package(gz-math7 REQUIRED)
  # 注意：ros-jazzy-ros-gz 的 vendor 依赖链是 gz-common5（非 gz-common6）
  find_package(gz-common5 REQUIRED)
  add_compile_definitions(HAS_GAZEBO_JAZZY)
  set(HAS_GZ_DEPS gz-sim8 gz-plugin2 gz-common5)
else()
  find_package(ignition-gazebo6 REQUIRED)
  find_package(ignition-plugin1 REQUIRED)
  find_package(ignition-math6 REQUIRED)
  find_package(ignition-common4 REQUIRED)
  set(HAS_GZ_DEPS ignition-gazebo6 ignition-plugin1 ignition-common4)
endif()
# has_core 提供 TrackProvider / LaunchConfig 等 common 工具类（header-only）
find_package(has_core REQUIRED)
find_package(ament_index_cpp REQUIRED)

# odom pub plugin
add_library(odom_pub_plugin SHARED
  src/racecar/topics/OdomPubPlugin.cpp
)

target_include_directories(odom_pub_plugin PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

ament_target_dependencies(odom_pub_plugin
  ${HAS_GZ_DEPS}
)

install(TARGETS odom_pub_plugin
  LIBRARY DESTINATION lib
)

# cone contact plugin
add_library(cone_contact_plugin SHARED
  src/racecar/topics/ConeContactPlugin.cpp
)

target_include_directories(cone_contact_plugin PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

ament_target_dependencies(cone_contact_plugin
  ${HAS_GZ_DEPS}
  has_core
  ament_index_cpp
)

target_link_libraries(cone_contact_plugin
  yaml-cpp
)

install(TARGETS cone_contact_plugin
  LIBRARY DESTINATION lib
)

# racecar core plugin
add_library(racecar_core_plugin SHARED
  src/racecar/RacecarCorePlugin.cpp
  src/racecar/control/RacecarController.cpp
  src/racecar/control/DebugSnapshotWriter.cpp
  src/racecar/control/RacecarModelFactory.cpp
)

target_include_directories(racecar_core_plugin PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

ament_target_dependencies(racecar_core_plugin
  ${HAS_GZ_DEPS}
  has_core
  ament_index_cpp
)

target_link_libraries(racecar_core_plugin
  yaml-cpp
)

install(TARGETS racecar_core_plugin
  LIBRARY DESTINATION lib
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
