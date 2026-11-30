cmake_minimum_required(VERSION 3.8)
project(agc_air)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# P0-4：编译期告警（-Wall -Wextra -Wshadow）与 Sanitizer（asan-ubsan / tsan）门禁
option(AGC_STRICT_WARNINGS "Enable -Wall -Wextra -Wshadow compiler warnings" OFF)
set(AGC_SANITIZER "" CACHE STRING "Sanitizer mode: '' | 'asan-ubsan' | 'tsan'")
if(AGC_STRICT_WARNINGS AND CMAKE_CXX_COMPILER_ID MATCHES "^(GNU|Clang|AppleClang)$")
  add_compile_options(-Wall -Wextra -Wshadow)
endif()
if(AGC_SANITIZER STREQUAL "asan-ubsan")
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -fno-optimize-sibling-calls -g)
  add_link_options(-fsanitize=address,undefined)
elseif(AGC_SANITIZER STREQUAL "tsan")
  add_compile_options(-fsanitize=thread -fno-omit-frame-pointer -g)
  add_link_options(-fsanitize=thread)
elseif(NOT AGC_SANITIZER STREQUAL "")
  message(FATAL_ERROR "Unsupported AGC_SANITIZER='${AGC_SANITIZER}' (expected '', 'asan-ubsan', or 'tsan')")
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(agc_msgs REQUIRED)
find_package(agc_control REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
# 生命周期失联检测：复用 Nav2 bond 惯用法（topic "bond" / id=节点名；ADR-0038）
find_package(bond REQUIRED)
find_package(bondcpp REQUIRED)

set(DEPS
  rclcpp rclcpp_components rclcpp_lifecycle nav_msgs geometry_msgs std_msgs std_srvs
  trajectory_msgs agc_msgs agc_control px4_msgs pluginlib bond bondcpp tf2_ros)

# 共享：PX4 uORB 语义映射 ＋ offboard 接口 ＋ 最小安全层
# 注：agc_air_lib 为**纯内部实现**（仅本包节点 / 测试使用），不对外承诺公共接口，
# 不安装、不导出（对齐 Nav2 惯例：公共库需同时安装 include 并 ament_export_*；
# 纯内部 / 仅 launch 的包零导出）。共享通用控制以 agc_control 为唯一公共库家（ADR-0004）。
add_library(agc_air_lib STATIC
  src/kinematic_backend.cpp
  src/offboard_interface.cpp
  src/safety_shield.cpp)
set_target_properties(agc_air_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(agc_air_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(agc_air_lib ${DEPS})
target_link_libraries(agc_air_lib Eigen3::Eigen)

# 空中链路组件库（4 个受管节点共享单线程容器与同一 DDS Participant，并保留独立可执行供单测）
add_library(agc_air_components SHARED
  src/px4_adapter.cpp
  src/takeoff_controller.cpp
  src/trajectory_tracker.cpp
  src/standoff_follower.cpp)
target_link_libraries(agc_air_components agc_air_lib)
ament_target_dependencies(agc_air_components ${DEPS})

rclcpp_components_register_node(agc_air_components
  PLUGIN "agc_air::Px4Adapter"
  EXECUTABLE px4_adapter)
rclcpp_components_register_node(agc_air_components
  PLUGIN "agc_air::TakeoffController"
  EXECUTABLE takeoff_controller)
rclcpp_components_register_node(agc_air_components
  PLUGIN "agc_air::TrajectoryTracker"
  EXECUTABLE trajectory_tracker)
rclcpp_components_register_node(agc_air_components
  PLUGIN "agc_air::StandoffFollower"
  EXECUTABLE standoff_follower)

install(TARGETS agc_air_components
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS
  px4_adapter takeoff_controller trajectory_tracker standoff_follower
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
# ADR-0038：lifecycle 服务预热（manager 启动前执行；仅预热，不改节点状态）
install(PROGRAMS scripts/air_lifecycle_prewarm.py
  DESTINATION lib/${PROJECT_NAME} RENAME air_lifecycle_prewarm)

# ADR-0038 失联停机台架节点：无控制输出，只计生命周期回调次数（供 dsh 复验）。
# **不是**测试：它要活到外部驱动结束，故不进 `ament_add_gtest`，直接装成可执行。
add_executable(lifecycle_bond_bench test/lifecycle_bond_bench.cpp)
target_link_libraries(lifecycle_bond_bench agc_air_lib)
ament_target_dependencies(lifecycle_bond_bench ${DEPS})
install(TARGETS lifecycle_bond_bench DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_tracker_reference_expiration test/test_tracker_reference_expiration.py)
  ament_add_pytest_test(test_air_backend test/test_air_backend.py TIMEOUT 75)
  ament_add_gtest(test_px4_conversions test/test_px4_conversions.cpp)
  target_link_libraries(test_px4_conversions agc_air_lib)
  ament_add_gtest(test_air_follower test/test_air_follower.cpp)
  target_link_libraries(test_air_follower agc_air_lib)
  # 安全层障碍配置**失败型**验证（平行数组长度一致 / 几何合法性；不写镜像实现测试）
  ament_add_gtest(test_safety_shield_validation test/test_safety_shield_validation.cpp)
  target_link_libraries(test_safety_shield_validation agc_air_lib rclcpp::rclcpp)
  # ADR-0010「垂直门控」：圆盘集经生产函数 deriveRings 取得，只断言生效 / 移除 / 归因。
  ament_add_gtest(test_safety_shield_vertical_gate test/test_safety_shield_vertical_gate.cpp)
  target_link_libraries(test_safety_shield_vertical_gate agc_air_lib rclcpp::rclcpp)
endif()

# agc_air 不对外承诺公共接口：不安装 include/，不 ament_export_*（纯内部实现 + 节点可执行 + launch/config）。
# 下游无对本包的 ament 消费者（find_package 本包者为零）；共享控制经 agc_control（唯一公共库家，ADR-0004）。
ament_package()
