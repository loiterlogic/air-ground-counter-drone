cmake_minimum_required(VERSION 3.8)
project(agc_perception)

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
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(message_filters REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(agc_msgs REQUIRED)
find_package(agc_control REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_geometry REQUIRED)
find_package(OpenCV REQUIRED)
find_package(yaml-cpp REQUIRED)
# gz 真值旁路（gt_bypass）：经 gz-transport 直读 dynamic_pose/info（见 
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

set(DEPS rclcpp rclcpp_components nav_msgs geometry_msgs std_msgs tf2 tf2_ros agc_msgs agc_control)

# ---- 感知组件库（同容器 intra-process 零拷贝；同时保留独立可执行供单测与独立调试）----
add_library(agc_perception_components SHARED
  src/gt_bypass.cpp
  src/ground_odom_adapter.cpp
  src/gt_adapter.cpp
  src/map_adapter.cpp
  src/nadir_projection.cpp)
ament_target_dependencies(agc_perception_components
  ${DEPS} sensor_msgs cv_bridge ament_index_cpp message_filters)
target_include_directories(agc_perception_components PRIVATE
  include
  ${OpenCV_INCLUDE_DIRS}
  ${gz-transport13_INCLUDE_DIRS}
  ${gz-msgs10_INCLUDE_DIRS})
target_link_libraries(agc_perception_components
  yaml-cpp
  ${OpenCV_LIBS}
  ${gz-transport13_LIBRARIES}
  ${gz-msgs10_LIBRARIES})
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  # A copied Gazebo Transport subscriber may finish after component unload.
  target_link_options(agc_perception_components PRIVATE "LINKER:-z,nodelete")
endif()

rclcpp_components_register_node(agc_perception_components
  PLUGIN "agc_perception::GtBypass"
  EXECUTABLE gt_bypass)
rclcpp_components_register_node(agc_perception_components
  PLUGIN "agc_perception::GroundOdomAdapter"
  EXECUTABLE ground_odom_adapter)
rclcpp_components_register_node(agc_perception_components
  PLUGIN "agc_perception::GtAdapter"
  EXECUTABLE gt_adapter)
rclcpp_components_register_node(agc_perception_components
  PLUGIN "agc_perception::MapAdapter"
  EXECUTABLE map_adapter)
# nadir_projection 独立入口保持 MultiThreadedExecutor(2) 双线程回调组语义
rclcpp_components_register_nodes(agc_perception_components
  "agc_perception::NadirProjection")
add_executable(nadir_projection src/nadir_projection_main.cpp)
target_link_libraries(nadir_projection agc_perception_components)
ament_target_dependencies(nadir_projection rclcpp)

install(TARGETS agc_perception_components
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS
  gt_bypass ground_odom_adapter gt_adapter
  map_adapter nadir_projection
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

# 2026-11-04：α-β 速度滤波的可执行判据。
# 此前 `AlphaBeta` 藏在 gt_adapter.cpp 的匿名命名空间里，任何测试都引用不到，
# "σ_v 被抑制 40–100 倍"只能写在 ADR 里而无法复核。现抽到
# include/agc_perception/alpha_beta.hpp，单测直接跑蒙特卡洛。
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_self_projection_diagnostics test/test_self_projection_diagnostics.py)
  ament_add_pytest_test(test_ground_snapshot_refresh test/test_ground_snapshot_refresh.py)
  ament_add_pytest_test(test_ground_odom_state test/test_ground_odom_state.py TIMEOUT 20)
  ament_add_pytest_test(test_target_observation test/test_target_observation.py TIMEOUT 30)
  ament_add_gtest(test_alpha_beta test/test_alpha_beta.cpp)
  target_include_directories(test_alpha_beta PRIVATE include)
  ament_add_gtest(test_target_visibility test/test_target_visibility.cpp)
  target_include_directories(test_target_visibility PRIVATE include)

  # 正下视投影纯几何（L2：不启 ROS / 不启仿真）
  ament_add_gtest(test_log_odds_grid test/test_log_odds_grid.cpp)
  target_include_directories(test_log_odds_grid PRIVATE include)

  # 自车遮挡的几何和观测来源判据（ADR-0063），不启动 ROS。
  ament_add_gtest(test_self_filter test/test_self_filter.cpp)
  target_include_directories(test_self_filter PRIVATE include)
  ament_add_gtest(test_car_lidar_geometry test/test_car_lidar_geometry.cpp)
  target_include_directories(test_car_lidar_geometry PRIVATE include)

  ament_add_gtest(test_nadir_geometry test/test_nadir_geometry.cpp)
  ament_target_dependencies(test_nadir_geometry sensor_msgs image_geometry)
  target_include_directories(test_nadir_geometry PRIVATE include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(test_nadir_geometry ${OpenCV_LIBS})

  ament_add_gtest(test_nadir_projection_core test/test_nadir_projection_core.cpp)
  target_include_directories(test_nadir_projection_core PRIVATE include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(test_nadir_projection_core ${OpenCV_LIBS})

  ament_add_gtest(test_nadir_track_filter test/test_nadir_track_filter.cpp)
  target_include_directories(test_nadir_track_filter PRIVATE include ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(test_nadir_track_filter ${OpenCV_LIBS})

  # 多分辨率派生层 + 米制膨胀（L2：纯 header，不启 ROS / 不启仿真）
  ament_add_gtest(test_multi_res_grid test/test_multi_res_grid.cpp)
  target_include_directories(test_multi_res_grid PRIVATE include)
  # 源码层判据需要读 map_adapter 壳与纯核的原文（"未知格必须短路成 -1" + 参数接线校验）
  target_compile_definitions(test_multi_res_grid PRIVATE
    AGC_MAP_ADAPTER_SRC="${CMAKE_CURRENT_SOURCE_DIR}/src/map_adapter.cpp"
    AGC_MAP_ADAPTER_CORE_HDR="${CMAKE_CURRENT_SOURCE_DIR}/include/agc_perception/map_adapter_core.hpp"
    AGC_MAP_ADAPTER_TYPES_HDR="${CMAKE_CURRENT_SOURCE_DIR}/include/agc_perception/map_adapter_types.hpp")

  # P0-2 map_adapter 纯核离线帧序列回放与黄金基线（零 ROS，毫秒级）
  ament_add_gtest(test_map_adapter_core test/test_map_adapter_core.cpp)
  target_include_directories(test_map_adapter_core PRIVATE include ../agc_ground/include)
  ament_target_dependencies(test_map_adapter_core agc_control)
  target_compile_definitions(test_map_adapter_core PRIVATE
    AGC_PERCEPTION_GOLDEN_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/golden")

  # 障碍实例层（几何模型 + 生命周期；L2：纯 header）
  ament_add_gtest(test_obstacle_instances test/test_obstacle_instances.cpp)
  target_include_directories(test_obstacle_instances PRIVATE include)

  # 逐点位置协方差 + 观测视角（ADR-0035；L2：纯 header，不启 ROS / 不启仿真）
  ament_add_gtest(test_point_uncertainty test/test_point_uncertainty.cpp)
  target_include_directories(test_point_uncertainty PRIVATE include)
endif()

ament_package()
