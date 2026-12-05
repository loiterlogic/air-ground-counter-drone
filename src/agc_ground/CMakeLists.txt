cmake_minimum_required(VERSION 3.8)
project(agc_ground)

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
find_package(rclcpp_lifecycle REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(agc_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
# 离线基线：复用 Nav2 planner 插件 + agc_control LQR 控制器插件（ADR-0003/ADR-0004）
find_package(agc_control REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)

# 命令源为 agc_rl 的推理节点（Python）；原 ground_policy_placeholder 已退役。
add_executable(ground_drive_relay src/ground_drive_relay.cpp)
ament_target_dependencies(ground_drive_relay rclcpp geometry_msgs agc_control)

# 自体过滤（自返回置 inf，供包围式旋转/后向 zone 使用）
add_executable(scan_self_filter src/scan_self_filter.cpp)
ament_target_dependencies(scan_self_filter rclcpp sensor_msgs)

add_executable(ground_costmap src/ground_costmap.cpp)
target_include_directories(ground_costmap PRIVATE include)
ament_target_dependencies(ground_costmap rclcpp nav_msgs std_msgs agc_msgs agc_control)

# 地面安全层（自研，ADR-0045）：唯一障碍输入 = 任务1 的 `/agc/map`，不订阅 scan/costmap。
# 判定逻辑在 `include/agc_ground/safety_policy.hpp`（纯类，可脱 ROS 单测）。
# 不链接任何 nav2_*：安全层与 Nav2 运行时彻底解耦。
add_executable(ground_safety_filter src/ground_safety_filter.cpp)
target_include_directories(ground_safety_filter PRIVATE include)
ament_target_dependencies(ground_safety_filter
  rclcpp geometry_msgs nav_msgs std_msgs agc_msgs sensor_msgs agc_control
  tf2_ros tf2_geometry_msgs message_filters)

# 离线对照基线（Nav2 planner 插件 + agc_control LQR 插件 + 内建 costmap）
add_executable(ground_baseline src/ground_baseline.cpp)
target_include_directories(ground_baseline PRIVATE include)
target_link_libraries(ground_baseline Eigen3::Eigen)
ament_target_dependencies(ground_baseline
  rclcpp rclcpp_lifecycle geometry_msgs nav_msgs agc_msgs
  agc_control pluginlib tf2_ros nav2_core nav2_costmap_2d nav2_util)

# 无 shield 对照臂的恒等透传（纯仿真；[ADR-0022](../../docs/adr/0022-research-propositions-and-decision-rule.md#top)）

# 地面全局路径规划器（Hybrid A* on SE(2)，ADR-0048）——只发路径，不发速度。
# 不链接 nav2_*、不含 costmap；Navfn 属离线基线（ground_baseline），与本节点无关。
# 核心算法在 `include/agc_ground/planner_*.hpp` 等纯头文件里（不 include ROS），
# 因此可被 gtest 与离线回放直接验证（ADR-0018）。
add_executable(hybrid_astar_se2_planner src/hybrid_astar_se2_planner.cpp)
target_include_directories(hybrid_astar_se2_planner PRIVATE include)
ament_target_dependencies(hybrid_astar_se2_planner
  rclcpp geometry_msgs nav_msgs std_msgs agc_msgs agc_control)

# 20 Hz C++ 确定性局部避障控制器宿主节点（ADR-0065）——只写 /agc/ground/cmd_vel_raw，
# 不链接 nav2_*；核心算法在 include/agc_ground/local_dwa_se2.hpp（零 ROS 纯核）。
add_executable(local_controller_node src/local_controller_node.cpp)
target_include_directories(local_controller_node PRIVATE include)
ament_target_dependencies(local_controller_node
  rclcpp geometry_msgs nav_msgs std_msgs sensor_msgs agc_msgs agc_control
  tf2_ros tf2_geometry_msgs)

install(TARGETS
  ground_costmap
  ground_drive_relay
  ground_baseline
  ground_safety_filter
  scan_self_filter
  hybrid_astar_se2_planner
  local_controller_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  add_executable(channel_gui_planner EXCLUDE_FROM_ALL src/hybrid_astar_se2_planner.cpp)
  target_include_directories(channel_gui_planner PRIVATE include test)
  target_compile_definitions(channel_gui_planner PRIVATE AGC_GROUND_GUI_CHANNEL_EXPERIMENT)
  ament_target_dependencies(channel_gui_planner rclcpp geometry_msgs nav_msgs std_msgs agc_msgs agc_control)
  ament_add_pytest_test(test_start_snapshot_wait test/test_start_snapshot_wait.py)
  ament_add_pytest_test(test_clock_domain_resilience test/test_clock_domain_resilience.py TIMEOUT 45)
  ament_add_pytest_test(test_qos_middleware_liveness test/test_qos_middleware_liveness.py TIMEOUT 45)
  # 未知空间规划策略：纯逻辑判定（不启 ROS / 不启仿真）。
  # 守护"未知不可走"这条口径 —— 它不依赖任何 Navfn 私有参数（与 Nav2 解绑）。
  ament_add_gtest(test_planning_unknown_policy test/test_planning_unknown_policy.cpp)
  target_include_directories(test_planning_unknown_policy PRIVATE include)
  # 地面安全层判定表：25 例逐条断言"状态 + 输出速度 + 诊断原因"（ADR-0045 配套规范）。
  # 纯逻辑、不启 ROS：判定类若必须起 ROS 才能测，说明它没抽干净。
  ament_add_gtest(test_safety_policy test/test_safety_policy.cpp)
  target_include_directories(test_safety_policy PRIVATE include)
  ament_add_gtest(test_braking_envelope test/test_braking_envelope.cpp)
  target_include_directories(test_braking_envelope PRIVATE include test)
  ament_add_gtest(test_cbf_safety_filter test/test_cbf_safety_filter.cpp)
  target_include_directories(test_cbf_safety_filter PRIVATE include test)
  ament_add_gtest(test_ground_costmap test/test_ground_costmap.cpp)
  target_include_directories(test_ground_costmap PRIVATE include)
  ament_add_pytest_test(test_ground_costmap_frame test/test_ground_costmap_frame.py TIMEOUT 45)
  # P0-2 离线黄金样本与固定 seed 控制/安全基线回放（零 ROS，毫秒级）
  ament_add_gtest(test_safety_golden_replay test/test_safety_golden_replay.cpp)
  target_include_directories(test_safety_golden_replay PRIVATE include test)
  target_compile_definitions(test_safety_golden_replay PRIVATE
    AGC_GROUND_GOLDEN_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/golden")
  ament_add_gtest(test_ground_map_snapshot test/test_ground_map_snapshot.cpp)
  target_include_directories(test_ground_map_snapshot PRIVATE include)
  ament_target_dependencies(test_ground_map_snapshot agc_msgs geometry_msgs nav_msgs)
  # 规划器纯算法：13 项判据（数据模型 / 分类 / footprint / 基元 / 剪枝 / 启发式 /
  # 解析连接 / 绕障 / 距离场 / 优化 / 曲率动力学 / 失败分类 / 确定性）。
  # 全部合成小图，不启 ROS、不启仿真。
  ament_add_gtest(test_planner_algorithms test/test_planner_algorithms.cpp)
  target_include_directories(test_planner_algorithms PRIVATE include)
  # 目标改选与到位判定：可通行原样 / 阻挡改选 / 车脚下按已到位 / 半径内不可达 / 关闭投影。
  # 纯逻辑、合成栅格，不启 ROS。
  ament_add_gtest(test_goal_projection test/test_goal_projection.cpp)
  target_include_directories(test_goal_projection PRIVATE include)
  # 重规划连续锚点：投影 / 限界 / 锚点插值 / 旋转屏障 / 前缀提取 / 桥段拼接与复核。
  # 纯逻辑、合成小图，不启 ROS 就能判定（A1/A2 的离线能力）。
  ament_add_gtest(test_path_continuity test/test_path_continuity.cpp)
  target_include_directories(test_path_continuity PRIVATE include)
  # 重规划触发优先级、端到端预算拆分、自适应锚点与失败分类（零 ROS 纯核）
  ament_add_gtest(test_replan_policy test/test_replan_policy.cpp)
  target_include_directories(test_replan_policy PRIVATE include)
  # 卡死判据（共享口径，ADR-0054）：进展窗口 / 噪声 / 暂停 / 换向失配 / 安全层归因。
  # 纯逻辑，不启 ROS；两实验臂使用同一门槛与分类字面。
  ament_add_gtest(test_progress_monitor test/test_progress_monitor.cpp)
  target_include_directories(test_progress_monitor PRIVATE include)
  # 20 Hz C++ 确定性局部避障控制器与受控倒车/恢复纯核（零 ROS，ADR-0065）。
  ament_add_gtest(test_local_dwa_se2 test/test_local_dwa_se2.cpp)
  target_include_directories(test_local_dwa_se2 PRIVATE include)
  if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES AND
    CMAKE_CXX_COMPILER_ID MATCHES "^(GNU|Clang|AppleClang)$" AND
    NOT CMAKE_CXX_FLAGS MATCHES "(^|[ \t])-O")
    target_compile_options(test_local_dwa_se2 PRIVATE -O2)
  endif()
  # 离线回放器（不是测试，是可执行工具）：读一份栅格 + 起终点，跑**生产规划器**，
  # 输出路径与诊断。供真实地图（dense_map / yard）的离线取证用。
  add_executable(planner_replay test/planner_replay.cpp)
  target_include_directories(planner_replay PRIVATE include)
  target_compile_definitions(planner_replay PRIVATE AGC_GROUND_STATIC_REPLAY_GEOMETRY)
  if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES AND
    CMAKE_CXX_COMPILER_ID MATCHES "^(GNU|Clang|AppleClang)$" AND
    NOT CMAKE_CXX_FLAGS MATCHES "(^|[ \t])-O")
    target_compile_options(planner_replay PRIVATE -O2)
  endif()
  install(TARGETS planner_replay DESTINATION lib/${PROJECT_NAME})
  # 离线重放器（不是测试，是可执行工具）：把录制的 SafetyInputs 序列喂给**生产判定类**，
  # 逐拍与在线对拍。装到 lib/ 下供联调用；它不订阅任何话题，不构成命令者。
  add_executable(safety_replay test/safety_replay.cpp)
  target_include_directories(safety_replay PRIVATE include)
  install(TARGETS safety_replay DESTINATION lib/${PROJECT_NAME})
endif()

ament_package()
