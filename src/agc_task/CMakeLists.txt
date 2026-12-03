cmake_minimum_required(VERSION 3.8)
project(agc_task)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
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
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(agc_msgs REQUIRED)
find_package(agc_control REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)

add_executable(task_manager src/task_manager.cpp)
ament_target_dependencies(task_manager
  rclcpp rclcpp_action geometry_msgs nav_msgs std_msgs std_srvs agc_msgs agc_control)
# 纯判定与编排核位于 include/agc_task/{task_fsm,start_transaction,goal_pilot}.hpp（零 ROS 依赖）
target_include_directories(task_manager PRIVATE include)

add_executable(scenario_reset src/scenario_reset.cpp)
ament_target_dependencies(scenario_reset
  rclcpp geometry_msgs nav_msgs std_msgs std_srvs agc_msgs agc_control ros_gz_interfaces)

add_executable(run_logger src/run_logger.cpp src/run_logger_summary.cpp)
ament_target_dependencies(run_logger
  rclcpp geometry_msgs nav_msgs sensor_msgs trajectory_msgs std_msgs agc_msgs agc_control
  ros_gz_interfaces)
target_include_directories(run_logger PRIVATE include)
target_link_libraries(run_logger nlohmann_json::nlohmann_json)

# 链路中断作用包络（行为级距离门，ADR-0015）；不发布命令、不做裁决。
add_executable(link_loss_gate src/link_loss_gate.cpp)
ament_target_dependencies(link_loss_gate
  rclcpp nav_msgs std_msgs agc_msgs agc_control)
target_include_directories(link_loss_gate PRIVATE include)

# 2026-11-03：目标机"是否真的起飞"的启动期守卫（见该文件头部的病灶说明）。
add_executable(target_takeoff_guard src/target_takeoff_guard.cpp)
ament_target_dependencies(target_takeoff_guard rclcpp std_msgs geometry_msgs agc_control)

install(TARGETS task_manager scenario_reset run_logger link_loss_gate target_takeoff_guard
  DESTINATION lib/${PROJECT_NAME})

# 前置 P / 捕获裁决：Python 节点（目标机驱动 + 链路中断注入）
install(PROGRAMS scripts/target_driver.py DESTINATION lib/${PROJECT_NAME} RENAME target_driver)
install(PROGRAMS scripts/link_loss_monitor.py DESTINATION lib/${PROJECT_NAME} RENAME link_loss_monitor)
install(PROGRAMS scripts/system_error_monitor.py DESTINATION lib/${PROJECT_NAME} RENAME system_error_monitor)
# 演示叠加层（RViz marker 层）。GUI 保持纯场景，语义层单独一个节点。
install(PROGRAMS scripts/viz_markers.py DESTINATION lib/${PROJECT_NAME} RENAME viz_markers)
install(FILES config/agc_demo.rviz DESTINATION share/${PROJECT_NAME}/config)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

# ADR-0014：场景配置不变量（纯配置，不启仿真）——防止"授权释放 + 里程碑仍为终态"的
# 自相矛盾配置让捕获结局永不可达（实测 s08 曾 20/20 落 TRACKING_SUCCESS）。
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(scene_config_invariants "test/test_scene_config_invariants.py")
  ament_add_pytest_test(fleet_config "test/test_fleet_config.py")
  ament_add_pytest_test(ground_algorithms "test/test_ground_algorithms.py")
  ament_add_pytest_test(runtime_health "test/test_runtime_health.py")
  ament_add_pytest_test(px4_runtime "test/test_px4_runtime.py")
  ament_add_pytest_test(target_driver_origin "test/test_target_driver_origin.py")
  ament_add_pytest_test(start_clock "test/test_start_clock.py" TIMEOUT 30
    ENV "TASK_MANAGER_EXECUTABLE=$<TARGET_FILE:task_manager>")
  ament_add_pytest_test(reset_receipt "test/test_reset_receipt.py" TIMEOUT 30
    ENV "SCENARIO_RESET_EXECUTABLE=$<TARGET_FILE:scenario_reset>")
  ament_add_pytest_test(task_manager_concurrency_probe "test/test_task_manager_concurrency_probe.py" TIMEOUT 45
    ENV "TASK_MANAGER_EXECUTABLE=$<TARGET_FILE:task_manager>")
  ament_add_pytest_test(run_mission_action "test/test_run_mission_action.py" TIMEOUT 45
    ENV "TASK_MANAGER_EXECUTABLE=$<TARGET_FILE:task_manager>")
  ament_add_pytest_test(run_logger_episode_isolation "test/test_run_logger_episode_isolation.py"
    TIMEOUT 45 ENV "RUN_LOGGER_EXECUTABLE=$<TARGET_FILE:run_logger>")
  find_package(ament_cmake_gtest REQUIRED)
  # P0 / T2：summary.json epoch 秒精度回归（17 位有效数字，防退化为科学计数法）
  ament_add_gtest(test_epoch_seconds test/test_epoch_seconds.cpp)
  target_include_directories(test_epoch_seconds PRIVATE include)
  # 证据 JSON 的标量序列化（转义 / 非有限 → null / 数值往返）；无 ROS 依赖
  ament_add_gtest(test_json_value test/test_json_value.cpp)
  target_include_directories(test_json_value PRIVATE include)
  # 算力余量与感知耗时采集汇聚（纯 C++，无 ROS 依赖）
  ament_add_gtest(test_resource_metrics test/test_resource_metrics.cpp)
  target_include_directories(test_resource_metrics PRIVATE include)
  # run_logger 纯校验、归桶、接触上升沿与横向误差几何核（零 ROS 依赖）
  ament_add_gtest(test_run_logger_metrics test/test_run_logger_metrics.cpp)
  target_include_directories(test_run_logger_metrics PRIVATE include)
  # P3 / ADR-0021：固定预算任务 CCO 积分器（手算确定性案例）
  # ADR-0014：任务 FSM 转移条件与 dwell 判据（纯判定类，无 ROS 依赖）
  # 这些判据原先只存在于 911 行的 task_manager 节点类里，零单元测试。
  ament_add_gtest(test_task_fsm test/test_task_fsm.cpp)
  target_include_directories(test_task_fsm PRIVATE include)
  # 常量一致性断言要读 `AgcTaskState.msg` 原文（见 test 的 StateConstantsMatchMsgDefinition）
  target_compile_definitions(test_task_fsm PRIVATE
    AGC_TASK_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  ament_add_gtest(test_start_transaction test/test_start_transaction.cpp)
  target_include_directories(test_start_transaction PRIVATE include)
  add_executable(task_core_replay test/task_core_replay.cpp)
  target_include_directories(task_core_replay PRIVATE include)
  install(TARGETS task_core_replay DESTINATION lib/${PROJECT_NAME})
  target_compile_definitions(test_start_transaction PRIVATE
    AGC_TASK_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  ament_add_gtest(test_goal_pilot test/test_goal_pilot.cpp)
  target_include_directories(test_goal_pilot PRIVATE include)
  # P3 / ADR-0021：真实 run_logger 节点级合成 /clock + 消息链
endif()

ament_package()
