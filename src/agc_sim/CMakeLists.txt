cmake_minimum_required(VERSION 3.8)
project(agc_sim)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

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
find_package(agc_control REQUIRED)
find_package(agc_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(xacro REQUIRED)
# GZ 侧末端失效停车守门人（ADR-0010）：gz-sim System 插件，直连 gz-transport
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

add_library(agc_cmd_deadman SHARED src/agc_cmd_deadman.cpp)
target_include_directories(agc_cmd_deadman PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${gz-sim8_INCLUDE_DIRS} ${gz-plugin2_INCLUDE_DIRS}
  ${gz-transport13_INCLUDE_DIRS} ${gz-msgs10_INCLUDE_DIRS})
target_link_libraries(agc_cmd_deadman
  ${gz-sim8_LIBRARIES} ${gz-plugin2_LIBRARIES}
  ${gz-transport13_LIBRARIES} ${gz-msgs10_LIBRARIES})
# 插件库落 install/agc_sim/lib（gz 经 GZ_SIM_SYSTEM_PLUGIN_PATH 加载，见 world_bringup.launch.py）
install(TARGETS agc_cmd_deadman DESTINATION lib)

# 同步步进仿真控制器（lockstep_sync 模式下由 world_bringup 按需拉起）
add_executable(sim_step_controller src/sim_step_controller.cpp)
target_include_directories(sim_step_controller PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${gz-transport13_INCLUDE_DIRS} ${gz-msgs10_INCLUDE_DIRS})
ament_target_dependencies(sim_step_controller
  rclcpp agc_control agc_msgs geometry_msgs nav_msgs sensor_msgs std_msgs)
target_link_libraries(sim_step_controller
  ${gz-transport13_LIBRARIES} ${gz-msgs10_LIBRARIES})
install(TARGETS sim_step_controller DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_cmd_deadman_core test/test_cmd_deadman_core.cpp)
  target_include_directories(test_cmd_deadman_core PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_add_gtest(test_step_controller_core test/test_step_controller_core.cpp)
  target_include_directories(test_step_controller_core PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
endif()

# 世界 / 模型 / 桥配置 / launch 的安装
xacro_add_xacro_file(models/agc_x500_nadir/model.sdf.xacro model.sdf
  OUTPUT nadir_sdf DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/config/sensor_extrinsics.yaml)
add_custom_target(agc_nadir_sdf ALL DEPENDS ${nadir_sdf})
install(FILES ${nadir_sdf}
  DESTINATION share/${PROJECT_NAME}/models/agc_x500_nadir)
# 自产程序化贴图（materials/albedo/*.png + manifest.json）随包安装。
# gz 渲染器经 SDF 里的绝对/资源路径读取，见 materials/README.md 的路径说明。
install(DIRECTORY worlds models config launch materials
  DESTINATION share/${PROJECT_NAME})

# ADR-0038：事务式 spawn 就绪门（世界就绪判据 + 实体创建 + 存在校验）。
# 由 launch 以 `python3 <share>/scripts/scene_spawn_gate.py` 起进程；
# 装进 share（保持源码可读、可被静态闸门检查），不装进 lib。
install(DIRECTORY scripts DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/sensor_transforms.py DESTINATION lib/${PROJECT_NAME})

ament_package()
