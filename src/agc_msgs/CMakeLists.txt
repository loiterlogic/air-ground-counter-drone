cmake_minimum_required(VERSION 3.8)
project(agc_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/RunMission.action"
  "srv/ResetScene.srv"
  "srv/SimStep.srv"
  "msg/AgcTaskState.msg"
  "msg/AirControlPermit.msg"
  "msg/AirObservationArray.msg"
  "msg/AirTrajectoryCommand.msg"
  "msg/AirVehicleStatus.msg"
  "msg/GroundGoalStatus.msg"
  "msg/GroundMapSnapshot.msg"
  "msg/GroundNavigationMap.msg"
  "msg/GroundOdomState.msg"
  "msg/GroundSafetyStatus.msg"
  "msg/GroundSafetyThresholds.msg"
  "msg/MapEvidenceSnapshot.msg"
  "msg/MapSelfOcclusion.msg"
  "msg/MapSourceStatus.msg"
  "msg/ObstacleObservation.msg"
  "msg/ObstacleFootprintArray.msg"
  "msg/ObstacleTrack.msg"
  "msg/ObstacleTrackArray.msg"
  "msg/PerceptionCellMeta.msg"
  "msg/SceneResetCommit.msg"
  "msg/SensorObservation.msg"
  "msg/TargetObservation.msg"
  "msg/TargetTrack.msg"
  "msg/TargetTrackArray.msg"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces nav_msgs action_msgs
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(interface_contract "test/test_interface_contract.py")
endif()

ament_package()
