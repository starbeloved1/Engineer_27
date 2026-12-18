cmake_minimum_required(VERSION 3.8)
project(engineer_msg)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TaskStatus.msg"
  "msg/RecoveryStatus.msg"
  "msg/RecorderStatus.msg"
  "msg/VisionHealth.msg"
  "msg/LayoutObservation.msg"
  "msg/ExecutionSegment.msg"
  "msg/ExecutionDiagnostics.msg"
  "msg/PickCandidate.msg"
  "msg/PickDirection.msg"
  "msg/PickDiagnostics.msg"
  "msg/PickPlanStatus.msg"
  "msg/PickQueueStatus.msg"
  "msg/IcpRoiDiagnostics.msg"
  "msg/IcpDiagnostics.msg"
  "msg/VisionFrame.msg"
  "msg/MineralLayout.msg"
  "msg/StorageRequest.msg"
  "msg/VisionStatus.msg"
  "srv/TargetLock.srv"
  "msg/HardwareStatus.msg"
  "msg/Keypoint2D.msg"
  "msg/PoseDetection.msg"
  "msg/PoseDetectionArray.msg"
  "msg/CorePose.msg"
  "msg/CorePoseArray.msg"
  DEPENDENCIES std_msgs geometry_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
