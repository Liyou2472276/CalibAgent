cmake_minimum_required(VERSION 3.5)
project(calibagent_p8_msgs)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CommandPacket.msg"
  "msg/CommandTelemetry.msg"
  "msg/ChangeoverMarker.msg"
  "msg/ExperimentMarker.msg"
  "msg/NavigationMarker.msg"
  "msg/ReferenceState.msg"
  "msg/RobotHealth.msg"
  "msg/RecorderStatus.msg"
  "msg/RunnerHeartbeat.msg"
  "msg/SafetyEvent.msg"
  "msg/WatchdogStatus.msg"
  "msg/ZeroReceipt.msg"
  "srv/RunPreflight.srv"
  "srv/RegisterOperatorGateReceipt.srv"
  "srv/GetOperatorGateReceiptTail.srv"
  "srv/RegisterScopeAuthorization.srv"
  "srv/ArmMotion.srv"
  "srv/DisarmMotion.srv"
  "srv/BeginExecution.srv"
  "srv/CompleteExecution.srv"
  "srv/LatchSafetyAbort.srv"
  "srv/ReportTechnicalAbort.srv"
  "srv/AcknowledgeTechnicalAbort.srv"
  "srv/SetCommandTransform.srv"
  "srv/ResetAbortLatch.srv"
  "srv/GetReadiness.srv"
  DEPENDENCIES builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
