cmake_minimum_required(VERSION 3.8)
project(dg202604_interfaces)

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(unique_identifier_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

set(msg_files
  "msg/AuthorizedCleaningCommand.msg"
  "msg/AuthorizedVehicleCommand.msg"
  "msg/CapabilityMetadata.msg"
  "msg/CapabilityRef.msg"
  "msg/CleaningCommand.msg"
  "msg/CleaningCommandCandidate.msg"
  "msg/CleaningVerification.msg"
  "msg/ClockStatus.msg"
  "msg/CommandMetadata.msg"
  "msg/ComponentReadiness.msg"
  "msg/Detection.msg"
  "msg/DetectionObservationArray.msg"
  "msg/EvidenceRef.msg"
  "msg/ExecutionAuthorization.msg"
  "msg/FaultState.msg"
  "msg/FreshnessMetadata.msg"
  "msg/Hazard.msg"
  "msg/HazardArray.msg"
  "msg/ImageSpec.msg"
  "msg/IncompleteMissionArea.msg"
  "msg/IncompleteMissionTarget.msg"
  "msg/LeaseMetadata.msg"
  "msg/LocalizationState.msg"
  "msg/LocalizedTarget.msg"
  "msg/LocalizedTargetArray.msg"
  "msg/MapRef.msg"
  "msg/MapState.msg"
  "msg/MessageContext.msg"
  "msg/MissionEdge.msg"
  "msg/MissionPlan.msg"
  "msg/MissionPlanRef.msg"
  "msg/MissionStep.msg"
  "msg/MissionState.msg"
  "msg/MissionStepResult.msg"
  "msg/MotionLimits.msg"
  "msg/NavigateStep.msg"
  "msg/ObstacleTrack.msg"
  "msg/ObstacleTrackArray.msg"
  "msg/PerceptionCapabilities.msg"
  "msg/RejectedCandidateSummary.msg"
  "msg/ReturnHomeStep.msg"
  "msg/RequestContext.msg"
  "msg/ResultCode.msg"
  "msg/ResultStatus.msg"
  "msg/SafetyPermit.msg"
  "msg/SafetyState.msg"
  "msg/SchemaVersion.msg"
  "msg/SelectedVehicleCommand.msg"
  "msg/SemanticTargetState.msg"
  "msg/SemanticTargetStateArray.msg"
  "msg/SensorSampleTiming.msg"
  "msg/SystemReadiness.msg"
  "msg/TimeQuality.msg"
  "msg/TransportBinding.msg"
  "msg/TransportSessionState.msg"
  "msg/VehicleCapabilities.msg"
  "msg/VehicleCommandAck.msg"
  "msg/VehicleCommandCandidate.msg"
  "msg/VehicleMotionCommand.msg"
  "msg/VehicleState.msg"
  "msg/WorkCommandAck.msg"
  "msg/WorkDeviceCapabilities.msg"
  "msg/WorkDeviceState.msg"
  "msg/WorkSafetyLimits.msg"
  "msg/CleanTargetStep.msg"
  "msg/CoverageCleanStep.msg"
  "msg/WaitStep.msg"
)

set(srv_files
  "srv/EstablishTransportSession.srv"
  "srv/GetMissionPlan.srv"
  "srv/MissionControl.srv"
  "srv/ResetSafety.srv"
  "srv/UpdateSemanticTargetState.srv"
)

set(action_files
  "action/ExecuteMission.action"
  "action/NavigateToPose.action"
  "action/FollowTrajectory.action"
  "action/ExecuteCoverage.action"
  "action/CleanTarget.action"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  ${action_files}
  DEPENDENCIES
    action_msgs
    builtin_interfaces
    geometry_msgs
    lifecycle_msgs
    std_msgs
    unique_identifier_msgs
    vision_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_add_pytest_test(interface_smoke test/test_interfaces.py TIMEOUT 30)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
