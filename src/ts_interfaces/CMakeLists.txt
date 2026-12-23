cmake_minimum_required(VERSION 3.16)
project(ts_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/ManipulateObject.action"
  "action/DockAtPose.action"
  "action/ExecuteLocalTask.action"
  "action/Charge.action"
  "srv/SetDriveLock.srv"
  "srv/CheckAssignment.srv"
  "srv/ExecutionLease.srv"
  "srv/QueryExecution.srv"
  "msg/ExecutionLeaseRevoke.msg"
  "srv/RequestSafeStop.srv"
  "srv/RequestHold.srv"
  "srv/RequestResumeReview.srv"
  "srv/CancelTask.srv"
  "srv/SetCorridorWeight.srv"
  "srv/SupervisorRestart.srv"
  "srv/PostActionRelease.srv"
  "srv/ReloadLayout.srv"
  "msg/SupervisedProcess.msg"
  "msg/SupervisorStatus.msg"
  "msg/TimeValidity.msg"
  "msg/HoldStatus.msg"
  "msg/HoldStatusList.msg"
  "msg/FailureEvent.msg"
  "msg/FailureEventList.msg"
  "msg/OperationMode.msg"
  "msg/ActuationState.msg"
  "msg/LoadState.msg"
  "msg/ControlAnomaly.msg"
  "msg/LocalizationAnomaly.msg"
  "msg/GraspEstimate.msg"
  "msg/ReceiptEvent.msg"
  "msg/GroupTask.msg"
  "msg/GroupTaskList.msg"
  "msg/CorridorState.msg"
  "msg/CorridorStateList.msg"
  "msg/PlanCondition.msg"
  "msg/PlanStep.msg"
  "msg/AgentPlan.msg"
  "msg/AgentDecision.msg"
  "msg/GraspCandidate.msg"
  "msg/CandidateSet.msg"
  "msg/CandidatePreference.msg"
  "msg/AgentProposal.msg"
  "msg/AgentReasoningState.msg"
  "msg/AgentReceiveState.msg"
  "msg/RobotSummary.msg"
  "msg/SlotState.msg"
  "msg/LocationState.msg"
  "msg/TeamSummary.msg"
  "msg/FleetSnapshot.msg"
  "msg/FleetRobotList.msg"
  DEPENDENCIES builtin_interfaces geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
