# Interface Inventory

This revision contains 59 messages, 4 services, and 1 action.

## Common metadata and result types

- `SchemaVersion.msg`
- `MessageContext.msg`
- `TimeQuality.msg`
- `ClockStatus.msg`
- `FreshnessMetadata.msg`
- `RequestContext.msg`
- `CommandMetadata.msg`
- `LeaseMetadata.msg`
- `ResultCode.msg`
- `ResultStatus.msg`
- `EvidenceRef.msg`
- `CapabilityMetadata.msg`
- `CapabilityRef.msg`
- `FaultState.msg`

## Mission, readiness, and safety

- `MissionPlanRef.msg`
- `MissionState.msg`
- `ExecutionAuthorization.msg`
- `MotionLimits.msg`
- `WorkSafetyLimits.msg`
- `SafetyPermit.msg`
- `SafetyState.msg`
- `ComponentReadiness.msg`
- `MissionStepResult.msg`
- `IncompleteMissionArea.msg`
- `IncompleteMissionTarget.msg`
- `SystemReadiness.msg`
- `MissionControl.srv`
- `ResetSafety.srv`
- `ExecuteMission.action`

## Vehicle command chain

- `VehicleMotionCommand.msg`
- `VehicleCommandCandidate.msg`
- `RejectedCandidateSummary.msg`
- `SelectedVehicleCommand.msg`
- `AuthorizedVehicleCommand.msg`
- `VehicleState.msg`
- `VehicleCommandAck.msg`
- `VehicleCapabilities.msg`

## Perception and environment

- `ImageSpec.msg`
- `Detection.msg`
- `DetectionObservationArray.msg`
- `PerceptionCapabilities.msg`
- `LocalizedTarget.msg`
- `LocalizedTargetArray.msg`
- `SemanticTargetState.msg`
- `SemanticTargetStateArray.msg`
- `LocalizationState.msg`
- `ObstacleTrack.msg`
- `ObstacleTrackArray.msg`
- `Hazard.msg`
- `HazardArray.msg`
- `UpdateSemanticTargetState.srv`

## Work device and cleaning verification

- `CleaningCommand.msg`
- `CleaningCommandCandidate.msg`
- `AuthorizedCleaningCommand.msg`
- `WorkDeviceState.msg`
- `WorkCommandAck.msg`
- `WorkDeviceCapabilities.msg`
- `CleaningVerification.msg`

## Map, timing, and transport

- `MapRef.msg`
- `MapState.msg`
- `SensorSampleTiming.msg`
- `TransportBinding.msg`
- `TransportSessionState.msg`
- `EstablishTransportSession.srv`
