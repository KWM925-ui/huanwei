from dg202604_interfaces.action import ExecuteMission
from dg202604_interfaces.msg import CapabilityMetadata
from dg202604_interfaces.msg import IncompleteMissionArea
from dg202604_interfaces.msg import IncompleteMissionTarget
from dg202604_interfaces.msg import MissionStepResult
from dg202604_interfaces.msg import SystemReadiness


def test_readiness_binds_capability_metadata():
    readiness = SystemReadiness()
    readiness.vehicle_backend_capability_metadata = CapabilityMetadata(revision=11)
    readiness.work_backend_capability_metadata = CapabilityMetadata(revision=12)
    readiness.perception_backend_capability_metadata = CapabilityMetadata(revision=13)

    assert readiness.vehicle_backend_capability_metadata.revision == 11
    assert readiness.work_backend_capability_metadata.revision == 12
    assert readiness.perception_backend_capability_metadata.revision == 13


def test_execute_mission_result_exposes_bounded_detail_types():
    result = ExecuteMission.Result()
    result.step_results.append(MissionStepResult(step_index=1))
    result.incomplete_areas.append(IncompleteMissionArea(remaining_area_m2=2.5))
    result.incomplete_targets.append(IncompleteMissionTarget(class_id=4))

    assert result.step_results[0].step_index == 1
    assert result.incomplete_areas[0].remaining_area_m2 == 2.5
    assert result.incomplete_targets[0].class_id == 4
