from dg202604_interfaces.action import (
    CleanTarget,
    ExecuteCoverage,
    ExecuteMission,
    FollowTrajectory,
    NavigateToPose,
)
from dg202604_interfaces.msg import CleanTargetStep
from dg202604_interfaces.msg import CoverageCleanStep
from dg202604_interfaces.msg import CapabilityMetadata
from dg202604_interfaces.msg import IncompleteMissionArea
from dg202604_interfaces.msg import IncompleteMissionTarget
from dg202604_interfaces.msg import MissionEdge
from dg202604_interfaces.msg import MissionPlan
from dg202604_interfaces.msg import MissionStep
from dg202604_interfaces.msg import MissionStepResult
from dg202604_interfaces.msg import NavigateStep
from dg202604_interfaces.msg import ReturnHomeStep
from dg202604_interfaces.msg import SystemReadiness
from dg202604_interfaces.msg import WaitStep
from dg202604_interfaces.srv import GetMissionPlan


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


def test_typed_mission_plan_variants_and_read_service_are_constructible():
    """接口层只检查 wire 类型存在，不在这里冒充完整计划语义验证。"""

    step = MissionStep()
    step.step_id.uuid[0] = 1
    step.step_index = 0
    step.step_type = MissionStep.TYPE_NAVIGATE
    step.has_navigate = True
    step.navigate = NavigateStep(strategy_id="ackermann_default")
    step.coverage_clean = CoverageCleanStep(area_id="area-1")
    step.clean_target = CleanTargetStep(approach_policy_id="front")
    step.wait = WaitStep(condition_type=WaitStep.CONDITION_TIME)
    step.return_home = ReturnHomeStep(home_id="dock-1")

    edge = MissionEdge(trigger=MissionEdge.ON_SUCCESS, terminal=True)
    plan = MissionPlan(steps=[step], edges=[edge], policy_version="p1")
    request = GetMissionPlan.Request()
    response = GetMissionPlan.Response(has_mission_plan=True, mission_plan=plan)

    assert response.has_mission_plan is True
    assert response.mission_plan.steps[0].has_navigate is True
    assert response.mission_plan.edges[0].terminal is True
    assert request.mission_plan.revision == 0


def test_domain_task_actions_expose_identity_and_terminal_outcomes():
    """三个领域 Action 共享身份绑定，但各自保留领域结果语义。"""

    navigate = NavigateToPose.Goal()
    navigate.mission_id.uuid[0] = 1
    navigate.step_id.uuid[0] = 2
    navigate.task_id.uuid[0] = 3
    navigate.step = NavigateStep(strategy_id="ackermann_default")

    coverage = ExecuteCoverage.Goal()
    coverage.mission_id.uuid[0] = 1
    coverage.step_id.uuid[0] = 4
    coverage.task_id.uuid[0] = 5
    coverage.step = CoverageCleanStep(area_id="area-1")

    clean = CleanTarget.Goal()
    clean.mission_id.uuid[0] = 1
    clean.step_id.uuid[0] = 6
    clean.task_id.uuid[0] = 7
    clean.step = CleanTargetStep(approach_policy_id="front")

    navigate_result = NavigateToPose.Result(outcome=NavigateToPose.Result.UNREACHABLE)
    coverage_result = ExecuteCoverage.Result(outcome=ExecuteCoverage.Result.PARTIALLY_COMPLETED)
    clean_result = CleanTarget.Result(
        outcome=CleanTarget.Result.CLEANED,
        verification_outcome=CleanTarget.Result.VERIFICATION_VERIFIED,
    )

    assert navigate.step.strategy_id == "ackermann_default"
    assert coverage.step.area_id == "area-1"
    assert clean.step.approach_policy_id == "front"
    assert navigate_result.outcome == NavigateToPose.Result.UNREACHABLE
    assert coverage_result.outcome == ExecuteCoverage.Result.PARTIALLY_COMPLETED
    assert clean_result.verification_outcome == CleanTarget.Result.VERIFICATION_VERIFIED


def test_follow_trajectory_is_an_internal_identity_bound_action():
    """轨迹控制接口保留任务身份，但不携带任何底盘命令字段。"""

    goal = FollowTrajectory.Goal()
    goal.mission_id.uuid[0] = 1
    goal.step_id.uuid[0] = 2
    goal.task_id.uuid[0] = 3
    goal.step = NavigateStep(strategy_id="ackermann_default")
    result = FollowTrajectory.Result(outcome=FollowTrajectory.Result.SAFETY_STOPPED)

    assert goal.step.strategy_id == "ackermann_default"
    assert result.outcome == FollowTrajectory.Result.SAFETY_STOPPED
