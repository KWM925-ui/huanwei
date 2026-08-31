"""P1 只读任务计划存储节点。

节点只做三件事：在 configure 阶段装载受控 fixture、按核心校验规则冻结计划、
通过 GetMissionPlan 只读返回同一份 typed 快照。它不接受写入、不修改计划，也不
参与任务状态机；任务监督器和 task_executor 都必须通过这个服务读取计划。
"""

from __future__ import annotations

import json
from pathlib import Path

from builtin_interfaces.msg import Duration
from dg202604_interfaces.msg import EvidenceRef, MissionEdge, MissionPlan, MissionStep
from dg202604_interfaces.msg import MapRef, NavigateStep
from dg202604_interfaces.msg import CoverageCleanStep, CleanTargetStep, ReturnHomeStep, WaitStep
from dg202604_interfaces.srv import GetMissionPlan
from geometry_msgs.msg import PoseStamped

from ..core.mission_plan import (
    MissionPlanIdentity,
    MissionPlanStoreCore,
    PlanValidationError,
    ZERO_UUID,
    validate_plan_document,
)
from .common import (
    package_profile_paths,
    set_result,
    spin_node_until_shutdown,
    uuid_from_msg,
    uuid_to_msg,
)
from .p1_03_base import P103LifecycleNode


_SERVICE_NAME = "mission/plan/get"


class ImmutablePlanStoreNode(P103LifecycleNode):
    """把已经冻结的计划作为 ROS2 只读服务暴露出来。"""

    def __init__(self) -> None:
        super().__init__("immutable_plan_store")
        share, _, _ = package_profile_paths()
        self.declare_parameter(
            "fixture_path",
            str(share / "config/profiles/p1_pc_sil_plan_fixture.json"),
        )
        self.declare_parameter("plan_store_capacity", 128)
        self._service = None
        self._store: MissionPlanStoreCore | None = None
        self._documents: dict[tuple[object, int], dict] = {}

    def _configure_component(self) -> None:
        # fixture 路径必须留在已安装 package share 内，防止通过参数偷偷读取任意文件。
        fixture_path = self._fixture_path()
        capacity = int(self.get_parameter("plan_store_capacity").value)
        self._store = MissionPlanStoreCore(capacity=capacity)
        self._documents = {}
        for document in self._load_documents(fixture_path):
            validated = validate_plan_document(document)
            decision = self._store.register(validated.identity, validated.canonical_payload)
            if not decision.accepted:
                raise PlanValidationError(decision.detail)
            key = (validated.identity.plan_id, validated.identity.revision)
            self._documents[key] = validated.document
        if not self._documents:
            raise PlanValidationError("fixture 中没有可用任务计划")
        # LifecycleNode 的 service 在 inactive 时仍存在，但回调会明确拒绝请求。
        self._service = self.create_service(GetMissionPlan, _SERVICE_NAME, self._on_get)

    def _cleanup_component(self) -> None:
        if self._service is not None:
            self.destroy_service(self._service)
            self._service = None
        self._store = None
        self._documents = {}

    def _fixture_path(self) -> Path:
        share, _, _ = package_profile_paths()
        configured = Path(str(self.get_parameter("fixture_path").value))
        candidate = configured if configured.is_absolute() else share / configured
        candidate = candidate.absolute()
        share_root = share.absolute()
        try:
            candidate.relative_to(share_root)
        except ValueError as exc:
            raise ValueError("fixture_path 必须位于 dg202604_runtime 的 package share 内") from exc
        if not candidate.is_file():
            raise ValueError(f"fixture_path 不存在: {candidate}")
        return candidate

    @staticmethod
    def _load_documents(path: Path) -> list[dict]:
        try:
            value = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            raise ValueError(f"无法读取任务计划 fixture: {exc}") from exc
        if isinstance(value, dict):
            return [value]
        if isinstance(value, list) and all(isinstance(item, dict) for item in value):
            return value
        raise ValueError("任务计划 fixture 必须是对象或对象数组")

    def _on_get(self, request: GetMissionPlan.Request, response: GetMissionPlan.Response):
        """校验调用方 session 和完整计划引用，再返回不可变快照。"""

        response.has_mission_plan = False
        if not self._active or self.epoch is None or self._store is None:
            set_result(
                response.status,
                success=False,
                domain="COMMON",
                code=2,
                detail="immutable_plan_store 尚未激活",
            )
            return response
        if not self._request_in_current_session(request):
            set_result(
                response.status,
                success=False,
                domain="TRANSPORT",
                code=1,
                detail="计划读取请求不属于当前 run/channel session",
            )
            return response

        reference = request.mission_plan
        identity = MissionPlanIdentity(
            uuid_from_msg(reference.plan_id),
            int(reference.revision),
            str(reference.plan_hash),
        )
        decision = self._store.get(identity)
        set_result(
            response.status,
            success=decision.accepted,
            domain=decision.domain,
            code=decision.code,
            detail=decision.detail,
        )
        if decision.accepted and decision.plan is not None:
            document = self._documents[(identity.plan_id, identity.revision)]
            response.has_mission_plan = True
            response.mission_plan = _document_to_message(document)
        return response

    def _request_in_current_session(self, request: GetMissionPlan.Request) -> bool:
        request_context = request.request
        context = request_context.context
        if uuid_from_msg(request_context.request_id) == ZERO_UUID:
            return False
        if not request_context.subject_id.strip() or not request_context.authz_context_id.strip():
            return False
        if uuid_from_msg(context.run_id) == ZERO_UUID:
            return False
        if uuid_from_msg(context.channel_session_id) == ZERO_UUID:
            return False
        return (
            uuid_from_msg(context.run_id) == self.epoch.run_id
            and uuid_from_msg(context.channel_session_id) == self.epoch.channel_session_id
        )


def _document_to_message(document: dict) -> MissionPlan:
    """把已由核心层校验的文档转换为新的 ROS 消息，避免暴露内部字典。"""

    message = MissionPlan()
    schema = document["schema_version"]
    message.schema_version.major = schema["major"]
    message.schema_version.minor = schema["minor"]
    message.schema_version.patch = schema["patch"]
    message.plan_id = uuid_to_msg(_uuid(document["plan_id"]))
    message.revision = document["revision"]
    message.plan_hash = document["plan_hash"]
    message.source_text_hash = document["source_text_hash"]
    map_data = document["map"]
    message.map = MapRef(
        map_id=uuid_to_msg(_uuid(map_data["map_id"])),
        revision=map_data["revision"],
        frame_id=map_data["frame_id"],
        artifact_hash=map_data["artifact_hash"],
    )
    message.policy_version = document["policy_version"]

    for step_data in document["steps"]:
        step = MissionStep(
            step_id=uuid_to_msg(_uuid(step_data["step_id"])),
            step_index=step_data["step_index"],
            step_type=step_data["step_type"],
        )
        variant = {
            1: "navigate",
            2: "coverage_clean",
            3: "clean_target",
            4: "wait",
            5: "return_home",
        }[step_data["step_type"]]
        setattr(step, f"has_{variant}", True)
        setattr(step, variant, _step_to_message(variant, step_data[variant]))
        message.steps.append(step)

    for edge_data in document["edges"]:
        message.edges.append(
            MissionEdge(
                from_step_id=uuid_to_msg(_uuid(edge_data["from_step_id"])),
                to_step_id=uuid_to_msg(_uuid(edge_data["to_step_id"])),
                trigger=edge_data["trigger"],
                terminal=edge_data["terminal"],
                max_visits=edge_data["max_visits"],
            )
        )

    for evidence_data in document["evidence_refs"]:
        message.evidence_refs.append(
            EvidenceRef(
                evidence_id=uuid_to_msg(_uuid(evidence_data["evidence_id"])),
                test_id=evidence_data["test_id"],
                artifact_kind=evidence_data["artifact_kind"],
                uri=evidence_data["uri"],
                sha256=evidence_data["sha256"],
            )
        )
    return message


def _step_to_message(variant: str, data: dict):
    if variant == "navigate":
        pose_data = data["target_pose"]
        pose = PoseStamped()
        pose.header.frame_id = pose_data["frame_id"]
        for axis in ("x", "y", "z"):
            setattr(pose.pose.position, axis, pose_data["position"][axis])
        for axis in ("x", "y", "z", "w"):
            setattr(pose.pose.orientation, axis, pose_data["orientation"][axis])
        return NavigateStep(
            target_pose=pose,
            has_named_location=data["has_named_location"],
            named_location=data["named_location"],
            position_tolerance_m=data["position_tolerance_m"],
            yaw_tolerance_rad=data["yaw_tolerance_rad"],
            unreachable_policy=data["unreachable_policy"],
            strategy_id=data["strategy_id"],
        )
    if variant == "coverage_clean":
        return CoverageCleanStep(
            area_id=data["area_id"],
            area_revision=data["area_revision"],
            coverage_policy_id=data["coverage_policy_id"],
            cleaning_mode=data["cleaning_mode"],
            target_coverage_ratio=data["target_coverage_ratio"],
        )
    if variant == "clean_target":
        return CleanTargetStep(
            target_id=uuid_to_msg(_uuid(data["target_id"])),
            approach_policy_id=data["approach_policy_id"],
            verification_policy_id=data["verification_policy_id"],
            max_retries=data["max_retries"],
        )
    if variant == "wait":
        return WaitStep(
            condition_type=data["condition_type"],
            timeout=Duration(sec=data["timeout"]["sec"], nanosec=data["timeout"]["nanosec"]),
            state_key=data["state_key"],
        )
    return ReturnHomeStep(
        home_id=data["home_id"],
        failure_policy_id=data["failure_policy_id"],
    )


def _uuid(value: str):
    import uuid

    return uuid.UUID(value)


def main(args=None) -> None:
    import rclpy

    rclpy.init(args=args)
    spin_node_until_shutdown(ImmutablePlanStoreNode())


if __name__ == "__main__":
    main()
