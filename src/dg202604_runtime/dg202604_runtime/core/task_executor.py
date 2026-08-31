"""P1-07 任务执行器的纯逻辑骨架。

本模块不导入 ROS 2，也不生成车辆或作业命令。它只负责把一个已经由
``immutable_plan_store`` 校验过的 typed 计划变成确定的步骤游标，并维护
领域任务的幂等边界。导航、覆盖清扫和目标清扫等动作将在各自接口落地后
作为独立 handler 接入，不能在这里用空操作冒充完成。本阶段只接入已冻结的清扫步骤，不实现机械臂或抓取动作。
"""

from __future__ import annotations

import re
import uuid
from dataclasses import dataclass
from typing import TYPE_CHECKING

from .mission_plan import MissionPlanIdentity, ZERO_UUID

if TYPE_CHECKING:
    from .navigation_adapter import NavigationStepSpec


_SHA256_PATTERN = re.compile(r"^sha256:[0-9a-f]{64}$")
NAVIGATE_STEP = 1
WAIT_STEP = 4
SUCCESS_TRIGGER = 1


@dataclass(frozen=True)
class TaskMapIdentity:
    """计划绑定的地图身份；地图变更必须产生新的任务计划。"""

    map_id: uuid.UUID
    revision: int
    frame_id: str
    artifact_hash: str

    @property
    def valid(self) -> bool:
        return (
            self.map_id != ZERO_UUID
            and type(self.revision) is int
            and self.revision > 0
            and bool(self.frame_id.strip())
            and _SHA256_PATTERN.fullmatch(self.artifact_hash) is not None
        )


@dataclass(frozen=True)
class TaskStepSpec:
    """执行器需要的最小步骤信息；具体 payload 仍保留在 typed ROS 消息中。"""

    step_id: uuid.UUID
    step_index: int
    step_type: int
    wait_timeout_ns: int = 0
    navigation: "NavigationStepSpec | None" = None


def task_id_for_step(mission_id: uuid.UUID, step_id: uuid.UUID) -> uuid.UUID:
    """为计划中没有单独 task_id 字段的步骤生成稳定业务 task ID。

    该约定只用于把领域 Action、命令和证据串起来；同一 mission/step 重试时
    必须得到同一个 ID，不能在每次网络重试时重新生成随机 UUID。
    """

    if mission_id == ZERO_UUID or step_id == ZERO_UUID:
        return ZERO_UUID
    return uuid.uuid5(
        uuid.NAMESPACE_URL,
        f"dg202604/mission/{mission_id}/step/{step_id}",
    )


@dataclass(frozen=True)
class TaskEdgeSpec:
    """任务图的一条确定性边。"""

    from_step_id: uuid.UUID
    to_step_id: uuid.UUID
    trigger: int
    terminal: bool
    max_visits: int


@dataclass(frozen=True)
class TaskPlanSpec:
    """由 GetMissionPlan 返回后转换出的只读执行视图。"""

    identity: MissionPlanIdentity
    map_identity: TaskMapIdentity
    policy_version: str
    steps: tuple[TaskStepSpec, ...]
    edges: tuple[TaskEdgeSpec, ...]

    def validate_graph(self) -> tuple[bool, str]:
        """再次检查执行器依赖的顺序和分支条件，避免信任不完整的外部消息。"""

        if not self.steps:
            return False, "任务计划没有步骤"
        indexes = [step.step_index for step in self.steps]
        if indexes != list(range(len(self.steps))):
            return False, "任务步骤 index 必须从 0 连续递增"
        step_ids = [step.step_id for step in self.steps]
        if any(step_id == ZERO_UUID for step_id in step_ids) or len(set(step_ids)) != len(step_ids):
            return False, "任务步骤 ID 必须非零且唯一"
        if any(step.step_type <= 0 for step in self.steps):
            return False, "任务步骤类型无效"
        branch_keys: set[tuple[uuid.UUID, int]] = set()
        for edge in self.edges:
            if edge.from_step_id not in step_ids:
                return False, "任务边的起点不存在"
            if not edge.terminal and edge.to_step_id not in step_ids:
                return False, "任务边的终点不存在"
            if edge.terminal and edge.to_step_id != ZERO_UUID:
                return False, "终止边必须指向零 UUID"
            if edge.max_visits <= 0:
                return False, "任务边 max_visits 必须为正"
            key = (edge.from_step_id, edge.trigger)
            if key in branch_keys:
                return False, "同一步骤同一 trigger 存在多个后继"
            branch_keys.add(key)
        return True, "任务图有效"


@dataclass(frozen=True)
class TaskGoalSpec:
    """ExecuteMission Goal 的非 ROS 表示。"""

    mission_id: uuid.UUID
    plan_identity: MissionPlanIdentity
    map_identity: TaskMapIdentity
    policy_version: str
    run_id: uuid.UUID
    channel_session_id: uuid.UUID


@dataclass(frozen=True)
class TaskExecutorDecision:
    """纯逻辑决策，ROS 层负责映射为 Action ResultStatus。"""

    accepted: bool
    domain: str
    code: int
    detail: str
    replayed: bool = False
    terminal: bool = False
    next_step_index: int | None = None


@dataclass
class _ExecutionRecord:
    fingerprint: tuple
    cursor: int = 0
    edge_visits: dict[tuple[uuid.UUID, uuid.UUID, int, bool], int] | None = None
    terminal: bool = False
    outcome: int | None = None
    detail: str = ""


class TaskExecutorCore:
    """维护单一领域任务的执行游标，不拥有 supervisor 的业务状态。"""

    def __init__(self, supported_step_types: set[int] | frozenset[int] | None = None) -> None:
        self._records: dict[uuid.UUID, _ExecutionRecord] = {}
        self._active_mission_id: uuid.UUID | None = None
        # 默认只启用已经验证的 WAIT；运行节点显式加入导航后才会调用领域 Action。
        self._supported_step_types = frozenset(
            {WAIT_STEP} if supported_step_types is None else supported_step_types
        )

    def admit(
        self,
        goal: TaskGoalSpec,
        plan: TaskPlanSpec,
        *,
        run_id: uuid.UUID,
        channel_session_id: uuid.UUID,
    ) -> TaskExecutorDecision:
        """校验 Goal 与只读计划的一致性，并建立领域任务幂等记录。"""

        if goal.mission_id == ZERO_UUID:
            return self._reject("MISSION", 1, "mission_id 必须为非零 UUID")
        if not goal.plan_identity.valid or not plan.identity.valid:
            return self._reject("MISSION", 4, "任务计划引用格式无效")
        if not goal.map_identity.valid or not plan.map_identity.valid:
            return self._reject("MISSION", 4, "地图引用格式无效")
        if not goal.policy_version.strip() or not plan.policy_version.strip():
            return self._reject("MISSION", 4, "policy_version 不能为空")
        if goal.run_id != run_id or goal.channel_session_id != channel_session_id:
            return self._reject("TRANSPORT", 1, "Goal 不属于当前 run/channel session")
        if goal.plan_identity != plan.identity:
            return self._reject("MISSION", 4, "Goal 计划引用与 immutable_plan_store 返回值不一致")
        if goal.map_identity != plan.map_identity:
            return self._reject("MISSION", 4, "Goal 地图引用与计划不一致")
        if goal.policy_version != plan.policy_version:
            return self._reject("MISSION", 4, "Goal policy_version 与计划不一致")
        valid_graph, graph_detail = plan.validate_graph()
        if not valid_graph:
            return self._reject("MISSION", 6, graph_detail)

        fingerprint = (
            goal.plan_identity,
            goal.map_identity,
            goal.policy_version,
        )
        previous = self._records.get(goal.mission_id)
        if previous is not None:
            if previous.fingerprint != fingerprint:
                return self._reject("COMMON", 4, "同一 mission_id 的 Goal 载荷不一致")
            return TaskExecutorDecision(
                True,
                "COMMON",
                0,
                "idempotent replay: 任务不会重复执行",
                replayed=True,
                terminal=previous.terminal,
                next_step_index=None if previous.terminal else previous.cursor,
            )
        if self._active_mission_id is not None and self._active_mission_id != goal.mission_id:
            return self._reject("MISSION", 5, "已有其他领域任务正在执行")
        self._records[goal.mission_id] = _ExecutionRecord(
            fingerprint=fingerprint,
            edge_visits={},
        )
        self._active_mission_id = goal.mission_id
        return TaskExecutorDecision(True, "COMMON", 0, "任务执行已接纳", next_step_index=0)

    def begin_step(
        self,
        mission_id: uuid.UUID,
        plan: TaskPlanSpec,
        step: TaskStepSpec,
    ) -> TaskExecutorDecision:
        """返回下一步是否有已落地的领域 handler；未知动作必须失败。"""

        record = self._records.get(mission_id)
        if record is None or record.terminal:
            return self._reject("MISSION", 1, "任务不存在或已经结束")
        if record.cursor != step.step_index:
            return self._reject("COMMON", 4, "执行游标与步骤 index 不一致")
        if step.step_type not in self._supported_step_types:
            return self._reject("MISSION", 6, "该步骤的下游 Action 尚未接入，不能冒充完成")
        if step.step_type == WAIT_STEP and step.wait_timeout_ns <= 0:
            return self._reject("MISSION", 6, "WAIT 步骤 timeout 必须为正")
        return TaskExecutorDecision(True, "COMMON", 0, "步骤已准备执行", next_step_index=step.step_index)

    def complete_step(
        self,
        mission_id: uuid.UUID,
        plan: TaskPlanSpec,
        step: TaskStepSpec,
    ) -> TaskExecutorDecision:
        """按成功 trigger 推进唯一后继；无后继或越界都稳定失败。"""

        record = self._records.get(mission_id)
        if record is None or record.terminal:
            return self._reject("MISSION", 1, "任务不存在或已经结束")
        if record.cursor != step.step_index:
            return self._reject("COMMON", 4, "完成步骤与执行游标不一致")
        outgoing = [
            edge
            for edge in plan.edges
            if edge.from_step_id == step.step_id and edge.trigger == SUCCESS_TRIGGER
        ]
        if len(outgoing) != 1:
            return self._finish_failure(
                mission_id,
                "MISSION",
                6,
                "成功 trigger 必须且只能有一条后继边",
            )
        edge = outgoing[0]
        edge_key = (edge.from_step_id, edge.to_step_id, edge.trigger, edge.terminal)
        if record.edge_visits is None:
            record.edge_visits = {}
        visits = record.edge_visits.get(edge_key, 0) + 1
        if visits > edge.max_visits:
            return self._finish_failure(
                mission_id,
                "MISSION",
                6,
                "任务边访问次数超过 max_visits",
            )
        record.edge_visits[edge_key] = visits
        if edge.terminal:
            record.terminal = True
            record.outcome = 1
            record.detail = "任务计划已完成"
            self._active_mission_id = None
            return TaskExecutorDecision(True, "COMMON", 0, record.detail, terminal=True)
        next_step = next(
            (candidate for candidate in plan.steps if candidate.step_id == edge.to_step_id),
            None,
        )
        if next_step is None:
            return self._finish_failure(mission_id, "MISSION", 6, "后继步骤不存在")
        record.cursor = next_step.step_index
        return TaskExecutorDecision(True, "COMMON", 0, "步骤已完成，进入下一步", next_step_index=record.cursor)

    def finish_failure(self, mission_id: uuid.UUID, domain: str, code: int, detail: str) -> TaskExecutorDecision:
        return self._finish_failure(mission_id, domain, code, detail)

    def terminal_result(self, mission_id: uuid.UUID) -> tuple[int | None, str]:
        """返回已完成领域任务的终态，供 Action 重试复用原结果。"""

        record = self._records.get(mission_id)
        if record is None or not record.terminal:
            return None, "任务尚未结束"
        return record.outcome, record.detail

    def cancel(self, mission_id: uuid.UUID, *, safety: bool = False) -> TaskExecutorDecision:
        record = self._records.get(mission_id)
        if record is None or record.terminal:
            return self._reject("MISSION", 1, "任务不存在或已经结束")
        record.terminal = True
        record.outcome = 5 if safety else 2
        record.detail = "session 失效，任务已安全停止" if safety else "任务已取消"
        self._active_mission_id = None
        return TaskExecutorDecision(
            True,
            "MISSION" if safety else "COMMON",
            6 if safety else 0,
            record.detail,
            terminal=True,
        )

    def _finish_failure(self, mission_id: uuid.UUID, domain: str, code: int, detail: str) -> TaskExecutorDecision:
        record = self._records.get(mission_id)
        if record is not None:
            record.terminal = True
            record.outcome = 4
            record.detail = detail
        if self._active_mission_id == mission_id:
            self._active_mission_id = None
        return self._reject(domain, code, detail, terminal=True)

    @staticmethod
    def _reject(domain: str, code: int, detail: str, *, terminal: bool = False) -> TaskExecutorDecision:
        return TaskExecutorDecision(False, domain, code, detail, terminal=terminal)
