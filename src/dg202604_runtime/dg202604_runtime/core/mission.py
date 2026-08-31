"""任务监督器的纯逻辑状态核心。

这个模块只负责回答三个问题：当前任务是什么、某个高层意图能否接受、接受后状态
如何变化。它故意不依赖 ROS 2，也不发布车辆命令，因此状态规则可以用快速单元测试
独立验证，ROS 节点只承担消息转换和唯一发布者职责。
"""

from __future__ import annotations

import hashlib
import math
import uuid
from dataclasses import dataclass
from typing import Callable


IDLE = 0
STARTING = 1
RUNNING = 2
PAUSING = 3
PAUSED = 4
RETURNING = 5
CANCELING = 6
CANCELED = 7
STOPPING = 8
STOPPED = 9
COMPLETED = 10
FAILED = 11
SAFETY_STOPPED = 12

START = 1
PAUSE = 2
RESUME = 3
RETURN_HOME = 4
CANCEL = 5
STOP = 6

# ExecuteMission Action 的领域结果值；这里复制接口语义，避免纯逻辑核心依赖 ROS 2。
EXECUTION_COMPLETED = 1
EXECUTION_CANCELED = 2
EXECUTION_STOPPED = 3
EXECUTION_FAILED = 4
EXECUTION_SAFETY_STOPPED = 5

ZERO_UUID = uuid.UUID(int=0)
VALID_INTENTS = (START, PAUSE, RESUME, RETURN_HOME, CANCEL, STOP)
TERMINAL_STATES = (CANCELED, STOPPED, COMPLETED, FAILED)


@dataclass(frozen=True)
class MissionPlanIdentity:
    """已经由上游校验并冻结的任务计划引用。"""

    plan_id: uuid.UUID
    revision: int
    plan_hash: str

    @property
    def valid(self) -> bool:
        """拒绝空 ID、零版本和空哈希，避免 supervisor 猜测任务内容。"""

        return (
            self.plan_id != ZERO_UUID
            and type(self.revision) is int
            and self.revision > 0
            and isinstance(self.plan_hash, str)
            and bool(self.plan_hash.strip())
            and len(self.plan_hash) <= 128
        )


@dataclass(frozen=True)
class MissionRequest:
    """与 ROS Service 无关的规范化意图请求。"""

    request_id: uuid.UUID
    source: str
    subject_id: str
    authz_context_id: str
    intent: int
    mission_plan: MissionPlanIdentity | None = None
    target_mission_id: uuid.UUID | None = None
    expected_state_revision: int | None = None
    reason: str = ""

    @property
    def idempotency_key(self) -> tuple[str, str, uuid.UUID]:
        """按冻结契约使用 source、subject 和 request_id 组成幂等键。"""

        return self.source, self.subject_id, self.request_id

    def fingerprint(self) -> str:
        """生成稳定载荷指纹，用于发现同一幂等键被换内容重放。"""

        plan = self.mission_plan
        values = (
            self.intent,
            str(plan.plan_id) if plan else "",
            plan.revision if plan else 0,
            plan.plan_hash if plan else "",
            str(self.target_mission_id) if self.target_mission_id else "",
            self.expected_state_revision if self.expected_state_revision is not None else "",
            self.authz_context_id,
            self.reason,
        )
        return hashlib.sha256(repr(values).encode("utf-8")).hexdigest()


@dataclass(frozen=True)
class MissionSnapshot:
    """上位机应显示的唯一任务状态快照。"""

    mission_id: uuid.UUID | None
    state: int
    state_revision: int
    overall_progress: float
    last_domain: str
    last_code: int
    last_detail: str

    @property
    def has_mission(self) -> bool:
        return self.mission_id is not None

    @property
    def next_allowed_intents(self) -> tuple[int, ...]:
        return allowed_intents(self.state)


@dataclass(frozen=True)
class MissionDecision:
    """一次请求的稳定响应，幂等重放时原样返回。"""

    accepted: bool
    snapshot: MissionSnapshot
    domain: str
    code: int
    detail: str
    replayed: bool = False


@dataclass(frozen=True)
class _IdempotencyRecord:
    fingerprint: str
    decision: MissionDecision


def allowed_intents(state: int) -> tuple[int, ...]:
    """给界面提供提示，但服务端仍会独立校验，不能信任按钮状态。"""

    return {
        IDLE: (START,),
        STARTING: (RETURN_HOME, CANCEL, STOP),
        RUNNING: (PAUSE, RETURN_HOME, CANCEL, STOP),
        PAUSING: (RETURN_HOME, CANCEL, STOP),
        PAUSED: (RESUME, RETURN_HOME, CANCEL, STOP),
        RETURNING: (CANCEL, STOP),
        CANCELING: (STOP,),
        STOPPING: (),
        CANCELED: (START,),
        STOPPED: (START,),
        COMPLETED: (START,),
        FAILED: (START,),
        SAFETY_STOPPED: (CANCEL, STOP),
    }.get(state, ())


class MissionSupervisorCore:
    """持有单一任务状态，并以默认拒绝方式处理操作意图。

    接受 START 后先进入 STARTING；只有 task_executor 确认 Goal 并返回结果，才推进
    RUNNING 或业务终态，避免 supervisor 自己伪造执行完成。
    """

    def __init__(
        self,
        mission_id_factory: Callable[[], uuid.UUID] = uuid.uuid4,
        *,
        idempotency_capacity: int = 1024,
    ) -> None:
        if type(idempotency_capacity) is not int or idempotency_capacity <= 0:
            raise ValueError("idempotency_capacity must be a positive integer")
        self._mission_id_factory = mission_id_factory
        self._idempotency_capacity = idempotency_capacity
        self._records: dict[tuple[str, str, uuid.UUID], _IdempotencyRecord] = {}
        self._record_order: list[tuple[str, str, uuid.UUID]] = []
        self._snapshot = MissionSnapshot(None, IDLE, 0, 0.0, "MISSION", 0, "idle")

    @property
    def snapshot(self) -> MissionSnapshot:
        return self._snapshot

    def reject(self, domain: str, code: int, detail: str) -> MissionDecision:
        """在节点未激活等外部边界条件下返回拒绝，不改动任务状态。"""

        return self._decision(False, domain, code, detail)

    def executor_ready(self, mission_id: uuid.UUID) -> MissionDecision:
        '''只有已接受的当前任务才能由执行器确认进入 RUNNING。'''

        if mission_id != self._snapshot.mission_id:
            return self._decision(False, 'MISSION', 1, '执行器任务 ID 与当前任务不一致')
        if self._snapshot.state != STARTING:
            return self._decision(False, 'MISSION', 1, '当前任务不在等待执行器确认的状态')
        return self._transition(RUNNING, 'task executor accepted the mission')

    def executor_feedback(
        self, mission_id: uuid.UUID, *, overall_progress: float, detail: str = ''
    ) -> MissionDecision:
        '''接收执行器进度，不改变任务状态版本，也不授予额外权限。'''

        if mission_id != self._snapshot.mission_id:
            return self._decision(False, 'MISSION', 1, '执行器反馈任务 ID 与当前任务不一致')
        if self._snapshot.state not in (STARTING, RUNNING, PAUSING, RETURNING, CANCELING, STOPPING):
            return self._decision(False, 'MISSION', 1, '终态任务不能继续接收执行器反馈')
        if not isinstance(overall_progress, (int, float)) or not math.isfinite(float(overall_progress)):
            return self._decision(False, 'COMMON', 1, '执行器进度不是数字')
        progress = max(0.0, min(1.0, float(overall_progress)))
        self._snapshot = MissionSnapshot(
            self._snapshot.mission_id,
            self._snapshot.state,
            self._snapshot.state_revision,
            progress,
            self._snapshot.last_domain,
            self._snapshot.last_code,
            detail or self._snapshot.last_detail,
        )
        return self._decision(True, 'COMMON', 0, '执行器进度已更新')

    def executor_result(
        self,
        mission_id: uuid.UUID,
        *,
        outcome: int,
        domain: str,
        code: int,
        detail: str,
    ) -> MissionDecision:
        '''把 Action 终态映射为唯一业务终态；未知结果默认失败。'''

        if mission_id != self._snapshot.mission_id:
            return self._decision(False, 'MISSION', 1, '执行器结果任务 ID 与当前任务不一致')
        if self._snapshot.state in TERMINAL_STATES or self._snapshot.state == IDLE:
            return self._decision(False, 'MISSION', 1, '当前任务已无可接收的执行器结果')
        target_state = {
            EXECUTION_COMPLETED: COMPLETED,
            EXECUTION_CANCELED: CANCELED,
            EXECUTION_STOPPED: STOPPED,
            EXECUTION_SAFETY_STOPPED: SAFETY_STOPPED,
            EXECUTION_FAILED: FAILED,
        }.get(outcome, FAILED)
        progress = 1.0 if target_state == COMPLETED else self._snapshot.overall_progress
        self._snapshot = MissionSnapshot(
            self._snapshot.mission_id,
            target_state,
            self._snapshot.state_revision + 1,
            progress,
            domain,
            code,
            detail,
        )
        return self._decision(True, domain, code, detail)

    def handle(self, request: MissionRequest, *, can_accept_start: bool) -> MissionDecision:
        """校验并处理意图；所有拒绝都返回当前真实状态而不是猜测状态。"""

        fingerprint = request.fingerprint()
        previous = self._records.get(request.idempotency_key)
        if previous is not None:
            if previous.fingerprint == fingerprint:
                old = previous.decision
                return MissionDecision(
                    old.accepted, old.snapshot, old.domain, old.code, old.detail, replayed=True
                )
            return self._decision(False, "COMMON", 4, "idempotency key reused with different payload")

        decision = self._handle_new(request, can_accept_start=can_accept_start)
        self._remember(request, fingerprint, decision)
        return decision

    def _handle_new(self, request: MissionRequest, *, can_accept_start: bool) -> MissionDecision:
        validation_error = self._validate_common(request)
        if validation_error is not None:
            return validation_error
        if request.expected_state_revision is not None:
            if request.expected_state_revision != self._snapshot.state_revision:
                return self._decision(False, "COMMON", 4, "expected state revision does not match")

        if request.intent == START:
            return self._start(request, can_accept_start=can_accept_start)
        if self._snapshot.mission_id is None:
            return self._decision(False, "MISSION", 1, "there is no active mission to control")
        if request.target_mission_id is None:
            return self._decision(False, "COMMON", 1, "target_mission_id is required")
        if request.target_mission_id != self._snapshot.mission_id:
            return self._decision(False, "MISSION", 1, "target mission does not match current mission")
        if request.intent not in allowed_intents(self._snapshot.state):
            return self._decision(False, "MISSION", 1, "intent is not allowed in current state")

        target_state = {
            PAUSE: PAUSING,
            RESUME: RUNNING,
            RETURN_HOME: RETURNING,
            CANCEL: CANCELING,
            STOP: STOPPING,
        }[request.intent]
        return self._transition(target_state, f"intent {request.intent} accepted")

    def _validate_common(self, request: MissionRequest) -> MissionDecision | None:
        if request.request_id == ZERO_UUID:
            return self._decision(False, "COMMON", 1, "request_id must be nonzero")
        if not request.source.strip() or not request.subject_id.strip():
            return self._decision(False, "COMMON", 1, "source and subject_id are required")
        if not request.authz_context_id.strip():
            return self._decision(False, "COMMON", 5, "authz_context_id is required")
        if request.intent not in VALID_INTENTS:
            return self._decision(False, "COMMON", 1, "unknown mission intent")
        if request.expected_state_revision is not None:
            if type(request.expected_state_revision) is not int or request.expected_state_revision < 0:
                return self._decision(False, "COMMON", 1, "expected_state_revision is invalid")
        return None

    def _start(self, request: MissionRequest, *, can_accept_start: bool) -> MissionDecision:
        if self._snapshot.state not in (IDLE,) + TERMINAL_STATES:
            return self._decision(False, "COMMON", 3, "another mission is already active")
        if request.target_mission_id is not None:
            return self._decision(False, "COMMON", 1, "START must not target an existing mission")
        if request.mission_plan is None or not request.mission_plan.valid:
            return self._decision(False, "MISSION", 3, "START requires a validated immutable mission plan")
        if not can_accept_start:
            return self._decision(False, "MISSION", 2, "system readiness does not allow START")

        mission_id = self._mission_id_factory()
        if not isinstance(mission_id, uuid.UUID) or mission_id == ZERO_UUID:
            return self._decision(False, "COMMON", 8, "mission ID authority returned an invalid UUID")
        self._snapshot = MissionSnapshot(
            mission_id,
            STARTING,
            self._snapshot.state_revision + 1,
            0.0,
            "MISSION",
            0,
            "START accepted; waiting for task executor",
        )
        return self._decision(True, "COMMON", 0, self._snapshot.last_detail)

    def _transition(self, target_state: int, detail: str) -> MissionDecision:
        self._snapshot = MissionSnapshot(
            self._snapshot.mission_id,
            target_state,
            self._snapshot.state_revision + 1,
            self._snapshot.overall_progress,
            "MISSION",
            0,
            detail,
        )
        return self._decision(True, "COMMON", 0, detail)

    def _decision(self, accepted: bool, domain: str, code: int, detail: str) -> MissionDecision:
        return MissionDecision(accepted, self._snapshot, domain, code, detail)

    def _remember(
        self, request: MissionRequest, fingerprint: str, decision: MissionDecision
    ) -> None:
        key = request.idempotency_key
        self._records[key] = _IdempotencyRecord(fingerprint, decision)
        self._record_order.append(key)
        if len(self._record_order) > self._idempotency_capacity:
            oldest = self._record_order.pop(0)
            self._records.pop(oldest, None)
