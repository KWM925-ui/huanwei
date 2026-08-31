"""导航领域 Action 的纯逻辑适配边界。

本模块不导入 ROS 2，也不直接发布车辆命令。它只负责校验任务身份、地图
引用和导航步骤，并把 provider 的结果收敛为稳定的领域结果。真正的车辆
候选命令仍必须经过 trajectory_controller、command_arbiter 和 safety_gate。
默认 provider 明确返回“未配置”，因此不会把空操作伪装成导航成功。
"""

from __future__ import annotations

import math
import threading
import uuid
from dataclasses import dataclass
from enum import IntEnum
from typing import Callable, Protocol

from .mission_plan import MissionPlanIdentity, ZERO_UUID


class NavigationOutcome(IntEnum):
    """与 NavigateToPose.action 保持一致的领域结果枚举。"""

    COMPLETED = 1
    PARTIALLY_COMPLETED = 2
    UNREACHABLE = 3
    CANCELED = 4
    STOPPED = 5
    SAFETY_STOPPED = 6
    FAILED = 7


class NavigationPhase(IntEnum):
    """provider 可报告给上位执行器的过程阶段。"""

    APPROACHING = 1
    TRACKING = 2
    FINAL_ALIGN = 3
    BLOCKED = 4
    STOPPING = 5


class MapIdentityLike(Protocol):
    """导航适配器需要的地图引用最小接口。"""

    frame_id: str
    valid: bool


@dataclass(frozen=True)
class NavigationPose:
    """不依赖 ROS 消息的目标位姿表示。"""

    frame_id: str
    x_m: float
    y_m: float
    z_m: float
    qx: float
    qy: float
    qz: float
    qw: float

    @property
    def valid(self) -> bool:
        values = (self.x_m, self.y_m, self.z_m, self.qx, self.qy, self.qz, self.qw)
        if not self.frame_id.strip() or not all(math.isfinite(value) for value in values):
            return False
        # 允许小的数值误差，但不接受无法定义姿态的零四元数。
        return math.sqrt(self.qx**2 + self.qy**2 + self.qz**2 + self.qw**2) > 1e-6


@dataclass(frozen=True)
class NavigationStepSpec:
    """从 typed NavigateStep 提取出的只读导航参数。"""

    target_pose: NavigationPose
    has_named_location: bool
    named_location: str
    position_tolerance_m: float
    yaw_tolerance_rad: float
    unreachable_policy: int
    strategy_id: str

    def valid_for_map(self, map_frame_id: str) -> bool:
        """检查目标位姿和策略是否能在当前地图坐标系中解释。"""

        if not map_frame_id.strip() or not self.target_pose.valid:
            return False
        if self.target_pose.frame_id != map_frame_id:
            return False
        if self.has_named_location and not self.named_location.strip():
            return False
        if not math.isfinite(self.position_tolerance_m) or self.position_tolerance_m <= 0:
            return False
        if not math.isfinite(self.yaw_tolerance_rad) or self.yaw_tolerance_rad <= 0:
            return False
        if self.unreachable_policy not in (1, 2, 3):
            return False
        return bool(self.strategy_id.strip())


@dataclass(frozen=True)
class NavigationIdentity:
    """一次导航步骤的稳定业务身份。"""

    mission_id: uuid.UUID
    step_id: uuid.UUID
    task_id: uuid.UUID
    plan_identity: MissionPlanIdentity
    map_identity: MapIdentityLike

    @property
    def valid(self) -> bool:
        return (
            self.mission_id != ZERO_UUID
            and self.step_id != ZERO_UUID
            and self.task_id != ZERO_UUID
            and self.plan_identity.valid
            and self.map_identity.valid
        )


@dataclass(frozen=True)
class NavigationFeedback:
    """provider 的最小反馈；不会改变 supervisor 的状态权威。"""

    phase: int
    progress: float
    distance_remaining_m: float
    replan_count: int = 0
    degraded: bool = False
    detail: str = ""


@dataclass(frozen=True)
class NavigationProviderResult:
    """provider 返回的稳定结果和可选度量。"""

    outcome: int
    domain: str
    code: int
    detail: str
    final_pose: NavigationPose | None = None
    position_error_m: float | None = None
    yaw_error_rad: float | None = None
    path_length_m: float | None = None
    replan_count: int = 0
    attempt_count: int = 1


@dataclass(frozen=True)
class NavigationExecution:
    """适配器执行结果；replayed 表示没有重新调用 provider。"""

    result: NavigationProviderResult
    replayed: bool = False


class NavigationProvider(Protocol):
    """导航算法或厂商封装需要实现的最小接口。"""

    def execute(
        self,
        step: NavigationStepSpec,
        *,
        feedback: Callable[[NavigationFeedback], None],
        stop_requested: Callable[[], str | None],
    ) -> NavigationProviderResult:
        """执行一次导航；返回非 None 的停止原因时必须尽快停止。"""


class IdentityAwareNavigationProvider(Protocol):
    """需要把稳定导航身份传给下游 ROS Action 的 provider 扩展。"""

    def execute_for_identity(
        self,
        identity: NavigationIdentity,
        step: NavigationStepSpec,
        *,
        feedback: Callable[[NavigationFeedback], None],
        stop_requested: Callable[[], str | None],
    ) -> NavigationProviderResult:
        """执行一次带 mission/step/task 身份的导航。"""


class UnavailableNavigationProvider:
    """生产默认 provider：未接入真实规划器时稳定失败。"""

    def execute(
        self,
        step: NavigationStepSpec,
        *,
        feedback: Callable[[NavigationFeedback], None],
        stop_requested: Callable[[], str | None],
    ) -> NavigationProviderResult:
        del step, feedback, stop_requested
        return NavigationProviderResult(
            outcome=NavigationOutcome.FAILED,
            domain="MISSION",
            code=6,
            detail="导航 provider 尚未配置，不能冒充完成",
        )


class NavigationAdapterCore:
    """给 ROS ActionServer 使用的幂等、单活动导航适配器。"""

    def __init__(self, provider: NavigationProvider | None = None) -> None:
        self._provider = provider or UnavailableNavigationProvider()
        self._records: dict[
            tuple[uuid.UUID, uuid.UUID, uuid.UUID],
            tuple[tuple, NavigationProviderResult],
        ] = {}
        self._active_key: tuple[uuid.UUID, uuid.UUID, uuid.UUID] | None = None
        # ROS 2 ActionServer 使用多线程执行器时，多个 Goal 可能同时进入
        # 适配器；锁保证“单活动 provider”约束不是仅靠时序碰巧成立。
        self._lock = threading.Lock()

    def execute(
        self,
        identity: NavigationIdentity,
        step: NavigationStepSpec,
        *,
        feedback: Callable[[NavigationFeedback], None],
        stop_requested: Callable[[], str | None],
    ) -> NavigationExecution:
        """校验身份、执行 provider，并缓存同一业务 Goal 的终态结果。"""

        validation = self._validate(identity, step)
        if validation is not None:
            return NavigationExecution(validation)

        key = (identity.mission_id, identity.step_id, identity.task_id)
        fingerprint = (identity.plan_identity, identity.map_identity, step)
        # 只在检查/占用阶段持锁；provider 执行可能是长任务，不能让第二个
        # Goal 阻塞到第一个结束后再偷偷接着执行。
        with self._lock:
            previous = self._records.get(key)
            if previous is not None:
                previous_fingerprint, previous_result = previous
                if previous_fingerprint != fingerprint:
                    return NavigationExecution(
                        NavigationProviderResult(
                            NavigationOutcome.FAILED,
                            "COMMON",
                            4,
                            "同一导航业务 ID 的载荷发生冲突",
                        )
                    )
                return NavigationExecution(previous_result, replayed=True)
            if self._active_key is not None:
                return NavigationExecution(
                    NavigationProviderResult(
                        NavigationOutcome.FAILED,
                        "COMMON",
                        3,
                        "已有其他导航步骤正在执行",
                    )
                )

            stop_reason = stop_requested()
            if stop_reason is not None:
                result = self._stop_result(stop_reason)
                self._records[key] = (fingerprint, result)
                return NavigationExecution(result)
            self._active_key = key

        try:
            identity_executor = getattr(self._provider, "execute_for_identity", None)
            if identity_executor is not None:
                result = identity_executor(
                    identity,
                    step,
                    feedback=feedback,
                    stop_requested=stop_requested,
                )
            else:
                result = self._provider.execute(
                    step,
                    feedback=feedback,
                    stop_requested=stop_requested,
                )
            result = self._normalize_result(result)
        except Exception as exc:  # noqa: BLE001 - provider 故障必须收敛为失败结果
            result = NavigationProviderResult(
                NavigationOutcome.FAILED,
                "COMMON",
                8,
                f"导航 provider 异常: {exc}",
            )
        finally:
            with self._lock:
                self._active_key = None
                self._records[key] = (fingerprint, result)
        return NavigationExecution(result)

    @staticmethod
    def _validate(
        identity: NavigationIdentity,
        step: NavigationStepSpec,
    ) -> NavigationProviderResult | None:
        if not identity.valid:
            return NavigationProviderResult(
                NavigationOutcome.FAILED,
                "COMMON",
                1,
                "导航 Goal 身份或计划引用无效",
            )
        if not step.valid_for_map(identity.map_identity.frame_id):
            return NavigationProviderResult(
                NavigationOutcome.FAILED,
                "COMMON",
                1,
                "导航目标不符合地图坐标系或策略约束",
            )
        return None

    @staticmethod
    def _stop_result(reason: str) -> NavigationProviderResult:
        if reason == "CANCEL":
            return NavigationProviderResult(
                NavigationOutcome.CANCELED,
                "COMMON",
                9,
                "导航步骤已取消",
            )
        return NavigationProviderResult(
            NavigationOutcome.SAFETY_STOPPED,
            "MISSION",
            6,
            "导航步骤因 session 或安全许可失效而停止",
        )

    @staticmethod
    def _normalize_result(result: NavigationProviderResult) -> NavigationProviderResult:
        if not isinstance(result, NavigationProviderResult):
            raise TypeError("navigation provider 必须返回 NavigationProviderResult")
        if result.outcome not in {int(item) for item in NavigationOutcome}:
            raise ValueError("navigation provider 返回未知 outcome")
        if not result.domain.strip() or result.code < 0:
            raise ValueError("navigation provider 返回无效 result code")
        if result.final_pose is not None and not result.final_pose.valid:
            raise ValueError("navigation provider 返回无效终点位姿")
        metrics = (result.position_error_m, result.yaw_error_rad, result.path_length_m)
        if any(value is not None and not math.isfinite(value) for value in metrics):
            raise ValueError("navigation provider 返回非有限度量")
        if result.replan_count < 0 or result.attempt_count <= 0:
            raise ValueError("navigation provider 返回无效计数")
        return result
