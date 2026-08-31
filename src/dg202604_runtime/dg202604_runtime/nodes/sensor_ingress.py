"""可复用的 ROS 2 标准传感器逐帧关联适配器。"""

from __future__ import annotations

import copy
import threading
from collections.abc import Callable

from dg202604_interfaces.msg import SensorSampleTiming, TransportSessionState
from rclpy.callback_groups import CallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration as RclpyDuration
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)
from sensor_msgs.msg import PointCloud2

from ..core.sensor_ingress import (
    AssociatedSample,
    AssociationDecision,
    AssociationStatus,
    RegisteredSensorAssociation,
    SensorSession,
    TimingEvidence,
)
from ..core.identity_clock import MonotonicMessageGuard
from .common import (
    duration_to_ns,
    freshness_time_quality_valid,
    schema_version_tuple,
    session_epoch_from_message,
    time_from_msg,
    uuid_from_msg,
)
from .safety_ros import TRANSPORT_SESSION_QOS


POINTCLOUD_STREAM_QOS = QoSProfile(
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=3,
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
    deadline=RclpyDuration(nanoseconds=150_000_000),
    lifespan=RclpyDuration(nanoseconds=80_000_000),
)

SENSOR_SAMPLE_TIMING_QOS = QoSProfile(
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=20,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.VOLATILE,
    lifespan=RclpyDuration(nanoseconds=80_000_000),
)


class RegisteredPointCloudIngress:
    """把 ``PointCloud2`` 与其时间 sidecar 组成一次原子消费回调。

    ``on_sample`` 在内部锁内同步执行，回调必须只做快速复制或入队。这样
    session 轮换不能在“验证完成”和“交给消费者”之间插入旧世代消息；耗时
    点云算法应在调用方自己的工作线程中运行，并在真正使用前再次核验业务状态。
    """

    def __init__(
        self,
        node: Node,
        *,
        on_sample: Callable[[AssociatedSample[PointCloud2]], None],
        on_rejection: Callable[[AssociationDecision[PointCloud2]], None] | None = None,
        pointcloud_topic: str = "sensors/lidar/points",
        timing_topic: str = "sensors/sample_timing",
        session_topic: str = "transport/session_state",
        stream_id: str = "lidar_pointcloud_raw",
        callback_group: CallbackGroup | None = None,
    ) -> None:
        if not isinstance(node, Node):
            raise TypeError("node 必须是 rclpy Node")
        if not callable(on_sample):
            raise TypeError("on_sample 必须可调用")
        self._node = node
        self._on_sample = on_sample
        self._on_rejection = on_rejection
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._lock = threading.RLock()
        self._session_guard = MonotonicMessageGuard()
        self._association = RegisteredSensorAssociation[PointCloud2](
            stream_id=stream_id,
            hard_drop_age_ns=80_000_000,
            association_cache_window_ns=200_000_000,
            session_max_age_ns=100_000_000,
        )
        self._subscriptions = (
            node.create_subscription(
                TransportSessionState,
                session_topic,
                self._on_session,
                TRANSPORT_SESSION_QOS,
                callback_group=callback_group,
            ),
            node.create_subscription(
                PointCloud2,
                pointcloud_topic,
                self._on_pointcloud,
                POINTCLOUD_STREAM_QOS,
                callback_group=callback_group,
            ),
            node.create_subscription(
                SensorSampleTiming,
                timing_topic,
                self._on_timing,
                SENSOR_SAMPLE_TIMING_QOS,
                callback_group=callback_group,
            ),
        )

    @property
    def association(self) -> RegisteredSensorAssociation[PointCloud2]:
        """暴露只读使用的关联状态，供诊断和定向测试检查。"""

        return self._association

    @property
    def steady_now_ns(self) -> int:
        """返回只用于本地心跳/缓存检查的 steady time。"""

        return self._steady_clock.now().nanoseconds

    def _on_session(self, message: TransportSessionState) -> None:
        received_steady_ns = self._steady_clock.now().nanoseconds
        received_ros_ns = self._node.get_clock().now().nanoseconds
        try:
            authority_boot_id = uuid_from_msg(message.context.producer_boot_id)
            raw_epoch = (
                uuid_from_msg(message.context.run_id),
                uuid_from_msg(message.context.channel_session_id),
            )
            sequence = int(message.context.sequence)
        except (TypeError, ValueError):
            self._notify_rejection(
                AssociationStatus.INVALID,
                "transport session 的 UUID 或 sequence 字段损坏",
            )
            return
        with self._lock:
            if not self._session_guard.accept(
                authority_boot_id,
                sequence,
                raw_epoch,
            ):
                if self._session_guard.same_epoch_restart(
                    authority_boot_id,
                    raw_epoch,
                ):
                    self._session_guard.retire_current_epoch()
                    self._association.set_session(
                        None,
                        received_steady_ns=received_steady_ns,
                    )
                return

            # DDS lifespan 不能替代应用层源时间检查；一个刚到达但源时间过期
            # 的 READY 包也不得刷新本地活动 session。
            generated_ns = time_from_msg(message.freshness.generated_stamp)
            max_age_ns = duration_to_ns(message.freshness.max_transport_age)
            source_age_valid = bool(
                generated_ns > 0
                and max_age_ns > 0
                and received_ros_ns >= generated_ns
                and received_ros_ns - generated_ns <= max_age_ns
            )
            epoch = session_epoch_from_message(message)
            session = (
                SensorSession(epoch.run_id, epoch.channel_session_id)
                if epoch is not None
                and message.status.success
                and freshness_time_quality_valid(message.freshness)
                and source_age_valid
                else None
            )
            self._association.set_session(
                session,
                received_steady_ns=received_steady_ns,
            )

    def _on_pointcloud(self, message: PointCloud2) -> None:
        received_steady_ns = self._steady_clock.now().nanoseconds
        now_source_ns = self._node.get_clock().now().nanoseconds
        with self._lock:
            decision = self._association.offer_payload(
                copy.deepcopy(message),
                source_stamp_ns=time_from_msg(message.header.stamp),
                source_frame_id=message.header.frame_id,
                received_steady_ns=received_steady_ns,
                now_source_ns=now_source_ns,
            )
        self._dispatch(decision, now_source_ns, received_steady_ns)

    def _on_timing(self, message: SensorSampleTiming) -> None:
        # 一个 sidecar topic 承载多个注册流，其他流不属于本关联门，也不是错误。
        if message.stream_id != self._association.stream_id:
            return
        received_steady_ns = self._steady_clock.now().nanoseconds
        now_source_ns = self._node.get_clock().now().nanoseconds
        try:
            evidence = TimingEvidence(
                schema_version=schema_version_tuple(message.context),
                session=SensorSession(
                    uuid_from_msg(message.context.run_id),
                    uuid_from_msg(message.context.channel_session_id),
                ),
                producer_boot_id=uuid_from_msg(message.context.producer_boot_id),
                context_sequence=int(message.context.sequence),
                correlation_mode=int(message.correlation_mode),
                stream_id=message.stream_id,
                sample_sequence=int(message.sample_sequence),
                source_stamp_ns=time_from_msg(message.source_stamp),
                source_frame_id=message.source_frame_id,
                source_stamp_valid=bool(message.time_quality.source_stamp_valid),
                receive_stamp_ns=time_from_msg(message.time_quality.receive_stamp),
                receive_stamp_valid=bool(message.time_quality.receive_stamp_valid),
                clock_domain=int(message.time_quality.clock_domain),
                sync_state=int(message.time_quality.sync_state),
                status_success=bool(message.status.success),
            )
        except (TypeError, ValueError):
            self._notify_rejection(
                AssociationStatus.INVALID,
                "SensorSampleTiming 的 UUID 或时间字段损坏",
            )
            return
        with self._lock:
            decision = self._association.offer_timing(
                evidence,
                received_steady_ns=received_steady_ns,
                now_source_ns=now_source_ns,
            )
        self._dispatch(decision, now_source_ns, received_steady_ns)

    def _notify_rejection(self, status: AssociationStatus, detail: str) -> None:
        """把无法解析的 wire 数据作为普通拒绝交给诊断，不让回调崩溃。"""

        if self._on_rejection is None:
            return
        self._on_rejection(AssociationDecision(status, detail))

    def _dispatch(
        self,
        decision: AssociationDecision[PointCloud2],
        now_source_ns: int,
        now_steady_ns: int,
    ) -> None:
        if decision.accepted:
            assert decision.sample is not None
            with self._lock:
                current = self._association.validate_for_use(
                    decision.sample,
                    now_source_ns=now_source_ns,
                    now_steady_ns=now_steady_ns,
                )
                if current.accepted:
                    assert current.sample is not None
                    # 回调必须只复制或入队；锁覆盖最终校验和交付，避免 session
                    # 在二者之间轮换。耗时算法由消费方工作线程执行。
                    self._on_sample(current.sample)
                    return
            decision = current
        if (
            decision.status is not AssociationStatus.WAITING
            and self._on_rejection is not None
        ):
            self._on_rejection(decision)
