#!/usr/bin/env python3
"""以 live ROS 2 消息验证 P2 注册点云逐帧关联门。"""

from __future__ import annotations

import sys
import time
import uuid

import rclpy
from dg202604_interfaces.msg import SensorSampleTiming, TransportSessionState
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

from dg202604_runtime.core.sensor_ingress import (
    AssociatedSample,
    AssociationDecision,
    AssociationStatus,
    SensorSession,
)
from dg202604_runtime.nodes.common import (
    set_context,
    set_freshness,
    set_result,
    set_time_quality,
    time_to_msg,
    uuid_to_msg,
)
from dg202604_runtime.nodes.safety_ros import TRANSPORT_SESSION_QOS
from dg202604_runtime.nodes.sensor_ingress import (
    POINTCLOUD_STREAM_QOS,
    SENSOR_SAMPLE_TIMING_QOS,
    RegisteredPointCloudIngress,
)


class PointCloudIngressProbe(Node):
    """同进程内使用不同 ROS publisher/subscription 验证真实 wire 行为。"""

    TEST_ID = "synthetic_fixture_p2_01_pointcloud_ingress"

    def __init__(self) -> None:
        super().__init__("p2_01_pointcloud_ingress_probe")
        self.run_id = uuid.UUID(int=0x201)
        self.channel_id = uuid.UUID(int=0x202)
        self.producer_boot_id = uuid.UUID(int=0x203)
        self.sequence = 0
        self.sample_sequence = 0
        self.accepted: list[tuple[AssociatedSample[PointCloud2], list[tuple]]] = []
        self.rejections: list[AssociationDecision[PointCloud2]] = []
        self.ingress = RegisteredPointCloudIngress(
            self,
            on_sample=self._on_sample,
            on_rejection=self.rejections.append,
        )
        self.session_publisher = self.create_publisher(
            TransportSessionState,
            "transport/session_state",
            TRANSPORT_SESSION_QOS,
        )
        self.pointcloud_publisher = self.create_publisher(
            PointCloud2,
            "sensors/lidar/points",
            POINTCLOUD_STREAM_QOS,
        )
        self.timing_publisher = self.create_publisher(
            SensorSampleTiming,
            "sensors/sample_timing",
            SENSOR_SAMPLE_TIMING_QOS,
        )

    @property
    def session(self) -> SensorSession:
        return SensorSession(self.run_id, self.channel_id)

    def _on_sample(self, sample: AssociatedSample[PointCloud2]) -> None:
        points = list(
            point_cloud2.read_points(
                sample.payload,
                field_names=("x", "y", "z"),
                skip_nans=True,
            )
        )
        self.accepted.append((sample, points))

    def spin_until(self, predicate, timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.01)
            if predicate():
                return True
        return False

    def spin_for(self, duration_s: float) -> None:
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.01)

    def publish_session(self) -> bool:
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            self.sequence += 1
            now_ns = self.get_clock().now().nanoseconds
            message = TransportSessionState()
            set_context(
                message.context,
                run_id=self.run_id,
                producer_boot_id=uuid.UUID(int=0x204),
                channel_session_id=self.channel_id,
                sequence=self.sequence,
                source="synthetic_fixture",
            )
            message.context.has_test_id = True
            message.context.test_id = self.TEST_ID
            message.state = TransportSessionState.READY
            set_freshness(
                message.freshness,
                stamp_ns=now_ns,
                max_age_ms=100,
                valid_for_ms=300,
                sim_time=False,
            )
            message.time_quality = message.freshness.time_quality
            set_result(
                message.status,
                success=True,
                domain="COMMON",
                code=0,
                detail="synthetic fixture transport session",
            )
            self.session_publisher.publish(message)
            rclpy.spin_once(self, timeout_sec=0.01)
            steady_ns = self.ingress.steady_now_ns
            if (
                self.ingress.association.active_session == self.session
                and self.ingress.association.session_is_current(steady_ns)
            ):
                return True
        return False

    def publish_cloud(self, stamp_ns: int, *, frame_id: str = "lidar_link") -> None:
        header = Header(stamp=time_to_msg(stamp_ns), frame_id=frame_id)
        # z 方向保留 1 cm 到 12 cm，证明关联门没有把三维 payload 投影成 2D。
        points = [
            (1.0, -0.2, 0.01),
            (1.1, 0.0, 0.03),
            (1.2, 0.2, 0.12),
        ]
        self.pointcloud_publisher.publish(
            point_cloud2.create_cloud_xyz32(header, points)
        )

    def publish_timing(
        self,
        stamp_ns: int,
        *,
        frame_id: str = "lidar_link",
        run_id: uuid.UUID | None = None,
        channel_id: uuid.UUID | None = None,
        schema_version: tuple[int, int, int] = (1, 0, 0),
        receive_stamp_valid: bool = True,
    ) -> None:
        self.sequence += 1
        self.sample_sequence += 1
        message = SensorSampleTiming()
        set_context(
            message.context,
            run_id=run_id or self.run_id,
            producer_boot_id=self.producer_boot_id,
            channel_session_id=channel_id or self.channel_id,
            sequence=self.sequence,
            source="synthetic_fixture",
        )
        (
            message.context.schema_version.major,
            message.context.schema_version.minor,
            message.context.schema_version.patch,
        ) = schema_version
        message.context.has_test_id = True
        message.context.test_id = self.TEST_ID
        message.correlation_mode = (
            SensorSampleTiming.CORRELATION_REGISTERED_STREAM_HEADER
        )
        message.stream_id = "lidar_pointcloud_raw"
        message.has_device_sample_id = False
        message.device_sample_id = uuid_to_msg(uuid.UUID(int=0))
        message.sample_sequence = self.sample_sequence
        message.source_stamp = time_to_msg(stamp_ns)
        message.source_frame_id = frame_id
        set_time_quality(message.time_quality, sim_time=False, stamp_ns=stamp_ns)
        # receive_stamp 是适配器收到 sidecar 的独立时间证据，不能复用采集 stamp。
        message.time_quality.receive_stamp = time_to_msg(fresh_stamp(self))
        message.time_quality.receive_stamp_valid = receive_stamp_valid
        set_result(
            message.status,
            success=True,
            domain="COMMON",
            code=0,
            detail="synthetic fixture pointcloud timing",
        )
        self.timing_publisher.publish(message)


def fresh_stamp(node: Node) -> int:
    return max(1, node.get_clock().now().nanoseconds)


def main() -> int:
    rclpy.init()
    node = PointCloudIngressProbe()
    try:
        node.spin_for(0.25)
        if not node.publish_session():
            print("p2_01_pointcloud_ingress_probe=FAIL session_discovery")
            return 10

        stamp = fresh_stamp(node)
        node.publish_timing(stamp)
        node.spin_for(0.01)
        node.publish_cloud(stamp)
        if not node.spin_until(lambda: len(node.accepted) == 1, 1.0):
            print("p2_01_pointcloud_ingress_probe=FAIL exact_pair")
            return 11
        points = node.accepted[0][1]
        z_values = [float(point[2]) for point in points]
        if len(points) != 3 or min(z_values) >= 0.02 or max(z_values) <= 0.10:
            print("p2_01_pointcloud_ingress_probe=FAIL 3d_payload_not_preserved")
            return 12

        # header frame 不相等时两条消息可以各自等待，但绝不能错误配成一帧。
        if not node.publish_session():
            return 13
        accepted_before = len(node.accepted)
        stamp = fresh_stamp(node)
        node.publish_cloud(stamp, frame_id="lidar_link")
        node.spin_for(0.01)
        node.publish_timing(stamp, frame_id="other_lidar")
        node.spin_for(0.10)
        if len(node.accepted) != accepted_before:
            print("p2_01_pointcloud_ingress_probe=FAIL mismatched_frame_paired")
            return 14

        # 未支持的 sidecar schema 和缺失 receive stamp 都必须在 ROS 适配层闭锁。
        if not node.publish_session():
            return 15
        invalid_before = sum(
            item.status is AssociationStatus.INVALID for item in node.rejections
        )
        stamp = fresh_stamp(node)
        node.publish_cloud(stamp)
        node.spin_for(0.01)
        node.publish_timing(stamp, schema_version=(2, 0, 0))
        node.spin_for(0.03)
        stamp = fresh_stamp(node)
        node.publish_cloud(stamp)
        node.spin_for(0.01)
        node.publish_timing(stamp, receive_stamp_valid=False)
        node.spin_for(0.03)
        invalid_after = sum(
            item.status is AssociationStatus.INVALID for item in node.rejections
        )
        if len(node.accepted) != accepted_before or invalid_after < invalid_before + 2:
            print("p2_01_pointcloud_ingress_probe=FAIL timing_contract_not_rejected")
            return 16

        # 同一四元组重复出现会使整帧歧义，不能选择其中一份继续处理。
        if not node.publish_session():
            return 17
        stamp = fresh_stamp(node)
        node.publish_cloud(stamp)
        node.spin_for(0.01)
        node.publish_cloud(stamp)
        node.spin_for(0.02)
        node.publish_timing(stamp)
        node.spin_for(0.05)
        if len(node.accepted) != accepted_before or not any(
            item.status is AssociationStatus.DUPLICATE for item in node.rejections
        ):
            print("p2_01_pointcloud_ingress_probe=FAIL duplicate_not_rejected")
            return 18

        # session 轮换必须清空旧 payload；旧 sidecar 不能与新世代配对。
        if not node.publish_session():
            return 19
        old_run = node.run_id
        old_channel = node.channel_id
        old_stamp = fresh_stamp(node)
        node.publish_cloud(old_stamp)
        node.spin_for(0.01)
        node.run_id = uuid.UUID(int=0x211)
        node.channel_id = uuid.UUID(int=0x212)
        if not node.publish_session():
            print("p2_01_pointcloud_ingress_probe=FAIL session_rotation")
            return 20
        node.publish_timing(
            old_stamp,
            run_id=old_run,
            channel_id=old_channel,
        )
        node.spin_for(0.03)
        if len(node.accepted) != accepted_before or not any(
            item.status is AssociationStatus.SESSION_MISMATCH
            for item in node.rejections
        ):
            print("p2_01_pointcloud_ingress_probe=FAIL old_session_reused")
            return 21

        new_stamp = fresh_stamp(node)
        node.publish_cloud(new_stamp)
        node.spin_for(0.01)
        node.publish_timing(new_stamp)
        if not node.spin_until(
            lambda: len(node.accepted) == accepted_before + 1,
            1.0,
        ):
            print("p2_01_pointcloud_ingress_probe=FAIL new_session_pair")
            return 22

        print("p2_01_pointcloud_ingress_probe=PASS")
        print("valid_pointcloud_and_sidecar_paired=True")
        print("full_3d_payload_preserved=True")
        print("mismatched_frame_not_paired=True")
        print("unsupported_schema_rejected=True")
        print("invalid_receive_stamp_rejected=True")
        print("duplicate_key_rejected=True")
        print("old_session_not_reused=True")
        print("new_session_pair_accepted=True")
        print("evidence_scope=synthetic_fixture_sil_only")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
