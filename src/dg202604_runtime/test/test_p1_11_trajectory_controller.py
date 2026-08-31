from __future__ import annotations

import threading
import unittest
import uuid
from unittest.mock import patch

from dg202604_interfaces.msg import (
    LocalizationState,
    MapState,
    ObstacleTrackArray,
    SafetyPermit,
    VehicleCapabilities,
    VehicleState,
)
from dg202604_runtime.core.ackermann_navigation import (
    AckermannLimits,
    AckermannPlanStatus,
    AckermannTrajectory,
    AckermannTrajectoryPlanner,
    AckermannTrajectoryPoint,
    PlanarPose,
)
from dg202604_runtime.core.backend import (
    SessionEpoch,
    VehicleCommandValues,
    VEHICLE_MODE_SPEED,
    VEHICLE_MODE_STOP,
)
from dg202604_runtime.core.identity_clock import MonotonicMessageGuard
from dg202604_runtime.core.navigation_adapter import NavigationFeedback
from dg202604_runtime.core.task_executor import TaskMapIdentity
from dg202604_runtime.core.trajectory_controller import (
    AckermannTrajectoryController,
    TrajectoryControllerState,
    VehicleFeedback,
)
from dg202604_runtime.core.trajectory_guard import (
    TrajectoryGuardResult,
    TrajectoryGuardStatus,
)
from dg202604_runtime.nodes.common import (
    set_context,
    set_freshness,
    set_result,
    set_time_quality,
    time_to_msg,
    uuid_to_msg,
)
from dg202604_runtime.nodes.trajectory_controller import (
    TrajectoryControllerNode,
    _defer_future_allow_permit,
    _defer_future_healthy_vehicle_state,
)
from geometry_msgs.msg import Point32


class FakeClock:
    """用于控制器 execute 测试的确定性单调时钟。"""

    def __init__(self) -> None:
        self.value = 0.0

    def now(self) -> float:
        return self.value

    def sleep(self, duration_s: float) -> None:
        self.value += duration_s


class TrajectoryCacheHarness:
    """以最小对象承载节点缓存逻辑，不启动 ROS executor。

    这里刻意复用 ``TrajectoryControllerNode`` 的缓存和运行输入方法，确保
    单测观察的是正式节点代码，而不是测试中复制的一套近似实现。时钟由测试
    显式推进，因此可以覆盖 Gazebo paused/lockstep 的跨 topic 到达顺序。
    """

    def __init__(self, epoch: SessionEpoch) -> None:
        self._lock = threading.RLock()
        self._evidence: dict[str, tuple[object, int]] = {}
        self._future_allow_permit: tuple[SafetyPermit, int] | None = None
        self._future_healthy_vehicle_state: tuple[VehicleState, int] | None = None
        self._candidate_keepalive = None
        self._active = True
        self._active_keys: set[tuple[uuid.UUID, uuid.UUID, uuid.UUID]] = set()
        self._epoch = epoch
        self._ros_now_ns = 1_000_000_000
        self._steady_now_ns = 2_000_000_000
        self._control_clock_condition = threading.Condition(self._lock)
        self._latest_control_ros_ns = self._ros_now_ns
        self._latest_control_clock_received_steady_ns = self._steady_now_ns
        self._permit_message_guard = MonotonicMessageGuard()

    @property
    def epoch(self) -> SessionEpoch:
        return self._epoch

    @property
    def ros_now_ns(self) -> int:
        return self._ros_now_ns

    @property
    def steady_now_ns(self) -> int:
        return self._steady_now_ns

    def set_ros_now_ns(self, value: int) -> None:
        self._ros_now_ns = value

    def advance_steady_ns(self, delta_ns: int) -> None:
        self._steady_now_ns += delta_ns

    def _remember(self, key: str, message: object) -> None:
        TrajectoryControllerNode._remember(self, key, message)

    def _read(self, key: str):
        return TrajectoryControllerNode._read(self, key)

    def _received_recently(self, received_ns: int, max_age_ns: int) -> bool:
        return TrajectoryControllerNode._received_recently(
            self, received_ns, max_age_ns
        )

    def _vehicle_fresh(self, vehicle: VehicleState) -> bool:
        return TrajectoryControllerNode._vehicle_fresh(self, vehicle)

    def _pose_for_map(self, map_identity: TaskMapIdentity):
        return TrajectoryControllerNode._pose_for_map(self, map_identity)

    def _clear_candidate_keepalive(self, expected) -> None:
        TrajectoryControllerNode._clear_candidate_keepalive(self, expected)

    def _arm_candidate_keepalive(self, **kwargs) -> None:
        TrajectoryControllerNode._arm_candidate_keepalive(self, **kwargs)

    def _refresh_candidate_keepalive(self, **kwargs) -> None:
        TrajectoryControllerNode._refresh_candidate_keepalive(self, **kwargs)

    @staticmethod
    def _map_matches(message, expected: TaskMapIdentity) -> bool:
        return TrajectoryControllerNode._map_matches(message, expected)


class _KeepaliveGuard:
    """测试用场景检查器，只模拟正式 guard 的结构化许可结果。"""

    def __init__(self, allowed: bool = True) -> None:
        self.allowed = allowed

    def evaluate_pose(self, _pose: PlanarPose) -> TrajectoryGuardResult:
        return TrajectoryGuardResult(
            (
                TrajectoryGuardStatus.SAFE
                if self.allowed
                else TrajectoryGuardStatus.OBSTACLE_BLOCKED
            ),
            "测试 keepalive 场景允许" if self.allowed else "测试 keepalive 场景拒绝",
        )


class FuturePermitCachePolicyTests(unittest.TestCase):
    """未来仿真时间 permit 不得削弱撤销和拒绝的即时性。"""

    def setUp(self) -> None:
        self.epoch = SessionEpoch(uuid.UUID(int=101), uuid.UUID(int=102))
        self.harness = TrajectoryCacheHarness(self.epoch)

    def _permit(
        self, *, stamp_ns: int = 1_020_000_000, sequence: int = 1
    ) -> SafetyPermit:
        permit = SafetyPermit()
        permit.decision = SafetyPermit.ALLOW
        permit.lease.revoked = False
        permit.lease.revoke_status.success = True
        set_context(
            permit.lease.context,
            run_id=self.epoch.run_id,
            producer_boot_id=uuid.UUID(int=103),
            channel_session_id=self.epoch.channel_session_id,
            sequence=sequence,
            source="trajectory_controller_test",
        )
        set_freshness(
            permit.lease.freshness,
            stamp_ns=stamp_ns,
            max_age_ms=75,
            valid_for_ms=200,
            sim_time=True,
        )
        return permit

    def test_future_allow_without_fault_can_wait_for_local_clock(self) -> None:
        self.assertTrue(_defer_future_allow_permit(self._permit(), 1_000_000_000))

    def test_future_deny_is_never_deferred(self) -> None:
        permit = self._permit()
        permit.decision = SafetyPermit.DENY
        self.assertFalse(_defer_future_allow_permit(permit, 1_000_000_000))

    def test_future_revocation_is_never_deferred(self) -> None:
        permit = self._permit()
        permit.lease.revoked = True
        self.assertFalse(_defer_future_allow_permit(permit, 1_000_000_000))

    def test_future_allow_is_hidden_until_local_clock_catches_up(self) -> None:
        permit = self._permit()
        self.harness._remember("permit", permit)

        # 在 /clock 尚未追上 source stamp 时，正式读取路径没有 permit，
        # 因而控制器继续 fail-closed，不能把暂存当作已经放行。
        self.assertIsNone(self.harness._read("permit"))
        self.harness.set_ros_now_ns(1_019_999_999)
        self.assertIsNone(self.harness._read("permit"))

        self.harness.set_ros_now_ns(1_020_000_000)
        promoted = self.harness._read("permit")
        self.assertIsNotNone(promoted)
        assert promoted is not None
        self.assertEqual(promoted[0].decision, SafetyPermit.ALLOW)
        self.assertIsNone(self.harness._future_allow_permit)

    def test_deny_or_revocation_clears_future_allow_immediately(self) -> None:
        self.harness._remember("permit", self._permit())
        self.assertIsNone(self.harness._read("permit"))

        denied = self._permit(sequence=2)
        denied.decision = SafetyPermit.DENY
        self.harness._remember("permit", denied)
        remembered = self.harness._read("permit")
        self.assertIsNotNone(remembered)
        assert remembered is not None
        self.assertEqual(remembered[0].decision, SafetyPermit.DENY)
        self.assertIsNone(self.harness._future_allow_permit)

        self.harness._remember("permit", self._permit())
        revoked = self._permit(sequence=4)
        revoked.lease.revoked = True
        self.harness._remember("permit", revoked)
        remembered = self.harness._read("permit")
        self.assertIsNotNone(remembered)
        assert remembered is not None
        self.assertTrue(remembered[0].lease.revoked)
        self.assertIsNone(self.harness._future_allow_permit)

    def test_session_rotation_clears_deferred_and_previous_permit(self) -> None:
        self.harness._remember(
            "permit", self._permit(stamp_ns=1_000_000_000, sequence=1)
        )
        self.harness._remember(
            "permit", self._permit(stamp_ns=1_020_000_000, sequence=2)
        )
        self.assertIsNotNone(self.harness._future_allow_permit)

        next_epoch = SessionEpoch(uuid.UUID(int=201), uuid.UUID(int=202))
        TrajectoryControllerNode._session_changed(self.harness, next_epoch)

        self.assertIsNone(self.harness._future_allow_permit)
        self.assertIsNone(self.harness._read("permit"))


class RuntimeInputSnapshotTests(unittest.TestCase):
    """验证正式 controller 只接受同一地图与 backend 会话的完整运行快照。"""

    def setUp(self) -> None:
        self.epoch = SessionEpoch(uuid.UUID(int=301), uuid.UUID(int=302))
        self.harness = TrajectoryCacheHarness(self.epoch)
        self.backend_instance_id = uuid.UUID(int=303)
        self.backend_session_id = uuid.UUID(int=304)
        self.map_identity = TaskMapIdentity(
            uuid.UUID(int=305), 7, "map", "sha256:test-map"
        )

    def _context(self, target, sequence: int) -> None:
        set_context(
            target,
            run_id=self.epoch.run_id,
            producer_boot_id=uuid.UUID(int=306),
            channel_session_id=self.epoch.channel_session_id,
            sequence=sequence,
            source="synthetic_fixture",
        )

    def _map_ref(self, target) -> None:
        target.map_id = uuid_to_msg(self.map_identity.map_id)
        target.revision = self.map_identity.revision
        target.frame_id = self.map_identity.frame_id
        target.artifact_hash = self.map_identity.artifact_hash

    def _capabilities(self) -> VehicleCapabilities:
        message = VehicleCapabilities()
        self._context(message.metadata.context, 1)
        message.metadata.backend_instance_id = uuid_to_msg(self.backend_instance_id)
        message.metadata.backend_session_id = uuid_to_msg(self.backend_session_id)
        message.wheelbase_m = 0.60
        message.max_front_wheel_angle_rad = 0.65
        message.max_front_wheel_angle_rate_radps = 1.0
        message.max_forward_speed_mps = 1.0
        message.min_reverse_speed_mps = -0.5
        message.max_acceleration_mps2 = 0.8
        message.max_deceleration_mps2 = 1.5
        message.footprint_points = [
            Point32(x=0.5, y=0.3, z=0.0),
            Point32(x=0.5, y=-0.3, z=0.0),
            Point32(x=-0.5, y=0.0, z=0.0),
        ]
        set_result(
            message.status,
            success=True,
            domain="COMMON",
            code=0,
            detail="test vehicle capabilities",
        )
        return message

    def _map(self) -> MapState:
        message = MapState()
        message.header.stamp = time_to_msg(self.harness.ros_now_ns)
        message.header.frame_id = self.map_identity.frame_id
        self._context(message.context, 2)
        self._map_ref(message.map)
        message.active = True
        message.usable_for_navigation = True
        message.bounds_points = [
            Point32(x=-10.0, y=-10.0, z=0.0),
            Point32(x=10.0, y=-10.0, z=0.0),
            Point32(x=10.0, y=10.0, z=0.0),
            Point32(x=-10.0, y=10.0, z=0.0),
        ]
        set_result(
            message.status,
            success=True,
            domain="COMMON",
            code=0,
            detail="test map snapshot",
        )
        return message

    def _localization(self) -> LocalizationState:
        message = LocalizationState()
        message.header.stamp = time_to_msg(self.harness.ros_now_ns)
        message.header.frame_id = self.map_identity.frame_id
        self._context(message.context, 3)
        self._map_ref(message.map)
        message.child_frame_id = "base_link"
        message.pose_valid = True
        message.pose.pose.orientation.w = 1.0
        message.state = LocalizationState.STATE_TRACKING
        message.quality = LocalizationState.QUALITY_GOOD
        set_time_quality(
            message.time_quality,
            sim_time=True,
            stamp_ns=self.harness.ros_now_ns,
        )
        set_result(
            message.status,
            success=True,
            domain="COMMON",
            code=0,
            detail="test localization snapshot",
        )
        return message

    def _obstacles(self) -> ObstacleTrackArray:
        message = ObstacleTrackArray()
        message.header.stamp = time_to_msg(self.harness.ros_now_ns)
        message.header.frame_id = self.map_identity.frame_id
        self._context(message.context, 4)
        message.validity = ObstacleTrackArray.VALID
        set_time_quality(
            message.time_quality,
            sim_time=True,
            stamp_ns=self.harness.ros_now_ns,
        )
        set_result(
            message.status,
            success=True,
            domain="COMMON",
            code=0,
            detail="test obstacle snapshot",
        )
        return message

    def _vehicle(self, *, stamp_ns: int | None = None) -> VehicleState:
        stamp_ns = self.harness.ros_now_ns if stamp_ns is None else stamp_ns
        message = VehicleState()
        message.header.stamp = time_to_msg(stamp_ns)
        message.header.frame_id = "base_link"
        self._context(message.context, 5)
        set_freshness(
            message.freshness,
            stamp_ns=stamp_ns,
            max_age_ms=50,
            valid_for_ms=100,
            sim_time=True,
        )
        message.backend_instance_id = uuid_to_msg(self.backend_instance_id)
        message.backend_session_id = uuid_to_msg(self.backend_session_id)
        message.stopped = True
        message.drive_available = True
        message.steering_available = True
        message.brake_available = True
        set_result(
            message.status,
            success=True,
            domain="COMMON",
            code=0,
            detail="test vehicle state snapshot",
        )
        return message

    def _remember_runtime_snapshots(self) -> None:
        received = self.harness.steady_now_ns
        self.harness._evidence = {
            "capabilities": (self._capabilities(), received),
            "map": (self._map(), received),
            "localization": (self._localization(), received),
            "obstacles": (self._obstacles(), received),
            "vehicle": (self._vehicle(), received),
        }

    def test_complete_matching_snapshot_forms_runtime_inputs(self) -> None:
        self._remember_runtime_snapshots()

        runtime = TrajectoryControllerNode._runtime_inputs(
            self.harness, self.map_identity
        )
        pose = TrajectoryControllerNode._pose_for_map(
            self.harness, self.map_identity
        )
        scene = TrajectoryControllerNode._scene_for_map(
            self.harness, self.map_identity
        )
        feedback = TrajectoryControllerNode._feedback_for_map(
            self.harness, self.map_identity
        )

        self.assertIsNotNone(runtime)
        self.assertIsNotNone(pose)
        self.assertIsNotNone(scene)
        self.assertIsNotNone(feedback)

    def test_map_or_backend_session_mismatch_rejects_runtime_snapshot(self) -> None:
        self._remember_runtime_snapshots()
        capabilities, received = self.harness._evidence["capabilities"]
        assert isinstance(capabilities, VehicleCapabilities)
        capabilities.metadata.backend_session_id = uuid_to_msg(uuid.UUID(int=401))
        self.harness._evidence["capabilities"] = (capabilities, received)
        self.assertIsNone(
            TrajectoryControllerNode._feedback_for_map(
                self.harness, self.map_identity
            )
        )

        map_state, received = self.harness._evidence["map"]
        assert isinstance(map_state, MapState)
        map_state.map.revision += 1
        self.harness._evidence["map"] = (map_state, received)
        self.assertIsNone(
            TrajectoryControllerNode._runtime_inputs(
                self.harness, self.map_identity
            )
        )

    def test_map_context_mismatch_rejects_runtime_inputs(self) -> None:
        self._remember_runtime_snapshots()
        map_state, received = self.harness._evidence["map"]
        assert isinstance(map_state, MapState)
        map_state.context.channel_session_id = uuid_to_msg(uuid.UUID(int=405))
        self.harness._evidence["map"] = (map_state, received)
        self.assertIsNone(
            TrajectoryControllerNode._runtime_inputs(
                self.harness, self.map_identity
            )
        )

    def test_localization_context_mismatch_rejects_pose(self) -> None:
        self._remember_runtime_snapshots()
        localization, received = self.harness._evidence["localization"]
        assert isinstance(localization, LocalizationState)
        localization.context.run_id = uuid_to_msg(uuid.UUID(int=402))
        self.harness._evidence["localization"] = (localization, received)
        self.assertIsNone(
            TrajectoryControllerNode._pose_for_map(
                self.harness, self.map_identity
            )
        )

    def test_obstacle_context_mismatch_rejects_scene(self) -> None:
        self._remember_runtime_snapshots()
        obstacles, received = self.harness._evidence["obstacles"]
        assert isinstance(obstacles, ObstacleTrackArray)
        obstacles.context.channel_session_id = uuid_to_msg(uuid.UUID(int=403))
        self.harness._evidence["obstacles"] = (obstacles, received)
        self.assertIsNone(
            TrajectoryControllerNode._scene_for_map(
                self.harness, self.map_identity
            )
        )

    def test_vehicle_context_mismatch_rejects_feedback(self) -> None:
        self._remember_runtime_snapshots()
        vehicle, received = self.harness._evidence["vehicle"]
        assert isinstance(vehicle, VehicleState)
        vehicle.context.run_id = uuid_to_msg(uuid.UUID(int=404))
        self.harness._evidence["vehicle"] = (vehicle, received)
        self.assertIsNone(
            TrajectoryControllerNode._feedback_for_map(
                self.harness, self.map_identity
            )
        )

    def test_future_healthy_vehicle_keeps_current_feedback_until_clock_catches_up(self) -> None:
        current = self._vehicle(stamp_ns=1_000_000_000)
        self.harness._remember("vehicle", current)
        future = self._vehicle(stamp_ns=1_020_000_000)
        self.assertTrue(
            _defer_future_healthy_vehicle_state(
                future, self.harness.ros_now_ns
            )
        )
        self.harness._remember("vehicle", future)

        # 健康 future 状态不能让控制器瞬时丢失上一帧反馈。
        before_clock = self.harness._read("vehicle")
        self.assertIsNotNone(before_clock)
        assert before_clock is not None
        self.assertEqual(
            before_clock[0].freshness.generated_stamp.nanosec,
            current.freshness.generated_stamp.nanosec,
        )
        self.assertIsNotNone(self.harness._future_healthy_vehicle_state)

        self.harness.set_ros_now_ns(1_020_000_000)
        after_clock = self.harness._read("vehicle")
        self.assertIsNotNone(after_clock)
        assert after_clock is not None
        self.assertEqual(
            after_clock[0].freshness.generated_stamp.nanosec,
            future.freshness.generated_stamp.nanosec,
        )
        self.assertIsNone(self.harness._future_healthy_vehicle_state)

    def test_future_unhealthy_vehicle_state_is_never_deferred(self) -> None:
        self.harness._remember(
            "vehicle", self._vehicle(stamp_ns=1_000_000_000)
        )
        unhealthy = self._vehicle(stamp_ns=1_020_000_000)
        set_result(
            unhealthy.status,
            success=False,
            domain="BACKEND",
            code=2,
            detail="test future fault",
        )
        self.assertFalse(
            _defer_future_healthy_vehicle_state(
                unhealthy, self.harness.ros_now_ns
            )
        )
        self.harness._remember("vehicle", unhealthy)

        remembered = self.harness._read("vehicle")
        self.assertIsNotNone(remembered)
        assert remembered is not None
        self.assertFalse(remembered[0].status.success)
        self.assertIsNone(self.harness._future_healthy_vehicle_state)


class CandidateKeepaliveTests(unittest.TestCase):
    """验证续发器只在当前完整安全条件下发布新的 candidate。"""

    def setUp(self) -> None:
        self.epoch = SessionEpoch(uuid.UUID(int=501), uuid.UUID(int=502))
        self.harness = TrajectoryCacheHarness(self.epoch)
        self.key = (
            uuid.UUID(int=503),
            uuid.UUID(int=504),
            uuid.UUID(int=505),
        )
        self.harness._active_keys.add(self.key)
        self.map_identity = TaskMapIdentity(
            uuid.UUID(int=506), 1, "map", "sha256:keepalive"
        )
        self.command = VehicleCommandValues(
            valid_fields=0,
            longitudinal_mode=VEHICLE_MODE_SPEED,
            target_speed_mps=0.2,
            target_acceleration_mps2=0.0,
            acceleration_limit_mps2=0.0,
            deceleration_limit_mps2=0.0,
            front_wheel_angle_rad=0.0,
            front_wheel_angle_rate_limit_radps=0.0,
            gear=0,
            stop_mode=0,
        )

    def _arm(self, guard: _KeepaliveGuard) -> None:
        TrajectoryControllerNode._arm_candidate_keepalive(
            self.harness,
            key=self.key,
            epoch=self.epoch,
            map_identity=self.map_identity,
            guard=guard,
            command=self.command,
            last_candidate_ros_ns=self.harness.ros_now_ns,
        )

    def test_keepalive_republishes_new_candidate_only_while_all_checks_current(self) -> None:
        published: list[tuple[tuple[uuid.UUID, uuid.UUID, uuid.UUID], VehicleCommandValues]] = []
        self.harness._execution_is_current = lambda mission_id, epoch: (
            mission_id == self.key[0] and epoch == self.epoch
        )
        self.harness._permit_is_current = lambda epoch: epoch == self.epoch
        self.harness._feedback_for_map = lambda identity: (
            VehicleFeedback(PlanarPose(0.1, 0.0, 0.0), 0.2)
            if identity == self.map_identity
            else None
        )
        def publish(key, command, *, source_stamp_ns=None) -> int:
            published.append((key, command))
            return (
                self.harness.ros_now_ns
                if source_stamp_ns is None
                else source_stamp_ns
            )

        self.harness._publish_candidate = publish
        self._arm(_KeepaliveGuard())
        # 墙钟推进不能让 sim-time candidate 提前续发；它的 origin age 尚未增长。
        self.harness.advance_steady_ns(26_000_000)
        TrajectoryControllerNode._refresh_candidate_keepalive(self.harness)
        self.assertEqual(published, [])
        self.harness.set_ros_now_ns(self.harness.ros_now_ns + 26_000_000)

        TrajectoryControllerNode._refresh_candidate_keepalive(self.harness)

        self.assertEqual(published, [(self.key, self.command)])
        self.assertIsNotNone(self.harness._candidate_keepalive)

    def test_keepalive_timer_uses_steady_grace_without_renewing_paused_clock(self) -> None:
        """fallback 只补齐漏掉的 source tick，不在 pause 或正常发布后重复续命。"""

        published: list[int] = []
        self.harness._execution_is_current = lambda _mission_id, _epoch: True
        self.harness._permit_is_current = lambda _epoch: True
        self.harness._feedback_for_map = lambda _identity: VehicleFeedback(
            PlanarPose(0.1, 0.0, 0.0), 0.2
        )

        def publish(_key, _command, *, source_stamp_ns=None) -> int:
            assert source_stamp_ns is not None
            published.append(source_stamp_ns)
            return source_stamp_ns

        self.harness._publish_candidate = publish
        self._arm(_KeepaliveGuard())

        # steady time 单独推进时 source stamp 没变，不能续发。
        self.harness.advance_steady_ns(10_000_000)
        TrajectoryControllerNode._on_candidate_keepalive_timer(self.harness)
        self.assertEqual(published, [])

        # 新 /clock 到达后先等待 5 ms，给正常控制线程优先发布。
        next_stamp = self.harness.ros_now_ns + 20_000_000
        self.harness._latest_control_ros_ns = next_stamp
        self.harness._latest_control_clock_received_steady_ns = (
            self.harness.steady_now_ns
        )
        self.harness.advance_steady_ns(4_000_000)
        TrajectoryControllerNode._on_candidate_keepalive_timer(self.harness)
        self.assertEqual(published, [])
        self.harness.advance_steady_ns(1_000_000)
        TrajectoryControllerNode._on_candidate_keepalive_timer(self.harness)
        self.assertEqual(published, [next_stamp])

        # 同一 source stamp 已有 candidate 后，后续 timer 不得重复发送。
        self.harness.advance_steady_ns(20_000_000)
        TrajectoryControllerNode._on_candidate_keepalive_timer(self.harness)
        self.assertEqual(published, [next_stamp])

    def test_keepalive_clears_before_publish_when_permit_is_no_longer_current(self) -> None:
        published: list[VehicleCommandValues] = []
        self.harness._execution_is_current = lambda _mission_id, _epoch: True
        self.harness._permit_is_current = lambda _epoch: False
        self.harness._feedback_for_map = lambda _identity: VehicleFeedback(
            PlanarPose(0.1, 0.0, 0.0), 0.2
        )
        def publish(_key, command, *, source_stamp_ns=None) -> int:
            published.append(command)
            return (
                self.harness.ros_now_ns
                if source_stamp_ns is None
                else source_stamp_ns
            )

        self.harness._publish_candidate = publish
        self._arm(_KeepaliveGuard())
        self.harness.set_ros_now_ns(self.harness.ros_now_ns + 26_000_000)

        TrajectoryControllerNode._refresh_candidate_keepalive(self.harness)

        self.assertEqual(published, [])
        self.assertIsNone(self.harness._candidate_keepalive)

    def test_stop_atomically_replaces_the_previous_speed_keepalive(self) -> None:
        """STOP 发出后 /clock 续发只能看到 STOP，不能把旧速度重新插入命令链。"""

        published: list[VehicleCommandValues] = []
        def publish(_key, command, *, source_stamp_ns=None) -> int:
            published.append(command)
            return (
                self.harness.ros_now_ns
                if source_stamp_ns is None
                else source_stamp_ns
            )

        self.harness._publish_candidate = publish
        guard = _KeepaliveGuard()
        TrajectoryControllerNode._publish_and_arm_candidate(
            self.harness,
            key=self.key,
            epoch=self.epoch,
            map_identity=self.map_identity,
            guard=guard,
            command=self.command,
        )
        stop_command = VehicleCommandValues(
            valid_fields=0,
            longitudinal_mode=VEHICLE_MODE_STOP,
            target_speed_mps=0.0,
            target_acceleration_mps2=0.0,
            acceleration_limit_mps2=0.0,
            deceleration_limit_mps2=0.0,
            front_wheel_angle_rad=0.0,
            front_wheel_angle_rate_limit_radps=0.0,
            gear=0,
            stop_mode=0,
        )
        TrajectoryControllerNode._publish_and_arm_candidate(
            self.harness,
            key=self.key,
            epoch=self.epoch,
            map_identity=self.map_identity,
            guard=guard,
            command=stop_command,
        )

        self.assertEqual(published, [self.command, stop_command])
        assert self.harness._candidate_keepalive is not None
        self.assertEqual(
            self.harness._candidate_keepalive.command.longitudinal_mode,
            VEHICLE_MODE_STOP,
        )

    def test_control_tick_waits_for_source_time_not_wall_time(self) -> None:
        """lockstep 未推进到 20 ms 时，执行线程不得制造额外控制 tick。"""

        completed = threading.Event()

        def wait_for_period() -> None:
            TrajectoryControllerNode._sleep_for_control_period(self.harness, 0.02)
            completed.set()

        with patch(
            "dg202604_runtime.nodes.trajectory_controller.rclpy.ok",
            return_value=True,
        ):
            worker = threading.Thread(target=wait_for_period)
            worker.start()
            self.assertFalse(completed.wait(timeout=0.02))
            with self.harness._control_clock_condition:
                self.harness._latest_control_ros_ns += 19_000_000
                self.harness._control_clock_condition.notify_all()
            self.assertFalse(completed.wait(timeout=0.02))
            with self.harness._control_clock_condition:
                self.harness._latest_control_ros_ns += 1_000_000
                self.harness._control_clock_condition.notify_all()
            self.assertTrue(completed.wait(timeout=0.2))
            worker.join(timeout=0.2)
            self.assertFalse(worker.is_alive())

    def test_control_tick_uses_node_sim_clock_before_clock_subscription_arrives(self) -> None:
        """启动乱序时不得把尚未到达的 /clock 回调误判为时钟倒退。"""

        self.harness._latest_control_ros_ns = 0
        completed = threading.Event()

        def wait_for_period() -> None:
            TrajectoryControllerNode._sleep_for_control_period(self.harness, 0.02)
            completed.set()

        with patch(
            "dg202604_runtime.nodes.trajectory_controller.rclpy.ok",
            return_value=True,
        ):
            worker = threading.Thread(target=wait_for_period)
            worker.start()
            self.assertFalse(completed.wait(timeout=0.02))
            self.harness.set_ros_now_ns(self.harness.ros_now_ns + 19_000_000)
            with self.harness._control_clock_condition:
                self.harness._control_clock_condition.notify_all()
            self.assertFalse(completed.wait(timeout=0.02))
            self.harness.set_ros_now_ns(self.harness.ros_now_ns + 1_000_000)
            with self.harness._control_clock_condition:
                self.harness._control_clock_condition.notify_all()
            self.assertTrue(completed.wait(timeout=0.2))
            worker.join(timeout=0.2)
            self.assertFalse(worker.is_alive())

    def test_clock_paused_cancel_wakes_control_wait_without_advancing_source_time(self) -> None:
        """取消不必等下一帧 /clock，返回后仍由控制循环统一发送 STOP。"""

        canceled = threading.Event()
        completed = threading.Event()

        def wait_for_period() -> None:
            TrajectoryControllerNode._sleep_for_control_period(
                self.harness,
                0.02,
                lambda: "CANCEL" if canceled.is_set() else None,
            )
            completed.set()

        with patch(
            "dg202604_runtime.nodes.trajectory_controller.rclpy.ok",
            return_value=True,
        ):
            worker = threading.Thread(target=wait_for_period)
            worker.start()
            self.assertFalse(completed.wait(timeout=0.02))
            canceled.set()
            TrajectoryControllerNode._cancel_callback(self.harness, object())
            self.assertTrue(completed.wait(timeout=0.2))
            worker.join(timeout=0.2)
            self.assertFalse(worker.is_alive())
            self.assertEqual(self.harness._latest_control_ros_ns, self.harness.ros_now_ns)

    def test_clock_paused_permit_deny_wakes_control_wait_without_advancing_source_time(self) -> None:
        """DENY 到达时必须中断等待，不能依赖 Gazebo 恢复时钟才收口。"""

        def permit(*, sequence: int, decision: int) -> SafetyPermit:
            message = SafetyPermit()
            message.decision = decision
            message.lease.revoked = False
            message.lease.revoke_status.success = True
            set_context(
                message.lease.context,
                run_id=self.epoch.run_id,
                producer_boot_id=uuid.UUID(int=507),
                channel_session_id=self.epoch.channel_session_id,
                sequence=sequence,
                source="trajectory_controller_test",
            )
            set_freshness(
                message.lease.freshness,
                stamp_ns=self.harness.ros_now_ns,
                max_age_ms=75,
                valid_for_ms=200,
                sim_time=True,
            )
            return message

        self.harness._remember(
            "permit",
            permit(sequence=1, decision=SafetyPermit.ALLOW),
        )
        completed = threading.Event()

        def wait_for_period() -> None:
            TrajectoryControllerNode._sleep_for_control_period(
                self.harness,
                0.02,
                lambda: (
                    None
                    if TrajectoryControllerNode._permit_is_current(
                        self.harness, self.epoch
                    )
                    else "SAFETY"
                ),
            )
            completed.set()

        with patch(
            "dg202604_runtime.nodes.trajectory_controller.rclpy.ok",
            return_value=True,
        ):
            worker = threading.Thread(target=wait_for_period)
            worker.start()
            self.assertFalse(completed.wait(timeout=0.02))
            self.harness._remember(
                "permit",
                permit(sequence=2, decision=SafetyPermit.DENY),
            )
            self.assertTrue(completed.wait(timeout=0.2))
            worker.join(timeout=0.2)
            self.assertFalse(worker.is_alive())
            self.assertEqual(self.harness._latest_control_ros_ns, self.harness.ros_now_ns)


class TrajectoryControllerTests(unittest.TestCase):
    """验证轨迹候选出口、停止锁存和末端到达确认。"""

    def setUp(self) -> None:
        planner = AckermannTrajectoryPlanner(AckermannLimits())
        result = planner.plan(
            PlanarPose(0.0, 0.0, 0.0),
            PlanarPose(1.0, 0.0, 0.0),
            position_tolerance_m=0.05,
            yaw_tolerance_rad=0.1,
        )
        self.assertEqual(result.status, AckermannPlanStatus.SUCCESS)
        assert result.trajectory is not None
        self.trajectory = result.trajectory
        self.start_pose = self.trajectory.points[0].pose
        self.goal_pose = self.trajectory.points[-1].pose

    @staticmethod
    def _safe_pose(_pose: PlanarPose) -> TrajectoryGuardResult:
        return TrajectoryGuardResult(
            TrajectoryGuardStatus.SAFE,
            "测试场景允许当前车辆位姿",
        )

    def _controller(self, **kwargs) -> AckermannTrajectoryController:
        options = {
            "pose_safety_check": self._safe_pose,
            "tracking_error_limit_m": 0.05,
        }
        options.update(kwargs)
        return AckermannTrajectoryController(**options)

    @staticmethod
    def _manual_trajectory(
        points: tuple[AckermannTrajectoryPoint, ...],
        *,
        duration_s: float = 5.0,
    ) -> AckermannTrajectory:
        path_length_m = sum(
            ((current.pose.x_m - previous.pose.x_m) ** 2
             + (current.pose.y_m - previous.pose.y_m) ** 2) ** 0.5
            for previous, current in zip(points, points[1:])
        )
        return AckermannTrajectory(
            points=points,
            path_length_m=path_length_m,
            duration_s=duration_s,
            max_abs_curvature_1pm=max(
                abs(point.curvature_1pm) for point in points
            ),
            position_tolerance_m=0.05,
            yaw_tolerance_rad=0.1,
        )

    def test_tracking_emits_vehicle_candidate_payload_only(self) -> None:
        commands = []
        controller = self._controller(command_sink=commands.append)
        first = controller.start(self.trajectory, now_s=10.0)
        self.assertEqual(first.state, TrajectoryControllerState.TRACKING)
        self.assertIsNotNone(first.command)
        assert first.command is not None
        self.assertEqual(first.command.longitudinal_mode, VEHICLE_MODE_SPEED)
        self.assertEqual(len(commands), 1)

        tick = controller.tick(
            now_s=10.1,
            feedback=VehicleFeedback(self.start_pose, 0.0),
        )
        self.assertEqual(tick.state, TrajectoryControllerState.TRACKING)
        self.assertEqual(len(commands), 2)
        # ROS metadata and candidate publication belong to the injected sink;
        # the pure controller never has an authorized-command object.
        self.assertTrue(hasattr(commands[-1], "target_speed_mps"))

    def test_stop_request_latches_failure_and_requires_reset(self) -> None:
        commands = []
        controller = self._controller(command_sink=commands.append)
        controller.start(self.trajectory, now_s=0.0)
        stopped = controller.tick(
            now_s=0.02,
            feedback=VehicleFeedback(self.start_pose, 0.0),
            stop_reason="SAFETY",
        )
        self.assertEqual(stopped.state, TrajectoryControllerState.FAILED)
        self.assertIsNotNone(stopped.command)
        assert stopped.command is not None
        self.assertEqual(stopped.command.longitudinal_mode, VEHICLE_MODE_STOP)
        self.assertEqual(controller.last_command, stopped.command)
        with self.assertRaises(RuntimeError):
            controller.start(self.trajectory, now_s=1.0)
        # 失败控制器不能自恢复；测试/上层必须显式 reset 后才能重新启动。
        controller.reset()
        self.assertEqual(controller.state, TrajectoryControllerState.IDLE)

    def test_nominal_time_expiry_keeps_tracking_until_actual_goal(self) -> None:
        controller = self._controller(
            command_sink=lambda _command: None,
            final_stop_timeout_s=1.0,
        )
        controller.start(self.trajectory, now_s=0.0)
        delayed = controller.tick(
            now_s=self.trajectory.duration_s + 0.01,
            feedback=VehicleFeedback(PlanarPose(0.75, 0.0, 0.0), 0.0),
        )
        self.assertEqual(delayed.state, TrajectoryControllerState.TRACKING)
        self.assertLess(delayed.progress, 1.0)
        self.assertIsNotNone(delayed.command)
        assert delayed.command is not None
        self.assertEqual(delayed.command.longitudinal_mode, VEHICLE_MODE_SPEED)
        self.assertGreater(delayed.command.target_speed_mps, 0.0)
        self.assertIn("名义轨迹时间已到", delayed.detail)

        not_stopped = controller.tick(
            now_s=self.trajectory.duration_s + 0.1,
            feedback=VehicleFeedback(self.goal_pose, 0.2),
        )
        self.assertEqual(not_stopped.state, TrajectoryControllerState.FINAL_STOPPING)
        complete = controller.tick(
            now_s=self.trajectory.duration_s + 0.2,
            feedback=VehicleFeedback(self.goal_pose, 0.0),
        )
        self.assertEqual(complete.state, TrajectoryControllerState.COMPLETED)
        self.assertEqual(complete.position_error_m, 0.0)

    def test_final_stop_timeout_is_failure(self) -> None:
        controller = self._controller(
            command_sink=lambda _command: None,
            final_stop_timeout_s=0.1,
        )
        controller.start(self.trajectory, now_s=0.0)
        controller.tick(
            now_s=self.trajectory.duration_s + 0.01,
            feedback=VehicleFeedback(PlanarPose(0.75, 0.0, 0.0), 0.0),
        )
        failed = controller.tick(
            now_s=self.trajectory.duration_s + 0.2,
            feedback=VehicleFeedback(PlanarPose(0.75, 0.0, 0.0), 0.0),
        )
        self.assertEqual(failed.state, TrajectoryControllerState.FAILED)
        self.assertIn("超时", failed.detail)
        self.assertIsNotNone(failed.command)
        assert failed.command is not None
        self.assertEqual(failed.command.longitudinal_mode, VEHICLE_MODE_STOP)

    def test_overshoot_fails_closed_without_reverse_reactivation(self) -> None:
        controller = self._controller(command_sink=lambda _command: None)
        controller.start(self.trajectory, now_s=0.0)
        failed = controller.tick(
            now_s=0.1,
            feedback=VehicleFeedback(PlanarPose(1.20, 0.0, 0.0), 0.1),
        )
        self.assertEqual(failed.state, TrajectoryControllerState.FAILED)
        self.assertIn("越过目标", failed.detail)
        self.assertIsNotNone(failed.command)
        assert failed.command is not None
        self.assertEqual(failed.command.longitudinal_mode, VEHICLE_MODE_STOP)

    def test_tracking_envelope_is_bound_to_guard_clearance(self) -> None:
        inside_controller = self._controller(command_sink=lambda _command: None)
        self.assertAlmostEqual(inside_controller.tracking_error_limit_m, 0.05)
        inside_controller.start(self.trajectory, now_s=0.0)
        inside = inside_controller.tick(
            now_s=0.1,
            feedback=VehicleFeedback(PlanarPose(0.5, 0.049, 0.0), 0.1),
        )
        self.assertEqual(inside.state, TrajectoryControllerState.TRACKING)

        outside_controller = self._controller(command_sink=lambda _command: None)
        outside_controller.start(self.trajectory, now_s=0.0)
        failed = outside_controller.tick(
            now_s=0.1,
            feedback=VehicleFeedback(PlanarPose(0.5, 0.051, 0.0), 0.1),
        )
        self.assertEqual(failed.state, TrajectoryControllerState.FAILED)
        self.assertIn("跟踪包络", failed.detail)
        self.assertIsNotNone(failed.command)
        assert failed.command is not None
        self.assertEqual(failed.command.longitudinal_mode, VEHICLE_MODE_STOP)

    def test_actual_progress_and_reference_index_are_monotonic(self) -> None:
        controller = self._controller(command_sink=lambda _command: None)
        controller.start(self.trajectory, now_s=0.0)
        advanced = controller.tick(
            now_s=0.1,
            feedback=VehicleFeedback(PlanarPose(0.6, 0.0, 0.0), 0.2),
        )
        regressed_feedback = controller.tick(
            now_s=0.2,
            feedback=VehicleFeedback(PlanarPose(0.2, 0.0, 0.0), 0.2),
        )
        self.assertGreater(advanced.progress, 0.0)
        self.assertGreaterEqual(regressed_feedback.progress, advanced.progress)
        assert advanced.point_index is not None
        assert regressed_feedback.point_index is not None
        self.assertGreaterEqual(regressed_feedback.point_index, advanced.point_index)

    def test_lookahead_reference_increases_with_vehicle_speed(self) -> None:
        low_speed = self._controller(command_sink=lambda _command: None)
        high_speed = self._controller(command_sink=lambda _command: None)
        low_speed.start(self.trajectory, now_s=0.0)
        high_speed.start(self.trajectory, now_s=0.0)
        low_tick = low_speed.tick(
            now_s=0.1,
            feedback=VehicleFeedback(PlanarPose(0.2, 0.0, 0.0), 0.0),
        )
        high_tick = high_speed.tick(
            now_s=0.1,
            feedback=VehicleFeedback(PlanarPose(0.2, 0.0, 0.0), 1.0),
        )
        assert low_tick.point_index is not None
        assert high_tick.point_index is not None
        self.assertGreater(high_tick.point_index, low_tick.point_index)

    def test_remaining_distance_caps_braking_speed(self) -> None:
        trajectory = self._manual_trajectory(
            (
                AckermannTrajectoryPoint(
                    0.0, PlanarPose(0.0, 0.0, 0.0), 1.0, 0.0, 0.0
                ),
                AckermannTrajectoryPoint(
                    5.0, PlanarPose(1.0, 0.0, 0.0), 1.0, 0.0, 0.0
                ),
            )
        )
        controller = self._controller(
            command_sink=lambda _command: None,
            control_period_s=1.0,
        )
        controller.start(trajectory, now_s=0.0)
        tick = controller.tick(
            now_s=1.0,
            feedback=VehicleFeedback(PlanarPose(0.9, 0.0, 0.0), 0.2),
        )
        assert tick.command is not None
        braking_limit = (
            2.0 * AckermannLimits().max_deceleration_mps2 * (0.1 - 0.05)
        ) ** 0.5
        self.assertLessEqual(tick.command.target_speed_mps, braking_limit + 1e-9)
        self.assertGreater(tick.command.target_speed_mps, 0.0)

    def test_acceleration_and_deceleration_rate_limits(self) -> None:
        limits = AckermannLimits(
            max_acceleration_mps2=0.5,
            max_deceleration_mps2=0.75,
        )
        accelerating = self._manual_trajectory(
            (
                AckermannTrajectoryPoint(
                    0.0, PlanarPose(0.0, 0.0, 0.0), 0.0, 0.0, 0.0
                ),
                AckermannTrajectoryPoint(
                    0.1, PlanarPose(0.01, 0.0, 0.0), 1.0, 0.0, 0.0
                ),
                AckermannTrajectoryPoint(
                    5.0, PlanarPose(2.0, 0.0, 0.0), 1.0, 0.0, 0.0
                ),
            )
        )
        accel_controller = self._controller(
            limits=limits,
            command_sink=lambda _command: None,
            control_period_s=0.1,
        )
        accel_controller.start(accelerating, now_s=0.0)
        accelerated = accel_controller.tick(
            now_s=0.1,
            feedback=VehicleFeedback(PlanarPose(0.0, 0.0, 0.0), 0.0),
        )
        assert accelerated.command is not None
        self.assertAlmostEqual(accelerated.command.target_speed_mps, 0.05, places=6)

        decelerating = self._manual_trajectory(
            (
                AckermannTrajectoryPoint(
                    0.0, PlanarPose(0.0, 0.0, 0.0), 1.0, 0.0, 0.0
                ),
                AckermannTrajectoryPoint(
                    0.1, PlanarPose(0.01, 0.0, 0.0), 0.2, 0.0, 0.0
                ),
                AckermannTrajectoryPoint(
                    5.0, PlanarPose(5.0, 0.0, 0.0), 0.2, 0.0, 0.0
                ),
            )
        )
        decel_controller = self._controller(
            limits=limits,
            command_sink=lambda _command: None,
            control_period_s=0.1,
        )
        decel_controller.start(decelerating, now_s=0.0)
        decelerated = decel_controller.tick(
            now_s=0.1,
            feedback=VehicleFeedback(PlanarPose(1.0, 0.0, 0.0), 1.0),
        )
        assert decelerated.command is not None
        self.assertAlmostEqual(decelerated.command.target_speed_mps, 0.925, places=6)

    def test_steering_rate_limit_is_applied_per_control_period(self) -> None:
        limits = AckermannLimits(max_front_wheel_angle_rate_radps=1.0)
        controller = self._controller(
            limits=limits,
            command_sink=lambda _command: None,
            control_period_s=0.1,
        )
        controller.start(self.trajectory, now_s=0.0)
        tick = controller.tick(
            now_s=0.1,
            feedback=VehicleFeedback(PlanarPose(0.2, -0.04, 0.0), 0.2),
        )
        assert tick.command is not None
        self.assertGreater(tick.command.front_wheel_angle_rad, 0.0)
        self.assertLessEqual(tick.command.front_wheel_angle_rad, 0.1 + 1e-9)

    def test_yaw_must_match_before_final_stopping(self) -> None:
        controller = self._controller(command_sink=lambda _command: None)
        controller.start(self.trajectory, now_s=0.0)
        tick = controller.tick(
            now_s=0.1,
            feedback=VehicleFeedback(PlanarPose(0.99, 0.0, 0.3), 0.0),
        )
        self.assertEqual(tick.state, TrajectoryControllerState.TRACKING)
        self.assertGreater(tick.yaw_error_rad or 0.0, self.trajectory.yaw_tolerance_rad)

    def test_latest_pose_safety_rejection_fails_closed(self) -> None:
        def blocked(_pose: PlanarPose) -> TrajectoryGuardResult:
            return TrajectoryGuardResult(
                TrajectoryGuardStatus.OBSTACLE_BLOCKED,
                "测试障碍已进入当前车体安全距离",
                obstacle_id="fixture-obstacle",
            )

        controller = self._controller(
            command_sink=lambda _command: None,
            pose_safety_check=blocked,
        )
        controller.start(self.trajectory, now_s=0.0)
        failed = controller.tick(
            now_s=0.1,
            feedback=VehicleFeedback(PlanarPose(0.2, 0.0, 0.0), 0.1),
        )
        self.assertEqual(failed.state, TrajectoryControllerState.FAILED)
        self.assertIn("最新场景安全边界", failed.detail)
        self.assertIn("测试障碍", failed.detail)
        assert failed.command is not None
        self.assertEqual(failed.command.longitudinal_mode, VEHICLE_MODE_STOP)

    def test_missing_feedback_fails_closed_with_stop(self) -> None:
        controller = self._controller(command_sink=lambda _command: None)
        controller.start(self.trajectory, now_s=0.0)
        failed = controller.tick(now_s=0.02, feedback=None)
        self.assertEqual(failed.state, TrajectoryControllerState.FAILED)
        self.assertIn("反馈缺失", failed.detail)
        self.assertIsNotNone(failed.command)
        assert failed.command is not None
        self.assertEqual(failed.command.longitudinal_mode, VEHICLE_MODE_STOP)

    def test_execute_uses_injected_clock_and_feedback(self) -> None:
        clock = FakeClock()
        commands = []
        controller = self._controller(
            command_sink=commands.append,
            feedback_source=lambda: VehicleFeedback(
                self.goal_pose if clock.value >= self.trajectory.duration_s else self.start_pose,
                0.0,
            ),
            clock=clock.now,
            sleep=clock.sleep,
            control_period_s=0.1,
            final_stop_timeout_s=1.0,
        )
        feedback: list[NavigationFeedback] = []
        result = controller.execute(
            self.trajectory,
            feedback=feedback.append,
            stop_requested=lambda: None,
        )
        self.assertTrue(result.completed, result.detail)
        self.assertEqual(controller.state, TrajectoryControllerState.COMPLETED)
        self.assertGreaterEqual(len(commands), 2)
        self.assertEqual(commands[-1].longitudinal_mode, VEHICLE_MODE_STOP)
        self.assertTrue(feedback)

    def test_execute_uses_interruptible_sleep_to_close_a_paused_stop_request(self) -> None:
        """适配层提前唤醒后，纯控制器仍在同一循环发 STOP 并结束。"""

        clock = FakeClock()
        commands = []
        stop_reason = {"value": None}
        observed_waits = []
        feedback_calls = []

        def interruptible_sleep(duration_s, stop_requested) -> None:
            observed_waits.append((duration_s, stop_requested()))
            stop_reason["value"] = "SAFETY"

        def feedback_source():
            feedback_calls.append(True)
            raise AssertionError("安全停止已经可见时不应再读取车辆反馈")

        controller = self._controller(
            command_sink=commands.append,
            feedback_source=feedback_source,
            clock=clock.now,
            interruptible_sleep=interruptible_sleep,
            control_period_s=0.1,
        )
        result = controller.execute(
            self.trajectory,
            feedback=lambda _item: None,
            stop_requested=lambda: stop_reason["value"],
        )

        self.assertFalse(result.completed)
        self.assertEqual(observed_waits, [(0.1, None)])
        self.assertEqual(feedback_calls, [])
        self.assertEqual(controller.state, TrajectoryControllerState.FAILED)
        self.assertEqual(commands[-1].longitudinal_mode, VEHICLE_MODE_STOP)


if __name__ == "__main__":
    unittest.main()
