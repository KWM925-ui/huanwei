"""隔离的 P1 导航集成测试输入夹具。

本节点只为 Gazebo SIL 的最小端到端烟测补齐尚未接入的业务输入：
地图快照、轮速里程计派生的定位快照、空障碍/空危险物快照、任务运行状态、
执行授权和带 synthetic 标记的 readiness 证据。

它不读取 Gazebo 世界真值，不发布 vehicle/state、vehicle/capabilities、任何
车辆命令或 safety/permit。正式部署不启动本节点；它生成的结果不能作为赛事
感知、定位、导航或实车验收证据。
"""

from __future__ import annotations

import copy
import threading
import uuid

import rclpy
from builtin_interfaces.msg import Duration
from dg202604_interfaces.msg import (
    ComponentReadiness,
    ExecutionAuthorization,
    HazardArray,
    LocalizationState,
    MapState,
    MissionState,
    ObstacleTrackArray,
    SystemReadiness,
    TransportSessionState,
)
from lifecycle_msgs.msg import State as LifecycleState
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import Point32

from ..core.profile import ProfileConfig, ProfileError
from .common import (
    package_profile_paths,
    set_context,
    set_freshness,
    set_result,
    set_time_quality,
    state_snapshot_qos,
    stream_qos,
    time_from_msg,
    time_to_msg,
    uuid_from_msg,
    uuid_to_msg,
)
from .safety_ros import (
    HAZARD_STATE_QOS,
    LOCALIZATION_STATE_QOS,
    OBSTACLE_STATE_QOS,
    TRANSPORT_SESSION_QOS,
)


class NavigationTestFixture(Node):
    """只提供隔离 smoke 所需的 synthetic 业务输入。"""

    # 夹具不是控制器；只需满足各输入的 freshness 预算。把低速快照和
    # 授权租约从定位/障碍流中分离，避免在 WSL 的 SIL 启动阶段用重复
    # synthetic 消息挤占车辆状态与外侧 watchdog 的调度。
    FAST_INPUT_PERIOD_S = 0.05       # 20 Hz: localization/obstacle/hazard
    SLOW_INPUT_DIVISOR = 2           # 10 Hz: map/mission/auth/readiness

    MAP_ID = uuid.UUID("00000000-0000-4000-8000-000000000201")
    PLAN_ID = uuid.UUID("00000000-0000-4000-8000-000000000101")
    MISSION_ID = uuid.UUID("00000000-0000-4000-8000-000000000401")
    STEP_ID = uuid.UUID("00000000-0000-4000-8000-000000000301")
    TASK_ID = uuid.UUID("00000000-0000-4000-8000-000000000501")
    MAP_HASH = "sha256:" + "1" * 64
    FIXTURE_TEST_ID = "synthetic_fixture"

    def __init__(self) -> None:
        super().__init__("navigation_test_fixture")
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        if self.get_parameter("use_sim_time").value is not True:
            raise ProfileError("navigation_test_fixture requires use_sim_time=true")
        _, profile_path, lock_path = package_profile_paths()
        self._profile = ProfileConfig.load(
            package_profile_paths()[0], profile_path, lock_path
        )

        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._producer_boot_id = uuid.uuid4()
        self._readiness_lease_id = uuid.uuid4()
        self._authorization_lease_id = uuid.uuid4()
        # 轮速回调和 20 Hz synthetic 发布不能在同一默认互斥组中相互饿死。
        # 锁内只复制当前快照和推进夹具序号，实际消息构造/发布在锁外完成；
        # 因此高频轮速仍能及时刷新，而测试夹具不会并发修改同一份身份状态。
        self._input_lock = threading.RLock()
        self._session_callback_group = MutuallyExclusiveCallbackGroup()
        self._odometry_callback_group = MutuallyExclusiveCallbackGroup()
        self._timer_callback_group = MutuallyExclusiveCallbackGroup()
        self._sequence = 0
        self._session: TransportSessionState | None = None
        self._odometry: Odometry | None = None
        self._odometry_received_steady_ns: int | None = None
        self._tick_count = 0

        self._readiness_publisher = self.create_publisher(
            SystemReadiness,
            "system/readiness_fixture",
            stream_qos(depth=1, deadline_ms=400, lifespan_ms=200),
        )
        self._mission_publisher = self.create_publisher(
            MissionState, "mission/state", state_snapshot_qos()
        )
        self._authorization_publisher = self.create_publisher(
            ExecutionAuthorization,
            "mission/execution_authorization",
            stream_qos(depth=1, deadline_ms=200, lifespan_ms=150),
        )
        self._map_publisher = self.create_publisher(
            MapState, "map/state", state_snapshot_qos()
        )
        self._localization_publisher = self.create_publisher(
            LocalizationState, "localization/state", LOCALIZATION_STATE_QOS
        )
        self._obstacle_publisher = self.create_publisher(
            ObstacleTrackArray, "environment/obstacles", OBSTACLE_STATE_QOS
        )
        self._hazard_publisher = self.create_publisher(
            HazardArray, "environment/hazards", HAZARD_STATE_QOS
        )
        self.create_subscription(
            TransportSessionState,
            "transport/session_state",
            self._on_session,
            TRANSPORT_SESSION_QOS,
            callback_group=self._session_callback_group,
        )
        self.create_subscription(
            Odometry,
            "sensors/wheel/odometry",
            self._on_odometry,
            stream_qos(depth=5),
            callback_group=self._odometry_callback_group,
        )
        self.create_timer(
            self.FAST_INPUT_PERIOD_S,
            self._tick,
            clock=self._steady_clock,
            callback_group=self._timer_callback_group,
        )

    def _on_session(self, message: TransportSessionState) -> None:
        """只接受当前 ready session；旧 session 不得继续喂给业务节点。"""

        if message.state != TransportSessionState.READY:
            return
        try:
            run_id = uuid_from_msg(message.context.run_id)
            channel_id = uuid_from_msg(message.context.channel_session_id)
        except (TypeError, ValueError):
            return
        if run_id.int == 0 or channel_id.int == 0:
            return
        with self._input_lock:
            self._session = copy.deepcopy(message)

    def _on_odometry(self, message: Odometry) -> None:
        """定位输入只来自 backend 发布的轮速里程计。"""

        stamp_ns = time_from_msg(message.header.stamp)
        if stamp_ns <= 0 or message.header.frame_id != "odom":
            return
        with self._input_lock:
            self._odometry = copy.deepcopy(message)
            self._odometry_received_steady_ns = self._steady_clock.now().nanoseconds

    def _tick(self) -> None:
        now_steady = self._steady_clock.now().nanoseconds
        now_ros_ns = self.get_clock().now().nanoseconds
        if now_ros_ns <= 0:
            return
        with self._input_lock:
            session = self._session
            odometry = self._odometry
            received = self._odometry_received_steady_ns
            if session is None or odometry is None or received is None:
                return
            if now_steady < received or now_steady - received > 100_000_000:
                return
            self._tick_count += 1
            publish_slow_inputs = self._tick_count % self.SLOW_INPUT_DIVISOR == 0
            run_id = uuid_from_msg(session.context.run_id)
            channel_id = uuid_from_msg(session.context.channel_session_id)
            self._sequence += 1
            sequence = self._sequence
        # 地图、任务、执行授权和 readiness 都有 150--600 ms 的租约预算，
        # 10 Hz 足以保持新鲜；定位/障碍/危险物仍以 20 Hz 提供控制输入。
        if publish_slow_inputs:
            self._publish_map(run_id, channel_id, sequence, now_ros_ns)
        self._publish_localization(
            run_id, channel_id, sequence, now_ros_ns, odometry
        )
        self._publish_obstacles(run_id, channel_id, sequence, now_ros_ns)
        self._publish_hazards(run_id, channel_id, sequence, now_ros_ns)
        if publish_slow_inputs:
            self._publish_mission(run_id, channel_id, sequence, now_ros_ns)
            self._publish_authorization(run_id, channel_id, sequence, now_ros_ns)
            self._publish_readiness(run_id, channel_id, sequence, now_ros_ns)

    def _map_ref(self, target) -> None:
        target.map_id = uuid_to_msg(self.MAP_ID)
        target.revision = 1
        target.frame_id = "map"
        target.artifact_hash = self.MAP_HASH

    def _set_context(self, target, run_id: uuid.UUID, channel_id: uuid.UUID, sequence: int) -> None:
        set_context(
            target,
            run_id=run_id,
            producer_boot_id=self._producer_boot_id,
            channel_session_id=channel_id,
            sequence=sequence,
            source="synthetic_fixture",
        )

    def _publish_map(self, run_id, channel_id, sequence, now_ros_ns) -> None:
        message = MapState()
        message.header.stamp = time_to_msg(now_ros_ns)
        message.header.frame_id = "map"
        self._set_context(message.context, run_id, channel_id, sequence)
        self._map_ref(message.map)
        message.display_name = "P1 synthetic navigation test map"
        message.created_stamp = time_to_msg(now_ros_ns)
        message.updated_stamp = time_to_msg(now_ros_ns)
        message.bounds_points = [
            Point32(x=-10.0, y=-10.0, z=0.0),
            Point32(x=10.0, y=-10.0, z=0.0),
            Point32(x=10.0, y=10.0, z=0.0),
            Point32(x=-10.0, y=10.0, z=0.0),
        ]
        message.has_z_bounds = True
        message.min_z_m = -1.0
        message.max_z_m = 2.0
        message.storage_state = MapState.STORAGE_SAVED
        message.localization_compatibility_version = "synthetic-wheel-odometry-v1"
        message.localization_compatibility_hash = self.MAP_HASH
        message.active = True
        message.usable_for_navigation = True
        set_result(message.status, success=True, domain="COMMON", code=0, detail="synthetic fixture map")
        self._map_publisher.publish(message)

    def _publish_localization(
        self, run_id, channel_id, sequence, now_ros_ns, odometry: Odometry
    ) -> None:
        source_stamp_ns = time_from_msg(odometry.header.stamp)
        message = LocalizationState()
        message.header.stamp = odometry.header.stamp
        message.header.frame_id = "map"
        self._set_context(message.context, run_id, channel_id, sequence)
        self._map_ref(message.map)
        message.child_frame_id = "base_link"
        message.pose_valid = True
        message.pose = copy.deepcopy(odometry.pose)
        message.state = LocalizationState.STATE_TRACKING
        message.quality = LocalizationState.QUALITY_GOOD
        message.quality_score = 1.0
        age_ns = max(0, now_ros_ns - source_stamp_ns)
        message.data_age = Duration(sec=age_ns // 1_000_000_000, nanosec=age_ns % 1_000_000_000)
        set_time_quality(message.time_quality, sim_time=True, stamp_ns=source_stamp_ns)
        message.algorithm_version = "synthetic-wheel-odometry-v1"
        message.config_hash = self._profile.config_hash
        set_result(message.status, success=True, domain="COMMON", code=0, detail="synthetic fixture localization from wheel odometry")
        self._localization_publisher.publish(message)

    def _publish_obstacles(self, run_id, channel_id, sequence, now_ros_ns) -> None:
        message = ObstacleTrackArray()
        message.header.stamp = time_to_msg(now_ros_ns)
        message.header.frame_id = "map"
        self._set_context(message.context, run_id, channel_id, sequence)
        set_time_quality(message.time_quality, sim_time=True, stamp_ns=now_ros_ns)
        message.data_age = Duration()
        message.validity = ObstacleTrackArray.VALID
        message.tracks = []
        set_result(message.status, success=True, domain="COMMON", code=0, detail="synthetic fixture empty obstacle set")
        self._obstacle_publisher.publish(message)

    def _publish_hazards(self, run_id, channel_id, sequence, now_ros_ns) -> None:
        message = HazardArray()
        message.header.stamp = time_to_msg(now_ros_ns)
        message.header.frame_id = "map"
        self._set_context(message.context, run_id, channel_id, sequence)
        message.has_map = True
        self._map_ref(message.map)
        set_time_quality(message.time_quality, sim_time=True, stamp_ns=now_ros_ns)
        message.validity = HazardArray.VALID
        message.hazards = []
        set_result(message.status, success=True, domain="COMMON", code=0, detail="synthetic fixture empty hazard set")
        self._hazard_publisher.publish(message)

    def _publish_mission(self, run_id, channel_id, sequence, now_ros_ns) -> None:
        message = MissionState()
        message.header.stamp = time_to_msg(now_ros_ns)
        self._set_context(message.context, run_id, channel_id, sequence)
        message.has_mission_id = True
        message.mission_id = uuid_to_msg(self.MISSION_ID)
        message.state = MissionState.RUNNING
        message.state_revision = sequence
        message.overall_progress = 0.0
        set_result(message.last_transition, success=True, domain="COMMON", code=0, detail="synthetic fixture mission RUNNING")
        message.can_pause = True
        message.can_resume = False
        message.can_return_home = True
        message.can_cancel = True
        message.next_allowed_intents = [
            MissionState.INTENT_PAUSE,
            MissionState.INTENT_RETURN_HOME,
            MissionState.INTENT_CANCEL,
            MissionState.INTENT_STOP,
        ]
        self._mission_publisher.publish(message)

    def _publish_authorization(self, run_id, channel_id, sequence, now_ros_ns) -> None:
        message = ExecutionAuthorization()
        self._set_context(message.lease.context, run_id, channel_id, sequence)
        message.lease.lease_id = uuid_to_msg(self._authorization_lease_id)
        set_freshness(message.lease.freshness, stamp_ns=now_ros_ns, max_age_ms=150, valid_for_ms=400, sim_time=True)
        message.lease.revoked = False
        set_result(message.lease.revoke_status, success=True, domain="COMMON", code=0, detail="synthetic fixture execution authorization")
        message.mission_id = uuid_to_msg(self.MISSION_ID)
        message.mode = ExecutionAuthorization.MODE_AUTONOMOUS
        message.allowed_sources = ["trajectory_controller"]
        self._authorization_publisher.publish(message)

    def _publish_readiness(self, run_id, channel_id, sequence, now_ros_ns) -> None:
        message = SystemReadiness()
        self._set_context(message.lease.context, run_id, channel_id, sequence)
        message.lease.context.has_test_id = True
        message.lease.context.test_id = self.FIXTURE_TEST_ID
        message.lease.lease_id = uuid_to_msg(self._readiness_lease_id)
        set_freshness(message.lease.freshness, stamp_ns=now_ros_ns, max_age_ms=200, valid_for_ms=600, sim_time=True)
        message.lease.revoked = False
        message.profile = SystemReadiness.PROFILE_PC_SIL
        message.config_version = self._profile.config_version
        message.config_hash = self._profile.config_hash
        message.tf_complete = True
        message.time_mode_consistent = True
        message.backend_sessions_ready = True
        message.capabilities_verified = True
        for requirement in self._profile.required_components:
            item = ComponentReadiness()
            item.component_name = requirement.name
            item.required = True
            item.lifecycle_state.id = LifecycleState.PRIMARY_STATE_ACTIVE
            item.lifecycle_state.label = "active"
            item.fresh = True
            item.data_age = Duration()
            item.capabilities_verified = True
            item.ready = True
            set_result(item.status, success=True, domain="COMMON", code=0, detail="synthetic fixture component evidence")
            message.components.append(item)
        set_result(message.status, success=True, domain="COMMON", code=0, detail="synthetic_fixture: P1 navigation integration only")
        self._readiness_publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NavigationTestFixture()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
