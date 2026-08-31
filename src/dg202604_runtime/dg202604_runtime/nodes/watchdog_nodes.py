"""ROS 2-independent-of-backend watchdogs for the P1 simulated executors.

The node is a normal ROS 2 process, not a Lifecycle child of either backend.
It observes the backend-owned state stream and mirrors a separate simulated
actuator state.  If that stream stops, the mirrored actuator is latched safe
using a local steady clock.  The ``sim/executor/*`` topics are evaluator/oracle
outputs; they are intentionally not the formal ``vehicle/state`` or
``work/state`` authorities from the topic manifest.
"""

from __future__ import annotations

import copy
import threading
import uuid

import rclpy
from dg202604_interfaces.msg import (
    CleaningCommand,
    ResultStatus,
    VehicleMotionCommand,
    VehicleState,
    WorkDeviceState,
)
from rclpy.clock import Clock, ClockType
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rosgraph_msgs.msg import Clock as ClockMessage
from std_msgs.msg import Bool, UInt64

from ..core.backend import ExecutorWatchdog, HeartbeatStartupGate
from ..core.identity_clock import ZERO_UUID
from .backend_nodes import _topic_qos
from .common import (
    clock_qos,
    set_context,
    set_freshness,
    set_result,
    spin_node_until_shutdown,
    time_to_msg,
    uuid_from_msg,
    uuid_to_msg,
)
from .safety_ros import VEHICLE_STATE_LATEST_QOS, WORK_STATE_LATEST_QOS


VEHICLE_TIMEOUT_NS = 150_000_000
WORK_TIMEOUT_NS = 300_000_000
# 这不是运行期 watchdog timeout。Gazebo paused/lockstep 启动时，多个
# Python 节点的 DDS 发现和 lifecycle 激活会在首个 /clock 后继续交错；
# 车辆与装置均为零输出时，必须先看到一整秒连续心跳才把最终 watchdog
# 置为 armed。任一执行器一旦实际 active/enabled，仍跳过该窗口并立刻
# 使用上面的 150/300 ms steady-clock timeout。
INACTIVE_STARTUP_QUALIFICATION_NS = 1_000_000_000


class SimExecutorWatchdogs(Node):
    """Own the final simulated actuator state outside both backend processes."""

    def __init__(self) -> None:
        super().__init__("sim_executor_watchdogs")
        # These values are deliberately fixed to the reviewed P1 budget.  A
        # later measured profile may replace them through a new locked config;
        # arbitrary runtime overrides would silently weaken the safety claim.
        self.declare_parameter("vehicle_timeout_ms", 150)
        self.declare_parameter("work_timeout_ms", 300)
        if self.get_parameter("vehicle_timeout_ms").value != 150:
            raise ValueError("P1 vehicle watchdog timeout is fixed at 150 ms")
        if self.get_parameter("work_timeout_ms").value != 300:
            raise ValueError("P1 work watchdog timeout is fixed at 300 ms")

        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        # 状态输入与两个 steady watchdog 定时器必须公平调度。锁只保护
        # backend 快照、序号和启动资格；它不改变 150/300 ms 运行期超时，
        # 也不会把收到旧状态当成新的心跳。
        self._state_lock = threading.RLock()
        self._input_callback_group = ReentrantCallbackGroup()
        self._timer_callback_group = MutuallyExclusiveCallbackGroup()
        self._producer_boot_id = uuid.uuid4()
        self._vehicle_sequence = 0
        self._work_sequence = 0
        self._vehicle_watchdog = ExecutorWatchdog(VEHICLE_TIMEOUT_NS)
        self._work_watchdog = ExecutorWatchdog(WORK_TIMEOUT_NS)
        # No actuator is enabled before the first valid backend state.  The
        # watchdog windows start with that first heartbeat; otherwise normal
        # process startup latency would look like a backend failure and latch
        # the watchdog before the backend had a chance to publish.
        self._vehicle_message: VehicleState | None = None
        self._work_message: WorkDeviceState | None = None
        self._vehicle_backend_epoch: tuple[uuid.UUID, uuid.UUID] | None = None
        self._work_backend_epoch: tuple[uuid.UUID, uuid.UUID] | None = None
        self._vehicle_source_sequence = 0
        self._work_source_sequence = 0
        # launch 期间的进程创建会暂时挤压 Python executor。inactive/stopped
        # backend 必须先连续覆盖独立的启动稳定窗口才进入运行期 watchdog；
        # 任一大间隔会重置资格，不能靠单个早到样本误触发锁存。若执行器
        # 已报告 active/enabled，则不再等待，立即武装真正的 watchdog。
        self._vehicle_watchdog_armed = False
        self._work_watchdog_armed = False
        self._vehicle_startup_gate = HeartbeatStartupGate(
            INACTIVE_STARTUP_QUALIFICATION_NS,
            VEHICLE_TIMEOUT_NS,
        )
        self._work_startup_gate = HeartbeatStartupGate(
            INACTIVE_STARTUP_QUALIFICATION_NS,
            WORK_TIMEOUT_NS,
        )
        self._vehicle_trip_reported = False
        self._work_trip_reported = False
        # paused-SIL 会先完成进程和 lifecycle 编排，再启动物理时钟。只有
        # 观察到两个严格递增的 /clock 样本，inactive/stopped backend 才能
        # 进入心跳资格窗口；否则 launch 调度空档会被误当作运行期断流。
        # 此门只控制首次武装，一旦打开便不再参与运行期 steady watchdog。
        self._last_sim_time_ns: int | None = None
        self._simulation_advanced = False

        oracle_qos = _topic_qos(depth=5)
        self._vehicle_oracle_publisher = self.create_publisher(
            VehicleState, "sim/executor/vehicle_state", oracle_qos
        )
        self._work_oracle_publisher = self.create_publisher(
            WorkDeviceState, "sim/executor/work_state", oracle_qos
        )
        self._vehicle_active_publisher = self.create_publisher(
            Bool, "sim/executor/vehicle_active", _topic_qos(depth=1)
        )
        self._work_enabled_publisher = self.create_publisher(
            Bool, "sim/executor/work_enabled", _topic_qos(depth=1)
        )
        self._vehicle_trip_publisher = self.create_publisher(
            UInt64, "sim/executor/vehicle_watchdog_trips", _topic_qos(depth=1)
        )
        self._work_trip_publisher = self.create_publisher(
            UInt64, "sim/executor/work_watchdog_trips", _topic_qos(depth=1)
        )
        self.create_subscription(
            VehicleState,
            "vehicle/state",
            self._on_vehicle_state,
            VEHICLE_STATE_LATEST_QOS,
            callback_group=self._input_callback_group,
        )
        self.create_subscription(
            WorkDeviceState,
            "work/state",
            self._on_work_state,
            WORK_STATE_LATEST_QOS,
            callback_group=self._input_callback_group,
        )
        self.create_subscription(
            ClockMessage,
            "/clock",
            self._on_clock,
            clock_qos(),
            callback_group=self._input_callback_group,
        )
        self.create_timer(
            0.02,
            self._tick_vehicle,
            clock=self._steady_clock,
            callback_group=self._timer_callback_group,
        )
        self.create_timer(
            0.05,
            self._tick_work,
            clock=self._steady_clock,
            callback_group=self._timer_callback_group,
        )

    def _on_clock(self, message: ClockMessage) -> None:
        """只确认仿真已启动；运行期 watchdog 仍只使用 steady clock。"""
        with self._state_lock:
            stamp_ns = int(message.clock.sec) * 1_000_000_000 + int(
                message.clock.nanosec
            )
            if self._last_sim_time_ns is not None and stamp_ns < self._last_sim_time_ns:
                # Gazebo reset/重启会让 /clock 回到较小值。启动资格属于旧
                # 仿真世代，不能被新 backend 的首帧继承；清空后仍要求新世代
                # 先观察到递增时钟，再完成 inactive 心跳资格窗口。
                self._reset_simulation_epoch()
            elif self._last_sim_time_ns is not None and stamp_ns > self._last_sim_time_ns:
                self._simulation_advanced = True
            self._last_sim_time_ns = stamp_ns

    def _reset_simulation_epoch(self) -> None:
        """清除只用于启动资格的仿真时钟世代状态。

        运行期 watchdog 一旦跳闸仍保持锁存；这里不调用 ``arm`` 或任何
        重置接口，只防止旧时钟推进记录让新 backend 跳过启动屏障。
        """

        self._last_sim_time_ns = None
        self._simulation_advanced = False
        self._vehicle_startup_gate.reset()
        self._work_startup_gate.reset()

    def _on_vehicle_state(self, message: VehicleState) -> None:
        with self._state_lock:
            epoch = (
                uuid_from_msg(message.backend_instance_id),
                uuid_from_msg(message.backend_session_id),
            )
            if not all(value != ZERO_UUID for value in epoch):
                return
            if self._vehicle_backend_epoch is None:
                self._vehicle_backend_epoch = epoch
            elif epoch != self._vehicle_backend_epoch:
                # A new backend instance/session is not a recovery signal.  Latch
                # the external actuator until the watchdog process is restarted or
                # an explicit future reset protocol is added.
                self.get_logger().error(
                    f"vehicle backend identity changed: old={self._vehicle_backend_epoch} "
                    f"new={epoch}; watchdog latched safe",
                )
                self._vehicle_watchdog.invalidate()
                self._vehicle_backend_epoch = epoch
                self._reset_simulation_epoch()
                return
            if message.context.sequence <= self._vehicle_source_sequence:
                return
            self._vehicle_source_sequence = message.context.sequence
            self._vehicle_message = copy.deepcopy(message)
            now_steady_ns = self._steady_clock.now().nanoseconds
            active = not message.stopped and message.motion_mode != VehicleState.MODE_DISABLED
            if not self._vehicle_watchdog_armed:
                if not (
                    message.status.success
                    and message.drive_available
                    and message.brake_available
                ):
                    self._vehicle_startup_gate.reset()
                    return
                if not self._simulation_advanced and not active:
                    self._vehicle_startup_gate.reset()
                    return
                if not active and not self._vehicle_startup_gate.observe(now_steady_ns):
                    return
                self._vehicle_watchdog_armed = True
            self._vehicle_watchdog.feed(
                now_steady_ns,
                active=active,
            )

    def _on_work_state(self, message: WorkDeviceState) -> None:
        with self._state_lock:
            epoch = (
                uuid_from_msg(message.backend_instance_id),
                uuid_from_msg(message.backend_session_id),
            )
            if not all(value != ZERO_UUID for value in epoch):
                return
            if self._work_backend_epoch is None:
                self._work_backend_epoch = epoch
            elif epoch != self._work_backend_epoch:
                self.get_logger().error(
                    f"work backend identity changed: old={self._work_backend_epoch} "
                    f"new={epoch}; watchdog latched safe",
                )
                self._work_watchdog.invalidate()
                self._work_backend_epoch = epoch
                self._reset_simulation_epoch()
                return
            if message.context.sequence <= self._work_source_sequence:
                return
            self._work_source_sequence = message.context.sequence
            self._work_message = copy.deepcopy(message)
            enabled = bool(message.enabled)
            if not self._work_watchdog_armed:
                if not message.status.success or message.health == WorkDeviceState.HEALTH_FAULT:
                    self._work_startup_gate.reset()
                    return
                if not self._simulation_advanced and not enabled:
                    self._work_startup_gate.reset()
                    return
                if not enabled and not self._work_startup_gate.observe(
                    self._steady_clock.now().nanoseconds
                ):
                    return
                self._work_watchdog_armed = True
            self._work_watchdog.feed(
                self._steady_clock.now().nanoseconds,
                active=enabled,
            )

    def _tick_vehicle(self) -> None:
        with self._state_lock:
            self._tick_vehicle_locked()

    def _tick_vehicle_locked(self) -> None:
        snapshot = self._vehicle_watchdog.tick(self._steady_clock.now().nanoseconds)
        if snapshot.tripped and not self._vehicle_trip_reported:
            self._vehicle_trip_reported = True
            self.get_logger().error(
                f"vehicle watchdog tripped: count={snapshot.trip_count} "
                f"last_input_steady_ns={snapshot.last_input_steady_ns} "
                f"source_sequence={self._vehicle_source_sequence} "
                f"backend_epoch={self._vehicle_backend_epoch}",
            )
        self._publish_vehicle(snapshot.active, snapshot.tripped, snapshot.trip_count)

    def _tick_work(self) -> None:
        with self._state_lock:
            self._tick_work_locked()

    def _tick_work_locked(self) -> None:
        snapshot = self._work_watchdog.tick(self._steady_clock.now().nanoseconds)
        if snapshot.tripped and not self._work_trip_reported:
            self._work_trip_reported = True
            self.get_logger().error(
                f"work watchdog tripped: count={snapshot.trip_count} "
                f"last_input_steady_ns={snapshot.last_input_steady_ns} "
                f"source_sequence={self._work_source_sequence} "
                f"backend_epoch={self._work_backend_epoch}",
            )
        self._publish_work(snapshot.active, snapshot.tripped, snapshot.trip_count)

    def _publish_vehicle(self, active: bool, tripped: bool, trip_count: int) -> None:
        message = copy.deepcopy(self._vehicle_message) if self._vehicle_message is not None else VehicleState()
        if tripped:
            message.speed_mps = 0.0
            message.acceleration_mps2 = 0.0
            message.front_wheel_angle_rad = 0.0
            message.gear = VehicleMotionCommand.GEAR_NEUTRAL
            message.motion_mode = VehicleState.MODE_DISABLED
            message.stopped = True
            message.drive_available = False
            message.steering_available = False
            message.brake_available = False
            message.status = ResultStatus()
            set_result(
                message.status,
                success=False,
                domain="BACKEND",
                code=5,
                detail="external vehicle watchdog latched safe",
            )
        else:
            message.stopped = not active if message.motion_mode != VehicleState.MODE_DISABLED else True
            if not active:
                message.speed_mps = 0.0
                message.acceleration_mps2 = 0.0
        self._vehicle_sequence += 1
        self._rewrite_oracle_context(message.context, self._vehicle_sequence)
        stamp_ns = self.get_clock().now().nanoseconds
        message.header.stamp = time_to_msg(stamp_ns)
        message.header.frame_id = "base_link"
        set_freshness(message.freshness, stamp_ns=stamp_ns, max_age_ms=50, valid_for_ms=100, sim_time=True)
        self._vehicle_oracle_publisher.publish(message)
        active_message = Bool()
        active_message.data = bool(active and not tripped)
        self._vehicle_active_publisher.publish(active_message)
        trip_message = UInt64()
        trip_message.data = trip_count
        self._vehicle_trip_publisher.publish(trip_message)

    def _publish_work(self, enabled: bool, tripped: bool, trip_count: int) -> None:
        message = copy.deepcopy(self._work_message) if self._work_message is not None else WorkDeviceState()
        if tripped:
            message.enabled = False
            message.mode = CleaningCommand.MODE_OFF
            message.actual_brush_intensity = 0.0
            message.actual_suction_intensity = 0.0
            message.actual_spray_intensity = 0.0
            message.health = WorkDeviceState.HEALTH_FAULT
            message.status = ResultStatus()
            set_result(
                message.status,
                success=False,
                domain="BACKEND",
                code=5,
                detail="external work watchdog latched safe",
            )
        elif not enabled:
            message.enabled = False
            message.mode = CleaningCommand.MODE_OFF
            message.actual_brush_intensity = 0.0
            message.actual_suction_intensity = 0.0
            message.actual_spray_intensity = 0.0
        self._work_sequence += 1
        self._rewrite_oracle_context(message.context, self._work_sequence)
        stamp_ns = self.get_clock().now().nanoseconds
        message.header.stamp = time_to_msg(stamp_ns)
        message.header.frame_id = "base_link"
        set_freshness(message.freshness, stamp_ns=stamp_ns, max_age_ms=100, valid_for_ms=300, sim_time=True)
        self._work_oracle_publisher.publish(message)
        enabled_message = Bool()
        enabled_message.data = bool(enabled and not tripped)
        self._work_enabled_publisher.publish(enabled_message)
        trip_message = UInt64()
        trip_message.data = trip_count
        self._work_trip_publisher.publish(trip_message)

    def _rewrite_oracle_context(self, context, sequence: int) -> None:
        # Preserve the backend's run/channel correlation while making the
        # oracle publisher identity distinct from the backend process.
        run_id = uuid_from_msg(context.run_id)
        channel_session_id = uuid_from_msg(context.channel_session_id)
        set_context(
            context,
            run_id=run_id,
            producer_boot_id=self._producer_boot_id,
            channel_session_id=channel_session_id,
            sequence=sequence,
            source=self.get_name(),
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimExecutorWatchdogs()
    executor = MultiThreadedExecutor(num_threads=4)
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
