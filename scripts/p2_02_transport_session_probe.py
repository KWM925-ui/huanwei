#!/usr/bin/env python3
"""以 live ROS 2 service/state 验证 P2 两阶段 transport session bootstrap。

该 probe 故意在单机 DDS 上运行，并给 authority state 添加
``synthetic_fixture`` 标记。它验证冻结的 wire 语义，不冒充 J6、跨机 DDS、
vendor adapter 或真实 P2-HIL 证据。
"""

from __future__ import annotations

import json
import sys
import time
import uuid

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.parameter import Parameter

from dg202604_runtime.core.transport_session import StartupProof, TransportBindingSpec
from dg202604_runtime.nodes.transport_session import (
    P2SessionManager,
    P2SessionPeer,
    PeerSessionConfig,
)


TEST_ID = "synthetic_fixture_p2_02_transport_session"


def binding(binding_id: str, stream_id: str) -> TransportBindingSpec:
    return TransportBindingSpec(
        binding_id=binding_id,
        stream_id=stream_id,
        direction=1,
        transport_kind=1,
        ros_name=stream_id,
        ros_type="example_msgs/msg/Fixture",
        type_hash=f"fixture-{binding_id}",
        qos_profile_id="fixture_qos",
        required=True,
        safety_critical=True,
    )


def spin_until(executor: SingleThreadedExecutor, predicate, timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)
        if predicate():
            return True
    return False


def main() -> int:
    rclpy.init()
    manager = P2SessionManager()
    peer = None
    # handshake service、state topic 与 auto-bootstrap 都处于同一逻辑控制面，
    # 单线程 executor 已可完整驱动它们，并避免 probe 退出时工作线程持有
    # 已销毁的 ROS entity。
    executor = SingleThreadedExecutor()
    try:
        bindings = tuple(
            sorted(
                (
                    binding("lidar", "sensors/lidar/points"),
                    binding("vehicle", "vehicle/state"),
                )
            )
        )
        manager.set_parameters(
            [
                Parameter("profile_config_hash", value="fixture-profile-hash"),
                Parameter("canonical_binding_set_hash", value="fixture-bindings-hash"),
                Parameter(
                    "required_bindings_json",
                    value=json.dumps([item.__dict__ for item in bindings], sort_keys=True),
                ),
                Parameter(
                    "startup_proof_streams_json",
                    value=json.dumps(["sensors/lidar/points", "vehicle/state"]),
                ),
                Parameter("pending_ttl_cap_ms", value=1_000),
                Parameter("synthetic_fixture", value=True),
            ]
        )
        if manager.trigger_configure() != TransitionCallbackReturn.SUCCESS:
            print("p2_02_transport_session_probe=FAIL manager_configure")
            return 10
        if manager.trigger_activate() != TransitionCallbackReturn.SUCCESS:
            print("p2_02_transport_session_probe=FAIL manager_activate")
            return 11

        peer = P2SessionPeer(
            config=PeerSessionConfig(
                profile_config_hash="fixture-profile-hash",
                canonical_binding_set_hash="fixture-bindings-hash",
                requested_bindings=bindings,
                max_transport_age_ns=500_000_000,
            ),
            # 与 p2_session_peer console entry 相同：显式启动后只完成一次
            # CLOSED -> REQUEST -> CONFIRM，不在失败后隐式重连。
            auto_begin=True,
        )
        executor.add_node(manager)
        executor.add_node(peer)
        if not spin_until(
            executor,
            lambda: peer.service_ready and peer._authoritative_state is not None,  # noqa: SLF001
            2.0,
        ):
            print(
                "p2_02_transport_session_probe=FAIL discovery "
                f"service_ready={peer.service_ready} peer_error={peer.last_error} "
                f"publisher_activated={manager._publisher.is_activated} "  # noqa: SLF001
                f"state_sequence={manager._sequence} "  # noqa: SLF001
                f"state_subscribers={manager.count_subscribers('transport/session_state')} "
                f"state_publishers={peer.count_publishers('transport/session_state')}"
            )
            return 12

        if not spin_until(
            executor,
            lambda: peer._confirmed_channel_id.int != 0  # noqa: SLF001
            or peer._auto_bootstrap_terminal,  # noqa: SLF001
            2.0,
        ):
            print("p2_02_transport_session_probe=FAIL auto_request_confirm_rpc")
            return 13
        if peer._confirmed_channel_id.int == 0:  # noqa: SLF001
            print(
                "p2_02_transport_session_probe=FAIL auto_request_confirm_rejected "
                f"peer_error={peer.last_error}"
            )
            return 14
        if peer.active_session_id is not None:
            print("p2_02_transport_session_probe=FAIL confirm_premature_ready")
            return 15

        candidate = manager._authority.snapshot(  # noqa: SLF001 - probe checks authority wire state.
            steady_now_ns=manager._steady_clock.now().nanoseconds  # noqa: SLF001
        ).channel_session_id
        first = manager.submit_startup_proof(
            StartupProof(
                stream_id="sensors/lidar/points",
                run_id=manager._authority.authority_run_id,  # noqa: SLF001
                channel_session_id=candidate,
                producer_boot_id=uuid.UUID(int=0x2201),
                sequence=1,
            )
        )
        if not first.accepted or first.delivered_to_business:
            print("p2_02_transport_session_probe=FAIL first_proof_isolation")
            return 16
        spin_until(executor, lambda: True, 0.10)
        if peer.active_session_id is not None:
            print("p2_02_transport_session_probe=FAIL partial_proof_premature_ready")
            return 17

        second = manager.submit_startup_proof(
            StartupProof(
                stream_id="vehicle/state",
                run_id=manager._authority.authority_run_id,  # noqa: SLF001
                channel_session_id=candidate,
                producer_boot_id=uuid.UUID(int=0x2202),
                sequence=1,
            )
        )
        if not second.accepted or second.delivered_to_business:
            print("p2_02_transport_session_probe=FAIL second_proof_isolation")
            return 18
        if not spin_until(executor, lambda: peer.active_session_id == candidate, 2.0):
            snapshot = manager._authority.snapshot(  # noqa: SLF001 - failure diagnosis only.
                steady_now_ns=manager._steady_clock.now().nanoseconds  # noqa: SLF001
            )
            peer_state = peer._authoritative_state  # noqa: SLF001
            print(
                "p2_02_transport_session_probe=FAIL ready_after_all_proofs "
                f"authority_phase={snapshot.phase.value} "
                f"authority_channel={snapshot.channel_session_id} "
                f"peer_candidate={peer._candidate_channel_id} "  # noqa: SLF001
                f"peer_confirmed={peer._confirmed_channel_id} "  # noqa: SLF001
                f"peer_state={None if peer_state is None else peer_state.state} "
                f"peer_error={peer.last_error!r} detail={snapshot.detail!r}"
            )
            return 19

        # peer 请求窗口为 500 ms；READY 后继续运行超过该窗口，证明握手
        # pending TTL 没有被错误续用为活动会话 TTL。活动会话的新鲜度由
        # authority 的短周期 state lease 持续刷新。
        persistence_deadline = time.monotonic() + 0.65
        while time.monotonic() < persistence_deadline:
            executor.spin_once(timeout_sec=0.02)
            if peer.active_session_id != candidate:
                print(
                    "p2_02_transport_session_probe=FAIL ready_did_not_persist "
                    f"peer_error={peer.last_error}"
                )
                return 20
        if manager._authority.snapshot(  # noqa: SLF001 - live persistence assertion.
            steady_now_ns=manager._steady_clock.now().nanoseconds  # noqa: SLF001
        ).phase.value != "READY":
            print("p2_02_transport_session_probe=FAIL authority_ready_ttl_confusion")
            return 21

        state = peer._authoritative_state  # noqa: SLF001 - live probe validates explicit fixture marker.
        if (
            state is None
            or state.context.source != "synthetic_fixture"
            or not state.context.has_test_id
            or state.context.test_id != TEST_ID
        ):
            print("p2_02_transport_session_probe=FAIL fixture_marker")
            return 22

        # 显式关闭 authority 必须立即撤销 PC sidecar session，不能等待用户
        # 或新业务数据触发。
        if manager.trigger_deactivate() != TransitionCallbackReturn.SUCCESS:
            print("p2_02_transport_session_probe=FAIL manager_deactivate")
            return 23
        if not spin_until(executor, lambda: peer.active_session_id is None, 1.0):
            print("p2_02_transport_session_probe=FAIL peer_session_not_revoked")
            return 24

        print("p2_02_transport_session_probe=PASS")
        print("request_and_confirm_use_real_ros_service=True")
        print("console_peer_auto_bootstrap_runs_once=True")
        print("request_and_confirm_remain_negotiating=True")
        print("startup_proofs_quarantined=True")
        print("peer_sidecar_session_hidden_until_authoritative_ready=True")
        print("authority_ready_after_all_required_proofs=True")
        print("ready_persists_beyond_handshake_pending_ttl=True")
        print("authority_close_revokes_peer_session=True")
        print("evidence_scope=synthetic_fixture_local_dds_only")
        return 0
    except Exception as exc:  # noqa: BLE001 - probe must return a concise CI failure.
        print(f"p2_02_transport_session_probe=FAIL exception={type(exc).__name__}:{exc}")
        return 22
    finally:
        # MultiThreadedExecutor 的工作线程必须先停下，再销毁 peer 的 client、
        # subscription 和 timer；否则已经排队的 ROS future 可能在 Destroyable
        # 被释放后才执行，掩盖 smoke 的真实退出结果。
        executor.shutdown()
        if peer is not None:
            peer.destroy_node()
        manager.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
