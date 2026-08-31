from __future__ import annotations

import unittest
import uuid

from dg202604_interfaces.msg import ExecutionAuthorization, MissionState
from dg202604_runtime.core.backend import SessionEpoch
from dg202604_runtime.nodes.common import set_freshness, uuid_to_msg
from dg202604_runtime.nodes.task_executor import _authorization_snapshot_valid


def u(number: int) -> uuid.UUID:
    return uuid.UUID(int=number)


class AuthorizationSnapshotTests(unittest.TestCase):
    """验证执行授权必须绑定当前 session、任务和 RUNNING 状态。"""

    def setUp(self) -> None:
        self.epoch = SessionEpoch(u(1), u(2))
        self.mission_id = u(3)

    def authorization(self) -> ExecutionAuthorization:
        message = ExecutionAuthorization()
        message.lease.context.run_id = uuid_to_msg(self.epoch.run_id)
        message.lease.context.channel_session_id = uuid_to_msg(
            self.epoch.channel_session_id
        )
        message.mission_id = uuid_to_msg(self.mission_id)
        message.lease.revoked = False
        message.lease.revoke_status.success = True
        set_freshness(
            message.lease.freshness,
            stamp_ns=900_000_000,
            max_age_ms=400,
            valid_for_ms=400,
            sim_time=True,
        )
        return message

    def mission_state(self, *, state: int = MissionState.RUNNING) -> MissionState:
        message = MissionState()
        message.context.run_id = uuid_to_msg(self.epoch.run_id)
        message.context.channel_session_id = uuid_to_msg(
            self.epoch.channel_session_id
        )
        message.has_mission_id = True
        message.mission_id = uuid_to_msg(self.mission_id)
        message.state = state
        return message

    def valid(
        self,
        state,
        *,
        authorization=None,
        epoch=None,
        now_ros_ns: int = 1_000_000_000,
        now_steady_ns: int = 1_000_000_000,
        authorization_received_steady_ns: int | None = 900_000_000,
        mission_state_received_steady_ns: int | None = 900_000_000,
    ) -> bool:
        return _authorization_snapshot_valid(
            authorization or self.authorization(),
            state,
            self.mission_id,
            epoch or self.epoch,
            now_ros_ns=now_ros_ns,
            now_steady_ns=now_steady_ns,
            authorization_received_steady_ns=authorization_received_steady_ns,
            mission_state_received_steady_ns=mission_state_received_steady_ns,
        )

    def test_missing_state_is_rejected(self) -> None:
        self.assertFalse(self.valid(None))

    def test_non_running_state_is_rejected(self) -> None:
        self.assertFalse(self.valid(self.mission_state(state=MissionState.PAUSED)))

    def test_revoked_authorization_is_rejected(self) -> None:
        authorization = self.authorization()
        authorization.lease.revoked = True
        self.assertFalse(self.valid(self.mission_state(), authorization=authorization))

    def test_rotated_session_is_rejected(self) -> None:
        rotated = SessionEpoch(u(4), u(5))
        self.assertFalse(self.valid(self.mission_state(), epoch=rotated))

    def test_matching_running_snapshot_is_accepted(self) -> None:
        self.assertTrue(self.valid(self.mission_state()))

    def test_stale_running_state_is_rejected(self) -> None:
        self.assertFalse(
            self.valid(
                self.mission_state(),
                mission_state_received_steady_ns=500_000_000,
            )
        )

    def test_expired_authorization_valid_for_is_rejected(self) -> None:
        authorization = self.authorization()
        set_freshness(
            authorization.lease.freshness,
            stamp_ns=900_000_000,
            max_age_ms=400,
            valid_for_ms=50,
            sim_time=True,
        )
        self.assertFalse(self.valid(self.mission_state(), authorization=authorization))

    def test_stale_generated_stamp_is_rejected(self) -> None:
        authorization = self.authorization()
        set_freshness(
            authorization.lease.freshness,
            stamp_ns=500_000_000,
            max_age_ms=400,
            valid_for_ms=400,
            sim_time=True,
        )
        self.assertFalse(self.valid(self.mission_state(), authorization=authorization))

    def test_transport_age_declaration_is_enforced(self) -> None:
        authorization = self.authorization()
        set_freshness(
            authorization.lease.freshness,
            stamp_ns=900_000_000,
            max_age_ms=50,
            valid_for_ms=400,
            sim_time=True,
        )
        self.assertFalse(self.valid(self.mission_state(), authorization=authorization))


if __name__ == "__main__":
    unittest.main()
