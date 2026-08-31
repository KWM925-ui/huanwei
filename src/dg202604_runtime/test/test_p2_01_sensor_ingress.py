"""P2-01 原始传感器逐帧关联门的纯逻辑测试。"""

from __future__ import annotations

import unittest
import uuid

from dg202604_runtime.core.sensor_ingress import (
    AssociationStatus,
    RegisteredSensorAssociation,
    SensorSession,
    TimingEvidence,
)


def u(value: int) -> uuid.UUID:
    return uuid.UUID(int=value)


class SensorIngressTest(unittest.TestCase):
    def setUp(self) -> None:
        self.gate = RegisteredSensorAssociation[str](
            stream_id="lidar_pointcloud_raw",
            hard_drop_age_ns=80,
            association_cache_window_ns=200,
            session_max_age_ns=100,
        )
        self.session = SensorSession(u(1), u(2))
        self.gate.set_session(self.session, received_steady_ns=1_000)

    def timing(
        self,
        *,
        stamp: int = 10_000,
        frame: str = "lidar_link",
        context_sequence: int = 1,
        sample_sequence: int = 1,
        session: SensorSession | None = None,
        producer: uuid.UUID | None = None,
        synced: bool = True,
        success: bool = True,
        schema_version: tuple[int, int, int] = (1, 0, 0),
        receive_stamp: int | None = None,
        receive_valid: bool = True,
    ) -> TimingEvidence:
        return TimingEvidence(
            schema_version=schema_version,
            session=session or self.session,
            producer_boot_id=producer or u(3),
            context_sequence=context_sequence,
            correlation_mode=1,
            stream_id="lidar_pointcloud_raw",
            sample_sequence=sample_sequence,
            source_stamp_ns=stamp,
            source_frame_id=frame,
            source_stamp_valid=True,
            receive_stamp_ns=stamp if receive_stamp is None else receive_stamp,
            receive_stamp_valid=receive_valid,
            clock_domain=2,
            sync_state=1 if synced else 3,
            status_success=success,
        )

    def refresh_session(self, steady: int) -> None:
        self.gate.set_session(self.session, received_steady_ns=steady)

    def test_payload_then_timing_pairs_exactly(self) -> None:
        waiting = self.gate.offer_payload(
            "cloud",
            source_stamp_ns=10_000,
            source_frame_id="lidar_link",
            received_steady_ns=1_010,
            now_source_ns=10_020,
        )
        self.assertEqual(waiting.status, AssociationStatus.WAITING)
        accepted = self.gate.offer_timing(
            self.timing(),
            received_steady_ns=1_020,
            now_source_ns=10_030,
        )
        self.assertTrue(accepted.accepted)
        self.assertEqual(accepted.sample.payload, "cloud")

    def test_timing_then_payload_pairs_exactly(self) -> None:
        waiting = self.gate.offer_timing(
            self.timing(),
            received_steady_ns=1_010,
            now_source_ns=10_020,
        )
        self.assertEqual(waiting.status, AssociationStatus.WAITING)
        accepted = self.gate.offer_payload(
            "cloud",
            source_stamp_ns=10_000,
            source_frame_id="lidar_link",
            received_steady_ns=1_020,
            now_source_ns=10_030,
        )
        self.assertTrue(accepted.accepted)

    def test_different_frame_never_pairs(self) -> None:
        self.gate.offer_payload(
            "cloud",
            source_stamp_ns=10_000,
            source_frame_id="lidar_link",
            received_steady_ns=1_010,
            now_source_ns=10_020,
        )
        result = self.gate.offer_timing(
            self.timing(frame="other_lidar"),
            received_steady_ns=1_020,
            now_source_ns=10_030,
        )
        self.assertEqual(result.status, AssociationStatus.WAITING)
        self.assertFalse(result.accepted)

    def test_duplicate_key_invalidates_whole_frame(self) -> None:
        kwargs = dict(
            source_stamp_ns=10_000,
            source_frame_id="lidar_link",
            now_source_ns=10_020,
        )
        self.gate.offer_payload("first", received_steady_ns=1_010, **kwargs)
        duplicate = self.gate.offer_payload(
            "second", received_steady_ns=1_011, **kwargs
        )
        self.assertEqual(duplicate.status, AssociationStatus.DUPLICATE)
        blocked = self.gate.offer_timing(
            self.timing(),
            received_steady_ns=1_012,
            now_source_ns=10_030,
        )
        self.assertEqual(blocked.status, AssociationStatus.DUPLICATE)

    def test_source_age_is_checked_on_arrival_and_consumption(self) -> None:
        stale = self.gate.offer_payload(
            "cloud",
            source_stamp_ns=10_000,
            source_frame_id="lidar_link",
            received_steady_ns=1_010,
            now_source_ns=10_081,
        )
        self.assertEqual(stale.status, AssociationStatus.STALE)

        self.refresh_session(1_020)
        self.gate.offer_payload(
            "cloud",
            source_stamp_ns=20_000,
            source_frame_id="lidar_link",
            received_steady_ns=1_021,
            now_source_ns=20_010,
        )
        accepted = self.gate.offer_timing(
            self.timing(stamp=20_000),
            received_steady_ns=1_022,
            now_source_ns=20_020,
        )
        self.assertTrue(accepted.accepted)
        expired = self.gate.validate_for_use(
            accepted.sample,
            now_source_ns=20_081,
            now_steady_ns=1_023,
        )
        self.assertEqual(expired.status, AssociationStatus.STALE)

    def test_stale_session_cannot_authorize_pairing(self) -> None:
        result = self.gate.offer_payload(
            "cloud",
            source_stamp_ns=10_000,
            source_frame_id="lidar_link",
            received_steady_ns=1_101,
            now_source_ns=10_010,
        )
        self.assertEqual(result.status, AssociationStatus.SESSION_UNAVAILABLE)

    def test_session_rotation_clears_pending_payload(self) -> None:
        self.gate.offer_payload(
            "old",
            source_stamp_ns=10_000,
            source_frame_id="lidar_link",
            received_steady_ns=1_010,
            now_source_ns=10_020,
        )
        new_session = SensorSession(u(4), u(5))
        self.gate.set_session(new_session, received_steady_ns=1_020)
        old_timing = self.gate.offer_timing(
            self.timing(context_sequence=2),
            received_steady_ns=1_021,
            now_source_ns=10_030,
        )
        self.assertEqual(old_timing.status, AssociationStatus.SESSION_MISMATCH)

    def test_producer_restart_requires_session_rotation(self) -> None:
        first = self.gate.offer_timing(
            self.timing(),
            received_steady_ns=1_010,
            now_source_ns=10_020,
        )
        self.assertEqual(first.status, AssociationStatus.WAITING)
        restarted = self.gate.offer_timing(
            self.timing(
                stamp=10_001,
                context_sequence=2,
                sample_sequence=2,
                producer=u(99),
            ),
            received_steady_ns=1_011,
            now_source_ns=10_021,
        )
        self.assertEqual(restarted.status, AssociationStatus.PRODUCER_RESTART)
        still_blocked = self.gate.offer_timing(
            self.timing(
                stamp=10_002,
                context_sequence=3,
                sample_sequence=3,
            ),
            received_steady_ns=1_012,
            now_source_ns=10_022,
        )
        self.assertEqual(still_blocked.status, AssociationStatus.PRODUCER_RESTART)

    def test_context_sequence_must_increase_but_sample_gaps_are_allowed(self) -> None:
        self.gate.offer_timing(
            self.timing(),
            received_steady_ns=1_010,
            now_source_ns=10_020,
        )
        out_of_order = self.gate.offer_timing(
            self.timing(stamp=10_001, context_sequence=1, sample_sequence=10),
            received_steady_ns=1_011,
            now_source_ns=10_021,
        )
        self.assertEqual(out_of_order.status, AssociationStatus.OUT_OF_ORDER)
        gap_allowed = self.gate.offer_timing(
            self.timing(stamp=10_002, context_sequence=2, sample_sequence=100),
            received_steady_ns=1_012,
            now_source_ns=10_022,
        )
        self.assertEqual(gap_allowed.status, AssociationStatus.WAITING)

    def test_invalid_time_quality_is_rejected(self) -> None:
        unsynced = self.gate.offer_timing(
            self.timing(synced=False),
            received_steady_ns=1_010,
            now_source_ns=10_020,
        )
        self.assertEqual(unsynced.status, AssociationStatus.INVALID)
        failed = self.gate.offer_timing(
            self.timing(success=False),
            received_steady_ns=1_011,
            now_source_ns=10_021,
        )
        self.assertEqual(failed.status, AssociationStatus.INVALID)

    def test_schema_version_must_match_supported_semantics(self) -> None:
        unsupported = self.gate.offer_timing(
            self.timing(schema_version=(2, 0, 0)),
            received_steady_ns=1_010,
            now_source_ns=10_020,
        )
        self.assertEqual(unsupported.status, AssociationStatus.INVALID)

    def test_receive_stamp_is_required_and_age_checked(self) -> None:
        missing = self.gate.offer_timing(
            self.timing(receive_valid=False),
            received_steady_ns=1_010,
            now_source_ns=10_020,
        )
        self.assertEqual(missing.status, AssociationStatus.INVALID)

        stale = self.gate.offer_timing(
            self.timing(receive_stamp=9_939),
            received_steady_ns=1_011,
            now_source_ns=10_020,
        )
        self.assertEqual(stale.status, AssociationStatus.STALE)

    def test_receive_stamp_age_is_rechecked_when_pair_forms(self) -> None:
        waiting = self.gate.offer_timing(
            self.timing(stamp=20_070, receive_stamp=20_000),
            received_steady_ns=1_010,
            now_source_ns=20_075,
        )
        self.assertEqual(waiting.status, AssociationStatus.WAITING)
        stale = self.gate.offer_payload(
            "cloud",
            source_stamp_ns=20_070,
            source_frame_id="lidar_link",
            received_steady_ns=1_020,
            now_source_ns=20_081,
        )
        self.assertEqual(stale.status, AssociationStatus.STALE)

    def test_receive_stamp_age_is_rechecked_before_consumption(self) -> None:
        self.gate.offer_payload(
            "cloud",
            source_stamp_ns=20_020,
            source_frame_id="lidar_link",
            received_steady_ns=1_010,
            now_source_ns=20_030,
        )
        accepted = self.gate.offer_timing(
            self.timing(stamp=20_020, receive_stamp=20_000),
            received_steady_ns=1_011,
            now_source_ns=20_030,
        )
        self.assertTrue(accepted.accepted)
        stale = self.gate.validate_for_use(
            accepted.sample,
            now_source_ns=20_081,
            now_steady_ns=1_012,
        )
        self.assertEqual(stale.status, AssociationStatus.STALE)


if __name__ == "__main__":
    unittest.main()
