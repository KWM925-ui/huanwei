from __future__ import annotations

import json
import unittest
import uuid
from pathlib import Path

from dg202604_runtime.core.mission_plan import (
    MissionPlanIdentity,
    MissionPlanStoreCore,
    PlanValidationError,
    ZERO_UUID,
    canonical_sha256,
    validate_plan_document,
)


def u(number: int) -> uuid.UUID:
    return uuid.UUID(int=number)


class MissionPlanStoreTests(unittest.TestCase):
    """验证计划 hash、revision 冲突和只读查询边界。"""

    def setUp(self) -> None:
        self.store = MissionPlanStoreCore(capacity=2)
        self.payload = b'{"schema":"mission-plan","steps":[]}'
        self.identity = MissionPlanIdentity(u(1), 1, canonical_sha256(self.payload))

    def test_register_and_get_returns_same_immutable_record(self) -> None:
        registered = self.store.register(self.identity, self.payload)
        self.assertTrue(registered.accepted)
        found = self.store.get(self.identity)
        self.assertTrue(found.accepted)
        self.assertTrue(found.found)
        self.assertEqual(found.plan, registered.plan)
        self.assertIsInstance(found.plan.canonical_payload, bytes)

    def test_same_record_is_idempotent_but_different_content_is_conflict(self) -> None:
        first = self.store.register(self.identity, self.payload)
        replay = self.store.register(self.identity, self.payload)
        self.assertTrue(replay.accepted)
        self.assertIn("idempotent", replay.detail)

        different = b'{"schema":"mission-plan","steps":[1]}'
        conflicting = self.store.register(
            MissionPlanIdentity(self.identity.plan_id, self.identity.revision, canonical_sha256(different)),
            different,
        )
        self.assertFalse(conflicting.accepted)
        self.assertEqual((conflicting.domain, conflicting.code), ("COMMON", 4))
        self.assertEqual(self.store.get(self.identity).plan, first.plan)

    def test_hash_mismatch_missing_and_zero_identity_are_rejected(self) -> None:
        wrong_hash = MissionPlanIdentity(self.identity.plan_id, self.identity.revision, "sha256:" + "0" * 64)
        self.assertFalse(self.store.register(wrong_hash, self.payload).accepted)
        self.store.register(self.identity, self.payload)
        self.assertEqual(self.store.get(wrong_hash).code, 4)
        self.assertEqual(self.store.get(MissionPlanIdentity(u(9), 1, self.identity.plan_hash)).code, 3)
        zero = MissionPlanIdentity(ZERO_UUID, 1, self.identity.plan_hash)
        self.assertEqual(self.store.get(zero).code, 1)

    def test_revision_creates_new_record_without_overwriting_old_one(self) -> None:
        self.store.register(self.identity, self.payload)
        next_payload = b'{"schema":"mission-plan","revision":2}'
        next_identity = MissionPlanIdentity(u(1), 2, canonical_sha256(next_payload))
        self.assertTrue(self.store.register(next_identity, next_payload).accepted)
        self.assertEqual(self.store.size, 2)
        self.assertEqual(self.store.get(self.identity).plan.canonical_payload, self.payload)
        self.assertEqual(self.store.get(next_identity).plan.canonical_payload, next_payload)

    def test_fixture_is_typed_and_hash_bound(self) -> None:
        """受控 fixture 必须能通过同一套 typed validator。"""

        fixture_path = Path(__file__).parents[3] / "config/profiles/p1_pc_sil_plan_fixture.json"
        document = json.loads(fixture_path.read_text(encoding="utf-8"))
        validated = validate_plan_document(document)
        self.assertEqual(validated.identity.plan_id, uuid.UUID("00000000-0000-4000-8000-000000000101"))
        self.assertEqual(validated.identity.revision, 1)
        self.assertEqual(validated.identity.plan_hash, canonical_sha256(validated.canonical_payload))
        self.assertEqual([step["step_type"] for step in validated.document["steps"]], [4, 5])

    def test_validator_rejects_hash_tampering_and_unknown_edge(self) -> None:
        """哈希篡改和引用不存在步骤都必须在进入 store 前失败。"""

        fixture_path = Path(__file__).parents[3] / "config/profiles/p1_pc_sil_plan_fixture.json"
        document = json.loads(fixture_path.read_text(encoding="utf-8"))

        wrong_hash = dict(document)
        wrong_hash["plan_hash"] = "sha256:" + "0" * 64
        with self.assertRaises(PlanValidationError):
            validate_plan_document(wrong_hash)

        broken_graph = json.loads(json.dumps(document))
        broken_graph["edges"][0]["to_step_id"] = str(u(0x999))
        with self.assertRaises(PlanValidationError):
            validate_plan_document(broken_graph)

    def test_validator_rejects_ambiguous_branch_trigger(self) -> None:
        """同一步骤同一 trigger 只能有一个后继，避免执行器无确定选择。"""

        fixture_path = Path(__file__).parents[3] / "config/profiles/p1_pc_sil_plan_fixture.json"
        document = json.loads(fixture_path.read_text(encoding="utf-8"))
        ambiguous = json.loads(json.dumps(document))
        ambiguous["edges"].insert(
            1,
            {
                "from_step_id": ambiguous["edges"][0]["from_step_id"],
                "to_step_id": ambiguous["edges"][1]["from_step_id"],
                "trigger": ambiguous["edges"][0]["trigger"],
                "terminal": False,
                "max_visits": 1,
            },
        )
        ambiguous_without_hash = dict(ambiguous)
        ambiguous_without_hash.pop("plan_hash")
        ambiguous["plan_hash"] = canonical_sha256(
            json.dumps(ambiguous_without_hash, sort_keys=True, separators=(",", ":")).encode()
        )
        with self.assertRaises(PlanValidationError):
            validate_plan_document(ambiguous)

    def test_capacity_rejects_new_revision_instead_of_eviction(self) -> None:
        self.store.register(self.identity, self.payload)
        second_payload = b"second"
        self.store.register(MissionPlanIdentity(u(2), 1, canonical_sha256(second_payload)), second_payload)
        third_payload = b"third"
        result = self.store.register(MissionPlanIdentity(u(3), 1, canonical_sha256(third_payload)), third_payload)
        self.assertFalse(result.accepted)
        self.assertEqual((result.domain, result.code), ("COMMON", 3))


if __name__ == "__main__":
    unittest.main()
