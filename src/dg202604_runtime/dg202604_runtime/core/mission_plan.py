"""不可变任务计划存储的纯 Python 核心。

这里不导入 ROS 2，也不负责自然语言解析或任务执行。上游 validator 先把
typed MissionPlan 校验并序列化成确定性的规范化字节，本模块只负责绑定
``(plan_id, revision, plan_hash)``、拒绝篡改和提供只读查询。
"""

from __future__ import annotations

import hashlib
import json
import math
import re
import uuid
from dataclasses import dataclass
from typing import Any, Mapping


ZERO_UUID = uuid.UUID(int=0)
_SHA256_PATTERN = re.compile(r"^sha256:[0-9a-f]{64}$")
_MAX_UINT64 = 2**64 - 1
_STEP_TYPES = {
    1: "navigate",
    2: "coverage_clean",
    3: "clean_target",
    4: "wait",
    5: "return_home",
}
_EDGE_TRIGGERS = {1, 2, 3, 4}


@dataclass(frozen=True)
class MissionPlanIdentity:
    """计划引用；同一 revision 的内容不能通过覆盖方式改变。"""

    plan_id: uuid.UUID
    revision: int
    plan_hash: str

    @property
    def valid(self) -> bool:
        """只接受非零身份、正 revision 和规范化 sha256 哈希。"""

        return (
            isinstance(self.plan_id, uuid.UUID)
            and self.plan_id != ZERO_UUID
            and type(self.revision) is int
            and self.revision > 0
            and isinstance(self.plan_hash, str)
            and _SHA256_PATTERN.fullmatch(self.plan_hash) is not None
        )


@dataclass(frozen=True)
class StoredMissionPlan:
    """存储中的只读记录；bytes 本身不可变，避免返回可写内部缓冲区。"""

    identity: MissionPlanIdentity
    canonical_payload: bytes


@dataclass(frozen=True)
class PlanStoreDecision:
    """注册或查询的稳定结果，供 ROS 服务层转换成 ResultStatus。"""

    accepted: bool
    found: bool
    domain: str
    code: int
    detail: str
    plan: StoredMissionPlan | None = None


class PlanValidationError(ValueError):
    """任务计划不满足 typed 契约时抛出的可读错误。"""


@dataclass(frozen=True)
class ValidatedMissionPlan:
    """经过规范化的计划文档及其不可变引用。"""

    identity: MissionPlanIdentity
    canonical_payload: bytes
    document: dict[str, Any]


def validate_plan_document(document: Any) -> ValidatedMissionPlan:
    """校验并规范化一个 JSON 任务计划文档。

    plan_hash 不参与自身的哈希输入；其余字段按固定结构规范化后使用
    canonical JSON 编码。这样不同来源（规则编译器、人工 fixture 或未来模型）
    只要表达同一 typed 计划，就会得到同一引用哈希。
    """

    root = _mapping(document, "计划根节点")
    _exact_keys(
        root,
        {
            "schema_version",
            "plan_id",
            "revision",
            "plan_hash",
            "source_text_hash",
            "map",
            "policy_version",
            "steps",
            "edges",
            "evidence_refs",
        },
        "计划根节点",
    )
    schema = _mapping(root["schema_version"], "schema_version")
    _exact_keys(schema, {"major", "minor", "patch"}, "schema_version")
    normalized_schema = {
        "major": _uint(schema["major"], "schema_version.major", 2**16 - 1),
        "minor": _uint(schema["minor"], "schema_version.minor", 2**16 - 1),
        "patch": _uint(schema["patch"], "schema_version.patch", 2**16 - 1),
    }
    if normalized_schema["major"] != 1:
        raise PlanValidationError("schema_version.major 必须为 1")

    plan_id = _uuid_text(root["plan_id"], "plan_id")
    revision = _uint(root["revision"], "revision", _MAX_UINT64)
    if revision == 0:
        raise PlanValidationError("revision 必须为正整数")
    plan_hash = _hash_text(root["plan_hash"], "plan_hash")
    source_text_hash = _hash_text(root["source_text_hash"], "source_text_hash")
    policy_version = _string(root["policy_version"], "policy_version", 64)
    normalized_map = _validate_map(root["map"])
    normalized_steps = _validate_steps(root["steps"])
    normalized_edges = _validate_edges(
        root["edges"], {step["step_id"] for step in normalized_steps}
    )
    normalized_evidence = _validate_evidence_refs(root["evidence_refs"])

    normalized_without_hash = {
        "schema_version": normalized_schema,
        "plan_id": plan_id,
        "revision": revision,
        "source_text_hash": source_text_hash,
        "map": normalized_map,
        "policy_version": policy_version,
        "steps": normalized_steps,
        "edges": normalized_edges,
        "evidence_refs": normalized_evidence,
    }
    canonical_payload = _canonical_json(normalized_without_hash)
    if canonical_sha256(canonical_payload) != plan_hash:
        raise PlanValidationError("plan_hash 与规范化计划内容不一致")
    return ValidatedMissionPlan(
        MissionPlanIdentity(uuid.UUID(plan_id), revision, plan_hash),
        canonical_payload,
        {**normalized_without_hash, "plan_hash": plan_hash},
    )


def _mapping(value: Any, label: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise PlanValidationError(f"{label} 必须是对象")
    return value


def _exact_keys(value: Mapping[str, Any], expected: set[str], label: str) -> None:
    actual = set(value)
    if actual != expected:
        missing = sorted(expected - actual)
        extra = sorted(actual - expected)
        raise PlanValidationError(f"{label} 字段不匹配: 缺少={missing}, 多余={extra}")


def _string(value: Any, label: str, maximum: int, *, required: bool = True) -> str:
    if not isinstance(value, str) or len(value) > maximum or value != value.strip():
        raise PlanValidationError(f"{label} 必须是长度不超过 {maximum} 的去首尾空格字符串")
    if required and not value:
        raise PlanValidationError(f"{label} 不能为空")
    return value


def _uuid_text(value: Any, label: str, *, allow_zero: bool = False) -> str:
    if not isinstance(value, str):
        raise PlanValidationError(f"{label} 必须是 UUID 字符串")
    try:
        parsed = uuid.UUID(value)
    except (ValueError, AttributeError, TypeError) as exc:
        raise PlanValidationError(f"{label} 不是有效 UUID") from exc
    if not allow_zero and parsed == ZERO_UUID:
        raise PlanValidationError(f"{label} 不能是零 UUID")
    return str(parsed)


def _hash_text(value: Any, label: str) -> str:
    if not isinstance(value, str) or _SHA256_PATTERN.fullmatch(value) is None:
        raise PlanValidationError(f"{label} 必须是 sha256:<64 位小写十六进制>")
    return value


def _uint(value: Any, label: str, maximum: int) -> int:
    if type(value) is not int or value < 0 or value > maximum:
        raise PlanValidationError(f"{label} 必须是 0 到 {maximum} 的整数")
    return value


def _positive_uint(value: Any, label: str, maximum: int) -> int:
    number = _uint(value, label, maximum)
    if number == 0:
        raise PlanValidationError(f"{label} 必须为正整数")
    return number


def _enum(value: Any, label: str, allowed: set[int]) -> int:
    if type(value) is not int or value not in allowed:
        raise PlanValidationError(f"{label} 不在允许的枚举值内")
    return value


def _finite_float(
    value: Any,
    label: str,
    *,
    minimum: float | None = None,
    maximum: float | None = None,
) -> float:
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(float(value))
    ):
        raise PlanValidationError(f"{label} 必须是有限数字")
    number = float(value)
    if minimum is not None and number < minimum:
        raise PlanValidationError(f"{label} 不能小于 {minimum}")
    if maximum is not None and number > maximum:
        raise PlanValidationError(f"{label} 不能大于 {maximum}")
    return number


def _validate_map(value: Any) -> dict[str, Any]:
    mapping = _mapping(value, "map")
    _exact_keys(mapping, {"map_id", "revision", "frame_id", "artifact_hash"}, "map")
    return {
        "map_id": _uuid_text(mapping["map_id"], "map.map_id"),
        "revision": _positive_uint(mapping["revision"], "map.revision", _MAX_UINT64),
        "frame_id": _string(mapping["frame_id"], "map.frame_id", 64),
        "artifact_hash": _hash_text(mapping["artifact_hash"], "map.artifact_hash"),
    }


def _validate_steps(value: Any) -> list[dict[str, Any]]:
    if not isinstance(value, list) or not value or len(value) > 128:
        raise PlanValidationError("steps 必须是 1 到 128 项的数组")
    result: list[dict[str, Any]] = []
    seen_ids: set[str] = set()
    for expected_index, raw in enumerate(value):
        step = _mapping(raw, f"steps[{expected_index}]")
        base_keys = {"step_id", "step_index", "step_type"}
        if not base_keys.issubset(step):
            raise PlanValidationError(f"steps[{expected_index}] 缺少基础字段")
        step_id = _uuid_text(step["step_id"], f"steps[{expected_index}].step_id")
        if step_id in seen_ids:
            raise PlanValidationError(f"step_id 重复: {step_id}")
        seen_ids.add(step_id)
        index = _uint(step["step_index"], f"steps[{expected_index}].step_index", 2**32 - 1)
        if index != expected_index:
            raise PlanValidationError("step_index 必须从 0 连续递增")
        step_type = _uint(step["step_type"], f"steps[{expected_index}].step_type", 255)
        if step_type not in _STEP_TYPES:
            raise PlanValidationError(f"steps[{expected_index}].step_type 未知")
        variant = _STEP_TYPES[step_type]
        expected_keys = base_keys | {variant}
        _exact_keys(step, expected_keys, f"steps[{expected_index}]")
        result.append(
            {
                "step_id": step_id,
                "step_index": index,
                "step_type": step_type,
                variant: _validate_step_variant(step[variant], variant, expected_index),
            }
        )
    return result


def _validate_step_variant(value: Any, variant: str, index: int) -> dict[str, Any]:
    mapping = _mapping(value, f"steps[{index}].{variant}")
    if variant == "navigate":
        _exact_keys(
            mapping,
            {
                "target_pose",
                "has_named_location",
                "named_location",
                "position_tolerance_m",
                "yaw_tolerance_rad",
                "unreachable_policy",
                "strategy_id",
            },
            f"steps[{index}].navigate",
        )
        return {
            "target_pose": _validate_pose(mapping["target_pose"], index),
            "has_named_location": _bool(
                mapping["has_named_location"],
                f"steps[{index}].navigate.has_named_location",
            ),
            "named_location": _string(
                mapping["named_location"],
                f"steps[{index}].navigate.named_location",
                64,
                required=False,
            ),
            "position_tolerance_m": _finite_float(
                mapping["position_tolerance_m"],
                f"steps[{index}].navigate.position_tolerance_m",
                minimum=0.0,
            ),
            "yaw_tolerance_rad": _finite_float(
                mapping["yaw_tolerance_rad"],
                f"steps[{index}].navigate.yaw_tolerance_rad",
                minimum=0.0,
            ),
            "unreachable_policy": _enum(
                mapping["unreachable_policy"],
                f"steps[{index}].navigate.unreachable_policy",
                {1, 2, 3},
            ),
            "strategy_id": _string(
                mapping["strategy_id"],
                f"steps[{index}].navigate.strategy_id",
                64,
            ),
        }
    if variant == "coverage_clean":
        _exact_keys(
            mapping,
            {
                "area_id",
                "area_revision",
                "coverage_policy_id",
                "cleaning_mode",
                "target_coverage_ratio",
            },
            f"steps[{index}].coverage_clean",
        )
        return {
            "area_id": _string(mapping["area_id"], f"steps[{index}].coverage_clean.area_id", 64),
            "area_revision": _positive_uint(
                mapping["area_revision"],
                f"steps[{index}].coverage_clean.area_revision",
                _MAX_UINT64,
            ),
            "coverage_policy_id": _string(
                mapping["coverage_policy_id"],
                f"steps[{index}].coverage_clean.coverage_policy_id",
                64,
            ),
            "cleaning_mode": _enum(
                mapping["cleaning_mode"],
                f"steps[{index}].coverage_clean.cleaning_mode",
                {1, 2},
            ),
            "target_coverage_ratio": _finite_float(
                mapping["target_coverage_ratio"],
                f"steps[{index}].coverage_clean.target_coverage_ratio",
                minimum=0.0,
                maximum=1.0,
            ),
        }
    if variant == "clean_target":
        _exact_keys(
            mapping,
            {"target_id", "approach_policy_id", "verification_policy_id", "max_retries"},
            f"steps[{index}].clean_target",
        )
        return {
            "target_id": _uuid_text(mapping["target_id"], f"steps[{index}].clean_target.target_id"),
            "approach_policy_id": _string(
                mapping["approach_policy_id"],
                f"steps[{index}].clean_target.approach_policy_id",
                64,
            ),
            "verification_policy_id": _string(
                mapping["verification_policy_id"],
                f"steps[{index}].verification_policy_id",
                64,
            ),
            "max_retries": _uint(mapping["max_retries"], f"steps[{index}].max_retries", 255),
        }
    if variant == "wait":
        _exact_keys(mapping, {"condition_type", "timeout", "state_key"}, f"steps[{index}].wait")
        condition_type = _enum(
            mapping["condition_type"],
            f"steps[{index}].wait.condition_type",
            {1, 2},
        )
        timeout = _duration(mapping["timeout"], f"steps[{index}].wait.timeout")
        state_key = _string(
            mapping["state_key"],
            f"steps[{index}].wait.state_key",
            64,
            required=False,
        )
        if condition_type == 2 and not state_key:
            raise PlanValidationError(f"steps[{index}].wait.state_key 不能为空")
        if timeout["sec"] == 0 and timeout["nanosec"] == 0:
            raise PlanValidationError(f"steps[{index}].wait.timeout 必须为正")
        return {"condition_type": condition_type, "timeout": timeout, "state_key": state_key}
    _exact_keys(mapping, {"home_id", "failure_policy_id"}, f"steps[{index}].return_home")
    return {
        "home_id": _string(mapping["home_id"], f"steps[{index}].return_home.home_id", 64),
        "failure_policy_id": _string(
            mapping["failure_policy_id"],
            f"steps[{index}].return_home.failure_policy_id",
            64,
        ),
    }


def _validate_pose(value: Any, index: int) -> dict[str, Any]:
    pose = _mapping(value, f"steps[{index}].navigate.target_pose")
    _exact_keys(
        pose,
        {"frame_id", "position", "orientation"},
        f"steps[{index}].navigate.target_pose",
    )
    position = _mapping(pose["position"], f"steps[{index}].navigate.target_pose.position")
    orientation = _mapping(pose["orientation"], f"steps[{index}].navigate.target_pose.orientation")
    _exact_keys(position, {"x", "y", "z"}, "target_pose.position")
    _exact_keys(orientation, {"x", "y", "z", "w"}, "target_pose.orientation")
    return {
        "frame_id": _string(pose["frame_id"], "target_pose.frame_id", 64),
        "position": {
            axis: _finite_float(position[axis], f"target_pose.position.{axis}")
            for axis in ("x", "y", "z")
        },
        "orientation": {
            axis: _finite_float(orientation[axis], f"target_pose.orientation.{axis}")
            for axis in ("x", "y", "z", "w")
        },
    }


def _validate_edges(value: Any, step_ids: set[str]) -> list[dict[str, Any]]:
    if not isinstance(value, list) or len(value) > 256:
        raise PlanValidationError("edges 必须是不超过 256 项的数组")
    result = []
    seen: set[tuple[str, str, int, bool]] = set()
    branch_seen: set[tuple[str, int]] = set()
    for index, raw in enumerate(value):
        edge = _mapping(raw, f"edges[{index}]")
        _exact_keys(
            edge,
            {"from_step_id", "to_step_id", "trigger", "terminal", "max_visits"},
            f"edges[{index}]",
        )
        from_id = _uuid_text(edge["from_step_id"], f"edges[{index}].from_step_id")
        terminal = _bool(edge["terminal"], f"edges[{index}].terminal")
        to_id = _uuid_text(edge["to_step_id"], f"edges[{index}].to_step_id", allow_zero=terminal)
        if from_id not in step_ids or (not terminal and to_id not in step_ids):
            raise PlanValidationError(f"edges[{index}] 引用了不存在的步骤")
        if terminal and to_id != str(ZERO_UUID):
            raise PlanValidationError("terminal 边的 to_step_id 必须为零 UUID")
        trigger = _enum(edge["trigger"], f"edges[{index}].trigger", _EDGE_TRIGGERS)
        max_visits = _positive_uint(edge["max_visits"], f"edges[{index}].max_visits", 2**16 - 1)
        key = (from_id, to_id, trigger, terminal)
        if key in seen:
            raise PlanValidationError(f"edges[{index}] 重复")
        branch_key = (from_id, trigger)
        if branch_key in branch_seen:
            raise PlanValidationError(
                f"edges[{index}] 与同一步骤同一 trigger 的分支不唯一"
            )
        seen.add(key)
        branch_seen.add(branch_key)
        result.append(
            {
                "from_step_id": from_id,
                "to_step_id": to_id,
                "trigger": trigger,
                "terminal": terminal,
                "max_visits": max_visits,
            }
        )
    return result


def _validate_evidence_refs(value: Any) -> list[dict[str, Any]]:
    if not isinstance(value, list) or len(value) > 16:
        raise PlanValidationError("evidence_refs 必须是不超过 16 项的数组")
    result = []
    seen: set[str] = set()
    for index, raw in enumerate(value):
        ref = _mapping(raw, f"evidence_refs[{index}]")
        _exact_keys(
            ref,
            {"evidence_id", "test_id", "artifact_kind", "uri", "sha256"},
            f"evidence_refs[{index}]",
        )
        evidence_id = _uuid_text(ref["evidence_id"], f"evidence_refs[{index}].evidence_id")
        if evidence_id in seen:
            raise PlanValidationError(f"evidence_id 重复: {evidence_id}")
        seen.add(evidence_id)
        sha256 = _string(ref["sha256"], f"evidence_refs[{index}].sha256", 128, required=False)
        if sha256 and _SHA256_PATTERN.fullmatch(sha256) is None:
            raise PlanValidationError(f"evidence_refs[{index}].sha256 格式无效")
        result.append(
            {
                "evidence_id": evidence_id,
                "test_id": _string(ref["test_id"], f"evidence_refs[{index}].test_id", 64),
                "artifact_kind": _string(
                    ref["artifact_kind"],
                    f"evidence_refs[{index}].artifact_kind",
                    64,
                ),
                "uri": _string(ref["uri"], f"evidence_refs[{index}].uri", 256),
                "sha256": sha256,
            }
        )
    return result


def _bool(value: Any, label: str) -> bool:
    if type(value) is not bool:
        raise PlanValidationError(f"{label} 必须是布尔值")
    return value


def _duration(value: Any, label: str) -> dict[str, int]:
    mapping = _mapping(value, label)
    _exact_keys(mapping, {"sec", "nanosec"}, label)
    sec = _uint(mapping["sec"], f"{label}.sec", 2**31 - 1)
    nanosec = _uint(mapping["nanosec"], f"{label}.nanosec", 999_999_999)
    return {"sec": sec, "nanosec": nanosec}


def _canonical_json(value: Any) -> bytes:
    try:
        return json.dumps(
            value,
            ensure_ascii=True,
            sort_keys=True,
            separators=(",", ":"),
            allow_nan=False,
        ).encode("ascii")
    except (TypeError, ValueError) as exc:
        raise PlanValidationError(f"计划无法规范化为 JSON: {exc}") from exc


class MissionPlanStoreCore:
    """保存已经校验的计划，并提供幂等注册和只读查询。

    该核心没有 update/delete 方法。计划编辑必须在上游生成新的 revision，
    因而旧任务引用始终可以按原 hash 复现。
    """

    def __init__(self, *, capacity: int = 128) -> None:
        if type(capacity) is not int or capacity <= 0:
            raise ValueError("capacity must be a positive integer")
        self._capacity = capacity
        self._plans: dict[tuple[uuid.UUID, int], StoredMissionPlan] = {}

    @property
    def size(self) -> int:
        """返回记录数量；没有暴露内部字典。"""

        return len(self._plans)

    def register(
        self,
        identity: MissionPlanIdentity,
        canonical_payload: bytes,
    ) -> PlanStoreDecision:
        """注册一条已校验计划；相同内容重复注册是幂等成功。"""

        if not identity.valid:
            return _reject("COMMON", 1, "mission plan identity is invalid")
        if not isinstance(canonical_payload, bytes) or not canonical_payload:
            return _reject("COMMON", 1, "canonical plan payload must be non-empty bytes")
        expected_hash = canonical_sha256(canonical_payload)
        if identity.plan_hash != expected_hash:
            return _reject("MISSION", 4, "plan_hash does not match canonical payload")

        key = (identity.plan_id, identity.revision)
        existing = self._plans.get(key)
        if existing is not None:
            if existing.identity == identity and existing.canonical_payload == canonical_payload:
                return PlanStoreDecision(
                    True, True, "COMMON", 0, "plan already registered; idempotent replay", existing
                )
            return _reject("COMMON", 4, "plan revision already exists with different content")
        if len(self._plans) >= self._capacity:
            return _reject("COMMON", 3, "mission plan store capacity is full")

        stored = StoredMissionPlan(identity, canonical_payload)
        self._plans[key] = stored
        return PlanStoreDecision(True, True, "COMMON", 0, "plan registered", stored)

    def get(self, identity: MissionPlanIdentity) -> PlanStoreDecision:
        """按完整引用读取；hash 不匹配不能退化为“找到相近版本”。"""

        if not identity.valid:
            return _reject("COMMON", 1, "mission plan identity is invalid")
        existing = self._plans.get((identity.plan_id, identity.revision))
        if existing is None:
            return PlanStoreDecision(False, False, "MISSION", 3, "mission plan was not found")
        if existing.identity.plan_hash != identity.plan_hash:
            return PlanStoreDecision(False, False, "MISSION", 4, "mission plan hash does not match")
        return PlanStoreDecision(True, True, "COMMON", 0, "mission plan found", existing)


def canonical_sha256(payload: bytes) -> str:
    """计算计划引用使用的规范哈希，不接受隐式字符串编码。"""

    if not isinstance(payload, bytes) or not payload:
        raise ValueError("payload must be non-empty bytes")
    return "sha256:" + hashlib.sha256(payload).hexdigest()


def _reject(domain: str, code: int, detail: str) -> PlanStoreDecision:
    return PlanStoreDecision(False, False, domain, code, detail)
