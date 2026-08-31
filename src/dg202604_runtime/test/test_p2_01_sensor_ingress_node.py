"""P2-01 ROS 适配器的锁边界回归测试。"""

from __future__ import annotations

from dg202604_runtime.core.sensor_ingress import (
    AssociationDecision,
    AssociationStatus,
)
from dg202604_runtime.nodes.sensor_ingress import RegisteredPointCloudIngress


class _TrackingLock:
    """只验证回调边界，不替代生产环境的 threading.RLock。"""

    def __init__(self) -> None:
        self.depth = 0

    def __enter__(self):
        self.depth += 1
        return self

    def __exit__(self, _exc_type, _exc_value, _traceback) -> None:
        self.depth -= 1


class _AcceptingAssociation:
    def validate_for_use(self, sample, *, now_source_ns: int, now_steady_ns: int):
        del now_source_ns, now_steady_ns
        return AssociationDecision(
            AssociationStatus.ACCEPTED,
            "fixture accepted",
            sample,
        )


def test_dispatch_delivers_sample_while_association_lock_is_held() -> None:
    """session 轮换不能插在消费前校验和消费者入队之间。"""

    ingress = object.__new__(RegisteredPointCloudIngress)
    lock = _TrackingLock()
    delivered_lock_depth: list[int] = []
    ingress._lock = lock
    ingress._association = _AcceptingAssociation()
    ingress._on_sample = lambda _sample: delivered_lock_depth.append(lock.depth)
    ingress._on_rejection = None

    RegisteredPointCloudIngress._dispatch(
        ingress,
        AssociationDecision(AssociationStatus.ACCEPTED, "fixture paired", object()),
        now_source_ns=10,
        now_steady_ns=20,
    )

    assert delivered_lock_depth == [1]
    assert lock.depth == 0
