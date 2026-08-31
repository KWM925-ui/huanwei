"""P1-05 安装态 ROS2 authority / Lifecycle / wire smoke。

脚本只启动进程内节点对象，不接触车辆或作业 backend；它验证服务和任务 topic 的
类型、Lifecycle 配置/激活、无 readiness 时默认拒绝 START，以及输出边界不包含车辆
或作业命令 topic。"""

from __future__ import annotations

import uuid

import rclpy
from dg202604_interfaces.srv import MissionControl
from rclpy.parameter import Parameter

from dg202604_runtime.nodes.mission_supervisor import MissionSupervisorNode


def main() -> int:
    rclpy.init()
    node = MissionSupervisorNode()
    try:
        node.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        assert str(node.trigger_configure()).endswith("SUCCESS")
        assert str(node.trigger_activate()).endswith("SUCCESS")
        services = dict(node.get_service_names_and_types())
        topics = dict(node.get_topic_names_and_types())
        assert services["/mission/control"] == ["dg202604_interfaces/srv/MissionControl"]
        assert topics["/mission/state"] == ["dg202604_interfaces/msg/MissionState"]
        assert topics["/mission/execution_authorization"] == [
            "dg202604_interfaces/msg/ExecutionAuthorization"
        ]
        assert not any("/vehicle/command" in name or "/work/command" in name for name in topics)

        request = MissionControl.Request()
        response = MissionControl.Response()
        request.request.request_id.uuid = list(uuid.UUID(int=1).bytes)
        request.request.context.source = "operator_gateway"
        request.request.subject_id = "operator-1"
        request.request.authz_context_id = "authz-1"
        request.intent = MissionControl.Request.START
        node._on_control(request, response)
        assert not response.accepted
        assert response.status.code.domain == "COMMON"
        assert response.status.code.code == 2
        assert response.state.state == 0
        print("mission_control_service_type=PASS")
        print("mission_state_authority=PASS")
        print("execution_authorization_authority=PASS")
        print("vehicle_work_command_boundary=PASS")
        print("lifecycle_configure_activate=PASS")
        print("not_ready_start_rejected=PASS")
        print("wire_lifecycle_authority_smoke=PASS")
        return 0
    finally:
        try:
            node.trigger_deactivate()
            node.trigger_cleanup()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
