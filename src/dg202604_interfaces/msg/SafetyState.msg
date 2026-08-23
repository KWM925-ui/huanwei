uint8 UNKNOWN=0
uint8 OK=1
uint8 LIMITED=2
uint8 STOP_REQUIRED=3
uint8 ESTOP_LATCHED=4

std_msgs/Header header
dg202604_interfaces/MessageContext context
uint64 safety_revision
uint8 state
bool vehicle_stopped
bool work_device_safe
bool physical_estop_active
dg202604_interfaces/FaultState[<=32] faults
dg202604_interfaces/ResultStatus status
