uint8 INVALID=0
uint8 VALID=1
uint8 DEGRADED=2

std_msgs/Header header
dg202604_interfaces/MessageContext context
bool has_map
dg202604_interfaces/MapRef map
dg202604_interfaces/TimeQuality time_quality
uint8 validity
dg202604_interfaces/Hazard[<=128] hazards
dg202604_interfaces/ResultStatus status
