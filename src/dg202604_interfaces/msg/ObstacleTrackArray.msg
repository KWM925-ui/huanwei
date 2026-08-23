uint8 INVALID=0
uint8 VALID=1
uint8 DEGRADED=2

std_msgs/Header header
dg202604_interfaces/MessageContext context
dg202604_interfaces/TimeQuality time_quality
builtin_interfaces/Duration data_age
uint8 validity
dg202604_interfaces/ObstacleTrack[<=256] tracks
dg202604_interfaces/ResultStatus status
