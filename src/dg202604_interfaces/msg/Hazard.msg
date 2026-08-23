uint8 TYPE_UNKNOWN=0
uint8 TYPE_BOUNDARY=1
uint8 TYPE_DROPOFF=2
uint8 TYPE_WATER=3
uint8 TYPE_LEAF_PILE=4
uint8 TYPE_NO_GO=5

uint8 GEOMETRY_POINT=1
uint8 GEOMETRY_POLYLINE=2
uint8 GEOMETRY_POLYGON=3

uint8 SEVERITY_INFO=0
uint8 SEVERITY_CAUTION=1
uint8 SEVERITY_DANGER=2
uint8 SEVERITY_CRITICAL=3

uint8 ACTION_NONE=0
uint8 ACTION_SLOW=1
uint8 ACTION_STOP=2
uint8 ACTION_AVOID=3
uint8 ACTION_NO_CLEANING=4

uint8 INVALID=0
uint8 VALID=1
uint8 DEGRADED=2

unique_identifier_msgs/UUID hazard_id
uint8 hazard_type
uint8 geometry_kind
geometry_msgs/Point32[<=128] geometry_points
uint8 severity
float32 confidence
builtin_interfaces/Duration data_age
uint8 recommended_action
uint8 validity
dg202604_interfaces/ResultCode reason
