uint8 MOTION_UNKNOWN=0
uint8 MOTION_STATIC=1
uint8 MOTION_DYNAMIC=2

uint8 INVALID=0
uint8 VALID=1
uint8 DEGRADED=2

unique_identifier_msgs/UUID track_id
uint8 motion_class
uint32 object_class_id
float32 confidence
bool pose_valid
geometry_msgs/PoseWithCovariance pose
bool twist_valid
geometry_msgs/TwistWithCovariance twist
geometry_msgs/Point32[<=64] footprint_points
builtin_interfaces/Duration track_age
builtin_interfaces/Duration prediction_valid_for
uint8 validity
dg202604_interfaces/ResultCode reason
