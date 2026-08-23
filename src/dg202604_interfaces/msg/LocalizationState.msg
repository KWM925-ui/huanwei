uint8 STATE_UNINITIALIZED=0
uint8 STATE_LOCALIZING=1
uint8 STATE_TRACKING=2
uint8 STATE_RELOCALIZING=3
uint8 STATE_LOST=4

uint8 QUALITY_UNKNOWN=0
uint8 QUALITY_GOOD=1
uint8 QUALITY_DEGRADED=2
uint8 QUALITY_LOST=3

std_msgs/Header header
dg202604_interfaces/MessageContext context
dg202604_interfaces/MapRef map
string<=64 child_frame_id
bool pose_valid
geometry_msgs/PoseWithCovariance pose
uint8 state
uint8 quality
float32 quality_score
builtin_interfaces/Duration data_age
dg202604_interfaces/TimeQuality time_quality
string<=64 algorithm_version
string<=128 config_hash
dg202604_interfaces/ResultStatus status
