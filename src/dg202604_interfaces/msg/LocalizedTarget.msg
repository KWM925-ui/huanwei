uint8 METHOD_UNKNOWN=0
uint8 METHOD_DEPTH=1
uint8 METHOD_POINT_CLOUD=2
uint8 METHOD_GROUND_PLANE=3
uint8 METHOD_MULTI_VIEW=4

uint8 UNLOCALIZED=0
uint8 VALID=1
uint8 STALE=2
uint8 OUT_OF_MAP=3

unique_identifier_msgs/UUID observation_id
bool has_track_id
unique_identifier_msgs/UUID track_id
uint32 class_id
float32 score
bool has_pose
geometry_msgs/PoseWithCovariance pose
uint8 localization_method
builtin_interfaces/Time tf_query_stamp
bool time_aligned
builtin_interfaces/Duration data_age
uint8 state
dg202604_interfaces/ResultCode reason
