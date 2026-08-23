uint8 INVALID=0
uint8 VALID=1
uint8 DEGRADED=2

unique_identifier_msgs/UUID observation_id
bool has_track_id
unique_identifier_msgs/UUID track_id
uint32 class_id
float32 score
vision_msgs/BoundingBox2D bbox_2d
bool has_position_sensor
geometry_msgs/Point position_sensor
float64[9] position_covariance
uint8 validity
dg202604_interfaces/ResultCode reason
