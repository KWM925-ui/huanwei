# 任务图边；terminal=true 时 to_step_id 必须为零 UUID。
uint8 ON_SUCCESS=1
uint8 ON_PARTIAL=2
uint8 ON_FAILURE=3
uint8 ON_CANCELED=4
unique_identifier_msgs/UUID from_step_id
unique_identifier_msgs/UUID to_step_id
uint8 trigger
bool terminal
uint16 max_visits
