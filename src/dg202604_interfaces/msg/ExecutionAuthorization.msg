uint8 MODE_AUTONOMOUS=1
uint8 MODE_TELEOP=2
uint8 MODE_TEST=3

dg202604_interfaces/LeaseMetadata lease
unique_identifier_msgs/UUID mission_id
uint8 mode
string<=64[<=16] allowed_sources
