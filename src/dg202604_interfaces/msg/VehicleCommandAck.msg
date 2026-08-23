uint8 ACCEPTED=1
uint8 REJECTED=2
uint8 EXPIRED=3
uint8 APPLIED=4
uint8 SUPERSEDED=5

dg202604_interfaces/MessageContext context
builtin_interfaces/Time stamp
unique_identifier_msgs/UUID command_id
unique_identifier_msgs/UUID origin_command_id
unique_identifier_msgs/UUID backend_session_id
uint8 ack_status
uint64 vehicle_state_sequence
dg202604_interfaces/ResultStatus status
