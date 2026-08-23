uint8 DIRECTION_INGRESS=1
uint8 DIRECTION_EGRESS=2
uint8 DIRECTION_BIDIRECTIONAL=3

uint8 TRANSPORT_DDS=1
uint8 TRANSPORT_VENDOR_ADAPTER=2
uint8 TRANSPORT_SHARED_MEMORY=3

string<=64 binding_id
string<=64 stream_id
uint8 direction
uint8 transport_kind
string<=128 ros_name
string<=128 ros_type
string<=128 type_hash
string<=64 qos_profile_id
bool required
bool safety_critical
