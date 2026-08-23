uint8 RUNTIME_UNKNOWN=0
uint8 RUNTIME_FLOAT32=1
uint8 RUNTIME_QUANTIZED_INT8=2
uint8 RUNTIME_MIXED_PRECISION=3
uint8 RUNTIME_OTHER=4

uint8 INVALID=0
uint8 VALID=1
uint8 DEGRADED=2

std_msgs/Header header
dg202604_interfaces/MessageContext context
unique_identifier_msgs/UUID batch_id
unique_identifier_msgs/UUID source_sample_id
string<=64 model_id
string<=32 model_version
string<=128 model_artifact_hash
string<=32 label_set_version
string<=32 preprocessing_version
uint8 runtime_mode
dg202604_interfaces/TimeQuality time_quality
builtin_interfaces/Duration processing_duration
uint8 validity
dg202604_interfaces/Detection[<=256] detections
dg202604_interfaces/ResultStatus status
