uint32 VALID_ENABLE=1
uint32 VALID_MODE=2
uint32 VALID_BRUSH_INTENSITY=4
uint32 VALID_SUCTION_INTENSITY=8
uint32 VALID_SPRAY_INTENSITY=16
uint32 VALID_STOP_ON_CAPACITY_FULL=32

uint8 MODE_OFF=0
uint8 MODE_SWEEP=1
uint8 MODE_VACUUM=2
uint8 MODE_SPRAY=3
uint8 MODE_COMBINED=4

uint32 valid_fields
string<=64 device_id
bool enable
uint8 mode
float32 brush_intensity
float32 suction_intensity
float32 spray_intensity
bool stop_on_capacity_full
bool has_target_id
unique_identifier_msgs/UUID target_id
uint64 required_interlock_revision
