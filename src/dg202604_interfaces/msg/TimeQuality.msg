uint8 CLOCK_UNKNOWN=0
uint8 CLOCK_SIM_TIME=1
uint8 CLOCK_SYSTEM_TIME=2
uint8 CLOCK_DEVICE_TIME=3

uint8 SYNC_UNKNOWN=0
uint8 SYNC_SYNCED=1
uint8 SYNC_DEGRADED=2
uint8 SYNC_UNSYNCED=3

bool source_stamp_valid
uint8 clock_domain
uint8 sync_state
bool has_estimated_offset
builtin_interfaces/Duration estimated_offset
bool has_uncertainty
builtin_interfaces/Duration uncertainty
bool receive_stamp_valid
builtin_interfaces/Time receive_stamp
