uint32 VALID_LONGITUDINAL_MODE=1
uint32 VALID_TARGET_SPEED=2
uint32 VALID_TARGET_ACCELERATION=4
uint32 VALID_ACCELERATION_LIMIT=8
uint32 VALID_DECELERATION_LIMIT=16
uint32 VALID_FRONT_WHEEL_ANGLE=32
uint32 VALID_FRONT_WHEEL_ANGLE_RATE_LIMIT=64
uint32 VALID_GEAR=128
uint32 VALID_STOP_MODE=256

uint8 LONGITUDINAL_SPEED=1
uint8 LONGITUDINAL_ACCELERATION=2
uint8 LONGITUDINAL_STOP=3

uint8 GEAR_UNKNOWN=0
uint8 GEAR_PARK=1
uint8 GEAR_NEUTRAL=2
uint8 GEAR_DRIVE=3
uint8 GEAR_REVERSE=4

uint8 STOP_COAST=0
uint8 STOP_HOLD=1
uint8 STOP_CONTROLLED_BRAKE=2
uint8 STOP_MAX_AVAILABLE_BRAKE=3

uint32 valid_fields
uint8 longitudinal_mode
float32 target_speed_mps
float32 target_acceleration_mps2
float32 acceleration_limit_mps2
float32 deceleration_limit_mps2
float32 front_wheel_angle_rad
float32 front_wheel_angle_rate_limit_radps
uint8 gear
uint8 stop_mode
