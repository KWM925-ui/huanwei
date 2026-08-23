uint8 MODALITY_UNKNOWN=0
uint8 MODALITY_RGB=1
uint8 MODALITY_DEPTH=2
uint8 MODALITY_IR=3
uint8 MODALITY_THERMAL=4

uint8 modality
uint32 width
uint32 height
string<=32 encoding
bool rectified
bool camera_info_required
float32 min_rate_hz
float32 max_rate_hz
