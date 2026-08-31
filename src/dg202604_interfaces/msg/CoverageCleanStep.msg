# 区域覆盖清扫步骤；区域几何由已登记地图/区域资源引用提供。
string<=64 area_id
uint64 area_revision
string<=64 coverage_policy_id
uint8 CLEANING_MODE_DRY=1
uint8 CLEANING_MODE_WET=2
uint8 cleaning_mode
float32 target_coverage_ratio
