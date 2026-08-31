# 等待步骤只允许登记的时间或状态条件，禁止任意表达式。
uint8 CONDITION_TIME=1
uint8 CONDITION_STATE=2
uint8 condition_type
builtin_interfaces/Duration timeout
string<=64 state_key
