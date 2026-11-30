# 任务状态
string state        # IDLE|GROUND_TO_RAMP|CLIMB_UP|ENTER_L1|SERVE|DONE|FAULT
string detail       # 人读描述
string level        # 当前层
int32 step
int32 total_steps
float32 elapsed_sec
bool paused          # 裁判/操作员暂停中（规则 11.4），state 保持当前阶段
