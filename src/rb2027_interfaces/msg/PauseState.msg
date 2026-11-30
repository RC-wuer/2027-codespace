# 裁判/操作员暂停状态（规则 11.4）
bool paused
string reason
float32 elapsed_sec          # 已暂停时长
float32 hold_remaining_sec   # 强制重试最短停留的剩余时间（规则 5.3.3），0=可恢复
