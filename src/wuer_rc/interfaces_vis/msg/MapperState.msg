# MapperState.msg — mapper_vision → main_node 状态通知
int8 IDLE       = 0
int8 MAPPING    = 1
int8 CONTROLLED = 2
int8 FINISHED   = 3
int8 RESTARTED  = 4

int8 state
