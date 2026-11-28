# FromSTM32.msg — 上行帧 (STM32 → 上),13 字节
# action_success  动作完成标志 (0=无, 1=完成,语义由 mapper 自记当前等什么)
# time            echo 下行 time,bridge 用于 RTT

int8 action_success
float64 time
