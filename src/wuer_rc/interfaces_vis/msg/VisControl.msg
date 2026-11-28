# VisControl.msg
# cmd_vel 通道选择: 0=nav2, 1=simple_movement, 2=stop (强制零速度)
int8 cmd_vel_channel

# mapper_vision → 下位机 动作指令
int8 arm_action     # 1=拿取高200 2=拿取低200 3=拿取高400 4=抓取武器 5=放置方块
int8 move_z         # 1=上台阶 2=下台阶

# 特殊动作触发
bool connect_r1
bool climb_r1
