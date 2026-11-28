# ToSTM32.msg — 下行帧 (上 → STM32),33 字节
# linear_x/y/z, angular_z 速度命令 (mapper 当前 mode 选 nav2 或 simple_movement)
# light_color             灯条颜色 (light 插件控制)
# arm_action / move_z     mapper 动作触发
# connect_r1 / climb_r1   特殊动作触发
# time                    RTT 戳
# linear_z                视觉上下归中的 z 速度 (VISION 通道时生效)

float32 linear_x
float32 linear_y
float32 angular_z
int8 light_color
int8 arm_action
int8 move_z
bool connect_r1
bool climb_r1
float64 time
float32 linear_z
