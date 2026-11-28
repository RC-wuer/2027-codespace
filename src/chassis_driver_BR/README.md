# chassis_driver_BR

BR 2027 麦轮底盘上位机驱动（ROS 2 Humble / Ubuntu 22.04）。

把 `/cmd_vel` 转成 BR 固件认的 **10 字节速度帧**，经 **USB CDC** 下发给底盘板；同时解析板子回的 **5 字节应答**，
把链路状态发到 `/diagnostics`，便于现场判断「帧到底有没有被收到」。

> 与 `chassispack/pc_chassis_driver`（R1_DY 那套）的关系：**帧的字节布局完全一样**（`AA 55` + 3 个 `int16` 小端 + `0D 0A`），
> 差别只在**缩放系数与限幅**，以及 R1 那套有 55 字节反馈/舵向解算，BR 底盘是麦轮 + 3508，没有这些。

本工作区接入说明（2026-11-24）：统一入口为 `ros2 launch robocon_bringup chassis.launch.py`，参数加载本包 `config/chassis_driver.yaml`，可用 `chassis_params:=...` 替换；device/dry_run/swap_xy/invert_x/y/z 只在显式传入时覆盖 YAML。使用根目录 `tools/robocon build/check/test`。C++ 应答尾已按本说明及 Python 探针统一为 `0A 0D`，协议测试不访问硬件。

以下固件文件/行号为原输入提供的说明，本工作区未包含所引述固件，尚未实车确认。这里的烧录、运动及串口探针命令不是已执行结果。旧 R1 驱动已从本工作区移除；新开发路线见根目录 docs/br_transition.md。

---

## 1. 硬件接口

| 项目 | 值 |
| --- | --- |
| 物理接口 | 底盘板 `USB_HS`（CDC 虚拟串口，不是板上的 UART7 排针） |
| USB VID / PID | `0x0483` / `0x5740`（`usbd_desc.c`：`USBD_VID 1155`、`USBD_PID_HS 22336`） |
| 设备名 | Linux 下 `/dev/ttyACM0`（板子复位/重新插拔可能变 `ttyACM1`，用 `ls /dev/ttyACM*` 确认） |
| 波特率 | **对 USB CDC 无意义**（参数保留只是为了用 USB-转串口小板接 UART 的场合） |
| 串口格式 | 8N1；节点内部 `cfmakeraw`，`VMIN=0, VTIME=0`，非阻塞读 |
| 缓冲 | 固件侧 `APP_RX_DATA_SIZE` / `APP_TX_DATA_SIZE` 均为 2048 B |

板子上电后 USB 需要 1 秒左右枚举；节点先启动也没关系，它会每秒重试打开设备。

---

## 2. 帧格式（务必按这个发，固件只认这一个）

### 2.1 下发：速度帧，固定 10 字节

| 偏移 | 长度 | 内容 | 说明 |
| --- | --- | --- | --- |
| 0 | 1 | `0xAA` | 帧头 1 |
| 1 | 1 | `0x55` | 帧头 2 |
| 2 | 2 | `int16` 小端 | 速度通道 1 × 1000（节点里对应 `linear.x`） |
| 4 | 2 | `int16` 小端 | 速度通道 2 × 1000（节点里对应 `linear.y`） |
| 6 | 2 | `int16` 小端 | 角速度 × 1000（节点里对应 `angular.z`） |
| 8 | 1 | `0x0D` | 帧尾 1 |
| 9 | 1 | `0x0A` | 帧尾 2 |

- **长度必须恰好 10**：固件 `User/uart7_protocol_receive.c:82 uart7_parse_frame()` 的判断是
  `len == 10 && data[0] == 0xAA && data[1] == 0x55`，多一个字节、少一个字节都整帧丢弃，而且**不回复、不报错**。
- 帧尾是固定 `0D 0A`，**不是校验和**，没有 CRC。
- 数值 = 物理量 × 1000（固件 `pcctrl.vx = raw / 1000.0f`）。所以 `0.3 m/s` → `300` → `2C 01`。

例子（`xxd` 视角）：

```
cmd_vel.linear.x = +0.3      →  AA 55 2C 01 00 00 00 00 0D 0A
cmd_vel.linear.y = +0.2      →  AA 55 00 00 C8 00 00 00 0D 0A
cmd_vel.angular.z = -1.0     →  AA 55 00 00 00 00 18 FC 0D 0A
```

### 2.2 上行：应答帧，固定 5 字节

| 偏移 | 长度 | 内容 | 说明 |
| --- | --- | --- | --- |
| 0 | 1 | `0x55` | 应答头 1 |
| 1 | 1 | `0xAA` | 应答头 2（注意与下发的 `AA 55` 相反） |
| 2 | 1 | `action_success` | 固件里 `uart7_set_action_success()` 无人调用，**当前恒为 0** |
| 3 | 1 | `0x0A` | 尾 |
| 4 | 1 | `0x0D` | 尾 |

**每收到一帧合法速度帧就回一帧应答**。因此「有应答」= 「固件确实解析到了你的 10 字节帧」，
但**不代表底盘会动**：`RUN_MODE` 不是 `MODE_PC` 时，帧照样被解析、照样应答，底盘不动。

应答无队列：固件用 `CDC_Transmit_HS`，上一帧没发完（`TxState != 0`）时返回 `USBD_BUSY` 并丢弃本次应答，
所以上位机侧看到少量丢应答是正常的，不要拿它做严格计数器。

---

## 3. 缩放、限幅与内部轴向（上车前必须读）

### 3.1 缩放链

```
ROS /cmd_vel (m/s, rad/s)
   └─ 节点限幅 max_linear_x/y、max_angular_z
        └─ ×1000 → int16 → 10 字节帧
             └─ 固件 usb_vx_callback (User/usb_c.c:18)
                  ├─ 报文通道1 × 200 → Chassis_Data_Receive.vy
                  ├─ 报文通道2 × (−200) → Chassis_Data_Receive.vx
                  └─ 报文通道3 × 80  → Chassis_Data_Receive.vw
                       └─ chassis_move.c:117-119 val_limit(..., 300)
                            └─ 麦轮解算 → CAN1 → 4× DJI 3508
```

- 内部单位被夹到 **±300**：
  - 线速度：`300 / 200 = 1.5 m/s`
  - 角速度：`300 / 80 = 3.75 rad/s`
- 所以 `max_linear_x_mps` / `max_linear_y_mps` 默认 `1.5`、`max_angular_z_rps` 默认 `3.75`；
  **超过这个值也不会更快**（固件会夹），节点提前夹住只是让日志和实际一致。
- 遥控满杆是 `800 × 0.4 = 320`，同样撞在 ±300 上，与上位机量程一致。

### 3.2 轴向：`linear.x` ≠ 车头方向

固件 `User/usb_c.c:23-25` 的映射是写死的：

```c
rc_deadband_limit(vx * 200,        Chassis_Data_Receive.vy, 0);   // 帧通道1 → 车体 vy
rc_deadband_limit(vy * (-200),     Chassis_Data_Receive.vx, 0);   // 帧通道2 → 车体 -vx
rc_deadband_limit(vw * 80,         Chassis_Data_Receive.vw, 0);
```

即：**帧通道 1 走横移轴，帧通道 2 取负后走前进轴**。`linear.x` 发正数，车实际是横着走。

节点默认**不做补偿**（原样下发，和队友原来的 `serial_twist_node.cpp` 行为一致）。上车标定流程：

1. 底盘架空（轮子离地），`ros2 topic pub -r 10 /cmd_vel ... linear.x: 0.1`，看哪几个轮子转。
2. 若「发 x 却横移」→ 设 `swap_xy:=true`。
3. 若「发 x 却后退」→ 设 `invert_x:=true`；y、z 同理（`invert_y`、`invert_z`）。
4. 方向对了再把车放地上，从 `0.1 m/s` 起试。

> 不要为了改方向去改帧格式或改固件里的映射——四个参数就够了，改固件会让遥控和上位机两套逻辑打架。

---

## 4. 前提：固件必须处于 `MODE_PC`

`APP/chassis.c:25-28`：

```c
#define MODE_RC    0
#define MODE_AUTO  1
#define MODE_PC    2
#define RUN_MODE   MODE_RC     // 👈 只有这一行等于 MODE_PC 时，上位机速度才会进底盘
```

- `MODE_RC`：只认遥控器，上位机帧被解析、有应答，但**速度被丢弃**。
- `MODE_AUTO`：`chassis.c:329-337` 把 `vx/vy/vw` 固定写 0，底盘不动（适合静置调收帧）。
- `MODE_PC`：`chassis.c:318-327` 采用 `Chassis_Data_Receive`，并且 **100 ms 没有新帧就清零**（所以节点 50 Hz 持续发）。

改完 `RUN_MODE` 需要重新编译烧录。

另外：夹爪（`APP/gripper_test.c`）目前仍只读遥控通道 `RC_data.rc.ch[8]`，**没有** PC 控制分支；
天空块（`APP/sky.c`）也只读 `ch[5]/[6]/[7]`。也就是说 `MODE_PC` 下只有底盘会听上位机。

---

## 5. 编译与运行

```bash
# 依赖（Ubuntu 22.04 + Humble）
sudo apt install -y ros-humble-desktop python3-colcon-common-extensions

# 编译
cd ~/your_ws
colcon build --packages-select chassis_driver_BR
source install/setup.bash

# 运行（默认 /dev/ttyACM0）
ros2 launch chassis_driver_BR chassis_driver.launch.py
ros2 launch chassis_driver_BR chassis_driver.launch.py device:=/dev/ttyACM1

# 或者用参数文件
ros2 run chassis_driver_BR chassis_driver_node --ros-args \
  --params-file install/chassis_driver_BR/share/chassis_driver_BR/config/chassis_driver.yaml
```

键盘/手柄测试（另开终端）：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard   # 发布 /cmd_vel
```

只验证帧格式、不接车（`dry_run`）：

```bash
ros2 launch chassis_driver_BR chassis_driver.launch.py dry_run:=true
ros2 topic echo /chassis_tx_frame          # 看实际 10 字节
```

---

## 6. 参数

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `device` | `/dev/ttyACM0` | 底盘 USB CDC 设备 |
| `baud_rate` | `115200` | 对 CDC 无效；用 USB-转串口时才起作用 |
| `publish_rate_hz` | `50.0` | 发帧频率，必须 > 10 Hz（固件 100 ms 断流清零） |
| `cmd_timeout_s` | `0.2` | `/cmd_vel` 超时后发 0 |
| `max_linear_x_mps` | `1.5` | 限幅（固件内部也是这个上限） |
| `max_linear_y_mps` | `1.5` | 同上 |
| `max_angular_z_rps` | `3.75` | 同上 |
| `swap_xy` | `false` | 交换 `linear.x` / `linear.y` |
| `invert_x/y/z` | `false` | 单轴取反 |
| `require_reply` | `false` | `true` = 超过 `reply_timeout_s` 没应答就发 0（额外心脏线） |
| `reply_timeout_s` | `0.5` | 配合上一项 |
| `publish_tx_frame` | `true` | 把实际发的 10 字节发到 `/chassis_tx_frame` |
| `dry_run` | `false` | `true` = 不打开串口，只组帧、只发话题 |

---

## 7. 话题

| 话题 | 类型 | 方向 | 说明 |
| --- | --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | 订阅 | 只用 `linear.x`、`linear.y`、`angular.z` |
| `/chassis_tx_frame` | `std_msgs/UInt8MultiArray` | 发布 | 实际下发的 10 字节（排错神器） |
| `/chassis_reply` | `std_msgs/UInt8MultiArray` | 发布 | 收到的 5 字节应答 |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 发布 | 1 Hz；含 `tx_frames`、`rx_frames`、`bad_rx_bytes`、`cmd_age_ms`、`reply_age_ms` |

看链路：

```bash
ros2 topic echo /diagnostics --once
ros2 topic hz /chassis_tx_frame        # 应 ≈ publish_rate_hz
ros2 topic echo /chassis_reply         # 每帧都应有一条 55 AA 00 0A 0D
```

---

## 8. 不装 ROS 也能验帧：`tools/frame_probe.py`

只用 Python 标准库（`termios`/`struct`），不依赖 `pyserial`：

```bash
# 发 2 秒、20 Hz 的「x=0.2 m/s」，并打印板子的应答
python3 tools/frame_probe.py /dev/ttyACM0 --vx 0.2 --rate 20 --seconds 2

# 只监听应答（不发帧）
python3 tools/frame_probe.py /dev/ttyACM0 --listen
```

正常现象：每发一帧 → 收到 `55 AA 00 0A 0D`。
一帧都不回，就去查：设备名对不对、固件是不是这一版（`uart7_parse_frame` 的 10 字节判断）、
USB 线是不是只供电不通信、板子有没有进 HardFault。

---

## 9. 排错

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| 打不开 `/dev/ttyACM0` | 设备名不同 / 没权限 / 板子没枚举 | `ls /dev/ttyACM*`；`sudo usermod -aG dialout $USER` 后重新登录 |
| 有 `tx_frames` 但 `rx_frames=0` | 帧没被固件接受 | 抓 `/chassis_tx_frame` 核对：必须 10 字节、`AA 55` 开头、`0D 0A` 结尾、int16 小端 |
| 有应答但底盘不动 | `RUN_MODE` 不是 `MODE_PC` | 改 `APP/chassis.c:28` 并重烧；或先确认底盘在遥控模式下能跑 |
| 能动但方向不对 | 固件内部轴映射（见 3.2） | 用 `swap_xy` / `invert_x` / `invert_y` / `invert_z` 改，不要动协议 |
| 一动就冲、松开发命令后还在跑 | 上位机没持续发 | 节点 50 Hz 持续发；发布方也要持续发（`-r 10` 以上），固件 100 ms 断流就清零 |
| 偶尔丢应答 | `CDC_Transmit_HS` 忙时丢 | 正常现象，链路判据用「1 秒内是否收到过」 |

---

## 10. 与固件的对应关系

| 位置 | 内容 |
| --- | --- |
| `User/uart7_protocol_receive.c:82` | `uart7_parse_frame()`：10 字节判断 + 解析 |
| `User/uart7_protocol_receive.c:111-119` | 组 5 字节应答 |
| `User/usb_c.c:18` | `usb_vx_callback()`：×200 / −200 / ×80 写进底盘结构体 |
| `User/usb_c.c:41` | `USB_Comm_OnDataReceived()`：CDC 收到的字节直接喂解析器 |
| `USB_DEVICE/App/usbd_cdc_if.c:264` | `CDC_Receive_HS()`：USB 收包入口 |
| `APP/chassis.c:28` | `RUN_MODE`：必须 `MODE_PC` |
| `APP/chassis.c:318-327` | `MODE_PC` 分支 + 100 ms 断流清零 |
| `User/chassis_move.c:115` | `chassis_moto_body_calc()`：内部单位 → 四轮 RPM → CAN1 |
