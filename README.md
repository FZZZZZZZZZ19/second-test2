# second-test2 · CH32V307 智能车 V2.0

四轮齿轮联动、左右两路差速的智能车电控工程。由模板 `mode-for-ch32v307vct@7673725` 集成 WCH/逐飞底层并加入应用代码。

V2.0 按交大 AuTop 的思路重写了控制：视觉中线 → 地面折线 → **纯跟踪**（往哪转）+ **速度规划**（开多快）→ 左右轮速度 PI。
没有横向偏差 e、没有 PD、没有赛道元素状态机。原理、公式和调参见
**[docs/V2.0纯跟踪与速度规划.md](docs/V2.0纯跟踪与速度规划.md)**。

> **状态**：主机测试 10 组通过；目标固件（WCH GCC）**未编译、未上车**，默认参数是估计值。
> 首次上车先 `max speed 0.5`、架空车轮确认左右轮方向。

## 代码结构

| 目录 | 内容 |
|---|---|
| `User/vision/A_vision/` | 队友的视觉（只在 `vision_all.c` 末尾追加了只读导出 `team_vision_path()`） |
| `User/vision/` | `team_vision.c` 适配层、`path_ground.c` 像素→地面折线 |
| `User/control/` | `pursuit.c` 纯跟踪与速度规划、`motion_plan.c` 左右轮目标、`speed_control.c` 轮速 PI、`app_control.c` 5 ms 状态机、`motor.c`、`side_encoder.c`、`yaw_control.c`（可选陀螺仪内环） |
| `User/integration/` | 主循环 `app_boot.c`、菜单、屏幕、Flash 参数、陀螺仪读取 |
| `User/shared/` | 参数表、类型、视觉到控制的数据结构 `vision_control.h` |
| `User/board/` | 板级驱动（PWM、编码器、相机、屏幕、IMU） |

视觉与控制只通过 `VisionOutput`（地面折线）和 `MotionRequest`（曲率 + 目标速度）连接。
队友代码的编译契约：不要动 `TeamPixel`、`team_vision_points` 的签名、`team_vision_reset`、
`#include "vision_control.h"`，以及 `team_vision_path` / `team_vision_step` 的声明。

## 构建与测试

Python 3.9+、电脑 GCC、MounRiver 配套 WCH GCC 8.2。仓库根目录执行：

```sh
python3 tools/test_host.py --cc gcc        # 主机回归测试，每组测试只链接自己的源文件
python3 tools/build.py --toolchain "<WCH RISC-V Embedded GCC/bin>"   # 目标固件，也可设 WCH_TOOLCHAIN
```

产物在 `build/target`，测试记录在 `build/host`。必须保持 `rv32imafcxw / ilp32f`，以匹配逐飞预编译配置库。
MounRiver 导入根目录 `.project`，或打开 `.mrs/CH32V307VCT.mrs-workspace`；应用从 `User/main.c`、
`User/integration/app_boot.c` 进入。

## 菜单

主菜单 `start / para / control`。五向键上/下选择、中键确认，KEY1 返回；数字键盘四向移动、中键确认，`SAVE` 写 Flash。

- `start`：等新鲜路径后循迹并显示画面。底部一行是 `k 曲率  s/f 视觉状态  L 丢线保持`；顶部是目标速度。
- `para`：`drive`（目标点与速度规划）、`control`（轮速 PI、前馈、占空比上限、VOFA 目标、`tune time`、yaw 增益）、
  `hardware`（轮径、轮距、编码器计数）、`camera calib`（`ground_h0..h7`）、`save to flash`。
- `control`：`run 30`（30% 开环）、`image`、`vofa`（轮速闭环）、`VOFA target m/s`、`stop`、`run 5`、
  `track tune`（按 `tune time` 自动停）、`speed LPF`、`gyro loop`、`gyro view`、`gyro sign`。

## 接线

| 侧别 | EN PWM | PH 方向 | 编码器 |
|---|---|---|---|
| 左 | PE14，TIM1 MAP3 CH4 | PE13 | PA0/PA1，TIM2 |
| 右 | PE9，TIM1 MAP3 CH1 | PE11 | PD12/PD13，TIM4 MAP1 |

主板 H3 与驱动板 CN5 同脚号直连，右路第 3 脚是 PH、第 4 脚是 EN，两板共地，编码器按 3.3 V 系统核对。
编码器符号左 −1、右 +1（前进时左原始计数为负）。引脚核对见 [docs/hardware/引脚与驱动核对.md](docs/hardware/引脚与驱动核对.md)。

车体尺寸（2026-11-17 实测）：轮径 33.7 mm、轮距 166.6 mm、相机在参考点前 35.5 mm。
MT6701CT-ACD 为 1024 PPR，现有 TI2 双边沿计数，轮轴直连 1:1，所以左右各 2048 计数/圈。
相机标定见 [docs/2026-11-19相机标定记录.md](docs/2026-11-19相机标定记录.md)，封装见 [docs/V1.50.10相机封装接入与排查.md](docs/V1.50.10相机封装接入与排查.md)。

## VOFA（UART3）

PB10(TX) 接 USB 转 TTL 的 RX 并共地，3.3 V 逻辑，8N1、JustFloat，链路 **115200**。每 20 ms 一帧：

上电时会先用 9600 和 HC-06 握手：应答 `OK` 就发 `AT+BAUD8` 把模块永久改到 115200，再按 115200 重开串口并复核；模块本来就在 115200 则直接使用；两者都不应答则退回 9600（此时 VOFA 降到 50 ms 一帧，图传开启期间暂停 VOFA）。因此出厂模块无需任何手动配置。
四个 float32 小端数后接 `00 00 80 7F`，共 20 字节。四通道依次为**左目标速度、左实测速度、右目标速度、右实测速度**（m/s）。
`control → vofa` 只开轮速闭环，要求参数合法、编码器有效、`VOFA target` 大于 0。

## 陀螺仪（可选，默认关）

- ICM-20602 接主板 H2：1～4 脚依次为 VCC、GND、SCK、SDA（3.3 V、地、PB3、PB5），I²C 7 位地址 `0x69`，CS 与 SDO/SA0 为高。
- 模块 +Y 朝车头、+X 朝右、水平安装；用 Z 轴算偏航，左转为正。上电保持静止直到 `gyro view` 显示 `gyro ready`（约 800 个样本，最快约 4 秒）。
  手动左转时读数应变正，反了就切 `gyro sign`。
- `control → gyro loop ON` 时，`start` 和 `track tune` 需要已校准且新鲜的角速度；读数错误或超过 50 ms 没有新样本会停机。
  内环公式：`指令 = 目标 + Kp·(目标 − 实测) + I`，单位 rad/s，`yaw Kp / yaw Ki` 初值 0.20 / 0.50。
  先架空车轮验证方向，再低速试车。

## 其他文档

- [docs/版本记录.md](docs/版本记录.md)：版本总表（含 V2.0.0）。
- [docs/legacy-v1/](docs/legacy-v1/README.md)：V1.x 旧文档存档，**对 V2.0 不再适用**。
- `release/`：V1.x 的历史构建报告，仅作存档。
- 来源与许可见 [THIRD_PARTY.md](THIRD_PARTY.md) 和 [LICENSES](LICENSES/README.md)。
