# second-test2 · CH32V307 差速智能车

华南理工大学智能车队竞速组二轮考核项目。车模采用四轮齿轮联动，左右两侧独立驱动。前置摄像头识别赛道中线，纯跟踪算法计算转向，速度规划决定入弯前何时减速，两侧编码器分别反馈轮速。

**完赛用时 69 秒，35 支队伍中排名第 5。** `V3.0无图传` 分支保留车载屏幕预览和串口轮速数据，不提供无线图传或手机遥控。

## 比赛设置与固件默认值

| `para → drive` 参数 | 比赛设置 | 源码默认值 |
|---|---:|---:|
| `min speed m/s` 规划速度下限 | 6.5 m/s | 0.4 m/s |
| `max speed m/s` 规划速度上限 | 8.0 m/s | 1.0 m/s |

这两个数限定正常循迹时的车身速度规划。起步有加速过程，弯道内外轮目标不同，丢线时还会降速。**6.5～8.0 m/s 是比赛设定范围，不能据此推算平均速度或实测峰值。** 实际轮速可用下文的 VOFA 通道查看。

上电先加载[源码默认值](User/config/control_tuning.h)，再用有效的 Flash 记录覆盖。重新烧录后先去菜单核对参数，尤其是曾用比赛设置的主板。首次调车从低速开始，先确认编码器、转向和停车有效。

## 一帧画面怎样变成一次右转

1. **找到路。** [视觉算法](User/vision/A_vision/vision_all.c)处理 188×120 灰度图，二值化后追踪左右边线，识别十字、环岛、Y 路口等元素并补出中线。[视觉适配层](User/vision/team_vision.c)读取最多 100 个像素点，标记沿用旧线的帧。
2. **换成米。** [地面投影](User/vision/path_ground.c)用八个标定系数把像素转换为车体坐标，沿路径每 2.5 cm 重采样。右方为 x 正方向，前方为 z 正方向。标定使用原图左上角为原点，屏幕预览的裁剪不改变坐标。
3. **决定往哪转。** [纯跟踪](User/control/pursuit.c)先平滑路径，再沿中线选前视点。前视距离随车速增加，受 `aim max m` 和可见路径长度约束。右弯时目标点在右侧，曲率 `2x / (x² + z²)` 为正。前视距离超过 20 cm 时，可混入 20 cm 近点曲率帮助出弯回正。
4. **决定多快转。** 速度规划检查前方各处曲率、侧向加速度预算和剩余制动距离。视野末端按最低规划速度处理。`brake lead s` 越大，预留的制动距离越长。进入环岛出口状态 4 时，控制器另给非负轮速目标短暂增加 0.5 m/s，持续 150 ms，仍受输出上限约束。
5. **让车转起来。** [5 ms 控制中断](User/control/app_control.c)处理曲率变化、角速度滤波和可选的陀螺仪反馈。角速度以左转为正，所以右弯对应负角速度。[差速分配](User/control/motion_plan.c)让左轮快、右轮慢，再由[轮速 PI](User/control/speed_control.c)分别计算两侧 PWM。两侧各有积分状态，共用一组 `speed Kp / speed Ki`，前馈可左右独立调整。

[主循环](User/integration/app_boot.c)从 `VisionOutput` 读取地面路径，再通过 `MotionRequest` 把曲率、目标速度、帧号和时间戳交给控制中断。替换视觉算法时先看[视觉接口说明](User/vision/A_vision/使用说明.md)和[共享数据结构](User/shared/vision_control.h)。

## 上车与菜单

五向开关上下选择，中键确认，KEY1 或 KEY2 返回。数字键盘用四向移动，按中键输入，`DEL` 删除一位，`CLR` 清空，`-` 切换符号，`SAVE` 保存。菜单定义见 [menu_model.c](User/integration/menu_model.c)。

| 入口 | 用途 |
|---|---|
| `start` | 连续循迹并预览画面，无终点自动停车条件。返回可停止本次运行 |
| `para → drive` | 调整前视距离、回正、速度上下限、加减速、制动提前量及弯道轮速分配 |
| `para → control` | 设置速度 PI、左右前馈、占空比上限、VOFA 目标、试跑时长及偏航增益 |
| `para → hardware` | 核对轮距、有效轮距、左右轮径、每圈计数 |
| `para → camera calib` | 修改 `ground_h0` 至 `ground_h7` 等视觉参数 |
| `para → save to flash` | 将当前参数写入 Flash，复位后可重新进入对应项核对 |
| `control → image` | 只预览摄像头，检查画面与赛道位置 |
| `control → run 5 / run 30` | 两侧固定 5% 或 30% 占空比开环运行，不经过速度 PI |
| `control → VOFA target m/s → SAVE` | 保存测速目标，再选择 `control → vofa` 启动双侧速度闭环 |
| `control → track tune` | 限时循迹并预览，`tune time s` 默认 10 秒，可设 0.5～30 秒 |
| `control → speed LPF / gyro loop / gyro view / gyro sign` | 切换测速低通滤波、陀螺仪闭环，查看偏航或调整符号 |
| `control → stop` | 停止电机和相机，保留菜单显示 |

首次试车时，先架空车轮，用 `run 5` 核对前进方向，再用低目标速度的 `vofa` 检查两侧反馈。确认画面正常后，将车对准中线再发车。每次新会话会用靠近图像底部的中线起点确定横向零点。先用短时 `track tune` 试弯，最后再用 `start` 连续跑。循迹画面中 `k` 表示曲率，`s/f` 是视觉状态和标志，`L` 表示正在丢线保持。

### 丢线时车会怎样

- 视觉沿用旧线时，控制器保留上次有效弧线，并随行驶距离逐渐回正，走满 0.30 m 后保持曲率降为零。另有时间限制，从最后有效帧算起，前 40 ms 时间权重不变，随后 80 ms 降到零。
- 丢线超过 100 ms 后，速度目标降到上次规划速度的 60%，最低取 `min speed`。例如比赛设置下，8 × 0.6 = 4.8，最终仍会取 **6.5 m/s**。
- 超过 1.5 秒没有有效新路径，车辆停车等待。**看到 `track lost retry` 时仍可能自动发车**。两侧轮速绝对值均低于 0.03 m/s 且连续收到 3 帧符合条件的新路径后会重试。要结束测试，请按返回键退出。

## 调参时先看什么

| 现象 | 优先检查 |
|---|---|
| 直道左右摆动 | 对比 VOFA 目标和实测曲线。目标先摆时检查中线、前视距离和 `steer Kd s`，实测跟不上时检查轮速 PI |
| 出弯回正慢 | 检查近点是否稳定，再小步增加 `recenter 0..1` |
| 入弯减速太晚 | 检查 `min speed` 是否过高，再看 `brake lead s` 和实际制动能力 |
| 急弯外轮过快 | 检查 `outer max x` 和 `inner reverse 0..1`，后者决定允许内轮反转的比例 |

每次只改一项，在同一段弯道比较效果。更多公式见[纯跟踪与速度规划](docs/V2.0纯跟踪与速度规划.md)。当前阈值见 [app_config.h](User/shared/app_config.h)。

## 接线

| 侧别 | EN PWM | PH 方向 | 编码器 |
|---|---|---|---|
| 左 | PE14，TIM1 MAP3 CH4 | PE13 | PA0/PA1，TIM2 |
| 右 | PE9，TIM1 MAP3 CH1 | PE11 | PD12/PD13，TIM4 MAP1 |

主板 H3 与驱动板 CN5 同脚号直连，右路第 3 脚是 PH、第 4 脚是 EN，两板共地，编码器按 3.3 V 系统核对。
编码器符号左 −1、右 +1（前进时左原始计数为负）。引脚核对见 [docs/hardware/引脚与驱动核对.md](docs/hardware/引脚与驱动核对.md)。

本车标定采用左右轮径 33.7 mm、轮距 166.6 mm。
MT6701CT-ACD 为 1024 PPR，现有 TI2 双边沿计数，轮轴直连 1:1，所以左右各 2048 计数/圈。
相机标定见 [docs/2026-11-19相机标定记录.md](docs/2026-11-19相机标定记录.md)，封装见 [docs/V1.50.10相机封装接入与排查.md](docs/V1.50.10相机封装接入与排查.md)。

## VOFA 串口调试

主板 PB10（UART3 TX）接 USB 转 TTL 的 RX，两端共地，使用 3.3 V 逻辑。VOFA+ 选择对应串口，设置 **JustFloat、115200、8N1、无流控**，波形时间步长设为 20 ms。

| I0 | I1 | I2 | I3 |
|---|---|---|---|
| 左目标速度 | 左实测速度 | 右目标速度 | 右实测速度 |

四路单位均为 m/s。[发送逻辑](User/integration/debug_view.c)按至少 20 ms 的间隔发送，每帧由四个小端 float32 和帧尾 `00 00 80 7F` 组成，共 20 字节。两侧目标相同时 I0 和 I2 完全重合，图上只看到一条目标线是正常现象。

- `control → vofa` 直接启动轮速闭环，要求参数合法、编码器反馈有效且目标速度大于零。
- `start` 和 `track tune` 正在循迹时也会自动发四路轮速，无需先启动 `vofa`。

## 可选陀螺仪闭环

ICM-20602 接主板 H2。1～4 脚依次接 3.3 V、GND、PB3（SCL）、PB5（SDA），CS 和 SDO/SA0 拉高，I²C 七位地址为 `0x69`。模块水平安装，+Y 朝车头、+X 朝右。

1. 进入 `control → gyro view`，静止等待校准。手动向左转动车身时，Z 轴角速度应为正。方向相反时用 `gyro sign` 修正。
2. 打开 `gyro loop` 后，每次选择 `start` 或 `track tune` 都会重新采集 800 个静止样本，约需 4 秒。**校准完成且路径满足条件后会自动发车**，请提前摆正车身。
3. [偏航内环](User/control/yaw_control.c)按目标与实测角速度的差值修正转向。默认 `yaw Kp / Ki / Kd` 为 0.20 / 0.50 / 0。启用闭环后，运行中陀螺仪故障或样本超时（50 ms）会触发停车。

## 构建与测试

仓库默认分支为 `main`。复现本文版本请使用 **`V3.0无图传`**，并在仓库根目录执行以下命令。需要 Python 3.9+、主机 GCC 和 MounRiver 配套的 WCH RISC-V GCC 8.2。将示例路径换成本机包含 `riscv-none-embed-gcc.exe` 的目录。

```powershell
git switch V3.0无图传
python tools/test_host.py --cc gcc
python tools/build.py --toolchain "C:/path/to/WCH/RISC-V Embedded GCC/bin"
```

- 主机测试共 10 组，覆盖参数迁移、投影、纯跟踪、速度规划、丢线重试、轮速控制、菜单、屏幕及端口映射。测试产物在 `build/host/`。
- 分支名和固件版本分别维护。[版本宏](User/shared/app_config.h)为 `2.1.4`，[构建脚本](tools/build.py)按主次版本命名，生成 **`build/target/second-test-v2.1.hex`**、同名 ELF、BIN 和 `build-report.json`。脚本只编译，不烧录。
- 可用环境变量 `WCH_TOOLCHAIN` 代替 `--toolchain`。保留 `rv32imafcxw / ilp32f` 以匹配逐飞预编译配置库。MounRiver 可导入根目录 `.project` 或打开 `.mrs/CH32V307VCT.mrs-workspace`。

## 工程入口与历史资料

- 从 [main.c](User/main.c) 进入[初始化和主循环](User/integration/app_boot.c)。[参数存储](User/integration/param_store.c)负责 Flash 读写，[车辆标定](User/config/vehicle_calibration.h)提供硬件和相机默认值。
- 工程基于 `mode-for-ch32v307vct@7673725`，集成 WCH 与逐飞底层。来源与许可见 [THIRD_PARTY.md](THIRD_PARTY.md) 和 [LICENSES](LICENSES/README.md)。
- [版本记录](docs/版本记录.md)、[V1.x 文档](docs/legacy-v1/README.md)及 `release/` 保留早期开发记录。当前菜单与参数范围以本分支源码为准。
