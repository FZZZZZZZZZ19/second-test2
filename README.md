# second-test · CH32V307 智能车 V1.50

V1.50.24修复预览刷新限制。旧debug_view_frame每200ms才允许显示一次，理论上最多5FPS；当前image/start页面按主循环收到的新帧刷新。LCD传输改为整图单窗口，直接从188列行距读取中间128列，灰度转RGB565后连续发送。原参考项目同样有新帧即显示，整图设置一次窗口。当前工程还执行视觉处理与稳定帧复制，实际显示FPS受处理和SPI耗时影响，需上板测量。

V1.50.23按装车观察修正电机左右归属。左编码器手转对应I1，当前右轮转而I1=0、I3约3.3m/s，软件PWM左25%右0%。据此将车体左电机输出设为PE14/PH PE13，车体右电机设为PE9/PH PE11；编码器继续左TIM2、右TIM4。方向电平两侧0，编码器符号左-1、右+1。参数格式沿用11。

V1.50.22将默认speed limit提高到5m/s，VOFA target允许0～5m/s，进入闭环要求目标大于0且不超过当前speed limit。编码器测速允许-5～+5m/s，超过该范围判异常。加载旧格式2/4/5/6/7/8/9/10时，将已通过合法性检查的速度上限更新为5，目标速度等其他字段保持保存值。停车保存为格式11后，后续菜单设定的速度上限继续生效。

V1.50.21依据最新台架反馈修正。用户报告V1.50.20运行run 30时两侧均后转，左测速负、右测速正。本版前进PH设为左0、右0，编码器符号设为左-1、右+1，预期两侧前进测速均正。参数格式10迁移旧2/4/5/6/7/8/9中的方向，保留其他参数。主菜单显示完整版本V1.50.21，停车保存一次可持久化方向。

V1.50.19按实测反馈调整保存阈值，两侧速度绝对值均小于0.5m/s时允许保存，仍要求停车模式和零PWM。control菜单新增run 5，左右固定5%占空比，stop或返回停止。run 30固定30%，vofa运行速度闭环。菜单顺序为run 30、image、vofa、VOFA target、stop、run 5、back。

V1.50.18修复VOFA target保存。保存检查STATIC模式、零PWM及反馈速度绝对值小于0.5m/s，允许停车时原始计数抖动，已移除额外500ms等待。VOFA只启动速度闭环，要求参数合法、编码器反馈有效和目标大于0。独立run 30提供30%开环调试。比赛start的完整标定检查继续生效。

当前开发分支为 [v1.6](https://github.com/FZZZZZZZZZ19/second-test/tree/v1.6)，固件版本为 V1.7.02。地面投影允许直角弯的横向段。近段已经横向时，方向项继续转向，曲率前馈暂置零，短跑受 `corner m/s` 限制。 [视觉与电控联调说明](docs/视觉链路实现说明.md)

### V1.7 陀螺仪

- ICM-20602 模块使用主板 H2。H2 的 1～4 脚依次接模块 VCC、GND、SCK、SDA，对应 3.3 V、地、PB3、PB5。I²C 使用 7 位地址 `0x69`，要求 CS 和 SDO/SA0 为高。模块已有上拉时可由板上电阻提供高电平，INT 无需连接。 [TDK ICM-20602 数据手册](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000176-icm-20602-v1.1.pdf)
- 把模块 **+Y 朝车头、+X 朝右**，水平安装。程序用 Z 轴计算偏航，左转为正。上电保持静止直到 `control → gyro view` 显示 `gyro ready`，校准约 800 个有效样本，最快约 4 秒。在该页看角速度（rad/s）、相对转角（°）和耗时，按中键将角度归零。手动左转时两值应向正方向变化，反了就切换 `control → gyro sign +/-`。相对转角由角速度积分，长时间会漂移。
- `control → gyro loop ON/OFF` 切换并写入 Flash，默认 OFF。ON 时 `start` 和 `track tune` 需要已校准且新鲜的角速度。读数错误或超过 50 ms 没有新样本会停机。OFF 时仍可测量和查看角度。开环电机指令与 VOFA 轮速调试独立于陀螺仪闭环。
- `para → control → yaw Kp / yaw Ki` 用原有键盘保存，初值 0.20 / 0.50，范围 0～2.50，步进 0.01。`gyro view` 的 `I2C max` 是主循环读数耗时，`ISR max` 和 `ISR >4ms` 来自 5 ms 电控中断。先架空车轮验证方向和耗时，再低速试车。

`track tune` 显示 `track lost retry` 时电机已停，摄像头继续识别。车轮停稳且收到连续 3 帧有效结果后，自动重新开始倒计时。按中键或 KEY1 返回会取消重试。

小弯道调方向环使用 `control → track tune`。有效画面到达后以 `para → control → tune speed m/s` 设定的速度按 `tune time s` 设定的时长循迹，自动停车。预览顶部显示倒计时和限速后的目标速度，底部显示同一帧的视觉原始 `state`、`flag`，画面保留三个红色标记。`para → vision → heading gain` 调近段方向的转向强度，默认 2.0 s⁻¹，可设 0～20，按 SAVE 后掉电保留。横向偏差仍用同页的 `omega Kp / omega Kd` 调节。在主菜单的 `control → speed LPF ON/OFF` 可切换并保存轮速反馈滤波。赛道速度、全局限速和加速度也在 `para → control` 调整。 [操作步骤](docs/视觉链路实现说明.md#用小弯道调转向)

四轮齿轮联动、左右两路差速电控工程。由模板 `mode-for-ch32v307vct@7673725` 集成 WCH/逐飞底层并加入应用代码。

V1.50.9已完成内容：MT6701CT-ACD按1024PPR、现有TI2二倍频及用户确认的车轮直连1:1，左右每圈均设2048计数。VOFA开环调试保留I0/I2设定目标速度，I1/I3测速有效时发送实测m/s，无效时发送NaN。para → vision增加camera calib，独立编辑ground_h0～ground_h7。键盘原OK键改为负号-，切换输入正负，SAVE统一确认并写Flash；CLR清空、BACK/KEY1取消返回。相机系数用科学计数法显示小数值，原有硬件页、返回位置记忆和旧保存参数继续保留。

V1.50基于主干V1.3，加入五向导航菜单与KEY1返回、数字键盘与Flash保存、run 30开环调试和VOFA速度闭环调试，未合入V1.4 IMU内环。下述为菜单早期版本记录（大小不代表当前固件）。V1.50.8已完成目标板编程、校验和复位，实际五向键操作、Flash掉电和巡线仍待验证。**实测标定尚不完整，禁止巡线发车。** 当前产物为 `build/target/second-test-v1.50.hex`，历史release不是当前固件。

2026-11-17尺寸已更新并写入目标板Flash：轮距166.6mm、左右轮直径各33.7mm、前后轴距35.5mm，启动默认值分别为0.1666、0.0337、0.0355m。轮距指左右轮中心间距。车长/车宽仅作档案，可保持0；该次尚缺编码器每圈计数及方向确认；计数已在下述V1.50.9更新，方向仍待确认，未设置标定完成掩码。烧录校验及复位后RAM读回通过，备用参数槽sequence=7，原增益和目标0.200保留。此尺寸版Flash86796B、RAM31596B；上段86772B对应此前菜单修复版。详见[硬件参数说明](docs/V1.50屏幕菜单与调试.md)。

## 视觉与电控分层

视觉实现放在 `User/vision`，电控算法放在 `User/control`，通过 `User/shared/vision_control.h` 的 `VisionOutput` 连接。调参分别改 `User/config/vision_tuning.h` 和 `control_tuning.h`。详见[V1.2分层、替换和调参说明](docs/V1.2视觉电控分层与调参.md)。

## 文档阅读顺序（当前V1.50）

菜单使用先读[V1.50屏幕菜单与调试](docs/V1.50屏幕菜单与调试.md)。

1. [电控算法原理](docs/智能车电控算法开发文档.md)：先理解车怎么转，跟完一个右转例子。
2. [项目结构、函数调度、主流程与参数](docs/项目结构与主流程参数说明.md)：术语白话解释、文件位置和调参。
3. [代码书写、构建与上板流程](docs/代码书写流程.md)：分阶段操作，每步有完成标准和排查方向。
4. [完整代码开发文档](docs/智能车完整代码开发文档.md)：沿调用链读源码，末尾查真实接口。

需要替换算法时看[分层与调参说明](docs/V1.2视觉电控分层与调参.md)；视觉细节见[视觉链路实现](docs/视觉链路实现说明.md)。接线见[两份epro核对](docs/hardware/引脚与驱动核对.md)，固件与历史见[历史V1.2构建记录](release/v1.2)和[版本记录](docs/版本记录.md)。

视觉输出米制横向偏差、前向距离和右正曲率；需要实测 ground_h0..h7，已填入用户提供的八参数；其他必要标定缺失时仍保持 invalid。CAL_VISION_V2_VALIDATED 仍默认0，安全校验未改动。

## 构建

Python 3.9+、电脑 GCC、MounRiver 配套 WCH GCC 8.2。仓库根目录执行：

```powershell
python tools/test_host.py --cc C:/mingw64/bin/gcc.exe
python tools/build.py --toolchain "E:/RISC-V/MounRiver_Studio3/resources/app/resources/win32/components/WCH/Toolchain/RISC-V Embedded GCC/bin"
```

工具链路径按本机安装位置修改，也可设置 `WCH_TOOLCHAIN`。产物在 `build/target`，测试记录在 `build/host`。必须保持 `rv32imafcxw / ilp32f`，以匹配逐飞预编译配置库。

MounRiver 导入根目录 `.project`，或打开 `.mrs/CH32V307VCT.mrs-workspace`。本次验证的是 CLI 构建，未做 GUI 编译与烧录验证。启动文件为 D8C，应用从 `User/main.c`、`User/integration/app_boot.c` 进入。

## 接线与首次运行

| 侧别 | EN PWM | PH 方向 | 编码器 |
|---|---|---|---|
| 左 | PE14，TIM1 MAP3 CH4 | PE13 | PA0/PA1，TIM2 |
| 右 | PE9，TIM1 MAP3 CH1 | PE11 | PD12/PD13，TIM4 MAP1 |

对应前提是主板 H3 与驱动板 CN5 同脚号直连。右路第3脚是 PH，第4脚是 EN。两板共地，编码器供电与输出电平核对3.3V系统。PH 的机械前进极性仍须实测。

上电主菜单为 `start / para / control`。普通菜单用五向上/下选择、中键点按确认，KEY1点按返回上一级；数字键盘用四向移动、中键确认，增加SAVE直接保存。start自动准备并等待新鲜视觉结果后巡线，同时显示当前灰度画面；para分视觉、电控和hardware硬件参数，数字键盘SAVE保存，para也可save to flash保存，reset后继续加载。control提供run 30、image、vofa、VOFA目标速度和stop。stop停止电机和图像采集，屏幕继续工作。

转弯早晚可在 `para → vision → turn preview px` 调整。可设 35～200 的整数，默认 65，按 SAVE 后复位仍保留。超过约 210 后数值不再改变前瞻点（图像对角线以外没有可取的点）。调小通常晚一点转，调大通常早一点转。先保持短跑速度和方向增益相同再对比。

方向环参数为 `heading_gain_per_s` 和 `lateral_kp / lateral_kd`，轮速环参数为 `kp_left/right / ki_left/right`。speed Kp/Ki(L+R) 同时修改两侧，另有单侧入口。Flash 保存使用格式 16，读取兼容 V1.6 的格式 15 和此前项目格式 2、4～14。升级前后保持 Flash 参数区未被整片擦除，原有标定才能继续读取。

## VOFA UART3协议与用法

UART3 PB10(TX)接USB转TTL的RX并共地，使用3.3V逻辑。电脑选择对应COM、115200、8N1、JustFloat。依据[VOFA官方JustFloat协议](https://www.vofa.plus/docs/learning/dataengines/justfloat/)，每帧为四个float32小端数，后接 `00 00 80 7F`，共20字节，每20ms发送一次。四通道依次为**左要求速度、左编码器实测速度、右要求速度、右编码器实测速度**，单位m/s；要求速度是加速规划后送给PI的目标。

V1.50.18修复VOFA target保存。保存检查STATIC模式、零PWM及反馈速度绝对值小于0.5m/s，允许停车时原始计数抖动，已移除额外500ms等待。VOFA只启动速度闭环，要求参数合法、编码器反馈有效和目标大于0。独立run 30提供30%开环调试。比赛start的完整标定检查继续生效。

正式路线在 `User/config/track_profile.h` 配置，不要把格式示例当现场地图。IMU 和电流闭环未启用；实际驱动板没有接回电流/故障反馈。

来源和第三方修改见 [THIRD_PARTY.md](THIRD_PARTY.md) 与 [LICENSES](LICENSES/README.md)。

V1.3的米制路径算法继续使用，坐标、标定与符号见[V1.3说明](docs/V1.3米制路径控制.md)。

相机标定路径为para → vision → camera calib，八个系数按原数值输入；小系数科学计数显示，参数记录为schema9；旧Flash迁移后停车执行一次para → save to flash，后续菜单修改按新记录保持。详见[菜单说明](docs/V1.50屏幕菜单与调试.md)。

V1.50.9依据[厂家手册第5页型号表](https://www.magntek.com.cn/upload/pdf/202407/MT6701_Rev.1.8.pdf)确认ACD出厂AB=1024PPR，现有`encoder_quad_init`使用TI2单通道双边沿，即2048计数/编码器轴一圈；车轮轴直连1:1，所以counts_left/right=2048。14位绝对角度的16384与TI12四倍频的4096均不适用于当前计数模式。未设置标定完成掩码：保留30%开环，可先观察左右测速正负，确认前进均为正后再启用速度闭环。目标构建Flash86884B、RAM31596B，七组主机测试通过。
