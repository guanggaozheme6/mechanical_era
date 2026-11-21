# Mechanical Era

STM32F103（256 KB Flash / 48 KB RAM）上的麦轮底盘 + 平面 2R 机械臂控制器：
一个 1 ms 主循环、一个 PS2 手柄、四路有刷电机（编码器速度闭环）、四路舵机。
控制代码是 C++14；CubeMX 生成的外设初始化与 ST 驱动保持 C 代码不动。

- 芯片：STM32F103xE（`mechanical_era.ioc`），HSE 8 MHz × 9 = **72 MHz**
- 工具链：CMake + Ninja + PATH 里的 `arm-none-eabi-`（GCC 15.3.1），`-Wall -Wextra -Werror`
- 当前构建：Debug `FLASH 46356 B (17.7%)` / `RAM 3104 B (6.3%)`；
  Release `FLASH 32648 B (12.5%)` / `RAM 3104 B (6.3%)`；两者均 0 error / 0 warning
- 二维仿真：`sim/index.html`（双击即开，无后端；几何/标定/限位/导出都在里面，见 `sim/README.md`）
- 待办与坑：`Debug.md`（仓库根目录）

> **v0.4 是一次接口级精简，旧的操作方式已经不成立**：没有模式切换、没有 8 条预设姿态、
> 机械臂改右摇杆。改动清单与不兼容项见 §9，迁移前先看它。

---

## 1. 分层

每个层自己一个目录、自带 `inc/` + `src/`；头文件用裸文件名（`#include "arm_pose.hpp"`），
CMake 按层加 `-I`。

| 层 | 目录 | 职责 | 不负责 | 本工程文件 |
| --- | --- | --- | --- | --- |
| **HAL** | `Core/`、`Drivers/`（CubeMX 生成，手改只动 `USER CODE`） | 操作寄存器、启动外设、ISR 入口 | 业务逻辑、数据解析 | `MX_TIM8_Init`、`HAL_SPI_TransmitReceive`；`Core/Src/main.c` 定义全部 HAL 句柄，并只调一次 `main_task()` |
| **Driver** | `Driver/inc` + `Driver/src` | 片选/字节间隙等时序、方向脚与 PWM、编码器计数 | 解析协议、做闭环、认业务 | `ps2`（SPI 帧交换、模拟模式协商、轮询超时）、`outputs`（电机方向+PWM、换向等待、舵机脉宽）、`encoder`（四路 AB 相） |
| **Algorithm** | `Algorithm/inc` + `Algorithm/src` | 纯数学：IK/FK、摇杆限位、PID；不碰硬件、无全局状态、不读时钟 | 硬件操作、状态管理 | `arm_kinematics`（平面 2R）、`arm_limit`（摇杆限位：位置法 + 关节域贴边滑）、`pid`（纯 PID + 抗饱和） |
| **Device** | `Device/inc` + `Device/src` | 协议解析、设备状态机、闭环控制接口 | 底层通信细节 | `ps2_protocol`（报文解码）、`motor`（四路速度闭环）、`arm_joint`（行程状态机）、`arm_pose`（机械臂编排）、`drive_control`（麦轮混控）、`arm_control`（摇杆换算） |
| **Task** | `Task/inc` + `Task/src` | 业务编排、控制循环、按键分发与急停 | 底层协议、寄存器 | `main`（1 ms 循环与板载急停）、`mode_control`（按键分发/急停组合）、`diagnostics`（串口上报） |
| **公共** | `Include/` | 参数真值、C 入口声明、HAL 句柄声明 | 任何逻辑 | `car_config.hpp`（底盘与摇杆）、`arm_config.hpp`（机械臂）、`app.h`（`main_task()` 声明，必须 `extern "C"`）、`hal_handles.h`（HAL 句柄的 `extern` 声明） |

依赖方向：Task → Device → Algorithm，Task → Driver → HAL；Device 不 include Driver 的实现细节。

句柄与实例：`hspi2` / `htim1` / `htim8` / `huart2` / `huart3` 只在 `Core/Src/main.c` 定义一次，
其它文件通过 `Include/hal_handles.h` 取 `extern` 声明，不在 .cpp 里重复写 `extern "C"`。

跨层调用：`Driver/src/ps2.cpp` 调 `decode_ps2_frame()`（Driver → Device 解码）、
`Driver/src/outputs.cpp` 调 `motor_update()`（Driver → Device 闭环）。

> `CMakeLists.txt` 里的源文件是**逐条列出**的（不是 `GLOB`）：新增 `.cpp` 必须手工登记到
> `target_sources`，否则静默不参与编译。

### 阅读顺序

1. `Task/src/main.cpp`：主循环、板载 Key 去抖与急停、定时上报。
2. `Driver/src/ps2.cpp`：SPI 帧交换、模拟模式协商、轮询与超时；解码在 `Device/src/ps2_protocol.cpp`。
3. `Task/src/mode_control.cpp`：**按键分工的唯一真值**（左右摇杆 / L1R1 / L2R2 / 方向键 / Start）、
   `L3+R3` 急停组合、边沿位图。v0.4 起这里没有"当前模式"。
4. `Device/src/arm_pose.cpp`：中立位 / 笛卡尔入口 → 解算 → 关节层，以及反馈聚合。
5. `Algorithm/src/arm_limit.cpp`：摇杆一步的两段式限位（位置法缩步 + 关节域贴边滑）。
6. `Algorithm/src/arm_kinematics.cpp`（平面 2R 逆解/正解）+ `Device/src/arm_joint.cpp`（四路行程状态机）。
7. `Device/src/motor.cpp` + `Algorithm/src/pid.cpp` + `Driver/src/encoder.cpp`：一个电机拆在三层里的示例。
8. `Device/src/drive_control.cpp`（麦轮混控）+ `Driver/src/outputs.cpp`（方向脚、PWM、换向等待、舵机脉宽）。

---

## 2. 硬件接线

| 功能 | 引脚 | 外设 / 备注 |
| --- | --- | --- |
| PS2 ATT(CS) | PB12 | GPIO 推挽输出，空闲高 |
| PS2 CLK | PB13 | SPI2_SCK |
| PS2 DAT | PB14 | SPI2_MISO（上拉） |
| PS2 CMD | PB15 | SPI2_MOSI |
| 电机 M1 PWM | PA8 | TIM1_CH1 |
| 电机 M2 PWM | PA9 | TIM1_CH2 |
| 电机 M3 PWM | PA10 | TIM1_CH3 |
| 电机 M4 PWM | PA11 | TIM1_CH4（PA11 是 USB_DM，本工程不用 USB） |
| M1 方向 A/B | PC0 / PC1 | GPIO 推挽 |
| M2 方向 A/B | PC2 / PC3 | 同上 |
| M3 方向 A/B | PC4 / PC5 | 同上 |
| M4 方向 A/B | PB10 / PB11 | 同上 |
| M1 编码器 | PA15 (TIM2_CH1) / PB3 (CH2) | 需 `SWJ_NOJTAG` + TIM2 部分重映射 **PARTIAL_1**（`TIM2_REMAP=01`），SWD 调试保留；全映射会撞 M4 方向脚 PB10/PB11 |
| M2 编码器 | PA6 (TIM3_CH1) / PA7 (CH2) | |
| M3 编码器 | PA0 (TIM5_CH1) / PA1 (CH2) | |
| M4 编码器 | PB6 (TIM4_CH1) / PB7 (CH2) | |
| 舵机 S1～S4 | PC6 / PC7 / PC8 / PC9 | TIM8_CH1～CH4 |
| 串口调试 | PC10 = USART3_TX / PC11 = RX | 115200 8N1，部分重映射 |
| 板载停车键 | PA12 | 输入上拉，低电平有效 |
| 晶振 | PD0 / PD1 | HSE |

定时器与外设实配：

| 项目 | 配置 | 结果 |
| --- | --- | --- |
| TIM1（电机 PWM） | PSC 0、ARR 65535 | 72 MHz / 65536 ≈ **1.10 kHz**，占空比 = CCR/65536 |
| TIM8（舵机 PWM） | PSC 71（1 MHz 计数）、ARR 20000 | **50 Hz**，1 个计数 = 1 µs |
| TIM2/3/4/5 | 编码器模式 TI12，IC 滤波 4 | 16 位计数，`encoder::delta_ticks()` 取增量 |
| SPI2 | Master、Mode 3、LSB first、256 分频 | APB1 36 MHz / 256 ≈ 141 kHz，20 ms 一轮询 |
| USART3 | 115200 8N1 | 每 500 ms 四行 |

电机是「一路 PWM + 两个方向脚」的 H 桥接法：`duty > 0` 拉 A、`duty < 0` 拉 B，幅值写 CCR。
换向时先断该路 H 桥 2 ms 再反向（`Driver/src/outputs.cpp`），避免反电动势灌进驱动。

---

## 3. 构建与烧录

```powershell
cmake --preset Debug
cmake --build --preset Debug
cmake --preset Release
cmake --build --preset Release
```

输出 `build/Debug/mechanical_era.elf` / `build/Release/mechanical_era.elf`。

烧录（ST-Link + OpenOCD）：

```powershell
openocd -f flash.cfg
```

调试用 VS Code 的 Cortex-Debug 配置 `Debug (OpenOCD)`（`.vscode/launch.json`，Live Watch 4 Hz）。

**标定版固件**：在 `CMakeLists.txt` 的 `target_compile_options` 里临时加 `-DARM_BRINGUP` 后重编重烧。
标完必须去掉并重烧正常版 —— 标定版把四路限位放开到 ±100、绕过 IK 与工作区，等于没有任何软件限位。

---

## 4. 运行时数据流

```
HAL_GPIO_ReadPin(Key) ─┐
ps2_update() ─► ps2_read() ─► mode_control_update(frame, now) ─┬─► output.drive ─► apply_motors() ─► motor_update()（PID）─► TIM1 + 方向脚
                    （20 ms 一帧 / 100 ms 断线）                └─► output.arm   ─► apply_servos() ──────────────────────► TIM8
                                                                      └─► report_status() / report_arm()（500 ms）─► USART3
```

- 主循环 1 ms；PS2 报文每 20 ms 换一帧，其余 19 轮沿用同一帧（边沿检测靠 `mode_control` 里的位图）。
- PS2 报文只解码一次（`ps2_protocol.cpp`），程序里按键位统一为 **1 = 按下**；左右摇杆都解。
- 时间由外部传入（`now_ms`）：`arm_pose` / `arm_joint` / `motor` 内部不读 `HAL_GetTick`。
- 调试统计（`ps2_debug`、`motor_status`）不参与控制决策。

---

## 5. 操作（v0.4：单模式）

采用 O 型麦轮布局。M1 左前、M2 右前、M3 右后、M4 左后；轮位与极性都在 `Include/car_config.hpp`
（`kMotorWheel` / `kMotorPolarity`）。

**没有模式切换**：底盘和机械臂同时受控，左手开车的同时右手随时摆臂。按键分工只有一张表：

| 输入 | 行为 |
| --- | --- |
| **左摇杆 Y / X** | 底盘前进后退 / 左右平移，死区 16，满偏 100% |
| **L1 / R1** | 底盘原地左 / 右转（`kRotateDutyPercent` = 80；同按 = 相抵） |
| **右摇杆 X / Y** | 机械臂末端笛卡尔速度：X 前伸 / 回收，Y 抬升 / 下压；平方律，满杆 120 mm/s，死区 8，松手即停 |
| **L2 / R2** | 夹爪 松 / 紧（servo[2]，600 %/s；**正行程 = 张开**，同按 = 相抵） |
| **← / →** | 腕 roll 左 / 右转（servo[3]，400 %/s；**正输出 = 左转**，同按 = 相抵） |
| **Start** | 机械臂回中立位（= 上电姿态 (221, 80)），**不动夹爪和腕** |
| `L3` + `R3` | 同按 ≥ 200 ms 锁定急停，再按一次解除 |
| ↑ / ↓ / Select / △ / ○ / ╳ / □ | 无功能（v0.4 删掉了预设与模式键） |

机械臂顶到边界不是停死，而是**贴边切向滑**（`Algorithm/src/arm_limit.cpp`：位置法沿摇杆方向缩步，
缩到底才交给关节域沿墙滑）。正对墙推时该帧判"走不动"，串口 `lim=1`。

扳机与方向键都是**开关量**（报文只解按键位，没有压力字节），夹爪与腕只能恒速动，行程靠按住时长。

**急停与失效**

- `L3` + `R3` 同按 ≥ 200 ms 锁定急停，再按一次解除；两键必须先都松开才能再次触发。
- 急停期间：底盘停转、机械臂冻结在当前姿态（不回中、不松爪），`Start` / 夹爪 / 腕全部不响应；
  停机期间按下的键不会被记住，解除后不会补执行。
- 手柄断线或有效报文超时 100 ms：电机停止，机械臂保持当前姿态（不回中）。
- 板上 Key（PA12）去抖 20 ms，按一次锁定、再按一次解除；锁定时**底盘停止输出、机械臂冻结在当前姿态**
  （与 `L3+R3` 同一条 `arm_pose_hold()` 语义，解除后继续走向原目标）。

**两条机械约束**

- 轴 0（大臂）/ 轴 1（小臂）没有手动 jog 入口：只能由笛卡尔解算驱动，
  单路标定走 `-DARM_BRINGUP` 编译开关（见 §3、§7）。
- 舵机没有编码器 = 开环：`S1..S4` 与串口的 `xy` 都是**命令值**，不是实测角度/实测末端。

---

## 6. 串口输出

USART3（PC10），115200 8N1，每 500 ms 四行：

```
PS2 online=1 mode=73 keys=0000 LX=128 LY=128 RX=128 RY=128 M=0,0,0,0 STOP=0 KEY=0 bad=0
PID4 target=0 ticks=0 pwm=0 stalled=0
M4HW-v1 req=0 ccr=1500 arr=65535 run=1 en=1 moe=1 oc=6 pa11=0 pb10=0 pb11=0 out=0,0 map=1A045
ARM S1=-19 S2=-51 S3=0 S4=0 xy=(190.0,10.0) tgt=(190.0,10.0) th=(-17.2,43.8) ok=1 lim=0 wall=0 neutral_ok=1 bu=0
```

- `mode=` 是 PS2 协议模式字（0x41 绿灯数字 / 0x73 红灯模拟 / 0x79 双震动）。
  v0.4 起没有操作模式，`op=` 已删。
- `LX/LY` 是左摇杆（底盘）、`RX/RY` 是右摇杆（机械臂）的原始 0..255 值，中位 128 ——
  上电第一件事就是看这四个数，确认极性与死区。
- `keys=` 是按键位图（低 16 位，1 = 按下），`bad=` 是校验失败的帧数，`STOP=` 是停车状态（急停 latch 或断线），
  `KEY=` 是板载 Key 去抖后的电平。
- `PID4` 是 M4 的闭环状态；`M4HW-v1` 是 TIM1/GPIO 的实配寄存器，用来对照「请求的占空比 vs 寄存器里真的是多少」。
- `S1..S4` 位置固定（标定手法依赖它）；`xy` 是 FK 回算的当前末端，`tgt` 是本帧解算用的目标，
  `th` 是连杆角；`ok`/`lim`/`wall` 三个**独立**标志：`ok=1` 精确命中（没缩步没裁角）、
  `lim=1` 一步都走不动（正对墙 / 墙角，整帧未下发）、`wall=1` 顶住边界但还在走（缩步 / 切向滑，已下发）；
  `neutral_ok` 是上电自检（`1` = 中立位可达、可以按 Start；`0` = 坐标填错或越限，按 Start 不动）；
  `bu=1` 表示这是 `ARM_BRINGUP` 标定版（正常版恒 0，标完看到 1 就是烧错了）。

---

## 7. 参数与标定清单（要填 / 要采集的值）

下面每个数都是「标定后该改的地方」；坐标类参数当前是占位值，顺序不能乱。

### 7.1 机械臂几何与标定（`Include/arm_config.hpp`）

| 项 | 现值 | 位置 | 怎么拿 |
| --- | --- | --- | --- |
| `upper_mm` / `fore_mm` | 76 / **168.43** | `kGeom` | 大臂轴心距；小臂 = 40.08 腕点连杆 + 128.35 工具（共线合并），**末端 = 夹爪尖**（抓取深度 0） |
| `shoulder.zero_deg` | 90.0 | `kGeom` | 钉死在 90°（竖直 = 0%），不随限位移动：θ1 的限位是策略量 |
| `elbow.zero_deg` | 45.0 | `kGeom` | **必须是行程中点**：θ2∈[−42,+132] ⇒ 半折 = 0% |
| `shoulder/elbow.deg_per_percent` | 0.9 | `kGeom` | `ARM_BRINGUP` 推到两个点（如 +30 / +60），角度差 = k，带符号 |
| `shoulder.range_min/max_deg` | **30 / 120** | `kGeom` | **策略限位**：只压在胸前一段。percent 范围 −66.7% ~ +33.3%。下方 3 条规划坐标（Reach/Retract/Place）会因此被钳住 |
| `elbow.range_min/max_deg` | **−42 / +132** | `kGeom` | 舵机 180° 行程两端各退 3°；前超伸 42°／后折叠 132°，内半径按侧不同 |
| `elbow_sign` | +1 | `kGeom` | 高肘（上吊）；+1 取肘点更高的一支，−1 整体镜像 |
| `kWorkspace` | −207/234, −1/243 | `arm_config.hpp` | **软边界**：可达域是 r ∈ [230.59, 244.43] 的窄环，框内够不着靠圆环钳位投影；x_min<0 让大臂能往车身后伸 |
| `kNeutralPose` | 中立位 **(221, 80)** | `arm_config.hpp` | 唯一的目标姿态；等于上电点（`kZeroPercent` 的 FK），按 Start 回这里 |
| `kZeroPercent[4]` | **−51.3 / −88.3** / 0 / 0 | `arm_pose.cpp` | 上电四路行程（S1/S2 落在中立位，S3/S4 居中） |
| 夹爪正负方向 | 正 = 张开 | `mode_control.cpp` | 标定第一件事：按 `L2`/`R2` 看方向，反了改 `gripper += 100` 的符号 |
| 腕正负方向 | 正 = 左转 | `mode_control.cpp` | `kWristLeftPercent = +100`；实物反了就对调这两行 |
| `sag_mm_per_100mm` | 0（关闭） | `kMotion` | 水平位测下垂：`下垂 mm / (x/100)`；作用在中立位/坐标入口的目标点上 |
| `cart_speed_mm_per_second` | 120 | `kMotion` | 手感，右摇杆满偏时的末端速度（原 50 太钝） |
| `slew_percent_per_second` | 600 | `kMotion` | 关节插值限速（编译期要过 4 倍余量自检：509 → 600） |
| `settle_percent` | 1.0 | `kMotion` | `at_target` 容差 |
| `jog_percent_per_second[4]` | 150/150/600/400 | `kMotion` | 肩/肘（占位）/夹爪/腕（原 200/150 太钝） |
| `stick_damping_mm_per_percent` | 0.2 | `kMotion` | 关节兜底阻尼 λ：只影响「顶住后沿边滑」。越小越跟手，奇异区越抖 |
| `stick_box_tol_mm` | 0.02 | `kMotion` | 矩形当墙的线性化残差容差：舵机一个步进 2.6 mm 的 1%。调 0 会被自己的残差判死、贴边整段不动 |

`kJointLimits` 不手填：由 `percent_of()` 从角度限位在编译期派生。改角度限位即可，别维护第二套百分比。

标定顺序：**量连杆 → 定零点 → 定比例 → 定限位 → 校验模型（推到 (221,80) 目测偏差 < 5 mm）
→ 上电不碰手柄看 `neutral_ok=1` → 按 Start 确认回到同一个姿态**。

`arm_config.hpp` 末尾有一整套 `static_assert`：连杆为正、`|L1−L2| > 10`、`zero_at_mid()`、
`span_within_travel()`（跨度 ≤ 200%）、两端余量为正、限位不越 ±100、工作区边界合理、
`x_max ≤ L1+L2`、`slew_ok()`、中立位在工作区内。
**改了几何/限位/工作区，中立位坐标要一起改**（并把 `sim/arm_core.js` 的默认几何同步），
否则直接编不过 —— 这是保护，不是麻烦。改完跑 `node sim/verify/struct_limit.js`：
它会拿 `arm_config.hpp` 的真值重算内半径、弧带厚度与限位余量。

### 7.2 底盘速度闭环（`Device/src/motor.cpp:17-38`）

这几个数在 `motor.cpp` 的匿名命名空间顶部，不在 `Include/` 里：

| 项 | 现值 | 含义 / 怎么拿 |
| --- | --- | --- |
| `kTicksAtFullSpeed` | 20.0 | 100% 目标对应「每个 10 ms 控制周期的编码器计数」。空载给 100% 跑 1 s，读 `PID4 ticks=` 反算 |
| `kTicksFilterAlpha` | 0.4 | 编码器增量的 EMA 系数：1 tick 量化跳变先滤掉再进 PID，噪声不被 Kp 放大 |
| `kProportionalGain` | 1.5 | 速度环 Kp（%/tick）。满速只有 20 tick，取 3.0 时 1 tick 就是 3% 占空比，偏敏感 |
| `kIntegralGain` | 8.0 | 速度环 Ki（%/tick/s） |
| `kIntegralLimit` | 12.5 | 积分限幅（抗饱和），与 Kp/Ki 一起整定 |
| `kOutputMaxPercent` | 100.0 | PID 输出上限 |
| `kFeedForwardGain` | 0.005 | 加速度前馈 %/(tick/s)：目标转速差分 × 该增益，满速阶跃约 10% 提前量；不对误差求微分 |
| `kUpdateMs` / `kMaxDtMs` / `kEncoderStallMs` | 10 / 50 / 300 | 控制周期 / dt 钳位 / 堵转判定窗口 |

### 7.3 舵机脉宽（`Driver/src/outputs.cpp:48-49`）

| 项 | 现值 | 含义 |
| --- | --- | --- |
| `kNeutralUs` | 1500 | 0% 对应的脉宽（四路共用） |
| `kSpanUs` | 1000 | ±100% 对应 ±1000 µs，即 **500～2500 µs** |

四路共用一张映射表，没有单路零点/限幅。上电前先确认舵机允许的脉宽范围，
再确认「0% = 装配中位」对四路都成立。

### 7.4 手感与安全（`Include/car_config.hpp`）

| 项 | 现值 | 含义 |
| --- | --- | --- |
| `kMecanumLayout` | O | 滚子 O 型；改 X 型会翻平移符号 |
| `kMotorWheel[4]` / `kMotorPolarity[4]` | 见文件 | 轮位与极性；`mix_drive` 有编译期校验（每个轮位恰好一次、极性 ±1） |
| `kCrosstalkGain[4]` | 全 0 | 每轮安装偏角 b = tanθ；`mix_drive` 按 `b·(strafe − c·forward)` 抵消装歪引起的串扰，全 0 = 未标定 |
| `kMaxDutyPercent` | 100 | 摇杆满偏占空比 |
| `kAxisDeadzone` | 16 | 底盘摇杆死区（原始 0..255 计数） |
| `kArmDeadzone` | 8 | 机械臂摇杆死区（要更精细） |
| `kRotateDutyPercent` | 80 | L1/R1 自转占空比 |
| `kEstopHoldMs` | 200 | L3+R3 同按判定的时间窗 |

---

## 8. 代码约定

- 公共类型用明确名称（`Ps2Frame`、`DriveCommand`、`ArmCommand`），函数用 `snake_case`。
- 配置集中在 `car_config` / `arm_config` 命名空间；文件内部细节用匿名命名空间。
  纯算法/对象级参数（PID 增益、满速计数）留在各自的 `.cpp` 里，不进几何配置文件。
- 普通结构体 + 自由函数：无动态分配、无继承、无通用硬件抽象框架。
- `.hpp` 声明接口，`.cpp` 实现行为；`Include/app.h` 是给 C 入口的薄桥接（必须 `extern "C"`）。
- HAL 句柄只在 `Core/Src/main.c` 定义，其它文件通过 `Include/hal_handles.h` 取声明。
- 注释统一 doxygen：文件头 80 列 banner + `@file` / `@brief`；类型与函数用
  `@brief` / `@details` / `@note` / `@param` / `@return`；单行字段说明写行尾 `//`。
- `.clang-format` 只格式化自编代码；`Core/`、`Drivers/` 的生成代码不要批量格式化。
- 手工入口只写在 `USER CODE` 区域。重新 CubeMX 生成后要复查：SPI2 的 Mode 3 / LSB / 256 分频
  （`main.c` 的 `USER CODE SPI2_Init 2` 有强制纠正段）、PS2_CS 初值、Key 上拉。
- **按键分工只写在 `Task/src/mode_control.cpp`**：换键位改那一个文件，别让按键判断漏到
  `arm_pose` / `drive_control` 里去（`drive_control` 只认"给定 forward/strafe/rotation"）。
- `build/` 是可重新生成的本机输出，不进版本库。

### 主机侧自检（不上板）

`Algorithm/`、`Device/arm_joint`、`Device/arm_pose`、`Task/mode_control` 都不 include HAL，
可以直接用 PC 的 g++ 编成 exe 跑。三套现成的（都在仓库根目录执行）：

```bash
# ① 按键映射与整条控制链：9 项断言（左/右摇杆、L1R1、L2R2、←→、Start、旧预设键无效、坐标入口）
g++ -std=c++14 -O2 -I Include -I Algorithm/inc -I Device/inc -I Task/inc sim/verify/keymap_test.cpp Task/src/mode_control.cpp Device/src/arm_pose.cpp Device/src/arm_joint.cpp Device/src/drive_control.cpp Device/src/arm_control.cpp Device/src/ps2_protocol.cpp Algorithm/src/arm_kinematics.cpp Algorithm/src/arm_limit.cpp -o sim/verify/keymap_test.exe && ./sim/verify/keymap_test.exe

# ② 摇杆限位（贴边滑）：与 sim/stick_limit.js 逐帧对拍 + 6 项行为断言
g++ -std=c++14 -O2 -I Algorithm/inc Algorithm/src/arm_limit.cpp Algorithm/src/arm_kinematics.cpp sim/verify/stick_probe.cpp -o sim/verify/stick_probe.exe && node sim/verify/stick_port_test.js

# ③ IK 逐点对拍（arm_core.js ↔ arm_kinematics.cpp）
g++ -std=c++14 -O2 -I Algorithm/inc Algorithm/src/arm_kinematics.cpp sim/verify/probe.cpp -o sim/verify/probe.exe && node sim/verify/compare.js
```

最近一次结果：① 9/9 PASS ② 6/6 PASS ③ PASS。
比上车试便宜得多：正逆解互逆误差、限位与 jog 会不会被绕过、急停/断线时是否真的冻结，都在这里验。

---

## 9. v0.4 改了什么（不兼容项）

| 项 | v0.3 | v0.4 |
| --- | --- | --- |
| 操作模式 | `Start` = 底盘、`Select` = 机械臂，两套互斥 | **单模式**：底盘 + 机械臂同时受控；`OperationMode`、`Select`、`ControlOutput::mode` 全删 |
| 机械臂摇杆 | 左摇杆（与底盘共用） | **右摇杆**（`right_x` / `right_y`，报文 5/6 字节重新解码） |
| 底盘自转 | `L2` / `R2` | **`L1` / `R1`**（扳机让给夹爪） |
| 夹爪 | `L2` / `R2`（仅机械臂模式） | `L2` / `R2`（一直可用） |
| 腕 roll | `L1` / `R1`（仅机械臂模式） | **`←` / `→`**（正输出 = 左转） |
| 预设姿态 | `kPoses[8]`，8 个按键各绑一条，带 gripper/wrist 两列 | **`kNeutralPose`**：只有中立位 xy；`Preset`/`Pose` 枚举、`kPoses[]`、绑定表、`arm_pose_request(index)` 全删，新增 `arm_pose_request_neutral()` |
| 方向键 ↑↓ | 平移按钮备份（80%） | 无功能（`kButtonDutyPercent` 一并删除） |
| 串口 | `op=DRV/ARM` | 删 `op=`，加 `RX/RY`；`poses=0x..` 改 `neutral_ok=0/1` |
| 上电点 / 中立位 | 上电点 = `kPoses[Home]` | 上电点 = `kZeroPercent`，Start 回到 `kNeutralPose`（同一点） |

删掉的东西没有留兼容层：想恢复"按模式切换"，得把 `OperationMode`、两个入口与
`ControlOutput::mode` 一起加回来 —— 也就是反向做一次这张表。
