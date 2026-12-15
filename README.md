# DIY270（STM32F103C8T6）空心杯四轴飞控系统

基于 **STM32F103C8T6**（64 KB Flash / 20 KB RAM）+ **FreeRTOS** 的 1S 有刷空心杯四轴无人机飞控固件。采用五层解耦闭环架构，集成 **1S 电池电压前馈解耦**、**PX4 风格级联姿态控制**、**MTF-02P 激光主导低空定高 + SPL06 气压计无缝切换**、**时序对齐陀螺去旋转光流定点悬停**、**一键起飞/两段式自动降落** 及 **内部 Flash 环形黑匣子**。

---

## 一、硬件平台与接口

| 模块 | 型号 / 规格 | 接口 / 引脚 |
| --- | --- | --- |
| 主控 MCU | STM32F103C8T6（72 MHz, 64 KB Flash / 20 KB RAM） | SWD 烧录 |
| 动力系统 | 1S 锂电 + 8520 有刷空心杯 + 减速齿轮 + AO4466 MOSFET | 4 路 ~18 kHz PWM：`PA0(M4 右后 CCW)`、`PA1(M2 右前 CW)`、`PB4(M1 左前 CCW)`、`PB5(M3 左后 CW)` |
| 惯性测量 | MPU6050（已内置 5 姿态球面拟合加速度零偏，支持重力水平免放平开机） | 软件 I2C（PB6 / PB7） |
| 气压高度 | SPL06-001 | 软件 I2C（PB6 / PB7） |
| 光流与测距 | MTF-02P（PX4 MAVLink v1，约 49 Hz，`OPTICAL_FLOW_RAD` + `DISTANCE_SENSOR`） | USART3（115200 8N1），箭头朝机头正前方 |
| 无线遥控 | nRF24L01（RF 频道 40，MAVLink v2 `RC_CHANNELS_OVERRIDE`，32 B 固定载荷，~500 Hz） | 硬件 SPI2（PB13–PB15） |
| 电池采样 | 分压电阻 ADC（200 Hz 连续读取 + 慢滤波前馈解耦） | ADC（PB0） |
| 诊断串口 | 1 Hz 遥测打印 + 开机自动导出上次飞行黑匣子 | USART1（PA9 / PA10，115200 8N1） |

---

## 二、五层解耦稳定飞行架构

```text
[层 5: 水平光流速度阻尼 / 松杆定点]  MTF-02P（60ms 陀螺延迟缓存去旋转 + 倾角校正激光高度换算）
          │  输出期望倾角 Roll_sp / Pitch_sp（限幅 ±5.5°，含慢速自动配平 I 项；打杆自动让权）
          ▼
[层 4: 高度闭环与模式机]             MTF-02P 激光主导低空定高 (2~220cm) ⇄ 无缝切换 SPL06 气压计
          │                          + 45→36 cm/s 起飞平滑斜坡（1.2m）+ 两段式自动/手动降落自锁
          │  输出总推力指令 Thrust_cmd
          ▼
[层 3: 姿态级联控制]                 外环纯 P 角度环 → 内环测量值滤波微分 PID + 条件抗饱和
          │  输出三轴力矩指令 Roll_cmd / Pitch_cmd / Yaw_cmd
          ▼
[层 2: 1S 电池电压前馈解耦]          200Hz 慢滤波 k_bat = clamp(3.70 / V_lpf, 0.96, 1.18)
          │                          飞行中单向防 VDDA 跌落虚高，混控前统一缩放四轴指令
          ▼
[层 1: 优先级退饱和混控]             0.6s 两段软起转 → Roll/Pitch(±220) > Thrust > Yaw(±160) 退饱和 → 18kHz PWM
```

### 编译期功能总开关（`User/wSystem.h`）

所有核心能力均提供单行编译期总开关，便于分级验证与回退：

- `CFG_STRICT_IMU_BOOT_CAL`：开机静止门控（陀螺 `< 4.0 deg/s`、加速度 `< 0.80 m/s²`）
- `CFG_VBAT_FEEDFORWARD`：1S 电池电压前馈解耦（基准 `CFG_VBAT_REF_V = 3.70f`，范围 `0.96~1.18`，飞行中单向向下跟踪防 `VDDA` 跌落虚高）
- `CFG_SMOOTH_TOF_ALTITUDE`：低延迟激光测距主导定高 + 分段起飞平滑斜坡（`45 → 36 cm/s`）+ 速度环积分抗饱和
- `CFG_OPTIC_FLOW_XY_CTRL`：光流速度阻尼与慢速自动配平（`Kp=0.065`, `Ki=0.030`，松杆 `0.25 s` 平滑渐入）
- `CFG_OPTIC_FLOW_POS_HOLD`：空中 `FLYING` 态松杆刹停后自动锁定原地定点（过阻尼设计，打杆或偏航 `>15°` 自动重锁新点）
- `CFG_RC_ROLL_ENABLE` / `CFG_RC_ROLL_INVERT`：`CH9` 左摇杆左右横滚通道使能与一键反相
- `CFG_CTRL_MODE_FRAMEWORK`：可扩展自主控制模式框架，当前内置 3 个模式：
  1. **`CTRL_MODE_ONEKEY_TAKEOFF`**：`CH3` 一键起飞至固定高度 **`1.2 m`**（`CFG_TAKEOFF_HEIGHT_CM = 120.0f`）并自动悬停；
  2. **`CTRL_MODE_ONEKEY_LAND`**：`CH3` 一键两段式缓降并触地自锁；
  3. **`CTRL_MODE_ROUNDTRIP_1M`**：空中按 **`CH8`（前微调键）** 记住当前起点与航向 → 前飞 **`1.0 m`**（`CFG_MISSION_FWD_DIST_CM = 100.0f`）→ 停稳 → 自动返航回起点定点悬停（支持再次按 `CH8` 取消、拨动摇杆立即接管）。

---

## 三、遥控通道与飞行操作

### 通道定义（MAVLink v2 `RC_CHANNELS_OVERRIDE`，32 字节）

| 通道 | 对应控制 | 说明 |
| --- | --- | --- |
| `CH1` | 右摇杆上下（油门） | `1000~2000`；起飞前须拉到最底（`≤1100`）；起飞后推入中位激活手动升降与手动降落 |
| `CH2` | 左摇杆上下（俯仰） | `1000~2000`，中位 `1500`，死区 `±25`，量程 `±11°`（含轻度三次方 expo） |
| `CH9` | 左摇杆左右（横滚） | `1000~2000`，中位 `1500`，死区 `±25`，量程 `±11°`（兼容旧 8 通道发射端默认回中） |
| `CH3` | 左按键（模式 1 & 模式 2） | 锁定态按 1 次解锁（四灯常亮）；解锁地面态按 1 次一键起飞至 `1.2 m`；空中再按 1 次自动降落 |
| `CH4` | 右按键（急停上锁） | 任意状态立即停桨上锁并落盘黑匣子 |
| `CH5 / CH7` | 右/左微调键 | 偏航右转 / 左转（执行自主任务时按下会立即接管） |
| `CH8` | 前微调键（模式 3） | 空中悬停态按 1 次触发“记住起点 → 前飞 1 m → 返回起点”；途中再按取消并原地停稳 |
| `CH6` | 后微调键 | 预留扩展后续自主模式 |

### 安全保护与黑匣子

- **200 Hz 快速保护**：500 ms 遥控断链（`RC_LOST`）、`>45°` 持续 100 ms 或 `>60°` 瞬时翻覆（`TILT`）、三轴 `NaN/Inf`（`NAN`）、连续 20 次 IMU 读取失败（`IMU_FAIL`）、解锁后地面 10 s 未起飞超时（`TIMEOUT`）。
- **内部 Flash 环形黑匣子**：占用 Page 63（`0x0800FC00`, 1 KB），记录最后 28 帧（`0.35 s/帧`，覆盖约 `9.8 s`）姿态、融合高度、目标高度、激光测距、光流速度/质量、电池电压、垂直速度、推力与四路 PWM；下次开机通过 USART1 自动打印。

---

## 四、目录结构

```text
├── User/               # 系统入口 (main.c)、全局编译开关 (wSystem.h) 与 FreeRTOS 周期任务 (wSystem.c)
├── FLIGHT/             # 核心飞控算法：姿态/光流 PID (cPID)、电压前馈与混控/黑匣子 (cPower_control)、模式状态机 (wMode_control)
├── Application/        # 传感器采集校准 (cSensor)、高度融合 (wEstimation)、遥控解析 (cRemote)、nRF/MAVLink (cNrf_mode)
├── Algrithm/           # 通用滤波/PID (wCommonAlg)、欧拉角/四元数/Mahony (wEuler)、矩阵/卡尔曼
├── HARDWARE/           # MPU6050、SPL06、nRF24L01、PWM 电机、ADC 电压、内部 Flash 驱动
├── Module/             # MTF-02P 光流测距解析 (wOpticFlow, wMTF02P) 与 MAVLink v2 头文件
├── Bus/ Middle/ System/# 软件 I2C、SPI、UART、BSP 板级封装
├── CMSIS/ FWLib/ FreeRTOS/ # STM32F1 标准外设库与 FreeRTOS 内核
├── Project/            # 飞控 Keil MDK-ARM 工程文件 (Temple.uvprojx)
├── Transmitter/        # 配套 STM32F103C8T6 遥控发射端源码与 Keil 工程（支持 CH9 横滚摇杆 + 500Hz MAVLink v2）
├── tests/              # 主机 GCC 单元测试 (PID 积分/电压前馈/往返任务回归测试、MTF-02P 解析测试)
└── docs/               # 联调审计与里程碑交接报告
```

---

## 五、编译与测试

### 1. Keil MDK-ARM（ARMCC V5.06）编译

打开 `Project/Temple.uvprojx`（飞控）或 `Transmitter/Project/Temple.uvprojx`（遥控发射端）直接构建，或命令行编译：

```powershell
# 飞控固件
& "C:\keil_v5\UV4\UV4.exe" -j0 -b "Project\Temple.uvprojx" -o "Project\build.log"
# 遥控发射端固件
& "C:\keil_v5\UV4\UV4.exe" -j0 -b "Transmitter\Project\Temple.uvprojx" -o "Transmitter\Project\build.log"
```

> **资源参考（全功能开启，`-O2`）**：Flash 压缩末端 `0x0800F1CC`（距黑匣子页 `0x0800FC00` 余量 `2,612 B`），静态 RAM `20,272 / 20,480 B`（`FreeHeap ≈ 2,888 B`）。

### 2. 主机 GCC 单元测试

```powershell
gcc -std=c99 -Wall -Wextra -Werror -Itests/stubs -IAlgrithm/inc tests/test_pid_integral.c Algrithm/src/wCommonAlg.c -lm -o test_pid.exe && .\test_pid.exe
gcc -std=c99 -Wall -Wextra -Werror -Itests/stubs -IModule/inc tests/test_mtf02p.c Module/src/wMTF02P.c -lm -o test_mtf02p.exe && .\test_mtf02p.exe
```

---

## 六、实飞验证记录（全功能最终版）

- 连续飞行 **72.5 秒**，全程支持一键起飞至 **`1.2 m`**、手动俯仰/横滚/偏航/升降、松杆 `0.7 s` 内平稳刹停并自动锁入光流定点（`flg=0xC2`）、以及自动/手动两段式缓降触地自锁（`reason=LAND`）；
- 定点悬停期间高度稳定在 **`116~121 cm`**（目标 `120 cm`），偏航锁定在 **`±0.6°`** 以内，全程 **0 次横滚/俯仰/偏航混控饱和**；
- 飞行中单向电压防虚高保护全程将 `k_bat` 稳定锁在 **`96%`**，彻底杜绝满电起飞推力不足及带载 `VDDA` 微跌导致的推力塌陷。
