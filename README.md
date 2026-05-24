# 中州烛龙战队 2026 工程机器人电控代码

## 概述

本仓库为中州烛龙战队参加 RoboMaster 2026 机甲大师赛的**工程机器人**电控固件代码。项目基于 STM32H723VGTx (ARM Cortex-M7) 主控，运行 FreeRTOS 实时操作系统，采用三层软件架构 (BSP → Module → Application)，通过发布-订阅消息中心实现应用间解耦通信。

## 仓库结构

本仓库包含三个子工程，对应工程机器人上的不同控制板：

```
gongcheng/
├── gongcheng_new_chassis/         # 底盘控制板 (单板模式)
├── gongcheng_new_receive_remote/  # 遥控接收板 (单板模式)
├── gongcheng_new_send_3/          # 云台通信板 (双板模式中的云台板)
└── README.md                      # 本文件 (总说明)
```

### 各子工程说明

| 子工程 | 板类型 | 功能说明 |
|--------|--------|----------|
| [gongcheng_new_chassis](gongcheng_new_chassis/) | `ONE_BOARD` | 单板控制整车，侧重底盘运动控制 (麦克纳姆轮运动学解算、功率限制、超级电容管理) |
| [gongcheng_new_receive_remote](gongcheng_new_receive_remote/) | `ONE_BOARD` | 单板控制整车，侧重遥控器信号接收与指令分发，适配工程机器人操作面板 |
| [gongcheng_new_send_3](gongcheng_new_send_3/) | `GIMBAL_BOARD` | 云台板 (双板架构上板)，负责云台控制、IMU 姿态解算、板间 CAN 通信、上位机视觉通信 |

### 两板架构

在双板模式 (`gongcheng_new_send_3` + 底盘板) 下：

- **云台板 (上板)**: 连接遥控器和上位机，运行 `robot_cmd` + `gimbal` + `shoot` 应用
- **底盘板 (下板)**: 连接裁判系统和底盘电机，运行 `chassis` 应用
- **板间通信**: 通过 CAN 总线传输 `message_center` 的发布-订阅消息

## 软件架构

```
┌─────────────────────────────────────┐
│          FreeRTOS 任务调度器          │
├─────────────────────────────────────┤
│  Application 层 (robot_cmd/gimbal/  │
│                  chassis/shoot)      │
│  ┌─────────── 消息中心 ───────────┐  │
│  │  发布-订阅模式，模块间解耦通信  │  │
│  └────────────────────────────────┘  │
├─────────────────────────────────────┤
│  Module 层 (电机驱动/IMU/裁判系统/   │
│             遥控器/超级电容/传感器)   │
├─────────────────────────────────────┤
│  BSP 层 (CAN/SPI/I2C/UART/PWM/ADC)  │
├─────────────────────────────────────┤
│  STM32H7xx HAL / CMSIS              │
└─────────────────────────────────────┘
```

### 核心模块

| 模块 | 说明 |
|------|------|
| **应用层** | |
| `robot_cmd` | 控制指令解析与分发，接收遥控器/上位机指令并转化为控制目标 |
| `chassis` | 底盘运动控制，麦克纳姆轮运动学解算 + 功率限制 |
| `gimbal` | 云台 Yaw/Pitch 控制 + IMU 姿态反馈 (EKF) |
| `shoot` | 发射控制 (摩擦轮 + 拨弹轮 + 弹舱盖) |
| **功能模块层** | |
| `message_center` | 发布-订阅消息总线，应用间解耦通信 |
| `motor` | 多类型电机驱动 (DJI M3508/M2006, DM, GO, HT04, LK9025, 舵机, 步进) |
| `imu` | BMI088 IMU 驱动 + 四元数 EKF 姿态解算 |
| `referee` | RoboMaster 裁判系统通信 + UI 绘制 |
| `remote` | DT7 遥控器接收 |
| `can_comm` | 板间 CAN 通信 |
| `super_cap` | 超级电容管理 |
| `daemon` | 看门狗/离线监控 |
| `master_machine` | 上位机视觉通信协议 |
| `buffer` | 时序缓冲 (消除电控-视觉通信相位差) |
| `algorithm` | PID 控制器、卡尔曼滤波器、CRC 校验 |

## 开源致谢

本项目基于以下开源项目改造：

- **湖南大学岳麓战队基础框架** ([hnuyuelurm/basic_framework](https://gitee.com/hnuyuelurm/basic_framework)) — 提供了完整的软件架构设计、三层分层思想和开发教学，是本项目的核心基础
- **南昌航空大学洪鹰战队框架** ([LitzJ/basic_framework_mc02](https://gitee.com/LitzJ/basic_framework_mc02)) — 基于湖大框架移植到 STM32H723 平台的适配版本

感谢以上战队的开源贡献！

## 开发环境

| 工具 | 用途 |
|------|------|
| STM32CubeMX | 外设配置与 HAL 代码生成 |
| VSCode | 代码编辑 |
| Ozone | 在线调试 |
| mingw32 + arm-none-eabi-gcc | 交叉编译 |
| arm-none-eabi-objcopy | 固件格式转换 (.elf → .hex/.bin) |

详细的开发环境搭建教学请参考：[湖大开源文档](https://gitee.com/hnuyuelurm/basic_framework)

## 构建

每个子工程独立构建：

```bash
cd gongcheng_new_chassis
make

cd ../gongcheng_new_receive_remote
make

cd ../gongcheng_new_send_3
make
```

编译产物 (`build/` 目录下)：

- `Basic_Framework_MC02.elf` — ELF 调试文件
- `Basic_Framework_MC02.hex` — Intel Hex 烧录文件
- `Basic_Framework_MC02.bin` — 二进制烧录文件
- `Basic_Framework_MC02.map` — 内存映射文件

## 烧录注意事项

烧录前请确认 `robot_def.h` 中的开发板类型定义与实际硬件一致：

- 单板控制整车 → `#define ONE_BOARD`
- 底盘板 (双板架构下板) → `#define CHASSIS_BOARD`
- 云台板 (双板架构上板) → `#define GIMBAL_BOARD`

三种定义只能存在一个，存在冲突时编译会自动报错。

烧录时注意各板的硬件接口配置不要混淆，尤其关注 CAN 总线 ID 分配和 UART 端口映射。

## 本版主要修改 (相对开源框架)

1. **时序缓冲模块 (`buffer`)**: 消除电控与视觉通信因缺少时间戳导致的相位差，支持保存变量 0~20 个周期的历史数据
2. **底盘功率限制**: 根据裁判系统数据动态限制电机输出功率，确保符合比赛规则
3. **工程机器人专属适配**:
   - 增加机械爪/自定义机构控制 (`motor_claw_state`, `motor_custom_state`)
   - 增加操作面板开关控制 (`motor_remote_ctl_1/2`, `SA`, `SE`)
4. **多板架构支持**: 实现了单板和双板 (云台板+底盘板) 的灵活切换

## 许可证

详见各子工程中的 [LICENSE](gongcheng_new_chassis/LICENSE) 文件。
