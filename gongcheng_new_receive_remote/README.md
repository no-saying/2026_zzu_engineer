# 中州烛龙战队 2026 工程机器人 - 遥控接收板

## 项目简介

本工程为中州烛龙战队 2026 赛季工程机器人的遥控接收板固件，基于 STM32H723VGTx 主控，运行 FreeRTOS 实时操作系统，负责接收遥控器/上位机指令并转发为机器人控制指令。

## 开发板配置

- **板类型**: `ONE_BOARD` (单板控制整车)
- **功能侧重**: 遥控器信号接收、指令解析与分发、操作面板控制
- **通信方式**: 串口发送视觉数据 (`VISION_USE_UART`)

## 开源致谢

本项目基于以下开源项目改造：

- **湖南大学岳麓战队基础框架**: [https://gitee.com/hnuyuelurm/basic_framework](https://gitee.com/hnuyuelurm/basic_framework) — 提供了完整的软件架构设计和开发教学
- **南昌航空大学洪鹰战队框架**: [https://gitee.com/LitzJ/basic_framework_mc02](https://gitee.com/LitzJ/basic_framework_mc02) — 基于湖大框架的 STM32H723 适配版本

感谢以上战队的开源贡献！

## 开发环境

- **代码生成**: STM32CubeMX
- **编辑器**: VSCode
- **调试器**: Ozone
- **编译工具链**: mingw32 + arm-none-eabi-gcc + arm-none-eabi-objcopy
- **硬件平台**: STM32H723VGTx (ARM Cortex-M7)

详细的开发环境搭建教学可参考湖大开源文档：[https://gitee.com/hnuyuelurm/basic_framework](https://gitee.com/hnuyuelurm/basic_framework)

## 软件架构

本工程采用三层软件架构：

- **BSP 层** (`bsp/`): MCU 外设驱动封装 (CAN, SPI, I2C, UART, PWM, ADC 等)
- **Module 层** (`modules/`): 板级设备驱动 (电机、IMU、裁判系统、遥控器、超级电容等)
- **Application 层** (`application/`): 机器人应用逻辑，包含四个并行应用：
  - `robot_cmd` — 控制指令解析与分发 (大脑)
  - `chassis` — 底盘运动控制 (麦克纳姆轮运动学 + 功率限制)
  - `gimbal` — 云台控制 (Yaw/Pitch 电机 + IMU 姿态反馈)
  - `shoot` — 发射控制 (摩擦轮 + 拨弹轮 + 弹舱盖)

应用间通过发布-订阅消息中心 (`message_center`) 进行解耦通信。

## 本版修改 (相对于开源框架)

- 新增 `buffer` 模块：消除电控与视觉通信时因缺少时间戳导致的相位差，可保存变量 0~20 个周期的历史数据
- 新增底盘功率限制功能：根据裁判系统数据动态限制电机输出，符合比赛规则要求
- 适配工程机器人操作面板：增加了自定义操作开关 (SA/SE) 的控制数据

## 目录结构说明

```
├── Core/           # STM32CubeMX 生成的 HAL 驱动代码 + FreeRTOS 配置
├── Drivers/        # CMSIS + STM32H7 HAL 库
├── Middlewares/    # FreeRTOS + USB 设备库
├── USB_DEVICE/     # USB CDC 虚拟串口
├── bsp/            # 板级支持包 (外设驱动封装)
├── modules/        # 功能模块层 (电机/传感器/通信等)
├── application/    # 应用层 (机器人控制逻辑)
└── build/          # 编译产物 (.elf, .hex, .bin, .map)
```

## 构建

```bash
make
```

编译成功后将在 `build/` 目录下生成 `Basic_Framework_MC02.elf`、`Basic_Framework_MC02.hex` 和 `Basic_Framework_MC02.bin`。

## 许可证

详见 [LICENSE](LICENSE) 文件。
