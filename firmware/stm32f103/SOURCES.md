# 来源与许可

Control2 的 GPIO/外设生成文件、功率板适配、有限动作门控、串口协议、电流 PI 和 REF 补偿基于本机同级 motor-control 的固定快照 `c1c16f32c9513d554cd0db894f37f45440ef2da9`。复制保留原作者文件头。Control2 的 SMO、PLL、I/f 状态机和速度调节在本项目实现。

板卡连接参考黄铮（best_pureer）的 [stm32_foc_2](https://gitee.com/best_pureer/stm32_foc_2) 快照 `672e32f1005d9019140d1a9c754fb8ca2e8eedde`。原工程作者自定义 FOC、DSP 源码和原 Keil 配置未导入。MCU 初始化基于 CubeMX 6.12.0 和 STM32Cube FW_F1 1.8.6，源码随文件保留 ST 条款。本项目的 TIM1 配置移除了已废弃的 CC4 比较通道，CubeMX 工程同步修改。

- [vendor_sources.json](vendor_sources.json) 保存原厂文件来源和 SHA-256。原 STM32F1 HAL 为 1.1.10，补充 TIM 等文件来自 STM32Cube FW_F1 1.8.6。
- [HAL 许可](Drivers/STM32F1xx_HAL_Driver/LICENSE.txt) 和 [BSD-3-Clause 全文](LICENSES/ST-BSD-3-Clause.txt)。
- [CMSIS Core 许可](Drivers/CMSIS/LICENSE.txt) 和 [STM32F1 Device 许可](Drivers/CMSIS/Device/ST/STM32F1xx/LICENSE.txt)。
- 算法背景可参照 [Microchip AN4398](https://www.microchip.com/en-us/application-notes/an4398) 和 [Imperix I/f 启动说明](https://imperix.com/doc/implementation/i-f-startup-method)。未导入对应演示代码。
