# Mini Industrial Measurement & Actuator（迷你工业测量与执行器）

**从零开始、零依赖的 C 语言实现**，涵盖工业测量与执行器技术。每个模块对应 MIT、Stanford 和 Purdue 等顶尖大学的相关课程，将教科书公式、ISO/GUM 标准规范和现场总线协议转化为可运行的 C 代码，实现理论与实践的桥接。

## 子模块总览

| 子模块 | 主题 | 参考课程 |
|--------|------|----------|
| [mini-analytical-ph-cond-sensor](mini-analytical-ph-cond-sensor/) | Nernst 方程、玻璃电极、电极常数、温度补偿、多点校准 | MIT 2.171, MIT 2.737 |
| [mini-control-valve-positioner](mini-control-valve-positioner/) | I/P 转换器、气动放大器、定位器自校准、阀门诊断、位置控制 | MIT 2.171, MIT 6.302 |
| [mini-flow-level-measurement](mini-flow-level-measurement/) | 流量计校准、流量计算与补偿、差压/非差压传感器、工业物位测量 | MIT 2.171, Purdue ME 575 |
| [mini-measurement-uncertainty-cal](mini-measurement-uncertainty-cal/) | GUM A/B 类评估、蒙特卡洛传播、校准曲线、合格评定、量值溯源 | MIT 2.171, Stanford ENGR205, Purdue ME 575 |
| [mini-pneumatic-hydraulic-actuator](mini-pneumatic-hydraulic-actuator/) | 执行器动力学与 ODE 仿真、力/位置控制、执行器选型计算 | MIT 2.737, MIT 2.171 |
| [mini-smart-instrument-hart-ff](mini-smart-instrument-hart-ff/) | HART 协议、基金会现场总线 H1/HSE、EDD/DDL、智能仪表诊断与校准 | MIT 2.171, Purdue ME 575 |
| [mini-temperature-pressure-sensor](mini-temperature-pressure-sensor/) | 数字孪生传感器模型、工业诊断、压力传感器建模、校准、数字滤波 | MIT 2.171, MIT 2.737 |
| [mini-vfd-variable-frequency-drive](mini-vfd-variable-frequency-drive/) | FOC、DTC、无传感器控制、抗积分饱和 PI、磁链观测器、PWM 调制 | MIT 2.171, MIT 6.302 |

## 设计理念

- **零外部依赖** — 纯 C（C99/C11），仅使用 `libc` 和 `libm`
- **模块自包含** — 每个目录自带 `Makefile`、`include/`、`src/`、`examples/`、`demos/`、`tests/`
- **标准驱动设计** — 实现 ISO/IEC 17025、GUM（JCGM 100/101）、IEC 61158、HART FSK 物理层等国际标准
- **实用演示程序** — 传感器校准、阀门定位器整定、变频驱动控制、不确定度评定、现场总线通信

## 构建方式

每个模块相互独立。进入模块目录后运行：

```bash
cd mini-analytical-ph-cond-sensor
make all    # 构建全部
make test   # 运行测试
```

需要 **GCC** 和 **GNU Make**。

## 项目结构

```
mini-industrial-measurement-actuator/
├── mini-analytical-ph-cond-sensor/     # pH 与电导率传感器，Nernst 方程，电极常数，缓冲液校准
├── mini-control-valve-positioner/      # I/P 转换器，气动放大器，定位器自校准，阀门诊断
├── mini-flow-level-measurement/        # 流量计校准，流量计算与补偿，物位测量
├── mini-measurement-uncertainty-cal/   # GUM 不确定度框架，蒙特卡洛传播，合格评定，量值溯源
├── mini-pneumatic-hydraulic-actuator/  # 执行器动力学与 ODE 仿真，力/位置控制，选型计算
├── mini-smart-instrument-hart-ff/      # HART 协议，基金会现场总线，EDD/DDL，智能仪表校准
├── mini-temperature-pressure-sensor/   # 数字孪生传感器，预测性诊断，压力传感器建模与校准
└── mini-vfd-variable-frequency-drive/  # FOC，DTC，无传感器控制，PI 抗积分饱和，磁链观测器，PWM 调制
```

## 许可证

MIT
