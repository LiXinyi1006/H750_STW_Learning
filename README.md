# H750_STW_Learning

STM32H750VBT6 电机控制学习与外骨骼执行层原型。最终面向搬运、行走助力；当前通过串口管理八台SIMPLE协议电机，并接入DM-IMU-L1验证单关节姿态到位置目标的映射。

新会话入口：[AGENTS.md](AGENTS.md) → [HANDOFF.md](HANDOFF.md) → 本文 → 相关专题文档。

## 功能与状态

- 双CAN、八节点、统一方向/减速比/软件零点/限位、非阻塞启停、批量位置目标：代码存在，历史提交和用户反馈记录台架验收。
- 串口中断收发、总线诊断、板载软件急停、主机链路看门狗及节点健康检查：代码存在；各项验证范围见进度与历史交付说明。
- IMU数据解析、只读快照、CANRAW诊断、姿态预览及位置跟随：当前未提交代码。用户已反馈接收和预览正常；实际跟随完成情况待复核。
- FF/TQ力矩探针：代码存在，力矩实际效果和人体助力未完成验收。

## 结构

```text
Core/                       CubeMX初始化、主入口与中断
Drivers/                    HAL/CMSIS
00ProjectRoot/0_BoardBSP/    CAN、UART、按键
00ProjectRoot/1_Devices/     STW电机、DM_IMU协议
00ProjectRoot/3_Algorithm/   MotionObserver
00ProjectRoot/4_Application/ 管理、串口应用、IMU演示与跟随、自检
00ProjectRoot/SimTest/       假CAN BSP和板上模拟测试
cmake/                      工具链和生成构建配置
docs/                       维护中的知识库
experiments/                实验记录入口
build/                      本地构建产物，不提交
```

保留 `.ioc`、链接脚本、启动汇编、CMake配置和现有资料路径，不搬源码到新 `src/`。

## 环境与编译

需要CMake（工程最低3.22）、Ninja、`arm-none-eabi-gcc`；当前STM32Cube环境记录GCC 14.3.1+st.2、CMake 4.3.1+st.1。详细安装与迁移检查见 [08](docs/08_开发环境与跨设备恢复.md)。工具加入PATH后在根目录执行：

```powershell
cmake --preset Debug -DMOTOR_MANAGER_SELFTEST=OFF -DMOTOR_MANAGER_SIMTEST=OFF
cmake --build --preset Debug
```

生成 `build/Debug/H750_STW_Learning.elf`。烧录通常使用ST-LINK/SWD及STM32CubeProgrammer；需人工确认固件种类、连接与实验条件，本文不自动执行。

## 测试

```powershell
cmake -S . -B build/SelfTest -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake -DCMAKE_BUILD_TYPE=Debug -DMOTOR_MANAGER_SELFTEST=ON -DMOTOR_MANAGER_SIMTEST=OFF
cmake --build build/SelfTest
cmake -S . -B build/SimTest -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake -DCMAKE_BUILD_TYPE=Debug -DMOTOR_MANAGER_SELFTEST=OFF -DMOTOR_MANAGER_SIMTEST=ON
cmake --build build/SimTest
```

这两种构建需在目标板执行并读取串口结果；仅构建成功不能宣称PASS。历史389 PASS不是当前新增IMU用例的结果。硬件接线及功能步骤见 [09](docs/09_硬件接线与设备配置.md)、[10](docs/10_串口指令与接口说明.md)。

## 文档索引

- [背景](docs/01_项目背景.md) / [目标与验收](docs/02_研究目标与验收标准.md)
- [架构](docs/03_系统架构.md) / [技术路线](docs/04_技术路线.md)
- [决策](docs/05_关键技术决策.md) / [进度](docs/06_开发进度.md) / [问题记录](docs/07_问题与解决记录.md)
- [迁移检查报告](docs/11_迁移检查报告.md) / [实验索引](experiments/README.md)
- [历史交付说明](DELIVERY-motor-config-and-start-timeout.md) / [学习记录](learnrecording.md)

GitHub保存已提交文件与历史，不自动迁移完整聊天、本地依赖或未提交工作。远程已配置；私人仓库状态尚未核实。
