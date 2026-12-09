# H750_STW_Learning

自研双向绳驱关节模块的台架工程。当前用 STW 8 驱动卷轮、M2006 4 调预紧、DM-IMU 测远端摆臂。先验证机构，再选定一个关节进行适配，长期目标是以自研机构驱动全身关节并实现协同控制。

先看 [当前交接](HANDOFF.md)。自己读代码从 [STATUS 8 和 POS 走读](docs/03_系统架构.md) 开始，实验原件、图与汇报见 [实验索引](experiments/README.md)。协作与文件路径约定见 [AGENTS.md](AGENTS.md)。

## 功能与状态

- 双 CAN、多节点配置、非阻塞启停及批量位置接口继续保留。八台 STW 的台架验证是历史版本的成果，现有默认配置为七台 STW 加一台 M2006。当前研究台架主要装 8 号和 4 号。
- 串口中断收发、总线诊断、板载软件急停、主机链路看门狗及节点健康检查：代码存在；各项验证范围见进度与历史交付说明。
- IMU数据解析、只读快照、CANRAW诊断、姿态预览及位置跟随已纳入历史提交；现场验证范围以HANDOFF和最新日志为准。
- M2006+C610 ID4 已用来调预紧，当前按速度和点动时长操作。预紧位移、方向和停止的定量验收见 [开发进度](docs/06_开发进度.md)。
- FF/TQ力矩探针：代码存在，力矩实际效果和人体助力未完成验收。
- 同级 `H750_VariableStiffness` 是另一个预紧电机方案，使用 M3508+C620，且 IMU 总线安排不同。历史台架记录和构建物须和对应工程配对。

## 结构

```text
Core/                       CubeMX初始化、主入口与中断
Drivers/                    HAL/CMSIS
00ProjectRoot/0_BoardBSP/    CAN、UART、按键
00ProjectRoot/1_Devices/     STW、M2006、DM_IMU 协议
00ProjectRoot/3_Algorithm/   MotionObserver
00ProjectRoot/4_Application/ 管理、串口应用、IMU演示与跟随、自检
00ProjectRoot/SimTest/       假CAN BSP和板上模拟测试
cmake/                      工具链和生成构建配置
docs/                       维护中的知识库
experiments/                实验记录入口
tools/research_app/         Python 桌面工作台
tools/workbench/            历史浏览器工作台
tests/                     电脑上运行的测试入口
build/                      本地构建产物，不提交
```

保留 `.ioc`、链接脚本、启动汇编、CMake配置和现有资料路径，不搬源码到新 `src/`。

## 环境与编译

### Windows 电机实验工作台

Windows 双击本机构建的 `build/ResearchAppPositionSpeed/H750-Research.exe`。选 COM 口连接，或先点「模拟实验」。程序使用 pyserial 直连，数据保留在本机。已连接时点「启用操作」，等待固件确认 2 秒主机失联保护。

- 点「展开设备列表」查看所有电机的编号、类型、总线和状态。点行切换当前控制对象，点「绘图」独立选择电机曲线。小窗口优先完整展示设备表，收起表后回到之前的操作页。设备和限值由固件 `NODES` 提供。
- 手动调试支持位置滑条松手下发、数值输入和相对实际角度点动。连续调速用两端有正负号的滑条，输入与反馈统一为输出轴 RPM。STW 换向先给零速，等待实测速度回落。M2006 以速度指令启动 0.2–10 s 点动，调速不会延长点动期限，停止后查看实测速度。STW 限时力矩仍沿用 TQ，切换时会解除位置保持。
- 点「开启 IMU」查看 Pitch、Roll、Yaw、三轴角速度和加速度。装在远端摆臂时选择对应姿态轴，必要时反向，在机械参考姿态点「设摆臂零点」。曲线显示摆臂相对角和驱动轴角度，记录按主机收到串口数据的时间对齐。
- 「实验预设 → 位置序列」可设置运行条件、编辑并重排步骤、查看目标确认与保持进度。旧位置 JSON 继续可用。力矩序列与 MIT 阻抗模式已列在选择器中，等待各自的固件、预设字段与执行器。位置序列先让 STW 回到 IDLE 并设零，启用操作并校对目标和台架行程，再选择保存目录开始。固件 `PVEL <ID> <输出轴度每秒>` 使用梯形轨迹。实测到位并保持后进入下一步，完成后保持最后位置。所需反馈失鲜、到位超时或操作停止时会请求 IDLE 并记录结果。4 号丝杠预紧以手动设定，填写预紧备注。
- 每次实验建立独立目录，保存 `recipe.json`、`samples.csv` 和 `run.json`，可以单独导出本轮图。实验流程使用新版 Debug 固件。
- 在「手动调试 → 位置」设置位置速度，再点「使能 · 位置保持」。改速度前先停到 IDLE。8 号默认 22.5°/s，当前 Debug 固件回报上限 45°/s。「手动调试」和「实验预设」都可点「用上限」填入回报值。显示「兼容 22.5 °/s」时，核对板上 Debug 固件并重新连接。位置滑条按节点角度范围显示刻度。
- 右侧「采集」集中开关各传感器。切换「曲线视图」时，各已开启的通道继续记录。可单看运动、IMU、六维力、绳索拉力、弹簧位移，或同屏查看拉力与位移。「对照卷轮 / 摆臂角」只在当前时间窗有角度时加入对应子图。实时图保持 30 s 窗宽，每个子图各自标时间。用底部时间条回看，点「回到实时」继续跟随最新数据。
- 实时图可导出 PDF/SVG 矢量图、600 dpi PNG 和包含单位、来源、时间的 CSV。力矩采集沿用 TSTREAM，每次采集一个 STW 节点，实际回包依赖驱动器。关闭程序或停止后先核对 IDLE / 零电流回报；固件主机失联保护设置直到复位或手动更改。
- 「开启六维力」采集 HKVL-75 主动上报六轴值。选「六维力」视图可同时看卷轮/摆臂角、三轴力和三轴力矩。实验预设运行前打开采集，六轴会写进本轮 `samples.csv`。固件、接线和首轮状态检查见 [接线](docs/09_硬件接线与设备配置.md) 与 [串口指令](docs/10_串口指令与接口说明.md)。
- 「开启绳索拉力」采集 P1 变送器的 CH1 左绳与 CH2 右绳，并切到「绳索拉力」视图。两路均以克为单位标定，工作台乘以 0.00980665 显示 N，保留符号。实验前打开采集，本轮 CSV 记录变送器原值、双路拉力、帧号与 STM32 时间戳。断流后实时数值清空，曲线在失效处断开。 [双环形力接线](docs/12_台架接线记录.md#5-双环形力传感器与数字变送器)
- 「开启弹簧位移」采集左右 TR11。首次上电时显示 ADC，打开「零点 / 标定」，在参考位置设置左右零点，再对每侧分别施加已知的压缩量并标定。输入正值定义压缩为正。每路校准完成后即可显示相对零点的 mm。固件重启后重新标定，实验前先开启采集。CSV 保留两路原始 ADC、有效毫米值与 STM32 时间戳。 [TR11 接线](docs/12_台架接线记录.md#4-左右-tr11-50-mm-位移传感器)

跨设备源码启动和打包（Python 3.12，先安装依赖）：

```powershell
python -m pip install -r tools/research_app/requirements.txt
python tools/research_app/main.py
python -m pip install pyinstaller==6.22.3
python -m PyInstaller --onefile --windowed --name H750-Research --distpath build/ResearchAppPositionSpeed --workpath build/ResearchAppPositionSpeedPackage --specpath build tools/research_app/main.py
```

旧的浏览器双轴演示保留在 `tools/workbench/`。

### STM32 固件

需要CMake（工程最低3.22）、Ninja、`arm-none-eabi-gcc`；当前STM32Cube环境记录GCC 14.3.1+st.2、CMake 4.3.1+st.1。详细安装与迁移检查见 [08](docs/08_开发环境与跨设备恢复.md)。工具加入PATH后在根目录执行：

```powershell
cmake --preset Debug -DMOTOR_MANAGER_SELFTEST=OFF -DMOTOR_MANAGER_SIMTEST=OFF
cmake --build --preset Debug
```

生成 `build/Debug/H750_STW_Learning.elf`。烧录通常使用ST-LINK/SWD及STM32CubeProgrammer；需人工确认固件种类、连接与实验条件，本文不自动执行。

## 测试

```powershell
cmake -S . -B build/SelfTest -G Ninja '-DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake' -DCMAKE_BUILD_TYPE=Debug -DMOTOR_MANAGER_SELFTEST=ON -DMOTOR_MANAGER_SIMTEST=OFF
cmake --build build/SelfTest
cmake -S . -B build/SimTest -G Ninja '-DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake' -DCMAKE_BUILD_TYPE=Debug -DMOTOR_MANAGER_SELFTEST=OFF -DMOTOR_MANAGER_SIMTEST=ON
cmake --build build/SimTest
```

这两种构建需在目标板执行并读取串口结果；仅构建成功不能宣称PASS。历史389 PASS不是当前新增IMU用例的结果。硬件接线及功能步骤见 [09](docs/09_硬件接线与设备配置.md)、[10](docs/10_串口指令与接口说明.md)。

## 文档索引

- [背景](docs/01_项目背景.md) / [目标与验收](docs/02_研究目标与验收标准.md)
- [架构](docs/03_系统架构.md) / [技术路线](docs/04_技术路线.md)
- [决策](docs/05_关键技术决策.md) / [进度](docs/06_开发进度.md) / [问题记录](docs/07_问题与解决记录.md)
- [开发环境](docs/08_开发环境与跨设备恢复.md) / [台架接线记录](docs/12_台架接线记录.md) / [硬件配置](docs/09_硬件接线与设备配置.md) / [串口命令](docs/10_串口指令与接口说明.md)
- [迁移检查报告](docs/11_迁移检查报告.md) / [实验索引](experiments/README.md)
- [阶段交接归档](docs/archive/2026-11-27_阶段交接记录.md) / [历史交付说明](DELIVERY-motor-config-and-start-timeout.md) / [学习记录](learnrecording.md) / [更新记录](CHANGELOG.md)

GitHub 基线包含固件、桌面上位机源码、依赖清单、测试和项目文档。在新设备按本页重新安装依赖并构建 EXE 与固件。原始实验数据、本地分析和其他工程副本按 [实验索引](experiments/README.md) 独立备份。
