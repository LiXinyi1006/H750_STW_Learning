# H750_STW_Learning

自研双向绳驱关节模块的台架工程。当前用 STW 8 驱动卷轮、M2006 4 调预紧、DM-IMU 测远端摆臂。先验证机构，再选定一个关节进行适配，长期目标是以自研机构驱动全身关节并实现协同控制。

接续开发先看 [HANDOFF.md](HANDOFF.md)，查当前台架进度、实验证据和下一步。 [AGENTS.md](AGENTS.md) 记录协作约定，[实验索引](experiments/README.md) 记录原始数据、图表和汇报的位置。

## 功能与状态

- 双 CAN、多节点配置、非阻塞启停及批量位置接口继续保留。八台 STW 的台架验证是历史版本的成果，现有默认配置为七台 STW 加一台 M2006。当前研究台架主要装 8 号和 4 号。
- 串口中断收发、总线诊断、板载软件急停、主机链路看门狗及节点健康检查：代码存在；各项验证范围见进度与历史交付说明。
- IMU数据解析、只读快照、CANRAW诊断、姿态预览及位置跟随已纳入历史提交；现场验证范围以HANDOFF和最新日志为准。
- M2006+C610 ID4 已用来调预紧，当前按速度和点动时长操作。丝杠回零、按毫米定位和预紧档位重复性仍待量化。 [当前交接](HANDOFF.md#当前代码与实验证据)
- FF/TQ力矩探针：代码存在，力矩实际效果和人体助力未完成验收。
- 同级 `H750_VariableStiffness` 是另一个预紧电机方案，使用 M3508+C620，且 IMU 总线安排不同。历史台架记录和构建物须和对应工程配对。

## 工程目录怎么读

```text
Core/                        CubeMX 初始化、主入口和中断
Drivers/                     STM32 HAL/CMSIS，供固件编译使用
00ProjectRoot/0_BoardBSP/     CAN、UART、LCD、按键的底层收发与驱动
00ProjectRoot/1_Devices/      STW、M2006/C610、DM-IMU、HKVL-75、环形力变送器的协议与设备逻辑
00ProjectRoot/3_Algorithm/    MotionObserver 动作观测
00ProjectRoot/4_Application/  串口命令、电机管理、各传感器采集、跟随演示和 LCD 状态页
00ProjectRoot/SimTest/        假 CAN 收发层和板上模拟测试
cmake/                       工具链和 CubeMX 构建配置
tools/research_app/           当前 Python 桌面工作台源码
tools/workbench/              历史浏览器工作台
tests/                       电脑上运行的回归测试
docs/                        常用技术文档，历史版本在 archive/
experiments/                 实验数据、图表和汇报的位置索引
thesis/、【4】原理图尺寸图/    仓库内参考论文和硬件资料
build/                       本地产物，含 ELF 和工作台 EXE，可从源码重建
```

根目录的 `H750_STW_Learning.ioc` 管时钟、引脚和外设配置。`CMakeLists.txt` 和 `CMakePresets.json` 管编译目标，`startup_stm32h750xx.s` 和 `STM32H750xx_FLASH.ld` 用于芯片启动和内存布局。

| 想找什么 | 从哪里开始 |
|---|---|
| 固件上电后怎么运行 | [Core/Src/main.c](Core/Src/main.c) 初始化外设，普通固件在主循环调用 `MotorTest_Process()`。`MotorTest` 沿用早期调试时的名字，现在是正常串口命令的入口。 |
| 点一下工作台，8 号怎么转 | 按钮经 USART1 发出 `POS 8 …`，`MotorTest` 解析，`MotorManager` 检查状态和限位并换算单位，`STW_Motor` 编成 SIMPLE 帧，最后经 `0_BoardBSP/FDCAN` 送到 CAN2，由驱动器内置位置环执行。 [STATUS 8、PVEL 和 POS 走读](docs/03_系统架构.md#先读懂三条命令) |
| 改电机编号、方向、减速比或限位 | [motor_config.c](00ProjectRoot/4_Application/MotorManager/motor_config.c)。4 号 M2006 的预紧控制单独放在 [4_Application/M2006](00ProjectRoot/4_Application/M2006/)。 |
| 查接线或数据从哪来 | 先看 [开发板引脚表](docs/12_台架接线记录.md#1-开发板引脚速查)，再到 `1_Devices/` 查协议，到 `4_Application/` 查采集与状态。双 TR11 走 ADC，应用在 [SpringDisplacement](00ProjectRoot/4_Application/SpringDisplacement/)。 |
| 改工作台或实验预设 | [main.py](tools/research_app/main.py) 是界面入口，[session.py](tools/research_app/session.py) 管串口会话，[protocol.py](tools/research_app/protocol.py) 解析反馈，[experiment.py](tools/research_app/experiment.py) 执行实验步骤，[figures.py](tools/research_app/figures.py) 画图。 |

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
- 「开启六维力」采集 HKVL-75 主动上报六轴值。选「六维力」视图可同时看卷轮/摆臂角、三轴力和三轴力矩。实验预设运行前打开采集，六轴会写进本轮 `samples.csv`。 [六维力接线](docs/12_台架接线记录.md#3-hkvl-75-六维力传感器) · [串口指令](docs/10_串口指令与接口说明.md)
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

这两种构建的通过结果以各自在目标板上的串口日志为准。历史 389 项通过的结果对应当时的用例。 [台架接线](docs/12_台架接线记录.md) · [串口命令](docs/10_串口指令与接口说明.md)

## 文档索引

- 研究与实验 · [研究路线与验收](docs/02_研究目标与验收标准.md) · [实验索引](experiments/README.md)
- 开发与排查 · [系统架构与代码走读](docs/03_系统架构.md) · [关键决策](docs/05_关键技术决策.md) · [常见问题](docs/07_问题与解决记录.md) · [开发环境与跨设备恢复](docs/08_开发环境与跨设备恢复.md)
- 接线与调试 · [台架接线和硬件配置](docs/12_台架接线记录.md) · [串口指令与接口](docs/10_串口指令与接口说明.md)
- 历史记录 · [项目与实验归档](docs/archive/) · [精简前的背景、路线、进度、接线与迁移报告](docs/archive/2026-12-12_文档整合前/) · [历史交付说明](DELIVERY-motor-config-and-start-timeout.md) · [学习记录](learnrecording.md) · [更新记录](CHANGELOG.md)

GitHub 基线包含固件、桌面上位机源码、依赖清单、测试和项目文档。在新设备按本页重新安装依赖并构建 EXE 与固件。原始实验数据、本地分析和其他工程副本按 [实验索引](experiments/README.md) 独立备份。
