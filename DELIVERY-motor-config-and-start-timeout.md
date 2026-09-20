# 交付说明：电机配置表拆分 + 方向统一 + 启动总超时

**最后更新**：2026-09-20 20:26
**范围**：`4_Application/MotorManager` 配置与运行状态分离、初始化校验、方向与限位统一、位置/速度启动总超时；以及四轮外部核验与首次真机测试提出的修正
**约束遵守**：保留所有已有未提交修改，未覆盖或回退；**未烧录、未提交 Git**

> ### 最新一轮从第 9 节开始
>
> 文档按写入时间往下堆，**越靠后越新**。没读过的部分从这里跳：
>
> - **第 9 节**（2026-09-20 20:26 最后写入）—— **首次真机运行 SimTest**：
>   90 PASS / 1 FAIL，唯一失败 S8.7 的诊断（谁清除了 `run_requested`、
>   为什么这是对的）、S8 断言重写（12 → 18 条）
>
> 第 1–5 节是 2026-09-19 的原始交付，第 6 / 7 / 8 节是前三轮核验修正，都不用重看。

### 修订记录

| 写入时间 | 写了什么 | 位置 |
|---|---|---|
| **2026-09-20 20:26** | 首次真机运行 SimTest（90 PASS / 1 FAIL）；S8.7 诊断为测试期望值写错而非代码缺陷；S8 断言 12 → 18；汇总行文案与 3 条 `-Wsign-conversion` 一并清掉 | 第 9 节 |
| 2026-09-20 19:42 | 第三轮核验：速度目标拆"待发送 / 已入队"两份记录；零速度不入记录；S3 补 4 条、新增 S9（7 条）；状态查询注释改正 | 第 8 节 |
| 2026-09-20 19:36 | 三条核验发现的完整说明；章节口径统一；补"需要你定夺的两件事" | 第 7 节、文末 |
| 2026-09-20 19:12 | 第二轮核验修正：模拟排空与发送结果拆成两个输入、S6 补运行中调速、新增 S7/S8、措辞更正 | 第 7 节 |
| 2026-09-19（当日具体时刻未记录） | 第一轮核验修正 6 条；第 3 / 4 节数字更新 | 第 6 节 |
| 2026-09-19（当日具体时刻未记录） | 原始交付：配置表拆分、方向统一、启动总超时 | 第 1–5 节 |

> **状态一览**：三个构建都编译链接通过、0 警告。
> **SimTest 已在真机跑过一轮**：91 条里 90 条通过，唯一失败 S8.7 已查明是
> 测试期望值写错（详见第 9 节），修正后 **95 条待重跑**。
> **SelfTest 仍未运行**；**硬件验收一项未做**。
> 下文第 9 节之前凡是"覆盖"都指代码里写了这条断言，不是跑出来的结果。

---

## 1. 文件变更及设计说明

### 新增

| 文件 | 说明 |
|---|---|
| `00ProjectRoot/4_Application/MotorManager/motor_config.h` | 固定配置表的类型、容量常量、错误枚举、校验函数声明 |
| `00ProjectRoot/4_Application/MotorManager/motor_config.c` | 默认配置表 + `MotorConfig_Validate` |
| `00ProjectRoot/SimTest/bsp_can_sim.{h,c}` | 模拟用的板级 CAN 实现（一帧都不发） |
| `00ProjectRoot/SimTest/motor_manager_simtest.{h,c}` | 模拟总线测试入口 |

`motor_config.h` 刻意不 include 任何 HAL 头，只依赖 `stdint.h`，因此可以"先校验、后碰硬件"。校验函数不改动传入的表、不打印、不依赖内部全局状态。

### 修改

`motor_manager.h` / `motor_manager.c` / `motor_test.c` / `motor_manager_selftest.c` / `CMakeLists.txt` / `Core/Src/main.c`

核验修正阶段又改了 `00ProjectRoot/0_BoardBSP/FDCAN/bsp_can.{h,c}`（新增排空查询接口）
和 `bsp_can_sim.{h,c}`，详见第 6、7 节。

### 关键设计点

**配置与运行状态分离。** `MotorSlot` 用 `const MotorConfig *cfg` 取代原来的 `float gear_ratio`（指针指向调用方传入的表，省 224 字节 RAM）。软件零点、反馈、启停进度等运行状态全部留在管理模块私有区，配置表只读。槽位数组按容量上限定长，实际使用前 `node_count` 个。

**校验顺序是本次的关键点。** `MotorConfig_Validate` 排在 `BSP_CAN_Start` 和绑定循环**之前**。非法 `bus_index` 只要活到绑定循环，就会拿越界下标去索引 `can_buses[]`——那是随机崩溃，不是一条干净的报错。

**`MotorManager_Init` 变成薄封装**：`MotorManager_InitWithConfig(g_motor_config, MOTOR_CONFIG_DEFAULT_COUNT, ...)`，原有调用点不用改。

**方向同时作用于目标和反馈**，在 `GetStatus` 和 `PrepareTarget` 两处乘以同一个 `cfg->direction`：

```
输出轴角度     = 方向 × (电机轴反馈转数 − 软件零点转数) × 360 ÷ 减速比
电机轴位置目标 = 软件零点转数 + 方向 × 输出轴目标角度 × 减速比 ÷ 360
```

`out->position_rev` 保持驱动器原始符号不变，不在这里改。

**总超时判断放在闭环确认分支之前**，这是有意的：前面步骤若已耗掉 2 秒，闭环阶段的 1500 ms 会被推到总超时之后，此时应以总超时为准。两者同时生效，用不同的 `abort_reason` 区分。

**应用层初始化诊断。** 管理模块只回错误类型和下标，措辞留在应用层。这里有个必须处理的细节——`main.c` 拿到 `HAL_ERROR` 后进的 `Error_Handler` 第一件事是 `__disable_irq()`，而本工程串口发送完全由中断驱动，所以诊断必须在这里有限度地等发送排空（200 ms 上限），否则等于没打。

---

## 2. 新增配置参数与单位

| 字段 | 单位 | 约束 |
|---|---|---|
| `node_id` | — | 0..63，全表唯一 |
| `bus_index` | — | 0 = FDCAN1，1 = FDCAN2 |
| `gear_ratio` | 减速比 = 电机轴转数 ÷ 输出轴转数（8 表示电机轴 8 圈、输出轴 1 圈） | 有限且 > 0 |
| `direction` | — | 恰好 +1.0f 或 −1.0f |
| `min_angle_deg` / `max_angle_deg` | 度，相对软件零点 | 有限、min ≤ max、必须包含零点 |
| `max_velocity_rev_s` | 电机轴转/秒（沿用现有接口单位） | 有限且 > 0 |

默认表就是原来写死的值：**节点 8 → FDCAN1、节点 1 → FDCAN2，减速比 8、方向正向、位置目标 ±30°、速度上限 3**。

**没有**预置另外六台电机的占位条目——没接的电机不该出现在配置表里，否则会被当成"已配置但离线"，STATUS 里多出一堆不存在的电机，操作者分不清是没接线还是线断了。

速度接口单位未改，正负号按配置后的关节正方向解释，下发前应用方向；超过上限直接拒绝（`MOTOR_MGR_REJECTED_SPEED_LIMIT`），**不静默截断**。

---

## 3. 测试用例与实际结果

> ⚠️ **本节表格描述的是代码里写了什么，不是跑出来的结果。**
> 这台机器上没有任何可执行的 C 编译器（无 gcc / clang / cl / msvc），没有 qemu，
> `arm-none-eabi-gdb` 没有 `target sim`。**SimTest 已由你在板子上跑过一轮**，
> 实测结果见第 9 节（首轮 91 条：90 通过 / 1 失败，失败的那条是本节 S8 的期望值写错）；
> **SelfTest 仍未运行**。

> 条数是静态数出来的：先数 `Report(...)` 调用点，再把"逐节点比对"那处循环
> 和 11 次配置错误检查展开。SimTest 那一列已按第 9 节的修正更新到 95 条。

### `build/SelfTest`（`-DMOTOR_MANAGER_SELFTEST=ON`）— 101 个调用点，展开后 134 条

直接调用 `MotorManager_*`，不走串口命令层（那层的前置拦截会掩盖管理层的真实返回码）。全程不发帧，电机不动。

| 分组 | 展开后条数 | 覆盖 |
|---|---|---|
| 配置校验纯函数 | 39 | 零/负/NaN 减速比、方向 0 与 −0.5、限位颠倒与不含零点、速度上限 0 与 inf、节点 ID 64、重复 ID、通道越界、出参为 NULL |
| 未就绪守卫 | 20 | 全部控制接口返回 `NOT_INIT`、查询接口不误命中节点 0、`Process` 不踩空指针 |
| 就绪后离线拒绝 | 33 | `StartVelocity` / `SetZero` 在线检查、GROUP 重复节点整组拒绝且 `sent_count=0`、越界下标 |
| 八节点重绑定 | 21 | 逐条比对节点 ID 与所属通道（不含只比数量，那样会漏掉"绑错总线"） |
| 非法配置拒绝 | 14 | 初始化失败、保持未就绪、结构化诊断类型与下标、句柄为 NULL 时报"无配置错误" |
| 恢复默认配置 | 7 | 自检结束时板上留一个能正常工作的状态 |

### `build/SimTest`（`-DMOTOR_MANAGER_SIMTEST=ON`）— 95 条断言

用假 `bsp_can_sim.c` 替换真 `bsp_can.c`，可注入任意心跳/编码器帧、强制每次发送返回 `HAL_BUSY`、
按总线单独设定"发送结果"和"队列是否排空"。
每条用例开头都先"停下来再开下一条"——启动会占用运行标记，不先退出闭环，
下一条会被 `POSITION_MODE` 或 `BUSY` 挡下，测到的就不是它自己那件事。

| 用例 | 条数 | 覆盖 |
|---|---|---|
| S0 初始化 | 3 | 就绪、节点数、节点 ID |
| S1 方向 −1 换算 | 8 | 零点 1.0 转、反馈 1.25 转 → −11.25°，且 `pos_raw` 仍为 1.25；目标 +10° → 电机轴 0.77778 转 |
| S2 速度上限 | 7 | 3.0 放行、±3.5 拒绝、**一帧未发**、未被截断成 3.0、拒绝后不残留启动任务 |
| S3 队列持续满 + 心跳正常 | 11 | 总超时 3.0 s 触发（真机实测 3003 ms），区间 [3000, 6000] ms，全程 0 帧发出；**接受启动请求但目标帧始终没发出去时，"已下发记录"保持旧值 −1.0 / +1.0，不被未发送的新目标覆盖** |
| S4 启动途中停止 | 7 | 此后无 `SET_VELOCITY`、无闭环请求、无 READY 事件，停止流程本身仍完成 |
| S5 位置启动同样有界 | 6 | 位置链路的总超时同样在 [3000, 6000] ms 内触发 |
| S6 方向 −1 的速度语义 | 15 | 关节 +2 下发时驱动器收到 −2（且从未按原符号发过）；事件里 joint 值 +2、driver 值 −2；**运行中反向调速** −1.5 下发为 +1.5；**调速返回 `HAL_BUSY`** 时拒绝且已下发记录保持 −1.5 / +1.5 不变 |
| S7 停止的两道门 | 13 | 队列未排空时，即使心跳是新的、状态是 IDLE，也不得确认停止；随后队列排空但**没有新心跳**仍不确认；补上新心跳才确认 |
| S8 队列始终排不空 | 18 | 停止总超时 [2000, 4500] ms 后报"未确认"（真机实测 2003 ms），`stop_failed=1`、`stop_pending=0`；**四个启动/下发入口逐个验证仍被 `stop_step` 挡住**；队列恢复后重试停止被接受并确认成功、`run_requested` 随之释放。**不断言 `run_requested` 的中间值**，理由见第 9 节 |
| S9 启动零速度不算目标 | 7 | 启动序列那帧 `0.0` 确实已发出，但记录仍是上一次成功下发的 −1.0 / +1.0——既没被记成 0，也没被还没发出去的 +2.0 顶掉 |

假 BSP 一帧都不发，真实 FDCAN 外设从未 `HAL_FDCAN_Start`，所以构造"队列永远满"时**电机一根线都不会动**。只有 `HAL_OK` 的发送才写进日志——把 `HAL_BUSY` 的帧也记进去，"超速时未下发速度帧"那条用例就会被测成假通过。

S7/S8 里的"队列没排空"和"发送成功"是**分开设定**的两个输入：发送仍返回 `HAL_OK`
（帧确实进了队列），只是队列排不空——这正是真实 FIFO 有三个槽位时最容易出现、
也最难在真机上复现的那个中间状态。

### 未执行项

- **SelfTest 的全部断言**（只编译过，未运行）
- **SimTest 修正后的 95 条**（首轮 91 条跑过，见第 9 节；本轮改动后需重跑）
- **所有硬件验收**：两台电机实际运动、GROUP / STOP ALL、真机队列满、方向 −1 的真机正负一致性

按约定，硬件验收标准由你在硬件上确认，我不代为勾选。

---

## 4. 编译结果

| 构建 | FLASH | DTCMRAM | 警告 |
|---|---|---|---|
| `build/Debug`（正常固件） | 75704 B / 57.76% | 5952 B | 0 |
| `build/SelfTest` | 66988 B / 51.11% | 5880 B | 0 |
| `build/SimTest` | 63908 B / 48.76% | 7704 B | 0 |

另做了一轮严格警告编译：

```
-Wextra -Wconversion -Wsign-conversion -Wdouble-promotion -Wformat=2
-Wcast-qual -Wshadow -Wundef -Wswitch-enum -Wmissing-prototypes -Wstrict-prototypes
```

六个改动/新增源文件**项目代码零警告**，剩余全部来自 CMSIS 的 `cachel1_armv7.h`。

### 复现构建

```bash
export PATH="/c/Users/lixinyi/AppData/Local/stm32cube/bundles/gnu-tools-for-stm32/14.3.1+st.2/bin:\
/c/Users/lixinyi/AppData/Local/stm32cube/bundles/ninja/1.13.2+st.1/bin:$PATH"
CMAKE="/c/Users/lixinyi/AppData/Local/stm32cube/bundles/cmake/4.3.1+st.1/bin/cmake.exe"

# 正常固件
"$CMAKE" --build build/Debug

# 直接调用自检 / 模拟总线测试（新建目录时需带 -DCMAKE_TOOLCHAIN_FILE=cmake/gcc-arm-none-eabi.cmake）
"$CMAKE" -S . -B build/SelfTest -G Ninja -DCMAKE_BUILD_TYPE=Debug -DMOTOR_MANAGER_SELFTEST=ON
"$CMAKE" --build build/SelfTest
```

---

## 5. 正常固件确认

- `build/Debug/CMakeCache.txt`：`MOTOR_MANAGER_SELFTEST:BOOL=OFF`、`MOTOR_MANAGER_SIMTEST:BOOL=OFF`
- `build/Debug/build.ninja` 编入的项目源只有：`bsp_can.c`、`bsp_uart.c`、`stw_motor.c`、`motor_config.c`、`motor_manager.c`、`motor_test.c` —— **两个测试目录一个都没进去**
- `MOTOR_CONFIG_DEFAULT_COUNT` 为 2，表内只有节点 8 和 1
- 两个测试选项在 CMake 里互斥，同时打开会 `FATAL_ERROR`

**未烧录、未提交 Git。**

---

## 6. 第一轮核验修正　`2026-09-19 写入`

外面提的 5 项，加上数出来的一处文档错误，共 6 条。

**改动范围（更正）**：这一轮**不是**只改测试和文档。第 2 项改了板级 BSP 的接口
（新增 `BSP_CAN_TxQueueDrained`），第 4 项改了管理模块的速度目标存放方式和事件
载荷字段——都是生产代码，固件行为确实跟着变了。准确的说法是：**电机目标的换算
结果和正常情况下的下发值没有变化**（同样的请求、同样的方向、同样的减速比，
发出的还是同一个数），变的是停止流程的排空查询走了哪一层、速度事件报的是
关节方向还是驱动器方向。这样表述才和改动对得上。

### 1) 模拟心跳长度错误，测试无法建立在线状态

`motor_manager_simtest.c` 注入的心跳是 6 字节，而 `Motor_ParseFrame`
（`stw_motor.c:138`）只接受满 8 字节的帧，其余一律丢弃且没有声音——电机一直离线，
后面每一条用例都跟着失败。改成 8 字节，**没有放宽真实解析器**。
注释里写清楚了"长度必须是 8"和丢帧是无提示的，避免再被改回去。

### 2) 停止流程依赖真实 CAN 寄存器，模拟下不确定

`motor_manager.c` 的 `MOTOR_STOP_DRAIN` 直接调 `HAL_FDCAN_GetTxFifoFreeLevel`
并比较 `Init.TxFifoQueueElmtsNbr`。模拟 BSP 没有模拟这个查询，读到的是真实外设
（在本构建里从未 `HAL_FDCAN_Start`）的状态，排空判断就成了不确定的。

新增板级接口：

```c
uint8_t BSP_CAN_TxQueueDrained(FDCAN_HandleTypeDef *can);
```

把"剩余空闲数 == 队列深度"这一步收进 BSP 内部，管理模块只问"排空了吗"。
真实版本读硬件，句柄为 NULL 或外设未启动时返回 0（当成没排空，让上层走自己的超时，
而不是误判成已完成）。

> **这一段的初版结论是错的，已在第 7 节更正。** 初版让模拟版的排空回答由
> `SimCan_SetSendResult()` 一个输入源推出来（发得出去 = 排空），理由是
> "发得出去却排不空"在真实硬件上不存在。这个理由不成立：`HAL_OK` 只代表帧
> **进了队列**，队列里恰恰因此有东西，两者方向是相反的。现改为两个字段分开控制。

### 3) 超时测试计时起点偏晚，正确实现也会被判失败

原来 S3/S5 的顺序是"调用启动接口 → 打印结果（内含 10 ms 延时）→ 记录起点"。
管理器是在**接受请求**那一刻开始计时的，测试晚记十几毫秒，管理器 3000 ms 准时超时，
测试只量到两千九百多，`elapsed >= 3000` 判失败——把对的实现判成提前超时。

改成**在调用启动接口之前记录起点，中途不重新计时**。

### 4) 方向为 −1 时，串口正反转提示反了

请求关节正向 +3、配置方向 −1：下发 −3 是对的，但 `SPEED_READY` 事件里带的是
下发值，应用据此提示就成了`MOTOR REVERSE`。

拆成两个字段，不再混用：

```c
typedef struct {
    ...
    float velocity_rev_s;        /* 用户请求的关节方向，应用提示正反转用这个 */
    float velocity_driver_rev_s; /* 乘过方向后实际发给驱动器的值，对总线报文用这个 */
} MotorManager_EventInfo;
```

`MotorSlot` 内部同样拆成 `speed_joint_rev_s` / `speed_driver_rev_s`。
运行中调速那条路径**发送成功才记录**，发失败时保留旧值，
免得事件报出一个从没发出去过的速度。

### 5) 减速比注释写反了

`motor_config.h` 里写成"电机轴转数 × 减速比 = 输出轴转数"，方向反了。
换算代码本身是对的，错的只有注释和本文档的参数表：

```c
/* 减速比 = 电机轴转数 ÷ 输出轴转数。
 * 减速比为8表示：电机轴转8圈，输出轴转1圈。
 * 所以输出轴转数 = 电机轴转数 ÷ 减速比，是个越除越小的关系。
 */
```

### 6) 断言条数：之前报的 105 是错的

上一版本文档里写"SelfTest 105 条断言"，那个数既不是调用点数、也不等于执行数，
是数错的。实际是 **101 个 `Report()` 调用点**，展开"逐节点比对"那处循环（8 次）
和 11 次 `CheckConfigError`（每次内部有 2 条）之后，一次全绿运行约 **134 条**。
SimTest 由 38 条增到 **44 条**（新增 S6 的 6 条）。第二轮又补到 **80 条**，见第 7 节。

第 3 节的数字已按这个改正。要强调的是：这些数是**静态数出来的**，
不是跑出来的——本机没有可执行的编译器/模拟器，两个测试一次都没运行过。

### 第一轮改动的文件

| 文件 | 改了什么 |
|---|---|
| `00ProjectRoot/0_BoardBSP/FDCAN/bsp_can.h` / `.c` | 新增 `BSP_CAN_TxQueueDrained()`，真实版读硬件 |
| `00ProjectRoot/SimTest/bsp_can_sim.h` / `.c` | 实现模拟版排空判断（**初版把排空绑在发送返回值上，错，第 7 节已改**） |
| `00ProjectRoot/SimTest/motor_manager_simtest.c` | 心跳改 8 字节、计时起点前移、S2 补停止、新增 S6 |
| `00ProjectRoot/4_Application/MotorManager/motor_manager.c` | 排空判断走 BSP、速度目标拆 joint/driver |
| `00ProjectRoot/4_Application/MotorManager/motor_manager.h` | 事件结构增加 `velocity_driver_rev_s` 并说明两者区别 |
| `00ProjectRoot/4_Application/MotorManager/motor_config.h` | 减速比注释改正 |
| `00ProjectRoot/4_Application/MotorTest/motor_test.c` | `SPEED_READY` 提示注释说明报的是关节方向 |
| 本文档 | 第 3 节数字改正、第 4 节编译结果更新、新增第 6 节 |

### 一处**没有**改的地方

`MotorManager_GetBusStatus` 里还有三处直接调 `HAL_FDCAN_*`（读协议状态、错误计数、
RX FIFO 占用）。按同样的分层理由它们也该走 BSP，但这次没动，原因是：
这三处只读诊断信息，不参与任何控制判断，失败时函数自己返回 `valid = 0`，
模型/真机两种情况下都不会改变电机的行为。封装的收益只有形式上的整齐，
所以留到以后顺手做，没有混进这次修正。

### 顺带修掉的：S2 起不来

心跳修好之后 S2 会立刻失败——S1 结束时电机停在位置保持上
（`run_requested` 和 `position_requested` 都是 1），S2.1 的
`StartVelocity` 会被 `POSITION_MODE` 挡下，测到的就不是速度上限了。
在 S2 开头补了"请求停止 → 等停稳"，并把这条约束写进了文件头的用例说明。

### 第一轮重新编译（3 个构建，0 警告）

这一轮完成时的数字（SimTest 那时是 61172 B / 46.67%，7696 B DTCMRAM），
最新数字见第 4 节和第 7 节。

六个改动源文件在严格警告集下**项目代码零警告**，剩余警告全部来自 CMSIS 的
`cachel1_armv7.h`。

### 第一轮结束时仍然没有执行

这一轮改的主要是**测试代码本身**，因此测试依旧只做到编译链接通过，一条都没运行过
（本机没有可执行的 C 编译器/模拟器）。上面的修正解决的是"一旦跑起来就会失败"
的问题，不等于"已经跑通"。硬件验收同样未做。

---

## 7. 第二轮核验修正　`2026-09-20 19:12 写入，19:36 补充`

**改动范围（如实说明）**：本轮修改涉及**生产代码、测试和文档**。
电机目标换算及正常下发值保持不变；调整了**停止排空查询接口**、**未启动状态处理**和
**速度事件语义**。尚未完成运行测试及硬件回归。

### 1) 模拟层不能把"允许入队"当成"已经排空"

上一轮把模拟版的排空回答绑死在发送返回值上（`SimCan_SetSendResult()` 一个输入源：
发得出去 = 排空）。理由是"发得出去却排不空在真实硬件上不存在"——**这个理由不成立**。

真实发送队列有三个槽位，于是至少有三种状态：

1. 队列有空位，`HAL_FDCAN_AddMessageToTxFifoQ` 返回 `HAL_OK` —— 帧只是**进了队列**；
2. 帧还没轮到发送，队列**仍然没排空**；
3. 后续通信异常时，帧可能继续在队列里等着。

`bsp_can.c:55` 的注释原本就写着 `HAL_OK` 只代表报文入队，不等于对方收到或执行。
把两件事绑成一个开关，方向恰好是反的，也正好使 S7 里"命令已入队、但还没发完"
这段等待无法被验证——而那恰恰是停止流程里唯一真正需要等待的部分。

改成分开控制、按 CAN1/CAN2 分别保存：

```c
/* bsp_can_sim.h */
void SimCan_SetSendResult(uint8_t bus_index, HAL_StatusTypeDef result);
void SimCan_SetTxQueueDrained(uint8_t bus_index, uint8_t drained);
```

`bsp_can_sim.c` 里对应两个独立字段（`send_result` / `drained`），`drained` 默认 1
（模拟层没有时间轴，默认认为帧发出去就离开队列），要构造"一直发不完"就在请求
停止之前显式压成 0。

同时补上**未注册/未启动**的处理：`BSP_CAN_Send` 和 `BSP_CAN_TxQueueDrained` 对
未登记或未 `BSP_CAN_Start` 的句柄一律按真实版本的方式返回（`HAL_ERROR` / 0）。
之前模拟层忽略句柄，和真实版本不一致——用例忘了 `SimCan_RegisterBus` 时，
真实版本必然失败，模拟版却会"成功"。

新增的两个用例（S7 共 13 条、S8 共 14 条）见第 3 节的表：

| 场景 | 断言结果 |
|---|---|
| IDLE 已入队、队列未排空，期间一直收到 IDLE 心跳 | 不得报告停止确认（S7.3–S7.5） |
| 随后队列排空，但还没有新心跳 | 仍不确认（S7.6–S7.7） |
| 补上一条更新的 IDLE 心跳 | 这时才确认（S7.8–S7.12） |
| IDLE 已入队、队列始终不排空 | 停止总超时后报"未确认"，不冒充成功（S8.3–S8.9）；队列恢复后重试可确认（S8.10–S8.13） |

S7 里心跳**故意按 IDLE 报**（真机上这时驱动器多半还在闭环里，因为 IDLE 命令还没
轮到发送）。这样是把"队列没排空"以外的理由全部排除掉——心跳是新的、状态是 IDLE、
节点在线，只差队列这一件事，实现若漏掉排空判断就会立刻确认，用例才抓得住它。

### 2) S6 覆盖补全（6 条 → 15 条）

S6 原来只验证了启动路径（方向 −1、请求 +2、下发 −2、事件返回 +2）。补上：

- **运行中反向调速**：关节 −1.5 → 驱动器收到 +1.5，且从未按原符号发过（S6.7–S6.9）。
  只测启动路径的话，更新路径的方向换算可以整个写反而不被发现——而那是操作者
  平时最常用的那条路。
- **调速返回 `HAL_BUSY`**：返回 `MOTOR_MGR_REJECTED_TX_BUSY`、一帧未发出、
  已下发记录保持 −1.5 / +1.5 不变（S6.12–S6.15）。"记录已下发值"和"记录用户想要的
  值"是两回事，写成后者会让操作者看到一个根本没发出去的转速。
- 为了让"记录有没有更新"能从外部观察到，`MotorManager_Status` 增加两个字段
  `command_joint_rev_s` / `command_driver_rev_s`（软件记录的目标速度，与
  `velocity_rev_s` 这个实测转速是两回事）。

**单位澄清**（写进了头文件和 `motor_manager.h`）：速度值仍是**电机轴转/秒**，
只有正负号按**关节正方向**解释，不是输出轴转/秒。以减速比 8 为例，请求 2 表示
输出轴 0.25 转/秒——换算到输出轴还要再除以减速比，别把这里当成已经除过的结果。

### 3) 交付说明的措辞更正

第 6 节开头"以下改动全部在测试代码和文档里 / 固件的运行行为没有变化"是不准确的：
那一轮确实改了生产 BSP、管理模块和事件载荷。已在第 6 节开头改正，本节开头也按
实际情况写明本轮范围。

### 一处如实记下的遗留语义（没有改）

`command_joint_rev_s` / `command_driver_rev_s` 是"**最后一次成功下发的目标**"，
不是"当前生效的目标"：停止流程走完之后（`IDLE_CONFIRMED`）这两个值**不会清零**，
仍保留停机前那次数值。判断电机在不在转要看 `run_requested`，不能只看这两个数非零。

这不是本轮要修的东西（核验只要求"失败时不更新"），改它属于调整对外语义，
所以只把这条写进 `motor_manager.h` 的字段注释，没有动代码。

> **后续（19:42 更新）**：已定**保留历史值**，见第 8 节和文末。
> 第 8 节同时把"记录 = 最后一次成功入队"这条语义改对了——
> 这是保留历史值能成立的前提。

### 第二轮改动的文件

| 文件 | 改了什么 |
|---|---|
| `00ProjectRoot/SimTest/bsp_can_sim.h` / `.c` | 按总线分开保存模拟状态；发送结果与队列排空拆成两个输入；未登记/未启动的句柄按真实版本拒绝 |
| `00ProjectRoot/SimTest/motor_manager_simtest.c` | S6 补运行中反向调速与 `HAL_BUSY` 失败；新增 `PumpSilent`、S7、S8；处理 `SimCan_SetSendResult` 的新签名 |
| `00ProjectRoot/4_Application/MotorManager/motor_manager.h` | `MotorManager_Status` 增加 `command_joint_rev_s` / `command_driver_rev_s`，写明单位与"停止后不清零"的语义 |
| `00ProjectRoot/4_Application/MotorManager/motor_manager.c` | `GetStatus` 填充上面两个字段 |
| 本文档 | 第 3 / 4 节数字更新；第 6 节开头与第 2 项的结论更正；新增第 7 节和文末"需要你定夺的两件事" |

### 第二轮重新编译（3 个构建，0 警告）

| 构建 | FLASH | DTCMRAM |
|---|---|---|
| `build/Debug` | 75704 B / 57.76% | 5952 B |
| `build/SelfTest` | 66988 B / 51.11% | 5880 B |
| `build/SimTest` | 63908 B / 48.76% | 7704 B |

七个改动/新增源文件（`bsp_can.c`、`bsp_can_sim.c`、`motor_config.c`、
`motor_manager.c`、`motor_manager_selftest.c`、`motor_test.c`、
`motor_manager_simtest.c`）在严格警告集下**项目代码零警告**，剩余警告全部来自
CMSIS 的 `cachel1_armv7.h`。

### 第二轮结束时仍然没有执行

**测试仍未运行**，只做到编译链接通过：本机没有可执行的 C 编译器或模拟器，
三个构建都是交叉编译产物，`arm-none-eabi-gdb` 没有 `target sim`。
新增的 S7/S8 是**代码就绪**，不是**已经跑通**——它们本身也可能有写错的地方，
只有真的跑一遍才能知道。硬件验收同样一项未做。

---

## 8. 第三轮核验修正　`2026-09-20 19:42 写入`

**改动范围（如实说明）**：本轮修改涉及**生产代码、测试和文档**。
电机目标换算、方向换算和正常情况下的下发值都保持不变；调整的是
**"速度目标记录"的写入时机**（多出一个"待发送"状态）和**状态查询字段的注释语义**。
尚未完成运行测试及硬件回归。

### 1) 启动请求还没发，就覆盖了"最后一次成功下发"的记录

原来 `MotorManager_StartVelocity` 在接受请求时立刻执行：

```c
slot->speed_joint_rev_s  = velocity_rev_s;
slot->speed_driver_rev_s = slot->cfg->direction * velocity_rev_s;
```

而 `GetStatus` 把这两个字段当作 `command_*` 直接返回。问题是**接受请求时一帧都还没发**：
队列若从这里一直满到总超时，`GetStatus` 会报出一个从没上过总线的目标速度，
和头文件承诺的"最后一次成功下发"正好相反。S6 只测了运行中调速失败，
没覆盖首次启动失败这条路。

**改法**：把"待发送目标"和"最后成功入队的目标记录"拆成两对字段。

```
speed_pending_joint_rev_s / speed_pending_driver_rev_s   启动任务等着发的那一个
speed_joint_rev_s         / speed_driver_rev_s           最后一次真的入队成功的
```

- 接受启动请求 → **只写待发送**；
- `SPEED_START_SET_VELOCITY` 这一步从待发送取值发；
- 只有这一帧返回 `HAL_OK` 之后，才把待发送落到"已下发记录"，紧接着发 `SPEED_READY`。

落到代码里就是一句话：记录写在 `next_step == SPEED_START_NONE` 那里。
全流程只有 `SET_VELOCITY` 这一步会把 `next_step` 置成 `NONE`，
所以"记录只在目标帧入队成功后写"是结构上保证的，不靠人工记得。

**启动过程中的零速度命令的记录规则（本次明确）**：
`SPEED_START_ZERO` 发的那帧 `0.0` **不记录**，无论成败。
它是启动序列自己的保护动作（不让驱动器重新闭环时沿用里面的旧速度），
不是操作者要的目标。记进去会出现两种坏结果：目标还没发出去而记录报 0；
上一条历史值被一帧保护动作抹掉。

运行中调速那条路径**没有**"待发送"这一步——帧在同一句话里就发出去了，
不存在"接受了但还没发"的中间状态，直接用返回值定成败。

### 2) 状态查询的注释改正

`motor_manager.h` 里原来把两个速度字段都笼统说成"关节方向"，实际是：

| 字段 | 符号按 |
|---|---|
| `command_joint_rev_s` | **关节正方向**，即操作者请求的那个数 |
| `command_driver_rev_s` | **驱动器方向**，即真正写进 CAN 报文里的那个数 |

方向配置为 −1 时两者符号相反，不能拿一个去比对另一个。（单位两者相同，
都是**电机轴转/秒**，不是输出轴转/秒。）

还有一句必须删掉的错话：原文写"判断电机在不在转要看 `run_requested`"。
`run_requested` **只是软件请求标记，不是运动事实**。改成按下面这张表综合判断：

| 要判断什么 | 看什么 |
|---|---|
| 软件是否请求运行 | `run_requested` |
| 驱动器是否进入闭环 | 新鲜心跳中的 `axis_state` |
| 电机是否实际转动 | 新鲜的 `velocity_rev_s` 加上合理的零速阈值 |
| 停止流程是否确认完成 | 停止确认事件与停止状态（`stop_pending` / `stop_failed`） |

### 3) 补的测试

**S3 补 4 条**（首次启动失败这条路的记录语义）：先正常启动一次把记录置成
关节 −1.0 / 驱动器 +1.0，停下来；然后让发送一直返回 `HAL_BUSY` 直到总超时，
断言记录**仍是** −1.0 / +1.0——若在"接受请求"那一刻就写记录，会变成 +1.0 / −1.0。

**新增 S9（7 条）**：启动序列那帧 `0.0` 确实发出去了（前提断言），
但记录不因此改变——既没被记成 0，也没被还没发出去的 +2.0 顶掉。

### 第三轮改动的文件

| 文件 | 改了什么 |
|---|---|
| `00ProjectRoot/4_Application/MotorManager/motor_manager.c` | `MotorSlot` 增加 `speed_pending_*` 两字段；接受请求只写待发送；记录改到 `SET_VELOCITY` 入队成功后写；零速度帧明确不记录 |
| `00ProjectRoot/4_Application/MotorManager/motor_manager.h` | `command_joint_rev_s` / `command_driver_rev_s` 分清关节方向与驱动器方向；删掉"看 `run_requested`"那句，换成四行判断表；写明"停止后不清零"是既定行为 |
| `00ProjectRoot/SimTest/motor_manager_simtest.c` | S3 补 4 条（含前置把记录置成已知值）、新增 S9 共 7 条；文件头覆盖清单加第 9 条 |
| 本文档 | 第 3 节断言数与用例表更新；顶部指引与修订记录更新；"需要你定夺"第 1 条改为已定；新增第 8 节 |

### 第三轮重新编译（3 个构建，0 警告）

| 构建 | FLASH | DTCMRAM |
|---|---|---|
| `build/Debug` | 75720 B / 57.77% | 6016 B |
| `build/SelfTest` | 67004 B / 51.12% | 5944 B |
| `build/SimTest` | 64804 B / 49.44% | 7768 B |

本轮改动的两个源文件（`motor_manager.c`、`motor_manager_simtest.c`）连同
未再改动的 `bsp_can_sim.c`、`bsp_can.c` 一起复扫，在严格警告集下
**项目代码零警告**，剩余警告全部来自 CMSIS 的 `cachel1_armv7.h`。

### 第三轮结束时仍然没有执行

**测试仍未运行**，只做到编译链接通过：本机没有可执行的 C 编译器或模拟器，
三个构建都是交叉编译产物，`arm-none-eabi-gdb` 没有 `target sim`。
本轮新增/补充的 11 条断言是**代码就绪**，不是**已经跑通**。硬件验收一项未做。

---

## 9. 首次真机运行 SimTest 与 S8.7 修正　`2026-09-20 20:26 写入`

**这是两个测试路径第一次真的跑起来。** 由你在板子上运行 `build/SimTest/H750_STW_Learning.elf`，
回传串口日志。此前所有"覆盖 N 条"的说法都是数出来的断言调用点，从这一节起，
SimTest 的结果里有跑出来的部分。

### 运行结果

```
SIMTEST: 90 PASS, 1 FAIL (log overflow=0)
RESULT: FAILURES PRESENT - TOTAL TIMEOUT MAY NOT WORK
```

- **唯一失败：S8.7 `run flag still held` got=0 want=1**（S8 内部编号，
  指"停止超时后 `run_requested` 仍应为 1"这条）。
- 日志缓冲无溢出，90 条通过的都是真跑出来的。
- 两个超时用例的时间也拿到了：S3（启动总超时）**3003 ms**、S8（停止总超时）**2003 ms**，
  分别贴在 3000 / 2000 ms 上下，说明总超时按设计触发，不是提前放弃也不是无限重试。

### 1) S8.7 是谁清的标记：`MonitorRunning`，而且这是对的

查下来清标记的是 `motor_manager.c` 的稳态监控 `MonitorRunning`，
走 `MOTOR_MGR_RELEASE_LEFT_CLOSED_LOOP` 那条分支。它的进入条件是
"`run_requested` 为 1 但新鲜心跳报的不是闭环"，此时判定
"软件以为在跑、驱动器实际没在跑"的脱节已经解除，于是把请求标记清掉。

S8 触发它的原因是**用例自己造的局面**：为了让"停止超时"只由队列排不空这一个原因导致，
S8 从一开始就持续注入 **IDLE** 心跳。监控看到的就是"请求在跑 / 实际是 IDLE"，
如实清掉标记。所以：

> **错的是 S8.7 这条期望值，不是生产代码。**

`RequestStop` 把 `run_requested` 置 1，本来只是"确认退出闭环之前先占住运行流程"的
临时手段（代码注释里已经这么写），那条停止流程一旦超时放弃，占着就没意义了。

### 2) 真正拦住重新启动的是 `stop_step`，不是 `run_requested`

这是本节要留住的结论。停止超时后 `stop_step` 停在 `MOTOR_STOP_FAILED`，
四个入口全部以它为准拒绝，与 `run_requested` 无关：

| 入口 | 位置 | 拒绝条件 |
|---|---|---|
| `MotorManager_SetPosition` → `PrepareTarget` | `motor_manager.c:1090` | `stop_step != MOTOR_STOP_NONE` |
| `MotorManager_StartPosition` | `motor_manager.c:1170` | 同上 |
| `MotorManager_StartVelocity` | `motor_manager.c:1242` | 同上 |
| `MotorManager_SetZero` | `motor_manager.c:1324` | 同上 |

四者统一返回 `MOTOR_MGR_REJECTED_STOP_PENDING`。（返回码名字沿用了"stop pending"，
实际状态是 FAILED；用户可见语义是"停止流程没走完，不许启动"，暂时不改名以免动到接口。）
同时 `RequestStop` 在 `NONE` 和 `FAILED` 两种状态下都接受（`motor_manager.c:1507`），
所以队列恢复后可以重试停止——一次通信抖动不会把节点永久卡死。

### 3) S8 尾部改成了什么

删掉原来那条 `run_requested == 1` 的断言，换成**行为断言**——
不猜标记的值，直接验证"能不能重新启动"这件事本身：

| 断言 | 内容 |
|---|---|
| S8.7 / S8.8 | `stop_failed == 1`、`stop_pending == 0`（超时是"未确认"，不是"已停止"） |
| S8.9 – S8.12 | 四个入口逐个调用，全部必须返回 `MOTOR_MGR_REJECTED_STOP_PENDING` |
| S8.13 | 没有启动任务残留（`start_pending == 0`） |
| S8.14 / S8.15 | 队列恢复后重试停止被接受，并且这次能确认（`saw_idle_confirmed`） |
| S8.16 / S8.17 | 重试成功后 `run_requested == 0`、`stop_pending == 0` |

S8 由 12 条变为 18 条。**不去断言 `run_requested` 的具体值**是有意的：
它取决于驱动器当时报什么（本用例报 IDLE 所以被清；真机上命令卡在队列里、
驱动器多半还在报 CLOSED_LOOP，那时它会保持 1），两种情况下拦截都一样有效，
断言具体值等于把测试绑在一个和被测行为无关的量上。

顺带把 PASS/FAIL 汇总行里那句 `TOTAL TIMEOUT MAY NOT WORK` 改成
`SEE FAIL LINES ABOVE`——首跑就暴露了它的问题：唯一一条失败和总超时毫无关系，
那句话把人往错的方向引。

### 4) 同一轮顺带清掉的 3 条警告

`SimCan_TxAcceptedCount()` 返回 `uint32_t`，`Report()` 收 `long`，
三处调用点在严格警告集下有 `-Wsign-conversion`。加了显式 `(long)` 转换，
现在严格警告集下项目代码零警告。

### 第四轮改动的文件

| 文件 | 改了什么 |
|---|---|
| `00ProjectRoot/SimTest/motor_manager_simtest.c` | S8 尾部断言重写（12 → 18 条）；汇总行文案更正；3 处 `(long)` 转换 |
| `00ProjectRoot/4_Application/MotorManager/motor_manager.c` | 只改 `MonitorRunning` 的注释：写明它会清 `run_requested`、为什么安全、`stop_step` 才是互锁。**无逻辑改动** |
| 本文档 | 新增第 9 节；顶部状态一览、修订记录更新 |

### 第四轮重新编译（3 个构建，0 警告）

| 构建 | FLASH | DTCMRAM |
|---|---|---|
| `build/Debug` | 75720 B / 57.77% | 6016 B |
| `build/SelfTest` | 67004 B / 51.12% | 5944 B |
| `build/SimTest` | 65012 B / 49.60% | 7768 B |

SimTest 断言总数 **91 → 95**（S0 共 3；S1 8、S2 7、S3 11、S4 7、S5 6、
S6 15、S7 13、**S8 18**、S9 7）。

### 这一轮的状态

- **SimTest 已经真机跑过一轮**：95 条里有 90 条通过（含 S8.7 之外的全部 S8 早期断言）。
- **S8 新写的 6 条和改写后的期望值尚未在板上跑过**——需要你再烧一次
  `build/SimTest/H750_STW_Learning.elf` 才能确认。按预期应当 95 PASS / 0 FAIL。
- **SelfTest 仍未运行**（它是另一条构建，本次没跑）。
- **硬件验收一项未做**，按约定不由我代勾。

---

## 需要你定夺的两件事　`2026-09-20 19:36 写入，19:42 更新，20:26 再更新`

**一（已定）—— `command_joint_rev_s` / `command_driver_rev_s` 停止后不清零。**
你的决定是**保留历史值**：停止流程发的是 IDLE 状态命令，不是零速度命令，
保留最后一次成功入队的速度有助于排查问题，直接清零反而可能掩盖历史。
已按这个决定落实到第 8 节（记录只在速度帧真的入队成功时才更新），
并在 `motor_manager.h` 里写明。**前提是"记录 = 最后一次成功入队"这条语义成立**，
所以第 8 节先把记录时机改对了。

**二（部分已解）—— 测试已真机跑过一轮，只剩重跑和 SelfTest。**
你在 2026-09-20 20:26 前后跑了 `build/SimTest/H750_STW_Learning.elf`：
91 条里 90 通过，唯一失败 S8.7 查明是**测试期望值写错**（不是代码缺陷），
诊断和改法见第 9 节。这条路径本身也因此得到了检验——说明这套
"假总线 + 真管理模块"的架子在真机上跑得起来，不是只能编译。

**仍然悬着的是**：修正后的 95 条 SimTest 需要再烧一次确认；
**SelfTest（约 134 条）一次都没跑过**；硬件验收一项未做，按约定不由我代勾。

---

## 附：两处超出规格的改动

都没改变固件的运行行为（第 2 条落在生产代码里，但改的只是注释和具名常量）：

1. 自检的 Phase C/D 需要反复重新绑定，而 `HAL_FDCAN_Start` 在 State 为 BUSY 时直接返回 `HAL_ERROR`，所以自检会先调 `HAL_FDCAN_Stop`。这是诊断构建独有的操作，管理模块没有、也不需要反初始化接口。
2. 把 `motor_manager.c` 里那条"重试次数是有界的"错误注释换成了如实描述，并给三处超时加上具名常量 `START_TOTAL_TIMEOUT_MS` / `CLOSED_LOOP_TIMEOUT_MS` / `STOP_TOTAL_TIMEOUT_MS`。

## 附：本次不做

- 不改变 GROUP 目前的批量发送策略
- 不宣称已经支持八电机可靠同时运动
- 不添加命令队列、Jetson 控制权或完整安全管理器
