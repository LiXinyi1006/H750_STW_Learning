![alt text](image.png)
OpenExo —— 最贴近你的项目。模块化外骨骼，最多 4 关节、走 CAN、用 CubeMars AK 系列电机，配置从 SD 卡读、换关节不用改代码。它的三层划分就是你要的答案，而且硬件（原理图/PCB/CAD/BOM）也开源。发在 Science Robotics。
Open-Source Leg —— 架构参考。RobotBase / ActuatorBase / SensorBase 抽象，以及关节侧 ↔ 电机侧的换算（set_joint_impedance 把关节增益除以 gear_ratio² 换成电机增益）。你现在有 gear_ratio 和 direction，但还没有阻抗/力矩这一层，扩展多关节时一定会遇到。
ros2-exoskeleton-control-framework —— 纯仿真，但它把"GRF → 步态相位 → 助力力矩 → 关节力矩 → 电机力矩"这条链摆得很清楚，可以直接当"我该有哪几个模块"的清单看。
CEINMS-RT —— 肌电驱动，离你现在比较远，先记着就行。
ODrive CAN 协议文档（命令号表）—— 用来确认 0x0E 那件事。