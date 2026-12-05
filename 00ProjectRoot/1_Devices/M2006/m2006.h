#ifndef M2006_H
#define M2006_H
#include <stdint.h>

/* C610手册第8–9页：CAN为大端，不使用STW的(node<<5)|command编码。
 * 反馈rpm属于减速器前的转子，M2006 P36输出轴rpm = 转子rpm / 36。
 * 反馈bytes[4:5]手册仅标“实际输出转矩”，不臆造其物理单位。 */
#define M2006_GEAR_RATIO 36.0f
#define M2006_MAX_OUTPUT_RPM 100.0f
#define M2006_CURRENT_LIMIT_A 2.0f /* 台架初值，不是电源输入端的限流值 */
typedef struct {
    uint16_t rotor_angle;
    int16_t rotor_rpm;
    int16_t torque_raw;
} M2006_Feedback;
int M2006_Decode(uint8_t esc_id, uint32_t id, const uint8_t *data,
                  uint8_t length, M2006_Feedback *out);
int M2006_EncodeCurrent(uint8_t esc_id, int16_t milliamp,
                        uint32_t *id, uint8_t data[8]);

/* 速度环放在STM32：输入为输出轴rpm，输出为C610转矩电流指令。
 * 采用PI、积分抗饱和和30rpm/s目标斜坡；反转也经过斜坡，不突变目标。
 * KP/KI是尚未实机整定的台架值，绝不声称给定速度精度。 */
typedef struct {
    float target_rpm;
    float ramp_rpm;
    float integral_a;
} M2006_SpeedControl;
void M2006_ControlReset(M2006_SpeedControl *c);
int M2006_ControlTarget(M2006_SpeedControl *c, float output_rpm);
int16_t M2006_ControlStep(M2006_SpeedControl *c, float measured_rpm, float dt_s);
#endif
