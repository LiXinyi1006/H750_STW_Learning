#include "m2006.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

/* 单位分别为 A/(输出轴rpm)、A/(输出轴rpm·s)、输出轴rpm/s。
 * 后续整定只改这里；不要把输入rpm又当作转子rpm乘一次减速比。 */
#define SPEED_KP 0.08f
#define SPEED_KI 0.4f
#define TARGET_RAMP_RPM_S 30.0f

static int16_t Signed16(const uint8_t *p)
{
    int32_t value = (int32_t)(((uint16_t)p[0] << 8U) | p[1]);
    if (value >= 32768) value -= 65536;
    return (int16_t)value;
}
int M2006_Decode(uint8_t esc_id, uint32_t id, const uint8_t *data,
                  uint8_t length, M2006_Feedback *out)
{
    if (esc_id < 1U || esc_id > 8U || data == NULL || out == NULL ||
        id != 0x200U + esc_id || length != 8U) return 0;
    uint16_t angle = (uint16_t)(((uint16_t)data[0] << 8U) | data[1]);
    if (angle > 8191U) return 0;
    out->rotor_angle = angle;
    out->rotor_rpm = Signed16(data + 2);
    out->torque_raw = Signed16(data + 4);
    return 1;
}
int M2006_EncodeCurrent(uint8_t esc_id, int16_t milliamp,
                        uint32_t *id, uint8_t data[8])
{
    if (esc_id < 1U || esc_id > 8U || id == NULL || data == NULL ||
        milliamp < -10000 || milliamp > 10000) return 0;
    *id = esc_id <= 4U ? 0x200U : 0x1FFU;
    memset(data, 0, 8U);
    uint8_t offset = (uint8_t)(((esc_id - 1U) % 4U) * 2U);
    uint16_t raw = (uint16_t)milliamp;
    data[offset] = (uint8_t)(raw >> 8U);
    data[offset + 1U] = (uint8_t)raw;
    return 1;
}
void M2006_ControlReset(M2006_SpeedControl *c)
{
    if (c != NULL) memset(c, 0, sizeof(*c));
}
int M2006_ControlTarget(M2006_SpeedControl *c, float output_rpm)
{
    if (c == NULL || !isfinite(output_rpm) ||
        fabsf(output_rpm) > M2006_MAX_OUTPUT_RPM) return 0;
    c->target_rpm = output_rpm;
    return 1;
}
int16_t M2006_ControlStep(M2006_SpeedControl *c, float measured_rpm, float dt_s)
{
    if (c == NULL || !isfinite(measured_rpm) || !isfinite(dt_s) ||
        dt_s <= 0.0f || dt_s > 0.05f) return 0;
    float step = TARGET_RAMP_RPM_S * dt_s;
    float delta = c->target_rpm - c->ramp_rpm;
    if (delta > step) delta = step;
    if (delta < -step) delta = -step;
    c->ramp_rpm += delta;
    float error = c->ramp_rpm - measured_rpm;
    float next_i = c->integral_a + SPEED_KI * error * dt_s;
    if (next_i > M2006_CURRENT_LIMIT_A) next_i = M2006_CURRENT_LIMIT_A;
    if (next_i < -M2006_CURRENT_LIMIT_A) next_i = -M2006_CURRENT_LIMIT_A;
    float demand = SPEED_KP * error + next_i;
    /* 输出饱和且误差还在把它往外推时，不再积累积分。 */
    if (!((demand > M2006_CURRENT_LIMIT_A && error > 0.0f) ||
          (demand < -M2006_CURRENT_LIMIT_A && error < 0.0f)))
        c->integral_a = next_i;
    float current = SPEED_KP * error + c->integral_a;
    if (current > M2006_CURRENT_LIMIT_A) current = M2006_CURRENT_LIMIT_A;
    if (current < -M2006_CURRENT_LIMIT_A) current = -M2006_CURRENT_LIMIT_A;
    return (int16_t)(current * 1000.0f); /* 手册：1000对应1A */
}
