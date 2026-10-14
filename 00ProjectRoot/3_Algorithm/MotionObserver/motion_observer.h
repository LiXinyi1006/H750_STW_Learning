#ifndef MOTION_OBSERVER_H
#define MOTION_OBSERVER_H
#include <stdint.h>

/* 借鉴F743 InteractionFSM的滤波、位移门槛和时间确认。
 * 仅识别运动方向，不判断人的意图，不产生电机命令。单位统一为输出轴度/秒。 */
typedef enum { MOTION_STILL, MOTION_POSITIVE, MOTION_NEGATIVE } MotionState;
typedef struct {
    float filtered_velocity;
    float reference_angle;
    uint32_t last_tick;
    uint32_t candidate_ms;
    int8_t candidate;
    uint8_t initialized;
    MotionState state;
} MotionObserver;

void MotionObserver_Reset(MotionObserver *observer);
void MotionObserver_Update(MotionObserver *observer, float angle_deg,
                           float velocity_deg_s, uint32_t sample_tick);
const char *MotionObserver_Name(MotionState state);
#endif
