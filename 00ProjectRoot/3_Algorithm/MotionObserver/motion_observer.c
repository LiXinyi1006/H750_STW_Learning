#include "motion_observer.h"
#include <math.h>
#include <string.h>

/* 演示阈值，并非人体意图识别参数：快于5度/秒、累计移动2度、持续150ms。
 * 静止使用更低的2度/秒门槛并确认250ms，避免在同一阈值附近反复跳变。 */
#define ENTER_SPEED 5.0f
#define EXIT_SPEED 2.0f
#define MIN_DISPLACEMENT 2.0f
#define CONFIRM_MS 150U
#define STILL_MS 250U
#define FILTER_MS 80.0f
#define SAMPLE_GAP_MS 300U

void MotionObserver_Reset(MotionObserver *observer)
{
    memset(observer, 0, sizeof(*observer));
}

void MotionObserver_Update(MotionObserver *o, float angle, float velocity, uint32_t tick)
{
    if (!isfinite(angle) || !isfinite(velocity)) {
        MotionObserver_Reset(o);
        return;
    }
    uint32_t dt = tick - o->last_tick; /* 无符号减法允许HAL毫秒计数回绕。 */
    if (!o->initialized || dt > SAMPLE_GAP_MS) {
        MotionObserver_Reset(o);
        o->initialized = 1U;
        o->reference_angle = angle;
        o->last_tick = tick;
        return;
    }
    if (dt == 0U) return; /* 同一帧不能被主循环反复计为新证据。 */
    o->last_tick = tick;
    o->filtered_velocity += (float)dt / (FILTER_MS + (float)dt) *
                            (velocity - o->filtered_velocity);
    float v = o->filtered_velocity;
    int8_t direction = v >= ENTER_SPEED ? 1 : (v <= -ENTER_SPEED ? -1 : 0);

    if (fabsf(v) <= EXIT_SPEED) {
        if (o->candidate != 0) o->candidate_ms = 0U;
        o->candidate = 0;
        if (o->candidate_ms < STILL_MS) o->candidate_ms += dt;
        if (o->candidate_ms >= STILL_MS) {
            o->state = MOTION_STILL;
            o->reference_angle = angle;
        }
        return;
    }
    if (direction == 0) {
        o->candidate = 0;
        o->candidate_ms = 0U;
        return;
    }
    if (direction != o->candidate) {
        o->candidate = direction;
        o->candidate_ms = 0U;
        o->reference_angle = angle;
    }
    if (o->candidate_ms < CONFIRM_MS) o->candidate_ms += dt;
    if (o->candidate_ms >= CONFIRM_MS &&
        (angle - o->reference_angle) * (float)direction >= MIN_DISPLACEMENT) {
        o->state = direction > 0 ? MOTION_POSITIVE : MOTION_NEGATIVE;
    }
}

const char *MotionObserver_Name(MotionState state)
{
    switch (state) {
    case MOTION_POSITIVE: return "POSITIVE";
    case MOTION_NEGATIVE: return "NEGATIVE";
    default: return "STILL";
    }
}
