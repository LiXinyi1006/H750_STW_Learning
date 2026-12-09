#include "m2006_app.h"
#include "m2006.h"
#include "motor_manager.h"
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CONTROL_MS 5U
#define FEEDBACK_MS 100U
#define TX_FAIL_MS 50U
#define ZERO_RETRY_MS 200U

static struct {
    FDCAN_HandleTypeDef *can;
    M2006_Output print;
    M2006_Feedback feedback;
    M2006_SpeedControl control;
    uint32_t feedback_tick, frames, tick, host_tick, tx_ok_tick, stop_tick;
    uint32_t bad_frames, tx_busy, tx_error;
    int16_t current_ma;
    uint8_t ready, running, zero_pending;
    const char *reason;
} motor;

static void Print(const char *s) { if (motor.print != NULL) motor.print(s); }
uint8_t M2006App_IsOnline(uint32_t now)
{
    return motor.frames != 0U && (uint32_t)(now - motor.feedback_tick) <= FEEDBACK_MS;
}

static void Feedback(uint8_t bus, const BSP_CAN_Frame *frame, void *user)
{
    (void)user;
    if (bus != 0U || frame == NULL) return;
    if (!M2006_Decode(M2006_ESC_ID, frame->id, frame->data,
                      frame->length, &motor.feedback)) {
        motor.bad_frames++;
        return; /* 坏帧不能刷新“在线”时间 */
    }
    motor.frames++;
    motor.feedback_tick = HAL_GetTick();
}
HAL_StatusTypeDef M2006App_Init(FDCAN_HandleTypeDef *can, M2006_Output output)
{
    memset(&motor, 0, sizeof(motor));
    motor.can = can;
    motor.print = output;
    motor.reason = "BOOT DISABLED";
    motor.tick = motor.host_tick = HAL_GetTick();
    if (can == NULL || MotorManager_RegisterAuxFrame(0U, 0x204U, Feedback, NULL) != HAL_OK)
        return HAL_ERROR;
    motor.ready = 1U;
    return HAL_OK; /* 初始化不发电流帧，不使能 */
}
void M2006App_NotifyHostAlive(void) { motor.host_tick = HAL_GetTick(); }

static void Stop(const char *reason)
{
    motor.running = 0U;
    /* current_ma保留最后成功入队值；零电流入队成功后才改成0。
     * 否则TX_BUSY时STATUS会谎报“已经下发0”，掩盖停止未送出的事实。 */
    M2006_ControlReset(&motor.control);
    /* 重复停止不能不断重置超时。未出现过的电调不发帧，避免无ACK重传。 */
    if (!motor.zero_pending && motor.frames != 0U) {
        motor.zero_pending = 1U;
        motor.stop_tick = HAL_GetTick();
    }
    motor.reason = reason;
}
void M2006App_Stop(void) { Stop("STOP REQUESTED"); }

static void Start(float rpm)
{
    if (!isfinite(rpm) || fabsf(rpm) > M2006_MAX_OUTPUT_RPM) {
        Print("M2006 REJECTED: OUTPUT RPM MUST BE -100..100\r\n"); return;
    }
    if (rpm == 0.0f) { M2006App_Stop(); Print("M2006 ZERO CURRENT REQUESTED\r\n"); return; }
    if (!motor.ready || !M2006App_IsOnline(HAL_GetTick()) || motor.frames < 3U) {
        Print("M2006 REJECTED: NO FRESH FEEDBACK; CHECK CAN1 / C610 ID4\r\n"); return;
    }
    if (MotorManager_IsEmergencyStopped()) {
        Print("M2006 REJECTED: ESTOP LATCHED\r\n"); return;
    }
    if (motor.zero_pending) {
        Print("M2006 REJECTED: ZERO CURRENT STOP STILL PENDING\r\n"); return;
    }
    if (!motor.running) {
        M2006_ControlReset(&motor.control);
        motor.tick = motor.tx_ok_tick = HAL_GetTick();
    }
    (void)M2006_ControlTarget(&motor.control, rpm);
    motor.running = 1U;
    motor.reason = "RUN REQUESTED";
    Print("M2006 SPEED ACCEPTED (OUTPUT SHAFT RPM; CHECK STATUS)\r\n");
}
void M2006App_Process(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - motor.tick;
    if (!motor.ready || elapsed < CONTROL_MS) return;
    motor.tick = now;
    if (motor.running) {
        uint32_t timeout = MotorManager_GetHostTimeout();
        const char *fault = NULL;
        if (MotorManager_IsEmergencyStopped()) fault = "ESTOP";
        else if (!M2006App_IsOnline(now)) fault = "FEEDBACK LOST";
        else if (timeout != 0U && (uint32_t)(now - motor.host_tick) > timeout) fault = "HOST LOST";
        else if (elapsed > 50U) fault = "CONTROL DELAY";
        else if ((uint32_t)(now - motor.tx_ok_tick) > TX_FAIL_MS) fault = "TX TIMEOUT";
        else if (fabsf((float)motor.feedback.rotor_rpm / M2006_GEAR_RATIO) > 200.0f)
            fault = "OVERSPEED";
        if (fault != NULL) {
            Stop(fault);
            Print("M2006 FAULT: "); Print(fault); Print("; ZERO CURRENT REQUESTED\r\n");
        }
    }
    if (motor.zero_pending && (uint32_t)(now - motor.stop_tick) > ZERO_RETRY_MS) {
        motor.zero_pending = 0U;
        Print("M2006 ZERO CURRENT WINDOW ENDED; CHECK SPEED / POWER\r\n");
    }
    if (!motor.running && !motor.zero_pending) return;
    M2006_SpeedControl previous = motor.control;
    int16_t current = motor.running ? M2006_ControlStep(&motor.control,
        (float)motor.feedback.rotor_rpm / M2006_GEAR_RATIO, (float)elapsed / 1000.0f) : 0;
    uint32_t id;
    uint8_t data[8];
    (void)M2006_EncodeCurrent(M2006_ESC_ID, current, &id, data);
    HAL_StatusTypeDef result = BSP_CAN_Send(motor.can, id, data, 8U);
    if (result == HAL_OK) { motor.current_ma = current; motor.tx_ok_tick = now; }
    else {
        motor.control = previous; /* 未入队不推进斜坡/积分，不积压旧指令 */
        if (result == HAL_BUSY) motor.tx_busy++; else motor.tx_error++;
    }
}
void M2006App_PrintStatus(void)
{
    char s[240];
    uint32_t now = HAL_GetTick();
    snprintf(s, sizeof(s), "M2006 ID=4 CAN1 %s run=%u stop_pending=%u target=%.2f ramp=%.2f output_rpm=%.2f rotor_rpm=%d cmd_mA=%d frames=%lu age=%lums reason=%s\r\n",
        M2006App_IsOnline(now) ? "ONLINE" : "OFFLINE", motor.running, motor.zero_pending,
        (double)motor.control.target_rpm, (double)motor.control.ramp_rpm,
        (double)((float)motor.feedback.rotor_rpm / M2006_GEAR_RATIO),
        (int)motor.feedback.rotor_rpm, (int)motor.current_ma,
        (unsigned long)motor.frames, (unsigned long)(motor.frames ? now - motor.feedback_tick : UINT32_MAX),
        motor.reason != NULL ? motor.reason : "NOT INIT");
    Print(s);
    snprintf(s, sizeof(s), "M2006 bad_frames=%lu tx_busy=%lu tx_error=%lu torque_raw=%d (UNSCALED); ZERO CURRENT IS NOT A BRAKE\r\n",
        (unsigned long)motor.bad_frames, (unsigned long)motor.tx_busy,
        (unsigned long)motor.tx_error, (int)motor.feedback.torque_raw);
    Print(s);
}
void M2006App_HandleCommand(const char *args)
{
    if (strcmp(args, "STATUS") == 0) { M2006App_PrintStatus(); return; }
    if (strcmp(args, "STOP") == 0) { M2006App_Stop(); Print("M2006 ZERO CURRENT REQUESTED\r\n"); return; }
    if (strncmp(args, "SPEED", 5U) == 0 && isspace((unsigned char)args[5])) {
        char *end;
        errno = 0;
        float rpm = strtof(args + 5, &end);
        if (end != args + 5 && errno == 0 && isfinite(rpm)) {
            while (isspace((unsigned char)*end)) end++;
            if (*end == '\0') { Start(rpm); return; }
        }
    }
    Print("FORMAT: M2006 SPEED <-100..100 OUTPUT_RPM> / M2006 STOP / M2006 STATUS\r\n");
}
int M2006App_HandleLegacy(const char *name, const char *args)
{
    /* args由MotorTest去过首尾空白。只截获恰好一个ID4，避免误吞POS/GROUP。 */
    if (strcmp(args, "4") != 0) return 0;
    if (strcmp(name, "STATUS") == 0) M2006App_PrintStatus();
    else if (strcmp(name, "S") == 0 || strcmp(name, "s") == 0) Start(30.0f);
    else if (strcmp(name, "R") == 0 || strcmp(name, "r") == 0) Start(-30.0f);
    else if (strcmp(name, "X") == 0 || strcmp(name, "x") == 0) {
        M2006App_Stop(); Print("M2006 ZERO CURRENT REQUESTED\r\n");
    } else return 0;
    return 1;
}
