/* 真实设备/控制/应用代码，外设和管理查询为桩。绝不访问硬件或发CAN。 */
#include "m2006.h"
#include "m2006_app.h"
#include "motor_manager.h"
#include "motor_config.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

volatile unsigned tests_passed, tests_failed, first_failure_line;
#define CHECK(c) do { if (c) tests_passed++; else { tests_failed++; \
    if (!first_failure_line) first_failure_line=__LINE__; } } while (0)

static uint32_t now, host_timeout, sent, attempts, sent_id;
static uint8_t estop, registered_bus, last[8];
static HAL_StatusTypeDef send_result, register_result;
static MotorManager_FrameCallback callback;
static char output[1024];
static FDCAN_HandleTypeDef bus;
uint32_t HAL_GetTick(void) { return now; }
uint8_t MotorManager_IsEmergencyStopped(void) { return estop; }
uint32_t MotorManager_GetHostTimeout(void) { return host_timeout; }
HAL_StatusTypeDef MotorManager_RegisterAuxFrame(uint8_t b, uint32_t id,
                                               MotorManager_FrameCallback cb, void *user)
{
    (void)user; CHECK(id==0x204U); registered_bus=b; callback=cb;
    return register_result;
}
HAL_StatusTypeDef BSP_CAN_Send(FDCAN_HandleTypeDef *can, uint32_t id,
                               const uint8_t *data, uint8_t length)
{
    CHECK(can==&bus); CHECK(length==8U); attempts++;
    if (send_result==HAL_OK) { sent++; sent_id=id; memcpy(last,data,8U); }
    return send_result;
}
static void Print(const char *s)
{
    size_t n=strlen(output), k=strlen(s);
    if (n+k<sizeof(output)) memcpy(output+n,s,k+1U);
}
static int16_t Current(void)
{
    uint16_t raw=(uint16_t)(((uint16_t)last[6]<<8U)|last[7]);
    return (int16_t)(raw<32768U ? (int32_t)raw : (int32_t)raw-65536);
}
static void Inject(int16_t rpm)
{
    BSP_CAN_Frame f={.id=0x204U,.length=8U};
    uint16_t raw=(uint16_t)rpm;
    f.data[0]=0x1FU; f.data[1]=0xFFU;
    f.data[2]=(uint8_t)(raw>>8U); f.data[3]=(uint8_t)raw;
    callback(0U,&f,NULL);
}
static void Reset(void)
{
    now=sent=attempts=host_timeout=0U; estop=0U;
    send_result=register_result=HAL_OK; memset(last,0,8U); output[0]='\0';
    CHECK(M2006App_Init(&bus,Print)==HAL_OK); CHECK(registered_bus==0U);
}
static void Ready(void)
{
    Reset();
    for (int i=0;i<3;i++) { now+=5U; Inject(0); M2006App_Process(); }
    M2006App_NotifyHostAlive();
}
static void Pump(unsigned steps, int feedback)
{
    for (unsigned i=0;i<steps;i++) {
        now+=5U;
        if (feedback) Inject(0);
        M2006App_Process();
    }
}
static void ProtocolTests(void)
{
    uint8_t d[8]={0x1F,0xFF,0xF1,0xF0,0xFF,0xFE,0,0};
    M2006_Feedback f;
    CHECK(M2006_Decode(4,0x204,d,8,&f)); CHECK(f.rotor_angle==8191);
    CHECK(f.rotor_rpm==-3600); CHECK(f.torque_raw==-2);
    CHECK((float)f.rotor_rpm/M2006_GEAR_RATIO==-100.0f);
    CHECK(!M2006_Decode(4,0x201,d,8,&f)); CHECK(!M2006_Decode(4,0x204,d,7,&f));
    CHECK(!M2006_Decode(0,0x200,d,8,&f));
    d[0]=0x20; CHECK(!M2006_Decode(4,0x204,d,8,&f));
    uint32_t id;
    CHECK(M2006_EncodeCurrent(4,-10000,&id,d)); CHECK(id==0x200);
    CHECK(d[6]==0xD8 && d[7]==0xF0);
    for (int i=0;i<6;i++) CHECK(d[i]==0);
    CHECK(M2006_EncodeCurrent(8,10000,&id,d)); CHECK(id==0x1FF);
    CHECK(d[6]==0x27 && d[7]==0x10);
    CHECK(!M2006_EncodeCurrent(4,10001,&id,d));
    CHECK(!M2006_EncodeCurrent(9,0,&id,d));
    CHECK(MOTOR_CONFIG_DEFAULT_COUNT==7U);
    CHECK(MotorConfig_Validate(g_motor_config,7U,NULL)==MOTOR_CONFIG_OK);
    for (unsigned i=0;i<7U;i++) CHECK(g_motor_config[i].node_id!=4U);
}
static void ControlTests(void)
{
    M2006_SpeedControl c;
    M2006_ControlReset(&c);
    CHECK(M2006_ControlTarget(&c,30));
    CHECK(!M2006_ControlTarget(&c,NAN)); CHECK(!M2006_ControlTarget(&c,101));
    CHECK(c.target_rpm==30);
    int16_t current=M2006_ControlStep(&c,0,0.005f);
    CHECK(current>0 && current<=2000); CHECK(fabsf(c.ramp_rpm-0.15f)<0.0001f);
    for (int i=0;i<500;i++) CHECK(abs(M2006_ControlStep(&c,0,0.005f))<=2000);
    CHECK(fabsf(c.ramp_rpm-30.0f)<0.001f);
    CHECK(M2006_ControlTarget(&c,-30));
    (void)M2006_ControlStep(&c,0,0.005f); CHECK(c.ramp_rpm>29.8f);
    for (int i=0;i<500;i++) (void)M2006_ControlStep(&c,0,0.005f);
    CHECK(c.ramp_rpm<-29.9f); CHECK(M2006_ControlStep(&c,0,0.005f)<0);
    CHECK(M2006_ControlStep(&c,0,0.1f)==0);
    CHECK(M2006_ControlStep(&c,NAN,0.005f)==0);
}
static void AppTests(void)
{
    Reset(); Pump(10,0); CHECK(attempts==0);
    M2006App_HandleCommand("SPEED 30"); Pump(2,0); CHECK(attempts==0);
    CHECK(strstr(output,"NO FRESH FEEDBACK")!=NULL);
    Ready(); M2006App_HandleCommand("SPEED 30"); Pump(20,1);
    CHECK(sent>0 && sent_id==0x200); CHECK(Current()>0);
    for (int i=0;i<6;i++) CHECK(last[i]==0);
    output[0]='\0'; M2006App_HandleCommand("SPEED NaN"); M2006App_PrintStatus();
    CHECK(strstr(output,"FORMAT:") && strstr(output,"run=1") && strstr(output,"target=30.00"));
    M2006App_HandleCommand("SPEED -30"); Pump(80,1); CHECK(Current()<0);
    M2006App_Stop(); Pump(1,1); CHECK(Current()==0);
    uint32_t count=sent; Pump(50,1); count=sent; Pump(20,1); CHECK(sent==count);
    output[0]='\0'; M2006App_HandleLegacy("R","4"); Pump(2,1); CHECK(Current()<0);
    CHECK(!M2006App_HandleLegacy("R","8")); CHECK(!M2006App_HandleLegacy("POS","4"));

    /* 反馈过期停止，恢复反馈不自动恢复出力。 */
    Ready(); M2006App_HandleCommand("SPEED 30"); Pump(5,1); Pump(22,0);
    CHECK(Current()==0); CHECK(strstr(output,"FEEDBACK LOST")!=NULL);
    Pump(60,1); output[0]='\0'; M2006App_PrintStatus(); CHECK(strstr(output,"run=0"));

    Ready(); M2006App_HandleCommand("SPEED 30"); Pump(3,1); estop=1;
    Pump(1,1); CHECK(Current()==0); CHECK(strstr(output,"FAULT: ESTOP"));
    Pump(50,1); output[0]='\0'; M2006App_HandleCommand("SPEED 30");
    CHECK(strstr(output,"ESTOP LATCHED"));

    Ready(); host_timeout=50U; M2006App_HandleCommand("SPEED 30"); Pump(11,1);
    CHECK(Current()==0); CHECK(strstr(output,"HOST LOST"));

    Ready(); M2006App_HandleCommand("SPEED 30"); Pump(2,1);
    now+=60U; Inject(0); M2006App_Process(); CHECK(Current()==0);
    CHECK(strstr(output,"CONTROL DELAY"));

    Ready(); M2006App_HandleCommand("SPEED 30"); Pump(1,1);
    send_result=HAL_BUSY; Pump(5,1); send_result=HAL_OK; Pump(1,1);
    CHECK(Current()<40); /* 5次BUSY未积累斜坡/积分，只推进两步 */
    send_result=HAL_BUSY; Pump(12,1); send_result=HAL_OK; Pump(1,1);
    CHECK(Current()==0); CHECK(strstr(output,"TX TIMEOUT"));

    /* 停止时TX仍满：最后入队电流必须保留，不能假报零已发送。 */
    Ready(); M2006App_HandleCommand("SPEED 30"); Pump(3,1);
    int16_t previous_current=Current(); uint32_t previous_sent=sent;
    send_result=HAL_BUSY; M2006App_Stop(); Pump(1,1);
    CHECK(sent==previous_sent && Current()==previous_current && previous_current>0);
    output[0]='\0'; M2006App_PrintStatus();
    char expected[40]; snprintf(expected,sizeof(expected),"cmd_mA=%d",(int)previous_current);
    CHECK(strstr(output,expected)!=NULL);
    send_result=HAL_OK; Pump(1,1); CHECK(Current()==0);

    Ready(); M2006App_HandleCommand("SPEED 30"); Pump(1,1);
    Inject(9000); now+=5U; M2006App_Process(); CHECK(Current()==0);
    CHECK(strstr(output,"OVERSPEED"));

    Reset(); register_result=HAL_ERROR;
    CHECK(M2006App_Init(&bus,Print)==HAL_ERROR); Pump(20,0); CHECK(attempts==0);
}
int main(void) { ProtocolTests(); ControlTests(); AppTests(); return 0; }
