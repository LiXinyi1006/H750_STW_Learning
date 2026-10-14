#include "dm_imu.h"
#include <string.h>

/* 报文类型，取自 表B-1。DATA[0]就是它。 */
#define DM_IMU_MSG_ACCEL      1U /* 加速度与温度 */
#define DM_IMU_MSG_GYRO       2U /* 角速度 */
#define DM_IMU_MSG_EULER      3U /* 欧拉角 */
#define DM_IMU_MSG_QUATERNION 4U /* 四元数 */

/* CAN数据长度固定8字节，多了少了一律当成坏帧。 */
#define DM_IMU_FRAME_LEN 8U

/* 小端16位整数读取。
 * 不用memcpy到uint16_t：那依赖编译目标的字节序，换平台会静默反过来。
 * 手工拼字节在哪个平台上结果都一样。
 * **载荷里没有float**，加速度和角速度都是这种定点映射值，
 * 把它们memcpy成float会解出一个完全无关的数（而且大多是非数）。
 */
static uint16_t ReadU16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

/* 映射公式总式：raw/65535 × 量程跨度 + 下界。
 *
 * 表B-2给的这些范围是**CAN报文的编码范围**，不是传感器本身的量程。
 * 手册里传感器量程（加速度量程/陀螺量程）是另一组设置项，
 * 改变它不会改变这里的换算——编码范围是固定的。
 * 所以不要把 -235.2 当成"这个IMU能测±235.2"，那是编码上限。
 */
static float MapU16(uint16_t raw, float span, float lower)
{
    return ((float)raw / 65535.0f) * span + lower;
}

/* 加速度：±235.2 m/s² */
static float DecodeAccel(uint16_t raw)
{
    return MapU16(raw, 470.4f, -235.2f);
}

/* 角速度：±34.88 rad/s */
static float DecodeGyro(uint16_t raw)
{
    return MapU16(raw, 69.76f, -34.88f);
}

/* 俯仰角：±90°。跨度和偏航/横滚不一样，不能共用一个换算。 */
static float DecodePitch(uint16_t raw)
{
    return MapU16(raw, 180.0f, -90.0f);
}

/* 偏航角、横滚角：±180° */
static float DecodeYawRoll(uint16_t raw)
{
    return MapU16(raw, 360.0f, -180.0f);
}

/* 标记某通道收到了一帧合法数据。
 * 只在这里写last_tick：别的地方（读取当前值、收到配置应答）都不许碰它，
 * 否则"数据年龄"会显示成一个实际没收到数据的时刻。
 */
static void Touch(DM_IMU *imu, DM_IMU_ChannelId id, uint32_t now)
{
    DM_IMU_Channel *ch = &imu->ch[id];

    ch->received = 1U;
    ch->valid = 1U;
    ch->last_tick = now;
    ch->frames++;
    ch->seq++;
}

void DM_IMU_Init(DM_IMU *imu, uint8_t bus_index, uint16_t rx_id)
{
    if (imu == NULL) return;

    memset(imu, 0, sizeof(*imu));
    imu->bus_index = bus_index;
    imu->rx_id = rx_id;

    /* 各通道保持"从没收到过"。不要把valid预置成1：
     * last_tick初始是0，若只按 now-last_tick<=500 判新鲜，
     * 上电后头半秒会把从没来过的数据报成有效。
     *
     * 整个函数不发一帧、不读一个寄存器：**本地准备完成不等于设备在线**。
     * 在线只由HandleFrame真的收到合法帧来确立。
     */
}

DM_IMU_RxResult DM_IMU_HandleFrame(DM_IMU *imu, uint8_t bus_index,
                                   const BSP_CAN_Frame *frame, uint32_t now)
{
    if (imu == NULL || frame == NULL) return DM_IMU_RX_FOREIGN;

    /* 先看总线。上层分流已经按总线挡过一道，这里再挡一道是因为
     * "只按ID分流"在两条总线上各挂一台同ID设备时会把两台的帧
     * 混成一路数据，角度会来回跳，而串口上只表现为"值不稳"。
     * 设备层自己也能挡住这件事，才不依赖调用方每次都传对。
     */
    if (bus_index != imu->bus_index || frame->id != (uint32_t)imu->rx_id)
    {
        imu->foreign_frames++;
        return DM_IMU_RX_FOREIGN;
    }

    if (frame->length != DM_IMU_FRAME_LEN)
    {
        imu->bad_length_frames++;
        return DM_IMU_RX_BAD_LENGTH;
    }

    switch (frame->data[0])
    {
    case DM_IMU_MSG_ACCEL:
        /* 表B-1 类型1：DATA[1]=温度整数℃；DATA[2..3]=X；DATA[4..5]=Y；DATA[6..7]=Z。
         * 温度不占独立通道，跟着加速度一起到，所以不单独计新鲜度。
         */
        imu->data.temperature_c = (int8_t)frame->data[1];
        imu->data.accel_mps2[0] = DecodeAccel(ReadU16(&frame->data[2]));
        imu->data.accel_mps2[1] = DecodeAccel(ReadU16(&frame->data[4]));
        imu->data.accel_mps2[2] = DecodeAccel(ReadU16(&frame->data[6]));
        imu->sensor_frames++;
        Touch(imu, DM_IMU_CH_ACCEL, now);
        return DM_IMU_RX_OK;

    case DM_IMU_MSG_GYRO:
        /* 表B-1 类型2：DATA[1]保留；X/Y/Z同样从DATA[2]开始。 */
        imu->data.gyro_rad_s[0] = DecodeGyro(ReadU16(&frame->data[2]));
        imu->data.gyro_rad_s[1] = DecodeGyro(ReadU16(&frame->data[4]));
        imu->data.gyro_rad_s[2] = DecodeGyro(ReadU16(&frame->data[6]));
        imu->sensor_frames++;
        Touch(imu, DM_IMU_CH_GYRO, now);
        return DM_IMU_RX_OK;

    case DM_IMU_MSG_EULER:
        /* 表B-1 类型3：DATA[2..3]=**俯仰(Pitch)**、DATA[4..5]=**偏航(Yaw)**、
         * DATA[6..7]=**横滚(Roll)**。
         *
         * 这个顺序和"roll,pitch,yaw"的常规读法不一样。厂商的RS485/USB例程
         * 就是按 roll,pitch,yaw 解float的，直接照抄到CAN上会把俯仰和横滚
         * 对调——而且因为两个角的映射范围也不同（±90°对±180°），
         * 对调之后在接近水平时数值还差不多，只有大角度才看得出来。
         */
        imu->data.euler_deg[DM_IMU_PITCH] = DecodePitch(ReadU16(&frame->data[2]));
        imu->data.euler_deg[DM_IMU_YAW] = DecodeYawRoll(ReadU16(&frame->data[4]));
        imu->data.euler_deg[DM_IMU_ROLL] = DecodeYawRoll(ReadU16(&frame->data[6]));
        imu->sensor_frames++;
        Touch(imu, DM_IMU_CH_EULER, now);
        return DM_IMU_RX_OK;

    case DM_IMU_MSG_QUATERNION:
        /* 类型4是合法帧，只是本轮不解码四元数。
         * 单独计数而**不**计入错误：把它算成通信失败的话，
         * 只要厂家默认打开四元数上报，串口上就会一直显示IMU有问题。
         * 不更新任何通道的时间戳——它是四元数，不是姿态角。
         */
        imu->quat_frames++;
        return DM_IMU_RX_UNUSED_TYPE;

    default:
        /* 1..4之外的类型。本手册没有定义其它类型的数据帧，
         * 但配置读写的应答也走这个接收ID，两者在字节上分不开。
         * 所以单独一类计数、不当成通信失败，也**不刷新任何通道的时间**——
         * 一条配置应答不能让姿态角看起来是新鲜的。
         */
        imu->other_type_frames++;
        return DM_IMU_RX_OTHER_TYPE;
    }
}

void DM_IMU_Refresh(DM_IMU *imu, uint32_t now)
{
    if (imu == NULL) return;

    for (uint8_t i = 0U; i < (uint8_t)DM_IMU_CH_COUNT; i++)
    {
        DM_IMU_Channel *ch = &imu->ch[i];

        /* received为0时一律判陈旧：last_tick=0在上电后头500ms内
         * 会让无符号减法算出很小的年龄，把"从没来过"显示成"很新鲜"。
         */
        if (ch->received == 0U || (uint32_t)(now - ch->last_tick) > DM_IMU_STALE_MS)
        {
            ch->valid = 0U;
        }
    }
}

uint32_t DM_IMU_AgeMs(const DM_IMU *imu, DM_IMU_ChannelId id, uint32_t now)
{
    if (imu == NULL || (uint8_t)id >= (uint8_t)DM_IMU_CH_COUNT) return UINT32_MAX;
    if (imu->ch[id].received == 0U) return UINT32_MAX;

    return (uint32_t)(now - imu->ch[id].last_tick);
}

uint8_t DM_IMU_IsFresh(const DM_IMU *imu, DM_IMU_ChannelId id, uint32_t now)
{
    if (imu == NULL || (uint8_t)id >= (uint8_t)DM_IMU_CH_COUNT) return 0U;
    if (imu->ch[id].received == 0U) return 0U;

    return ((uint32_t)(now - imu->ch[id].last_tick) <= DM_IMU_STALE_MS) ? 1U : 0U;
}

uint8_t DM_IMU_IsOnline(const DM_IMU *imu, uint32_t now)
{
    if (imu == NULL) return 0U;

    for (uint8_t i = 0U; i < (uint8_t)DM_IMU_CH_COUNT; i++)
    {
        if (DM_IMU_IsFresh(imu, (DM_IMU_ChannelId)i, now) != 0U) return 1U;
    }

    return 0U;
}

uint8_t DM_IMU_HasEverReceived(const DM_IMU *imu)
{
    if (imu == NULL) return 0U;

    for (uint8_t i = 0U; i < (uint8_t)DM_IMU_CH_COUNT; i++)
    {
        if (imu->ch[i].received != 0U) return 1U;
    }

    return 0U;
}

const char *DM_IMU_ChannelName(DM_IMU_ChannelId id)
{
    switch (id)
    {
    case DM_IMU_CH_ACCEL: return "accel";
    case DM_IMU_CH_GYRO:  return "gyro";
    case DM_IMU_CH_EULER: return "euler";
    default:              return "?";
    }
}
