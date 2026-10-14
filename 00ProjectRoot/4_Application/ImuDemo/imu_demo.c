/* ==================================================================
 * DM-IMU-L1 演示应用（串口观测）
 *
 *   依据手册：DM-IMU-L1 六轴惯性测量单元使用说明书 V1.3
 *   手册日期：2026-09-22
 *   对应固件：2.0.3.0（硬件版本 V10 / V11）
 *   对照旧版：DM-IMU-L1 六轴 IMU 模块使用说明书 V1.2（2025-12-05）
 *
 * 本项目**只接收**。STM32这一侧：
 *   - 不发任何CAN帧给IMU，不读写它的寄存器，不改它的配置；
 *   - 输出数据类型、上报周期、通信类型与波特率、从机ID/主机ID，
 *     全部在**厂家上位机**上配置好、重新上电，这边只管收。
 *
 * V1.2 曾经有一张 RID 寄存器表，其中 RID:0x0F"输出数据选择"标着
 * "当前固件不支持修改"；V1.3 里**整张寄存器表都被移出说明书**了
 * （配置管理命令不在该手册展开）。所以那条限制对本项目不成立，
 * 这一轮也没有为它做任何事——本来就没有任何写寄存器的代码。
 *
 * 两个必须跨版本重新核对、不能凭印象套用的点，写在下面常量旁边：
 * 主机ID/从机ID，以及上报周期的单位。
 * ================================================================== */

#include "imu_demo.h"
#include "dm_imu.h"
#include "motor_manager.h"
#include "bsp_can.h"
#include "bsp_uart.h"
#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* ------------------------------------------------------------------
 * 接线与ID约定
 * ------------------------------------------------------------------ */

/* IMU挂在FDCAN1上：1~4号电机也在这一条，1Mbps、Classic CAN标准帧，
 * 与现有总线完全一致，不需要为它改任何总线参数。
 * 另一条FDCAN2保持原样，接5~8号电机。
 */
#define IMU_BUS_INDEX 0U

/* 接收用的ID是**主机ID(MST_ID)**，不是从机ID。
 *
 * V1.3 原文："设备接收使用从机 ID，主动数据和数据读取结果使用主机 ID。"
 * 我们只收主动上报，所以分流要匹配的是主机ID。
 * 按从机ID去匹配的话，帧会一帧不落地进到未知节点统计里，
 * 串口上表现为"IMU完全没反应"，而总线上其实一直是有的。
 *
 * V1.3 给的出厂默认是：从机ID=1(0x01)、主机ID=0x11。
 * **注意从机ID的出厂默认是1，不是0x10**——0x10是本项目选定的配置值，
 * 需要在上位机里改。两个都以"上位机里实际读到的"为准，
 * 改过之后这里的常量要跟着改，否则收不到。
 *
 * 保留这两个ID的另一个理由：按本项目 (节点号<<5)|命令 的编码，
 * 0x01、0x10、0x11 全都落在"节点0"的命令槽里，而节点0不在电机配置表内。
 * 配置校验已经显式拒绝节点ID 0（MOTOR_CONFIG_ERR_NODE_RESERVED），
 * 免得总线上同时存在"电机0x11"和"IMU的0x11"。
 */
#define IMU_MST_ID  0x11U
/* 从机ID：只用于模块接收的读写请求。本项目**不发任何帧给它**，仅登记说明。
 * 配置类改动一律在厂家上位机上做，STM32这边只收——见文件头那段。
 */
#define IMU_SLAVE_ID 0x10U

/* 上报周期（毫秒）。
 *
 * 这里必须说清楚单位，因为V1.2和V1.3在这一项上不一样：
 *   V1.2 规格表："输出频率 100-1000Hz 可调"   —— 是**频率**
 *   V1.3 正文  ："主动上报周期…范围 1 ～ 1000 ms" —— 是**周期**
 * 同一个数字差1000倍。本项目按V1.3的毫秒周期配置：
 * 100Hz 对应的上报周期是 **10 ms**，不是 100。
 *
 * 上位机里那一项叫"数据上报频率"，按上面这条填，填完看实际速率对不对。
 */
#define IMU_REPORT_PERIOD_MS 10U

/* 打印周期，5Hz。与采样频率无关：100Hz上报时每20帧才打印一次。
 * 打得太快会把串口占满，而串口输出本身是阻塞排队的中断开销。
 */
#define IMU_STREAM_PERIOD_MS 1000U

static DM_IMU imu;
static uint8_t stream_on;
static uint32_t stream_tick;
/* 分流登记是否成功。只表示"本模块已能收到报文"，**不是**IMU在线。 */
static uint8_t imu_registered;

/* 只入队，不等发完——和motor_test.c里的UART_Print是同一个做法。
 * 本模块不引用那个函数（它是应用入口里的static），各层自己收口，
 * 设备层完全不认识串口。整条放不下时BSP会整条丢弃并补发溢出提示。
 */
static void Print(const char *text)
{
    (void)BSP_UART_Write((const uint8_t *)text, (uint16_t)strlen(text));
}

/* ------------------------------------------------------------------
 * 分流接入
 * ------------------------------------------------------------------ */

/* MotorManager的分流回调签名。管理层只负责"按总线+ID把帧交出来"，
 * 不认识IMU协议；协议解析全在设备层，所以这一层只做转交。
 * 时间戳在这里取，用主循环的毫秒计数，不在中断里。
 */
static void OnAuxFrame(uint8_t bus_index, const BSP_CAN_Frame *frame, void *user)
{
    (void)user;

    /* 返回值故意不用：单帧的解析结果（外来帧/坏长度/未知类型）
     * 已经由设备层分别计数，这里再判一遍等于把统计拆到两处。
     */
    (void)DM_IMU_HandleFrame(&imu, bus_index, frame, HAL_GetTick());
}

/* 上电调用一次。这里做完，串口上**不会**有任何数据，
 * STATUS也会如实报 link=NEVER——因为确实一个合法帧都还没收到。
 * 这是设计如此：本地准备和"设备在线"是两件事。
 *
 * 也不要在初始化里加"发一帧探测一下"来确认在线：模块只认从机ID的请求帧，
 * 那属于配置/读取通道，本轮明确不碰，而且发出去的帧会不会打扰它的主动上报
 * 也没有实测过。在线与否由主动上报自然给出。
 */
void IMU_Demo_Init(void)
{
    DM_IMU_Init(&imu, IMU_BUS_INDEX, (uint16_t)IMU_MST_ID);
    stream_on = 0U;
    stream_tick = HAL_GetTick();

    imu_registered = 0U;

    if (MotorManager_RegisterAuxFrame(IMU_BUS_INDEX, (uint32_t)IMU_MST_ID,
                                      OnAuxFrame, NULL) != HAL_OK)
    {
        /* 不返回错误：分流表满不该把整机拖住 */
        Print("IMU: AUX FRAME REGISTER FAILED (MOTOR SIDE UNAFFECTED)\r\n");
        return;
    }

    imu_registered = 1U;
}

/* ------------------------------------------------------------------
 * 输出辅助
 * ------------------------------------------------------------------ */

/* 把年龄格式化成人能读的样子。从没收到过时给"--"而不是0——
 * 0会被读成"刚刚收到"，正好是相反的意思。
 */
static void FormatAge(char *out, size_t size, uint32_t age)
{
    if (age == UINT32_MAX) snprintf(out, size, "--");
    else snprintf(out, size, "%lums", (unsigned long)age);
}

/* 追加格式化文本。
 * snprintf返回的是"本该写多长"，截断时它会大于剩余空间，
 * 直接拿它当偏移会让下一段写到缓冲区外面去，所以这里夹一下。
 */
static size_t Appendf(char *buf, size_t size, size_t used,
                      const char *fmt, ...)
{
    if (used + 1U >= size) return used;

    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf + used, size - used, fmt, ap);
    va_end(ap);

    if (n < 0) return used;

    size_t add = (size_t)n;
    if (add > size - used - 1U) add = size - used - 1U;

    return used + add;
}

/* ------------------------------------------------------------------
 * IMU STATUS
 * ------------------------------------------------------------------ */

static void PrintStatus(void)
{
    uint32_t now = HAL_GetTick();
    char text[200];
    char age[16];

    /* 先刷新再读，否则STATUS打印的是上一次Process时的valid，
     * 上电后一直没进过主循环时会把陈旧数据报成有效。
     */
    DM_IMU_Refresh(&imu, now);

    snprintf(text, sizeof(text),
             "IMU STATUS bus=FDCAN1 rx_id=0x%02X (MODULE MST ID) slave=0x%02X "
             "expect_period=%ums\r\n",
             (unsigned int)IMU_MST_ID, (unsigned int)IMU_SLAVE_ID,
             (unsigned int)IMU_REPORT_PERIOD_MS);
    Print(text);

    /* 连上/断过/从没来过，三态分开报。
     *
     * 只在"初始化跑过了"和"收到过合法帧"之间划线：本模块的Init是纯本地
     * 准备，不发帧也不探测，**它跑过不代表IMU在线**。所以这里的判据只看
     * 收帧结果——有通道在超时窗口内=ONLINE，全都过期但曾经收到过=STALE，
     * 一个合法帧都没收到过=NEVER。后两种同样表现为"四类数据全是0"，
     * 合成一个报法就分不出"ID配错了"和"线掉了"。
     */
    if (imu_registered == 0U)
    {
        /* 分流都没登记上，后面那些字段全都没有意义，先说这一条 */
        Print("  link=NOT REGISTERED (AUX FRAME REGISTER FAILED, "
              "NO FRAME CAN REACH THIS MODULE)\r\n");
    }
    else if (DM_IMU_IsOnline(&imu, now) != 0U)
    {
        Print("  link=ONLINE\r\n");
    }
    else if (DM_IMU_HasEverReceived(&imu) != 0U)
    {
        Print("  link=STALE (received before, now older than 500ms)\r\n");
    }
    else
    {
        Print("  link=NEVER (no valid frame since power-on; "
              "check module config and wiring)\r\n");
    }

    for (uint8_t i = 0U; i < (uint8_t)DM_IMU_CH_COUNT; i++)
    {
        const DM_IMU_Channel *ch = &imu.ch[i];

        FormatAge(age, sizeof(age), DM_IMU_AgeMs(&imu, (DM_IMU_ChannelId)i, now));
        snprintf(text, sizeof(text),
                 "  %-5s valid=%u received=%u frames=%lu age=%-7s seq=%lu\r\n",
                 DM_IMU_ChannelName((DM_IMU_ChannelId)i),
                 (unsigned int)ch->valid, (unsigned int)ch->received,
                 (unsigned long)ch->frames, age, (unsigned long)ch->seq);
        Print(text);
    }

    /* 四种"没数据"的原因分开报：合成一个数字就分不出是哪一种了 */
    snprintf(text, sizeof(text),
             "  quat=%lu(valid frames, not decoded) other_type=%lu "
             "bad_len=%lu foreign=%lu\r\n",
             (unsigned long)imu.quat_frames, (unsigned long)imu.other_type_frames,
             (unsigned long)imu.bad_length_frames, (unsigned long)imu.foreign_frames);
    Print(text);

    Print(stream_on != 0U ? "  stream=ON\r\n" : "  stream=OFF\r\n");
    Print("  NOTE: ranges are CAN mapping ranges, not sensor ranges\r\n");
}

/* ------------------------------------------------------------------
 * 只读快照
 * ------------------------------------------------------------------ */

uint8_t IMU_Demo_GetSnapshot(IMU_Demo_Snapshot *out)
{
    if (out == NULL || imu_registered == 0U) return 0U;

    /* now只用来算年龄，不写回任何东西——"读一次"不能等于"收到一帧"。
     * 这里刻意不用DM_IMU_Refresh：它会改valid，而本接口的契约是只读。
     * 新鲜度用DM_IMU_IsFresh现算，它本身也是纯读的。
     */
    uint32_t now = HAL_GetTick();
    const DM_IMU_Channel *euler = &imu.ch[DM_IMU_CH_EULER];

    memset(out, 0, sizeof(*out));
    out->registered     = imu_registered;
    out->online         = DM_IMU_IsOnline(&imu, now);
    out->ever_received  = DM_IMU_HasEverReceived(&imu);

    out->euler_received  = euler->received;
    out->euler_fresh     = DM_IMU_IsFresh(&imu, DM_IMU_CH_EULER, now);
    out->euler_age_ms    = DM_IMU_AgeMs(&imu, DM_IMU_CH_EULER, now);
    out->euler_last_tick = euler->last_tick;
    out->euler_seq       = euler->seq;
    out->euler_frames    = euler->frames;

    /* 从没收到过时这三个数是0，不是真实姿态。调用方必须先看
     * euler_received——直接拿0去算"相对启动姿态的变化"会得到一个
     * 凭空捏出来的角度。
     */
    out->roll_deg  = imu.data.euler_deg[DM_IMU_ROLL];
    out->pitch_deg = imu.data.euler_deg[DM_IMU_PITCH];
    out->yaw_deg   = imu.data.euler_deg[DM_IMU_YAW];

    return 1U;
}

/* ------------------------------------------------------------------
 * IMU STREAM
 * ------------------------------------------------------------------ */

/* 姿态行。fresh=1表示欧拉角新鲜；不新鲜时只报STALE，**不打印数值**——
 * 旧数字留在屏幕上一定会被当成当前姿态读，这比没有数字更糟。
 */
static void PrintAttitudeLine(uint32_t now)
{
    char text[160];
    char age[16];

    FormatAge(age, sizeof(age), DM_IMU_AgeMs(&imu, DM_IMU_CH_EULER, now));

    if (DM_IMU_IsFresh(&imu, DM_IMU_CH_EULER, now) != 0U)
    {
        snprintf(text, sizeof(text),
                 "IMU fresh=1 roll=%.2f pitch=%.2f yaw=%.2f age=%s\r\n",
                 (double)imu.data.euler_deg[DM_IMU_ROLL],
                 (double)imu.data.euler_deg[DM_IMU_PITCH],
                 (double)imu.data.euler_deg[DM_IMU_YAW], age);
    }
    else
    {
        snprintf(text, sizeof(text), "IMU fresh=0 euler=STALE age=%s\r\n", age);
    }

    Print(text);
}

/* 角速度和加速度行。两类各自判新鲜度，任何一类过期都单独标STALE，
 * 免得看到加速度还在动就以为姿态也在动。
 */
static void PrintMotionLine(uint32_t now)
{
    char text[192];
    char age[16];
    size_t used = 0U;

    FormatAge(age, sizeof(age), DM_IMU_AgeMs(&imu, DM_IMU_CH_GYRO, now));
    if (DM_IMU_IsFresh(&imu, DM_IMU_CH_GYRO, now) != 0U)
    {
        used = Appendf(text, sizeof(text), used,
                       "GYRO(rad/s)=%.3f,%.3f,%.3f age=%s  ",
                       (double)imu.data.gyro_rad_s[0],
                       (double)imu.data.gyro_rad_s[1],
                       (double)imu.data.gyro_rad_s[2], age);
    }
    else
    {
        used = Appendf(text, sizeof(text), used, "GYRO(rad/s)=STALE age=%s  ", age);
    }

    FormatAge(age, sizeof(age), DM_IMU_AgeMs(&imu, DM_IMU_CH_ACCEL, now));
    if (DM_IMU_IsFresh(&imu, DM_IMU_CH_ACCEL, now) != 0U)
    {
        used = Appendf(text, sizeof(text), used,
                       "ACC(m/s2)=%.2f,%.2f,%.2f age=%s\r\n",
                       (double)imu.data.accel_mps2[0],
                       (double)imu.data.accel_mps2[1],
                       (double)imu.data.accel_mps2[2], age);
    }
    else
    {
        used = Appendf(text, sizeof(text), used, "ACC(m/s2)=STALE age=%s\r\n", age);
    }

    (void)used;
    Print(text);
}

void IMU_Demo_Process(void)
{
    uint32_t now = HAL_GetTick();

    /* 每轮都刷：valid只降不升，靠收帧置位、靠这里过期。
     * 收不到帧时没有别的地方会把它改回0。
     */
    DM_IMU_Refresh(&imu, now);

    if (stream_on == 0U) return;
    if ((uint32_t)(now - stream_tick) < IMU_STREAM_PERIOD_MS) return;

    stream_tick = now;
    PrintAttitudeLine(now);
    PrintMotionLine(now);
}

/* ------------------------------------------------------------------
 * 串口命令
 * ------------------------------------------------------------------ */

uint8_t IMU_Demo_IsStreaming(void)
{
    return stream_on;
}

/* 切出第一个词，rest指向其余部分。多余空格会被跳过：
 * 手打命令多一个空格不该被当成格式错误。
 */
static char *SplitWord(char *args, char **rest)
{
    while (isspace((unsigned char)*args)) args++;

    char *word = args;
    while (*args != '\0' && !isspace((unsigned char)*args)) args++;
    if (*args != '\0') *args++ = '\0';
    while (isspace((unsigned char)*args)) args++;

    *rest = args;
    return word;
}

static void PrintUsage(void)
{
    Print("FORMAT: IMU STATUS / IMU STREAM ON / IMU STREAM OFF\r\n");
}

void IMU_Demo_HandleCommand(char *args)
{
    char *rest;
    char *word = SplitWord(args, &rest);

    if (*word == '\0')
    {
        PrintUsage();
        return;
    }

    if (strcmp(word, "STATUS") == 0 && *rest == '\0')
    {
        PrintStatus();
        return;
    }

    if (strcmp(word, "STREAM") == 0)
    {
        if (strcmp(rest, "ON") == 0)
        {
            stream_on = 1U;
            stream_tick = HAL_GetTick();
            Print("IMU STREAM ON (5Hz, READ ONLY, NO MOTOR COMMAND)\r\n");
            /* 立刻出一行，省得等一个周期才知道通没通 */
            PrintAttitudeLine(HAL_GetTick());
            PrintMotionLine(HAL_GetTick());
            return;
        }
        if (strcmp(rest, "OFF") == 0)
        {
            /* 只停打印。CAN接收继续，数据继续更新，重新ON时立刻是新的。 */
            stream_on = 0U;
            Print("IMU STREAM OFF (STILL RECEIVING)\r\n");
            return;
        }
    }

    PrintUsage();
}
