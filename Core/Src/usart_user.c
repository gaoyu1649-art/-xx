#include <string.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "usart.h"
#include "usart_user.h"
#include "comp_state.h"
#include "comp_servo.h"

/* ============================================================================
 * 视觉模块（usart_user.c）—— 所有视觉相关逻辑都在本文件
 * UART4 115200 8N1：TX 发给 MaixCAM（命令），RX 收它的结果帧。
 *
 * 【函数地图】
 * 一、收帧（中断路径）
 *   USART_Vision_StartDMA()        重挂 UART4 RX+DMA(IDLE)（Receive_data 每2ms 也会重试）
 *   HAL_UARTEx_RxEventCallback()   DMA IDLE 回调 → 逐字节交 vision_receive_byte()
 *   vision_receive_byte()          组帧 AA 类别 信息 0D → vision_accept_frame(cat,info)
 *   vision_accept_frame()          按类别分派：数字 / unknown / READY / ACK / RESET_ACK / 灯色
 *
 * 二、数字窗（选路）
 *   DigitWindow_Push()             进 5 槽（左旧右新；'0'=unknown 占位，不投票）
 *   DigitWindow_Select()           5 槽全满、年龄≤700ms、n/w/h 任一≥3 票 → 返回路线
 *   USART_Vision_TrySelectRoute()  按 K3/K8 时冻结快照 → 成功写 vision_route
 *
 * 三、握手（vision_stage: IDLE → STARTING → RUNNING）
 *   USART_Vision_BeginStart()      选路成功后 → STARTING
 *   USART_Vision_Service()         每2ms 调度：STARTING 发 S（100ms 重发，1s 超时）
 *                                  IDLE 且 vision_reset_needed → 发 N（200ms 重发）
 *   vision_send_command()          组命令帧 IT 发送：Vision_PackCommand（CRC16 + 转义）
 *   HAL_UART_TxCpltCallback()      N 发完 → 开 epoch 计时，等 RESET_ACK（450ms 兜底）
 *   vision_confirm_start()/fail()  收到 ACK/灯色 → RUNNING；1s 超时 → IDLE
 *   USART_Vision_ReadyFresh()      按 K3/K8 前检查：近 700ms 内收到过 READY
 *
 * 四、复位同步（N 命令）
 *   USART_Vision_RequestResync()   上电 / 退出循迹 / START 超时 → 清状态并请求发 N
 *   vision_begin_recovery_locked() 空闲时收到旧 ACK/灯色 → 相机还在 LIGHT，请求发 N
 *   vision_epoch_open 等三个变量  N 之后的新 epoch 门：等 RESET_ACK 或 450ms 兜底，
 *                                  之后还要先收到新的有效 digit 才接受 READY
 *
 * 五、灯色
 *   USART_Vision_SetLightEnabled() freertos 在出环+直角确认后才置 1（置1=开始收灯色）
 *   vision_accept_frame()          只有 RUNNING 且 enabled 时才接受 'e'/'r'
 *   Vision_GreenReleaseConfirmed() 绿灯两帧（间隔≤1500ms）才确认放行；红黄单帧在 freertos 里
 *   Vision_GreenFilterReset()      进入新一轮循迹时，把绿灯确认的序号基线对齐
 *
 * 六、LED 绿色状态（led_show.c 用）
 *   USART_Vision_StatusGreenActive()  数字+READY 已锁存且还没开始过自动 → 绿灯闪
 *
 * 【帧格式速记】
 *   视觉 → 电控：AA 31 xx 0D 数字(n=1/w=2/h=3)、AA 30 30 0D unknown、
 *                AA 33 52 0D READY、AA 33 41 0D START_ACK、AA 33 4E 0D RESET_ACK、
 *                AA 32 65 0D 红/黄 e、AA 32 72 0D 绿 r
 *   电控 → 视觉：S = AA 55 01 53 40 1D 0D（开始灯色识别）
 *                N = AA 55 01 4E 80 14 0D（复位到数字识别）
 * ========================================================================== */
#define RX_BUF_SIZE 100u

static volatile uint8_t vision_message[RX_BUF_SIZE];
volatile uint8_t vision_route;
volatile uint8_t vision_light_enabled;
volatile uint8_t vision_light;
volatile VisionStartTiming vision_start;
volatile VisionLightStats vision_stats;

/* 视觉逻辑全部在本文件内（数字窗/握手/灯色）。以下状态只在 UART4 ISR 或关中断的任务路径访问。 */
static volatile DigitWindow vision_digit_window;
static volatile bool vision_reset_needed;
static volatile bool vision_epoch_open;          /* 已确认/兜底进入 N 后的新 epoch，允许接收首个有效 digit */
static volatile bool vision_epoch_wait_started;  /* 首个 N 已发完，等待 RESET_ACK 或兼容旧相机的兜底超时 */
static volatile uint32_t vision_epoch_deadline_ms;
static volatile bool vision_start_light_seen;
static uint8_t vision_frame[4];
static uint8_t vision_used;
static uint16_t vision_skip;  /* 本次 DMA 中已经在切换窗口前收到的字节数 */

/* UART4 TX 单缓冲：只在上一帧 IT 发完后覆盖，不在 RX ISR 中阻塞发送。 */
static uint8_t vision_tx_buf[16];
static volatile bool vision_tx_busy;
static volatile bool vision_tx_is_reset;
static uint32_t vision_tx_done_ms;

volatile uint8_t RC_message[RC_FRAME_MAX];
volatile uint8_t RC_len;
volatile uint8_t RC_ready;
volatile uint32_t RC_frame_ms;
volatile RC_Diagnostics rc_diag;
static uint8_t rc_rx_frame[RC_FRAME_MAX];   /* 组帧缓冲 */
static uint8_t rc_rx_used;                  /* 已缓存字节数 */

/* CRC8：poly 0x07，覆盖 LEN + CMD + DATA */
static uint8_t rc_crc8(const uint8_t *bytes, unsigned length)
{
    uint8_t crc = 0;
    for (unsigned i = 0; i < length; i++) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; bit++) {
            if (crc & 0x80u) crc = (uint8_t)((crc << 1) ^ RC_CRC_POLY);
            else             crc = (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/* 丢掉最前面 n 个字节，剩下的往前挪（逐字节重新找帧头）*/
static void rc_rx_discard(uint8_t n)
{
    if (n >= rc_rx_used) { rc_rx_used = 0; return; }
    rc_rx_used = (uint8_t)(rc_rx_used - n);
    memmove(rc_rx_frame, rc_rx_frame + n, rc_rx_used);
}

/* 校验失败时逐字节重新寻找帧头。 */
static void rc_rx_byte_in(uint8_t byte)
{
    if (rc_rx_used >= RC_FRAME_MAX) rc_rx_used = 0;
    rc_rx_frame[rc_rx_used++] = byte;

    for (;;) {
        if (rc_rx_used == 0u) break;

        if (rc_rx_frame[0] != (uint8_t)RC_HDR0 ||
            (rc_rx_used >= 2u && rc_rx_frame[1] != (uint8_t)RC_HDR1)) {
            rc_rx_discard(1);
            continue;
        }
        if (rc_rx_used < 3u) break;                    /* 长度字节还没收到 */

        uint8_t len = rc_rx_frame[2];
        if (len > RC_MAX_DATA) { rc_rx_discard(1); continue; }

        uint8_t total = (uint8_t)(5u + len);
        if (rc_rx_used < total) break;                 /* 半帧，等后续字节 */

        if (rc_crc8(rc_rx_frame + 2, (unsigned)len + 2u) != rc_rx_frame[total - 1u]) {
            rc_diag.crc_errors++;
            rc_rx_discard(1);                          /* 逐字节重同步 */
            continue;
        }

        /* 防止心跳或摇杆帧覆盖尚未处理的按键。 */
        const bool pending_key = RC_ready && (uint8_t)RC_message[3] == RC_CMD_KEY &&
            ((uint8_t)RC_message[2] == RC_KEY_SHORT_LEN || (uint8_t)RC_message[2] == RC_DATA_LEN);
        const bool incoming_key = rc_rx_frame[3] == RC_CMD_KEY &&
            (len == RC_KEY_SHORT_LEN || len == RC_DATA_LEN);
        if (RC_ready) rc_diag.overwritten++;
        if (pending_key && !incoming_key &&
            (uint32_t)(HAL_GetTick() - RC_frame_ms) < RC_LINK_TIMEOUT_MS) {
            rc_rx_used = 0u;
            break;
        }
        memcpy((void *)RC_message, rc_rx_frame, total);
        RC_frame_ms = HAL_GetTick();
        RC_len   = total;
        RC_ready = 1u;
        rc_rx_used = 0u;
        break;
    }
}

/* ================= 视觉核心：状态变量 / 数字窗 / 绿灯确认 / 握手命令 ================= */
volatile VisionStage_t vision_stage = VISION_IDLE;
static volatile uint8_t vision_valid_digit_seen = 0u;
static volatile uint8_t vision_ready_latched = 0u;
static uint8_t vision_ever_started = 0u;

/* LED 绿色状态灯：视觉初始化完成（数字+READY 锁存）且尚未开始过自动。 */
bool USART_Vision_StatusGreenActive(void)
{
    return vision_valid_digit_seen && vision_ready_latched && !vision_ever_started;
}

/* 握手成功（收到 START_ACK 或 STARTING 期间看到有效灯色）→ RUNNING。*/
static bool vision_confirm_start(uint32_t now_ms)
{
    (void)now_ms;
    if (vision_stage != VISION_STARTING) return false;
    vision_stage = VISION_RUNNING;
    vision_ever_started = 1u;
    return true;
}

/* START 等 1s 超时 → 回 IDLE（调用者随后会发 N 恢复）。*/
static bool vision_start_fail(uint32_t now_ms)
{
    (void)now_ms;
    if (vision_stage != VISION_STARTING) return false;
    vision_stage = VISION_IDLE;
    return true;
}

/* TrySelectRoute 返回非 0 后调用：进入 STARTING，由 USART_Vision_Service 发 S 握手。 */
bool USART_Vision_BeginStart(void)
{
    if (vision_route != (uint8_t)'n' && vision_route != (uint8_t)'w' && vision_route != (uint8_t)'h')
        return false;
    vision_stage = VISION_STARTING;
    return true;
}

/* 绿灯确认滤波器复位：进入新一轮循迹时，把序号基线对齐到当前 vision_stats.green。*/
void Vision_GreenFilterReset(VisionGreenFilter_t *filter, uint32_t green_seq)
{
    if (filter == NULL) return;
    filter->seq_seen = green_seq;
    filter->last_ms = 0u;
    filter->hits = 0u;
}

/* 至少两帧有效 'r'（间隔≤1500ms）才返回 true；夹在中间的 unknown 不累加也不清零。*/
bool Vision_GreenReleaseConfirmed(VisionGreenFilter_t *filter, uint8_t light,
                                  uint32_t green_seq, uint32_t now_ms)
{
    if (filter == NULL) return false;
    if (light == (uint8_t)'r') {
        if (green_seq != filter->seq_seen) {
            const uint32_t added = green_seq - filter->seq_seen;
            if (filter->hits != 0u &&
                (uint32_t)(now_ms - filter->last_ms) <= VISION_GREEN_RELEASE_GAP_MS) {
                const uint32_t total = (uint32_t)filter->hits + added;
                filter->hits = (uint8_t)(total >= VISION_GREEN_RELEASE_FRAMES
                                         ? VISION_GREEN_RELEASE_FRAMES : total);
            } else {
                filter->hits = (added >= VISION_GREEN_RELEASE_FRAMES
                                ? VISION_GREEN_RELEASE_FRAMES : 1u);
            }
            filter->seq_seen = green_seq;
            filter->last_ms = now_ms;
        }
    } else {
        filter->hits = 0u;
        filter->seq_seen = green_seq;
    }
    return filter->hits >= VISION_GREEN_RELEASE_FRAMES;
}

/* 5 槽数字窗清零（退出/复位时）。*/
void DigitWindow_Reset(DigitWindow *window)
{
    if (window == NULL) return;
    memset(window, 0, sizeof *window);
}

/* 推入一个样本（左移）：n/w/h 有效票，其它按 '0'(unknown) 占位。*/
void DigitWindow_Push(DigitWindow *window, uint8_t sample, uint32_t now_ms)
{
    if (window == NULL) return;
    if (sample != 'n' && sample != 'w' && sample != 'h') sample = '0';
    for (unsigned i = 1u; i < VISION_DIGIT_SLOTS; i++) {
        window->value[i - 1u] = window->value[i];
        window->timestamp_ms[i - 1u] = window->timestamp_ms[i];
    }
    window->value[VISION_DIGIT_SLOTS - 1u] = sample;
    window->timestamp_ms[VISION_DIGIT_SLOTS - 1u] = now_ms;
    if (window->count < VISION_DIGIT_SLOTS) window->count++;
}

/* 5 槽全满、年龄≤700ms、n/w/h 任一≥3 票才返回路线；否则返回 0 并给出 reason。*/
uint8_t DigitWindow_Select(const DigitWindow *window, uint32_t now_ms,
                           DigitSelect_t *reason)
{
    if (reason != NULL) *reason = DIGIT_SELECT_OK;
    if (window == NULL || window->count < VISION_DIGIT_SLOTS) {
        if (reason != NULL) *reason = DIGIT_SELECT_UNFILLED;
        return 0u;
    }

    unsigned votes[3] = {0u, 0u, 0u};
    bool stale = false;
    for (unsigned i = 0u; i < VISION_DIGIT_SLOTS; i++) {
        if ((uint32_t)(now_ms - window->timestamp_ms[i]) > VISION_DIGIT_MAX_AGE_MS) {
            stale = true;
        }
        switch (window->value[i]) {
            case 'n': votes[0]++; break;
            case 'w': votes[1]++; break;
            case 'h': votes[2]++; break;
            default: break;
        }
    }
    if (stale) {
        if (reason != NULL) *reason = DIGIT_SELECT_STALE;
        return 0u;
    }

    unsigned winners = 0u;
    unsigned winner = 0u;
    for (unsigned i = 0u; i < 3u; i++) {
        if (votes[i] >= VISION_DIGIT_MIN_VOTES) {
            winners++;
            winner = i;
        }
    }
    if (winners == 1u) {
        static const uint8_t routes[3] = {'n', 'w', 'h'};
        return routes[winner];
    }
    if (winners > 1u) {
        if (reason != NULL) *reason = DIGIT_SELECT_TIE;
        return 0u;
    }

    if (reason != NULL) {
        unsigned top = votes[0];
        unsigned tied = 0u;
        for (unsigned i = 0u; i < 3u; i++) {
            if (votes[i] > top) top = votes[i];
        }
        for (unsigned i = 0u; i < 3u; i++) {
            if (votes[i] == top && top > 0u) tied++;
        }
        *reason = (tied > 1u) ? DIGIT_SELECT_TIE : DIGIT_SELECT_NO_MAJORITY;
    }
    return 0u;
}

/* CRC16-Modbus（反射 0xA001，初值 0xFFFF）—— 视觉命令校验用。*/
uint16_t Vision_CRC16Modbus(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    if (data == NULL) return crc;
    for (uint16_t i = 0u; i < len; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0u; bit < 8u; bit++) {
            if (crc & 0x0001u) crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            else crc = (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

/* 命令转义：AA→1B A1、55→1B 56、0D→1B 0E、1B→1B 1B。*/
uint16_t Vision_EscapeData(const uint8_t *in, uint16_t len,
                           uint8_t *out, uint16_t cap)
{
    if ((in == NULL && len != 0u) || out == NULL) return 0u;
    uint16_t used = 0u;
    for (uint16_t i = 0u; i < len; i++) {
        uint8_t byte = in[i];
        uint16_t need = 1u;
        uint8_t second = 0u;
        bool escape = false;
        switch (byte) {
            case 0xAAu: escape = true; second = 0xA1u; break;
            case 0x55u: escape = true; second = 0x56u; break;
            case 0x0Du: escape = true; second = 0x0Eu; break;
            case 0x1Bu: escape = true; second = 0x1Bu; break;
            default: break;
        }
        if (escape) need = 2u;
        if ((uint32_t)used + need > (uint32_t)cap) return 0u;
        if (escape) {
            out[used++] = 0x1Bu;
            out[used++] = second;
        } else {
            out[used++] = byte;
        }
    }
    return used;
}

/* 组电控→视觉命令：AA 55 | len=1,cmd,crc16(转义) | 0D；S/N 都是 7 字节。*/
uint16_t Vision_PackCommand(uint8_t cmd, uint8_t *out, uint16_t cap)
{
    if (out == NULL) return 0u;
    uint8_t raw[4] = {1u, cmd, 0u, 0u};
    uint16_t crc = Vision_CRC16Modbus(raw, 2u);
    raw[2] = (uint8_t)(crc & 0xFFu);
    raw[3] = (uint8_t)((crc >> 8) & 0xFFu);
    uint8_t escaped[8];
    uint16_t elen = Vision_EscapeData(raw, sizeof raw, escaped, sizeof escaped);
    if (elen == 0u || cap < (uint16_t)(2u + elen + 1u)) return 0u;
    out[0] = 0xAAu;
    out[1] = 0x55u;
    memcpy(&out[2], escaped, elen);
    out[2u + elen] = 0x0Du;
    return (uint16_t)(2u + elen + 1u);
}
/* 重挂 UART4 RX+DMA(IDLE)；RxState 非 READY 直接返回（Receive_data 每2ms 重试）。*/
void USART_Vision_StartDMA(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (huart4.RxState == HAL_UART_STATE_READY) {
        if (HAL_UARTEx_ReceiveToIdle_DMA(&huart4, (uint8_t *)vision_message, RX_BUF_SIZE) == HAL_OK) {
            vision_skip = 0u;
            if (huart4.hdmarx != NULL) {
                __HAL_DMA_DISABLE_IT(huart4.hdmarx, DMA_IT_HT);
            }
        }
    }
    __set_PRIMASK(primask);
}

/* 调用方已关中断。DMA 为 NORMAL 模式，空闲回调可能尚未交付上一阶段的数据。 */
static void vision_discard_pending(void)
{
    vision_used = 0u;
    vision_skip = 0u;
    if (huart4.RxState == HAL_UART_STATE_BUSY_RX && huart4.hdmarx != NULL) {
        vision_skip = (uint16_t)(RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart4.hdmarx));
    }
}

/* 以下 _locked 辅助要求 UART4 中断不会并发访问数字窗（调用者已关中断）。 */
static void vision_sync_live_locked(void)
{
    const DigitWindow *window = (const DigitWindow *)&vision_digit_window;
    for (unsigned i = 0u; i < VISION_DIGIT_SLOTS; i++) {
        vision_stats.live5[i] = window->value[i];
        vision_stats.live_ms[i] = window->timestamp_ms[i];
    }
}

/* 清数字窗 + 诊断镜像（调用者已关中断）。*/
static void vision_clear_digits_locked(void)
{
    DigitWindow_Reset((DigitWindow *)&vision_digit_window);
    for (unsigned i = 0u; i < VISION_DIGIT_SLOTS; i++) {
        vision_stats.live5[i] = 0u;
        vision_stats.live_ms[i] = 0u;
    }
}

/* 推一槽数字并同步诊断镜像（调用者已关中断）。*/
static void vision_push_digit_locked(uint8_t sample, uint32_t now_ms)
{
    DigitWindow_Push((DigitWindow *)&vision_digit_window, sample, now_ms);
    vision_sync_live_locked();
}

/* 视觉停在 LIGHT/旧 ACK：丢掉旧数字样本并要求服务层发 N，READY 也必须重新建立。 */
static void vision_begin_recovery_locked(void)
{
    if (vision_reset_needed) return;
    vision_reset_needed = true;
    vision_epoch_open = false;
    vision_epoch_wait_started = false;
    vision_epoch_deadline_ms = 0u;
    vision_ready_latched = 0u;
    vision_clear_digits_locked();
}

/* 清视觉运行态：route/light_enabled/light/start_light_seen，vision_stage 回 IDLE。*/
void USART_Vision_ResetState(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    vision_discard_pending();
    vision_route          = 0u;
    vision_stage          = VISION_IDLE;   /* 退出/复位后回到待机 */
    vision_light_enabled  = 0u;
    vision_light          = 0u;
    vision_start_light_seen = false;
    vision_stats.light_confirmed = 0u;
    __set_PRIMASK(primask);
}

/* 上电/退出循迹/超时：ResetState + 清数字/READY 锁存 + vision_reset_needed=true（Service 会发 N）。*/
void USART_Vision_RequestResync(void)
{
    USART_Vision_ResetState();

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    vision_discard_pending();
    vision_clear_digits_locked();
    vision_reset_needed = true;
    vision_epoch_open = false;
    vision_epoch_wait_started = false;
    vision_epoch_deadline_ms = 0u;
    vision_valid_digit_seen = 0u;
    vision_ready_latched = 0u;
    __set_PRIMASK(primask);
}

/* 近 700ms 内收到过 READY 且已锁存 → true（按 K3/K8 前的检查，调用者传的 now 会被忽略）。*/
bool USART_Vision_ReadyFresh(uint32_t now_ms)
{
    (void)now_ms;  /* 调用者取的 tick 可能比随后到达的 READY 旧一毫秒；关中断后再取当前 tick。 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = HAL_GetTick();
    bool fresh = vision_ready_latched &&
                 (uint32_t)(now - vision_stats.ready_last_ms) <= VISION_READY_FRESH_MS;
    __set_PRIMASK(primask);
    return fresh;
}

/* 按键瞬间冻结窗口；只有有效多数才发布 vision_route 并返回 n/w/h。 */
uint8_t USART_Vision_TrySelectRoute(uint32_t now_ms)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    DigitWindow snapshot = *(const DigitWindow *)&vision_digit_window;
    vision_start.key_ms          = now_ms;
    vision_start.request_ms      = 0u;
    vision_start.ack_ms          = 0u;
    vision_start.ack_latency_ms  = 0u;
    vision_start.locked_ms       = 0u;
    vision_start.depart_ms       = 0u;
    vision_start.requests        = 0u;
    vision_start.retries         = 0u;
    vision_start.route           = 0u;
    vision_start.reject_reason   = 0u;
    vision_start_light_seen      = false;
    vision_route                 = 0u;
    for (unsigned i = 0u; i < VISION_DIGIT_SLOTS; i++) {
        vision_start.snapshot5[i] = snapshot.value[i];
        vision_start.snapshot_ms[i] = snapshot.timestamp_ms[i];
    }
    vision_stats.digit_snapshots++;

    DigitSelect_t reason = DIGIT_SELECT_OK;
    uint8_t route = DigitWindow_Select(&snapshot, now_ms, &reason);
    if (route != 0u) {
        vision_route = route;
        vision_start.route = route;
        vision_start.locked_ms = now_ms;
    } else {
        vision_start.reject_reason = (uint8_t)reason;
        switch (reason) {
            case DIGIT_SELECT_UNFILLED:   vision_stats.rejected_unfilled++; break;
            case DIGIT_SELECT_STALE:      vision_stats.rejected_stale++; break;
            case DIGIT_SELECT_NO_MAJORITY: vision_stats.rejected_no_majority++; break;
            case DIGIT_SELECT_TIE:        vision_stats.rejected_tie++; break;
            default: break;
        }
    }
    __set_PRIMASK(mask);
    return route;
}

/* 调用方置 vision_tx_busy 后立刻发；回调只清忙标志，不在 ISR 中阻塞。 */
static bool vision_send_command(uint8_t cmd)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (vision_tx_busy && huart4.gState == HAL_UART_STATE_READY) vision_tx_busy = false;
    if (vision_tx_busy || huart4.gState != HAL_UART_STATE_READY) {
        __set_PRIMASK(mask);
        return false;
    }
    uint16_t len = Vision_PackCommand(cmd, vision_tx_buf, sizeof vision_tx_buf);
    if (len == 0u) {
        __set_PRIMASK(mask);
        return false;
    }
    vision_tx_busy = true;
    vision_tx_is_reset = (cmd == VISION_CMD_RESET_DIGITS);
    HAL_StatusTypeDef status = HAL_UART_Transmit_IT(&huart4, vision_tx_buf, len);
    if (status != HAL_OK) {
        vision_tx_busy = false;
        vision_tx_is_reset = false;
    }
    __set_PRIMASK(mask);
    return status == HAL_OK;
}

/* UART4 发送完成：清 tx_busy；若是 N，开始等 RESET_ACK 的新 epoch 计时（450ms 兜底）。*/
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart4) return;
    vision_tx_busy = false;
    vision_tx_done_ms = HAL_GetTick();
    if (vision_tx_is_reset) {
        vision_tx_is_reset = false;
        /* N 的最后一个字节已发完：此前收到的数字/READY 都属旧 epoch，全部作废。 */
        vision_discard_pending();
        vision_clear_digits_locked();
        vision_reset_needed = true;
        if (!vision_epoch_wait_started) {
            /* 首个 N 已完整发出：新相机应回 RESET_ACK；旧相机保持兼容，超时后兜底开门。 */
            vision_epoch_wait_started = true;
            vision_epoch_deadline_ms = vision_tx_done_ms + VISION_RESET_ACK_TIMEOUT_MS;
        }
        vision_valid_digit_seen = 0u;
        vision_ready_latched = 0u;
    }
}

/* freertos 出环+直角确认后置 1；改变时同时清 vision_light 等结论。*/
void USART_Vision_SetLightEnabled(uint8_t enabled)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    vision_discard_pending();
    vision_light = 0u;
    vision_stats.light_confirmed = 0u;
    vision_light_enabled = enabled ? 1u : 0u;
    if (enabled) vision_stats.gate_ms = HAL_GetTick();
    __set_PRIMASK(primask);
}

/* 非阻塞发送调度 + START 握手状态机；每 2 ms 由 Receive_data 调用。 */
void USART_Vision_Service(void)
{
    static VisionStage_t prev_state = VISION_IDLE;
    static uint32_t ack_baseline;
    static uint32_t s_last_tx_ms;
    static uint32_t s_sent_count;
    static uint32_t reset_last_ms;
    static bool reset_active;
    static bool reset_sent;

    uint32_t now = HAL_GetTick();
    VisionStage_t state = vision_stage;

    if (vision_reset_needed && vision_epoch_wait_started && !vision_epoch_open &&
        (int32_t)(now - vision_epoch_deadline_ms) >= 0) {
        /* 没收到新相机的 RESET_ACK：给旧相机兼容兜底，保护窗口内已丢掉旧流。 */
        vision_epoch_open = true;
    }

    if (state == VISION_STARTING) {
        if (prev_state != VISION_STARTING) {
            ack_baseline = vision_stats.ack_count;
            s_last_tx_ms = 0u;
            s_sent_count = 0u;
        }

        bool ack = s_sent_count > 0u && vision_stats.ack_count != ack_baseline;
        bool light = vision_start_light_seen;
        if (ack || light) {
            taskENTER_CRITICAL();
            if (vision_stage == VISION_STARTING) {
                (void)vision_confirm_start(now);
                vision_start.ack_ms = now;
                vision_start.ack_latency_ms = now - vision_start.key_ms;
                if (ack) vision_stats.start_ack_confirms++;
                else     vision_stats.start_light_confirms++;

                /* 握手成功 → 交回旧自动流程：收臂 + 切 Gray_Scale。 */
                vision_discard_pending();
                vision_light_enabled = 0u;
                vision_light = 0u;
                arm_toggle_gantry_request = false;
                arm_toggle_clamp_request = false;
                arm_place_request = false;
                arm_force_fold_request = true;
                model = Gray_Scale;
                system = Active;
            }
            taskEXIT_CRITICAL();
            prev_state = vision_stage;
            return;
        }

        if ((uint32_t)(now - vision_start.key_ms) >= VISION_START_TIMEOUT_MS) {
            taskENTER_CRITICAL();
            if (vision_stage == VISION_STARTING) {
                (void)vision_start_fail(now);
                vision_stats.start_timeouts++;
                vision_start_light_seen = false;
                vision_route = 0u;
                vision_reset_needed = true;
                vision_epoch_open = false;
                vision_epoch_wait_started = false;
                vision_epoch_deadline_ms = 0u;
                vision_ready_latched = 0u;
                vision_clear_digits_locked();
                model = Chassis_Control;
            }
            taskEXIT_CRITICAL();
            state = vision_stage;
            prev_state = state;
            /* 失败后落入下方 N 恢复调度，把可能已切 LIGHT 的视觉拉回 DIGIT。 */
        } else {
            if ((s_sent_count == 0u ||
                 (uint32_t)(now - s_last_tx_ms) >= VISION_START_RETRY_MS) &&
                vision_send_command(VISION_CMD_START)) {
                s_sent_count++;
                s_last_tx_ms = now;
                vision_start.requests++;
                vision_start.retries = vision_start.requests - 1u;
                if (vision_start.request_ms == 0u && s_sent_count == 1u) {
                    vision_start.request_ms = now;
                }
            }
            prev_state = VISION_STARTING;
            return;
        }
    } else {
        prev_state = state;
    }

    bool need_reset = vision_reset_needed && !vision_epoch_open &&
        (state == VISION_IDLE || state == VISION_IDLE);
    if (!need_reset) {
        reset_active = false;
        return;
    }
    if (!reset_active) {
        reset_active = true;
        reset_sent = false;
    }
    if (!reset_sent || (uint32_t)(now - reset_last_ms) >= VISION_RESET_RETRY_MS) {
        if (vision_send_command(VISION_CMD_RESET_DIGITS)) {
            reset_sent = true;
            reset_last_ms = now;
            vision_stats.reset_tx++;
            vision_stats.last_reset_ms = now;
            /* N 复位同时清有效数字/READY 锁存，丢掉已进 DMA 但尚未解析的旧字节。 */
            uint32_t mask = __get_PRIMASK();
            __disable_irq();
            vision_discard_pending();
            vision_clear_digits_locked();
            vision_valid_digit_seen = 0u;
            vision_ready_latched = 0u;
            __set_PRIMASK(mask);
        }
    }
}

/* 视觉 → 电控：只在这里把字节变成事件，所有阻塞动作留在任务层。 */
static void vision_accept_frame(uint8_t cat, uint8_t info)
{
    uint32_t now = HAL_GetTick();
    VisionStage_t state = vision_stage;

    if ((cat == '1' || cat == 1u) && (info == 'n' || info == 'w' || info == 'h')) {
        if (vision_reset_needed && !vision_epoch_open) {
            /* 还没收到 RESET_ACK/兜底超时：这是复位前的在途 digit，不能重开锁存或提前采样。 */
            vision_stats.ignored_digits++;
            return;
        }
        vision_valid_digit_seen = 1u;
        if (state == VISION_IDLE || state == VISION_IDLE || state == VISION_STARTING) {
            vision_reset_needed = false;
            vision_push_digit_locked(info, now);
            vision_stats.digits++;
        } else {
            vision_stats.ignored_digits++;
        }
        return;
    }

    if (cat == '0' || cat == 0u) {
        if (state == VISION_RUNNING) {
            if (vision_light_enabled) vision_stats.light_unknown++;
            return;
        }
        if (state == VISION_IDLE || state == VISION_IDLE || state == VISION_STARTING) {
            /* 恢复期间 unknown 与 LIGHT unknown 字节相同，不能当数字采样，也不能清确认。 */
            if (!vision_reset_needed && !vision_light_enabled) {
                vision_push_digit_locked('0', now);
                vision_stats.unknown++;
            } else {
                vision_stats.ignored_digits++;
            }
            return;
        }
        vision_stats.ignored_digits++;
        return;
    }

    if ((cat == '3' || cat == 3u) && info == 'N') {
        if (vision_reset_needed && vision_epoch_wait_started) {
            vision_epoch_open = true;
            vision_stats.reset_ack_count++;
        }
        return;
    }

    if ((cat == '3' || cat == 3u) && info == 'R') {
        if (vision_reset_needed) {
            /* 新 epoch 必须先有有效 digit；READY 不得单独清除恢复门或重开就绪锁存。 */
            return;
        }
        vision_stats.ready_count++;
        vision_stats.ready_last_ms = now;
        vision_ready_latched = 1u;
        return;
    }

    if ((cat == '3' || cat == 3u) && info == 'A') {
        vision_stats.ack_count++;
        vision_stats.last_ack_ms = now;
        if (state == VISION_IDLE || state == VISION_IDLE) {
            /* 自己不在 STARTING 却收到 ACK：视觉可能停在上一轮 LIGHT。 */
            vision_begin_recovery_locked();
        }
        return;
    }

    if ((cat == '2' || cat == 2u) && (info == 'e' || info == 'r')) {
        if (state == VISION_STARTING) {
            vision_start_light_seen = true;
            vision_stats.ignored_lights++;
            return;
        }
        if (state == VISION_RUNNING) {
            if (!vision_light_enabled) {
                vision_stats.ignored_lights++;
                return;
            }
            /* 安全偏置：有效 'e'(红/黄)单帧立即写vision_light供底盘停车；
               有效 'r'计数供底盘做两帧确认(间隔≤1500ms)后才提前放行并清超时锁。
               unknown(AA 30 30 0D)在更上层已返回，不增加绿帧计数、不清旧结论。 */
            vision_light = info;
            vision_stats.light_confirmed = info;
            if (info == 'e') {
                vision_stats.red++;
                vision_stats.conclusions_red++;
            } else {
                vision_stats.green++;
                vision_stats.conclusions_green++;
            }
            return;
        }

        vision_stats.ignored_lights++;
        if (state == VISION_IDLE || state == VISION_IDLE) {
            vision_begin_recovery_locked();
        }
    }
}

/* 空闲中断不一定落在帧尾。跨回调保留半帧，遇到新帧头立即重新同步。 */
static void vision_receive_byte(uint8_t byte)
{
    if (byte == 0xAAu) {
        vision_frame[0] = byte;
        vision_used = 1u;
        return;
    }
    if (vision_used == 0u) return;
    if (vision_used >= sizeof vision_frame) vision_used = 0u;
    vision_frame[vision_used++] = byte;

    if (vision_used == 3u && byte == 0x0Du) {
        /* 旧三字节帧 AA 信息 0D：按信息字符合成类别。 */
        uint8_t info = vision_frame[1];
        uint8_t cat = 0u;
        if (info == 'n' || info == 'w' || info == 'h') cat = '1';
        else if (info == 'e' || info == 'r') cat = '2';
        else if (info == 'R' || info == 'A') cat = '3';
        if (cat != 0u) vision_accept_frame(cat, info);
        vision_used = 0u;
    } else if (vision_used == 4u) {
        if (byte == 0x0Du) vision_accept_frame(vision_frame[1], vision_frame[2]);
        vision_used = 0u;
    }
}

/* UART4 DMA IDLE/TC 回调：逐字节喂解析器 → 重挂 DMA。*/
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart != &huart4) return;

    /* 忽略 DMA 半传输事件，防止覆盖正在写入的缓冲区 */
    if (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_HT) return;

    uint16_t count = (Size > RX_BUF_SIZE) ? RX_BUF_SIZE : Size;
    if (count > vision_skip) {
        vision_stats.bytes += (uint32_t)(count - vision_skip);
        for (uint16_t i = vision_skip; i < count; i++) {
            vision_receive_byte((uint8_t)vision_message[i]);
        }
    }
    USART_Vision_StartDMA();
}

/* UART5 遥控接收：直接读 SR/DR，按帧头+长度+CRC8 组整帧交 RC_Judge。*/
void USART_RC_IRQHandler(void)
{
    /* F1 先读 SR 再读 DR 清接收错误。UART5 始终开着接收中断，
       不在任务里中止接收，避免误丢错误之后已经到达的新帧。 */
    const uint32_t errors = USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE;
    uint32_t sr = UART5->SR;
    if (!(sr & (USART_SR_RXNE | errors))) return;
    uint8_t byte = (uint8_t)UART5->DR;
    rc_diag.last_byte_ms = HAL_GetTick();
    if (sr & USART_SR_RXNE) rc_diag.bytes++;
    if (sr & errors) {
        if (sr & USART_SR_ORE) rc_diag.overrun++;
        if (sr & USART_SR_NE) rc_diag.noise++;
        if (sr & USART_SR_FE) rc_diag.framing++;
        rc_rx_used = 0u;
        return;
    }
    rc_rx_byte_in(byte);
}

/* UART4 出错：清 ORE、丢半帧、重挂 DMA（UART5 的错误在 USART_RC_IRQHandler 里处理）。*/
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart4) {
        vision_stats.uart_errors++;
        /* 视觉：出错必须重挂 DMA，否则视觉永久静默 */
        __HAL_UART_CLEAR_OREFLAG(&huart4);
        vision_used = 0u;
        if (huart4.gState == HAL_UART_STATE_READY) vision_tx_busy = false;
        USART_Vision_StartDMA();
    }
}

/* 启动遥控接收：清 UART5 状态，打开 RXNE 中断。*/
void USART_User_Start(void)
{
    rc_rx_used = 0u;
    RC_len   = 0u;
    RC_ready = 0u;

    __HAL_UART_CLEAR_OREFLAG(&huart5);
    SET_BIT(UART5->CR1, USART_CR1_RXNEIE);
}
