#include <string.h>
#include <stdbool.h>
#include "main.h"
#include "usart.h"
#include "usart_user.h"

#define RX_BUF_SIZE 100u
#define VISION_ROUTE_TIMEOUT_MS 8000u
#define VISION_SAMPLE_MS 100u  /* 1219 数字上报周期 */
#define FIRST_RED_WAIT_MS 100u /* 仅复核切换时的第一张图，断流时不无限等第二帧 */

static volatile uint8_t vision_message[RX_BUF_SIZE];
volatile uint8_t vision_route;
volatile uint8_t vision_light_enabled;
volatile uint8_t vision_light;
volatile VisionStartTiming vision_start;
volatile VisionLightStats vision_stats;
static volatile bool vision_digit_enabled;
static bool vision_standby_sent;
static uint32_t vision_standby_ms;
typedef enum {
    LIGHT_OFF, LIGHT_WAIT_TX, LIGHT_SENDING, LIGHT_FIRST, LIGHT_VERIFY_RED, LIGHT_ACTIVE
} LightStage;
static volatile LightStage light_stage;
static uint8_t vision_frame[4];
static uint8_t vision_used;
static uint16_t vision_skip;  /* 本次 DMA 中已经在切换窗口前收到的字节数 */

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

void USART_Vision_ResetState(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    vision_discard_pending();
    vision_digit_enabled = false;
    vision_standby_sent  = false;
    vision_route         = 0u;
    light_stage          = LIGHT_OFF;
    vision_light_enabled = 0u;
    vision_light         = 0u;
    __set_PRIMASK(primask);
}

void USART_Vision_PrepareRoute(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    USART_Vision_ResetState();
    vision_start = (VisionStartTiming){ .key_ms = HAL_GetTick() };
    vision_stats = (VisionLightStats){0};
    __set_PRIMASK(mask);
}

/* 串口中断或关中断的任务调用，先记录原因再发布路线。 */
static void vision_lock_route(uint8_t route, uint32_t now, bool fallback)
{
    vision_digit_enabled = false;
    vision_start.locked_ms = now;
    vision_start.fallback = fallback;
    vision_route = route;
}

/* 收臂后才开始取样。即使相机完全离线，按键后的 8 秒期限也不变。 */
void USART_Vision_Service(bool tracking, bool folded)
{
    static const uint8_t standby[] = {0xAA, 0x55, 1, 'O', 0x41, 0xD4, 0x0D};
    static const uint8_t number[]  = {0xAA, 0x55, 1, 'N', 0x80, 0x14, 0x0D};
    static const uint8_t traffic[] = {0xAA, 0x55, 1, 'T', 0x01, 0xDF, 0x0D};
    static const uint8_t *last;
    static uint32_t sent_ms;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t now = HAL_GetTick();
    if (light_stage == LIGHT_VERIFY_RED &&
        (uint32_t)(now - vision_stats.first_red_ms) >= FIRST_RED_WAIT_MS) {
        /* 首帧为红黄且相机随后断流，按停车处理。 */
        vision_light = 'e';
        light_stage = LIGHT_ACTIVE;
        vision_stats.first_red_silence++;
    }
    if (vision_digit_enabled && (!tracking || !folded)) {
        vision_digit_enabled = false;
        vision_standby_sent = false;
    }
    if (tracking && !vision_route &&
        (uint32_t)(now - vision_start.key_ms) >= VISION_ROUTE_TIMEOUT_MS) {
        vision_lock_route('w', now, true);
    }
    /* 1219 首次锁号后自动切 T 并重复发送旧路线。先用 O 清掉剩余帧和
       未完成的连认计数，再用 N 开始本轮。等待一轮上报的时间与收臂重叠。 */
    const uint8_t *cmd = number;
    bool selecting = tracking && !vision_route;
    bool reset_camera = selecting && !vision_standby_sent;
    if (tracking && vision_route) {
        cmd = vision_light_enabled ? traffic : standby;
    } else if (selecting && (reset_camera || !folded ||
               (uint32_t)(now - vision_standby_ms) < VISION_SAMPLE_MS)) {
        cmd = standby;
    }
    __set_PRIMASK(mask);

    /* 相机无模式回执。过弯后若尚未收到任何灯色结果，尽早补发 T。 */
    uint32_t retry_ms = (cmd == traffic && !vision_light && !vision_stats.unknown)
                        ? 200u : 1000u;
    bool first_traffic = cmd == traffic && light_stage == LIGHT_WAIT_TX;
    if (!reset_camera && !first_traffic && cmd == last && (uint32_t)(now - sent_ms) < retry_ms) return;
    mask = __get_PRIMASK();
    __disable_irq();
    HAL_StatusTypeDef result = HAL_UART_Transmit_IT(&huart4, cmd, sizeof standby);
    if (result == HAL_OK && first_traffic && light_stage == LIGHT_WAIT_TX)
        light_stage = LIGHT_SENDING;
    __set_PRIMASK(mask);
    if (result != HAL_OK) return;
    last = cmd;
    sent_ms = now;
    if (reset_camera) {
        vision_standby_ms = now;
        vision_standby_sent = true;
    }
    if (cmd == traffic) vision_stats.traffic_tx++;
    if (cmd == number && selecting) {
        mask = __get_PRIMASK();
        __disable_irq();
        if (!vision_digit_enabled && !vision_route) {
            vision_discard_pending();
            for (unsigned i = 0; i < sizeof vision_start.last5; i++) vision_start.last5[i] = 0;
            vision_start.request_ms = now;
            vision_digit_enabled = true;
        }
        vision_start.requests++;
        __set_PRIMASK(mask);
    }
}

void USART_Vision_SetLightEnabled(uint8_t enabled)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    vision_discard_pending();
    vision_light         = 0u;
    light_stage = enabled ? LIGHT_WAIT_TX : LIGHT_OFF;
    if (enabled) vision_stats.gate_ms = HAL_GetTick();
    vision_light_enabled = enabled;
    __set_PRIMASK(primask);
}

/* 首次 T 最后一个字节发完才接收灯色。周期补发 T 不得清除已确认的停车状态。 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart4 || light_stage != LIGHT_SENDING) return;
    vision_discard_pending();
    vision_light = 0u;
    vision_stats.traffic_sent_ms = HAL_GetTick();
    light_stage = LIGHT_FIRST;
}

static void vision_vote(uint8_t digit)
{
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - vision_start.key_ms) >= VISION_ROUTE_TIMEOUT_MS) {
        vision_lock_route('w', now, true);
        return;
    }
    if (digit == '0') {
        vision_start.unknown++;
    } else {
        if (!vision_start.digits) vision_start.first_digit_ms = now;
        vision_start.digits++;
    }
    volatile uint8_t *window = vision_start.last5;
    const unsigned size = sizeof vision_start.last5;
    for (unsigned i = 1; i < size; i++) window[i - 1] = window[i];
    window[size - 1] = digit;
    if (!window[0]) return;  /* 必须收满五帧，未知帧占位但不投票。 */

    unsigned n = 0, w = 0, h = 0;
    for (unsigned i = 0; i < size; i++) {
        if (window[i] == 'n') n++;
        else if (window[i] == 'w') w++;
        else if (window[i] == 'h') h++;
    }
    if (n >= 3u || w >= 3u || h >= 3u)
        vision_lock_route(n >= 3u ? 'n' : w >= 3u ? 'w' : 'h', now, false);
}

static void vision_accept_frame(uint8_t cat, uint8_t info)
{
    if ((cat == '1' || cat == 1u) && (info == 'n' || info == 'w' || info == 'h')) {
        if (!vision_digit_enabled || vision_route || vision_light_enabled) {
            if (!vision_route) vision_start.ignored_digits++;
            if (vision_light_enabled) vision_stats.digits++;
            return;
        }
        vision_vote(info);
    } else if (cat == '0' || cat == 0u) {
        if (vision_digit_enabled) vision_vote('0');
        if (light_stage >= LIGHT_FIRST) {
            vision_stats.unknown++;
            if (light_stage == LIGHT_VERIFY_RED) vision_stats.first_red_filtered++;
            light_stage = LIGHT_ACTIVE; /* 未知帧不清除已经确认的灯色 */
        }
    } else if ((cat == '2' || cat == 2u) && (info == 'e' || info == 'r')) {
        /* 只接受过直角后的有效灯色，未知帧不解除停车。 */
        if (light_stage >= LIGHT_FIRST) {
            if (info == 'e') {
                vision_stats.last_red_ms = HAL_GetTick();
                if (!vision_stats.red) vision_stats.first_red_ms = vision_stats.last_red_ms;
                vision_stats.red++;
                /* 1219 先取图后读命令，第一张可能在接收 T 前已采集。 */
                if (light_stage == LIGHT_FIRST) {
                    light_stage = LIGHT_VERIFY_RED;
                    return;
                }
            } else {
                if (light_stage == LIGHT_VERIFY_RED) vision_stats.first_red_filtered++;
                vision_stats.last_green_ms = HAL_GetTick();
                vision_stats.green++;
            }
            vision_light = info;
            light_stage = LIGHT_ACTIVE;
        } else if (vision_route && !vision_stats.traffic_sent_ms) {
            if (info == 'e') vision_stats.before_red++;
            else vision_stats.before_green++;
        }
    }
}

/* 空闲中断不一定落在帧尾。跨回调保留半帧，遇到新帧头立即重新同步。 */
static void vision_receive_byte(uint8_t byte)
{
    if (byte == 0xAAu) {
        vision_used = 0u;
    } else if (vision_used == 0u) {
        return;
    }
    vision_frame[vision_used++] = byte;
    if (vision_used == 3u && byte == 0x0Du) {
        uint8_t info = vision_frame[1];
        vision_accept_frame((info == 'e' || info == 'r') ? '2' : '1', info);
        vision_used = 0u;
    } else if (vision_used == sizeof vision_frame) {
        if (byte == 0x0Du) vision_accept_frame(vision_frame[1], vision_frame[2]);
        vision_used = 0u;
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart != &huart4) return;

    /* 忽略 DMA 半传输事件，防止覆盖正在写入的缓冲区 */
    if (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_HT) return;

    uint16_t count = (Size > RX_BUF_SIZE) ? RX_BUF_SIZE : Size;
    if (light_stage >= LIGHT_FIRST && count > vision_skip) vision_stats.bytes += count - vision_skip;
    for (uint16_t i = vision_skip; i < count; i++) {
        vision_receive_byte((uint8_t)vision_message[i]);
    }
    USART_Vision_StartDMA();
}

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

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart4) {
        vision_stats.uart_errors++;
        /* 视觉：出错必须重挂 DMA，否则视觉永久静默 */
        __HAL_UART_CLEAR_OREFLAG(&huart4);
        vision_used = 0u;
        USART_Vision_StartDMA();
    }
}

void USART_User_Start(void)
{
    rc_rx_used = 0u;
    RC_len   = 0u;
    RC_ready = 0u;

    __HAL_UART_CLEAR_OREFLAG(&huart5);
    SET_BIT(UART5->CR1, USART_CR1_RXNEIE);
}
