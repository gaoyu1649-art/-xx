#include <string.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "usart.h"
#include "usart_user.h"
#include "comp_state.h"
#include "comp_servo.h"

#define RX_BUF_SIZE 100u

static volatile uint8_t vision_message[RX_BUF_SIZE];
volatile uint8_t vision_route;
volatile uint8_t vision_light_enabled;
volatile uint8_t vision_light;
volatile VisionStartTiming vision_start;
volatile VisionLightStats vision_stats;

/* 数字/灯票纯逻辑见 comp_mission.c。以下状态只在 UART4 ISR 或关中断的任务路径访问。 */
static volatile DigitWindow vision_digit_window;
static LightVote vision_light_vote;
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

/* 以下 _locked 辅助要求 UART4 中断不会并发访问数字环/灯票。 */
static void vision_sync_live_locked(void)
{
    const DigitWindow *window = (const DigitWindow *)&vision_digit_window;
    for (unsigned i = 0u; i < VISION_DIGIT_SLOTS; i++) {
        vision_stats.live5[i] = window->value[i];
        vision_stats.live_ms[i] = window->timestamp_ms[i];
    }
}

static void vision_clear_digits_locked(void)
{
    DigitWindow_Reset((DigitWindow *)&vision_digit_window);
    for (unsigned i = 0u; i < VISION_DIGIT_SLOTS; i++) {
        vision_stats.live5[i] = 0u;
        vision_stats.live_ms[i] = 0u;
    }
}

static void vision_push_digit_locked(uint8_t sample, uint32_t now_ms)
{
    DigitWindow_Push((DigitWindow *)&vision_digit_window, sample, now_ms);
    vision_sync_live_locked();
}

static void vision_sync_light_votes_locked(void)
{
    for (unsigned i = 0u; i < VISION_LIGHT_SLOTS; i++) {
        vision_stats.light_votes[i] = vision_light_vote.color[i];
        vision_stats.light_vote_ms[i] = vision_light_vote.timestamp_ms[i];
    }
    vision_stats.light_vote_count = vision_light_vote.count;
}

/* 视觉停在 LIGHT/旧 ACK：丢掉旧数字样本并要求服务层发 N，READY 也必须重新建立。 */
static void vision_begin_recovery_locked(void)
{
    if (vision_reset_needed) return;
    vision_reset_needed = true;
    vision_epoch_open = false;
    vision_epoch_wait_started = false;
    vision_epoch_deadline_ms = 0u;
    Mission_ClearReadyLatch();
    vision_clear_digits_locked();
}

void USART_Vision_ResetState(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    vision_discard_pending();
    vision_route          = 0u;
    vision_light_enabled  = 0u;
    vision_light          = 0u;
    vision_start_light_seen = false;
    vision_stats.light_confirmed = 0u;
    LightVote_Reset(&vision_light_vote);
    vision_sync_light_votes_locked();
    __set_PRIMASK(primask);
}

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
    Mission_ClearValidDigitLatch();
    Mission_ClearReadyLatch();
    __set_PRIMASK(primask);
}

bool USART_Vision_ReadyFresh(uint32_t now_ms)
{
    (void)now_ms;  /* 调用者取的 tick 可能比随后到达的 READY 旧一毫秒；关中断后再取当前 tick。 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = HAL_GetTick();
    bool fresh = vision_ready_latched &&
                 (uint32_t)(now - vision_stats.ready_last_ms) <= MISSION_READY_FRESH_MS;
    __set_PRIMASK(primask);
    return fresh;
}

void USART_Vision_NoteReadyReject(uint32_t now_ms)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    vision_stats.rejected_ready++;
    vision_start.key_ms          = now_ms;
    vision_start.request_ms      = 0u;
    vision_start.ack_ms          = 0u;
    vision_start.ack_latency_ms  = 0u;
    vision_start.locked_ms       = 0u;
    vision_start.depart_ms       = 0u;
    vision_start.requests        = 0u;
    vision_start.retries         = 0u;
    vision_start.route           = 0u;
    vision_start.reject_reason   = VISION_REJECT_READY_STALE;
    __set_PRIMASK(mask);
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
            vision_epoch_deadline_ms = vision_tx_done_ms + MISSION_RESET_ACK_TIMEOUT_MS;
        }
        Mission_ClearValidDigitLatch();
        Mission_ClearReadyLatch();
    }
}

void USART_Vision_SetLightEnabled(uint8_t enabled)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    vision_discard_pending();
    vision_light = 0u;
    vision_stats.light_confirmed = 0u;
    LightVote_Reset(&vision_light_vote);
    vision_sync_light_votes_locked();
    vision_light_enabled = enabled ? 1u : 0u;
    if (enabled) vision_stats.gate_ms = HAL_GetTick();
    __set_PRIMASK(primask);
}

/* 非阻塞发送调度 + START 握手状态机；每 2 ms 由 Receive_data 调用。 */
void USART_Vision_Service(void)
{
    static MissionState_t prev_state = MISSION_INIT;
    static uint32_t ack_baseline;
    static uint32_t s_last_tx_ms;
    static uint32_t s_sent_count;
    static uint32_t reset_last_ms;
    static bool reset_active;
    static bool reset_sent;

    uint32_t now = HAL_GetTick();
    MissionState_t state = mission_state;

    if (vision_reset_needed && vision_epoch_wait_started && !vision_epoch_open &&
        (int32_t)(now - vision_epoch_deadline_ms) >= 0) {
        /* 没收到新相机的 RESET_ACK：给旧相机兼容兜底，保护窗口内已丢掉旧流。 */
        vision_epoch_open = true;
    }

    if (state == MISSION_STARTING) {
        if (prev_state != MISSION_STARTING) {
            ack_baseline = vision_stats.ack_count;
            s_last_tx_ms = 0u;
            s_sent_count = 0u;
        }

        bool ack = s_sent_count > 0u && vision_stats.ack_count != ack_baseline;
        bool light = vision_start_light_seen;
        if (ack || light) {
            taskENTER_CRITICAL();
            if (mission_state == MISSION_STARTING) {
                (void)Mission_ConfirmStart(now);
                vision_start.ack_ms = now;
                vision_start.ack_latency_ms = now - vision_start.key_ms;
                if (ack) vision_stats.start_ack_confirms++;
                else     vision_stats.start_light_confirms++;

                /* 握手确认才消耗自动机会；先置忙/清请求由 Servo_Control 完成收臂。 */
                vision_discard_pending();
                vision_light_enabled = 0u;
                vision_light = 0u;
                LightVote_Reset(&vision_light_vote);
                vision_sync_light_votes_locked();
                arm_toggle_gantry_request = false;
                arm_toggle_clamp_request = false;
                arm_place_request = false;
                arm_force_fold_request = true;
                model = Gray_Scale;
                system = Active;
            }
            taskEXIT_CRITICAL();
            prev_state = mission_state;
            return;
        }

        if ((uint32_t)(now - vision_start.key_ms) >= MISSION_START_TIMEOUT_MS) {
            taskENTER_CRITICAL();
            if (mission_state == MISSION_STARTING) {
                (void)Mission_StartFail(now);
                vision_stats.start_timeouts++;
                vision_start_light_seen = false;
                vision_route = 0u;
                vision_reset_needed = true;
                vision_epoch_open = false;
                vision_epoch_wait_started = false;
                vision_epoch_deadline_ms = 0u;
                Mission_ClearReadyLatch();
                vision_clear_digits_locked();
                model = Chassis_Control;
            }
            taskEXIT_CRITICAL();
            state = mission_state;
            prev_state = state;
            /* 失败后落入下方 N 恢复调度，把可能已切 LIGHT 的视觉拉回 DIGIT。 */
        } else {
            if ((s_sent_count == 0u ||
                 (uint32_t)(now - s_last_tx_ms) >= MISSION_START_RETRY_MS) &&
                vision_send_command(VISION_CMD_START)) {
                s_sent_count++;
                s_last_tx_ms = now;
                vision_start.requests++;
                vision_start.retries = vision_start.requests - 1u;
                if (vision_start.request_ms == 0u && s_sent_count == 1u) {
                    vision_start.request_ms = now;
                }
            }
            prev_state = MISSION_STARTING;
            return;
        }
    } else {
        prev_state = state;
    }

    bool need_reset = vision_reset_needed && !vision_epoch_open &&
        (state == MISSION_INIT || state == MISSION_STANDBY);
    if (!need_reset) {
        reset_active = false;
        return;
    }
    if (!reset_active) {
        reset_active = true;
        reset_sent = false;
    }
    if (!reset_sent || (uint32_t)(now - reset_last_ms) >= MISSION_RESET_RETRY_MS) {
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
            Mission_ClearValidDigitLatch();
            Mission_ClearReadyLatch();
            __set_PRIMASK(mask);
        }
    }
}

/* 视觉 → 电控：只在这里把字节变成事件，所有阻塞动作留在任务层。 */
static void vision_accept_frame(uint8_t cat, uint8_t info)
{
    uint32_t now = HAL_GetTick();
    MissionState_t state = mission_state;

    if ((cat == '1' || cat == 1u) && (info == 'n' || info == 'w' || info == 'h')) {
        if (vision_reset_needed && !vision_epoch_open) {
            /* 还没收到 RESET_ACK/兜底超时：这是复位前的在途 digit，不能重开锁存或提前采样。 */
            vision_stats.ignored_digits++;
            return;
        }
        Mission_NoteValidDigit();
        if (state == MISSION_INIT || state == MISSION_STANDBY || state == MISSION_STARTING) {
            vision_reset_needed = false;
            vision_push_digit_locked(info, now);
            vision_stats.digits++;
        } else {
            vision_stats.ignored_digits++;
        }
        return;
    }

    if (cat == '0' || cat == 0u) {
        if (state == MISSION_AUTO_RUN) {
            if (vision_light_enabled) vision_stats.light_unknown++;
            return;
        }
        if (state == MISSION_INIT || state == MISSION_STANDBY || state == MISSION_STARTING) {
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
        Mission_NoteReadyLatch();
        return;
    }

    if ((cat == '3' || cat == 3u) && info == 'A') {
        vision_stats.ack_count++;
        vision_stats.last_ack_ms = now;
        if (state == MISSION_INIT || state == MISSION_STANDBY) {
            /* 自己不在 STARTING 却收到 ACK：视觉可能停在上一轮 LIGHT。 */
            vision_begin_recovery_locked();
        }
        return;
    }

    if ((cat == '2' || cat == 2u) && (info == 'e' || info == 'r')) {
        if (state == MISSION_STARTING) {
            vision_start_light_seen = true;
            vision_stats.ignored_lights++;
            return;
        }
        if (state == MISSION_AUTO_RUN) {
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
        if (state == MISSION_INIT || state == MISSION_STANDBY) {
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
        if (huart4.gState == HAL_UART_STATE_READY) vision_tx_busy = false;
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
