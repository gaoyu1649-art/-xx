#include <string.h>
#include <stdbool.h>
#include "main.h"
#include "comp_state.h"
#include "usart.h"
#include "usart_user.h"
#include "Remote_Control.h"

volatile char     vision_message[RX_BUF_SIZE];
volatile uint16_t vision_len;
volatile uint8_t  vision_cmd;
volatile uint32_t vision_rx_cnt;
volatile uint32_t vision_ok_cnt;
volatile uint8_t  vision_last_frame[4];
volatile uint8_t  vision_digit_cand = 0u;
volatile uint8_t  vision_digit_cnt  = 0u;
static volatile uint8_t vision_red_streak = 0u;
volatile char     RC_message[RX_BUF_SIZE];
volatile uint16_t RC_len;
volatile uint8_t  RC_ready;
static uint8_t rc_rx_frame[RC_FRAME_MAX];   /* 组帧缓冲 */
static uint8_t rc_rx_used;                  /* 已缓存字节数 */
uint8_t RC_rx_byte;                         /* HAL 单字节接收目标（Receive_data 重启时要用）*/

/* UART5 出错标志：中断里只置 1，重启放到 Receive_data 任务里做 */
volatile uint8_t RC_rx_err;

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

void USART_RC_FrameReset(void)
{
    rc_rx_used = 0;
}

/* 丢掉最前面 n 个字节，剩下的往前挪（逐字节重新找帧头）*/
static void rc_rx_discard(uint8_t n)
{
    if (n >= rc_rx_used) { rc_rx_used = 0; return; }
    rc_rx_used = (uint8_t)(rc_rx_used - n);
    memmove(rc_rx_frame, rc_rx_frame + n, rc_rx_used);
}

/* ==================== 逐字节喂进组帧状态机 ====================
   只有通过全部校验的帧才会整帧抄进 RC_message；
   任何一处不合规都逐字节丢弃重同步，绝不把半帧交给上层。 */
static void rc_rx_byte_in(uint8_t byte)
{
    if (rc_rx_used >= RC_FRAME_MAX) rc_rx_used = 0;
    rc_rx_frame[rc_rx_used++] = byte;

    for (;;) {
        if (rc_rx_used == 0u) break;

        /* ---- 帧头必须是 AA 55 ---- */
        if (rc_rx_frame[0] != (uint8_t)RC_HDR0 ||
            (rc_rx_used >= 2u && rc_rx_frame[1] != (uint8_t)RC_HDR1)) {
            rc_rx_discard(1);
            continue;
        }
        if (rc_rx_used < 3u) break;                    /* 长度字节还没收到 */

        /* ---- 长度合法性 ---- */
        uint8_t len = rc_rx_frame[2];
        if (len > RC_MAX_DATA) { rc_rx_discard(1); continue; }

        uint8_t total = (uint8_t)(5u + len);
        if (rc_rx_used < total) break;                 /* 半帧，等后续字节 */

        /* ---- CRC 校验 ---- */
        if (rc_crc8(rc_rx_frame + 2, (unsigned)len + 2u) != rc_rx_frame[total - 1u]) {
            rc_rx_discard(1);                          /* 逐字节重同步 */
            continue;
        }

        /* ---- 合法帧：整帧存进 RC_message ---- */
        memcpy((void *)RC_message, rc_rx_frame, total);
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
            if (huart4.hdmarx != NULL) {
                __HAL_DMA_DISABLE_IT(huart4.hdmarx, DMA_IT_HT);
            }
        }
    }
    __set_PRIMASK(primask);
}

void USART_Vision_ResetState(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    vision_cmd        = 0u;
    vision_red_streak = 0u;
    vision_digit_cand = 0u;
    vision_digit_cnt  = 0u;
    __set_PRIMASK(primask);
}

static uint8_t vision_accept_digit(uint8_t info)
{
    if (info == vision_digit_cand) {
        if (vision_digit_cnt < 255u) {
            vision_digit_cnt++;
        }
    } else {
        vision_digit_cand = info;
        vision_digit_cnt  = 1u;
    }
    return (vision_digit_cnt >= VISION_DIGIT_CONFIRM) ? info : 0u;
}

static uint8_t vision_parse_buf(const uint8_t *buf, uint16_t size)
{
    uint8_t latest = 0u;

    /* 逐字节扫描整段 DMA 数据，兼容：
       - 连发多帧（Size = 8/12/...）或带尾随 \n（Size = 5）
       - 4 字节新协议：AA + 类别('1'/'2' 或 0x01/0x02) + 信息 + 0D
       - 3 字节旧协议：AA + 信息('n'/'w'/'h'/'e'/'r') + 0D */
    for (uint16_t i = 0u; i < size; i++) {
        if (buf[i] != 0xAAu) continue;

        /* 优先匹配 4 字节帧：AA cat info 0D */
        if ((uint16_t)(i + 3u) < size && buf[i + 3u] == 0x0Du) {
            uint8_t cat  = buf[i + 1u];
            uint8_t info = buf[i + 2u];

            if ((cat == (uint8_t)'1' || cat == 1u) &&
                (info == (uint8_t)'n' || info == (uint8_t)'w' || info == (uint8_t)'h')) {
                vision_ok_cnt++;
                uint8_t confirmed = vision_accept_digit(info);
                if (confirmed != 0u) {
                    latest = confirmed;
                }
                i += 3u;
                continue;
            }
            if ((cat == (uint8_t)'2' || cat == 2u) &&
                (info == (uint8_t)'e' || info == (uint8_t)'r')) {
                vision_ok_cnt++;
                if (info == (uint8_t)'e') {
                    if (vision_red_streak < 255u) {
                        vision_red_streak++;
                    }
                    if (vision_red_streak >= VISION_RED_CONFIRM) {
                        latest = (uint8_t)'e';
                    }
                } else {
                    vision_red_streak = 0u;
                    latest = (uint8_t)'r';
                }
                i += 3u;
                continue;
            }
            if (cat == (uint8_t)'0' || cat == 0u) {
                vision_red_streak = 0u;
                i += 3u;
                continue;
            }
        }

        /* 兼容 3 字节帧：AA info 0D */
        if ((uint16_t)(i + 2u) < size && buf[i + 2u] == 0x0Du) {
            uint8_t info = buf[i + 1u];
            if (info == (uint8_t)'n' || info == (uint8_t)'w' || info == (uint8_t)'h') {
                vision_ok_cnt++;
                uint8_t confirmed = vision_accept_digit(info);
                if (confirmed != 0u) {
                    latest = confirmed;
                }
                i += 2u;
                continue;
            }
            if (info == (uint8_t)'e') {
                vision_ok_cnt++;
                if (vision_red_streak < 255u) {
                    vision_red_streak++;
                }
                if (vision_red_streak >= VISION_RED_CONFIRM) {
                    latest = (uint8_t)'e';
                }
                i += 2u;
                continue;
            }
            if (info == (uint8_t)'r') {
                vision_ok_cnt++;
                vision_red_streak = 0u;
                latest = (uint8_t)'r';
                i += 2u;
                continue;
            }
        }
    }

    return latest;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    /* 只处理 UART4（视觉）*/
    if (huart != &huart4) return;

    /* 忽略 DMA 半传输事件，防止覆盖正在写入的缓冲区 */
    if (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_HT) return;

    vision_rx_cnt++;
    vision_len = Size;

    uint16_t copy_n = (Size > RX_BUF_SIZE) ? RX_BUF_SIZE : Size;
    for (uint16_t i = 0u; i < 4u; i++) {
        vision_last_frame[i] = (i < copy_n) ? (uint8_t)vision_message[i] : 0u;
    }

    /* 中断里只解析并写入 vision_cmd，不直接改 motion/phase/system，避免与 5ms 循迹任务冲突抽风 */
    if (model == Gray_Scale && copy_n >= 3u) {
        uint8_t cmd = vision_parse_buf((const uint8_t *)vision_message, copy_n);
        if (cmd != 0u) {
            vision_cmd = cmd;
        }
    }

    for (uint16_t i = 0u; i < RX_BUF_SIZE; i++) vision_message[i] = 0;

    USART_Vision_StartDMA();
}

/* ==========================================================================
 * UART5：遥控（单字节中断）
 * ========================================================================== */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart5) return;

    // 中断里只做"组帧 + 校验 + 存一帧"，不做业务解析
    rc_rx_byte_in(RC_rx_byte);
    g_rc_status.rx_bytes++;

    (void)HAL_UART_Receive_IT(&huart5, &RC_rx_byte, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart4) {
        /* 视觉：出错必须重挂 DMA，否则视觉永久静默 */
        __HAL_UART_CLEAR_OREFLAG(&huart4);
        for (uint16_t i = 0; i < RX_BUF_SIZE; i++) vision_message[i] = 0;
        USART_Vision_StartDMA();
        return;
    }

    if (huart == &huart5) {
        RC_rx_err = 1u;
        g_rc_status.errors++;
        return;
    }
}

/* ==========================================================================
 * 启动
 * ========================================================================== */

void USART_User_Start(void)
{
    USART_RC_FrameReset();
    RC_len   = 0u;
    RC_ready = 0u;

    (void)HAL_UART_Receive_IT(&huart5, &RC_rx_byte, 1);
}
