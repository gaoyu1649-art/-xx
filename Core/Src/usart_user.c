#include <string.h>
#include <stdbool.h>
#include "main.h"
#include "comp_state.h"
#include "usart.h"
#include "usart_user.h"
#include "Remote_Control.h"

volatile char     vision_message[RX_BUF_SIZE];
volatile uint16_t vision_len;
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

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    /* 只处理 UART4（视觉）；遥控 / 机械臂模式下忽略，避免干扰 */
    if (huart != &huart4 || model != Gray_Scale) return;

    /* 帧格式：0xAA + 帧类别 + 帧信息 + 0x0D，固定 4 字节。
       帧类别：'0'=低置信度/无数字/未确认灯色，'1'=数字识别，'2'=灯色。
       帧信息：n=数字1(左) w=数字2(直) h=数字3(右)，e=红/黄，r=绿。 */
    if (Size == 4u &&
        vision_message[0] == (char)0xAA &&
        vision_message[3] == (char)0x0D) {

        vision_len = Size;

        uint8_t cat  = (uint8_t)vision_message[1];   /* 帧类别 */
        uint8_t info = (uint8_t)vision_message[2];   /* 帧信息 */

        if (cat == '1') {
            /* 帧类别 1 = 数字识别 */
            switch (info) {
                case 'n':                       /* 数字 1 → 左转 */
                    motion = Left;
                    phase  = phase1;
                    break;
                case 'w':                       /* 数字 2 → 直行 */
                    motion = Straight;
                    phase  = phase1;
                    break;
                case 'h':                       /* 数字 3 → 右转 */
                    motion = Right;
                    phase  = phase1;
                    break;
                default:
                    break;
            }
        } else if (cat == '2') {
            /* 帧类别 2 = 灯色 */
            switch (info) {
                case 'e':                       /* 红灯 / 黄灯 → 终点 */
                    motion = Stop;
                    system = Inactive;
                    break;
                case 'r':                       /* 绿灯 → 继续循迹 */
                    motion = None;
                    system = Active;
                    break;
                default:
                    break;
            }
        }
        /* cat == '0'：低置信度 / 无数字 / 未确认灯色 → 忽略 */
    }

    // 清残留
    for (uint16_t i = 0; i < RX_BUF_SIZE; i++) vision_message[i] = 0;

    HAL_UARTEx_ReceiveToIdle_DMA(&huart4, (uint8_t*)vision_message, sizeof(vision_message));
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
        (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart4, (uint8_t *)vision_message, RX_BUF_SIZE);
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
