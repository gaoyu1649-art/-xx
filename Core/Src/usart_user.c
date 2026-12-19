#include <string.h>
#include <stdbool.h>
#include "main.h"
#include "usart.h"
#include "usart_user.h"

#define RX_BUF_SIZE 100u
#define VISION_DIGIT_CONFIRM 3u

static volatile uint8_t vision_message[RX_BUF_SIZE];
volatile uint8_t vision_route;
volatile uint8_t vision_light_enabled;
volatile uint8_t vision_light;
static volatile uint8_t vision_digit_cand;
static volatile uint8_t vision_digit_cnt;
static uint8_t vision_frame[4];
static uint8_t vision_used;
static uint16_t vision_skip;  /* 本次 DMA 中已经在切换窗口前收到的字节数 */

volatile uint8_t RC_message[RC_FRAME_MAX];
volatile uint8_t RC_len;
volatile uint8_t RC_ready;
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
            rc_rx_discard(1);                          /* 逐字节重同步 */
            continue;
        }

        /* 防止心跳或摇杆帧覆盖尚未处理的按键。 */
        const bool pending_key = RC_ready && (uint8_t)RC_message[3] == RC_CMD_KEY &&
            ((uint8_t)RC_message[2] == RC_KEY_SHORT_LEN || (uint8_t)RC_message[2] == RC_DATA_LEN);
        const bool incoming_key = rc_rx_frame[3] == RC_CMD_KEY &&
            (len == RC_KEY_SHORT_LEN || len == RC_DATA_LEN);
        if (pending_key && !incoming_key) {
            rc_rx_used = 0u;
            break;
        }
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
    vision_route         = 0u;
    vision_digit_cand    = 0u;
    vision_digit_cnt     = 0u;
    vision_light_enabled = 0u;
    vision_light         = 0u;
    __set_PRIMASK(primask);
}

void USART_Vision_SetLightEnabled(uint8_t enabled)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    vision_discard_pending();
    vision_light         = 0u;
    vision_light_enabled = enabled;
    __set_PRIMASK(primask);
}

static void vision_accept_frame(uint8_t cat, uint8_t info)
{
    if ((cat == '1' || cat == 1u) && (info == 'n' || info == 'w' || info == 'h')) {
        if (vision_route != 0u || vision_light_enabled) return;
        if (vision_digit_cand != info) {
            vision_digit_cand = info;
            vision_digit_cnt = 0u;
        }
        if (++vision_digit_cnt >= VISION_DIGIT_CONFIRM) {
            vision_route = info;  /* 锁定到退出循迹，后续数字和灯色不能覆盖 */
        }
    } else if ((cat == '2' || cat == 2u) && (info == 'e' || info == 'r')) {
        /* 只接受出环后的有效灯色，未知帧不解除停车。 */
        if (vision_light_enabled) vision_light = info;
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
    for (uint16_t i = vision_skip; i < count; i++) {
        vision_receive_byte((uint8_t)vision_message[i]);
    }
    USART_Vision_StartDMA();
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart5) return;

    rc_rx_byte_in(RC_rx_byte);

    (void)HAL_UART_Receive_IT(&huart5, &RC_rx_byte, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart4) {
        /* 视觉：出错必须重挂 DMA，否则视觉永久静默 */
        __HAL_UART_CLEAR_OREFLAG(&huart4);
        vision_used = 0u;
        USART_Vision_StartDMA();
        return;
    }

    if (huart == &huart5) {
        RC_rx_err = 1u;
        return;
    }
}

void USART_User_Start(void)
{
    USART_RC_FrameReset();
    RC_len   = 0u;
    RC_ready = 0u;

    (void)HAL_UART_Receive_IT(&huart5, &RC_rx_byte, 1);
}
