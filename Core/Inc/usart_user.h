//
// Created by Lenovo on 2026/11/2.
//

#ifndef C_COMBINE_0_USART_USER_H
#define C_COMBINE_0_USART_USER_H

#include "main.h"

#define RX_BUF_SIZE  100          /* 每路接收缓冲区大小（字节）*/

/* ==========================================================================
 * UART4：视觉（与 UART5 严格解耦：独立缓冲 / 独立校验 / 独立中断处理）
 *
 * 线序协议：AA <cmd> ... 0D
 * 校验规则：长度 >= 3、首字节 0xAA、末字节 0x0D；不满足直接丢，不进缓冲
 * ========================================================================== */

extern volatile char     vision_message[RX_BUF_SIZE];   /* 一帧通过校验的视觉数据 */
extern volatile uint16_t vision_len;                   /* 该帧有效长度 */

/* ==========================================================================
 * UART5：遥控（与 UART4 严格解耦）
 *
 * 线序协议：AA 55 LEN CMD DATA[LEN] CRC8
 *           CRC8 poly 0x07，覆盖 LEN + CMD + DATA
 * 校验规则：LEN <= RC_MAX_DATA、整帧收满 5+LEN 字节、CRC 对得上；
 *           不满足直接丢（逐字节重同步），不进缓冲
 * ========================================================================== */

extern volatile char     RC_message[RX_BUF_SIZE];       /* 一帧通过校验的遥控数据（含 AA 55）*/
extern volatile uint16_t RC_len;                       /* 该帧有效长度 = 5 + LEN */
extern volatile uint8_t  RC_ready;                     /* 1 = 有一帧新的待取，取完由 RC_Judge 清零 */

/* ==========================================================================
 * 启动 / 保底
 * ========================================================================== */
/* UART5 出错标志：中断里只置 1，真正的重启由 Receive_data 任务做 */
extern volatile uint8_t RC_rx_err;

/* UART5 单字节接收目标（Receive_data 重启接收时要传它的地址）*/
extern uint8_t RC_rx_byte;

/* 丢弃当前半帧，从头重新组帧（出错后调用）*/
void USART_RC_FrameReset(void);


/* 启动 UART5 单字节中断接收，并清空组帧状态（由 Remote_Control_Start 调用）*/
void USART_User_Start(void);

#endif //C_COMBINE_0_USART_USER_H
