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

#define VISION_DIGIT_CONFIRM 3u  /* 连续收到 N 帧一致的数字('n'/'w'/'h')才确认选路，过滤单帧过曝/拖影误判 */
#define VISION_RED_CONFIRM   3u  /* 连续收到 N 帧红/黄灯('e')才确认停车，防单帧误报永久锁死 */

extern volatile char     vision_message[RX_BUF_SIZE];   /* UART4 DMA 原始接收缓冲 */
extern volatile uint16_t vision_len;                   /* 最近一次回调收到的字节数 */
extern volatile uint8_t  vision_cmd;                   /* 已校验的视觉指令：'n'/'w'/'h'/'e'/'r'，0=无，由 Chassis_control 消费 */
extern volatile uint32_t vision_rx_cnt;                /* Live Watch：UART4 空闲回调总次数（排查接线/波特率）*/
extern volatile uint32_t vision_ok_cnt;                /* Live Watch：解析成功的有效帧次数 */
extern volatile uint8_t  vision_last_frame[4];         /* Live Watch：最近一次收到的前 4 字节 */
extern volatile uint8_t  vision_digit_cand;            /* Live Watch：当前正在累计确认的数字候选('n'/'w'/'h') */
extern volatile uint8_t  vision_digit_cnt;             /* Live Watch：当前数字候选已连续命中次数 */

void USART_Vision_StartDMA(void);                      /* 启动 UART4 ReceiveToIdle DMA 并屏蔽 HT 半传输中断 */
void USART_Vision_ResetState(void);                    /* 清空待消费的 vision_cmd 及红灯连续帧计数 */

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
