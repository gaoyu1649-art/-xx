#ifndef USART_USER_H
#define USART_USER_H

#include "main.h"
#include "Remote_Control.h"

/* UART4：AA 类别 信息 0D，兼容旧版 AA 信息 0D。 */
extern volatile uint8_t vision_route;         /* n/w/h，0 表示尚未锁定 */
extern volatile uint8_t vision_light_enabled; /* 出环后开放 */
extern volatile uint8_t vision_light;         /* e 红或黄，r 绿，0 未知 */

void USART_Vision_StartDMA(void);
void USART_Vision_ResetState(void);
void USART_Vision_SetLightEnabled(uint8_t enabled);

/* UART5：中断交付完整帧，任务负责消费和错误恢复。 */
extern volatile uint8_t RC_message[RC_FRAME_MAX];
extern volatile uint8_t RC_len;
extern volatile uint8_t RC_ready;
extern volatile uint8_t RC_rx_err;
extern uint8_t RC_rx_byte;

void USART_RC_FrameReset(void);
void USART_User_Start(void);

#endif
