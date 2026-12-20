//
// rgb_police_show.h —— 警灯连播秀（WS2812 / PB15 / SPI2+DMA）
//
#ifndef RGB_POLICE_SHOW_H
#define RGB_POLICE_SHOW_H

void RgbPoliceShow_Init(void);           /* 配 SPI2 + DMA + PB13/PB15 */
void RgbPoliceShow_Task(void *argument); /* FreeRTOS 任务：一直循环播放 */

#endif /* RGB_POLICE_SHOW_H */