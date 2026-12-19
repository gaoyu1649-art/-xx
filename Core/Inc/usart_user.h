#ifndef USART_USER_H
#define USART_USER_H

#include "main.h"
#include "Remote_Control.h"

/* UART4：AA 类别 信息 0D，兼容旧版 AA 信息 0D。 */
extern volatile uint8_t vision_route;         /* n/w/h，0 表示尚未锁定 */
extern volatile uint8_t vision_light_enabled; /* 出环后的直角弯完成后开放 */
extern volatile uint8_t vision_light;         /* e 红或黄，r 绿，0 未知 */

void USART_Vision_StartDMA(void);
void USART_Vision_PrepareRoute(void);
void USART_Vision_Service(bool tracking, bool folded);
void USART_Vision_ResetState(void);
void USART_Vision_SetLightEnabled(uint8_t enabled);

/* 本次启动各阶段的 HAL 毫秒时间戳，退出后保留至下次按键。 */
typedef struct {
    uint32_t key_ms, request_ms, first_digit_ms, locked_ms, depart_ms;
    uint32_t requests, digits, unknown, ignored_digits;
    uint8_t last5[5];   /* 最右为最新帧，n/w/h 为路线，'0' 未知，0 未填 */
    uint8_t fallback;   /* 1 = 到达 8 秒上限后默认走 2 路 */
} VisionStartTiming;
extern volatile VisionStartTiming vision_start;

/* 每轮从按键开始计数，出环时分开统计，退出后仍可通过 ST-Link 读取。 */
typedef struct {
    uint32_t traffic_tx, gate_ms, before_red, before_green;
    uint32_t bytes, digits, unknown, red, green, uart_errors;
    uint32_t first_red_ms, last_red_ms, last_green_ms;
    uint32_t stops, green_resumes, timeout_resumes, max_control_gap_ms;
    uint32_t straight_end_ms;
    float corner_deg;   /* 强制直行结束后的相对偏航，开窗时冻结 */
    uint32_t traffic_sent_ms; /* 本轮首次 T 发完，已清除切换期间的旧字节 */
    uint32_t first_red_filtered, first_red_silence;
} VisionLightStats;
extern volatile VisionLightStats vision_stats;

/* UART5 中断只交付通过 CRC 的完整帧及收帧时刻。 */
extern volatile uint8_t RC_message[RC_FRAME_MAX];
extern volatile uint8_t RC_len;
extern volatile uint8_t RC_ready;
extern volatile uint32_t RC_frame_ms;

/* 只记录计数和最近一次超时的现场，不在中断里打印。 */
typedef struct {
    uint32_t bytes, last_byte_ms, overrun, noise, framing, crc_errors;
    uint32_t overwritten, stale, bad_axes, sticks, last_stick_ms;
    uint32_t link_timeouts, stick_timeouts, timeout_ms, byte_age_ms, stick_age_ms;
    uint32_t rx_max_gap_ms, led_max_gap_ms, led_dma_errors, led_skips;
} RC_Diagnostics;
extern volatile RC_Diagnostics rc_diag;

void USART_RC_IRQHandler(void);
void USART_User_Start(void);

#endif
