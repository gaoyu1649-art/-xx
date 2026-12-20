#ifndef USART_USER_H
#define USART_USER_H

#include "main.h"
#include "Remote_Control.h"
#include "comp_mission.h"

/* UART4：AA 类别 信息 0D，兼容旧版 AA 信息 0D / 二进制类别。 */
extern volatile uint8_t vision_route;         /* 本次 START 已选路线 n/w/h，0 未选 */
extern volatile uint8_t vision_light_enabled; /* 出环直角完成后才开放灯票 */
extern volatile uint8_t vision_light;         /* 灯票确认值：e 红/黄，r 绿，0 尚无结论 */

void USART_Vision_StartDMA(void);
void USART_Vision_Service(void);
void USART_Vision_ResetState(void);
/* 冷启动及 MCU 被 IWDG 单独复位后调用：主动发 N 拉相机离开旧 LIGHT/DIGIT_READY，
   清掉数字/READY epoch，只接受复位后的新有效数字和 READY。 */
void USART_Vision_RequestResync(void);
void USART_Vision_SetLightEnabled(uint8_t enabled);
bool USART_Vision_ReadyFresh(uint32_t now_ms);
uint8_t USART_Vision_TrySelectRoute(uint32_t now_ms);
void USART_Vision_NoteReadyReject(uint32_t now_ms);

#define VISION_REJECT_READY_STALE 0xF0u

/* 最近一次有效按键尝试的握手与数字快照（成功后保留到退出/下次按键）。 */
typedef struct {
    uint32_t key_ms;          /* 有效快照/按键时刻 */
    uint32_t request_ms;      /* 首次 S 实际发出时刻 */
    uint32_t ack_ms;          /* 收到 ACK 或有效 LIGHT 并确认的时刻 */
    uint32_t ack_latency_ms;  /* ack_ms - key_ms */
    uint32_t locked_ms;       /* 快照选路成功时刻 */
    uint32_t depart_ms;       /* 原自动流程首次通过起步门的时刻 */
    uint32_t requests;        /* 本次发出的 S 帧数（含首次） */
    uint32_t retries;         /* requests - 1 */
    uint8_t route;            /* n/w/h，0 未选 */
    uint8_t reject_reason;    /* DigitSelect_t 或 VISION_REJECT_READY_STALE；0 有效 */
    uint8_t snapshot5[5];     /* 按键瞬间冻结的 5 槽，左旧右新；'0' 为 unknown */
    uint32_t snapshot_ms[5];
} VisionStartTiming;
extern volatile VisionStartTiming vision_start;

/* 通信/灯票运行诊断，可从 ST-Link 直接读；计数未处理回绕。 */
typedef struct {
    uint32_t bytes, uart_errors;
    uint32_t ready_count, ready_last_ms;
    uint32_t ack_count, last_ack_ms;
    uint32_t reset_tx, last_reset_ms;
    uint32_t start_timeouts, start_ack_confirms, start_light_confirms;
    uint32_t digits, unknown, ignored_digits, ignored_lights;
    uint32_t digit_snapshots;
    uint32_t rejected_ready, rejected_unfilled, rejected_stale;
    uint32_t rejected_no_majority, rejected_tie;
    uint8_t live5[5];          /* 当前数字环，左旧右新 */
    uint32_t live_ms[5];
    uint32_t red, green, light_unknown;
    uint32_t votes_e, votes_r, votes_no_majority;
    uint32_t conclusions_red, conclusions_green;
    uint8_t light_votes[3];    /* 最近 3 个有效灯票，左旧右新 */
    uint32_t light_vote_ms[3];
    uint8_t light_vote_count;
    uint8_t light_confirmed;
    uint8_t red_timed_out;      /* 1 = 已满 7 s 放行后的红灯超时锁；确认绿/下一轮清 */
    uint32_t gate_ms;
    uint32_t stops, green_resumes, timeout_resumes, max_control_gap_ms;
    uint32_t straight_end_ms;
    float corner_deg;   /* 强制直行结束后的相对偏航，开窗时冻结 */
    uint32_t reset_ack_count;   /* 收到相机 RESET_ACK('3','N') 的次数，用于核对新 epoch 同步 */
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
